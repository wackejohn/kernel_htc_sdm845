// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Driver for Qualcomm Secure Execution Environment (SEE) interface (QSEECOM).
 * Responsible for setting up and managing QSEECOM client devices.
 *
 * Copyright (C) 2023 Maximilian Luz <luzmaximilian@gmail.com>
 */
#include <linux/auxiliary_bus.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/types.h>

#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

static LIST_HEAD(qcom_qseecom_clients);
static DEFINE_MUTEX(qcom_qseecom_clients_lock);
static struct qcom_tzmem_pool *qcom_qseecom_pool;
static struct qcom_tzmem_pool *qcom_qseecom_ta_pool;

int qcom_qseecom_client_lookup(const char *app_name, struct qseecom_client **client)
{
	struct qseecom_client *entry;

	if (strcmp(app_name, "keymaster") == 0)
		app_name = "keymaster64";

	*client = NULL;
	mutex_lock(&qcom_qseecom_clients_lock);
	list_for_each_entry(entry, &qcom_qseecom_clients, node) {
		if (strcmp(entry->app_name, app_name) == 0) {
			*client = entry;
			break;
		}
	}
	mutex_unlock(&qcom_qseecom_clients_lock);

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_client_lookup);

int qcom_qseecom_client_add(const char *app_name, u32 app_id, u32 app_arch,
			    struct qseecom_client **client)
{
	struct qseecom_client *entry;

	entry = kzalloc_obj(*entry);
	if (!entry)
		return -ENOMEM;

	entry->app_name = kstrdup(app_name, GFP_KERNEL);
	if (!entry->app_name) {
		kfree(entry);
		return -ENOMEM;
	}
	entry->app_id = app_id;
	entry->app_arch = app_arch;
	entry->dynamic = true;

	mutex_lock(&qcom_qseecom_clients_lock);
	list_add_tail(&entry->node, &qcom_qseecom_clients);
	mutex_unlock(&qcom_qseecom_clients_lock);
	*client = entry;
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_client_add);

void qcom_qseecom_client_remove(struct qseecom_client *client)
{
	if (!client || !client->dynamic)
		return;

	mutex_lock(&qcom_qseecom_clients_lock);
	list_del(&client->node);
	mutex_unlock(&qcom_qseecom_clients_lock);
	kfree(client->app_name);
	kfree(client);
}
EXPORT_SYMBOL_GPL(qcom_qseecom_client_remove);

struct qcom_tzmem_pool *qcom_qseecom_get_tzmem_pool(void)
{
	return qcom_qseecom_pool;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_get_tzmem_pool);

struct qcom_tzmem_pool *qcom_qseecom_get_ta_tzmem_pool(void)
{
	return qcom_qseecom_ta_pool;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_get_ta_tzmem_pool);

struct qseecom_app_desc {
	const char *app_name;
	const char *dev_name;
	u32 app_arch;
};

static void qseecom_client_release(struct device *dev)
{
	struct qseecom_client *client;

	client = container_of(dev, struct qseecom_client, aux_dev.dev);
	kfree(client);
}

static void qseecom_client_remove(void *data)
{
	struct qseecom_client *client = data;

	mutex_lock(&qcom_qseecom_clients_lock);
	list_del(&client->node);
	mutex_unlock(&qcom_qseecom_clients_lock);
	auxiliary_device_delete(&client->aux_dev);
	auxiliary_device_uninit(&client->aux_dev);
}

static int qseecom_client_register(struct platform_device *qseecom_dev,
				   const struct qseecom_app_desc *desc)
{
	struct qseecom_client *client;
	u32 app_id;
	int ret;

	/* Try to find the app ID, skip device if not found */
	ret = qcom_scm_qseecom_app_get_id(desc->app_name, &app_id);
	if (ret) {
		dev_info(&qseecom_dev->dev, "app %s lookup failed: %d\n",
			 desc->app_name, ret);
		return ret == -ENOENT ? 0 : ret;
	}

	dev_info(&qseecom_dev->dev, "setting up client for %s\n", desc->app_name);

	/* Allocate and set-up the client device */
	client = kzalloc_obj(*client);
	if (!client)
		return -ENOMEM;

	client->aux_dev.name = desc->dev_name;
	client->aux_dev.dev.parent = &qseecom_dev->dev;
	client->aux_dev.dev.release = qseecom_client_release;
	client->app_name = desc->app_name;
	client->app_id = app_id;
	client->app_arch = desc->app_arch;

	ret = auxiliary_device_init(&client->aux_dev);
	if (ret) {
		kfree(client);
		return ret;
	}

	ret = auxiliary_device_add(&client->aux_dev);
	if (ret) {
		auxiliary_device_uninit(&client->aux_dev);
		return ret;
	}

	mutex_lock(&qcom_qseecom_clients_lock);
	list_add_tail(&client->node, &qcom_qseecom_clients);
	mutex_unlock(&qcom_qseecom_clients_lock);

	ret = devm_add_action_or_reset(&qseecom_dev->dev, qseecom_client_remove, client);
	if (ret)
		return ret;

	return 0;
}

/*
 * List of supported applications. One client device will be created per entry,
 * assuming the app has already been loaded (usually by firmware bootloaders)
 * and its ID can be queried successfully.
 */
static const struct qseecom_app_desc qcom_qseecom_apps[] = {
	{ "qcom.tz.uefisecapp", "uefisecapp" },
	{ "keymaster64", "keymaster", 2 },
	{ "lockbooter", "lockbooter" },
};

static int qcom_qseecom_probe(struct platform_device *qseecom_dev)
{
	struct qcom_tzmem_pool_config pool_config = {};
	struct qcom_tzmem_pool_config ta_pool_config = {};
	int ret;
	int i;

	pool_config.initial_size = SZ_4K;
	pool_config.policy = QCOM_TZMEM_POLICY_MULTIPLIER;
	pool_config.increment = 2;
	pool_config.max_size = SZ_2M;
	qcom_qseecom_pool = devm_qcom_tzmem_pool_new(&qseecom_dev->dev, &pool_config);
	if (IS_ERR(qcom_qseecom_pool))
		return PTR_ERR(qcom_qseecom_pool);

	ta_pool_config.initial_size = SZ_1M;
	ta_pool_config.policy = QCOM_TZMEM_POLICY_MULTIPLIER;
	ta_pool_config.increment = 2;
	ta_pool_config.max_size = SZ_16M;
	ta_pool_config.dev = &qseecom_dev->dev;
	qcom_qseecom_ta_pool = devm_qcom_tzmem_pool_new(&qseecom_dev->dev,
							&ta_pool_config);
	if (IS_ERR(qcom_qseecom_ta_pool))
		return PTR_ERR(qcom_qseecom_ta_pool);

	/* Set up client devices for each base application */
	for (i = 0; i < ARRAY_SIZE(qcom_qseecom_apps); i++) {
		ret = qseecom_client_register(qseecom_dev, &qcom_qseecom_apps[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static struct platform_driver qcom_qseecom_driver = {
	.driver = {
		.name	= "qcom_qseecom",
	},
	.probe = qcom_qseecom_probe,
};

static int __init qcom_qseecom_init(void)
{
	return platform_driver_register(&qcom_qseecom_driver);
}
subsys_initcall(qcom_qseecom_init);

MODULE_AUTHOR("Maximilian Luz <luzmaximilian@gmail.com>");
MODULE_DESCRIPTION("Driver for the Qualcomm SEE (QSEECOM) interface");
MODULE_LICENSE("GPL");
