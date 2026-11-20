// SPDX-License-Identifier: GPL-2.0-only

#include <linux/dma-heap.h>
#include <linux/fcntl.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/ion.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/uaccess.h>

static int ion_legacy_alloc(unsigned long arg)
{
	struct ion_allocation_data req = {};
	struct dma_heap *heap;
	int fd;
	int ret = 0;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	if (!req.len)
		return -EINVAL;

	heap = dma_heap_find("system");
	if (!heap)
		return -ENODEV;

	fd = dma_heap_bufferfd_alloc(heap, req.len, O_RDWR | O_CLOEXEC, 0);
	dma_heap_put(heap);
	if (fd < 0)
		return fd;

	req.handle = fd;
	if (copy_to_user((void __user *)arg, &req, sizeof(req))) {
		close_fd(fd);
		ret = -EFAULT;
	}

	return ret;
}

static int ion_legacy_dup_fd(int oldfd)
{
	struct file *file;
	int newfd;

	file = fget(oldfd);
	if (!file)
		return -EBADF;

	newfd = get_unused_fd_flags(O_CLOEXEC);
	if (newfd < 0) {
		fput(file);
		return newfd;
	}

	fd_install(newfd, file);
	return newfd;
}

static int ion_legacy_map_share(unsigned long arg)
{
	struct ion_fd_data req = {};
	int fd;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	fd = ion_legacy_dup_fd(req.handle);
	if (fd < 0)
		return fd;

	req.fd = fd;
	if (copy_to_user((void __user *)arg, &req, sizeof(req))) {
		close_fd(fd);
		return -EFAULT;
	}

	return 0;
}

static int ion_legacy_free(unsigned long arg)
{
	struct ion_handle_data req = {};

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	close_fd(req.handle);
	return 0;
}

static int ion_legacy_import(unsigned long arg)
{
	struct ion_fd_data req = {};
	int fd;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	fd = ion_legacy_dup_fd(req.fd);
	if (fd < 0)
		return fd;

	req.handle = fd;
	if (copy_to_user((void __user *)arg, &req, sizeof(req))) {
		close_fd(fd);
		return -EFAULT;
	}

	return 0;
}

static long ion_legacy_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	switch (cmd) {
	case ION_IOC_ALLOC:
		return ion_legacy_alloc(arg);
	case ION_IOC_FREE:
		return ion_legacy_free(arg);
	case ION_IOC_MAP:
	case ION_IOC_SHARE:
		return ion_legacy_map_share(arg);
	case ION_IOC_IMPORT:
		return ion_legacy_import(arg);
	case ION_IOC_SYNC:
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct file_operations ion_legacy_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ion_legacy_ioctl,
};

static struct miscdevice ion_legacy_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &ion_legacy_fops,
	.mode = 0666,
};

static int __init ion_legacy_init(void)
{
	return misc_register(&ion_legacy_device);
}
module_init(ion_legacy_init);

static void __exit ion_legacy_exit(void)
{
	misc_deregister(&ion_legacy_device);
}
module_exit(ion_legacy_exit);

MODULE_DESCRIPTION("Legacy ION userspace interface backed by dma-buf heaps");
MODULE_LICENSE("GPL");
