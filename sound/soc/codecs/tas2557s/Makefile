# SPDX-License-Identifier: GPL-2.0
snd-soc-tas2557s-y := tas2557-core.o tas2557-regmap.o tas2557-codec.o
obj-$(CONFIG_SND_SOC_TAS2557_STEREO) += snd-soc-tas2557s.o

# The parts of TI's driver to build, as HTC's configuration selected them
ccflags-y += -DCONFIG_TAS2557_REGMAP_STEREO -DCONFIG_TAS2557_CODEC_STEREO -DCONFIG_HTC_AUD_OCM
