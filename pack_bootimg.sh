#!/usr/bin/env bash
#
# Pack ACK Mainline (Android 17) Boot Image for HTC U12+ (SDM845)
#

set -eo pipefail

KERNEL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${KERNEL_DIR}"

MKBOOTIMG="/NAS/Data/Development/Android_Development/LineageOS/system/tools/mkbootimg/mkbootimg.py"
RAMDISK="/home/Wacke/.gemini/antigravity/brain/5a277b16-49ba-42f8-8163-8ad6f20a1715/scratch/unpack_test/ramdisk"
IMAGE_GZ="${KERNEL_DIR}/arch/arm64/boot/Image.gz"
DTB="${KERNEL_DIR}/arch/arm64/boot/dts/qcom/sdm845-htc-ime.dtb"
OUT_DIR="${KERNEL_DIR}/out"

mkdir -p "${OUT_DIR}"

if [ ! -f "${IMAGE_GZ}" ]; then
    echo "[-] Error: ${IMAGE_GZ} does not exist. Run ./build_ime.sh first." >&2
    exit 1
fi

if [ ! -f "${DTB}" ]; then
    echo "[-] Error: ${DTB} does not exist. Run ./build_ime.sh first." >&2
    exit 1
fi

echo "[+] Creating Image.gz-dtb..."
cat "${IMAGE_GZ}" "${DTB}" > "${OUT_DIR}/Image.gz-dtb"

CMDLINE="androidboot.configfs=true androidboot.hardware=qcom androidboot.usbcontroller=a600000.dwc3 loop.max_part=7 lpm_levels.sleep_disabled=1 console=ttyMSM0,115200n8 earlycon earlycon=qcom_geni,0x00a84000 androidboot.console=ttyMSM0 ignore_loglevel no_console_suspend printk.devkmsg=on clk_ignore_unused pd_ignore_unused androidboot.force_normal_boot=1 androidboot.boot_devices=soc@0/1d84000.ufshc,soc/1d84000.ufshc"

OUTPUT_IMG="${OUT_DIR}/boot_ack_android17.img"

echo "[+] Packaging ${OUTPUT_IMG}..."
python3 "${MKBOOTIMG}" \
    --header_version 1 \
    --os_version 15.0.0 \
    --os_patch_level 2026-09 \
    --kernel "${OUT_DIR}/Image.gz-dtb" \
    --ramdisk "${RAMDISK}" \
    --pagesize 0x00001000 \
    --base 0x00000000 \
    --kernel_offset 0x00008000 \
    --ramdisk_offset 0x01000000 \
    --second_offset 0x00000000 \
    --tags_offset 0x00000100 \
    --board '' \
    --cmdline "${CMDLINE}" \
    --output "${OUTPUT_IMG}"

echo "=========================================================="
echo " Boot Image Packaged Successfully!"
ls -lh "${OUTPUT_IMG}"
echo "=========================================================="
