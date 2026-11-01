#!/usr/bin/env bash
#
# Build script for HTC U12+ (SDM845) on Google ACK android-mainline (Android 17)
# Using Google Official Prebuilt Android Clang (clang-r536225, LLVM 19.0.1)
#

set -eo pipefail

KERNEL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${KERNEL_DIR}"

CLANG_BIN_DIR="/NAS/Data/Development/Android_Development/LineageOS/prebuilts/clang/host/linux-x86/clang-r536225/bin"

if [ ! -f "${CLANG_BIN_DIR}/clang" ]; then
    echo "[-] Error: Android Clang binary not found at ${CLANG_BIN_DIR}/clang" >&2
    exit 1
fi

export PATH="${CLANG_BIN_DIR}:/sbin:/usr/sbin:${PATH}"

ARCH="arm64"
LLVM="${CLANG_BIN_DIR}/"
JOBS="-j4"

echo "=========================================================="
echo " [ACK Android 17] Building HTC U12+ Mainline Kernel"
echo " Toolchain: $("${CLANG_BIN_DIR}/clang" --version | head -n 1)"
echo " Concurrency: ${JOBS}"
echo "=========================================================="

# 1. Build kernel Image, Image.gz, Device Trees and Modules
make ARCH="${ARCH}" LLVM="${LLVM}" ${JOBS} Image Image.gz dtbs modules

# 2. Install Modules and create structure for Android packaging
OUT_MOD_DIR="${KERNEL_DIR}/out/modules"
mkdir -p "${OUT_MOD_DIR}/usr"
ln -sfn ../lib "${OUT_MOD_DIR}/usr/lib"
make ARCH="${ARCH}" LLVM="${LLVM}" INSTALL_MOD_PATH="${OUT_MOD_DIR}" modules_install

echo "=========================================================="
echo " Build Completed Successfully!"
echo " Outputs:"
ls -lh arch/arm64/boot/Image 2>/dev/null || true
ls -lh arch/arm64/boot/Image.gz 2>/dev/null || true
ls -lh arch/arm64/boot/dts/qcom/sdm845-htc-ime.dtb 2>/dev/null || true
echo " Modules generated in: ${OUT_MOD_DIR}"
echo "=========================================================="
