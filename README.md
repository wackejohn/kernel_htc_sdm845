# Mainline Linux 7.2 (ACK) Kernel for HTC U12+ (`ime` / SDM845)

Mainline **Linux 7.2 (Android Common Kernel / `ack-android17`)** kernel tree ported for the **HTC U12+ (`ime` / Qualcomm SDM845)** running **AOSP 17 (Baklava)** with **SELinux Enforcing**.

## Highlights

- **Base**: Mainline Linux 7.2 (`ack-ime-android17` branch)
- **Camera**: Spectra 280 (`cam_req_mgr` / ICP / BPS / IPE / CSID / CCI) stack + Sony IMX363, IMX351, Samsung S5K4H9M/S, VL53L0X Laser AF, LC898214XD VCM, LC898123F40 OIS
- **Connectivity & Storage**: Stabilized IPA/GSI modem data path, ath10k Wi-Fi/WoW, DWC3 USB/MTP/DP Alt-Mode, UFS, PN553 NFC (`drivers/nfc/pn553_htc.c`)
- **Audio & Sensors**: WCD934x codec + HTC USonic ANC, SLIMbus, Nanohub Edge Sense, Goodix GF5288 fingerprint, RMI4 touch, volume-key debounce
- **Power & Display**: JDI TD4353 dual-DSI panel, LP855x backlight, PMI8998 fuel gauge / charging / HTC battery driver, QSEECOM legacy TA support
- **Root**: Vendored **KernelSU 3.3.2** (`drivers/kernelsu/`) adapted for Linux 7.2 and non-GKI boot

## Build

```bash
make O=out ARCH=arm64 LLVM=1 htc_ime_defconfig
make O=out ARCH=arm64 LLVM=1 -j$(nproc) Image.gz dtbs modules
```

See [`device_htc_ime`](https://github.com/wackejohn/device_htc_ime) for module packaging (`update_modules.sh`), unified U-Boot + FIT boot image assembly (`pack_boot.sh`), and full AOSP 17 build instructions.
