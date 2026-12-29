# Linux Kernel for `goyawifi`

Mainline-based Linux kernel (built on Android Common Kernel `android18-7.3` / Linux 7.3) for **`goyawifi`** (Marvell PXA986/PXA988).

> This file lives in `.github/README.md` so GitHub displays it ahead of the upstream ACK root `README.md` without touching upstream files or causing merge conflicts.

## Overview

- **Target:** `goyawifi` (Marvell PXA986/PXA988, dual-core Cortex-A9 @ 1.2 GHz, 1 GB RAM)
- **Defconfig:** `arch/arm/configs/pxa988_defconfig`
- **Device Trees:**
  - `arch/arm/boot/dts/marvell/pxa986-samsung-goyawifi.dtb` (standard S-Boot)
  - `arch/arm/boot/dts/marvell/pxa986-samsung-goyawifi-optee.dtb` (booted via [OP-TEE](https://github.com/samsung-goya/optee-goyawifi))

## Quick Build

```bash
make O=out ARCH=arm CROSS_COMPILE=arm-linux-gnu- pxa988_defconfig
make O=out ARCH=arm CROSS_COMPILE=arm-linux-gnu- -j"$(nproc)" zImage dtbs
```

## Documentation

- [**Hardware Support**](../docs/hardware.md) — Supported SoC blocks, peripherals, power management, and required firmware
- [**Building**](../docs/building.md) — Kernel & DTB build instructions and appended-DTB packaging
- [**Userspace Notes**](../docs/userspace.md) — Mesa `kmsro` override, display/VPU format selection, and firmware placement
- [**Firmware Blobs**](../docs/blobs/) — Pre-built VPU, Wi-Fi/BT, and GPS firmware binaries with licensing terms
- [**Hardware & Silicon Quirks**](../docs/quirks/) — Individual notes on SoC, GPU, display, VPU, USB, Wi-Fi/BT, and TrustZone quirks
