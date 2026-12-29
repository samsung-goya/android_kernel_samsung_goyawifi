# Hardware support

`goyawifi` is powered by the Marvell **PXA986** (PXA988 family) dual-core ARM Cortex-A9 SoC.

## Subsystem Status

| Subsystem | Hardware | Driver / Notes |
| :--- | :--- | :--- |
| **CPU & Cache** | Dual-core Cortex-A9 @ up to 1205 MHz, PL310 L2 | SMP, TWD timers, CPUFreq, HW DVC (`pxa988-dvc`), `arm,shared-override` enabled on L2 |
| **Power Management** | APMU / MPMU / `mmp-wakeupgen` | CPUidle (`C1`/`C2`/`D1p`/`D1`), `s2idle`, suspend-to-RAM (`D2`), APMU power domains (`pxa988-power-controller`), DDR devfreq (`312`/`533` MHz) |
| **Thermal** | PXA988 DROTS + PMIC board/battery thermistors | `pxa988-thermal`, `generic-adc-thermal` |
| **Display** | `1024×600` @ 60.1 Hz LVDS panel + QuickLogic VX5B3D DSI-to-LVDS bridge | Native atomic KMS `mmp-drm` (`primary` graphics + `overlay` planar YUV420/YVU420 plane with HW scaler & CSC), seamless bootloader handoff, `drm_panic` QR screen |
| **GPU** | Vivante GC1000 rev `0x5037` (2D + 3D) | Mainline `etnaviv` @ 624 MHz core / 416 MHz AXI |
| **VPU** | Chips&Media CODA7542 @ 416 MHz | Mainline `coda-vpu` (H.264/MPEG-2/MPEG-4/JPEG decode, H.264/MPEG-4/JPEG encode, direct-DPB zero-copy DMABUF, IRAM IP/DBK) |
| **Camera** | Marvell CCIC0 (CSI-2) + Siliconfile SR200PC20M | `mmp-camera` + `sr200pc20m` rear camera |
| **Audio** | Marvell 88PM805 codec + 88PM822 headset + SSP1/SQU | ASoC `simple-audio-card` with exact 44.1 kHz I2S clocking |
| **Wi-Fi / Bluetooth** | Marvell Avastar 88W8777 (SDIO) | `mwifiex_sdio` + `btmrvl_sdio`, Host Sleep + `WLAN_WU_HOST` wake on unicast |
| **GPS** | Marvell Dubhe GNSS (UART) | `gnss-dubhe` |
| **Touchscreen & Keys** | Zinitix BT532 touch + touchkeys, GPIO volume/home keys | `zinitix`, `gpio-keys`, `88pm80x-onkey` |
| **Sensors** | Bosch BMA254 accelerometer | `bmc150-accel-i2c` |
| **PMIC, Battery & Charger** | Marvell 88PM822 PMIC + GPADC, Summit SMB328 charger, Richtek RT8973A MUIC | Regulators, RTC + wakealarm + nvmem, fuel gauge battery model, temperature-limited charging (3–50 °C) |
| **Storage** | eMMC (SDH2), microSD (SDH0) | `sdhci-pxav3` |
| **USB** | ChipIdea USB2 + PXA988 40LP PHY | Device/gadget mode only (silicon lacks Host mode); PHY/clock gated when unplugged |
| **Watchdog & Reboot** | PXA988 PMU watchdog + 88PM822 poweroff | Always-on watchdog support, S-Boot recovery reboot handling |
| **OP-TEE (Optional)** | TrustZone via `pxa986-samsung-goyawifi-optee.dtb` | [optee-goyawifi](https://github.com/samsung-goya/optee-goyawifi) — PSCI sleep, L2 enable through OP-TEE, DDR firewall for Secure world |

## Required Firmware

| Component | Firmware Path | Notes |
| :--- | :--- | :--- |
| **Wi-Fi / BT (SD8777)** | `mrvl/sd8777_uapsta.bin` | Built-in drivers request firmware ~0.5 s after boot; place in initramfs/ramdisk |
| **VPU (CODA7542)** | `mrvl/coda7542_fw.bin` (or `vpu/vpu_fw_coda7542.bin`) | Tested with firmware `0.9.102` |
| **GPS (Dubhe GNSS)** | `mrvl/gps-dubhe.bin` | Loaded over UART by `gnss-dubhe` |

See [`docs/blobs/`](blobs/) for the pre-built firmware files and licensing terms.
