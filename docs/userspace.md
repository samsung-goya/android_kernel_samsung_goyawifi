# Userspace notes

## Mesa 3D (`etnaviv` + `mmp-drm`)

Display scanout uses the `"mmp"` DRM driver while 3D rendering uses `etnaviv` (Vivante GC1000, `/dev/dri/renderD128`). Upstream Mesa's `kmsro` loader does not include `"mmp"` and falls back to software `llvmpipe` unless overridden.

Set the following in userspace (e.g., `/etc/profile.d/`):

```sh
export MESA_LOADER_DRIVER_OVERRIDE=armada-drm
```

If building Mesa from source, `"mmp"` can be added directly to Mesa's `kmsro` target list instead of using the environment variable.

## Display & video formats

- **`mmp-drm` overlay plane:** Supports planar `YU12` (`DRM_FORMAT_YUV420`) and `YV12` (`DRM_FORMAT_YVU420`) only, with hardware scaling and BT.601/BT.709 CSC. RGB layers belong on the primary plane (`XRGB8888`, `ARGB8888`, `RGB565`, `BGR565`).
- **UI over video blending:** Hardware blending uses **straight alpha** (`UI × a + video × (1 - a)`), not premultiplied alpha, and only blends over the video rectangle. See [quirks/mmp-overlay-blending.md](quirks/mmp-overlay-blending.md).
- **VPU pixel format choice:**
  - Use **`YU12` / `YV12`** when feeding the `mmp-drm` hardware overlay directly.
  - Use **`NV12`** when composing with the Vivante GC1000 2D engine or decoding without the display overlay (faster on both CODA7542 and GC1000 2D).
- **Heavy UI + 1080p video:** Using `RGB565` on the primary plane cuts primary-plane DDR bandwidth in half.

## Firmware placement

- **Wi-Fi / Bluetooth (`mrvl/sd8777_uapsta.bin`):** `mwifiex_sdio` and `btmrvl_sdio` are built in and request firmware ~0.5 s after boot, so the firmware must be present in the initramfs/ramdisk.
- **VPU (`mrvl/coda7542_fw.bin` or `vpu/vpu_fw_coda7542.bin`):** Loaded on demand when a V4L2 codec device (`/dev/video0`–`/dev/video3`) is opened.
- **GPS (`mrvl/gps-dubhe.bin`):** Loaded over UART by `gnss-dubhe` when the GNSS receiver is opened.
- Pre-built firmware files and licensing terms are in [`docs/blobs/`](blobs/).
- **Wi-Fi / BT sleep behavior:** Wi-Fi wakes the device on unicast packets with no extra userspace setup; `sdhci-pxav3` may return `-EBUSY` on suspend if an SDIO interrupt is pending (userspace should retry). Bluetooth links drop in sleep and cannot wake the device.
