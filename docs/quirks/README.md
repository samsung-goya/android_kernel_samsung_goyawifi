# Hardware & Silicon Quirks (`goyawifi`)

Measured hardware behaviors, silicon limitations, and kernel workarounds for `goyawifi` (Marvell PXA986/PXA988).

| Area | Document | Summary |
| :--- | :--- | :--- |
| **Boot** | [sboot-initrd-relocation.md](sboot-initrd-relocation.md) | S-Boot loads initrd below `PHYS_OFFSET`; relocated via `/chosen/linux,initrd-relocate-addr` |
| **Cache** | [pl310-stale-uncached-reads.md](pl310-stale-uncached-reads.md) | PL310 returns stale L2 lines on uncached reads without `arm,shared-override` |
| **GPU** | [gc1000-2d-page-table-switch.md](gc1000-2d-page-table-switch.md) | GC1000 ignores MMUv2 page-table loads on the 2D pipe, plus 2D/filter-blit behavior |
| **GPU** | [gc1000-clock-and-idle-wait.md](gc1000-clock-and-idle-wait.md) | Unrequested APMU divider reads 208 MHz at 416 MHz actual; 64-clock FE `WAIT` unit |
| **Display** | [mmp-overlay-planar-only.md](mmp-overlay-planar-only.md) | LCD video overlay corrupts packed formats and NV12; restricted to YUV420/YVU420 |
| **Display** | [mmp-overlay-blending.md](mmp-overlay-blending.md) | Straight-alpha UI-over-video blending and vblank update timing |
| **VPU** | [coda7542-vpu.md](coda7542-vpu.md) | CODA7542 firmware/hardware quirks, DDR 533 MHz floor, and supported formats |
| **USB** | [pxa986-usb-device-only.md](pxa986-usb-device-only.md) | ChipIdea USB2 controller is Device-only in silicon (`dr_mode = "peripheral"`) |
| **Wi-Fi / BT** | [sd8777-wifi-bt-sleep.md](sd8777-wifi-bt-sleep.md) | 320-byte SDIO block size, sleeping chip byte-repeat, and Host Sleep wakeup |
| **Security** | [pxa986-trustzone.md](pxa986-trustzone.md) | What PXA986 TrustZone and the DDR firewall protect (and the DMA caveat) |
| **Security** | [pxa986-geu.md](pxa986-geu.md) | GEU fuses, non-secret RKEK, weak RNG, and eFuse burn bits warning |
