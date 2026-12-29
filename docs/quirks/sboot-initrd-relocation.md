# S-Boot low-RAM initrd relocation (`linux,initrd-relocate-addr`)

## Problem
On `goyawifi` (PXA986), Samsung's stock S-Boot bootloader has three quirks when booting an Android `boot.img` with an appended DTB:

1. **`zImage` load address vs. DRAM base:** Physical DRAM starts at `0x00000000`, but S-Boot loads `zImage` at `0x10008000`. With `CONFIG_AUTO_ZRELADDR=y` and `CONFIG_ARM_APPENDED_DTB=y`, `arch/arm/boot/compressed/head.S` computes `PHYS_OFFSET = 0x10000000`.
2. **Low-RAM `initrd` placement:** Regardless of the `ramdisk_addr` in the `boot.img` header (`0x11000000`), S-Boot loads the external ramdisk at `0x01100000` with a fixed 16 MiB span (`0x01100000..0x02100000`), which lies **below `PHYS_OFFSET`**. `reserve_initrd_mem()` rejects any initrd outside `memblock.memory`.
3. **`ATAG_CMDLINE`-only `initrd=`:** S-Boot ignores the `boot.img` command line and does not pass `ATAG_INITRD2`; instead it only passes `initrd=0x01100000,16m` inside `ATAG_CMDLINE`.

## Resolution
The fix is FDT-driven and confined to two files:

- `arch/arm/boot/dts/marvell/pxa986-samsung-goya.dtsi` (`/chosen`):
  ```dts
  linux,initrd-relocate-addr = <0x18000000>;
  ```
- `arch/arm/boot/compressed/atags_to_fdt.c`:
  - Checks `/chosen/linux,initrd-relocate-addr`; if absent, runs the unmodified upstream code path.
  - When present, parses `initrd=<start>,<size>` from `ATAG_CMDLINE` (or `ATAG_INITRD` / `ATAG_INITRD2`), copies the initrd to `reloc_addr` if `start < reloc_addr`, populates `/chosen/linux,initrd-start` and `/chosen/linux,initrd-end`, and keeps DTB `/chosen/bootargs`.

## Notes
- `0x18000000..0x19000000` (16 MiB) sits in lowmem above `PHYS_OFFSET`, clear of `fb_mem` (`0x17000000..0x17800000`), `disp_cma` (`0x26000000..0x27ffffff`), and `linux,cma` (`0x38000000..0x3fffffff`).
- Standard `mkbootimg` images work directly. Because S-Boot passes a fixed 16 MiB span, `init/initramfs.c` prints a harmless `Initramfs unpacking failed: invalid magic at start of compressed archive` for leftover bytes after unpacking the cpio archive, then frees the region and boots `/init` normally.
- `linux,initrd-relocate-addr` is a custom DT property, not an upstream binding.
