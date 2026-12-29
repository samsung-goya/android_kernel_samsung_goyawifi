# Building

Requires an `arm` cross-compiler (e.g., `arm-linux-gnu-` or `arm-linux-gnueabihf-`).

```bash
# Configure
make O=out ARCH=arm CROSS_COMPILE=arm-linux-gnu- pxa988_defconfig

# Build zImage and DTBs
make O=out ARCH=arm CROSS_COMPILE=arm-linux-gnu- -j"$(nproc)" zImage dtbs
```

## Outputs

- Kernel: `out/arch/arm/boot/zImage`
- Standard DTB: `out/arch/arm/boot/dts/marvell/pxa986-samsung-goyawifi.dtb`
- OP-TEE DTB: `out/arch/arm/boot/dts/marvell/pxa986-samsung-goyawifi-optee.dtb` (for [optee-goyawifi](https://github.com/samsung-goya/optee-goyawifi))

## Appended DTB

`pxa988_defconfig` enables `CONFIG_ARM_APPENDED_DTB` and `CONFIG_AUTO_ZRELADDR`. Concatenate the DTB onto `zImage` before packing a `boot.img`:

```bash
cat out/arch/arm/boot/zImage \
    out/arch/arm/boot/dts/marvell/pxa986-samsung-goyawifi.dtb \
    > out/zImage-dtb
```

Standard `mkbootimg` images work directly with S-Boot; see [quirks/sboot-initrd-relocation.md](quirks/sboot-initrd-relocation.md) for how the ramdisk is relocated at boot.
