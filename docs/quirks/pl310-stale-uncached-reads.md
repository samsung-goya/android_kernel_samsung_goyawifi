# PL310 L2 Cache: Stale Uncached Reads

## Problem
The CPU can read old contents from memory mapped as uncached or write-combined after a device (such as the GPU or another DMA master) has written to it, even though the data in RAM is correct.

By default, the PL310 treats normal non-cacheable reads as cacheable non-allocating reads, so they can hit a stale line already in L2 (for example, prefetched through the kernel's cached linear mapping of the same page).

## What Was Observed
Testing on `goyawifi` (GPU clearing a write-combined buffer, CPU reading it back):
- 55 of 180 buffers returned stale pixels in 32-byte blocks within the first few lines of a 4 KiB page.
- Waiting 200 ms did not resolve it; evicting L2 by reading 4 MiB of other memory reduced failures to 0 of 180.

## Resolution
`arm,shared-override;` is set in the `l2` node of `arch/arm/boot/dts/marvell/pxa988.dtsi`. `AUX_CTRL` changes from `0x76850001` to `0x76c50001`, reducing stale reads to **0 of 180**.
