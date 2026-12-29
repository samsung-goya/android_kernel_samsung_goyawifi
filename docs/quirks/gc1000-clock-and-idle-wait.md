# GC1000 clock rate & FE idle wait

## Problem
1. **Unrequested APMU divider:** After boot, `APMU_GC` (`0xd42828cc`) reads `0x00021000` (source `pll1_416`, both dividers = 2), which Linux reports as 208 MHz. Because neither S-Boot nor the kernel previously toggled the frequency-change request bits (bit 15 core, bit 16 bus), the dividers were inactive and the GPU actually ran at 416 MHz. If thermal throttling later stepped the clock down and back up with a request, the GPU would get stuck at 208 MHz until reboot.
2. **64-clock FE `WAIT` unit:** On this GC1000, the FE `WAIT` instruction counts in units of 64 core clocks rather than single clocks. `etnaviv` calculated the wait assuming single clocks (~1–2 ms idle wake latency at full speed, and an inverted shift when throttled stretched empty-job wake latency up to ~20 ms at quarter speed).

## Resolution
- `arch/arm/boot/dts/marvell/pxa988.dtsi` (`gpu` node): `assigned-clocks` / `assigned-clock-rates` explicitly set **624 MHz core / 416 MHz bus**, triggering the APMU frequency-change request so `etnaviv` sees the real full rate at probe.
- `drivers/gpu/drm/etnaviv/etnaviv_gpu.c` (`etnaviv_gpu_update_clock()`): computes the wait as `base_rate_core >> (21 + freq_scale)` (~0.14 ms median empty-job latency at 624 MHz).

## Voltage & power note
Stock DVFS uses VL1 for 416 MHz and VL2 for 624 MHz. Because `pxa988-dvc-regulator.c` currently raises every request above VL0 to VL3 (1.2875 V), the GPU runs at VL3 in both cases and 624 MHz draws essentially the same battery power as 416 MHz for the same frame rate. If that voltage floor is ever removed, re-test 624 MHz stability at VL2.
