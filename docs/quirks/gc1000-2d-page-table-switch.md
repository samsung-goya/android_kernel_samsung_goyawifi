# GC1000 2D Pipe: Page Table Switch Ignored & 2D Behavior

## Problem
On `goyawifi`'s Vivante GC1000 (rev `0x5037`), when a GPU job follows a 2D job from another process, it can draw into the **previous** process's memory (or freed kernel memory).

`etnaviv_buffer_queue()` loads the new page table address (`VIVS_MMUv2_CONFIGURATION`) before selecting the pipe. This core ignores the MMUv2 load while the 2D pipe is selected. 3D-only workloads never trigger it, so Mesa alone is unaffected.

## Resolution
`etnaviv_buffer_queue()` now selects the 3D pipe before loading `VIVS_MMUv2_CONFIGURATION` on MMUv2 cores that have both pipes, including when the current pipe is unknown (such as after suspend).

## 2D Features & Behavior (For Userspace)
Feature words: `e0286eed e9799eff be13b2d9 ca114080 0e0100a1 00000000`.

- **Present:** 2D pipe, PE20, YUV420 scaler, fast scaler, A8 target, dither, YUV standard select, MMUv2.
- **Absent:** multi-source blit, 2D tiling, `NEW_2D`, linear PE, 2D fast clear source.
- **Never use the destination rotation field of `ROT_ANGLE`:** it hangs the GPU.
- **Blending does not wait for earlier draws:** emit a `PE2D` flush and stall between overlapping draws and blends.
- **Registers persist across jobs and processes:** even a plain clear obeys leftover `GLOBAL_SRC_COLOR` and `COLOR_MULTIPLY_MODES`.
- **`RGBX8888` and `BGRX8888` do not work as sources:** the unused byte is filled with 255 before channel reordering, corrupting red or blue. Use `XRGB8888` or `XBGR8888`.
- **Filter blits (scaling & YUV):**
  - Writing `DE_VR_CONFIG` starts a single-axis pass and ignores the clip rectangle.
  - A pass must not write to a 64-byte cache line it also reads from (align scratch buffers to 64 bytes).
  - YUV is converted to RGB in limited range (Y 16–235, U/V 16–240) before filtering; chroma is not interpolated.
  - Chroma pitch registers are ignored: `NV12` uses Y pitch and `YV12` uses half Y pitch (requiring Y pitch to be a multiple of 32 for 16-byte chroma alignment).
  - Plain `BIT_BLT` cannot read YUV (writes zeros).
  - Emit a `PE2D` flush and stall between 4:2:0 passes, or the engine reuses stale cached chroma from the previous pass even when reading a different buffer.
  - Planar 4:2:0 with a 16-byte Y pitch produces wrong chroma for 1–2 px wide regions (32+ bytes works).
