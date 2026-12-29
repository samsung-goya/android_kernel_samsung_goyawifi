# `mmp-drm` Video Overlay: Planar YUV420 / YVU420 Only

## Problem
On `goyawifi`, the LCD controller's video overlay plane (`plane-1`, `CFG_DMA_ENA`) corrupts every packed pixel format (`XRGB8888`, `XBGR8888`, `RGB565`, `BGR565`, `UYVY`, `YUYV`) and displays `NV12` as solid green. Only planar `YUV420` (`YU12`) and `YVU420` (`YV12`) scan out cleanly. The primary (graphics) plane works cleanly for RGB formats.

## What Was Observed
- Of every 4 KiB of packed pixels fetched from the top of the plane, the last 1 KiB displays as a single frozen pixel while the buffer in RAM remains intact.
- It follows bytes fetched rather than memory addresses or pitch.
- Likely cause: packed mode appears to combine the Y, U, and V FIFOs into a 4 KiB buffer where the final 1 KiB quarter does not function in packed mode.

## Resolution
`mmp_overlay_formats[]` in `drivers/gpu/drm/mmp/mmp_plane.c` advertises only `DRM_FORMAT_YUV420` (`YU12`) and `DRM_FORMAT_YVU420` (`YV12`). RGB layers belong on the primary plane.
