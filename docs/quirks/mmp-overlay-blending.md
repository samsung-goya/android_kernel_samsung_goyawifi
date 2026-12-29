# `mmp-drm` Video Overlay: UI Blending

## Hardware Behavior
`LCD_SPU_DMA_CTRL1` (`0x194`) controls blending between the video overlay and the primary graphics plane:

| `DMA_CTRL1[17:16]` | `DMA_CTRL1[15:8]` | Result |
| :--- | :--- | :--- |
| `2` | `255` | Video on top |
| `2` | `0` | UI on top, opaque |
| `1` | unused | UI blended over video using the UI's alpha |

Key details:
- **Straight alpha:** The hardware computes `UI × a + video × (1 - a)`. Premultiplied alpha comes out too dark.
- **Video-window scoped:** Alpha only blends over the video rectangle; outside it, UI pixels are shown opaque rather than blended against black.
- **Unused byte on `XRGB8888`:** In mode 1, the fourth byte of `XRGB8888` is still read as alpha.
- **Immediate register latch:** `DMA_CTRL1` takes effect immediately, even mid-refresh. It must be updated between refreshes to avoid single-frame tearing.
- **CSC selection:** `SPU_IOPAD_CONTROL` (`0x1bc`) bit 9 selects BT.709 vs BT.601 (limited range). Bit 8 must remain `0` (setting it washes out the picture).

## Resolution
`mmp-drm` exposes this through standard DRM plane properties (`zpos`, `pixel blend mode`, and `COLOR_ENCODING`). Compositors should supply straight-alpha UI buffers and keep pixels outside the video window opaque.
