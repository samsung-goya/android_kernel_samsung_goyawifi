# CODA7542 VPU quirks & notes

## Registered V4L2 M2M devices

| Device | Function | Input (OUTPUT) | Output (CAPTURE) | Bounds |
| :--- | :--- | :--- | :--- | :--- |
| `/dev/video0` | `coda-jpeg-encoder` | `NV12`, `YU12`, `YV12`, `422P` | `JPEG` | `48×16` – `8192×8192` |
| `/dev/video1` | `coda-jpeg-decoder` | `JPEG` | `NV12`, `YU12`, `YV12`, `422P` | `48×16` – `8192×8192` |
| `/dev/video2` | `coda-video-encoder` | `NV12`, `YU12`, `YV12` | `H264`, `MPG4` | `48×16` – `1920×1088` |
| `/dev/video3` | `coda-video-decoder` | `H264`, `MPG2`, `MPG4` | `NV12`, `YU12`, `YV12` | `48×16` – `1920×1088` |

## Hardware & firmware quirks
- **DDR 533 MHz floor while VPU is active:** Hardware video decode uses very little CPU, so passive `pxa988-ddr` devfreq under `schedutil` can leave DDR at 312 MHz, causing frame drops on 1080p60 High-profile playback with live display + UI. `pxa988-power-controller` votes a 533 MHz DDR PM QoS floor while the VPU power domain is powered on.
- **Direct-DPB vs rotator:** When `rot_mode == 0`, CODA7542 registers V4L2 capture buffers directly as DPB framebuffers (zero-copy, no rotator copy). Enabling hardware rotation or flip falls back to the rotator path.
- **H.264 encoder `48×16` stall:** Encoding H.264 at the `48×16` minimum size stalls on P-frame motion estimation (`48×32` and `64×16` work). `MIN_W=48, MIN_H=16` is kept so decode and JPEG modes remain available.
- **Concurrent BIT JPEG + video decode:** Running BIT JPEG decode or encode simultaneously with active video decoders contends on firmware `0.9.102`'s shared `workbuf` and times out (recovers cleanly). Sequential use and JPEG encode + H.264 encode work cleanly.
- **Unsupported profiles:** H.264 4:2:2, 4:4:4, 10-bit, non-baseline/non-4:2:0 JPEG, and video streams above `1920×1088` are rejected cleanly without wedging the VPU.
- **Driver fixes applied on CODA7542:**
  - Skip CODA960-only `coda_jpeg_decode_header()` on BIT JPEG decoders.
  - Zero `CODA_CMD_DEC_SEQ_START_BYTE` before `SEQ_INIT` (it aliases `ENC_SEQ_SRC_SIZE` and left stale non-zero values after encode sessions).
  - Use `CODA_REG_BIT_WR_PTR` for encoded SPS/PPS header size to avoid 6 bytes of trailing garbage on H.264 PPS.
