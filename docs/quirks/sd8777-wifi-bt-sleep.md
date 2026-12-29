# SD8777 Wi-Fi / Bluetooth: SDIO & ssleep

Tested on `goyawifi` with firmware `14.75.33.p119` (`mrvl/sd8777_uapsta.bin`).

## 320-byte SDIO block size
- `mwifiex` defaulted to the SD8787 block size (256 bytes). A full-size MTU frame then spans 7 blocks (1792 bytes), which jams the SD8777 (pings up to 1444 bytes pass, 1448+ fail).
- `MWIFIEX_SDIO_BLOCK_SIZE` is set to **320 bytes** (matching Marvell's SD8777 driver), resolving the jam (~44 Mbit/s down, ~48 Mbit/s up).

## Sleeping chip repeats its last byte
- CMD52 register reads while the chip is asleep return the last byte the chip sent, which can masquerade as an interrupt or ready status.
- CMD53 data transfers to a sleeping chip break its data path (reads time out after ~5.16 s, writes fail with `-EILSEQ`).
- Both `mwifiex` and `btmrvl` avoid accessing a sleeping card and verify firmware readiness via the two-byte `0xdc` / `0xfe` status sequence.

## Host sleep & wakeup
- Chip GPIO 9 is wired to `GPIO84` (`WLAN_WU_HOST`, open-drain, pull-up, falling edge).
- Wi-Fi stays connected in system sleep and enables wake on unicast packets automatically.
- A packet arriving during suspend is signalled on `DAT1`; `sdhci-pxav3` returns `-EBUSY` so userspace retries suspend.
- Both `mwifiex` and `btmrvl` block suspend while firmware is loading or resetting (~1.5 s), which previously hung the device.
- Bluetooth links drop in sleep and cannot wake the device.
- After a chip reset, `mlan0` and `hci0` are recreated as new devices.

## C2 idle note
C2 CPUidle is enabled by default and reduces peak Wi-Fi throughput by ~7–11%.
