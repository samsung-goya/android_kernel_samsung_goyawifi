# PXA986 USB Controller: Device-Only Silicon (`dr_mode = "peripheral"`)

## Problem
Switching the PXA986 ChipIdea USB2 controller (`0xd4208000`) on `goyawifi` to `dr_mode = "otg"` fails with:

```
ci_hdrc ci_hdrc.0: doesn't support host
```

## Hardware Verification
- `CAP_DCCPARAMS` (`0xd4208124`) reads `0x00000090` (`DCCPARAMS_DC = 1`, `DCCPARAMS_HC = 0`, `DEN = 16`).
- `OP_USBMODE` (`0xd42081a8`) reads `0x00000012` (`USBMODE_CM_DC = 0x2`), and writes attempting to set Host mode (`USBMODE_CM_HC = 0x3`) read back `0x00000012`, confirming `CM` bit 0 is hardwired to `0` (Device-only) in silicon.
- Although `extcon-rt8973a` detects OTG ID-grounded cables and `smb328` can boost 5 V, the USB controller cannot enumerate Host peripherals.

## Resolution
Keep `&usb` set to `dr_mode = "peripheral"`. When no cable is connected, the PXA988 USB2 PHY and clock are powered off via the 88PM80x VBUS extcon.
