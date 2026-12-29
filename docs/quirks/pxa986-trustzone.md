# PXA986 TrustZone: Hardware protections (OP-TEE)

Measured on `goyawifi` (PXA986 A0, [OP-TEE 4.11](https://github.com/samsung-goya/optee-goyawifi), Non-secure Linux 7.3).

## What the hardware protects

| Resource | Behavior |
| :--- | :--- |
| Warm reset vector (`CIU+0xd8`) & scratch (`CIU+0xe8`) | Non-secure writes are ignored; Linux cannot boot a core into Secure world |
| Core config (`CIU+0xd0` / `+0xe0`) | Non-secure writes are ignored; bits 24/23 disable secure invasive debug and trace until reset (survives `D2`) |
| DDR firewall (`DMCU+0x120..0x12c`) | Blocks Non-secure **CPU** access once `CIU_MC_CONF` (`CIU+0x40`) bit 3 is cleared and rules are locked (survives `D1p`, `D1`, `D2`, CPU1 hotplug). **DMA is not blocked** |
| Fuses (`0xd4201400`) | Readable from Non-secure Linux (chip ID is unique, not secret) |
| `CIU+0x5c` | `AXI2MC_CTRL` on PXA986 (not `SYSSEC_CTRL` as on PXA1088) |

## DDR firewall & DMA caveat
- OP-TEE fences its 8 MiB region at boot, locks the DMCU rules, and clears `CIU+0x40` bit 3 (which S-Boot leaves set). Non-secure CPU reads return zeros and writes are dropped.
- **PDMA bypasses the firewall:** the PDMA engine is treated as Secure regardless of who programs it (secure DMA channels only exist on PXA1088).
- Production configs disable `/dev/mem`, loadable modules, `kexec`, and `kprobes`, so root alone has no direct way to program DMA; a compromised kernel or replaced `boot.img` can still reach OP-TEE RAM.
- Secure storage rollback detection lasts only until reboot (RPMB is unavailable).
