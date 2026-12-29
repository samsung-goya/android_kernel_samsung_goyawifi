# PXA986 GEU: Fuses, Built-in Key (RKEK) & RNG

Measured on `goyawifi` (PXA986 A0) at `0xd4201000` from both OP-TEE and Linux.

## What Was Observed

| Feature | Result |
| :--- | :--- |
| Fuses (`0xd4201400`) | Readable from Linux; used for CPU voltage profiling and chip ID |
| AES-256 ECB | Passes FIPS-197 test vectors from both Secure and Non-secure worlds |
| RKEK (`CONFIG` bit 13) | Produces non-trivial AES output, but **Linux gets the exact same output as OP-TEE** (not a Secure-world secret) |
| RKEK registers (`+0x424..0x440`) | Read as zero from both worlds |
| RNG (`+0x488`) | Only updates after writing `+0x38`; very low entropy (~1,100–1,600 unique values in 8,192 words, compresses to ~40%) |
| `CONFIG` bit 30 | Sticky once the RNG is used; does not block RKEK |

## Resolution
- Only the fuses are used (CPU voltage profile in Linux, chip ID for OP-TEE's unique key).
- Neither the RKEK, the GEU AES engine (no XTS), nor the weak GEU RNG is used.
- **Warning:** `GEU_CONFIG` bits 14–17 burn and lock eFuses — never set them.
