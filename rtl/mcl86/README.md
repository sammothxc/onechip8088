# MCL86 (vendored)

The 8088 core by Ted Fried, MicroCore Labs. MIT license (the full text is in each file's header).

| File | Upstream (MicroCoreLabs/Projects, `MCL86/Core`) |
|---|---|
| `eu.v` | `eu.v`, unmodified (Revision 3.0, 2025-09-29) |
| `biu_min.v` | `biu_min.v`, unmodified |
| `ucode_v4.hex` | `MCL86_Microcode_Xilinx_Version_4.coe`, the same 4096 words as one hex word per line |
| `eu_rom.v` | ours: inferred-ROM replacement for the Xilinx `EU4Kx32` core |

Upstream commit `fc24eab83d18fc10e5b994fbb44e86321a6eed2c` (2025-10-05). Git blob hashes of
`eu.v`, `biu_min.v` and the `.coe` were checked against that tree when copied.

Keep `eu.v` and `biu_min.v` unmodified, so upstream fixes can be diffed in. Put our changes in
wrapper modules.
