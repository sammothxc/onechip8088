# Next186 patches

onechip8088's changes to the Next186 core (Nicolae Dumitrache, LGPL-2.1-or-later, like these
patches). `tools/fetch_next186.sh` fetches the pinned core into `rtl/ext/next186` and applies
them in order.

- `01-esc-nop.patch`: ESC opcodes (D8h-DFh) do nothing, as on an 8088 without an 8087, instead of
  trapping to INT 7 with the ESC instruction as the return address. The BIOS's 8087 detection
  otherwise loops forever.
- `02-flags-8086.patch`: pushed FLAGS have bits 12-15 and 1 set and bits 3 and 5 clear, as on an
  8086/80186. With them clear, software (ELKS's setup) takes the CPU for an 80286 and assumes PC/AT
  hardware (a second 8259, CMOS, LOADALL).
