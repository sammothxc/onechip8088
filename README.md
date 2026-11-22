# onechip8088

A soft 8088 PC/XT for the OneChipBook-12 (Altera Cyclone I EP1C12). Its first job is booting
[ELKS](https://github.com/ghaerr/elks).

**Status:** M1 (probe bitstream): debug bridge and SDRAM working on hardware. [PLAN.md](PLAN.md) has the architecture, resource budgets, milestones
and open questions.

| Path | Contents |
|---|---|
| `PLAN.md` | Architecture, budgets, milestones, risks |
| `esp/` | ESP-01S firmware: a Wi-Fi TCP↔UART bridge to the FPGA, with OTA updates |
| `docs/vm-setup.md` | Quartus VM: second virtiofs share, remote builds |
| `rtl/` | Verilog-2001 sources (PLL, UART, FIFO, test tops) |
| `quartus/linktest/` | M0 bitstream: find the ESP UART, echo, baud trials |
| `quartus/probe/` | M1 bitstream: debug bridge + SDRAM controller |
| `docs/link-protocol.md` | Host↔FPGA framing and debug-bridge operations |
| `sim/` | Icarus testbenches (`make -C sim`), including a timing-checking SDRAM model |
| `host/linktest.py` | Host side of the link test, through the ESP bridge |
| `host/ocb.py` | Debug-bridge client: ping, read/write/load/dump SDRAM, memtest, baud |
| `host/fpga.py` | Build and flash in the VM over ssh (plus the Blaster release) |

Planned directories:
- `fw/`: BIOS configuration and the INT 13h option ROM.
- `host/ocbd`: the host daemon.

Board lessons from the earlier bring-up stages (video, keyboard, audio, SD card, UART) live in
`~/win10/onechipbook-dev`. The main notes file is `06-uart/progress.md`.
