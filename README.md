# onechip8088

A soft 8088 PC/XT for the OneChipBook-12 (Altera Cyclone I EP1C12). Its first job is booting
[ELKS](https://github.com/ghaerr/elks).

**Status:** M0 (plumbing). [PLAN.md](PLAN.md) has the architecture, resource budgets, milestones
and open questions.

| Path | Contents |
|---|---|
| `PLAN.md` | Architecture, budgets, milestones, risks |
| `esp/` | ESP-01S firmware: a Wi-Fi TCP↔UART bridge to the FPGA, with OTA updates |
| `docs/vm-setup.md` | Quartus VM: second virtiofs share, remote builds |

Planned directories:
- `rtl/`: Verilog-2001 sources.
- `sim/`: Verilator models.
- `fw/`: BIOS configuration and the INT 13h option ROM.
- `host/`: `ocbd`, the host daemon.
- `quartus/`: Quartus project files.

Board lessons from the earlier bring-up stages (video, keyboard, audio, SD card, UART) live in
`~/win10/onechipbook-dev`. The main notes file is `06-uart/progress.md`.
