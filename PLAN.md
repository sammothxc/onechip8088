# onechip8088: ELKS on the OneChipBook-12

Status: **planning**. Started 2026-11-19.

## Goal

Boot ELKS on the OneChipBook-12. The machine is a soft 8088 PC/XT-compatible system on the board's
Cyclone I EP1C12 FPGA.

- **End state:** power on, BIOS, ELKS from the SD card, with the built-in LCD and keyboard as the console.
- **Way of working:** Claude writes nearly everything (RTL, firmware, tools). The build, flash and test
  loop should run without you, so your time goes to eyes-on-hardware moments and decisions.

## Verdict

ELKS on this board is feasible. Nobody has published an x86 core for the OneChipBook, so we build a
minimal XT. The board has everything ELKS needs:

| ELKS needs | Source |
|---|---|
| 8086-class CPU | MCL86 soft 8088 (MIT license). It is the CPU inside MiSTer's PCXT core. |
| 8253 PIT | ELKS runs channel 0 in mode 2 at 100 Hz (`timer-8254.c`). |
| 8259 PIC | On 8088 builds ELKS keeps the BIOS setup (IRQ0–7 → INT 08h–0Fh). It only touches the mask register and EOI. Reprogramming happens only under `CONFIG_286_PMODE`. |
| Disk access | BIOS INT 13h through `bioshd`, with no kernel changes. Later, a native SPI backend for `ssd-sd.c`. |
| Console | Text memory at B800 plus the 6845 cursor and start-address registers (`console-direct.c`). A serial console also works. |
| Keyboard | XT-style port 60h/61h with IRQ1 (`kbd-scancode.c`). |
| Not needed | DMA, floppy controller, 8042 keyboard controller. |

The tight resource is **block RAM, not logic**. The MCL86 microcode is 4096×32 bits, and bit 31 is never
set, so it needs 31 of the 52 M4K blocks.

## Principles (the "least painful" part)

1. **Two related clocks from one PLL.** The M0 fit test put MCL86's Fmax at 46–48 MHz, so
   64.43 MHz everywhere is out. The PLL makes both clocks from the same 644.3 MHz VCO:
   - **System, ×2 = 42.95 MHz:** CPU, chipset, SDRAM, UART, SPI. Clock enables give exact PC rates:
     /36 = 1.193182 MHz (PIT), /6 = 7.16 MHz, /9 = 4.77 MHz.
   - **Pixel, ×3 = 64.43 MHz:** only the 1024×768 video your earlier stages already use.

   The one crossing is the dual-clock VRAM (plus a few synchronized control bits), and the clocks
   are related, so TimeQuest can still analyze it.
2. **Debug bridge before the CPU.** A hardware block on the Wi-Fi link that can peek and poke memory
   and I/O, hold or reset the CPU, and load firmware. Every later stage is observable from the host.
3. **Simulate first, with the same tools.** The host tools talk to the Verilator model and to the real
   board over the same protocol. Bugs are found where we can see waveforms.
4. **Firmware loads at runtime.** BIOS, option ROM and disk images go into SDRAM over the link.
   Changing them needs no Quartus run.
5. **Reuse proven pieces.** Your stages 02–06, MCL86, the Apple II core's SDRAM timing on this exact
   board, and KF8259/KF8253 as reference models.
6. **Automate Quartus.** You only look at the LCD, type, or swap an SD card when needed.
7. **Headless first.** ELKS gets a console over the link before we depend on video and keyboard. Video
   is cheap here anyway because your text pipeline exists.

## Hardware facts we rely on

| Function | FPGA pins | Notes |
|---|---|---|
| Clock 21.47727 MHz | 28 (CLK0) | Use a 46.561 ns period in the SDC. |
| SDRAM 32 MB (K4S561632E-like: 16-bit, 4 banks, 13 row / 9 col) | CLK 38, CKE 39, CS# 197, RAS# 196, CAS# 195, WE# 194, LDQM 193, UDQM 223, BA 200/201 | |
| SDRAM address A0–A12 | 203 206 207 208 235 234 233 228 227 226 202 225 224 | |
| SDRAM data D0–D15 | 181–188, 222 219 218 217 216 215 214 213 | |
| VGA 6:6:6 | R 95 98 99 100 101 104, G 85–88 93 94, B 77–79 82–84, HS 75, VS 74 | Sync is active-low in every mode on this scaler. |
| PS/2 (keyboard MCU) | CLK 68, DATA 67 | Sends Set 2 codes. |
| SD card (SPI) | SCK 63, MOSI/CMD 64, MISO/DAT0 62, CS/DAT3 65 | DAT1 61 and DAT2 66 are unused. |
| Audio 6-bit DACs | R 115–120; L 105–108, 113, 114 | |
| LEDs | 43–50, plus LED9 on 240 | |
| DIP switches | 53–60 | Physical SW1 = pin 53. ON (up) reads 1. SW3 (pin 55) also drives the LCD scaler's scanline effect (OFF = scanlines), so the design doesn't use it. Plan: SW1 = turbo. |
| FN+R reset (from the MCU, active-low) | 153 | |
| **ESP-01S UART** | **FPGA TX → ESP RXD: 236 (net USBN1). ESP TXD → FPGA RX: 237 (net USBP1).** | 10k pull-downs on both. |
| USB-A port | D+ 239 (USBP2), D− 238 (USBN2) | 33 Ω series resistors. |
| DB9 #1 / #2 (3.3 V GPIO) | #1: 1–7. #2: 8, 11, 12, 13, 14, 15, 16 | DB9 pin 8 is GND, pin 9 is +5 V. Fallback serial link. |
| Configuration | EPCS4 via the Active Serial header only | JTAG is tied off: TCK to GND, TMS/TDI high, TDO not connected. |

> ⚠️ **ESP pins.** `06-uart/uart.qsf` puts the UART on 239/238. Schematic page 17 shows those pins
> going to the USB-A port. The ESP-01S header (P15) is on **236/237**: RXD ← USBN1 ← pin 236, and
> TXD → USBP1 → pin 237. The first bitstream (M0) tests this.

Sources:
- OneChipBook-12 Technical Reference Rev1.0 and its schematic, Rev0.3 on page 17.
- The Apple II core's `.qsf` (a working full pin map).
- `~/win10/onechipbook-dev`.

Cyclone I EP1C12Q240C8 resources:
- 12,060 LEs.
- 52 M4K blocks (239,616 bits, about 26 KB byte-addressable).
- 2 PLLs.
- No hardware multipliers.

## Architecture

```
21.477 MHz ─PLL─┬─ ×2 = 42.95 MHz: system (CPU, chipset, SDRAM, link)
                 └─ ×3 = 64.43 MHz: pixel clock (CGA text renderer only)

 MCL86 8088 ─┬─ SDRAM ctrl/arbiter ───────────────────────────── 32 MB SDRAM
 (+ wrapper) ├─ VRAM 4 KB (BRAM, dual-port) ─ CGA text renderer ─ VGA ─► LCD scaler
             ├─ 8259 PIC ◄─ IRQ0 PIT, IRQ1 keyboard, IRQ4 COM1
             ├─ 8253 PIT ── ch2 + port 61h ─► audio DAC (PC speaker)
             ├─ XT PPI/keyboard ◄─ Set2→Set1 ◄─ ps2_rx ◄─ keyboard MCU
             ├─ COM1 (8250-compatible) ─┐
             ├─ SPI ────────────────────┼─────────────────────────── SD card
             ├─ disk mailbox ───────────┤
             └─ POST latch (port 80h) ──┤
 debug bridge (bus master: peek/poke, CPU reset/hold) ┤
                                   link framer ── UART ≥921.6k ── ESP-01S ~Wi-Fi~ host daemon
```

### Memory map

| Range | Contents |
|---|---|
| 00000–9FFFF | 640 KB RAM in SDRAM |
| B8000–BFFFF | CGA text memory: 32 KB of SDRAM; the display fetches rows from it. |
| C8000–C9FFF | Our INT 13h option ROM, in SDRAM and write-protected after load |
| F0000–FFFFF | BIOS, in SDRAM and write-protected after load |
| Above 1 MB | Free: framebuffers, a later PicoRV32 build, and so on |

### I/O map

| Ports | Device |
|---|---|
| 20–21 | PIC |
| 40–43 | PIT |
| 60–63 | XT PPI subset: keyboard data, port 61h control, config switches |
| 80 | POST code latch, mirrored to the LEDs and readable over the link |
| 3D4/3D5, 3D8, 3D9, 3DA | CRTC subset (cursor, start address, readback), mode, color, status with live retrace bits |
| 3F8–3FF | COM1. Its bytes travel over the link to a PTY on the host. |
| 2B0–2BF | link-disk mailbox (`rtl/chipset/linkdisk.v`). Not 300h: ELKS probes an NE2000 there |
| 2C0–2CF | onechip8088 devices: SPI/SD, ID/turbo/DIP register |
| 00–0F, 81–8F | No DMA. We stub the registers only if the BIOS POST insists. |

### Block RAM budget (52 M4K)

| Use | Blocks |
|---|---|
| MCL86 microcode, 4096×31 | 31 |
| 8×16 font, 256 glyphs (your `vga_8x16.mif`) | 8 |
| 4 KB text VRAM | 8 |
| Spare | 5 |

If it gets tight there are two fallbacks:
- An 8×8 font, line-doubled: frees 4 blocks.
- VRAM moved into SDRAM: frees 8 blocks.

### Logic budget (estimates, except the measured MCL86 row)

| Block | LEs |
|---|---|
| MCL86 EU + BIU (**measured**, M0 fit test) | 1.65K |
| PIC + PIT + PPI/keyboard | ~1–1.5K |
| SDRAM controller and arbiter | ~0.5K |
| CRTC and text renderer | ~0.5K |
| COM1 + framer + debug bridge | ~1K |
| SPI + SD loader | ~0.6K |
| Glue | ~0.5K |
| **Total** | **~5.3–6.3K of 12,060** |

### CPU

- **Version:** MicroCore Labs' **original** plain-Verilog MCL86 (MIT, rev 3.0, 2025-09-29). The MiSTer
  copy is SystemVerilog and adds a second 4K×8 ROM copy (+8 M4K).
- **Bus:** a wrapper turns the minimum-mode BIU into a simple synchronous bus: address, data, read,
  write, I/O versus memory, interrupt acknowledge, ready.
- **Speed:** 4.77 MHz-equivalent or 7.16 MHz, selected by DIP switch. ELKS doesn't care.
- **Fit test (M0, `quartus/mcl86_fit`):**
  - 1,650 LEs for EU + BIU, plus 31 M4K for the microcode (bit 31 is never used).
  - Fmax 48.25 MHz when constrained to 64.43 MHz (fails). At 42.95 MHz it meets timing with
    +1.77 ns slack (Fmax 46.49 MHz, an 8% margin).
  - The worst path is microcode ROM → operand mux → ALU → register file. That's inherent to a
    one-microinstruction-per-clock design, and we keep eu.v unmodified.
  - If a fuller chip eats the 8% margin: run the CPU on a half-rate enable with multicycle
    constraints (21.5 MHz core), or pipeline the ROM output (an eu.v change).
- **Open question for M1:** does the microcode keep up at 6 core clocks per 8088 clock? If not, the
  CPU just runs slower than a real 8088 at that rate, which ELKS tolerates. Measure it with a cycle
  counter in simulation.
- **If it misbehaves:** run the MIT-licensed SingleStepTests/8088 vectors against it in Verilator.
- **Fallbacks:**
  - s80x86: an 80186 core (GPL-3). It's SystemVerilog, so it would need sv2v. Its microcode is much
    smaller.
  - **Next186** (TODO, the user's suggestion 2026-11-22): an 80186-compatible core that isn't
    cycle-accurate but does far more per clock than the microcoded MCL86. ELKS needs neither
    cycle accuracy nor real 8088 bus timing. Its timing loops are calibrated, and it can be
    built for 186 instructions. So Next186 could be the "fast" CPU option, swappable behind the
    same bus wrapper. To check:
    - license;
    - LE count on Cyclone I. It has no DSP blocks, so Next186's hardware multiplier/divider lands
      in logic;
    - whether its bus (built around a cache/SDRAM in the original SoC) fits our arbiter;
    - Fmax at 42.95 MHz.

    Do a fit test like `quartus/mcl86_fit`.

### Chipset

- **Style:** compact Verilog-2001 blocks, each with a testbench, covering what the XT BIOS and ELKS
  actually use.
- **PIC:** ICW1–4 in single mode, the mask register, non-specific EOI, IRR/ISR reads, fixed priority,
  and the interrupt vector.
- **PIT:** three counters with modes 0, 2 and 3, latch, LSB/MSB access. Channel 0 drives IRQ0; channel 2
  is gated through port 61h and drives the audio DAC.
- **PPI:** port 61h with keyboard acknowledge and keyboard reset (inject AAh). Port 62h reports config
  switches: memory size, CGA, zero floppy drives.
- **Reference models:** KF8259/KF8253 from KFPC-XT (SystemVerilog, proven in PCXT). We use them as
  references, or as sv2v drop-ins if ours misbehave.

### Video

- Your 1024×768 pipeline (`timing.v`, `char_rom`, `terminal.v`) renders an 80×25 grid of 8×16 cells,
  which is 640×400 centered. Now also 128×48 full-panel (SW2) and 80×25 stretched to 960×750 (SW4).
- The CGA register subset sits in front of it. Attributes are 16 foreground colors, 8 background
  colors and blink, mapped onto the 6-6-6 DAC.
- **ELKS catch:** for CGA, `console-direct.c` assumes 4 pages (16 KB). With 4 KB of VRAM we either
  patch ELKS to 1 page (its RAM-buffered virtual consoles keep Alt-Fn working) or move VRAM into SDRAM.

### Keyboard

`ps2_rx.v` feeds a Set 2→Set 1 translator: E0 passes through, and F0 becomes the break bit. The
translator feeds the XT interface: port 60h, IRQ1, and the port 61h bit 7 acknowledge.

### Disk

Our INT 13h option ROM (NASM, about 1 KB) presents drive 80h with a fixed geometry. It has two
backends:

- **Link disk (development):** the ROM posts {operation, LBA, count, buffer} to a mailbox. The
  hardware forwards the request to the host daemon, which writes the sectors straight into SDRAM through
  the bridge and sets a done flag. The disk image lives on the host, so rebuilding ELKS and rebooting
  never touches the SD card.
- **SD (standalone):** single-block SPI reads and writes (CMD17/CMD24) from the ROM, using your 05-sdcard
  init sequence: CMD0, CMD8, ACMD41, CMD58, with the SDHC flag.
- **Selection:** the power-up path is SD; `ocb.py boot` takes over for link-disk development.

ELKS uses the stock `bioshd` driver. Later, a native `ssd-sd.c` SPI backend (`spi-onechip.S`) is an
upstreamable ELKS change.

### BIOS

- **Choice:** skiselev/8088_bios (GPL-3, NASM + CMake, maintained, has XT and Book8088 targets).
  Configure it as an XT with no floppy controller or DMA, and patch where POST expects missing hardware.
- **Alternative:** GLaBIOS (GPL-3).
- **POST codes:** port 80h is visible remotely from the first instruction, so we always know where POST
  stopped.

### Firmware storage

- **Development:** the host loads the BIOS and option ROM into SDRAM over the link, then releases CPU
  reset.
- **Standalone:** a hardware loader copies a firmware blob from a reserved high LBA on the SD card into
  SDRAM before releasing reset. It grows out of your `05-sdcard` stage D multi-sector loader. ELKS
  images written to LBA 0 with `dd` stay independent of it.
- **Alternative:** append the BIOS to the EPCS4 after the bitstream (~290 KB used of 512 KB) and read
  it through the ASMI block. More Quartus plumbing, so not preferred.

### Debug link

- **ESP firmware** (`esp/`): a plain TCP↔UART pipe on port 2323, with ArduinoOTA and HTTP `/update`
  for updates. It starts at 115200 baud; we raise it to ≥921,600 with `/baud?set=` once the FPGA side
  is proven. The LED is GPIO2, because on the ESP-01S GPIO1 is UART TX.
- **Framing:** COBS/SLIP-style frames with a channel byte.

  | Channel | Carries |
  |---|---|
  | 0 | Debug bridge |
  | 1 | COM1 |
  | 2 | Disk service |
  | 3 | Events: POST codes, status |

- **Host daemon** (`ocbd`, Python standard library only). It owns the connection and exposes:
  - a CLI: peek, poke, load, reset, hold, and screen (renders VRAM as text);
  - COM1 as a PTY, for `screen` now and `slattach` later;
  - the disk server.
- **Same protocol everywhere:** the daemon connects to the Verilator model over local TCP.
- **Fallback transport:** a 3.3 V USB-TTL adapter on a DB9 port, same protocol.

## Dev loop

- **Edit:** on Linux. Quartus II 11.0 runs in the Win10 VM and reads the files through virtiofs.
- **Build and program:**
  - **Option A (preferred):** OpenSSH Server in the VM. Claude runs `quartus_sh --flow compile` and
    `quartus_pgm -c USB-Blaster -m AS -o "p;<proj>.pof"` over ssh, then reads the reports from the share.
  - **Option B (no networking):** a small PowerShell watcher in the VM runs build or program when a
    request file appears in the share.
- **Programmer access:** the USB-Blaster stays attached to the VM through virt-manager USB redirection.
- **Shared folder:** either add `~/onechip8088` as a second virtiofs share, or keep the project under
  `~/win10`.
- **Simulation:** Verilator on the host, Icarus for small unit tests, GTKWave for waveforms.
- **Your part:** looking at the LCD (or a photo), typing on the built-in keyboard, rare SD card swaps,
  power cycles.

## Milestones

Each milestone ends on real hardware.

**M0: Plumbing.** Mostly your one-time setup.
- VM: ssh or the watcher, USB redirection, shared folder.
- Host: `sudo apt install verilator iverilog gtkwave`. Allow Claude's routine commands.
- ESP: bridge firmware in `esp/`. **Done 2026-11-22:** flashed over the old ElegantOTA, so the
  dongle wasn't needed. It's at `onechip-esp.local`.
- Bitstream: `quartus/linktest`. **Done 2026-11-22:** the ESP is on 236 (TX) / 237 (RX). Echo is
  clean from 115200 up to 2.93 Mbaud.
- Hands-off build and flash: `host/fpga.py`. It also works around the clone Blaster holding the
  FPGA after programming.
- Fit test: **done 2026-11-22**: 1,650 LEs, 31 M4K, Fmax ~47 MHz, hence the 42.95 MHz system
  clock (see CPU).
- *Exit:* Claude can build, flash, and exchange bytes with the FPGA over Wi-Fi with nobody touching
  anything.

**M1: Probe bitstream (no CPU).**
- Debug bridge and framer. **Done 2026-11-22** (`rtl/bridge.v`, `docs/link-protocol.md`,
  `host/ocb.py`).
- SDRAM controller with a memtest. **Done 2026-11-22** (`rtl/sdram.v`): 42.95 MHz, CL2, with a
  180° SDRAM clock on PLL e0. All 32 MB pass the in-FPGA LFSR memtest (7 s). `sim/tb_probe.v`
  runs it against a timing-checking SDRAM model.
- VRAM and CGA text renderer, so the host can write to the LCD. **Done 2026-11-22, confirmed
  on the LCD:**
  - `rtl/video/`: 80×25, 8×16 CP437 font, 640×400 centred on the 64.43 MHz pixel clock (PLL c1),
    CGA palette, blink and cursor.
  - VRAM is 4 KB in an explicit true-dual-port altsyncram. Inferred, Quartus duplicated it.
  - The power-up screen is a test card. The host writes it with `ocb.py text/cls`, and
    `ocb.py screen` reads it back.
- Raw SD sector access over SPI. **Done 2026-11-22:**
  - The bridge has a generic SPI op with a skip mode (`docs/link-protocol.md`). `SdCard` in
    `host/ocb.py` runs the SPI-mode protocol: init, CSD/CID, read, write.
  - The installed card is 1 GB SDSC v1 (Samsung). Write/verify/restore passes.
  - Speed is 24 KiB/s read and 11 KiB/s write at 2 Mbaud, limited by round trips.
- PS/2 capture, LEDs and DIP switches, the POST latch. **Done 2026-11-22:**
  - `ocb.py keys` decodes live keystrokes.
  - The keyboard MCU sends set 2 with `e0` extended keys and typematic repeat. One key (likely
    Fn) sends code `00`.
  - The DIPs read 1 when ON (up) and 0 when OFF (down); SW1 = bit 0. (Corrected 2026-11-22;
    this first said active-low.)
  - The POST register drives the LEDs in LED mode 1; the CPU takes it over in M2/M3.
- **M1 exit met 2026-11-22:** all 32 MB pass memtest, the host draws on the LCD, SD sectors
  read and write, and keystrokes are seen.
- *Exit:* the host passes an SDRAM memtest, draws text on the LCD, reads SD sectors and sees keystrokes.

**M2: 8088 in simulation.**
- MCL86, the wrapper and the chipset in Verilator, with SDRAM, SD and PS/2 models and the same daemon.
- Sequence: BIOS POST, INT 19h, the option ROM, then the link disk boots ELKS with its console on COM1.
- *Exit:* an ELKS shell prompt in simulation. **Met 2026-11-22:**
  - The stock ELKS 0.9.2 `hd32mbr-minix.img` boots over the link disk under Verilator
    (`make -C sim vxt`): BIOS POST, option ROM, MBR, kernel, root mount, `login: root`, `ls`,
    `uname`. About 25 s of PC time, 4 minutes of wall time.
  - CPU: SingleStepTests 7,403/7,700 before the PUSHF/INT microcode patch, which fixes that
    group. Known deviations: AF after MOVS, AAM/AAD partial, divide-overflow pushes, undocumented
    SETMO.
  - Open: the user's bleeding-edge kernel (same partition) hangs in `get_free_buffer` after
    `hda:(0,64512)` on our machine but boots in QEMU. To be investigated.

**M3 status 2026-11-22: ELKS 0.9.2 boots on the real OneChipBook and accepts logins from its
keyboard.**
- `rtl/soc.v` (`quartus/soc`): 5,740 LEs, 50 M4K, timing met at 42.95 MHz.
- `host/ocb.py boot` loads the BIOS and ROM, releases the CPU, serves the link disk and bridges
  COM1. `ocb.py serve` keeps a running PC served. The boot took 268 disk requests.
- Key bug fixed on the way: `biu_sync` let a code prefetch overwrite `BIU_RETURN_DATA` before the
  EU read it, so any memory latency or contention corrupted data loads. `tb_sst` now accepts
  `+waits=N` and passes the same at 0-31 wait states.

**Display 2026-11-22: 128x48 full-panel text works on hardware (DIP SW2 ON at boot).**
- Text memory is SDRAM at B8000-BFFFF (32 KB). A row fetcher copies each text row into a 256-word
  line buffer one row ahead (~27 us of a 331 us row), sharing the arbiter round-robin. The 4 KB
  on-chip VRAM is gone: 44/52 M4K. `tb_soc +vidcheck` compares every displayed cell with SDRAM.
- CRTC R1 > 80 selects 128x48 (1024x768, no border); the BIOS mode set keeps 80x25 centred.
  `fw/sdrom.asm` switches when SW2 is ON (DIP port 2C5h): R1/R6, BIOS data 4Ah/4Ch/84h, and it
  re-lays the POST text. ELKS needs `elks-patches/elks-console-rows.patch` for 48 rows; ELKS
  0.9.3-dev (master a3d49403, stock ibmpc-1440 config, patched) boots to login in 5.1 s from SD.
- The user's own ELKS image hangs because of its .config: master with the stock config boots.
- DIP SW4 (live) stretches 80x25 to 960x750: 12x30 cells, the 8x16 font by nearest neighbour
  (counters, no dividers; `tb_soc +vidcheck` also checks every stretched pixel's cell and font
  position). Confirmed on hardware.
- Next: SW1 = turbo.

**CGA 640x200 graphics + LEDs 2026-12-13.** ELKSWeb (a graphical browser for ELKS) sets BIOS
mode 6 and draws pixels into B8000; the display only had text, so it showed coloured garbage.
- Mode register bit 1 now switches `cga_text` to 640x200 at 1 bpp: foreground = 3D9h bits 3:0 on
  black. It sits on the 80x25 grid (a cell = 1 byte x 8 graphics lines), so it's line-doubled to
  640x400 centred, or stretched to 960x750 with SW4 like text. The row fetcher copies a pair of
  graphics lines per request (40 words from each bank, B8000 and BA000). Modes 4/5 (320x200, 2 bpp)
  aren't decoded. `fw/gfxtest.asm` is a boot-sector test; `tb_soc +frame=out.ppm` dumps the LCD.
- `fw/sdrom.asm`: in 128x48 (SW2) it hooks INT 10h (the BIOS's moves to INT 42h, as on an EGA) and
  puts 128x48 back after a text mode set, so a graphics program can restore the console.
- LEDs: LED1 = Caps Lock (toggles on each Caps Lock release, as ELKS does), LED2 = disk activity
  (SD SPI traffic or a link-disk request, held >= 24 ms). The rest, LED9 included, are off; the
  LED value/mode registers and `ocb.py leds` are gone. Board register 0 reads the two LEDs.

**SD speed 2026-11-24.** `rtl/sd_dma.v` moves a 512-byte block between the SPI bus and memory
(ports 2C8h-2CBh; its writes invalidate the cache like the host's), and the disk ROM uses CMD18/
CMD25 multi-block transfers for requests of more than one sector (falling back to single sectors
on an error); `sim/sdcard_model.v` does multi-block too. On the OneChipBook: 64 KB write 1.0 s
(1.5 s before), 256 KB read 1.49 s (1.6 s). DMA alone gained nothing: Next186's byte loop was
already as fast. Reads are now bound by ELKS's own per-block path (INT 13h, buffers, copies):
a native ELKS SD driver would be the next step there. The card firmware now needs the DMA engine:
both bitstreams have it. The 8 KB cache is Next186-only (MCL86's microcode leaves no room).

**16-bit transfers 2026-11-24.** xt_core takes bus_wide (Next186 only): a memory cycle at an even
address moves a word (m_be 11); the BIU prefetches words and does aligned word accesses in one
cycle. On the OneChipBook: login 1.63 s after kernel start, self-ping 3 ms, 64 KB download 1.09 s
(60 KB/s), 64 KB SD write 1.53 s. 10.9k LEs (90%).

**CPU cache 2026-11-24.** `rtl/cache.v`: 8 KB direct-mapped, 8-byte lines, write-through,
between xt_core and the arbiter (both CPUs); line fills are 4-word SDRAM bursts (new burst mode in
sdram.v, `sim/mem/tb_sdram_burst.v`); the bridge's SDRAM writes invalidate their lines (snoop).
99.9% hits in simulation; a memory access went from 10.2 to 5.9 clocks. Next186 + cache on the
OneChipBook: login 2.62 s after kernel start (MCL86 9.3), ping 13 ms (60), 64 KB download 1.36 s
(4.54), SD write 1.87 s (4.47). 10.8k LEs, 32 M4K. Next: 16-bit transfers (still ~6 clocks per
byte of handshake: BIU, xt_core, cache).

**Next186 on hardware 2026-11-24.** `quartus/soc186` (design ID 3) runs Next186 behind
`rtl/cpu/next186_cpu.v`; `soc` (ID 2) stays MCL86; `make CPU=next186` for simulation. The core is
patched (rtl/ext-patches/next186): ESC opcodes are NOPs (the BIOS's 8087 test looped on INT 7) and
pushed FLAGS look like an 8086's (else ELKS detects a 286 and assumes PC/AT hardware). ELKS: cpu 5,
login 4.15 s after kernel start (MCL86 9.3 s); self-ping 23 ms (60), 64 KB download 2.0 s (4.5),
64 KB SD write 2.4 s (4.5). Still >80% memory-bound on the byte bus: next, a cache in block RAM and
16-bit fetches. 10.5k of 12k LEs.

**CPU speed 2026-11-24: why, and the Next186 plan.** Network and disk throughput are CPU-bound
(ELKS pinging itself takes 60 ms, as long as a ping out through the NIC). `tb_soc +busstat` during
the BIOS POST: 35% of the CPU's time waits on memory (10.4 clocks per byte access), 65% is MCL86
microcode; ~1.5x an XT. A cache alone could give ~1.4x. Next186 (80186-compatible, 1 instruction
per clock when fed; LGPL-2.1+, fetched by tools/fetch_next186.sh into rtl/ext/): fit test
(quartus/next186_fit) 3,190 LEs, no M4K, but ~26 MHz on the EP1C12 (decode -> ALU -> flags), so it
runs on the 42.95 MHz clock with CE at most every other cycle and a 2-cycle multicycle constraint.
Plan: a build switch (CPU_NEXT186; soc186 revision) and a BIU on the existing byte bus for
correctness (CPU tests, ELKS in sim, then hardware), then a 16-bit path and a cache in the 31 M4K
MCL86's microcode frees, for speed.

**Memory 2026-11-23: 736 KB conventional + 238 KB upper memory.** The BIOS is built with
MAX_RAM_SIZE 736 (RAM runs to the CGA text at B8000). Only the disk ROM (C8000-C87FF) and the BIOS
(FC000-FFFFF) are write-protected now; the rest of C0000-FBFFF is RAM, given to ELKS as
`umb=0xC000:0x800,0xC880:0x2780,0xF000:0xC00` (its limit is 3). The boot ROM clears the first
word of every 2 KB from C0000 to F3FFF so the BIOS option ROM scan never finds stale 55AAh.
ELKS: 735K ram, "565+9+238K free"; meminfo shows 815 KB total, with buffers, init, telnetd,
ktcp and ftpd in upper memory. (Before: 639K, 478K free.)
- Beyond 1 MB (the board has 32 MB): an INT 15h block-move device plus a small ELKS change could
  give ELKS's XMS buffers and RAM disk ~31 MB; not done.

**Networking 2026-11-23: NE2000 + ESP NAT, no host.** ELKS's stock ne2k driver runs a
DP8390-compatible card in the FPGA (`rtl/net/ne2k.v`: 300h, IRQ 3, 16-bit as in QEMU; card memory
in SDRAM at 110000h). Its frames are link channel 2; the ESP (firmware 0.2.x) ends that at an lwIP
interface, 10.0.2.2/24, NATed (lwIP NAPT) out through the Wi-Fi station, and forwards TCP 22/23
on onechip-esp.local to ELKS (10.0.2.15). `telnet onechip-esp.local`, ping, DNS and urlget work:
~70 ms pings to 1.1.1.1, a 64 KB download at ~6 KB/s (SLIP: ~75 B/s).
- Receive is cut-through: link_rx's decoded byte stream (dec_*, fend) goes straight into the ring;
  the CRC decides at the end whether the header and CURR are committed. 1.5 KB frames need neither
  the 512-byte frame buffer nor the bridge. The bridge sends the card's frames (B_ETX).
- The link now powers up at 2.045 Mbaud (soc LINK_DIV), the ESP's rate: no host step needed.
- Bugs found on the way: the PC reset dropped the card's queue mid-frame and hung the bridge (the
  card now always ends a started frame; its memory port finishes in-flight accesses); ESP frames
  from the card had no 802.11 headroom and the SDK wrote before the buffer (exception 29), fixed
  with PBUF_RAW_TX; ESP heap trimmed to ~28 KB free. ESP safe mode (no router after a crash)
  kept OTA working through both crashes.
- `sim/net/tb_ne2k.v` replays ELKS's driver sequences, incl. a reset mid-transmit.
- `ept list` works on the OneChipBook (fetches ept-repo.com over the NIC). The ept baked into images
  was broken: the build wrapper forced -L to the top-level elkslibc, so -mregparmcall builds linked
  the stack-argument libc and every libc call read garbage (no output, rc 1). tools/elks-cc picks
  the libc variant matching the flags; mkelks.sh builds ept from a copy of ~/ept's sources with it.
- Next: throughput (6 KB/s is far below the link's ~200 KB/s); dropbear86 in the image.

**Networking 2026-11-22: ELKS on the internet over SLIP.** `ocb.py serve|boot|sdboot --slirp` hands
COM1 to slirp (Debian `slirp`, user space, no root): ELKS 10.0.2.15, host 10.0.2.2, DNS 10.0.2.3,
the same as under QEMU; `elks-patches/bootopts` starts SLIP at boot (`net=slip`). Host ports
2323/2222 forward to ELKS telnet/SSH (`--redir`). Telnet login, ping (~120 ms), DNS and urlget work.
- COM1 host->ELKS has flow control now: a 512-byte FIFO, whose free count (board register 3) the
  serve loop reads in its existing poll. Before, a full UART stalled the bridge and lost frames.
- Host bug fixed: ocb.py dropped COM1 frames shorter than 6 bytes, i.e. everything ELKS sends
  (its polled transmit gives one byte per frame). COM1 output had never been seen before.
- slirp passes forwarded connections from 127.x; ELKS's ktcp treats 127/8 as loopback and its
  replies never leave. ocb.py's SlipNat rewrites them to 10.0.2.2 and back, per connection.
- Old slirp's forwards listen on all interfaces (no bind option): ocb.py warns. Set a root
  password on ELKS or firewall the ports.
- Next: batch COM1 output into fuller link frames (one byte per frame caps throughput; urlget of
  ~600 bytes takes ~8 s); dropbear86 in the image.

**M4 met 2026-11-22: power-on to an ELKS login from the SD card, with no host involved.**
- At power-up the CPU starts by itself in a 1 KB boot ROM (`fw/sdboot.asm`, built into the
  bitstream, overlaid on FFC00-FFFFF). It initializes the card, reads the header at LBA 1, loads
  the BIOS (FC000) and `fw/sdrom.asm` (C8000, INT 13h on the card), switches the overlay off from a
  RAM trampoline (port 2C3h) and jumps to the BIOS. Card errors re-initialize and retry 3 times.
- CPU SPI port at 2C0h-2C4h. The I/O cycle waits while a byte shifts; 2C4h returns a byte and
  clocks the next one in, so a sector read is IN/STOSB/LOOP: ~3.3 ms per sector, ~150 KB/s.
- Card layout: the firmware sits in the MBR gap (LBA 1-37), so any image whose first partition
  starts at LBA 38 or later works. `tools/mksd.py` builds a card image; `ocb.py sdflash [--image]`
  writes the card over the link (~13 KB/s, round-trip bound; `--start` resumes); `ocb.py sdboot`
  resets into the boot ROM. `ocb.py boot` (link disk) still works: it turns the overlay off.
- `sim/sdcard_model.v` + `vsoc +sdboot` simulate the whole standalone boot.
- ELKS 0.9.2 reached login on 5 of 5 resets and on a cold power cycle. LEs ~6,000 (50%).

**M3: 8088 on hardware.**
- The same RTL on the board. The BIOS is uploaded over Wi-Fi and ELKS boots from the host image.
- *Exit:* an ELKS prompt on the LCD and on the COM1 PTY.

**M4: Standalone.**
- The firmware blob loads from SD at power-on, the SD backend serves INT 13h, and the console is the
  keyboard and LCD.
- *Exit:* power on to an ELKS login with no host involved.

**M5 and later:** see the ideas section.

## Risks

| Risk | Mitigation |
|---|---|
| MCL86 can't run at 64 MHz on Cyclone I C8 | Half-rate enable with multicycle constraints, or a slower PLL output for the CPU |
| Block RAM squeeze | 8×8 font; VRAM in SDRAM |
| SDRAM at 64 MHz: clock phase and timing | Start from the Apple II core / OCM settings; M1 memtest before any CPU |
| ESP link throughput or drops | DB9 USB-TTL fallback with the same protocol; frames carry checksums |
| BIOS POST expects missing DMA or floppy hardware | Patch the BIOS; port 80h POST codes show exactly where it stops |
| Quartus 11 quirks | Verilog-2001 only (SV goes through sv2v), plus the lessons in `06-uart/progress.md` |

## Decisions and open questions

Decided (2026-11-19):
- `~/onechip8088` is its own git repo.
- Quartus sees it through a second virtiofs share. Setup is in `docs/vm-setup.md`; a bind mount into
  `~/win10` is the fallback.
- The ESP-01S gets fresh firmware from `esp/`: the TCP bridge plus OTA. The first flash is by USB
  dongle.

Still open:
1. ESP pins: the M0 echo bitstream tests 236/237 directly.
2. VM automation: OpenSSH Server (A) or the file watcher (B), once the VM is healthy again.
3. Once the ESP is flashed: can this host reach `onechip-esp.local` (or its IP)? May Claude push ESP
   updates over the air?
4. Host simulation tools: `sudo apt install verilator iverilog gtkwave`.

## Ideas parking lot

- **ELKS networking over the ESP.** COM1 is already bridged to a host PTY, so SLIP plus `ktcp` gives
  ELKS a network: telnet and **dropbear86 SSH** into the OneChipBook over Wi-Fi. Alternatively, ESP
  firmware that routes SLIP to Wi-Fi directly, with no host needed.
- **Upstream to ELKS:** an onechip8088 config, the SPI backend for `ssd-sd.c`, and whichever 1-page
  CGA handling we land on.
- **The multi-CPU plan:** a PicoRV32 build on the same SDRAM, video, debug bridge and link (a separate
  bitstream, shared blocks).
- **Turbo:** 9.54 MHz.
- **Video:** CGA 320x200 4-colour (modes 4/5; 640x200 is done); 40×25 text;
  640×480 into the LCD scaler as a softer alternative to the SW4 stretch.
- **Sound:** PC speaker is part of M4. Adlib via jtopl only if logic room remains.
- **Keyboard and mouse:** a soft USB host on the USB-A port is probably not worth the logic.

## Notes on the earlier Fable answer

Points we agree on:
- MCL86 as the CPU.
- Serial and headless first.
- Trapping INT 13h for storage.
- PS/2 to XT translation is easy.
- A text console is enough for ELKS.
- It fits the multi-CPU plan, and it costs weeks, not days.

Corrections:
- KFPC-XT is **SystemVerilog**, not plain Verilog. Quartus 11 and your Verilog-2001 convention mean
  sv2v or rewriting.
- The BIOS **can't** sit in M4K next to MCL86, because the microcode takes 31 of 52 blocks. It goes in
  SDRAM.
- The 8237 DMA isn't needed for ELKS.
- Storage is mostly a small INT 13h ROM, because your `05-sdcard` stage already does SD init and
  multi-sector reads. The real work is SDRAM plus integrating the CPU and chipset.

## References

- [OneChipBook-12 Technical Reference](https://media.tindie.com/datasheets/37510/2025-03-17-18-27-20/OneChipBOOK-12_Technical_Reference_Rev1.0_EN.pdf) (the old CloudFront link no longer resolves)
- [Apple II core for OneChipBook](https://hackaday.io/project/206633-apple-2-fpga-core-for-onechipbook): working pin map, SDRAM, Quartus 11.0 SP1
- [MCL86 (MicroCore Labs)](https://github.com/MicroCoreLabs/Projects/tree/master/MCL86/Core)
- [PCXT_MiSTer](https://github.com/MiSTer-devel/PCXT_MiSTer): MCL86 integration, KFPC-XT chipset, BIOS builds
- [8088_bios (Sergey Kiselev)](https://github.com/skiselev/8088_bios) · [GLaBIOS](https://github.com/640-KB/GLaBIOS)
- [ELKS](https://github.com/ghaerr/elks) · [Discussion #1636: minimal hardware to boot](https://github.com/ghaerr/elks/discussions/1636)
- [iceXt](https://github.com/bit-hack/iceXt) (CC BY-SA): small XT chipset in Verilog, SD INT 13h option ROM
- [SingleStepTests/8088](https://github.com/SingleStepTests/8088) · [sv2v](https://github.com/zachjs/sv2v) · [s80x86](https://github.com/jamieiles/80x86)
