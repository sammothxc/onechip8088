# Link protocol (v1)

How the host talks to the FPGA over the ESP-01S TCP bridge (port 2323): raw UART bytes, 8N1,
starting at 115200 after every FPGA reset. `rtl/link_rx.v`, `rtl/link_tx.v` and `rtl/bridge.v`
implement the FPGA side. `host/ocb.py` implements the host side.

## Framing

Each frame is SLIP-encoded (RFC 1055):

```
END  payload…  crc_hi crc_lo  END        END = C0; inside a frame C0 -> DB DC, DB -> DB DD
```

- **CRC:** CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR) over the
  payload, sent big-endian. Over payload plus CRC, it comes out as 0.
- **Bad frames:** a bad CRC, a frame under 5 bytes, or one over 512 bytes is dropped silently.
  The host retries on timeout.
- **Leading END:** frames start with END as well as ending with it. That flushes any line noise:
  ESP boot text at 74880 baud, the ESP banner, or glitches from a baud change.

Payload layout:

| | Byte 0 | Byte 1 | Byte 2 | Byte 3 | Then |
|---|---|---|---|---|---|
| **Request** | channel | op | tag | args… | |
| **Response** | channel | op \| 0x80 | tag | status | body… |

- **Channels:** 0 is the debug bridge. 1 (COM1), 2 (disk) and 3 (events) are reserved; nothing
  answers on them yet.
- **Tag:** the host picks it; the response echoes it.
- **Requests:** one at a time. The FPGA buffers a single request, so the host waits for each
  response before sending the next.
- **Byte order:** multi-byte fields are big-endian. Memory contents are plain bytes at byte
  addresses, so 16-bit words in SDRAM are little-endian, as on x86.

Status: 0 ok, 1 bad opcode, 2 bad length, 3 bad argument, 4 SDRAM not ready, 5 timeout.

## Address spaces

Channels: 0 the debug bridge, 1 COM1, 2 Ethernet frames between the FPGA's NE2000 and the ESP
(which ends them: the host never sees channel 2). The link runs at 2.045 Mbaud from power-up.

READ and WRITE addresses are `{space (1 byte), offset (3 bytes)}`:

| Space | Contents |
|---|---|
| 0x00 | SDRAM, 32 MB (offsets up to 0x1FFFFFF) |
| 0x01 | Text memory: SDRAM B8000-BFFFF (32 KB, 16384 cells of {character, attribute}), mirrored across the space. The display fetches its rows from here |
| 0x02 | Video registers (below) |
| 0x03 | Board registers (below) |
| other | Reads return FF; writes are ignored |

Video registers (space 2, byte offsets): the display state the host sets while the 8088 is held.
While it runs, the display follows the CPU's CRTC (ports 3D4h/3D5h) instead.

| Offset | Register |
|---|---|
| 0–1 | Start cell (14 bits, little-endian; CRTC R12/R13). Reads return the start on screen now (the CPU's, while it runs) |
| 2–3 | Cursor cell (14 bits; R14/R15). The default is 0x3FFF, off-screen |
| 4 | Cursor first scanline (0–15); bit 5 turns the cursor off |
| 5 | Cursor last scanline (0–15) |
| 6 | Bit 0: attribute bit 7 blinks (otherwise it gives a bright background). Bit 1: video on. Bit 2: 128x48 full-panel layout (otherwise 80x25, centred) |
| 7 | Read: bit 7 = the layout on screen now is 128x48 (the CPU's CRTC R1 > 80, while it runs) |

Board registers (space 3, byte offsets):

| Offset | Register |
|---|---|
| 0 | soc: LED state, read-only: bit 0 = LED1 (Caps Lock), bit 1 = LED2 (disk activity). probe: LED value, shown in LED mode 2 |
| 1 | probe only: LED mode: 0 status (default), 1 POST code, 2 LED value |
| 2 | DIP switches, read-only. A switch that is ON (up) reads 1. Bit 0 = physical SW1 (PIN_53) |
| 3 | POST code. The CPU will write it through port 80h; the host can write it for now |
| 6–7 | COM1 receive: bytes the host may send now (read-only; host→COM1 goes through a 512-byte FIFO, and frames that arrive while it's full are lost) |
| 4 | Keyboard bytes waiting in the 16-byte FIFO (read-only) |
| 5 | Keyboard bytes dropped because the FIFO was full (any write clears it) |
| 0x100+ | Even offsets pop one keyboard byte (raw scan code set 2); the odd byte after each is 1 if that pop was valid. A READ of 2N bytes pops N |

The bridge tells the hardware which byte of a word a READ wants. That is how a pop happens
exactly once, even though each byte is fetched as a 16-bit word access.

## Channel 0 operations

| Op | Name | Args | Response body |
|---|---|---|---|
| 00 | PING | — | `"OC86"`, proto (1), design (1 = probe), clk_hz (4), div (2), flags (1) |
| 01 | READ | addr (4), len (2) | `len` bytes from SDRAM byte address `addr` |
| 02 | WRITE | addr (4), data (1–503) | — |
| 03 | MEMTEST | start (4), count (4), seed (2) | errors (4), first bad word (4), expected (2), got (2) |
| 04 | BAUD | div (2), ≥ 16 | — (sent at the old rate) |
| 05 | SPI | flags (1), skip value (1), clock div (1), count (2), tx bytes (0–502) | `count` bytes received |

Notes:
- **PING flags:** bit 0 is SDRAM ready, bit 1 is baud trial in progress. `div` is the current bit
  period in FPGA clocks, so baud = clk_hz / div.
- **MEMTEST:** start and count are in 16-bit words. The FPGA writes a 16-bit LFSR sequence over
  the range (x^16 + x^14 + x^13 + x^11 + 1, Galois; seed 0 means 0xACE1), then reads it back and
  compares. The pattern repeats every 65535 words. That's odd, so address-line faults show up as
  errors. All 32 MB takes about 7 s.
- **SPI:** raw access to the SD card's SPI bus. SCLK = clk / (2 × div): 54 gives 398 kHz for
  card init, 2 gives 10.7 MHz.
  - Flags: bit 0 asserts CS during the transfer, bit 1 asserts it afterwards, bit 2 is skip mode.
  - Normal mode: byte k sends tx byte k, or FF past the end, and returns what came back. A count
    of 0 only sets CS.
  - Skip mode: clock FF until a byte different from the skip value arrives. That byte plus
    count − 1 more are returned. Skip FF to wait for R1 or a data token; skip 00 to wait out
    write busy. After 65535 skipped bytes it answers status 5 and releases CS per bit 1.
  - The SD protocol itself runs on the host (`SdCard` in `host/ocb.py`), the same way the BIOS
    and ELKS will run it on the 8088.
- **BAUD:** after the response has gone out, the FPGA switches rate and starts a trial. The trial
  commits with the next good frame at the new rate. If none arrives within 2^27 clocks (3.1 s),
  the FPGA reverts to the last committed rate. A bad rate can't lose the link. The ESP's rate is
  changed separately, over its HTTP `/baud` endpoint, between the response and that first frame.

## Measured (2026-11-22, Wi-Fi to ESP-01S)

| Link | READ | WRITE |
|---|---|---|
| 115,160 baud (div 373) | 9.2 KiB/s | 4.2 KiB/s |
| 2,045,454 baud (div 21) | 117 KiB/s | 39 KiB/s |
| SD sectors at 2,045,454 baud | 24 KiB/s | 11 KiB/s |

WRITE is limited by one request in flight per Wi-Fi round trip. Pipelining (double-buffering in
the FPGA plus several requests in flight) is the obvious later fix.
