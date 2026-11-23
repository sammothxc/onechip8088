# onechip-esp

ESP-01S firmware for the OneChipBook's internal module header. The module's UART is wired to the
FPGA and carries the onechip8088 link (SLIP frames, docs/link-protocol.md). The firmware:

- passes link frames between the FPGA and a host on TCP port 2323 (the debug bridge and COM1);
- routes the 8088's network: link channel 2 carries Ethernet frames to an lwIP interface here
  (10.0.2.2/24; the 8088 is 10.0.2.15), NATed out through the Wi-Fi station. TCP ports 22 and 23
  on the module forward to the 8088, so `ssh`/`telnet onechip-esp.local` reach ELKS;
- updates over the air (OTA), so after the first flash the module never has to come out again.
  After a crash or watchdog reset it starts in safe mode (no router; OTA works) so a bad build
  can always be replaced.

## Wiring inside the OneChipBook

From schematic page 17 (connector P15). Both nets have 10k pull-downs to GND.

| ESP-01S | Net | FPGA pin | FPGA direction |
|---|---|---|---|
| RXD (GPIO3) | USBN1 | 236 | output (FPGA TX) |
| TXD (GPIO1) | USBP1 | 237 | input (FPGA RX) |

`06-uart` in onechipbook-dev used pins 238/239. Those are the USB-A port (USBN2/USBP2), not the ESP.

## First flash (USB dongle)

1. `cp src/secrets.h.example src/secrets.h`, then fill in your Wi-Fi details and the two passwords.
2. Put the module in the dongle in flash mode. Use the PROG switch, or hold GPIO0 to GND while plugging
   it in.
3. `pio run -e serial -t upload`. Add `--upload-port /dev/ttyUSB0` if it picks the wrong port.
4. Switch the dongle back to run mode and replug it. `pio device monitor` should show one line:
   `onechip-esp 0.1.0 ip=192.168.x.y baud=115200`.

## Test it while it's still in the dongle

The dongle's serial port stands in for the FPGA.

- Run `pio device monitor` in one terminal and `nc onechip-esp.local 2323` in another. Text typed in
  either one shows up in the other.
- `curl http://onechip-esp.local/` prints the status page.
- Test OTA before the module goes into the laptop: `ONECHIP_OTA_PASS=... pio run -e ota -t upload`.

If `.local` names don't resolve, use the IP from the banner line. The host needs avahi and
libnss-mdns for mDNS.

## Reference

| Task | Command |
|---|---|
| Bridge | TCP port 2323, raw bytes. The newest connection wins. |
| Status | `curl http://onechip-esp.local/` |
| Read baud | `curl http://onechip-esp.local/baud` |
| Change baud (persists) | `curl -u admin:PASS 'http://onechip-esp.local/baud?set=921600'` |
| Reboot | `curl -u admin:PASS http://onechip-esp.local/reboot` |
| Network test mode | `curl -u admin:PASS 'http://onechip-esp.local/nettest?on=1'`: channel 2 to and from the host instead of the FPGA |
| OTA via PlatformIO | `ONECHIP_OTA_PASS=PASS pio run -e ota -t upload` |
| OTA via HTTP | `curl -u admin:PASS -F 'firmware=@.pio/build/serial/firmware.bin' http://onechip-esp.local/update` |

`PASS` is `OTA_PASS` from `secrets.h`.

**LED:**
- Fast blink: not connected to your Wi-Fi.
- A short blip every 2 s: ready, no client.
- Mostly on: a client is connected. It flickers off with traffic.

**Fallback access point:** if the module can't join your Wi-Fi within 30 s, it also starts an access
point called `onechip-esp` (password `AP_PASS`). The status page and OTA are then at
`http://192.168.4.1/`. It keeps retrying your network in the background.

## Notes for the FPGA side

- The link starts at 115200 8N1 with no flow control. Once the FPGA side is proven we raise it to
  921600 or more, changing both ends.
- Expect junk on the FPGA RX pin:
  - the ROM bootloader's 74880-baud output on every ESP reset;
  - one banner line after Wi-Fi connects.

  The link protocol has to resynchronize on its framing.
- Bytes the FPGA sends while no TCP client is connected are dropped. The status page counts them.
