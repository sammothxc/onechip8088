# linktest (M0)

The first bitstream for this project. It finds the ESP-01S UART, echoes everything back, and lets
the host push the link to higher baud rates without anyone touching the laptop. The design and the
reasons for it are in the header of [`rtl/linktest.v`](../../rtl/linktest.v).

The short version:
- Pins 236–239 all start as inputs.
- Whichever pin is the ESP's TXD (it idles high or toggles) becomes RX. That pin's pair partner
  (236↔237, 238↔239) becomes TX. A pin the ESP drives is never driven by the FPGA.
- After that: 115200 8N1 echo, a status line, and baud trials that revert on their own.

## Build and program (Quartus II 11.0 in the VM)

1. Open `linktest.qpf` and run **Processing → Start Compilation**.
2. Open `linktest.cdf` (File → Open in the Programmer). It already selects Active Serial, the
   EPCS4 and `linktest.pof`. Click Start.

The `.cdf` assumes the repo is at `Z:\onechip8088`. From a command prompt in this directory:

```bat
quartus_sh --flow compile linktest
quartus_pgm linktest.cdf
```

## What you should see

| LED | Meaning |
|---|---|
| LED9 | Heartbeat, about 1 Hz. The bitstream is running. |
| LED0–3 | Before detection, the live level of pins 236, 237, 238, 239. After detection, which pin is the ESP's TXD. |
| LED4 | ESP found (link up). |
| LED5 / LED6 | RX / TX activity. |
| LED7 | A framing error or FIFO overflow since reset. Expect it after the ESP reboots: its ROM prints at 74880 baud. |

If the schematic is right, LED1 (pin 237) and LED4 light within a fraction of a second.
FN+R resets the FPGA back to detection and 115200.

## Host tests

`host/linktest.py` talks to the FPGA through the ESP bridge:

```sh
host/linktest.py status          # which pins it found, plus counters
host/linktest.py echo            # 64 KiB of random bytes, all checked
ONECHIP_OTA_PASS=... host/linktest.py sweep   # 230k .. 3M baud, echo-tested, back to 115200 at the end
```

You can also type into `nc onechip-esp.local 2323` and watch the characters come back.

## Simulation

`make -C sim linktest` runs the Icarus testbench (detection, echo, status, baud commit, trial
revert, framing errors). It needs `sudo apt install iverilog`.
