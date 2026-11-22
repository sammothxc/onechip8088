#!/usr/bin/env python3
"""Host side of the M0 link test (rtl/linktest.v), through the ESP-01S TCP bridge.

  linktest.py status              ask the FPGA for its status line (which pins, counters)
  linktest.py echo [-n BYTES]     send random bytes, check every one comes back
  linktest.py baud RATE           move both ends to RATE (FPGA first, with automatic revert)
  linktest.py sweep               step up through faster rates, echo-test each, then return to 115200

The baud commands also change the ESP's UART over HTTP, which needs the ESP's OTA password in
the environment variable ONECHIP_OTA_PASS. Standard library only.
"""
import argparse
import base64
import os
import random
import re
import socket
import sys
import time
import urllib.request

FPGA_CLK = 21_477_270 * 3          # 64,431,810 Hz
ESP_CLK = 80_000_000               # ESP8266 UART clock; divisor = ESP_CLK // baud (truncated)
MAGIC = b"\xF5\x0C\x88"
BOOT_BAUD = 115_200
STATUS_RE = re.compile(
    rb"onechip8088 linktest v1 rx=(\d+) tx=(\d+) div=([0-9a-f]{4}) trial=([01]) "
    rb"bytes=([0-9a-f]{8}) ferr=([0-9a-f]{4}) ovf=([0-9a-f]{4})\r\n")
SWEEP = [230_400, 460_800, 921_600, 1_500_000, 2_000_000, 2_500_000, 3_000_000]
WINDOW = 256                        # max bytes in flight; the FPGA's echo FIFO holds 512


class Link:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = bytearray()

    def send(self, data):
        self.sock.sendall(data)

    def _fill(self, deadline):
        left = deadline - time.monotonic()
        if left <= 0:
            return False
        self.sock.settimeout(left)
        try:
            chunk = self.sock.recv(65536)
        except socket.timeout:
            return False
        if not chunk:
            raise ConnectionError("bridge closed the connection (another client took over?)")
        self.buf += chunk
        return True

    def drain(self, quiet=0.2):
        """Discard input until the line has been quiet for `quiet` seconds."""
        while self._fill(time.monotonic() + quiet):
            pass
        self.buf.clear()

    def read_exact(self, n, timeout):
        deadline = time.monotonic() + timeout
        while len(self.buf) < n and self._fill(deadline):
            pass
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def wait_for(self, pattern, timeout):
        """Return the first match of `pattern` in the input (consuming through it), or None."""
        deadline = time.monotonic() + timeout
        while True:
            m = pattern.search(bytes(self.buf))   # bytes copy: groups must survive the del below
            if m:
                del self.buf[:m.end()]
                return m
            if not self._fill(deadline):
                return None


def parse_status(m):
    rx, tx, div, trial, nbytes, ferr, ovf = m.groups()
    return {"rx_pin": int(rx), "tx_pin": int(tx), "div": int(div, 16), "trial": trial == b"1",
            "bytes": int(nbytes, 16), "ferr": int(ferr, 16), "ovf": int(ovf, 16)}


def show_status(st):
    baud = FPGA_CLK / st["div"]
    print(f"FPGA rx=PIN_{st['rx_pin']} tx=PIN_{st['tx_pin']}  div={st['div']} ({baud:,.0f} baud)"
          f"{'  TRIAL' if st['trial'] else ''}  bytes={st['bytes']} ferr={st['ferr']} ovf={st['ovf']}")


def status(link, timeout=2.0, tries=3):
    for _ in range(tries):
        link.send(MAGIC + b"S")
        m = link.wait_for(STATUS_RE, timeout)
        if m:
            return parse_status(m)
    return None


def test_data(n, rng):
    data = bytearray(rng.randbytes(n))
    i = data.find(MAGIC)
    while i >= 0:                   # keep the payload from containing a command
        data[i + 2] ^= 0x01
        i = data.find(MAGIC, i)
    return bytes(data)


def echo(link, n, seed=None):
    rng = random.Random(seed)
    data = test_data(n, rng)
    link.drain()
    got = bytearray()
    sent = 0
    t0 = time.monotonic()
    last_rx = t0
    while len(got) < n:
        while sent < n and sent - len(got) < WINDOW:
            k = min(WINDOW - (sent - len(got)), n - sent)
            link.send(data[sent:sent + k])
            sent += k
        if not link.buf:
            link._fill(time.monotonic() + 0.5)
        take = link.buf[:n - len(got)]
        del link.buf[:len(take)]
        if take:
            got += take
            last_rx = time.monotonic()
        elif time.monotonic() - last_rx > 2.0:
            break
    dt = time.monotonic() - t0
    bad = sum(1 for a, b in zip(got, data) if a != b) + (n - len(got))
    first = next((i for i, (a, b) in enumerate(zip(got, data)) if a != b), None)
    rate = len(got) / dt if dt else 0
    ok = bad == 0
    print(f"echo {n} bytes: {'OK' if ok else 'FAIL'}  received={len(got)} wrong_or_missing={bad}"
          f"{'' if first is None else f' first_bad_at={first}'}  {rate / 1024:.1f} KiB/s round trip")
    return ok


class Esp:
    def __init__(self, host, password):
        self.host = host
        self.password = password

    def _get(self, path, auth=False):
        req = urllib.request.Request(f"http://{self.host}{path}")
        if auth:
            if not self.password:
                sys.exit("set ONECHIP_OTA_PASS (the ESP's OTA_PASS) to change the ESP baud rate")
            token = base64.b64encode(f"admin:{self.password}".encode()).decode()
            req.add_header("Authorization", "Basic " + token)
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.read().decode().strip()

    def baud(self):
        return int(self._get("/baud"))

    def set_baud(self, b):
        return int(self._get(f"/baud?set={b}", auth=True))


ESP_MAX_BAUD = 3_000_000          # esp/src/main.cpp MAX_BAUD


def plan(target):
    div = round(FPGA_CLK / target)
    if FPGA_CLK / div > ESP_MAX_BAUD:
        div += 1                    # e.g. 3M: div 21 would be 3.07M, past the ESP's limit
    fpga = FPGA_CLK / div
    esp_req = round(fpga)
    esp = ESP_CLK / (ESP_CLK // esp_req)
    return div, esp_req, fpga, esp


def set_baud(link, esp, target):
    div, esp_req, fpga, esp_actual = plan(target)
    err = (esp_actual - fpga) / fpga * 100
    print(f"-> {target:,}: FPGA div {div} = {fpga:,.0f}, ESP {esp_actual:,.0f} ({err:+.2f}%)")
    if div < 16:
        print("   too fast for the FPGA receiver (div < 16)")
        return False
    before = status(link)
    if before is None:
        print("   no status from the FPGA at the current rate")
        return False
    old_esp = esp.baud()

    cmd = MAGIC + b"B" + div.to_bytes(2, "big")
    link.drain()
    link.send(cmd)
    if link.read_exact(len(cmd), 2.0) != cmd:
        print("   FPGA did not echo the baud command")
        return False
    time.sleep(0.05)                # FPGA switches once that echo is out
    esp.set_baud(esp_req)
    time.sleep(0.2)
    link.drain()
    st = status(link, timeout=1.0, tries=2)
    if st and st["div"] == div and not st["trial"]:
        show_status(st)
        return True

    print("   no clean status at the new rate; restoring the ESP and waiting for the FPGA to revert")
    esp.set_baud(old_esp)
    time.sleep(5.0)
    link.drain(quiet=0.1)
    st = status(link)
    if st:
        show_status(st)
    else:
        print("   FPGA still silent. Press FN+R (resets it to 115200) and set the ESP back with:")
        print(f"   curl -u admin:PASS 'http://{esp.host}/baud?set={BOOT_BAUD}'")
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="onechip-esp.local")
    ap.add_argument("--port", type=int, default=2323)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    p = sub.add_parser("echo")
    p.add_argument("-n", type=int, default=65536)
    p.add_argument("--seed", type=int)
    p = sub.add_parser("baud")
    p.add_argument("rate", type=int)
    p = sub.add_parser("sweep")
    p.add_argument("-n", type=int, default=65536)
    p.add_argument("--stay", action="store_true", help="stay at the fastest good rate")
    args = ap.parse_args()

    host = socket.gethostbyname(args.host)          # resolve mDNS once
    link = Link(host, args.port)
    esp = Esp(host, os.environ.get("ONECHIP_OTA_PASS"))

    if args.cmd == "status":
        st = status(link)
        if not st:
            sys.exit("no status line. Is the linktest bitstream loaded? LED4 lights once it has "
                     "found the ESP; LED0-3 show the pin levels it sees.")
        show_status(st)
    elif args.cmd == "echo":
        sys.exit(0 if echo(link, args.n, args.seed) else 1)
    elif args.cmd == "baud":
        sys.exit(0 if set_baud(link, esp, args.rate) else 1)
    elif args.cmd == "sweep":
        st = status(link)
        if not st:
            sys.exit("no status line at the current rate")
        show_status(st)
        best = FPGA_CLK / st["div"]
        for rate in SWEEP:
            if not set_baud(link, esp, rate):
                break
            if not echo(link, args.n):
                set_baud(link, esp, best)       # step back to the last rate that passed
                break
            best = rate
        print(f"fastest clean rate: {best:,.0f}")
        if not args.stay:
            set_baud(link, esp, BOOT_BAUD)


if __name__ == "__main__":
    main()
