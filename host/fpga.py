#!/usr/bin/env python3
"""Build and flash FPGA projects in the Quartus VM from Linux, hands-off.

  fpga.py build linktest          compile quartus/linktest in the VM (ssh win10)
  fpga.py flash linktest          program the EPCS4 over Active Serial, then let the FPGA boot
  fpga.py all linktest            both
  fpga.py release                 just the release step (run it if the FPGA seems dead)

Why "release": the CH552G-based USB-Blaster clone keeps driving the AS header after Quartus is
done with it (output enable left on, nCONFIG included), so the FPGA can't load from the EPCS until
the ribbon is unplugged. host/blaster_release.ps1 sends one bit-bang byte with OE off through the
Windows driver's D2XX DLL. Anything that scans the cable (quartus_pgm, jtagconfig, the
Programmer's Auto Detect) grabs the header again; starting jtagserver alone does not.

Assumes: ssh host "win10" with Quartus on PATH and the repo at Z:\\onechip8088 in the VM.
Standard library only.
"""
import argparse
import subprocess
import sys

SSH_HOST = "win10"
REPO_WIN = r"Z:\onechip8088"
RELEASE = (r"powershell -NoProfile -ExecutionPolicy Bypass -File "
           rf"{REPO_WIN}\host\blaster_release.ps1")


def ssh(cmd):
    return subprocess.run(["ssh", SSH_HOST, cmd], capture_output=True, text=True)


def build(proj):
    r = ssh(rf"cd /d {REPO_WIN}\quartus\{proj} && quartus_sh --flow compile {proj}")
    for line in r.stdout.splitlines():
        if line.startswith(("Error", "Critical Warning")) or " was successful" in line:
            print(line)
    if r.returncode != 0:
        sys.exit(f"build failed; see quartus/{proj}/*.rpt")


def release():
    r = ssh(RELEASE)
    if "released" not in r.stdout:
        sys.exit(f"release failed:\n{r.stdout}{r.stderr}")
    print("released the AS header (FPGA configuring)")


def flash(proj):
    r = ssh(rf"cd /d {REPO_WIN}\quartus\{proj} && quartus_pgm {proj}.cdf")
    ok = "Programmer was successful" in r.stdout
    print("programmed EPCS4" if ok else r.stdout[-2000:])
    release()                               # also after a failure: don't leave the FPGA held
    if not ok:
        sys.exit("programming failed")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["build", "flash", "all", "release"])
    ap.add_argument("project", nargs="?")
    args = ap.parse_args()
    if args.action != "release" and not args.project:
        ap.error("project name required")
    if args.action in ("build", "all"):
        build(args.project)
    if args.action in ("flash", "all"):
        flash(args.project)
    if args.action == "release":
        release()


if __name__ == "__main__":
    main()
