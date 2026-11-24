#!/usr/bin/env bash
# Build an ELKS hard-disk image for onechip8088 (the OneChipBook-12) from your ELKS tree, in the
# style of ~/elks-local/mkimg.sh, and optionally put it on the machine.
#
#   tools/mkelks.sh             build the image and an SD card image (firmware in the MBR gap)
#   tools/mkelks.sh --flash     ...then write it to the SD card over Wi-Fi (~3 min)
#   tools/mkelks.sh --boot      ...or link-boot it over Wi-Fi without touching the card
#
# Your tree is never modified: it is cloned to $ELKS_OCB, which is reset to your tree's HEAD
# on every run (uncommitted changes in your tree are NOT built), then elks-patches/*.patch
# are applied. The config is your tree's .config (or ibmpc-1440.config if it has none).
# The image gets elks-patches/bootopts as /bootopts, and ept built from ~/ept's sources if you
# have them (~/ept itself isn't written to).
#
#   ELKS_SRC   your ELKS tree               (default ~/elks)
#   ELKS_OCB   the build clone              (default ~/.cache/onechip8088/elks-ocb)
#   BAUD       link speed for --flash/--boot (default 2000000)
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
SRC=${ELKS_SRC:-~/elks}
OCB=${ELKS_OCB:-~/.cache/onechip8088/elks-ocb}
CACHE=~/.cache/onechip8088
BAUD=${BAUD:-2000000}
MODE=${1:-}
case "$MODE" in ""|--flash|--boot) ;; *) echo "usage: $0 [--flash|--boot]"; exit 2 ;; esac

# ---- sync the build clone to your tree's HEAD and apply the onechip8088 patches
[ -d "$OCB/.git" ] || git clone -q "$SRC" "$OCB"
git -C "$SRC" diff --quiet HEAD || echo "note: uncommitted changes in $SRC are not built"
git -C "$OCB" fetch -q "$SRC" HEAD
git -C "$OCB" reset -q --hard FETCH_HEAD
for p in "$REPO"/elks-patches/*.patch; do
	git -C "$OCB" apply "$p"
	echo "applied $(basename "$p")"
done
echo "building $(git -C "$OCB" log -1 --format='%h %s')"

cd "$OCB"
CONFIG="$SRC/.config"
[ -f "$CONFIG" ] || CONFIG=ibmpc-1440.config
if ! cmp -s "$CONFIG" .config; then
	cp "$CONFIG" .config
	rm -f include/autoconf.h                 # regenerated from the new .config
fi
# Compiler: the distro ia16-elf-gcc, but linking THIS tree's libc (installed into cross/ by the
# build), in the variant the flags need. Without it ELKS's userland compiles against this tree's
# headers and links the distro's bundled (0.9.0) libc. (A tree-local toolchain from ELKS's
# tools/build.sh would do the same job; this avoids building one per clone.)
if [ ! -x cross/bin/ia16-elf-gcc ]; then
	mkdir -p cross/bin
	printf '#!/bin/sh\nELKS_TREE="%s" ELKS_CC_NOINC=1 exec "%s/tools/elks-cc" "$@"\n' "$OCB" "$REPO" > cross/bin/ia16-elf-gcc
	chmod +x cross/bin/ia16-elf-gcc
	rm -f include/autoconf.h
	CLEAN=1
fi
. ./env.sh > /dev/null
[ -n "$CLEAN" ] && make -s clean > /dev/null 2>&1 || true
# a fresh clone lacks this generated file; without it autoconf.h has no keymap
make -s -C elks/arch/i86/drivers/char/KeyMaps config.in > /dev/null
make -j8 all > build.log 2>&1 || { tail -30 build.log; echo "build failed: $OCB/build.log"; exit 1; }
make -C image hd32-minix >> build.log 2>&1

IMG=image/hd32-minix.img
mfs $IMG cp "$REPO/elks-patches/bootopts" /bootopts

# ept: package tool, built from a copy of ~/ept's sources against this tree's libc, in the
# variant its flags need (tools/elks-cc; -mregparmcall must link regparmcall/libc.a)
EPT=~/ept
if [ -f $EPT/ept.c ]; then
	mkdir -p ept-build
	cp $EPT/ept.c $EPT/Makefile ept-build/
	ELKS_TREE="$OCB" make -s -C ept-build CC="$REPO/tools/elks-cc" -B ept > /dev/null
	mfs $IMG cp ept-build/ept /bin/ept
	echo "added /bin/ept"
fi

# partition table + MBR, as image/Makefile's hd32mbr-minix target
cd image
dd if=/dev/zero bs=512 count=63 status=none | cat - hd32-minix.img > hd32mbr-minix.img
setboot hd32mbr-minix.img -P63,16,63 -Sm ../bootblocks/mbr.bin
HD="$OCB/image/hd32mbr-minix.img"
python3 "$REPO/tools/mksd.py" "$HD" -o "$CACHE/sdcard.img"
echo "built $HD"

# ---- onto the machine
OCBPY="$REPO/host/ocb.py"
case "$MODE" in
--flash)
	# card.img = what the card was last written with; sdflash rewrites every sector that is
	# non-empty in it or in the new image, so whatever ELKS changed on the card is undone too
	BASE=()
	[ -f "$CACHE/card.img" ] && BASE=(--base "$CACHE/card.img")
	"$OCBPY" sdflash --baud "$BAUD" --image "$HD" "${BASE[@]}"
	cp "$HD" "$CACHE/card.img"
	"$OCBPY" sdboot --reset-only
	echo "written to the card; the 8088 is booting from it"
	;;
--boot)
	# the link disk writes to the image it serves: boot a copy
	cp "$HD" "$CACHE/linkboot.img"
	"$OCBPY" boot --baud "$BAUD" --disk "$CACHE/linkboot.img"
	;;
esac
