#!/usr/bin/env bash
# Fetch the Next186 CPU core (Nicolae Dumitrache, LGPL-2.1-or-later) into rtl/ext/next186
# (git-ignored), at a pinned commit of the OpenCores mirror. Like the BIOS, it is fetched rather
# than vendored, so this repository's own code stays under its own terms. onechip8088's changes
# to it are patches in rtl/ext-patches/next186 (LGPL-2.1+ like the core), applied in order.
set -e
REPO=https://github.com/freecores/next186
COMMIT=885d60f2db617ae7b81bcbd4a8ed1306fe1ef9f5      # 2014-05-13, the last OpenCores release
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/rtl/ext/next186"
PATCHES="$ROOT/rtl/ext-patches/next186"
STAMP="$COMMIT $(cat "$PATCHES"/*.patch 2>/dev/null | sha256sum | cut -c1-16)"
if [ -f "$DEST/.commit" ] && [ "$(cat "$DEST/.commit")" = "$STAMP" ]; then
	echo "rtl/ext/next186 is at $STAMP"; exit 0
fi
rm -rf "$DEST"; mkdir -p "$DEST"
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
git clone -q "$REPO" "$TMP/src"
git -C "$TMP/src" checkout -q "$COMMIT"
cp "$TMP/src"/Next186_CPU.v "$TMP/src"/Next186_ALU.v "$TMP/src"/Next186_Regs.v "$DEST/"
for p in "$PATCHES"/*.patch; do
	[ -f "$p" ] || continue
	patch -s -d "$DEST" -p1 < "$p"
	echo "applied $(basename "$p")"
done
echo "$STAMP" > "$DEST/.commit"
echo "fetched Next186 $COMMIT into rtl/ext/next186 (LGPL-2.1+; see the file headers)"
