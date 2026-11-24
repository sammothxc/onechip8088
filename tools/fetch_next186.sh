#!/usr/bin/env bash
# Fetch the Next186 CPU core (Nicolae Dumitrache, LGPL-2.1-or-later) into rtl/ext/next186
# (git-ignored), at a pinned commit of the OpenCores mirror. Like the BIOS, it is fetched rather
# than vendored, so this repository's own code stays under its own terms.
set -e
REPO=https://github.com/freecores/next186
COMMIT=885d60f2db617ae7b81bcbd4a8ed1306fe1ef9f5      # 2014-05-13, the last OpenCores release
DEST="$(cd "$(dirname "$0")/.." && pwd)/rtl/ext/next186"
if [ -f "$DEST/.commit" ] && [ "$(cat "$DEST/.commit")" = "$COMMIT" ]; then
	echo "rtl/ext/next186 is at $COMMIT"; exit 0
fi
rm -rf "$DEST"; mkdir -p "$DEST"
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
git clone -q "$REPO" "$TMP/src"
git -C "$TMP/src" checkout -q "$COMMIT"
cp "$TMP/src"/Next186_CPU.v "$TMP/src"/Next186_ALU.v "$TMP/src"/Next186_Regs.v "$DEST/"
echo "$COMMIT" > "$DEST/.commit"
echo "fetched Next186 $COMMIT into rtl/ext/next186 (LGPL-2.1+; see the file headers)"
