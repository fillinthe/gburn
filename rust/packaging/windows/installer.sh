#!/bin/sh
# The Windows setup program from the x64 zip build.sh made:
#   sh installer.sh  ->  rust/packaging/out/GBurn-<version>-Windows-setup.exe   (needs NSIS: brew install makensis)
# What it does on the PC: see installer.nsi. Not code-signed (SmartScreen asks once, as for the zip's program).
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"; PKG="$(dirname "$HERE")"; OUT="$PKG/out"
VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' "$PKG/../Cargo.toml" | head -1)"
command -v makensis >/dev/null || { echo "needs NSIS: brew install makensis"; exit 1; }
Z="$OUT/GBurn-$VERSION-Windows-x64.zip"
[ -f "$Z" ] || { echo "missing $Z (sh build.sh x64)"; exit 1; }
SRC="$OUT/setup-src"; rm -rf "$SRC"; mkdir -p "$SRC"
unzip -q "$Z" -d "$SRC"
SETUP="$OUT/GBurn-$VERSION-Windows-setup.exe"
makensis -V2 -DVERSION="$VERSION" -DSRC="$SRC/GBurn-$VERSION-Windows-x64" -DICON="$HERE/gburn.ico" -DOUTFILE="$SETUP" "$HERE/installer.nsi"
rm -rf "$SRC"
ls -l "$SETUP"
