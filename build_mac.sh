#!/bin/bash
# Build qkDeformCache on macOS and link the kit into Modo's user kits folder.
#   ./build_mac.sh            (uses ../LXSDK-251515 next to this kit)
#   LXSDK_PATH=/path/to/LXSDK ./build_mac.sh
#   ARCH=arm64 ./build_mac.sh (one architecture only, faster)
set -euo pipefail
KIT="$(cd "$(dirname "$0")" && pwd)"
SDK="${LXSDK_PATH:-$KIT/../LXSDK-251515}"
BUILD="$HOME/.qkdc_build"            # outside Dropbox, avoids syncing build files
ARCH="${ARCH:-arm64;x86_64}"         # universal binary (Apple silicon + Intel)

cmake -S "$KIT/source" -B "$BUILD" -DLXSDK_PATH="$SDK" -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_ARCHITECTURES="$ARCH"
cmake --build "$BUILD" -j "$(sysctl -n hw.ncpu)"

# Install as a NEW file and rename it into place. Overwriting the plug-in in
# place while Modo has it loaded invalidates its code signature: macOS then
# kills Modo, also on later launches, until the file is replaced again.
DEST="$KIT/extra/macos"
mkdir -p "$DEST"
cp "$BUILD/qkDeformCache.lx" "$DEST/.qkDeformCache.lx.new"
mv -f "$DEST/.qkDeformCache.lx.new" "$DEST/qkDeformCache.lx"

USERKITS="$HOME/Library/Application Support/Luxology/Kits"
mkdir -p "$USERKITS"
if [ ! -e "$USERKITS/qkDeformCache" ]; then
    ln -s "$KIT" "$USERKITS/qkDeformCache"
    echo "linked kit into $USERKITS"
fi
ls -la "$KIT/extra/macos/qkDeformCache.lx"
echo "OK -- restart Modo to load the new binary"
