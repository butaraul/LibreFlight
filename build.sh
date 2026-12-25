#!/bin/zsh
# Builds LibreFlight.app from source. Needs only Apple's Command Line Tools.  ./build.sh quick = code only
set -e
cd "$(dirname "$0")"
A="LibreFlight.app"; C="$A/Contents"; R="$C/Resources"
if [[ ! -f assets/world.pak ]]; then
  if [[ ! -f "$R/world.pak" ]]; then
    echo "The game files are missing. Download LibreFlight-mac.zip from the project's Releases page and unzip it here, so that LibreFlight.app is next to build.sh."; exit 1
  fi
  echo "Copying the game files out of LibreFlight.app"
  mkdir -p assets; rsync -a --exclude shaders.metal --exclude shared.h --exclude icon.icns --exclude LICENSE "$R/" assets/
fi
mkdir -p "$C/MacOS" "$R"
clang++ -std=c++20 -O2 -ffast-math -fobjc-arc -Wno-deprecated-declarations -Wno-unused-value -mmacosx-version-min=15.0 src/main.mm -o "$C/MacOS/LibreFlight" -framework Cocoa -framework Metal -framework QuartzCore -framework MetalFX -framework GameController -framework AVFoundation -framework ImageIO -framework CoreGraphics -framework CoreText -lcompression
cp src/shared.h src/shaders.metal src/icon.icns "$R/"; cp src/Info.plist "$C/"; cp CREDITS.txt LICENSE "$R/"; rsync -a LICENSES "$R/"; rm -f "$R/LICENSE-GPL.txt"
if [[ "$1" != quick ]]; then rsync -a assets/ "$R/"; fi
codesign --force --sign - "$A"
