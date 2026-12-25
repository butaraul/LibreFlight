#!/bin/zsh
# build_planes.sh [--quick] ids... : one at a time, logs to $SCR
cd "$(dirname "$0")/.."; Q=; [[ "$1" == --quick ]] && { Q=--quick; shift; }
for n in $@; do /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python tools/build_plane.py -- $n $Q > $SCR/bp_$n.txt 2>&1; grep -hE '^##|^AO|^[A-Za-z]*Error|build_plane.py", line' $SCR/bp_$n.txt | grep -v 'refined\|done' | cut -c1-330; done
