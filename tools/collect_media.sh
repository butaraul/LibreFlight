#!/bin/zsh
# Copies the sounds and ground textures the game uses out of the original downloads in web/. Run fetch_planes.sh and fetch_ph.py first.
set -e; cd "$(dirname "$0")/.."; R=assets; mkdir -p $R/ground $R/sounds
for t in aerial_grass_rock rock_face_03 snow_02 forrest_ground_01 asphalt_02; do rsync -a web/polyhaven/tex/${t}_Diffuse.jpg web/polyhaven/tex/${t}_nor_gl.jpg "$R/ground/"; done
S=web/fgf16/Sounds
rsync -a $S/GEED/{interior_full_mil_stereo,interior_ground_stereo,afterburner_interior,mil_exterior,afterburner_exterior,exterior_ground_idle_loop_mono}.wav $S/{gear-transit-internal,ground_roll,stall-buffet,touchdown,gear-lock-internal,caution,speedbrake}.wav $S/betty/{pullup,altitude,bingo,warning}.wav $S/Effects/{aircraft-crash,aircraft-explode}.wav $S/Cockpit/{switch,throttle-detent,click1}.wav "$R/sounds/"
w=web/planes; for x in f14/Sounds/engine-jet-exhaust:pl_jet f14/Sounds/engine-jet-afterburner:pl_ab f14/Sounds/engine-jet-afterburner-inside:pl_abin mig29/Sounds/engines/RD-33:pl_rd33 a10/Sounds/fan2:pl_fan a380/Sounds/a380-trent_04_loop:pl_trent b747/Sounds/FGOS_744Run:pl_747 b737/Sounds/rumble:pl_rumble f14/Sounds/jet-whine:pl_whine f14/Sounds/fuselage-scrape:pl_scrape f14/Sounds/fuselage-strike:pl_strike; do cp "$w/${x%%:*}.wav" "$R/sounds/${x##*:}.wav"; done
