# LibreFlight

A 3D immerse flight sim written in C++ with multiple planes

A free flight simulator for the Mac, set in the Swiss Alps. Take off from Sion, fly past the Matterhorn, and pick from eight aircraft: F-16, F-15, F-14, MiG-29, A-10, Boeing 737, Boeing 747 and Airbus A380.

It is written from scratch in C++ and Metal, with no game engine.

![F-16 over the Alps](docs/matterhorn.jpg)

| | |
|---|---|
| ![F-15 cockpit](docs/cockpit.jpg) | ![747 on the runway at Sion](docs/airliner.jpg) |
| ![Crash on the runway](docs/crash.jpg) | |

## What's in it

- Real terrain and aerial photos of the Alps, with buildings from OpenStreetMap
- Flight models for each aircraft: stalls, g limits, drag near the speed of sound, landing gear, ground effect
- Working cockpits with displays and gauges
- Day and night, four kinds of weather, volumetric clouds, soft shadows and sunbeams
- Crashes that break the aircraft apart, with fire, smoke and wreckage

## Play

You need a Mac with Apple silicon and macOS 15 or later. It was made and tested on an M4.

1. Download `LibreFlight-mac.zip` from the Releases page and unzip it.
2. Open `LibreFlight.app`. The app isn't notarised by Apple, so macOS will block it the first time. To allow it, go to System Settings > Privacy & Security and choose Open Anyway.

## Controls

| Key | What it does |
|---|---|
| Arrow keys | Stick. Down pulls the nose up |
| W, S | Throttle. Past the stop is afterburner |
| A, D | Rudder, and steering on the ground |
| Space | Wheel brakes |
| G | Landing gear |
| K | Speed brakes |
| P | Parking brake |
| T | Autopilot: holds height, heading and speed |
| V | Next camera |
| Drag, scroll | Look around, zoom |
| C | Look straight ahead |
| M | Fly with the mouse |
| H | HUD on or off |
| N | Sound on or off |
| R | Start again |
| Esc | Menu |

There is code for game controllers too, but it hasn't been tested yet.

## Build it yourself

You only need Apple's Command Line Tools (`xcode-select --install`).

1. Get this repository.
2. Download `LibreFlight-mac.zip` from the Releases page and unzip it in the repository folder, so that `LibreFlight.app` is next to `build.sh`. The first build copies the models, scenery and sounds out of it.
3. Run `./build.sh`. After changing only code, `./build.sh quick` is faster.

To run the flight model tests:

```bash
clang++ -std=c++20 -O2 -ffast-math -w src/test_flight.cpp -o /tmp/test_flight && /tmp/test_flight
```

## Where things are

| Path | What it is |
|---|---|
| `src/main.mm`, `src/app.h` | The app, menus, input, and the simulation around the aircraft |
| `src/flight.h`, `src/planes.h`, `src/aero_tables.h` | Flight model, numbers for each aircraft, F-16 aerodynamic tables |
| `src/render.h`, `src/shaders.metal` | Renderer and shaders |
| `src/world.h` | Terrain, trees and buildings |
| `src/fleet.h`, `src/audio.h`, `src/ui.h` | Other aircraft and wreckage, sound, text and drawing |
| `tools/` | Scripts that made the game files |

## Make the game files again

This is only needed to change the models or the scenery. It needs Python 3 and Blender 5.

- **Aircraft:** `tools/fetch_planes.sh` downloads the original projects. `tools/build_aircraft.py` converts the F-16, and `tools/build_planes.sh` converts the rest.
- **Scenery:** `tools/fetch_tiles.py swiss`, `eox` and `dem`, and `tools/fetch_core.py`, download the photos and heights. Then compile and run `tools/pack_terrain.mm` from the main folder.
- **Trees and airport:** `tools/build_trees.py` and `tools/build_airport.py`, run in Blender.
- **Sounds and ground textures:** `tools/collect_media.sh`.
- **Buildings:** `tools/build_buildings.py`. It reads OpenStreetMap exports from `web/osm/`, which are not included.

These scripts were written for one machine, so expect to adjust a few things.

## Licence

The code is under the [GNU General Public License, version 3](LICENSE). The aircraft, sounds, photos and map data come from other people and keep their own licences. They are all listed in [CREDITS.txt](CREDITS.txt).

LibreFlight is a hobby project. It is not connected to or approved by any aircraft maker, airline or air force, and it is not for real flight training.
