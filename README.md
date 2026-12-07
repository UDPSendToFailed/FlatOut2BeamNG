# FlatOut 2 to BeamNG.drive Track Converter

Converts FlatOut 2 tracks directly from `data.bfs` into standalone BeamNG.drive level mods (`.zip`).

## What gets converted

- Static track geometry, buildings, bridges, and road surfaces with dual-UV lightmaps and detail maps
- 3D trees (solid trunks and alpha-tested foliage)
- 360-degree horizon backdrop sky cylinder
- Animated LED arrow boards and emissive signs
- Surface-specific ground physics (asphalt, concrete, dirt, sand, gravel, grass, mud, wood, metal)
- Full dynamic breakable prop clusters parsed from `track_geom.w32` and `dynamic_objects.bed` (barrels, fences, signs, cones, poles, gates, crates)
- Native BeamNG sky, drifting clouds, sun flare, and Time of Day support
- Exact spawn grid positions from `startpoints.bed`

## Requirements

- Python 3.9+
- Pillow (`pip install -r requirements.txt`)
- A copy of FlatOut 2 (`data.bfs`)

## Usage

List all tracks inside `data.bfs`:

```bash
python convert_flatout2.py --list --bfs "C:/Games/FlatOut2/data.bfs"
```

Convert a single track:

```bash
python convert_flatout2.py canal/canal1/a --bfs "C:/Games/FlatOut2/data.bfs"
```

Convert all tracks matching a theme (for example `forest`, `desert`, `city`, `fields`, `canal`, `racing`, `arena`):

```bash
python convert_flatout2.py forest --bfs "C:/Games/FlatOut2/data.bfs"
```

Convert every track in `data.bfs`:

```bash
python convert_flatout2.py --all --bfs "C:/Games/FlatOut2/data.bfs"
```

Build the optional shared soundtrack mod (`fo2_soundtrack.zip`):

```bash
python convert_flatout2.py --soundtrack --bfs "C:/Games/FlatOut2/data.bfs"
```

If `data.bfs` is in the current directory or the parent directory, you can omit `--bfs`.

### CLI options

- `track` : Track path (`canal/canal1/a`), theme filter (`forest`), or `all`
- `--bfs PATH` : Path to `data.bfs` or the FlatOut 2 install folder
- `--out DIR` : Output directory for generated `.zip` files (default: `./output`)
- `--title NAME` : Custom in-game map name when converting a single track
- `--list` : Print all tracks found in `data.bfs` and exit
- `--all` : Convert every track in `data.bfs`
- `--soundtrack` : Build the shared `fo2_soundtrack.zip` music mod from `data.bfs`
- `--help` : Show usage and options

## Installing in BeamNG.drive

Copy the generated `.zip` file(s) from `./output` into your BeamNG.drive mods folder:

```text
%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods\
```

Launch BeamNG.drive and pick the track from Freeroam.

## In-game controls

Each converted map includes a small `FlatOut 2 Track Controls` window:

- **Reset All Props** respawns all breakable props back to their starting positions.
- **Prop Impact Feel** switches live between `Realistic` (full prop weights) and `Arcade` (lighter props for low car damage when smashing through clutter at speed).
- **Soundtrack** plays the FlatOut 2 music tracks with Play/Stop, Prev/Next, Shuffle, and Volume controls whenever `fo2_soundtrack.zip` is installed.
- **Advanced Physics Tuning** exposes live spring, damping, and snap-force multipliers if you want to experiment.

## Notes

- Prop clusters sleep automatically when far from the player and wake up as you approach, keeping frame rates smooth even on maps with 4,000+ breakable props.
- No game assets are included in this repository. You must supply your own `data.bfs` from FlatOut 2.

## Known issues

- **Missing large lakes and rivers on some maps**: Small puddles and creek strips stored as track geometry render normally, but FlatOut 2 handles large flat lakes and rivers through a separate engine-level `WaterPlane` defined in its binary `flatout2.db` database, which is not parsed yet.
- **Occasional prop swaying or self-collapse**: FlatOut 2 freezes sleeping props completely until touched, whereas BeamNG simulates every active prop as a live JBeam spring-mass body. A few props that overlap static walls or roofs in the original 2006 geometry can gently sway, shift, or break loose on their own. You can use the in-game `FlatOut 2 Track Controls` window to reset props or tweak physics live.
