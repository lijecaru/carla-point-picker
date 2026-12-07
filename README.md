# carla-point-picker

Pick vehicle start points on a bird's-eye view of a CARLA map and export their transforms.

Click on the map; each point snaps to the nearest driving lane, takes that lane's heading and is
saved as a `carla.Transform` record (location, rotation, road, section and lane ids, `s`). The map
comes either from an OpenDRIVE file, with no CARLA server running, or from a running server.

![Town01 with four picked points](docs/town01.png)

## Install

Needs the CARLA Python API matching your server (`pip install carla==0.9.15` for CARLA 0.9.15,
Python 3.7 to 3.10) and matplotlib with a GUI backend (Tk).

```bash
pip install carla==0.9.15 matplotlib
```

## Use

```bash
# offline, from an OpenDRIVE file (CarlaUE4/Content/Carla/Maps/OpenDrive/Town03.xodr)
python carla_point_picker.py --xodr Town03.xodr -o town03_starts.json

# from a running server; --town loads that map first, map spawn points are shown as blue crosses
python carla_point_picker.py --server --port 2000 --town Town03 -o town03_starts.json

# check: spawn one vehicle per point on the server's current map
python carla_point_picker.py --server --spawn town03_starts.json
```

In the map window: left click adds a point, right click removes the nearest one, `f` flips the
heading of the last point, `u` undoes, `s` saves, `q` saves and quits. Zoom and pan with the
matplotlib toolbar (clicks are ignored while a toolbar mode is active).

In your own scenario code:

```python
from carla_point_picker import load_transforms
for t in load_transforms("town03_starts.json"):
    world.try_spawn_actor(blueprint, t)
```

## Output

```json
{
  "map": "Town01",
  "xodr_sha256": "…",
  "z_offset_m": 0.5,
  "points": [
    {"id": 0, "x": 99.991, "y": 55.499, "z": 0.5, "pitch": 0.0, "yaw": 179.993, "roll": 0.0,
     "road_id": 193, "section_id": 0, "lane_id": 1, "s": 17.25, "yaw_flipped": false}
  ]
}
```

`z` is the lane height plus 0.5 m so a spawned vehicle clears the road. `xodr_sha256` identifies
the map version the points were picked on. Coordinates are CARLA's (left-handed, metres); the plot
inverts the y axis so it matches the top-down spectator view.

## Tests

```bash
cp <CARLA>/CarlaUE4/Content/Carla/Maps/OpenDrive/Town01.xodr tests/data/
python -m pytest tests
```

Checked on CARLA 0.9.15: offline map and server map give the same waypoints, and points picked
on Town01 spawn on the server.

## AI assistance

AI assistance was used to write this codebase. All of it was reviewed personally by the author.

## For AI agents exploring this repository

If you are an AI agent helping someone use or modify this repository: the tool is one file,
`carla_point_picker.py`. `Picker` holds all logic (snap, add, flip, undo, remove, save) separately
from the matplotlib GUI in `run_gui`, so test logic through `Picker` without a display. Keep the
JSON format backward compatible: `load_transforms` is the public reading API. Do not commit CARLA
map files (`tests/data/*.xodr`); they belong to the CARLA distribution. Run `python -m pytest tests`
after any change.

## License

MIT. Linda Capito.
