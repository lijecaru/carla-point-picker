#!/usr/bin/env python3
"""Pick vehicle start points on a bird's-eye view of a CARLA map and export their transforms.

The map comes from a running CARLA server (--host/--port, optional --town to load) or from an
OpenDRIVE file (--xodr), in which case no server is needed. A left click snaps to the nearest
driving lane and stores that waypoint's transform; the heading follows the lane direction.

Mouse and keys in the map window:
    left click      add a point (snapped to the nearest driving lane)
    right click     remove the point nearest to the cursor
    f               flip the heading of the last point by 180 degrees
    u               undo the last point
    s               save the JSON file
    q               save and quit
    scroll / toolbar  zoom and pan (matplotlib toolbar)

Output JSON: map name, OpenDRIVE SHA-256, and one record per point with location, rotation and
lane identifiers. `load_transforms()` reads it back as carla.Transform objects, and --spawn
places one vehicle per point on a running server to check the result.

Linda Capito, 2026.
"""

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

import carla

SPAWN_Z_OFFSET_M = 0.5  # lift above the road so a spawned vehicle does not collide with it


# ---------------------------------------------------------------------------------------------
# Map access
# ---------------------------------------------------------------------------------------------

def map_from_xodr(path):
    """carla.Map built client-side from an OpenDRIVE file; no server needed."""
    text = Path(path).read_text()
    return carla.Map(Path(path).stem, text), text


def map_from_server(host, port, town=None, timeout=30.0):
    client = carla.Client(host, port)
    client.set_timeout(timeout)
    world = client.load_world(town) if town else client.get_world()
    cmap = world.get_map()
    return cmap, cmap.to_opendrive(), world


def snap(cmap, x, y, lane_type=carla.LaneType.Driving):
    """Nearest waypoint of the given lane type to (x, y), or None if no lane is near."""
    return cmap.get_waypoint(carla.Location(x=x, y=y, z=0.0), project_to_road=True, lane_type=lane_type)


def point_record(wp, index, yaw_flip=False):
    t = wp.transform
    yaw = (t.rotation.yaw + (180.0 if yaw_flip else 0.0)) % 360.0
    return {
        "id": index,
        "x": round(t.location.x, 3),
        "y": round(t.location.y, 3),
        "z": round(t.location.z + SPAWN_Z_OFFSET_M, 3),
        "pitch": 0.0,
        "yaw": round(yaw, 3),
        "roll": 0.0,
        "road_id": wp.road_id,
        "section_id": wp.section_id,
        "lane_id": wp.lane_id,
        "s": round(wp.s, 3),
        "yaw_flipped": bool(yaw_flip),
    }


def save_points(path, map_name, xodr_text, points):
    doc = {
        "map": map_name,
        "xodr_sha256": hashlib.sha256(xodr_text.encode()).hexdigest(),
        "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "z_offset_m": SPAWN_Z_OFFSET_M,
        "points": points,
    }
    Path(path).write_text(json.dumps(doc, indent=2))
    return doc


def load_transforms(path):
    """List of carla.Transform from a JSON file written by this tool."""
    doc = json.loads(Path(path).read_text())
    return [
        carla.Transform(
            carla.Location(x=p["x"], y=p["y"], z=p["z"]),
            carla.Rotation(pitch=p["pitch"], yaw=p["yaw"], roll=p["roll"]),
        )
        for p in doc["points"]
    ]


# ---------------------------------------------------------------------------------------------
# Picker
# ---------------------------------------------------------------------------------------------

class Picker:
    """Map drawing and click handling. Kept separate from the GUI loop so it can be tested."""

    def __init__(self, cmap, xodr_text, out_path, spawn_points=(), resolution=2.0):
        self.cmap, self.xodr_text, self.out_path = cmap, xodr_text, Path(out_path)
        self.points, self.artists = [], []
        self.lanes = cmap.generate_waypoints(resolution)
        self.spawn_points = list(spawn_points)

    # map elements -----------------------------------------------------------------------------
    def draw_map(self, ax):
        drive = [w for w in self.lanes if w.lane_type == carla.LaneType.Driving]
        jx = [w.transform.location.x for w in drive if w.is_junction]
        jy = [w.transform.location.y for w in drive if w.is_junction]
        rx = [w.transform.location.x for w in drive if not w.is_junction]
        ry = [w.transform.location.y for w in drive if not w.is_junction]
        ax.scatter(rx, ry, s=1, c="0.35", linewidths=0, label="lane centre")
        ax.scatter(jx, jy, s=1, c="0.7", linewidths=0, label="junction")
        if self.spawn_points:
            ax.scatter([t.location.x for t in self.spawn_points], [t.location.y for t in self.spawn_points],
                       s=12, marker="x", c="tab:blue", alpha=0.5, label="map spawn points")
        ax.set_aspect("equal")
        ax.invert_yaxis()  # CARLA's y points right of +x; inverting matches the top-down spectator view
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.legend(loc="upper right", fontsize=8, markerscale=4)

    # actions ----------------------------------------------------------------------------------
    def add(self, x, y):
        wp = snap(self.cmap, x, y)
        if wp is None:
            return None
        rec = point_record(wp, len(self.points))
        self.points.append(rec)
        return rec

    def flip_last(self):
        if self.points:
            p = self.points[-1]
            p["yaw"] = round((p["yaw"] + 180.0) % 360.0, 3)
            p["yaw_flipped"] = not p["yaw_flipped"]

    def undo(self):
        if self.points:
            self.points.pop()

    def remove_nearest(self, x, y):
        if not self.points:
            return
        k = min(range(len(self.points)), key=lambda i: math.hypot(self.points[i]["x"] - x, self.points[i]["y"] - y))
        self.points.pop(k)
        for i, p in enumerate(self.points):
            p["id"] = i

    def save(self):
        return save_points(self.out_path, self.cmap.name, self.xodr_text, self.points)

    # drawing of picked points -----------------------------------------------------------------
    def redraw_points(self, ax):
        for a in self.artists:
            a.remove()
        self.artists = []
        for p in self.points:
            dx, dy = 4.0 * math.cos(math.radians(p["yaw"])), 4.0 * math.sin(math.radians(p["yaw"]))
            self.artists.append(ax.annotate("", xy=(p["x"] + dx, p["y"] + dy), xytext=(p["x"], p["y"]),
                                            arrowprops=dict(arrowstyle="-|>", color="tab:red", lw=2)))
            self.artists.append(ax.text(p["x"], p["y"], f' {p["id"]}', color="tab:red", fontsize=10,
                                        fontweight="bold", va="bottom"))


def run_gui(picker, title):
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(11, 9))
    picker.draw_map(ax)
    ax.set_title(f"{title}: left click add, right click remove, f flip, u undo, s save, q quit", fontsize=9)

    def refresh():
        picker.redraw_points(ax)
        fig.canvas.draw_idle()

    def on_click(event):
        if event.inaxes is not ax or fig.canvas.toolbar.mode:  # ignore clicks while zooming or panning
            return
        if event.button == 1:
            rec = picker.add(event.xdata, event.ydata)
            if rec:
                print(f'point {rec["id"]}: x={rec["x"]} y={rec["y"]} z={rec["z"]} yaw={rec["yaw"]} '
                      f'road={rec["road_id"]} lane={rec["lane_id"]}')
        elif event.button == 3:
            picker.remove_nearest(event.xdata, event.ydata)
        refresh()

    def on_key(event):
        if event.key == "f":
            picker.flip_last()
        elif event.key == "u":
            picker.undo()
        elif event.key in ("s", "q"):
            picker.save()
            print(f"saved {len(picker.points)} points to {picker.out_path}")
            if event.key == "q":
                plt.close(fig)
                return
        refresh()

    fig.canvas.mpl_connect("button_press_event", on_click)
    fig.canvas.mpl_connect("key_press_event", on_key)
    plt.rcParams["keymap.save"] = [k for k in plt.rcParams["keymap.save"] if k != "s"]
    plt.rcParams["keymap.quit"] = [k for k in plt.rcParams["keymap.quit"] if k != "q"]
    plt.show()


def spawn_check(world, transforms, blueprint="vehicle.lincoln.mkz_2020"):
    """Spawn one vehicle per transform; report the ones CARLA refuses (occupied or off the road)."""
    bp = world.get_blueprint_library().find(blueprint)
    actors = []
    for i, t in enumerate(transforms):
        a = world.try_spawn_actor(bp, t)
        print(f"point {i}: {'spawned' if a else 'FAILED (collision or invalid location)'}")
        if a:
            actors.append(a)
    return actors


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--xodr", help="OpenDRIVE file; works without a CARLA server")
    src.add_argument("--server", action="store_true", help="read the map from a running CARLA server")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--town", help="with --server: load this map first (e.g. Town03)")
    ap.add_argument("-o", "--out", default="points.json", help="output JSON (default points.json)")
    ap.add_argument("--resolution", type=float, default=1.0, help="lane sampling step in metres for drawing")
    ap.add_argument("--spawn", metavar="JSON", help="with --server: spawn one vehicle per point of JSON and exit")
    args = ap.parse_args(argv)

    if args.spawn and args.town:
        ap.error("--spawn uses the map already loaded on the server; drop --town")
    if args.xodr:
        if args.spawn:
            ap.error("--spawn needs --server")
        cmap, xodr = map_from_xodr(args.xodr)
        spawn_points = []
    else:
        cmap, xodr, world = map_from_server(args.host, args.port, args.town)
        if args.spawn:
            actors = spawn_check(world, load_transforms(args.spawn))
            if sys.stdin.isatty():
                input("Vehicles placed; press Enter to remove them and exit. ")
            for a in actors:
                a.destroy()
            return 0
        spawn_points = cmap.get_spawn_points()

    picker = Picker(cmap, xodr, args.out, spawn_points, args.resolution)
    run_gui(picker, cmap.name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
