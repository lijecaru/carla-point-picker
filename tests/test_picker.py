"""Tests on CARLA's Town01 OpenDRIVE file (tests/data/Town01.xodr, not committed: copy it from a
CARLA install, CarlaUE4/Content/Carla/Maps/OpenDrive/Town01.xodr). No server needed."""
import json
import math
from pathlib import Path

import pytest

carla = pytest.importorskip("carla")
import carla_point_picker as cpp

XODR = Path(__file__).parent / "data" / "Town01.xodr"
pytestmark = pytest.mark.skipif(not XODR.exists(), reason="Town01.xodr not present")


@pytest.fixture
def picker(tmp_path):
    cmap, text = cpp.map_from_xodr(XODR)
    return cpp.Picker(cmap, text, tmp_path / "pts.json")


def test_snap_to_lane_and_heading(picker):
    rec = picker.add(100.0, 57.0)  # between the two lanes of a straight road
    assert rec is not None
    wp = picker.cmap.get_waypoint(cpp.carla.Location(x=rec["x"], y=rec["y"]))
    assert abs(wp.transform.location.x - rec["x"]) < 0.01
    assert rec["z"] == pytest.approx(wp.transform.location.z + cpp.SPAWN_Z_OFFSET_M, abs=1e-3)
    assert rec["yaw"] == pytest.approx(wp.transform.rotation.yaw % 360.0, abs=1e-3)


def test_flip_undo_remove_ids(picker):
    a = picker.add(100.0, 55.0)
    picker.add(150.0, 55.0)
    picker.add(200.0, 55.0)
    y0 = picker.points[-1]["yaw"]
    picker.flip_last()
    assert math.isclose((picker.points[-1]["yaw"] - y0) % 360.0, 180.0, abs_tol=1e-3)
    picker.undo()
    assert len(picker.points) == 2
    picker.remove_nearest(a["x"], a["y"])
    assert [p["id"] for p in picker.points] == [0]


def test_save_and_load_roundtrip(picker):
    picker.add(100.0, 55.0)
    picker.add(150.0, 55.0)
    doc = picker.save()
    assert doc["map"] == "Town01" and len(doc["xodr_sha256"]) == 64
    ts = cpp.load_transforms(picker.out_path)
    assert len(ts) == 2
    p = json.loads(picker.out_path.read_text())["points"][1]
    assert ts[1].location.x == pytest.approx(p["x"]) and ts[1].rotation.yaw == pytest.approx(p["yaw"])


def test_draw(picker, tmp_path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots()
    picker.draw_map(ax)
    picker.add(100.0, 55.0)
    picker.redraw_points(ax)
    fig.savefig(tmp_path / "map.png")
    assert (tmp_path / "map.png").stat().st_size > 10_000
