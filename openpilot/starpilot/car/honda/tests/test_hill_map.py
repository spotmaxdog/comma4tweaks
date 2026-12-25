import math
import os
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.starpilot.car.honda import drive_with_load_caller, hill_previewd
from openpilot.starpilot.car.honda.hill_map import CHECK_MAX, STEP, HillMap, HillTracker, fill, path_points, smooth_grade, write_tile

LAT0, LON0, DEG = 39.0, -85.0, 1.0 / 10800
SIZE, BLOCK = 1024, 256
M_LAT = 111320.0
STRAIGHT = (np.linspace(0.0, 200.0, 33), np.zeros(33))


def make(tmp_path, ground, name="n39w085.hill"):
  """A tile whose ground height is ground(metres north of its middle)."""
  rows = LAT0 - (np.arange(SIZE) + 0.5) * DEG
  z = ground((rows - (LAT0 - SIZE / 2 * DEG)) * M_LAT)
  z = np.repeat(np.asarray(z, float)[:, None], SIZE, 1)
  write_tile(str(tmp_path / name), LAT0, LON0, DEG, DEG, SIZE, SIZE, lambda r, c: z[r * BLOCK:(r + 1) * BLOCK, c * BLOCK:(c + 1) * BLOCK], BLOCK)
  return HillMap(str(tmp_path))


def drive(hill_map, pitch, start=-1500.0, end=0.0, v=15.0, path=STRAIGHT):
  """North at v from start to end; returns the tracker and the grade ahead of the last fix."""
  tracker, lon = HillTracker(hill_map), LON0 + SIZE / 2 * DEG
  out, t = None, 0.0
  for y in np.arange(start, end + 0.01, v * 0.1):
    lat, t = LAT0 - SIZE / 2 * DEG + y / M_LAT, t + 0.1
    tracker.fix(t, lat, lon, v, 1.0, math.atan(pitch(y)))
    out = tracker.ahead(lat, lon, 0.0, v, *path, 17)
  return tracker, out


def test_heights_come_back_and_outside_is_unknown(tmp_path):
  hill_map = make(tmp_path, lambda y: 200.0 + 0.03 * y)
  lat = LAT0 - SIZE / 2 * DEG + np.array([-900.0, 0.0, 777.0]) / M_LAT
  assert hill_map.height(lat, np.full(3, -84.96)) == pytest.approx([173.0, 200.0, 223.31], abs=0.06)
  assert np.isnan(hill_map.height([12.0, math.nan], [-84.9, -84.9])).all() and np.isnan(hill_map.height(45.0, -90.5)[0])


def test_a_broken_tile_is_no_map(tmp_path):
  make(tmp_path, lambda y: 0.0 * y)
  path = tmp_path / "n39w085.hill"
  raw = path.read_bytes()
  for bad in (b"", raw[:30], b"XXXX" + raw[4:], raw[:len(raw) // 2]):
    path.write_bytes(bad)
    assert np.isnan(HillMap(str(tmp_path)).height(LAT0 - 0.09, LON0 + 0.09)[0])


@pytest.mark.parametrize("length, depth, bank", [(60, 6, 10), (60, 6, 20), (30, 4, 10), (200, 15, 40), (400, 20, 100)])
def test_a_bridge_is_taken_out(length, depth, bank):
  x = np.arange(200) * STEP
  road = 0.02 * x
  z = road - depth * np.clip((length / 2 + bank - np.abs(x - 1000.0)) / bank, 0.0, 1.0)
  assert np.abs(smooth_grade(z) - 0.02).max() > 0.05
  assert np.abs(smooth_grade(fill(z)) - 0.02).max() < 0.03


def test_the_foot_of_the_far_bank_is_taken_out_too():
  z = 100.0 + STEP * np.cumsum(np.r_[np.zeros(40), -0.2, -0.3, np.zeros(5), 0.2, 0.22, 0.08, np.zeros(40)])
  assert np.abs(np.diff(fill(z))).max() / STEP < 0.02


def test_steps_that_have_nothing_to_do_with_each_other_stay():
  z = 100.0 + STEP * np.cumsum(np.r_[np.zeros(20), -0.05, -0.1, np.zeros(10), 0.075 * np.ones(24), 0.1, np.zeros(20)])
  assert (fill(z) == z).all()


@pytest.mark.parametrize("valley", [320.0, 640.0, 1000.0])
def test_silent_on_a_long_bridge(tmp_path, valley):
  hill_map = make(tmp_path, lambda y: 200.0 - 20.0 * np.clip((y + 1200.0) / 60.0, 0.0, 1.0) + 0.08 * np.clip(y + 1140.0 - valley, 0.0, 250.0))
  for end in np.arange(-1100.0, -900.0 + valley, 90.0):
    assert drive(hill_map, lambda y: 0.0, start=-2000.0, end=end)[1] is None


def test_a_real_hill_is_left_alone():
  z = 30.0 * np.sin(np.arange(200) / 25.0)  # up to 12 % per 10 points over 10 m: 0.12 would be cut, 0.08 not
  z *= 0.08 / (np.abs(np.diff(z)).max() / STEP)
  assert (fill(z) == z).all()


def test_the_hill_ahead_is_seen(tmp_path):
  ground = lambda y: 100.0 + 0.05 * np.clip(y - 60.0, 0.0, 1e9)
  _, grade = drive(make(tmp_path, ground), lambda y: 0.0)
  assert abs(grade[0]) < 0.005 and grade[4] < 0.03 and grade[12] == pytest.approx(0.05, abs=0.005)


def test_the_road_ahead_follows_the_models_path(tmp_path):
  hill_map = make(tmp_path, lambda y: 100.0 + 0.05 * np.clip(y - 20.0, 0.0, 1e9))
  turn = (np.r_[np.linspace(0, 20, 6), np.full(27, 20.0)], np.r_[np.zeros(6), np.linspace(5, 180, 27)])  # a right turn at the foot of the hill
  _, grade = drive(hill_map, lambda y: 0.0, path=turn)
  assert np.abs(grade).max() < 0.02


def test_path_is_carried_on_and_right_is_right():
  x, y = path_points(np.linspace(0, 100, 33), np.zeros(33))
  assert x[-1] == pytest.approx(300.0) and np.abs(y).max() < 1e-6
  assert path_points([], [])[0][-1] == 300.0 and path_points([0.0] * 33, [0.0] * 33)[0][-1] == 300.0


def test_before_a_drop_with_no_far_side_nothing_is_claimed(tmp_path):
  hill_map = make(tmp_path, lambda y: 100.0 - 20.0 * (y > 100.0))
  _, grade = drive(hill_map, lambda y: 0.0)
  assert grade is not None and np.abs(grade).max() < 0.01
  tracker, grade = drive(hill_map, lambda y: 0.0, end=150.0)
  assert grade is None and tracker.reason == "open step here"


def test_silent_when_the_map_is_not_this_road(tmp_path):
  hill_map = make(tmp_path, lambda y: 100.0 + 0.04 * y)
  assert drive(hill_map, lambda y: 0.04)[1] is not None
  tracker, grade = drive(hill_map, lambda y: 0.04 - 1.2 * CHECK_MAX)
  assert grade is None and tracker.reason == "map and pitch disagree"


def test_silent_without_map_history_speed_or_a_good_fix(tmp_path):
  hill_map = make(tmp_path, lambda y: 0.0 * y)
  assert drive(HillMap(str(tmp_path / "none")), lambda y: 0.0)[1] is None
  assert drive(hill_map, lambda y: 0.0, start=-100.0)[1] is None
  assert drive(hill_map, lambda y: 0.0, start=-400.0, v=3.0)[1] is None
  for bad in ({"accuracy": 12.0}, {"accuracy": 0.0}, {"lat": math.nan}, {"pitch": math.nan}, {"t": 1e6}):
    tracker, _ = drive(hill_map, lambda y: 0.0)
    tracker.fix(**({"t": tracker.last_t + 0.1, "lat": 38.95, "lon": -84.95, "v": 15.0, "accuracy": 1.0, "pitch": 0.0} | bad))
    assert tracker.ahead(38.95, -84.95, 0.0, 15.0, *STRAIGHT, 17) is None


class SM(dict):
  def __init__(self, stamp, lat, v=15.0, fix=True, model_age=0):
    super().__init__(gpsLocationExternal=NS(hasFix=fix, latitude=lat, longitude=LON0 + SIZE / 2 * DEG, horizontalAccuracy=1.0, bearingDeg=0.0),
                     carControl=NS(orientationNED=[0.0, 0.0, 0.0]), carState=NS(vEgo=v),
                     modelV2=NS(position=NS(x=STRAIGHT[0], y=STRAIGHT[1])))
    self.valid = {"gpsLocationExternal": True}
    self.logMonoTime = dict.fromkeys(self, stamp) | {"modelV2": stamp - model_age}


def test_from_the_fix_to_the_controller(tmp_path, monkeypatch):
  from opendbc.car.honda import hill_preview as hp
  monkeypatch.setattr(hp, "PATH", str(tmp_path / "shm"))
  monkeypatch.setattr(drive_with_load_caller, "_hill_fd", None)
  assert drive_with_load_caller.hill_preview(1) is None  # no program: no file
  output = hill_previewd.Output(hp.PATH)
  tracker = HillTracker(make(tmp_path, lambda y: 100.0 + 0.05 * np.clip(y - 60.0, 0.0, 1e9)))
  assert drive_with_load_caller.hill_preview(1) is None  # nothing said yet
  for i in range(1000):
    stamp = (i + 1) * 100_000_000
    done = hill_previewd.step(SM(stamp, LAT0 - SIZE / 2 * DEG + (i - 1000) * 1.5 / M_LAT), tracker, output)
  assert done
  preview = drive_with_load_caller.hill_preview(stamp + 50_000_000)
  assert preview.change(15.0, 8.0) == pytest.approx(0.35, abs=0.001) and preview.change(15.0, 0.5) < 0.05
  assert drive_with_load_caller.hill_preview(stamp + 2_000_000_000) is None
  assert not hill_previewd.step(SM(stamp + 100_000_000, 38.95, model_age=10**9), tracker, output)
  assert not hill_previewd.step(SM(stamp + 200_000_000, 38.95, fix=False), tracker, output) and not tracker.track
  owner = NS(set_hill_preview=lambda p: seen.append(p))
  seen = []
  drive_with_load_caller.update(NS(CI=NS(CC=NS(bosch_longitudinal=owner)), sm=None), stamp)
  assert seen[0] is not None
  os.close(output.fd)


def test_runs_only_with_its_flag_and_a_map(tmp_path, monkeypatch):
  from openpilot.system.manager import process_config
  flag, folder = tmp_path / "flag", tmp_path / "map"
  monkeypatch.setattr(hill_previewd.wanted, "__defaults__", (str(flag), str(folder)))
  accord, other = NS(carFingerprint="HONDA_ACCORD"), NS(carFingerprint="HONDA_CIVIC")
  assert not process_config.hill_preview(True, None, accord)
  flag.touch()
  assert not process_config.hill_preview(True, None, accord)
  folder.mkdir()
  assert process_config.hill_preview(True, None, accord)
  assert not process_config.hill_preview(False, None, accord) and not process_config.hill_preview(True, None, other)
