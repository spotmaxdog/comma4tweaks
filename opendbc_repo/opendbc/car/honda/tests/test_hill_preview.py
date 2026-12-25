"""The grade ahead for the clear-road cruise holds (hill_preview.py, bosch_dwl.CityHold and HighwayThrottle). Simulated only."""
import math
from itertools import pairwise

import numpy as np
import pytest

from opendbc.car.honda import hill_preview as hp
from opendbc.car.honda.bosch_dwl import HOLD_GAS_BP, HOLD_GAS_V, MPH
from opendbc.car.honda.hill_preview import CHANGE_DOWN_MAX, CHANGE_UP_MAX, POINTS, STALE_NS, STEP, HillPreview, decode, encode
from opendbc.car.honda.tests.test_bosch_lead_follow import DT
from opendbc.car.honda.tests.test_city_hold import Car

NOW = 5_000_000_000
G = 9.81


def test_round_trip_and_age():
  preview = decode(encode(NOW - 200_000_000, [0.01 * i for i in range(POINTS)]), NOW)
  assert preview.age_s == pytest.approx(0.2)
  assert preview.change(15.0, 2.0) == pytest.approx(0.03, abs=1e-6)  # 30 m of 0.001 per m, whatever the age


def test_anything_wrong_is_unknown():
  good = encode(NOW, [0.0] * POINTS)
  assert decode(good, NOW) is not None and decode(good, NOW + STALE_NS) is not None
  assert decode(good, NOW + STALE_NS + 1) is None and decode(good, NOW - 1) is None
  assert decode(b"", NOW) is None and decode(good[:-1], NOW) is None and decode(good + b"x", NOW) is None
  assert decode(bytes([good[0] ^ 1]) + good[1:], NOW) is None
  assert decode(good[:20] + bytes([good[20] ^ 1]) + good[21:], NOW) is None
  for bad in (math.nan, math.inf, 5.0):
    assert decode(encode(NOW, [0.0] * (POINTS - 1) + [bad]), NOW) is None


def test_the_mean_takes_the_present_grade_where_the_map_ends():
  hill_term = [0.0] * 11 + [0.5] * (POINTS - 11)
  assert HillPreview(0, hill_term, known=11).mean(20.0, 10.0, 0.0) == 0.0
  assert HillPreview(0, hill_term).mean(20.0, 10.0, 0.0) == pytest.approx(0.5 * 10 / 21)
  assert decode(encode(NOW, hill_term, 11), NOW).known == 11


def test_change_is_limited_and_never_reads_past_the_end():
  assert HillPreview(0, [0.0] + [2.0] * (POINTS - 1)).change(15.0, 2.0) == CHANGE_UP_MAX
  assert HillPreview(0, [0.0] + [-2.0] * (POINTS - 1)).change(15.0, 2.0) == -CHANGE_DOWN_MAX
  assert HillPreview(0, [0.1] * POINTS, 0.8).change(60.0, 9.0) == 0.0


class HillCar(Car):
  """Drives over road(x); the map says told(x) (None: no map)."""
  def __init__(self, road, told=None, **kw):
    super().__init__(**kw)
    self.road, self.told, self.x = road, told, 0.0

  def drive(self, seconds, **kw):
    for _ in range(round(seconds / DT)):
      if self.told is not None:
        self.lon.set_hill_preview(HillPreview(0, [self.told(self.x + i * STEP) for i in range(POINTS)]))
      self.step(hill=self.road(self.x), **kw)
      self.x += self.v * DT
    return self


def hill(grade, start=700.0, length=300.0):
  return lambda x: G * grade * min(max((x - start) / 40.0, 0.0), 1.0, max((start + length - x) / 40.0, 0.0))


def flat(x):
  return 0.0


@pytest.mark.parametrize("vs", [30.0, 35.0, 45.0])
@pytest.mark.parametrize("grade", [0.03, 0.05])
def test_a_climb_is_met_with_the_gas_already_on(vs, grade):
  without, with_map = (HillCar(hill(grade), told, vs=vs).drive(90.0) for told in (None, hill(grade)))
  late = slice(round(20.0 / DT), None)
  swing = [max(car.speed[late]) - min(car.speed[late]) for car in (with_map, without)]
  assert swing[0] < 0.95 * swing[1]
  if grade == 0.05:
    assert min(with_map.speed[late]) > 0.75 * min(without.speed[late])  # less sag
  assert max(with_map.gas) <= max(without.gas)


@pytest.mark.parametrize("vs", [30.0, 35.0, 45.0, 52.0])
@pytest.mark.parametrize("told", [hill(0.05), hill(0.15), hill(0.15, length=100.0), hill(-0.15), hill(0.15, length=5000.0)])
def test_a_false_hill_costs_little(vs, told):
  car = HillCar(flat, told, vs=vs).drive(90.0)
  assert -2.4 < min(car.speed) and max(car.speed) < 2.0
  assert not car.lon.bosch_braking


def test_a_constant_error_of_the_map_changes_nothing():
  a, b = HillCar(flat).drive(30.0), HillCar(flat, lambda x: 0.4).drive(30.0)
  assert a.gas == b.gas


@pytest.mark.parametrize("source", ["lead0", "e2e", "cruise_shaped", "cruise_stop", None])
def test_only_the_clear_road_hold_reads_it(source):
  a = HillCar(flat).drive(20.0, source=source, accel=0.1)
  b = HillCar(flat, hill(0.15, start=0.0)).drive(20.0, source=source, accel=0.1)
  assert a.gas == b.gas


def need(vs):
  return float(np.interp(vs * MPH, HOLD_GAS_BP, HOLD_GAS_V))


@pytest.mark.parametrize("vs", [60.0, 66.0, 72.0])
def test_highway_the_foot_leads_a_hill(vs):
  road = hill(0.02, start=1500.0, length=500.0)
  without, with_map = (HillCar(road, told, vs=vs, need=need(vs)).drive(100.0) for told in (None, road))
  foot = round((1500.0 - 100.0) / (vs * MPH) / DT)  # 100 m before the foot of the hill
  assert with_map.gas[foot] > without.gas[foot] + 8.0
  climb = slice(foot, foot + round(600.0 / (vs * MPH) / DT))
  assert np.mean(with_map.speed[climb]) > np.mean(without.speed[climb]) + 0.4
  assert min(with_map.speed) > min(without.speed) - 0.1  # it lets go before the top too, so the lowest speed is about the same
  assert max(with_map.gas) < max(without.gas) - 5.0      # and the engine is pushed less
  assert sum(abs(b - a) for a, b in pairwise(with_map.gas)) < 1.1 * sum(abs(b - a) for a, b in pairwise(without.gas))


@pytest.mark.parametrize("vs", [60.0, 72.0])
@pytest.mark.parametrize("told", [hill(0.05, length=500.0), hill(0.15), hill(-0.15), hill(0.15, length=9000.0)])
def test_highway_a_false_hill_costs_little(vs, told):
  car = HillCar(flat, told, vs=vs, need=need(vs)).drive(90.0)
  assert -3.2 < min(car.speed) and max(car.speed) < 2.6
  assert not car.lon.bosch_braking


@pytest.mark.parametrize("vs", [60.0, 66.0, 72.0])
@pytest.mark.parametrize("grade", [0.04, -0.05])
def test_a_one_frame_source_flip_moves_the_foot_no_more_than_without_a_map(vs, grade):
  car = HillCar(flat, hill(grade, start=700.0, length=5000.0), vs=vs, need=need(vs))
  car.drive((700.0 - 90.0) / (vs * MPH))
  before = car.gas[-1]
  assert abs(before - need(vs)) > 12.0  # the map is at work
  car.step(source="lead0", accel=0.1)
  after = car.drive(0.6).gas[-round(0.4 / DT):]
  assert max(abs(g - before) for g in after) < 26.0 and (after[-1] - need(vs)) * grade > 0.0


@pytest.mark.parametrize("kw", [{"gas": True}, {"source": "lead0", "accel": 0.0}])
def test_highway_nothing_of_the_map_is_left_after_an_interruption(kw):
  car = HillCar(flat, hill(0.05, start=500.0, length=5000.0), vs=65.0, need=need(65.0)).drive(12.0)
  assert car.lon.dwl.throttle.ahead > 10.0
  car.lon.set_hill_preview(None)
  for _ in range(round(1.0 / DT)):
    car.step(**kw)
  car.step()
  assert car.lon.dwl.throttle.ahead == 0.0


def test_highway_a_climb_adds_nothing_well_over_the_set_speed_or_against_a_plan_that_slows():
  for kw, off in (({}, 3.0), ({"accel": -0.05}, 0.0)):
    gas = [HillCar(flat, told, vs=65.0, off=off, need=need(65.0)).drive(2.0, **kw).gas for told in (None, hill(0.1, start=20.0))]
    assert gas[0] == gas[1]


def test_highway_an_offset_of_the_map_is_learned_away():
  car = HillCar(flat, lambda x: 0.1, vs=65.0, need=need(65.0)).drive(90.0)
  assert car.lon.dwl.throttle.bias == pytest.approx(-0.1, abs=0.01) and abs(car.lon.dwl.throttle.ahead) < 2.0


@pytest.mark.parametrize("kw", [{"gas": True}, {"source": "lead0", "accel": 0.0}])
def test_nothing_of_the_map_is_left_after_an_interruption(kw):
  gas = []
  for told in (None, hill(0.05, start=270.0, length=5000.0)):
    car = HillCar(flat, told, vs=45.0).drive(14.0)  # just before the claimed climb
    car.told = None
    car.lon.set_hill_preview(None)
    ahead = car.lon.dwl.city.ahead
    for _ in range(round(1.0 / DT)):
      car.step(**kw)
    for _ in range(round(1.0 / DT)):
      car.step()  # cruise again
    gas.append((ahead, car.lon.dwl.city.ahead))
  assert gas[0] == (0.0, 0.0) and gas[1][0] > 0.1 and gas[1][1] == 0.0


@pytest.mark.parametrize("off", [1.5, 2.0])
def test_a_climb_adds_nothing_well_over_the_set_speed(off):
  gas = [HillCar(flat, told, vs=35.0, off=off).drive(1.0).gas for told in (None, hill(0.1, start=20.0))]
  assert max(b - a for a, b in zip(*gas, strict=True)) < 12.0


def test_a_climb_adds_nothing_against_a_plan_that_slows():
  gas = [HillCar(flat, told, vs=45.0).drive(4.0, accel=-0.05).gas for told in (None, hill(0.1, start=20.0))]
  assert gas[0] == gas[1]
