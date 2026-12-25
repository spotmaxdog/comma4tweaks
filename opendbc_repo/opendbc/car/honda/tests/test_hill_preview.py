"""The grade ahead for the low-speed cruise hold (hill_preview.py, bosch_dwl.CityHold). Simulated only."""
import math

import pytest

from opendbc.car.honda import hill_preview as hp
from opendbc.car.honda.bosch_dwl import MPH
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


def test_not_used_on_the_highway():
  a, b = (HillCar(flat, told, vs=65.0).drive(30.0) for told in (None, hill(0.1, start=300.0)))
  assert a.gas == b.gas
  assert 26.0 / MPH > 57.0  # the fade ends inside the hold's own range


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
    car.step()
    gas.append((ahead, car.lon.dwl.city.ahead))
  assert gas[0] == (0.0, 0.0) and gas[1][0] > 0.1 and gas[1][1] == 0.0


@pytest.mark.parametrize("off", [1.5, 2.0])
def test_a_climb_adds_nothing_well_over_the_set_speed(off):
  gas = [HillCar(flat, told, vs=35.0, off=off).drive(1.0).gas for told in (None, hill(0.1, start=20.0))]
  assert max(b - a for a, b in zip(*gas, strict=True)) < 12.0


def test_a_climb_adds_nothing_against_a_plan_that_slows():
  gas = [HillCar(flat, told, vs=45.0).drive(4.0, accel=-0.05).gas for told in (None, hill(0.1, start=20.0))]
  assert gas[0] == gas[1]
