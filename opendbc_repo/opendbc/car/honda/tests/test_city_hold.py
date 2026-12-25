"""The low-speed cruise hold (bosch_dwl.CityHold) through the real BoschLongitudinal. Simulated only."""
import math

import pytest

from opendbc.car.honda import bosch_dwl as bc
from opendbc.car.honda.bosch_dwl import GLIDE_GAS, MODE_HOLD, MPH, band_for, deadband_cruise_request
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, frame


class Car:
  def __init__(self, vs=35.0, off=0.0, need=108.0, dwl=True):
    self.lon = accord(source="cruise", dwl=dwl)
    self.lon.set_factors(0.37, 0.1)
    self.vs, self.v, self.a, self.plan, self.need = vs * MPH, (vs + off) * MPH, 0.0, 0.0, need
    self.gas, self.speed = [], []

  def step(self, accel=None, source="cruise", hill=0.0, **kw):
    e, band = self.v - self.vs, band_for(self.vs)
    ask = deadband_cruise_request(e, band)
    if e < -band.below:
      ask = max(ask, min(0.6, -0.35 * e))
    self.plan = accel if accel is not None else min(ask, self.plan + 0.4 * DT)
    cc, cs = frame(v=self.v, **kw)
    cc.hudControl.setSpeed, cs.out.aEgo = self.vs / self.lon.set_speed_factor, self.a
    self.lon.set_plan_source(source)
    self.lon.observe_orientation([0.0, hill / 9.81, 0.0])
    out = self.lon.update(cc, cs, self.plan)
    sent = 0.0 if out[3] or out[2] <= -0.2 else out[1]
    self.a += (0.0021 * (sent - self.need) - 0.9 * hill + (min(out[0], 0.0) if out[3] else 0.0) - self.a) * DT / 0.35
    self.v = max(0.0, self.v + self.a * DT)
    self.gas.append(sent)
    self.speed.append((self.v - self.vs) / MPH)
    return out

  def run(self, seconds, **kw):
    for _ in range(round(seconds / DT)):
      self.step(**kw)
    return self


@pytest.mark.parametrize("vs", [25.0, 35.0, 45.0, 55.0, 57.0])
@pytest.mark.parametrize("need", [80.0, 108.0, 150.0])
def test_one_steady_gas_holds_the_set_speed(vs, need):
  car = Car(vs, need=need).run(90.0)
  late = car.gas[-round(30.0 / DT):]
  assert car.lon.dwl_mode == MODE_HOLD and max(late) - min(late) < 30.0 and abs(sum(late) / len(late) - need) < 15.0
  assert max(map(abs, car.speed[-round(30.0 / DT):])) < 1.0 and max(map(abs, car.speed)) < 2.2


def test_a_climb_and_a_descent():
  for grade, low, high in ((0.03, -2.0, 1.5), (-0.02, -1.0, 2.5)):
    car = Car().run(40.0).run(60.0, hill=grade * 9.81)
    assert low < min(car.speed[-3000:]) and max(car.speed[-3000:]) < high


@pytest.mark.parametrize("source, accel", [("lead0", -1.0), ("e2e", -1.0), ("cruise", -1.0), ("e2e", -3.0)])
def test_a_brake_comes_on_the_frame_it_would_without_the_hold(source, accel):
  car, plain = Car().run(40.0), Car().run(40.0)
  plain.lon.dwl.city.update = lambda *a, **k: None
  plain.v, plain.a, plain.lon.bosch_last_gas = car.v, car.a, car.lon.bosch_last_gas
  first = [next(i for i in range(100) if c.step(accel=accel, source=source)[3]) for c in (car, plain)]
  assert first[0] <= first[1] and car.gas[-1] == 0.0


def test_a_gentle_slowdown_lets_go_and_the_driver_ends_it():
  car = Car().run(40.0)
  car.run(1.0, accel=-0.15)
  assert car.gas[-1] <= GLIDE_GAS + 1.0
  car = Car().run(40.0)
  car.step(gas=True)
  assert car.lon.dwl.gas is None


def test_getting_up_to_speed_is_the_plans():
  held, plain = Car(off=-10.0), Car(off=-10.0)
  plain.lon.dwl.city.update = lambda *a, **k: None
  t = [next(i for i in range(3000) if c.step() and c.speed[-1] > -1.0) for c in (held, plain)]
  assert t[0] <= t[1] + 1.0 / DT


def test_source_flips_do_not_step_the_gas_and_a_bad_gas_is_dropped():
  car = Car().run(40.0)
  for i in range(600):
    car.step(source="e2e" if i % 60 < 2 else "cruise", accel=0.02 if i % 60 < 2 else None)
  assert max(abs(b - a) for a, b in zip(car.gas[-500:], car.gas[-499:])) < 65.0
  car.lon.bosch_last_gas = math.nan
  car.step()
  assert math.isfinite(car.lon.gas)


def test_where_it_applies():
  assert not bc.city_hold_applies(band_for(20 * MPH), 20 * MPH)
  assert not bc.city_hold_applies(band_for(70 * MPH), 70 * MPH)
  for vs in (25, 35, 57):
    assert bc.city_hold_applies(band_for(vs * MPH), vs * MPH)
  assert Car(dwl=False).run(5.0).lon.dwl_mode != MODE_HOLD
