"""The hold behind a lead under 45 mph (bosch_lead_hold.LOW_SPEED) through the real BoschLongitudinal. The car and the planner here are
simple stand-ins, so the cases stay near the table; 40 units off it and 3-4 % hills were run through the real planner on a bench. Simulated
only."""
import math

import pytest

from opendbc.car.honda import bosch_lead_hold as lh
from opendbc.car.honda.bosch_dwl import GLIDE_GAS, MODE_HOLD, MPH
from opendbc.car.honda.bosch_lead_hold import FollowLead
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, frame

G = 9.81


class Follow:
  def __init__(self, mph=35.0, need=113.0, dwl=True, source="lead0"):
    self.lon = accord(source=source, dwl=dwl)
    self.lon.set_factors(0.4715, 0.1)
    self.v = self.vl = mph * MPH
    self.a, self.gap, self.need, self.gas, self.brakes, self.closing = 0.0, 2.2 * self.v, need, [], 0, []

  def step(self, grade=0.0, a_lead=0.0, plan=None, **kw):
    self.vl = max(0.0, self.vl + a_lead * DT)
    closing = self.v - self.vl
    self.gap -= closing * DT
    if plan is None:
      # the real planner's slope there: 0.044 m/s^2 per m of gap, 0.15 per m/s of closing
      plan = min(0.6, max(-3.0, 0.044 * (self.gap - 2.0 * self.v) - 0.15 * closing + 0.6 * min(a_lead, 0.0)))
    cc, cs = frame(v=self.v, **kw)
    cc.hudControl.setSpeed, cs.out.aEgo = 50 * MPH, self.a
    ttc = self.gap / closing if closing > 0.1 else 99.0
    self.lon.follow_lead = FollowLead(self.gap, self.vl, closing, ttc, a_lead)
    self.lon.observe_orientation([0.0, math.atan(grade), 0.0])
    acc, gas, force, brake = self.lon.update(cc, cs, plan)
    sent = 0.0 if brake or force <= -0.2 else gas
    hill = G * math.sin(math.atan(grade))
    self.a += ((acc if brake else 0.0019 * (sent - self.need) - 0.84 * hill) - self.a) * DT / 0.3
    self.v = max(0.0, self.v + self.a * DT)
    self.brakes += bool(brake)
    self.gas.append(sent)
    self.closing.append(closing)
    return brake

  def run(self, seconds, grade=lambda t: 0.0, **kw):
    for i in range(round(seconds / DT)):
      self.step(grade=grade(i * DT), **kw)
    return self


@pytest.mark.parametrize("mph", [25.0, 35.0, 43.0])
@pytest.mark.parametrize("need", [90.0, 113.0, 130.0])
def test_a_steady_lead_gets_a_steady_foot(mph, need):
  car = Follow(mph, need).run(120.0)
  late = car.gas[-round(30.0 / DT):]
  assert car.lon.dwl_mode == MODE_HOLD and car.brakes == 0 and max(late) - min(late) < 30.0 and abs(sum(late) / len(late) - need) < 15.0


@pytest.mark.parametrize("mph, grade, period", [(25.0, 0.02, 40.0), (35.0, 0.02, 40.0), (42.0, 0.02, 50.0)])
def test_no_brake_over_ordinary_hills(mph, grade, period):
  car = Follow(mph).run(40.0).run(4 * period, grade=lambda t: grade * math.sin(2 * math.pi * t / period))
  assert car.brakes == 0 and max(map(abs, car.closing)) < 1.4


def test_the_climbs_gas_is_off_soon_after_the_crest():
  car = Follow().run(40.0).run(20.0, grade=lambda t: 0.03)
  climbing = car.gas[-1]
  car.run(4.0, grade=lambda t: -0.03)
  assert climbing > 200.0 and car.gas[-1] < 40.0


@pytest.mark.parametrize("mph", [25.0, 35.0, 42.0])
@pytest.mark.parametrize("up, down, over", [(0.04, -0.02, 4.0), (0.03, -0.02, 2.0), (0.02, -0.02, 4.0), (0.03, -0.015, 0.1)])
def test_no_brake_past_a_sharp_crest(mph, up, down, over):
  car = Follow(mph).run(40.0).run(17.0, grade=lambda t: up * min(t / 3.0, 1.0))
  car.run(25.0, grade=lambda t: up + (down - up) * min(t / over, 1.0))
  assert car.brakes == 0


@pytest.mark.parametrize("mph", [25.0, 35.0, 42.0])
def test_a_models_sudden_slowdown_cuts_the_gas_at_once(mph):
  car = Follow(mph, source="e2e").run(10.0)
  for _ in range(100):
    car.step(plan=0.6)
  assert car.gas[-1] > 200.0
  car.step(plan=-0.12)
  car.step(plan=-0.12)
  assert car.gas[-1] <= GLIDE_GAS


@pytest.mark.parametrize("mph", [25.0, 35.0, 42.0])
@pytest.mark.parametrize("source", ["lead0", "e2e"])
def test_a_pushs_gas_does_not_linger_behind_a_lead_that_brakes(mph, source):
  car = Follow(mph, source=source).run(10.0)
  for _ in range(100):
    car.step(plan=0.6)
  assert car.gas[-1] > 200.0
  for _ in range(3):
    car.step(plan=0.01, a_lead=-0.85)
  assert car.gas[-1] < 130.0


@pytest.mark.parametrize("source", ["lead0", "lead1", "e2e"])
@pytest.mark.parametrize("why", [{"plan": -0.4}, {"plan": -2.0}, {"plan": 0.0, "a_lead": -1.0}])
def test_it_lets_go_at_once(source, why):
  car = Follow(source=source).run(30.0)
  before = car.gas[-1]
  car.step(**why)
  assert not car.lon.lead_hold.holding and car.lon.gas < before


@pytest.mark.parametrize("source", ["lead0", "e2e"])
@pytest.mark.parametrize("plan", [-0.25, -0.6, -2.5])
def test_the_brake_comes_when_it_would_without_the_hold(source, plan):
  first = []
  for hold in (True, False):
    car = Follow(source=source)
    if not hold:
      car.lon.lead_hold.update = lambda *a, **k: None
    for _ in range(50):
      car.step(plan=0.02)
    first.append(next((i for i in range(100) if car.step(plan=plan)), 100))
  assert first[0] <= first[1]


def test_the_highway_is_untouched_and_stop_and_go_has_no_hold():
  assert lh.low_share(23.0) == 0.0 and lh.low_share(20.0) == 1.0
  assert lh.flat_gas(24.6) == lh.HOLD_GAS_V[2] - lh.LEAD_GAS_LESS
  car = Follow(18.0).run(5.0)
  assert car.lon.dwl_mode != MODE_HOLD


def test_no_gas_step_across_the_speeds():
  car = Follow(35.0).run(20.0)
  mark = len(car.gas)
  for a in (0.4, -0.15):
    car.run(20.0, a_lead=a)
  assert max(b - a for a, b in zip(car.gas[mark:-1], car.gas[mark + 1:])) < 10.0


def test_the_level_is_bounded_kept_through_a_brake_and_never_nan():
  car = Follow(need=300.0).run(200.0)
  level = car.lon.lead_hold.level
  assert 0.0 < level <= lh.LOW_LEVEL_MAX
  car.step(plan=-2.0)
  assert car.lon.lead_hold.level == level
  assert car.lon.lead_hold.update(math.nan, 15.0, 22.0, 0.0, FollowLead(30.0, 15.0, 0.0, 99.0, 0.0), 100.0) is None
  assert math.isfinite(car.lon.lead_hold.level)


def test_the_driver_and_drive_with_load_off():
  car = Follow().run(20.0)
  car.step(gas=True)
  assert car.lon.dwl_mode != MODE_HOLD
  assert Follow(dwl=False).run(5.0).lon.dwl_mode != MODE_HOLD


def test_glide_is_the_floor():
  assert min(Follow().run(30.0).run(20.0, grade=lambda t: -0.03).gas) in (0.0, pytest.approx(GLIDE_GAS, abs=0.01))
