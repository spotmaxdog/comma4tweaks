"""A light brake request of the driving model's plan on a clear road becomes a coast; every real one stays. Real BoschLongitudinal."""
import math

import pytest

from opendbc.car.honda.bosch_dwl import GLIDE_GAS, GLIDE_GAS_RAMP
from opendbc.car.honda.bosch_lead_hold import FollowLead
from opendbc.car.honda.bosch_longitudinal import BOSCH_A_BRAKE_MIN_HOLD_S
from opendbc.car.honda.bosch_mild_brake import ALWAYS_BRAKE, brake_threshold, coast_instead, lead_is_clear
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, frame

V = 16.5
SLIGHT = math.radians(-0.8)


def car(clear=True, source="e2e", **kw):
  lon = accord(source=source, **kw)
  lon.set_factors(0.368, 0.1)  # as learned on the car: the wind factor at its floor
  lon.set_road_clear(clear)
  drive(lon, 0.05, 1.2)  # past CLEAR_S, the slope settled
  return lon


def drive(lon, plan, s=DT, pitch=SLIGHT, **kw):
  cc, cs = frame(v=kw.pop("v", V), **kw)
  lon.observe_orientation([0.0, pitch, 0.0])
  return [lon.update(cc, cs, plan) for _ in range(max(1, round(s / DT)))]


def test_light_request_on_a_slight_descent_coasts():
  lon = car()
  drive(lon, 0.02, 2.0)
  for plan in (-0.10, -0.06, -0.12, -0.03):
    out = drive(lon, plan, 1.0)
    assert not any(f[3] for f in out)
    if plan == -0.10:
      continue  # the first one may still be on the lookup until the force is under the edge's threshold
    assert lon.mild.on and all(f[1] == GLIDE_GAS for f in out)


def test_the_gas_ramps_back_in_when_the_plan_wants_more_than_the_glide():
  lon = car()
  drive(lon, -0.10, 2.0)
  assert lon.mild.on
  gas = [f[1] for f in drive(lon, 0.3, 4.0)]
  assert not lon.mild.on and gas[-1] > 100.0
  assert max(b - a for a, b in zip([GLIDE_GAS] + gas, gas)) <= GLIDE_GAS_RAMP * DT + 1e-6


def test_a_lead_ends_the_coast_at_once():
  lon = car()
  drive(lon, -0.10, 2.0)
  drive(lon, -0.06, 1.0)
  lon.set_road_clear(False)
  assert all(f[3] for f in drive(lon, -0.06, 3.0)) and not lon.mild.on


@pytest.mark.parametrize("how", ["near lead or stop", "unknown source", "stop source", "radar lead", "slow radar lead", "slow"])
def test_a_coast_that_loses_its_road_gives_the_brake_back_and_adds_no_gas(how):
  lon = car()
  v = 9.0 if how == "slow radar lead" else V
  drive(lon, -0.12, 3.0, v=v)
  drive(lon, -0.06, 0.5, v=v)
  assert lon.mild.on
  if how == "near lead or stop":
    lon.set_road_clear(False)
  elif "source" in how:
    lon.set_plan_source(None if how == "unknown source" else "cruise_stop")
  elif "radar" in how:
    lon.set_follow_lead(FollowLead(30.0, v - 1.0, 1.0, 30.0, 0.0))
  out = drive(lon, -0.06, 3.0, v=7.9 if how == "slow" else v)
  assert all(f[3] for f in out)


def test_a_moment_of_another_source_does_not_end_the_coast():
  lon = car()
  drive(lon, -0.12, 2.0)
  drive(lon, -0.05, 1.0)
  for _ in range(3):
    lon.set_plan_source("cruise")
    out = drive(lon, -0.05, 0.1)
    lon.set_plan_source("e2e")
    out += drive(lon, -0.05, 1.0)
    assert all(f[1] == GLIDE_GAS and not f[3] for f in out)


@pytest.mark.parametrize("back", [-0.3, -0.5])
def test_a_lead_that_drops_out_for_a_moment_ends_no_brake(back):
  lon = car(source="lead0")
  who = FollowLead(35.0, V - 2.5, 2.5, 14.0, -0.5)
  lon.set_road_clear(False)
  lon.set_follow_lead(who)
  drive(lon, -0.5, 2.5, pitch=0.0)
  lon.set_road_clear(True)
  lon.set_follow_lead(None)
  lon.set_plan_source("e2e")
  assert all(f[3] for f in drive(lon, -0.12, 0.3, pitch=0.0))
  lon.set_road_clear(False)
  lon.set_follow_lead(who)
  lon.set_plan_source("lead0")
  assert all(f[3] for f in drive(lon, back, 2.0, pitch=0.0))


def test_a_harder_plan_out_of_a_coast_brakes_even_slightly_uphill():
  lon = car()
  drive(lon, -0.40, 2.0, pitch=math.radians(0.3))
  drive(lon, -0.12, 1.0, pitch=math.radians(0.3))
  assert lon.mild.on
  assert all(f[3] for f in drive(lon, -0.22, 2.0, pitch=math.radians(0.3)) + drive(lon, -0.25, 2.0, pitch=math.radians(0.3)))


def test_a_coast_that_gains_speed_while_the_plan_wants_less_ends_in_the_brake():
  lon = car()
  drive(lon, -0.074, 1.0, pitch=math.radians(-1.5))
  assert lon.mild.on
  assert all(f[3] for f in drive(lon, -0.074, 1.0, pitch=math.radians(-1.5), v=V + 0.8))


def test_no_brake_pulses_with_a_lead_at_the_limit():
  lon = car()
  out = []
  for i in range(60):  # clear and not clear by turns, 0.25 s each
    lon.set_road_clear(i % 2 == 0)
    out += [f[3] for f in drive(lon, -0.10, 0.25)]
  assert sum(b and not a for a, b in zip(out, out[1:])) <= 1


def test_a_pedal_forgets_the_coast():
  lon = car()
  drive(lon, -0.10, 2.0)
  drive(lon, -0.10, gas=True)
  assert not lon.mild.on and lon.mild.clear_s == 0.0


@pytest.mark.parametrize("change", ["lead", "stop or lead near", "source", "dwl", "stopping", "slow"])
def test_brakes_as_before_when_the_road_is_not_known_to_be_clear(change):
  lon = car(clear=change != "stop or lead near", source="lead0" if change == "source" else "e2e", dwl=change != "dwl")
  if change == "lead":
    lon.set_follow_lead(FollowLead(30.0, V, 0.0, math.inf, 0.0))
  kw = {"state": "stopping"} if change == "stopping" else {"v": 7.0} if change == "slow" else {}
  plan = -0.2 if change == "source" else -0.10
  assert drive(lon, plan, 0.2, **kw)[-1][3]
  assert not lon.mild.on


@pytest.mark.parametrize("degrees", [-6, -3, -1.5, -0.8, 0, 0.8, 3])
@pytest.mark.parametrize("plan", [ALWAYS_BRAKE, -0.3, -0.6, -1.5, -3.0])
def test_a_real_request_is_the_same_frame_for_frame(degrees, plan):
  new, old = car(), car(clear=False)
  for lon in (new, old):
    drive(lon, 0.05, 1.0, pitch=math.radians(degrees))
  assert drive(new, plan, 3.0, pitch=math.radians(degrees)) == drive(old, plan, 3.0, pitch=math.radians(degrees))
  assert not new.mild.on


def test_a_brake_from_a_coast_starts_at_once():
  lon = car()
  drive(lon, -0.10, 3.0)
  assert lon.mild.on
  stock = car(clear=False)
  drive(stock, 0.05, 3.0)
  accel, _, _, braking = drive(lon, -0.5)[0]
  assert braking and accel <= drive(stock, -0.5)[0][0] + 1e-9


def test_a_steep_descent_still_brakes_on_a_light_request():
  assert brake_threshold(V, -0.6) == 0.0
  lon = car()
  drive(lon, 0.05, 2.0, pitch=math.radians(-4))
  assert drive(lon, -0.03, 0.2, pitch=math.radians(-4))[-1][3]


def test_a_brake_ends_after_its_minimum_hold_once_the_plan_is_light():
  lon = car()
  drive(lon, -0.4, 0.5)
  held = [f[3] for f in drive(lon, -0.03, 3.0)]
  end = held.index(False) * DT
  assert BOSCH_A_BRAKE_MIN_HOLD_S - 0.55 <= end <= BOSCH_A_BRAKE_MIN_HOLD_S
  assert not any(held[held.index(False):])
  # not while the plan still asks for real braking
  lon = car()
  assert all(f[3] for f in drive(lon, -0.25, 4.0)[1:])


@pytest.mark.parametrize("v", [8.0, 16.0, 30.0])
def test_threshold_bounds(v):
  hills = [-1.0 + 0.05 * i for i in range(41)]
  found = [brake_threshold(v, h) for h in hills]
  assert all(ALWAYS_BRAKE <= x <= 0.0 for x in found)
  assert found == sorted(found, reverse=True)  # the steeper down, the sooner the brake
  assert not any(coast_instead(ALWAYS_BRAKE, v, h, braking) for h in hills for braking in (False, True))
  assert not coast_instead(math.nan, v, 0.0, False)


def test_which_leads_leave_the_road_clear():
  assert lead_is_clear(100.0, 0.0, 16.0)
  assert not lead_is_clear(70.0, 0.0, 16.0)     # under 5 s ahead
  assert not lead_is_clear(100.0, -10.0, 16.0)  # closing
  assert not lead_is_clear(50.0, 0.0, 9.0)
  assert not lead_is_clear(100.0, 0.0, math.nan) and not lead_is_clear(math.nan, 0.0, 16.0) and not lead_is_clear(100.0, math.nan, 16.0)


def test_the_coast_keeps_the_glide_gas_after_a_cruise_hold():
  lon = car(source="cruise")
  lon.set_follow_lead(None)
  drive(lon, 0.02, 6.0, v=26.0)
  assert lon.dwl.gas is not None
  lon.set_plan_source("e2e")
  drive(lon, -0.12, 2.0, v=26.0, pitch=math.radians(-1.2))
  assert lon.mild.on
  drive(lon, -0.02, 0.5, v=26.0, pitch=math.radians(-1.2))
  for _ in range(3):
    lon.set_plan_source("cruise")
    out = drive(lon, -0.02, 0.4, v=26.0, pitch=math.radians(-1.2))
    lon.set_plan_source("e2e")
    out += drive(lon, -0.02, 0.4, v=26.0, pitch=math.radians(-1.2))
    assert lon.mild.on and all(f[1] == GLIDE_GAS and not f[3] for f in out)


def test_a_coast_hands_back_no_brake_the_stock_edge_has_released():
  new, old = car(), car(clear=False)
  for lon in (new, old):
    drive(lon, -0.13, 2.0, pitch=math.radians(-1))
    drive(lon, -0.02, 3.0, pitch=0.0)
    drive(lon, -0.08, 1.0, pitch=0.0)
  assert new.mild.on
  new.set_road_clear(False)
  assert not any(f[3] for lon in (new, old) for f in drive(lon, -0.08, 2.0, pitch=0.0))


@pytest.mark.parametrize("other", ["cruise_shaped", "lead0", None])
def test_a_source_that_flips_does_not_pulse_the_brake(other):
  lon = car()
  drive(lon, -0.12, 1.0)
  out = []
  for i in range(40):
    lon.set_plan_source("e2e" if i % 2 else other)
    out += [f[3] for f in drive(lon, -0.06, 0.25)]
  assert sum(b and not a for a, b in zip(out, out[1:])) <= 1


@pytest.mark.parametrize("degrees,plan,pull", [(-1.5, -0.04, 0.0), (-1.2, -0.05, 0.0), (-1.2, -0.02, 0.02), (-1.0, -0.02, 0.02)])
def test_speed_does_not_climb_from_coast_to_coast(degrees, plan, pull):
  lon, stock = car(), car(clear=False)
  top = []
  for one in (lon, stock):
    v = most = V
    for _ in range(int(60 / DT)):
      _, gas, _, braking = drive(one, plan + pull * (V - v), v=v, pitch=math.radians(degrees))[0]
      hill = 9.81 * math.sin(math.radians(degrees))
      v += DT * (-0.37 if braking else -0.05 - hill + 0.0014 * (max(gas, 0.0) - GLIDE_GAS))
      most = max(most, v)
    top.append(most)
  assert top[0] <= max(top[1], V) + 0.9


def test_stands_down_while_coast_before_braking_is_ready():
  lon = car()
  lon.coast_enabled, lon._coast_band_ready = True, lambda: True
  drive(lon, -0.10, 1.0)
  assert not lon.mild.on
