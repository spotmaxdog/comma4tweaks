"""A short, mild dip of the driving model's plan at the end of a lane change on an empty road is coasted through. Real BoschLongitudinal."""
import math

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.bosch_dwl import GLIDE_GAS
from opendbc.car.honda.bosch_lane_change_dip import AFTER_S, CHANGE_S, DIP_PLAN, HOLD_S, MIN_SPEED
from opendbc.car.honda.bosch_lead_hold import FollowLead
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, frame
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags

V = 30.0
DIP = -0.4


def accord(hybrid=True):
  cp = CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)
  cp.flags = cp.flags | HondaFlags.HYBRID.value if hybrid else cp.flags & ~HondaFlags.HYBRID.value
  lon = BoschLongitudinal(cp, CarControllerParams(cp))
  lon.set_dwl(True)
  lon.set_factors(0.47, 0.1)  # as learned on the car
  lon.set_plan_source("e2e")
  road(lon, True)
  return lon


def road(lon, empty, clear=None):
  lon.set_road_empty(empty)
  lon.set_road_clear(empty if clear is None else clear)


def drive(lon, plan, s=DT, change=False, signal=False, v=V, steer=0.0, v_set=36.0, pitch=0.0, **kw):
  cc, cs = frame(v=v, **kw)
  cc.leftBlinker, cc.hudControl.setSpeed = change, v_set
  cs.out.leftBlinker, cs.out.rightBlinker, cs.out.steeringAngleDeg = signal, False, steer
  lon.observe_orientation([0.0, pitch, 0.0])
  return [lon.update(cc, cs, plan) for _ in range(max(1, round(s / DT)))]


def changed(lon=None, **kw):
  """at the end of a lane change: the driver's signal ended half way"""
  lon = lon or accord()
  drive(lon, 0.02, 2.0, change=True, signal=True, **kw)
  drive(lon, 0.02, 2.2, change=True, **kw)
  return lon


def on_after(out):
  return next((i * DT for i, f in enumerate(out) if f[3]), None)


@pytest.mark.parametrize("after", [0.0, 0.5])
def test_a_short_dip_is_coasted_through(after):
  lon = changed()
  if after:
    drive(lon, 0.02, after)
  out = drive(lon, DIP, 1.0, change=not after) + drive(lon, -0.05, 2.0)
  assert not any(f[3] for f in out)
  assert all(f[1] <= GLIDE_GAS for f in out[1:50])


def test_a_lasting_request_brakes_after_the_hold():
  assert on_after(drive(changed(), DIP, 5.0, change=True)) == pytest.approx(HOLD_S, abs=2.5 * DT)


def test_only_one_dip_per_lane_change():
  lon = changed()
  drive(lon, DIP, 0.4, change=True)
  drive(lon, 0.3, 1.0, change=True)
  assert on_after(drive(lon, DIP, 1.0, change=True)) == 0.0
  drive(lon, 0.3, 3.0)
  assert on_after(drive(changed(lon), DIP, 1.0, change=True)) is None  # the next lane change has its own
  # a second dip 0.3 s later, still inside the 1.2 s hold: the hold ends when the request does, so this one brakes at once
  lon = changed()
  drive(lon, DIP, 0.3, change=True)
  drive(lon, 0.3, 0.3, change=True)
  assert on_after(drive(lon, DIP, 0.5, change=True)) == 0.0


def test_a_second_tap_of_the_signal_or_a_pedal_gives_no_second_hold():
  for again in (dict(signal=True), dict(gas=True)):
    lon = changed()
    assert on_after(drive(lon, DIP, 0.4, change=True)) is None
    drive(lon, 0.3, 0.5, change=True, **again)
    drive(lon, 0.02, CHANGE_S + 0.5, change=True)
    assert on_after(drive(lon, DIP, 0.5, change=True)) == 0.0


@pytest.mark.parametrize("cut", ["lead", "hard plan", "source", "bend"])
def test_a_hold_that_ends_early_does_not_come_back(cut):
  lon = changed()
  assert on_after(drive(lon, DIP, 0.3, change=True)) is None
  if cut == "lead":
    road(lon, False)
  elif cut == "source":
    lon.set_plan_source("cruise")
  drive(lon, -0.7 if cut == "hard plan" else DIP, 0.1, change=True, steer=6.0 if cut == "bend" else 0.0)
  road(lon, True)
  lon.set_plan_source("e2e")
  assert all(f[3] for f in drive(lon, DIP, 0.8, change=True))  # the brake stays on
  drive(lon, 0.3, 0.8, change=True)
  assert on_after(drive(lon, DIP, 0.5, change=True)) == 0.0    # and the next request brakes at once


def test_a_request_the_light_brake_rule_coasts_does_not_use_up_the_hold():
  lon = changed()
  slope = math.radians(-0.5)
  drive(lon, 0.02, 2.0, change=True, pitch=slope)
  assert on_after(drive(lon, -0.17, 0.6, change=True, pitch=slope)) is None
  assert lon.mild.on and not lon.lane_dip.used
  drive(lon, 0.3, 0.6, change=True)
  assert on_after(drive(lon, DIP, 1.0, change=True)) is None
  assert lon.lane_dip.used


@pytest.mark.parametrize("plan", [DIP_PLAN, -1.0, -3.0])
def test_a_hard_request_brakes_at_once(plan):
  assert on_after(drive(changed(), plan, 0.5, change=True)) == 0.0
  lon = changed()
  assert on_after(drive(lon, DIP, 0.5, change=True)) is None
  assert on_after(drive(lon, plan, 0.5, change=True)) == 0.0


@pytest.mark.parametrize("what", ["any lead", "near lead or stop", "radar lead", "cruise", "cruise_stop", "lead0", "unknown", "set speed",
                                  "no set speed", "endless set speed", "bend", "no angle", "descent"])
def test_anything_else_gives_the_brake_back_on_the_same_tick(what):
  def happen(lon):
    if what == "any lead":
      road(lon, False, clear=True)
    elif what == "near lead or stop":
      road(lon, False)
    elif what == "radar lead":
      lon.set_follow_lead(FollowLead(60.0, V - 5.0, 5.0, 12.0, 0.0))
    elif what in ("cruise", "cruise_stop", "lead0", "unknown"):
      lon.set_plan_source(None if what == "unknown" else what)
    return {"set speed": dict(v_set=V - 5.0), "no set speed": dict(v_set=math.nan), "endless set speed": dict(v_set=math.inf),
            "bend": dict(steer=6.0), "no angle": dict(steer=math.nan), "descent": dict(pitch=math.radians(-2.0))}.get(what, {})
  lon = changed()
  assert on_after(drive(lon, DIP, 0.5, change=True)) is None
  out = drive(lon, DIP, 1.0, change=True, **happen(lon))
  # the slope the controller sees is filtered
  assert on_after(out) == 0.0 if what != "descent" else on_after(out) < 0.6
  if what not in ("descent",):
    lon = changed()
    assert on_after(drive(lon, DIP, 1.0, change=True, **happen(lon))) == 0.0


@pytest.mark.parametrize("pedal", ["gas", "brake"])
def test_a_pedal_ends_it(pedal):
  lon = changed()
  drive(lon, DIP, 0.3, change=True)
  drive(lon, DIP, 0.1, change=True, **{pedal: True})
  assert on_after(drive(lon, DIP, 0.5, change=True)) == 0.0


def test_no_lane_change_or_not_at_its_end_brakes_at_once():
  lon = accord()
  drive(lon, 0.02, 5.0)
  assert on_after(drive(lon, DIP, 0.5)) == 0.0
  for signal in (True, False):  # still signalling (waiting for the lane, or an exit); a signal only just ended or called off
    lon = accord()
    drive(lon, 0.02, 5.0, change=True, signal=True)
    if not signal:
      drive(lon, 0.02, CHANGE_S - 0.2, change=True)
    assert on_after(drive(lon, DIP, 0.5, change=signal, signal=signal)) == 0.0
  lon = changed()
  drive(lon, 0.02, AFTER_S + 0.1)
  assert on_after(drive(lon, DIP, 0.5)) == 0.0


def test_a_lead_only_just_gone_brakes_at_once():
  lon = changed()
  road(lon, False)
  drive(lon, 0.02, 0.5, change=True)
  road(lon, True)
  drive(lon, 0.02, 0.3, change=True)
  assert on_after(drive(lon, DIP, 0.5, change=True)) == 0.0


def test_a_brake_that_is_on_stays_on():
  lon = changed()
  assert on_after(drive(lon, -0.7, 0.2, change=True)) == 0.0
  assert all(f[3] for f in drive(lon, DIP, 1.5, change=True))


def test_below_road_speed_and_on_other_cars_it_brakes_at_once():
  v = MIN_SPEED - 0.5
  assert on_after(drive(changed(v=v), DIP, 0.5, change=True, v=v)) == 0.0
  lon = accord(hybrid=False)
  assert lon.lane_dip is None
  assert on_after(drive(changed(lon), DIP, 0.5, change=True)) == 0.0
