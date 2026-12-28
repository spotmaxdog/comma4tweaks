"""Closing up to the chosen gap behind a lead (bosch_lead_hold.py) through the real BoschLongitudinal (hybrid Accord, Drive with Load
on). The tests drive the FULL variant (CLOSE_UP); those named calm the other one. No road evidence."""
import math

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda import bosch_lead_hold
from opendbc.car.honda.bosch_dwl import GLIDE_GAS, MODE_HOLD
from opendbc.car.honda.bosch_lead_hold import (CLOSE_LEVEL_MAX, CLOSE_NEAR, CLOSE_SPEED, CLOSE_SPEED_QUICK, CLOSE_TRIM_MAX, GAS_PER_ACCEL, HOLD_PLAN_GAIN, HOLD_TRIM_MAX, LOW_LEVEL_MAX,
                                               LOW_LEVEL_TAU, LOW_PLAN_REST, LOW_SPEED_GAIN, FollowLead, LeadHold, close_speed)
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_bosch_lead_follow import DT
from opendbc.car.honda.tests.test_bosch_lead_hold import V, drive
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags

CHOSEN = 27.0  # m, 0.9 s at 30 m/s
DOWN = -0.022  # rad
GAPS = (None, CHOSEN)
SHIPPED = bosch_lead_hold.CLOSE_UP  # before the fixtures change it


@pytest.fixture(autouse=True)
def full(monkeypatch):
  monkeypatch.setattr(bosch_lead_hold, "CLOSE_UP", True)


@pytest.fixture
def calm(monkeypatch, full):
  monkeypatch.setattr(bosch_lead_hold, "CLOSE_UP", False)


def lead(gap=50.0, closing=0.0, a=0.0, chosen=CHOSEN, quick=False, v=V):
  return FollowLead(gap, v - closing, closing, gap / closing if closing > 0.0 else math.inf, a, chosen, quick)


def car(source="lead0", hybrid=True, flags=0):
  cp = CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)
  cp.flags |= (HondaFlags.HYBRID.value if hybrid else 0) | flags
  lon = BoschLongitudinal(cp, CarControllerParams(cp))
  lon.set_dwl(True)
  lon.set_plan_source(source)
  lon.set_factors(0.417, 0.1)  # as learned on the car, route 00000045
  return lon


def on(source="lead0", traffic=False, hill=0.0, accel=0.05, who=None, s=6.0, **kw):
  lon = car(source)
  lon.set_traffic(traffic)
  lon.observe_orientation([0.0, hill, 0.0])
  for _ in range(round(s / DT)):
    lon.observe_orientation([0.0, hill, 0.0])
    out = drive(lon, accel, who or lead(quick=traffic), DT, **kw)
  return lon, out


def test_calm_is_what_ships():
  # FULL costs contacts when a lead brakes hard: it must not get into the car by accident
  assert SHIPPED is False


def test_the_closing_speed_fades_into_the_gap():
  assert close_speed(lead(60.0), V) == CLOSE_SPEED and close_speed(lead(80.0, quick=True), V) == CLOSE_SPEED_QUICK
  speeds = [close_speed(lead(g), V) for g in (60.0, 35.0, 30.0, 27.0, 24.0)]
  assert speeds == sorted(speeds, reverse=True) and speeds[3] == 0.0 and speeds[4] < 0.0
  assert speeds[2] == pytest.approx(0.2)  # 0.1 s of room left: over 0.25 m/s here is not a lifted foot any more


@pytest.mark.parametrize("traffic", [False, True])
def test_room_gives_a_little_more_gas_and_the_chosen_gap_a_steady_one(traffic):
  gas = {}
  for gap in (55.0, CHOSEN):
    lon, out = on(traffic=traffic, who=lead(gap, quick=traffic))
    assert lon.dwl_mode == MODE_HOLD
    gas[gap] = out[1]
  assert gas[55.0] > gas[CHOSEN] + 40.0 > GLIDE_GAS + 40.0


def test_already_closing_fast_enough_gets_no_more_gas():
  assert on(who=lead(55.0, closing=CLOSE_SPEED))[1][1] < on(who=lead(55.0))[1][1] - 40.0


def test_a_descent_closes_the_gap_not_the_gas():
  _, out = on(hill=-0.04, accel=0.2, who=lead(55.0))
  assert out[1] == GLIDE_GAS and not out[3]
  # but the car does not fall behind: a lead that pulls away, or one far ahead, gets gas on the descent too
  for who in (lead(55.0, closing=-2.5), lead(110.0)):
    assert on(hill=-0.04, accel=0.6, who=who)[1][1] > GLIDE_GAS + 50.0


@pytest.mark.parametrize("variant", [True, False])
@pytest.mark.parametrize("traffic", [False, True])
@pytest.mark.parametrize("hill", [-0.03, -0.04])
def test_a_lead_a_little_faster_on_a_descent_gets_gas(monkeypatch, variant, traffic, hill):
  # with the foot off until the lead was 1 m/s faster the car fell back for 30 s under a plan of +0.4 to +0.7
  monkeypatch.setattr(bosch_lead_hold, "CLOSE_UP", variant)
  assert on(hill=hill, accel=0.3, traffic=traffic, who=lead(45.0, closing=0.0, quick=traffic))[1][1] == GLIDE_GAS
  for faster in (0.5, 0.8):
    assert on(hill=hill, accel=0.6, traffic=traffic, who=lead(45.0, closing=-faster, quick=traffic))[1][1] > GLIDE_GAS + 25.0


@pytest.mark.parametrize("traffic", [False, True])
def test_too_near_there_is_no_held_gas(traffic):
  for share, holds in ((CLOSE_NEAR + 0.05, True), (CLOSE_NEAR - 0.05, False)):
    lon, out = on(accel=0.0, traffic=traffic, who=lead(share * CHOSEN, quick=traffic))
    assert lon.lead_hold.holding == holds
    assert holds or traffic or out[1] <= GLIDE_GAS  # Traffic: the plan's own gas there, as before


def test_no_held_gas_in_traffic_when_closing_fast_or_close_to_contact():
  def gas(v, gap, closing):
    hold, out = LeadHold(DT), 100.0
    for _ in range(100):
      out = hold.update(0.02, v, v + 3.0, 0.0, lead(gap, closing, chosen=0.9 * v, quick=True, v=v), 100.0)
    return out
  assert gas(V, 60.0, 2.0) is not None and gas(V, 60.0, 3.0) is None  # 20 s to contact: the closing speed alone
  assert gas(11.0, 13.0, 0.8) is not None and gas(11.0, 13.0, 0.9) is None  # and HOLD_MIN_TTC alone


@pytest.mark.parametrize("traffic", [False, True])
def test_a_pushing_plan_near_the_chosen_gap_gets_no_more_gas_than_the_aim(traffic):
  who = lead(CHOSEN + 1.0, quick=traffic)
  steady, push = (on(accel=accel, traffic=traffic, who=who)[1][1] for accel in (0.05, 0.7))
  assert push <= steady + 5.0


def test_a_plan_that_holds_back_is_not_closed_up_against():
  mild, more = on(accel=-0.02, who=lead(55.0)), on(accel=0.05, who=lead(55.0))
  assert mild[0].lead_hold.holding and mild[1][1] < more[1][1] - 40.0


def test_traffic_closes_up_with_more_gas():
  assert on(traffic=True, who=lead(55.0, quick=True))[1][1] > on(who=lead(55.0))[1][1] + 60.0


def test_the_extra_gas_and_the_level_are_bounded():
  # 1 m/s under a lead's speed and far back the aim alone would be over 1 m/s^2 in Traffic
  far = on(traffic=True, who=lead(70.0, closing=-1.0, quick=True))[0].lead_hold
  assert far.holding and far.foot > bosch_lead_hold.flat_gas(V) + 0.9 * GAS_PER_ACCEL * CLOSE_TRIM_MAX
  assert far.foot <= bosch_lead_hold.flat_gas(V) + CLOSE_LEVEL_MAX + GAS_PER_ACCEL * CLOSE_TRIM_MAX + 1e-6
  hold, gas = LeadHold(DT), 100.0
  for _ in range(6000):
    gas = hold.update(0.05, V, 40.0, 0.0, lead(CHOSEN + 1.0, closing=-0.2), gas)
  assert hold.level == pytest.approx(CLOSE_LEVEL_MAX)


@pytest.mark.parametrize("v", [18.0, 22.0, V])
@pytest.mark.parametrize("gap", [0.8, 1.0, 1.3, 1.8, 2.7])
def test_calm_never_gives_more_gas_than_without_a_chosen_gap(calm, v, gap):
  for hill in (0.0, 0.03, -0.02, -0.045):
    for closing in (-1.5, 0.0, 0.5):
      for accel in (-0.05, 0.02, 0.7):
        with_gap, without = (on(hill=hill, accel=accel, s=4.0, who=lead(gap * v, closing, chosen=c, v=v), v=v)[1] for c in (0.9 * v, None))
        assert with_gap[1] <= without[1] + 1e-6 and with_gap[3] == without[3], (hill, closing, accel)
        if hill >= 0.0:
          assert with_gap == without


def test_calm_takes_the_gas_off_on_a_descent_and_holds_in_traffic(calm):
  who = dict(hill=-0.026, accel=0.3)
  assert on(who=lead(50.0), **who)[1][1] == GLIDE_GAS < on(who=lead(50.0, chosen=None), **who)[1][1]
  assert on(traffic=True, who=lead(CHOSEN, quick=True))[0].dwl_mode == MODE_HOLD


@pytest.mark.parametrize("traffic", [False, True])
def test_calm_keeps_the_gas_on_a_descent_that_does_not_carry_the_car(calm, traffic):
  # 1.5-2 % at 33 m/s: glide_accel says up to +0.11 there, the fitted car rolls at -0.02. With the foot off it fell back by 0.5-1 s
  def gas(hill, v, chosen=1.0):
    who = lead(1.6 * v, chosen=chosen * v if chosen else None, quick=traffic and chosen is not None, v=v)
    return on(hill=hill, accel=0.1, traffic=traffic, who=who, v=v, v_set=v + 3.0)[1][1]
  for hill in (-0.015, -0.02):
    assert gas(hill, 33.0) > GLIDE_GAS + 15.0
    if not traffic:  # without a chosen gap Traffic has no hold to compare with
      assert gas(hill, 33.0) == gas(hill, 33.0, chosen=None)
  assert gas(-0.03, 33.0) == GLIDE_GAS


def test_a_climb_at_a_short_chosen_gap_is_not_held_at_the_load_cap():
  # route 00000045 seg 36: 1.0-1.1 s back up a 3-4 % climb took 380 gas; the cap is for the longer gaps, where it was before
  up, away = 0.036, dict(closing=-1.0)
  near, _ = on(hill=up, accel=0.3, who=lead(32.0, **away))
  far, _ = on(hill=up, accel=0.3, who=lead(45.0, **away))
  assert near.lead_hold.holding and far.lead_hold.holding
  assert far.gas == pytest.approx(far.lead_hold.cap_gas, abs=1.0) and near.gas > far.gas + 50.0


def test_under_the_leads_speed_the_foot_goes_down_further():
  gas = [on(who=lead(CHOSEN, closing=c))[1][1] for c in (0.5, 0.0, -0.5, -1.0)]
  assert gas == sorted(gas) and gas[3] - gas[1] > gas[1] - gas[0] + 40.0


@pytest.mark.parametrize("variant", [True, False])
@pytest.mark.parametrize("hill", [0.0, -0.01, DOWN, -0.05])
@pytest.mark.parametrize("source", ["lead0", "e2e"])
@pytest.mark.parametrize("who", [dict(), dict(gap=35.0, closing=0.3), dict(a=-1.0), dict(gap=40.0, closing=3.5), dict(gap=26.0, closing=1.5)])
def test_a_brake_starts_on_the_same_frame_and_is_as_deep(monkeypatch, variant, hill, source, who):
  # a light one too: left out on a descent (4.5 %, plan -0.1) the car ran up on the lead
  monkeypatch.setattr(bosch_lead_hold, "CLOSE_UP", variant)
  for plan in (-0.04, -0.1, -0.3, -0.6, -1.5, -3.0):
    runs = []
    for chosen in GAPS:
      lon, _ = on(source, hill=hill, accel=0.02, who=lead(chosen=chosen))
      frames = []
      for _ in range(60):
        lon.observe_orientation([0.0, hill, 0.0])
        frames.append(drive(lon, plan, lead(chosen=chosen, **who), DT))
      runs.append(frames)
    first = [next((i for i, f in enumerate(r) if f[3]), 99) for r in runs]
    assert first[1] <= first[0], (plan, first)
    assert all(b[0] <= a[0] + 1e-6 for a, b in zip(*runs, strict=True) if a[3]), plan


@pytest.mark.parametrize("why", ["nan gap", "nan distance", "nan accel"])
def test_a_bad_number_adds_no_gas_and_does_not_stay(why):
  bad = dict(zip(("nan gap", "nan distance", "nan accel"), (dict(chosen=math.nan), dict(gap=math.nan), dict(a=math.nan)), strict=True))[why]
  lon, before = on(who=lead(CHOSEN))
  for _ in range(20):
    out = drive(lon, -0.01, lead(**{"gap": CHOSEN, **bad}), DT)
    assert math.isfinite(out[1]) and out[1] <= before[1] + 1e-6
  out = drive(lon, 0.05, lead(CHOSEN), 6.0)
  assert out[1] == pytest.approx(before[1], abs=30.0)


def test_without_a_chosen_gap_the_low_speed_level_learns_as_before():
  # it takes the whole trim, not the share of it that the gas may use: 15 % of the plan alone was over HOLD_TRIM_MAX here
  hold, gas, v = LeadHold(DT), 100.0, 15.0
  who = FollowLead(35.0, v + 1.0, -1.0, math.inf, 0.0)
  for _ in range(400):
    level, gas = hold.level, hold.update(0.3, v, 33.0, 0.0, who, gas)
  assert hold.holding and hold.level < LOW_LEVEL_MAX
  trim = (hold.level - level) * LOW_LEVEL_TAU / (GAS_PER_ACCEL * DT)
  assert trim == pytest.approx(LOW_SPEED_GAIN * 1.0 + HOLD_PLAN_GAIN * (0.3 - LOW_PLAN_REST), abs=0.01) and trim > HOLD_TRIM_MAX


def test_another_car_never_gets_a_chosen_gap():
  for other in (car(hybrid=False), car(flags=HondaFlags.BOSCH_ALT_RADAR.value)):
    other.set_follow_lead(lead(quick=True))
    assert other.follow_lead.gap_m is None and other.follow_lead.quick is False
  mine = car()
  mine.set_follow_lead(lead(quick=True))
  assert mine.follow_lead.gap_m == CHOSEN and mine.follow_lead.quick
