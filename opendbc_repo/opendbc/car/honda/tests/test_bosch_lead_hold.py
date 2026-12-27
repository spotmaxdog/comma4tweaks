"""Steady throttle behind a lead (bosch_lead_hold.py) through the real BoschLongitudinal (Accord, Drive with Load on). No road evidence."""
import math

import pytest

from opendbc.car.honda.bosch_dwl import GLIDE_GAS, GLIDE_GAS_RAMP, HOLD_GAS_BP, HOLD_GAS_V, KICKOUT_SHARE, MODE_GLIDE, MODE_HOLD, MODE_LOAD, MODE_PASS, kickout_gas
from opendbc.car.honda.bosch_lead_hold import (CLOSE_FROM, CLOSE_PLAN, CLOSE_RISE, CLOSE_SPEED, CLOSE_TIME_GAP, CLOSE_TRIM_MAX, GAS_PER_ACCEL, GAS_PER_HILL,
                                               HOLD_GAS_RISE, HOLD_MIN_SPEED, HOLD_MIN_TIME_GAP, HOLD_SLEW, HOLD_STILL, LEAD_GAS_LESS,
                                               FollowLead, LeadHold, cap_gas, cap_share)
from opendbc.car.honda.bosch_longitudinal import get_honda_bosch_wind_brake_mps2
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, frame

V = 30.0


def lead(gap=50.0, closing=0.0, a=0.0, v=V):
  return FollowLead(gap, v - closing, closing, gap / closing if closing > 0.0 else math.inf, a)


STEADY = lead()


def car(source="lead0", dwl=True):
  lon = accord(source=source, dwl=dwl)
  lon.set_factors(1.0, 0.1)  # the car's own learned wind factor; at 1.0 the road load alone is a push at 30 m/s
  return lon


def drive(lon, accel=0.0, who=STEADY, s=0.02, v=V, v_set=33.0, state="pid", gas=False, brake=False):
  """s seconds of one plan; the last frame's (accel, gas, force, braking)"""
  cc, cs = frame(state=state, v=v, gas=gas, brake=brake)
  cc.hudControl.setSpeed = v_set
  lon.set_follow_lead(who)
  out = None
  for _ in range(max(1, round(s / DT))):
    out = lon.update(cc, cs, accel)
  return out


def gas_at_the_cap(lon, v=V):
  return cap_gas(v, lon.dwl.cap, get_honda_bosch_wind_brake_mps2(v))


def held(source="lead0", accel=0.05, **kw):
  lon = car(source)
  drive(lon, accel, s=5.0, **kw)
  assert lon.dwl_mode == MODE_HOLD and lon.lead_hold.holding
  return lon


def flat_gas(v=V):
  return -LEAD_GAS_LESS + sum(HOLD_GAS_V[i] + (v - HOLD_GAS_BP[i]) / (HOLD_GAS_BP[i + 1] - HOLD_GAS_BP[i]) * (HOLD_GAS_V[i + 1] - HOLD_GAS_V[i])
             for i in range(len(HOLD_GAS_BP) - 1) if HOLD_GAS_BP[i] <= v < HOLD_GAS_BP[i + 1])


@pytest.mark.parametrize("source", ["lead0", "lead1", "cruise_shaped", "e2e"])
def test_a_steady_lead_gets_one_gas_near_the_one_that_holds_the_speed(source):
  lon = held(source)
  gas = lon.gas
  assert abs(gas - flat_gas()) < HOLD_STILL and GLIDE_GAS < gas < 145.0  # 145: the least the lookup's push can send
  for accel in (0.0, 0.1, -0.05, 0.15, -0.04, 0.02) * 10:  # plan noise that crossed the coast band's thresholds before
    accel_cmd, sent, force, braking = drive(lon, accel, s=0.2)
    assert sent == pytest.approx(gas, abs=1.0) and not braking and force > lon.params.BOSCH_GAS_LOOKUP_BP[0]
    # ACCEL_COMMAND belongs to the gas, not to the plan, as for every gas Drive with Load sends
    assert accel_cmd == pytest.approx(force - lon.bosch_wind_factor * get_honda_bosch_wind_brake_mps2(V), abs=1e-6)


def test_the_same_foot_through_a_change_of_plan_source():
  lon = held()
  gas = lon.gas
  for i in range(40):
    lon.set_plan_source(("e2e", "lead0", "cruise_shaped")[i % 3])
    assert drive(lon, 0.05, s=0.04)[1] == gas


def test_the_gas_follows_a_long_hill_slowly_and_ignores_a_bump():
  lon = held()
  gas = lon.gas
  lon.observe_orientation([0.0, 0.003, 0.0])  # 0.3 %: about 11 units, inside the still band
  drive(lon, 0.05, s=5.0)
  assert lon.gas == gas
  lon.observe_orientation([0.0, 0.02, 0.0])
  before = lon.gas
  drive(lon, 0.05, s=1.0)
  assert 0.0 < lon.gas - before < 30.0
  drive(lon, 0.05, s=25.0)
  assert lon.gas == pytest.approx(flat_gas() + GAS_PER_HILL * 9.81 * 0.02, abs=HOLD_STILL)
  lon.observe_orientation([0.0, -0.02, 0.0])  # over the crest the foot comes back within a few seconds
  drive(lon, 0.05, s=8.0)
  assert lon.gas < 60.0


YIELDS = {
  "plan": dict(accel=-0.07),
  "short time to contact": dict(who=FollowLead(40.0, V - 0.9, 0.9, 14.9, 0.0)),  # the second lead's
  "short time gap": dict(who=lead(gap=1.19 * V)),
  "braking lead": dict(who=lead(a=-0.51)),
  "closing": dict(who=lead(gap=70.0, closing=1.4)),
  "no lead": dict(who=None),
  "too slow": dict(v=HOLD_MIN_SPEED - 0.1),
}


@pytest.mark.parametrize("source", ["lead0", "e2e"])
@pytest.mark.parametrize("why", list(YIELDS))
def test_it_lets_go_on_the_same_frame(source, why):
  lon = held(source)
  gas = lon.gas
  accel, who = YIELDS[why].get("accel", -0.01), YIELDS[why].get("who", STEADY)
  drive(lon, accel, who, v=YIELDS[why].get("v", V))
  assert lon.dwl_mode != MODE_HOLD
  if source == "lead0" or who is not None and why != "too slow":
    assert lon.dwl_mode == MODE_GLIDE and lon.gas < gas


@pytest.mark.parametrize("source,brakes,coasts", [("lead0", -0.42, -0.30), ("e2e", -0.30, -0.20)])
def test_the_brake_comes_on_the_frame_it_would_without_the_hold(source, brakes, coasts):
  # each source keeps its own threshold (force -0.30 and -0.20; the onset relief takes a sixth off a step)
  for accel, expected in ((brakes, True), (coasts, False)):
    out = []
    for who in (STEADY, None):  # with and without a held gas before it
      lon = car(source)
      drive(lon, 0.05, who, s=5.0)
      lon.set_factors(1.0, 0.1)  # the same force in both
      out.append(drive(lon, accel, who))
    assert out[0][3] == out[1][3] == expected
    assert not expected or out[0][0] <= out[1][0] + 1e-6  # and no softer


def test_a_hard_request_is_never_held():
  for source in ("lead0", "e2e"):
    lon = held(source)
    accel, _, _, braking = drive(lon, -1.5)
    assert braking and accel <= -1.2 and not lon.lead_hold.holding


def test_no_gas_step_in_or_out():
  def steps(lon, plans):
    gas = [lon.gas]
    for accel, who, s in plans:
      for _ in range(round(s / DT)):
        gas.append(drive(lon, accel, who)[1])
    return [b - a for a, b in zip(gas, gas[1:])]
  for source in ("lead0", "e2e"):
    lon = car(source)
    drive(lon, 0.05, lead(a=-0.6), s=4.0)  # coasting behind a braking lead
    assert lon.gas == GLIDE_GAS
    into = steps(lon, [(0.05, STEADY, 4.0)])
    assert lon.lead_hold.holding and max(into) <= HOLD_GAS_RISE * DT + 1e-6
    out = steps(lon, [(-0.15, lead(closing=0.5), 2.0)])  # and back to the glide
    assert lon.dwl_mode == MODE_GLIDE and min(out) >= -GLIDE_GAS_RAMP * DT - 1e-6
    lon = held(source)
    lost = steps(lon, [(0.6, None, 3.0)])  # the lead is gone and the plan speeds up: the source's own gas, without a jump
    assert lon.dwl_mode in (MODE_LOAD, MODE_PASS) and 0.0 < max(lost) <= GLIDE_GAS_RAMP * DT + 1e-6
    lon = car(source)
    drive(lon, 0.35, STEADY, s=5.0)
    lon.set_factors(0.3, 0.1)  # the source's own gas is now far under the map's
    less = steps(lon, [(0.35, lead(a=-0.6), 0.1)])  # the hold lets go with a plan that still drives
    assert lon.dwl_mode == MODE_LOAD and sum(less) < -15.0 and min(less) >= -GLIDE_GAS_RAMP * DT - 1e-6


def test_a_negative_plan_behind_a_closing_lead_glides_and_never_starts_a_hold():
  for source in ("lead0", "e2e"):
    lon = car(source)
    for _ in range(100):
      assert drive(lon, -0.03, lead(closing=0.4), s=0.04)[1] <= max(GLIDE_GAS, lon.bosch_last_gas)
    assert lon.dwl_mode == MODE_GLIDE and lon.gas == GLIDE_GAS


@pytest.mark.parametrize("source", ["lead0", "e2e"])
def test_behind_a_near_lead_the_gas_stays_under_the_load_cap(source):
  lon = car(source)
  drive(lon, 0.8, lead(closing=-1.0), s=5.0)
  capped, cap = lon.gas, gas_at_the_cap(lon)
  assert lon.dwl_mode == MODE_HOLD and capped == pytest.approx(cap, abs=1.0)
  # a lead that pulls away or is far ahead does not hold the car back, and without one there is no cap
  for who in (lead(closing=-3.1), lead(gap=3.1 * V), None):
    lon = car(source)
    drive(lon, 0.8, who, s=5.0)
    assert lon.gas > cap + 20.0


def test_the_load_cap_is_drive_with_loads_own_and_only_for_the_highway():
  lon = car()
  drive(lon, 0.8, s=5.0)
  before = lon.gas
  lon.dwl.declutch.est = [0.30] * len(lon.dwl.declutch.est)  # what the car learned
  drive(lon, 0.8, s=5.0)
  assert lon.gas < before - 30.0 and lon.gas == pytest.approx(gas_at_the_cap(lon), abs=1.0)
  for kw in (dict(v=24.0, v_set=24.0), dict(v=20.0)):  # a city set speed; too slow for direct drive to matter
    lon = car()
    lon.dwl.declutch.est = [0.30] * len(lon.dwl.declutch.est)
    drive(lon, 0.8, lead(gap=40.0, v=kw["v"]), s=5.0, **kw)
    assert lon.gas > gas_at_the_cap(lon, kw["v"]) + 50.0


def test_the_load_cap_does_not_move_with_the_learned_factors():
  # through the lookup it did: 229 gas at a factor of 0.3, 381 at 0.85, where the engine has long left direct drive
  sent = []
  for factors in ((0.3, 0.1), (0.55, 0.1), (0.85, 0.1), (1.0, 1.0)):  # the last: a fresh install
    lon = car()
    lon.set_factors(*factors)
    drive(lon, 0.8, lead(closing=-1.0), s=5.0)
    sent.append(lon.gas)
  assert max(sent) - min(sent) < 1.0 and flat_gas() + 50.0 < sent[0] < 330.0


@pytest.mark.parametrize("source", ["lead0", "e2e"])
@pytest.mark.parametrize("who", [lead(a=-0.8), lead(closing=1.4), lead(gap=35.0, closing=0.1)])
def test_no_more_gas_when_the_lead_ends_the_hold_by_slowing(source, who):
  for accel in (0.12, 0.2, 0.3):  # the planner still asks for speed: it has not seen the lead slow down yet
    lon = held(source, accel)
    last = lon.gas
    for _ in range(100):
      gas = drive(lon, accel, who)[1]
      assert gas <= max(last, GLIDE_GAS) + 1e-6
      last = gas
    assert not lon.lead_hold.holding
    # the lead goes on again: the gas comes back, at the ramp's rate, to what its new speed needs
    back = [drive(lon, accel, lead(closing=-0.5))[1] for _ in range(100)]
    assert max(b - a for a, b in zip([last] + back, back)) <= GLIDE_GAS_RAMP * DT + 1e-6 and back[-1] > 80.0


@pytest.mark.parametrize("glide_first", [False, True])
def test_a_far_lead_closing_slowly_does_not_keep_the_gas_down(glide_first):
  # it did, for up to 34 s, and the gas factor learner wound up to its limit against the held gas meanwhile
  lon = held(accel=0.12)
  if glide_first:
    drive(lon, 0.0, lead(closing=1.4), s=2.0)
  before = drive(lon, 0.2, lead(closing=1.4))[1]
  drive(lon, 0.6, lead(gap=126.0, closing=2.0), s=1.5)
  assert lon.gas > before + 50.0 and lon.gas > 170.0


def test_the_learners_wait_while_the_gas_is_kept_down():
  lon = held(accel=0.2)
  drive(lon, 0.3, lead(closing=1.4))
  assert lon.hold_release
  before = (lon.bosch_gas_factor, lon.gas_alpha)
  drive(lon, 0.3, lead(closing=1.4), s=10.0)
  assert (lon.bosch_gas_factor, lon.gas_alpha) == before


def test_a_learned_declutch_that_drifted_up_does_not_lift_the_cap_over_the_measured_kickout():
  lon = car()
  lon.dwl.declutch.est = [0.5788, 0.6303, 0.6626, 0.7539, 0.7126, 0.4828]  # read from the car, 2026-12-24
  drive(lon, 0.8, lead(closing=-1.0), s=5.0)
  assert lon.gas == pytest.approx(KICKOUT_SHARE * kickout_gas(V), abs=1.0)


def test_the_load_cap_fades_and_never_steps():
  shares = [cap_share(lead(closing=-0.01 * i), V) for i in range(400)]
  assert shares[0] == 1.0 and shares[-1] == 0.0 and all(0.0 <= a - b < 0.02 for a, b in zip(shares, shares[1:]))
  lon = car()
  drive(lon, 0.8, None, s=5.0)
  gas = [lon.gas]
  for _ in range(100):  # another car cuts in: the gas comes down to the cap at the glide's rate
    gas.append(drive(lon, 0.8, lead(closing=-1.0))[1])
  assert gas[-1] < gas[0] - 20.0 and min(b - a for a, b in zip(gas, gas[1:])) >= -GLIDE_GAS_RAMP * DT - 1e-6


def test_the_learners_are_frozen_while_holding():
  lon = held()
  before = (lon.bosch_gas_factor, lon.bosch_wind_factor, lon.gas_alpha)
  drive(lon, 0.1, s=10.0)  # aEgo 0 against a plan of 0.1 would wind them up
  assert (lon.bosch_gas_factor, lon.bosch_wind_factor, lon.gas_alpha) == before


def test_only_under_drive_with_load_and_only_behind_a_lead_plan():
  for lon in (car(dwl=False), car("cruise"), car("cruise_stop"), car(None)):
    drive(lon, 0.05, s=5.0)
    assert not lon.lead_hold.holding and lon.lead_hold.v_lead is None
    assert lon.dwl_mode != MODE_HOLD or lon.dwl.gas is not None  # the open road's own hold (test_highway_throttle.py)
  lon = held()
  lon.set_dwl(False)
  drive(lon, 0.05)
  assert lon.dwl_mode == MODE_PASS and not lon.lead_hold.holding


def test_the_driver_and_a_stopping_state_end_it():
  for kw in (dict(gas=True), dict(brake=True), dict(state="stopping")):
    lon = held()
    drive(lon, 0.05, **kw)
    assert lon.dwl_mode != MODE_HOLD and not lon.lead_hold.holding


@pytest.mark.parametrize("source", ["lead0", "e2e", "cruise_shaped"])
def test_no_lead_data_is_the_old_path_byte_for_byte(source):
  cc, cs = frame(v=V)
  told, plain = car(source), car(source)
  plans = [0.3 * math.sin(i / 25.0) + 0.02 * math.sin(i / 3.0) - 0.4 * (400 < i < 500) for i in range(900)]
  for accel in plans:
    told.set_follow_lead(None)
    assert told.update(cc, cs, accel) == plain.update(cc, cs, accel) and told.dwl_mode != MODE_HOLD


def test_another_car_starts_over():
  hold = LeadHold(DT)
  for _ in range(100):
    hold.update(0.05, V, 33.0, 0.0, STEADY, 100.0)
  assert hold.holding
  hold.update(0.05, V, 33.0, 0.0, lead(gap=44.0), 100.0)
  assert not hold.holding


def test_the_held_gas_moves_slowly_and_stays_put_inside_the_still_band():
  hold, gas = LeadHold(DT), 100.0
  for _ in range(200):
    gas = hold.update(0.05, V, 33.0, 0.0, STEADY, gas)
  start = gas
  for _ in range(100):  # 0.3 m/s off the lead's speed is about 8 units: no move
    gas = hold.update(0.05, V, 33.0, 0.0, lead(closing=0.3), gas)
  assert gas == start
  faster = lead(closing=-1.0)
  moves = []
  for _ in range(400):
    last, gas = gas, hold.update(0.05, V, 33.0, 0.0, faster, gas)
    moves.append(gas - last)
  assert hold.holding and 10.0 < gas - start < 40.0 and max(moves) <= HOLD_SLEW * DT + 1e-6


def close_up(plan=0.3, who=None, s=20.0, v=V, v_set=36.0, hill=0.0):
  """The hold alone, s seconds of one plan behind who (2.2 s ahead): (hold, gas)"""
  hold, gas = LeadHold(DT), 100.0
  for _ in range(round(s / DT)):
    gas = hold.update(plan, v, v_set, hill, who or lead(gap=2.2 * v, v=v), 100.0 if gas is None else gas)
  return hold, gas


def test_it_closes_up_while_the_plan_asks_behind_a_long_gap():
  hold, gas = close_up()
  assert hold.holding and hold.close == CLOSE_SPEED
  still, same = close_up(who=lead(gap=1.39 * V))  # near enough: the lead's speed, as before
  assert still.holding and still.close == 0.0
  assert HOLD_STILL < gas - same <= GAS_PER_ACCEL * CLOSE_TRIM_MAX
  rested, _ = close_up(plan=CLOSE_PLAN[0])  # the planner is content with the gap
  assert rested.holding and rested.close == 0.0


def test_closing_up_fades_before_the_hold_would_end():
  shares = [close_up(who=lead(gap=tg * V))[0].close for tg in (1.8, 1.65, 1.55, 1.45, 1.4, 1.25)]
  assert shares == sorted(shares, reverse=True) and shares[0] == CLOSE_SPEED and shares[-2:] == [pytest.approx(0.0, abs=1e-9)] * 2
  assert CLOSE_TIME_GAP[0] > HOLD_MIN_TIME_GAP


@pytest.mark.parametrize("plan,who,hill", [(-0.01, lead(gap=66.0), 0.0), (0.3, lead(gap=66.0, a=-0.31), 0.0), (0.3, lead(gap=66.0), -0.1)])
def test_closing_up_stops_at_once(plan, who, hill):
  """a plan under zero, a lead that slows, a crest: long before the hold itself ends"""
  hold, gas = close_up()
  for _ in range(round(0.1 / DT)):  # the crest passes LOW_CREST_TAU first
    hold.update(plan, V, 36.0, hill, who, gas)
  assert hold.holding and hold.close == 0.0


def test_closing_up_comes_in_slowly_and_not_for_another_car():
  hold, gas = close_up()
  hold.update(0.3, V, 36.0, 0.0, lead(gap=60.0), gas)  # a cut-in
  assert not hold.holding and hold.close <= CLOSE_RISE * DT + 1e-9
  hold, gas = close_up()
  hold.update(0.3, V, 36.0, 0.0, lead(gap=66.0, a=-0.6), gas)  # the hold's own exit
  assert not hold.holding and hold.close == 0.0


def test_closing_up_never_aims_over_the_set_speed():
  assert close_up(v_set=V)[1] == pytest.approx(close_up(v_set=V, who=lead(gap=1.39 * V))[1])


@pytest.mark.parametrize("v,plan", [(12.0, 0.35), (16.0, 0.3), (20.0, 0.3), (23.0, 0.3), (CLOSE_FROM[0], 0.3)])
def test_closing_up_is_off_under_highway_speed(v, plan, monkeypatch):
  gas = close_up(plan, v=v)[1]
  monkeypatch.setattr(LeadHold, "_close_up", lambda *_: 0.0)
  assert close_up(plan, v=v)[1] == gas


@pytest.mark.parametrize("d_rel,a_lead", [(math.nan, 0.0), (66.0, math.nan)])
def test_closing_up_needs_known_numbers(d_rel, a_lead):
  hold, _ = close_up()
  hold.last_lead = None
  assert hold._close_up(0.3, FollowLead(d_rel, V, 0.0, math.inf, a_lead), V, 36.0) == 0.0


def test_closing_up_stays_under_the_load_cap():
  hold, gas = LeadHold(DT), 100.0
  for _ in range(1000):
    gas = hold.update(0.3, V, 36.0, 0.0, lead(gap=66.0), gas, 110.0)
  assert hold.close == CLOSE_SPEED and gas <= 110.0 + 1e-6
