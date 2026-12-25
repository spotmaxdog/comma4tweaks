"""Drive with Load's highway hold (bosch_dwl.HighwayThrottle): the still foot, the edge load, the push, the hand-overs, and that
no brake decision moves with it. Owner's rules: a steady foot, accept speed drift; never weaken or delay a real brake."""
import itertools
import random
from types import SimpleNamespace

import pytest

from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.honda import bosch_dwl as bc
from opendbc.car.honda.bosch_dwl import (EDGE_LOAD_FRACTION, EDGE_REQUEST, GLIDE_GAS, GLIDE_GAS_RAMP, HOLD_DEAD_GAS, HOLD_GAS_RATE,
                                         MODE_HOLD, MODE_LOAD, MODE_PASS, MODE_RECOVER, MPH, PUSH_RATE, TRIM_RANGE, DriveWithLoad,
                                         band_for, ceiling_ease, deadband_cruise_request, edge_request)
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams

PID = structs.CarControl.Actuators.LongControlState.pid
DT, VS, ROAD, PLAN = 2 * DT_CTRL, 70 * MPH, 0.05, 0.9
HOLD_70 = 126.0


def gas_of(force):  # the gas lookup with the factors of the 2026-12-22 drive
  return min(max(((force + 0.042) * 0.556 + 0.2) / 2.2 * 1600.0, 0.0), 1600.0)


class Hold:
  """A DriveWithLoad and the gas it last sent."""
  def __init__(self, gas=HOLD_70):
    self.d, self.gas = DriveWithLoad(DT), gas

  def settle(self):
    self.run(1.0, 0.0, force=0.05, plan_accel=0.0)
    return self

  def step(self, off_mph, force=PLAN, vs=VS, active=True, plan_accel=0.5, hill=0.0, resuming=False):
    out = self.d.update(force, vs + off_mph * MPH, vs, active, PID, raw_plan_force=force, plan_accel=plan_accel, road_load=ROAD,
                        hill=hill, last_gas=self.gas, gas_of=gas_of, resuming=resuming)
    if self.d.gas is not None:
      self.gas = self.d.gas
    return out

  def run(self, seconds, off, rate_mph_s=0.0, **kw):
    out = []
    for _ in range(int(round(seconds / DT))):
      off += rate_mph_s * DT
      self.step(off, **kw)
      out.append(self.gas)
    return out, off

  def edge(self, off):
    return min(gas_of(EDGE_LOAD_FRACTION * self.d.declutch.estimate(VS + off * MPH)), bc.kickout_gas(VS + off * MPH))


# ---- the still foot

def test_the_gas_stands_still_at_the_set_speed():
  h = Hold()
  out = [h.step(0.3 if i % 50 < 25 else -0.3, force=0.05, plan_accel=0.0) and h.gas for i in range(int(60 / DT))]
  assert set(out) == {HOLD_70} and h.d.mode == MODE_HOLD
  # a gas neither LOAD (gas_of(0) and up) nor GLIDE (20) could send
  assert GLIDE_GAS < HOLD_70 < gas_of(0.0)


def test_it_moves_only_when_it_is_far_enough_off_and_slowly():
  h = Hold()
  h.run(1.0, 0.0, force=0.05, plan_accel=0.0)
  assert set(h.run(3.0, -0.9 * HOLD_DEAD_GAS / 5.1, force=0.05, plan_accel=0.1)[0]) == {HOLD_70}  # 9 units wanted: stays
  out, _ = h.run(20.0, 0.0, hill=0.3, force=0.35, plan_accel=0.0)                              # a 3 % climb: 40 % of it
  assert max(b - a for a, b in zip(out, out[1:])) <= HOLD_GAS_RATE * DT + 1e-9
  assert abs(out[-1] - (HOLD_70 + 0.3 * bc.GRADE_GAS)) < HOLD_DEAD_GAS


def test_a_steady_shortfall_is_learned_on_the_flat_but_not_on_a_climb():
  flat, climb = Hold().settle(), Hold().settle()
  flat.run(20.0, -2.5)
  climb.run(20.0, -2.5, hill=0.3)
  assert flat.d.throttle.trim > 2.0 * climb.d.throttle.trim > 0.0
  flat.run(600.0, -2.5)
  assert flat.d.throttle.trim <= TRIM_RANGE[1]


# ---- the edge load and the push

def test_the_gas_rises_to_the_edge_inside_the_band():
  for off, want in ((-1.0, None), (-2.75, None), (-3.6, "edge"), (-4.9, "edge")):
    h = Hold().settle()
    h.run(4.0, off)
    if want:
      assert abs(h.gas - h.edge(off)) < 1e-6 and h.d.mode == MODE_HOLD
      assert h.gas < gas_of(h.d.declutch.estimate(VS))
    else:
      assert HOLD_70 <= h.gas < h.edge(off) - 20.0


def test_a_learned_declutch_that_drifted_up_does_not_lift_the_edge_but_the_push_still_goes_past():
  h = Hold().settle()
  h.d.declutch.est = [0.5788, 0.6303, 0.6626, 0.7539, 0.7126, 0.4828]  # read from the car, 2026-12-24
  h.run(5.0, -4.0)
  assert abs(h.gas - bc.kickout_gas(VS - 4.0 * MPH)) < 1.0
  h.run(4.0, -5.05)
  assert h.gas > bc.kickout_gas(VS - 5.05 * MPH) + 60.0


def test_push_starts_at_five_under_and_is_gradual():
  h = Hold().settle()
  h.run(5.0, -4.95)
  at_edge = h.gas
  out, _ = h.run(2.0, -5.05)
  assert h.d.mode == MODE_RECOVER
  per_unit = gas_of(1.0) - gas_of(0.0)
  assert out[0] - at_edge < 2.0 and max(b - a for a, b in zip(out, out[1:])) <= PUSH_RATE * DT * per_unit + 1e-6
  assert abs(out[-1] - at_edge - 2.0 * PUSH_RATE * per_unit) < 1.0


@pytest.mark.parametrize("rate, grows", [(1 / 6, True), (1 / 4.5, False)])
def test_push_grows_only_below_one_mph_every_five_seconds(rate, grows):
  h = Hold().settle()
  h.step(-4.95)
  _, off = h.run(2.0, -5.05, force=3.0)              # not gaining: the push builds
  _, off = h.run(5.0, off, rate, force=3.0)          # the trend settles
  before = h.d.throttle.push
  h.run(1.0, off, rate, force=3.0)
  assert (h.d.throttle.push > before) is grows


def test_push_shrinks_back_to_the_edge_when_the_climb_eases():
  h = Hold().settle()
  h.step(-4.95)
  _, off = h.run(3.0, -5.05)
  assert h.d.throttle.push > 0.2
  before = h.d.throttle.push
  h.run(1.8, off, 1.5)                               # 0.67 m/s^2, far more than the push gives
  assert h.d.throttle.push < before and h.gas > h.edge(-4.0) - 1.0  # the measured kickout itself rises a little with speed


def test_push_is_over_at_two_under_and_eases_off():
  h = Hold().settle()
  h.step(-4.95)
  h.run(3.0, -5.05)
  tail, _ = h.run(12.0, -1.9)
  assert max(a - b for a, b in zip(tail, tail[1:])) <= GLIDE_GAS_RAMP * DT + 1e-9
  assert tail[int(1.0 / DT)] > 200.0                 # eased, not dropped
  assert abs(h.gas - HOLD_70 - 1.9 * 5.1 - h.d.throttle.trim) <= HOLD_DEAD_GAS and h.d.mode == MODE_HOLD


def test_edge_and_push_never_exceed_the_plan():
  h = Hold().settle()
  h.step(-4.95, force=0.3)
  assert max(h.run(5.0, -5.05, force=0.3)[0]) <= gas_of(0.3) + 1e-9


# ---- the way up (or down) to a set speed

def test_accelerating_up_to_a_set_speed_is_the_plans():
  h = Hold()
  off = -15.0
  while off < -5.0:
    off += 0.6 * DT
    assert h.step(off) == (PLAN, False) and h.d.gas is None and h.d.mode == MODE_RECOVER
  h = Hold()
  h.step(0.0)
  assert h.step(-8.0, vs=VS + 8 * MPH) == (PLAN, False) and h.d.gas is None
  # a raise inside the band: today's seek, not the 40 s centering
  h = Hold()
  h.step(0.0)
  assert h.step(-3.0, vs=VS + 3 * MPH, force=0.2)[0] == 0.2 and h.d.gas is None and h.d.mode == MODE_LOAD
  h.step(-0.4, vs=VS + 3 * MPH, force=0.1)
  assert h.d.gas is not None                         # there: the hold takes over


def test_a_lowered_set_speed_glides_down_to_it():
  h = Hold()
  h.step(0.0, force=0.05, plan_accel=0.0)
  out, _ = h.run(3.0, 4.0, vs=VS - 4 * MPH, force=0.05, plan_accel=0.0)
  assert out[-1] == GLIDE_GAS and max(a - b for a, b in zip(out, out[1:])) <= GLIDE_GAS_RAMP * DT + 1e-9
  assert h.run(3.0, 0.3, vs=VS - 4 * MPH, force=0.05, plan_accel=0.0)[0][-1] == GLIDE_GAS
  assert h.run(6.0, -0.1, vs=VS - 4 * MPH, force=0.05, plan_accel=0.0)[0][-1] > 90.0


def test_high_glide_only_near_the_over_speed_brake_point():
  h = Hold()
  h.step(0.0, force=0.05, plan_accel=0.0)
  assert h.run(20.0, 4.8, force=0.05, plan_accel=0.0)[0][-1] > GLIDE_GAS  # brake point 7 mph over: from 5 over
  assert h.run(5.0, 5.1, force=0.05, plan_accel=0.0)[0][-1] == GLIDE_GAS
  assert h.run(5.0, 3.1, force=0.05, plan_accel=0.0)[0][-1] == GLIDE_GAS  # until 3 over
  assert h.run(5.0, 2.9, force=0.05, plan_accel=0.0)[0][-1] > GLIDE_GAS


# ---- hand-overs

def test_one_frame_source_flip_keeps_the_episode_and_a_long_one_ends_it():
  h = Hold().settle()
  h.step(-4.95)
  h.run(1.0, -5.05)
  push, gas = h.d.throttle.push, h.gas
  assert h.step(-5.05, active=False) == (PLAN, True) and h.d.gas is None and h.d.mode == MODE_PASS  # dropped on that frame
  assert h.step(-5.05, active=False, resuming=True)[1] is True                                    # the brakes stay stock ...
  assert abs(h.d.gas - gas) <= GLIDE_GAS_RAMP * DT + 1e-9 and h.d.throttle.push >= push > 0.0      # ... the foot is back
  for _ in range(int(20 / DT)):                      # any length of it
    h.step(-5.05, active=False)
  assert h.d.throttle.v_set is None and h.d.gas is None
  assert h.step(-5.05) == (PLAN, False) and h.d.gas is None  # a new way up
  h = Hold()
  h.step(0.0, active=False, resuming=True)
  assert h.d.gas is None                             # nothing to resume: the dwell is stock


def test_speed_taken_off_by_another_plan_is_won_back_by_the_plan():
  """Slower traffic, a cut-in, the model: with cruise labels flickering in between, and out of a hold already under the set speed."""
  for off, cruise_every in ((0.0, 1.2), (0.0, 99.0), (-3.0, 0.6)):
    h = Hold().settle()
    h.run(3.0, off)
    v, t = off, 0.0
    while v > -8.0:
      v, t = v - 1.0 * DT / MPH, t + DT
      if t % cruise_every < 2 * DT and t > 1.0:
        h.step(v, resuming=True, active=False)
      else:
        h.step(v, active=False, force=-1.0, plan_accel=-1.0)
    while v < -0.6:
      assert h.step(v) == (PLAN, False) or h.d.mode == MODE_LOAD
      assert h.d.gas is None                         # never the edge load, the gradual push or the 40 s centering
      v += 0.6 * DT / MPH
    h.step(-0.4)
    assert h.d.gas is not None


def test_flips_that_take_no_speed_off_keep_the_episode():
  h = Hold().settle()
  h.run(5.0, -4.0)
  for i in range(int(60 / DT)):                      # a climb at the edge load, a lead or the model for a frame or three a second
    out = h.step(-4.0, active=i % 50 > 2, resuming=i % 50 > 2, plan_accel=0.5 if i % 50 > 2 else -0.05)
  assert not h.d.throttle.approach and abs(h.gas - h.edge(-4.0)) < 1.0 and out[1] is False


def test_taking_over_starts_from_the_present_gas():
  for gas in (0.0, 20.0, 175.0, 400.0):
    h = Hold(gas)
    out, _ = h.run(3.0, 0.0, force=0.05, plan_accel=0.0)
    assert abs(out[0] - max(gas, GLIDE_GAS)) <= GLIDE_GAS_RAMP * DT + 1e-9
    assert abs(out[-1] - HOLD_70) <= bc.HOLD_DONE_GAS


@pytest.mark.parametrize("off", [-4.5, -5.05, -1.0, 0.0, 3.0])
def test_a_real_slowdown_drops_the_hold_on_the_same_frame(off):
  for force, accel, hill in ((-0.8, -1.0, 0.0), (-0.1, -0.3, 0.0), (0.05, -0.3, 0.3)):
    h = Hold()
    h.step(-4.4)
    h.run(2.0, off)
    out, brakes = h.step(off, force=force, plan_accel=accel, hill=hill)
    assert h.d.gas is None and brakes is (force < -0.2)
    assert out <= max(force, 0.0)                    # the plan's own force or less, on a climb too


def test_no_brake_decision_depends_on_the_hold():
  """The same plan sequence with and without the hold: the same brake frames, with the same force."""
  frames = [(off, plan, hill) for off, plan, hill in itertools.product((-6, -3, 0, 2, 5, 6.9, 7.1, 8), (0.6, 0.1, 0.0, -0.05, -0.15, -0.3, -1.0, -2.5),
                                                                     (-0.5, -0.2, 0.0, 0.3))]
  old, new, brakes = DriveWithLoad(DT), Hold(), 0
  for (off, plan, hill), order in itertools.product(frames, (1, 0)):
    for o, p, g in ((off, plan, hill), (off, 0.0, hill)) if order else ((off, plan, hill),) * 3:
      force = p + g + ROAD
      a = old.update(force, VS + o * MPH, VS, True, PID, raw_plan_force=force, plan_accel=p, road_load=ROAD)
      b = new.step(o, force=force, plan_accel=p, hill=g)
      assert a[1] == b[1] and old.braking == new.d.braking and old.hold_braking == new.d.hold_braking
      if a[1]:
        brakes += 1
        assert a[0] == b[0] and new.d.gas is None
  assert brakes > 100


def test_a_stale_trim_is_unlearned_in_two_minutes():
  h, v = Hold(), 0.0
  h.d.throttle.trim = TRIM_RANGE[1]                  # a headwind that is gone
  over = 0
  for _ in range(int(240 / DT)):
    h.step(v, force=0.05, plan_accel=0.0)
    v += (0.0022 * (h.gas - HOLD_70)) / MPH * DT - 0.0035 * v * DT
    over += v > 2.0
  assert over * DT < 150.0 and v < 2.0


def test_one_nan_gas_does_not_stick():
  h = Hold().settle()
  h.gas = float("nan")
  h.step(0.0, force=0.05, plan_accel=0.0)
  assert GLIDE_GAS <= h.gas < HOLD_70


def test_a_displayed_58_has_the_hold():
  h, vs = Hold(), 58 * 1.6 / 3.6                     # set speeds move in 1.6 kph: 57.66 mph
  h.run(1.0, 0.0, vs=vs, force=0.05, plan_accel=0.0)
  assert h.d.mode == MODE_HOLD
  h.run(5.0, -2.2, vs=vs)
  assert h.gas > 250.0 and vs - 2.2 * MPH > bc.HIGHWAY_FLOOR


def test_city_and_narrow_highway_bands_are_the_low_speed_holds():
  for vs, profile in ((40 * MPH, None), (57 * MPH, None), (VS, "city")):
    h = Hold()
    if profile:
      h.d.profile = profile
    h.run(1.0, 0.0, vs=vs, force=0.05, plan_accel=0.0)
    assert h.d.mode == MODE_HOLD and h.d.throttle.v_set is None and h.d.city.v_set == vs


def test_planner_asks_for_the_edge_near_the_band_bottom_only():
  band = band_for(VS)
  assert edge_request(0.0, band) == edge_request(-1.9 * MPH, band) == edge_request(3.0, band) == 0.0
  assert edge_request(-3.6 * MPH, band) == EDGE_REQUEST
  # continuous with the seek where it starts, and never falling as the speed falls
  asks = [max(deadband_cruise_request(-x * MPH / 100, band), edge_request(-x * MPH / 100, band)) for x in range(0, 500)]
  assert all(0.0 <= b - a < 0.01 for a, b in zip(asks, asks[1:]))
  assert edge_request(-1.0, band_for(40 * MPH)) == edge_request(-0.9 * MPH, band_for(56 * MPH)) == 0.0


# ---- through the real BoschLongitudinal

def accord(dwl=True):
  cp = CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)
  lon = BoschLongitudinal(cp, CarControllerParams(cp))
  lon.set_dwl(dwl)
  lon.set_factors(0.556, 0.11)
  lon.gas_alpha = 0.042
  lon.set_plan_source("cruise")
  return lon


def drive(lon, seconds, accel=0.0, v=VS, source="cruise", gas=False, brake=False, state="pid", a_ego=0.0, pitch=0.0):
  cc = structs.CarControl(longActive=True)
  cc.actuators.longControlState = state
  cc.hudControl.setSpeed = VS
  cs = SimpleNamespace(out=SimpleNamespace(vEgo=v, aEgo=a_ego, gasPressed=gas, brakePressed=brake, standstill=False))
  lon.set_plan_source(source)
  lon.observe_orientation([0.0, pitch, 0.0])
  return [lon.update(cc, cs, accel) for _ in range(max(1, int(round(seconds / DT))))]


def test_hold_reaches_the_car_and_teaches_the_gas_nothing():
  lon = accord()
  drive(lon, 1.0)
  factors = (lon.bosch_gas_factor, lon.gas_alpha)
  accel, gas, force, braking = drive(lon, 20.0, a_ego=-0.3)[-1]
  assert lon.dwl_mode == MODE_HOLD and gas == lon.bosch_last_gas and abs(gas - HOLD_70) <= HOLD_DEAD_GAS and not braking
  assert (lon.bosch_gas_factor, lon.gas_alpha) == factors
  # never a force at which create_acc_commands would cut the gas (under the lookup's -0.2), and an accel that belongs to it
  assert force >= 0.0 and abs(accel - (force - lon.bosch_wind_factor * 0.267)) < 0.01


@pytest.mark.parametrize("source", ["lead0", "e2e", "cruise_shaped", "cruise_stop", None])
def test_any_other_plan_source_drops_the_hold_on_the_same_frame(source):
  held, stock = accord(), accord()
  drive(held, 3.0)
  assert held.dwl.gas is not None
  assert drive(held, 0.0, -1.5, source=source)[0][3] is True  # brakes at once, as if it had never held
  assert held.dwl.gas is None
  assert drive(stock, 0.0, -1.5, source=source)[0][3] is True


def test_driver_pedals_and_leaving_pid_drop_the_hold_on_the_same_frame():
  for kw in (dict(gas=True), dict(brake=True), dict(state="off"), dict(state="stopping")):
    lon = accord()
    drive(lon, 3.0)
    drive(lon, 0.0, **kw)
    assert lon.dwl.gas is None and lon.dwl_mode == MODE_PASS
  # after the driver's gas the set speed is approached again, down here
  lon = accord()
  drive(lon, 3.0)
  drive(lon, 0.0, gas=True)
  assert drive(lon, 5.0, v=VS + 3 * MPH)[-1][1] == GLIDE_GAS


def test_a_source_flip_does_not_pulse_the_gas():
  lon = accord()
  drive(lon, 5.0)
  drive(lon, 0.0, accel=-0.02, source="lead0")
  dwell = [f[1] for f in drive(lon, 0.4)]            # the 0.5 s before Drive with Load takes the plan back
  assert not lon.dwl_active and max(dwell) <= HOLD_70 + HOLD_DEAD_GAS and min(dwell) >= HOLD_70 - 2 * GLIDE_GAS_RAMP * DT


def test_after_the_over_speed_brake_the_car_glides_before_any_gas():
  lon = accord()
  drive(lon, 3.0)
  assert drive(lon, 2.0, -0.4, v=VS * 1.10 + 0.3, pitch=-0.05)[-1][3] is True  # a descent, past +10 %
  out = drive(lon, 5.0, 0.0, v=VS + 6.0 * MPH)
  gas = [g for _, g, _, braking in out if not braking]
  assert len(gas) > 100 and set(gas) == {GLIDE_GAS}


def test_off_is_untouched():
  lon = accord(dwl=False)
  out = drive(lon, 5.0)
  assert lon.dwl.gas is None and lon.dwl_mode == MODE_PASS and lon.dwl.throttle.v_set is None
  assert out[-1][0] == 0.0


# ---- a ceiling under the set speed (a speed limit, a curve): it comes through the cruise plan, 1 m/s^2 per m/s of speed error

def test_ceiling_ease():
  band = band_for(VS)
  for off, road in itertools.product((-7.0, -5.0, -3.0, -1.0, -0.2, 0.0, 3.0, 7.0), (-0.5, -0.27, -0.17, 0.03, 0.5)):
    own = deadband_cruise_request(off * MPH, band)
    ease = [ceiling_ease(own - 0.004 * i, own, road) for i in range(150)]
    assert ease[0] == 1.0 and all(a >= b for a, b in zip(ease, ease[1:]))  # plain cruise keeps all of its gas
    assert ceiling_ease(min(own, 0.0) - bc.CRUISE_TRIM_TOL, own, road) == 0.0
    # a brake needs a plan both deeper than the trim tolerance and past the force threshold: no gas is left there
    assert ceiling_ease(min(own - bc.CRUISE_TRIM_TOL, bc.OVERSPEED_GLIDE_FORCE - road), own, road) == 0.0
  assert ceiling_ease(None, 0.0, 0.0) == 0.0


def ceiling_run(under, hill, seconds=150.0, lift_at=None):
  """The set speed VS with a ceiling `under` mph below it from 20 s, on a hill (m/s^2, a function of time): per frame (gas
  sent, braking, mph over the set speed, the hold's gas). The car of the climb test below, with 0.1 s of delay."""
  lon, v, accel, plan, out, pipe = accord(), VS, 0.0, 0.0, [], [0.0] * 5
  drive(lon, 0.0)
  for i in range(int(seconds / DT)):
    t, band = i * DT, band_for(VS)
    if 20.0 <= t < (lift_at or seconds):
      ask = min(max(VS - under * MPH - v, -1.2), 0.58)
    else:
      ask = max(deadband_cruise_request(v - VS, band), edge_request(v - VS, band) if v < VS else 0.0)
    plan = ask if ask < plan else min(ask, plan + 0.8 * DT)
    acc, g, force, braking = drive(lon, 0.0, plan, v=v, a_ego=accel, pitch=hill(t) / 9.81)[0]
    g = 0.0 if braking or force <= -0.2 else g       # create_acc_commands
    pipe.append(min(acc, 0.0) if braking else 0.0022 * (g - HOLD_70) - 0.84 * hill(t))
    accel += (pipe.pop(0) - accel) * DT / 0.2
    v += accel * DT
    out.append((g, braking, (v - VS) / MPH, lon.dwl.gas))
  return out


@pytest.mark.parametrize("under, hill", [(0.6, 0.0), (1.0, 0.0), (3.0, 0.0), (8.0, 0.0), (1.0, -0.12), (3.0, -0.12), (3.0, 0.3), (8.0, 0.3)])
def test_the_foot_is_steady_under_a_ceiling(under, hill):
  out = ceiling_run(under, lambda t: hill)[int(70 / DT):]
  gas, speeds = [o[0] for o in out], [o[2] + under for o in out]
  assert max(gas) - min(gas) < 30.0                  # before: 20 and 145 or more in turn, up to six times a second
  assert len({o[1] for o in out}) == 1               # and never on and off the brake
  assert -0.6 < min(speeds) and max(speeds) < 0.2


def test_no_gas_just_before_a_brake_under_a_ceiling():
  for under in (0.6, 1.0):                           # flat, then a 3 % descent
    out = ceiling_run(under, lambda t: -0.3 * min(max((t - 60.0) / 8.0, 0.0), 1.0))
    onsets = [i for i in range(int(55 / DT), len(out)) if out[i][1] and not out[i - 1][1]]
    assert len(onsets) == 1 and max(o[0] for o in out[onsets[0] - 25:onsets[0]]) <= 60.0


def test_a_lifted_ceiling_is_a_way_up():
  out = ceiling_run(4.0, lambda t: 0.0, lift_at=80.0)
  i = int(80.6 / DT)                                 # the plan has built up
  while out[i][2] < -0.6:
    assert out[i][3] is None                         # the plan drives, not the hold
    i += 1
  assert i * DT < 90.0


# ---- a hill, closed loop

def test_a_climb_held_at_the_edge_that_ends_does_not_start_pulsing():
  """5.3 % at 70 mph, then flat (before: gas 332 -> 174 within 10 s, then 175 / 20 every 12 s). Car: 0.0022 m/s^2 per unit."""
  lon, v, accel, plan, gas, speeds = accord(), VS, 0.0, 0.0, [], []
  for i in range(int(180 / DT)):
    t, band = i * DT, band_for(VS)
    hill = 0.52 * min(max((t - 10.0) / 3.0, 0.0), 1.0) * (1.0 - min(max((t - 80.0) / 3.0, 0.0), 1.0))
    ask = max(deadband_cruise_request(v - VS, band), edge_request(v - VS, band) if v < VS else 0.0)
    plan = min(ask, plan + 0.4 * DT) if ask >= 0.0 else ask
    _, g, _, braking = drive(lon, 0.0, plan, v=v, a_ego=accel, pitch=hill / 9.81)[0]
    assert not braking
    accel += (0.0022 * (g - HOLD_70) - 0.84 * hill - accel) * DT / 0.3
    v += accel * DT
    gas.append(g)
    speeds.append((v - VS) / MPH)
  at = lambda s: int(s / DT)
  climb = gas[at(40):at(80)]
  assert max(climb) - min(climb) < 12.0 and max(gas) < gas_of(lon.dwl.declutch.estimate(VS))  # one steady load under the kickout
  assert min(speeds) > -5.0 and max(speeds) < 4.0
  after = gas[at(85):]
  low, rises = after[0], 0.0
  for g in after:
    low = min(low, g)
    rises = max(rises, g - low)
  assert rises < 30.0 and min(after) > 90.0          # it comes down once and stays: no glide, no second push


# ---- the learners

def test_a_hold_only_ever_lowers_the_wind_factor():
  """Too high a wind factor starts a brake late. A params reset starts it at 1.0; frozen there, a lead asking -0.5 never braked."""
  lon = accord()
  lon.set_factors(0.556, 1.0)
  drive(lon, 1.0)
  before = lon.bosch_wind_factor
  drive(lon, 1.0, a_ego=-0.3)                        # a car that slows more than asked would teach a higher one
  assert 0.95 < lon.bosch_wind_factor / before < 1.0
  drive(lon, 240.0)
  assert lon.bosch_wind_factor == lon.bosch_wind_factor_before_brake == 0.1
  assert drive(lon, 0.0, -0.5, source="lead0")[0][3] is True


@pytest.mark.parametrize("wind", [0.1, 0.6, 1.0, 2.0])
def test_no_brake_is_later_than_without_the_hold_whatever_the_wind_factor(wind):
  """The same random plans, speeds and sources with the hold and without it, learners running."""
  rng = random.Random(7)
  held, plain = accord(), accord()
  plain.dwl.throttle.update = lambda *a, **k: None   # LOAD / GLIDE / RECOVER, as before the hold
  for lon in (held, plain):
    lon.set_factors(0.4, wind)
  v, plan, source, pitch, late, brakes, holds = VS, 0.0, "cruise", 0.0, 0, 0, 0
  was = False
  for _ in range(40):
    source = rng.choice(["cruise"] * 5 + ["lead0", "e2e"])
    pitch, off = rng.choice([0.0, 0.0, 0.03, -0.03]), rng.choice([0.0, 0.0, 1.0, -3.0, -5.5, 6.0, 8.0])
    ask = 0.0 if source == "cruise" and rng.random() < 0.7 else rng.choice([-0.05, -0.15, -0.3, -0.5, -0.8, -2.0])
    for _ in range(int(rng.uniform(0.5, 12.0) / DT)):
      v += min(max(VS + off * MPH - v, -2.0 * DT), DT)
      own = max(deadband_cruise_request(v - VS, band_for(VS)), 0.4 * (VS - v) if v < VS - 5 * MPH else -1.0)
      plan += min(max((ask if ask < 0.0 else own) - plan, -2.5 * DT), DT)
      a_ego = plan + rng.gauss(0.0, 0.15)
      a, b = (drive(lon, 0.0, plan, v=v, source=source, a_ego=a_ego, pitch=pitch)[0] for lon in (held, plain))
      assert held.bosch_wind_factor <= plain.bosch_wind_factor + 1e-3
      holds += held.dwl.gas is not None
      brakes += b[3] and not was                     # an onset without the hold: the hold's car brakes by then, and as hard
      late += b[3] and not was and not a[3]
      was = b[3]
      if a[3] and b[3]:
        assert a[0] <= b[0] + 1e-9
  assert late == 0 and brakes > 5 and holds > 500


def test_the_gas_factor_learns_only_below_the_band():
  """A factor that was low when the hold took over (0.30 was saved) made the plan's own gas too little for a headwind: the push
  stops at the plan, and the car sat 25 mph under the set speed."""
  lon, v, accel, plan = accord(), VS, 0.0, 0.0
  lon.set_factors(0.30, 0.11)
  drive(lon, 1.0)
  held = lon.bosch_gas_factor
  drive(lon, 10.0, 0.2, v=VS - 3 * MPH, a_ego=-0.1)
  assert lon.dwl_mode == MODE_HOLD and lon.bosch_gas_factor == held
  low = 0.0
  for i in range(int(240 / DT)):
    err = VS - v
    ask = min(max(deadband_cruise_request(-err, band_for(VS)), 0.4 * err if err > 2 * MPH else 0.0), 0.58)
    plan = min(ask, plan + 0.4 * DT)
    g = drive(lon, 0.0, plan, v=v, a_ego=accel)[0][1]
    accel += (0.0022 * (g - HOLD_70) - 0.45 - accel) * DT / 0.3  # wants gas 330, the plan's with that factor is 285
    v += accel * DT
    low = min(low, (v - VS) / MPH)
  assert -8.0 < low < -5.0 and v > VS - 5.5 * MPH and lon.bosch_gas_factor > held
