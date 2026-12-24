import pytest

from opendbc.car import structs
from opendbc.car.honda.bosch_dwl import (EDGE_LOAD_FRACTION, EDGE_REQUEST, MODE_LOAD, MODE_RECOVER, MPH, PUSH_RATE, DriveWithLoad,
                                         band_for, deadband_cruise_request, edge_request)

PID = structs.CarControl.Actuators.LongControlState.pid
DT, VS, ROAD, PLAN = 0.02, 70 * MPH, 0.05, 0.9


def step(d, off_mph, force=PLAN, vs=VS, active=True):
  return d.update(force, vs + off_mph * MPH, vs, active, PID, raw_plan_force=force, plan_accel=0.5, road_load=ROAD)


def edge(d, off):
  return EDGE_LOAD_FRACTION * d.declutch.estimate(VS + off * MPH)


def hold(d, seconds, off, rate_mph_s=0.0, force=PLAN):
  out = []
  for _ in range(int(round(seconds / DT))):
    off += rate_mph_s * DT
    out.append(step(d, off, force)[0])
  return out, off


def test_load_rises_to_the_edge_inside_the_band():
  d = DriveWithLoad(DT)
  assert step(d, -1.0)[0] == d.cap
  assert d.cap < step(d, -2.75)[0] < edge(d, -2.75)
  force, brakes = step(d, -4.5)
  assert abs(force - edge(d, -4.5)) < 1e-9 and not brakes and d.mode == MODE_LOAD
  assert force < d.declutch.estimate(VS)


def test_push_starts_at_five_under_and_is_gradual():
  d = DriveWithLoad(DT)
  at_edge = step(d, -4.95)[0]
  out, _ = hold(d, 2.0, -5.05)
  assert d.mode == MODE_RECOVER
  assert abs(out[0] - at_edge) < 0.01 and max(b - a for a, b in zip(out, out[1:])) <= PUSH_RATE * DT + 1e-9
  assert abs(out[-1] - edge(d, -5.05) - 2.0 * PUSH_RATE) < 1e-6


@pytest.mark.parametrize("rate, grows", [(1 / 6, True), (1 / 4.5, False)])
def test_push_grows_only_below_one_mph_every_five_seconds(rate, grows):
  d = DriveWithLoad(DT)
  step(d, -4.95)
  _, off = hold(d, 2.0, -5.05, force=3.0)      # not gaining: the push builds
  _, off = hold(d, 5.0, off, rate, force=3.0)  # the trend settles
  before = d.recover_gate.push
  hold(d, 1.0, off, rate, force=3.0)
  assert (d.recover_gate.push > before) is grows


def test_push_shrinks_back_to_the_edge_when_the_climb_eases():
  d = DriveWithLoad(DT)
  step(d, -4.95)
  _, off = hold(d, 3.0, -5.05)
  assert d.recover_gate.push > 0.2
  out, _ = hold(d, 1.8, off, 1.5)       # 0.67 m/s^2, far more than the push gives
  assert out[-1] < max(out)


def test_push_is_over_at_two_under_and_never_exceeds_the_plan():
  d = DriveWithLoad(DT)
  step(d, -4.95)
  hold(d, 3.0, -5.05)
  tail, _ = hold(d, 4.0, -1.9)          # eased off, not dropped
  assert max(a - b for a, b in zip(tail, tail[1:])) < 0.01 and tail[-1] == d.cap and d.mode == MODE_LOAD
  d = DriveWithLoad(DT)
  step(d, -4.95, force=0.3)
  assert max(hold(d, 5.0, -5.05, force=0.3)[0]) <= 0.3


def test_initial_acceleration_and_raised_set_speed_are_not_held_back():
  d = DriveWithLoad(DT)
  assert min(hold(d, 20.0, -15.0, 0.6)[0]) == PLAN
  d = DriveWithLoad(DT)
  step(d, 0.0)
  assert step(d, -8.0, vs=VS + 8 * MPH)[0] == PLAN and not d.recover_gate.fell_out


def test_one_frame_source_flip_keeps_the_memory_and_a_long_one_clears_it():
  d = DriveWithLoad(DT)
  step(d, -4.95)
  hold(d, 1.0, -5.05)
  push = d.recover_gate.push
  step(d, -5.05, active=False)
  step(d, -5.05)
  assert d.recover_gate.push >= push > 0.0
  for _ in range(int(4 / DT)):
    step(d, -5.05, active=False)
  step(d, -5.05)
  assert not d.recover_gate.fell_out


def test_a_real_slowdown_still_brakes():
  for off in (-4.5, -5.05):
    d = DriveWithLoad(DT)
    step(d, -4.4)
    hold(d, 2.0, off)
    force, brakes = d.update(-0.8, VS + off * MPH, VS, True, PID, raw_plan_force=-0.8, plan_accel=-1.0, road_load=ROAD)
    assert brakes and force <= -0.8


def test_city_narrow_band_and_unknown_road_load_are_unchanged():
  d = DriveWithLoad(DT)
  vs = 40 * MPH
  assert d.update(PLAN, vs - 0.9, vs, True, PID, raw_plan_force=PLAN, plan_accel=0.5, road_load=ROAD)[0] == d.cap
  assert d.update(PLAN, VS - 4.5 * MPH, VS, True, PID, raw_plan_force=PLAN, plan_accel=0.5)[0] == d.cap
  vs = 56 * MPH
  assert d.update(PLAN, vs - 0.9 * MPH, vs, True, PID, raw_plan_force=PLAN, plan_accel=0.5, road_load=ROAD)[0] == d.cap


def test_planner_asks_for_the_edge_near_the_band_bottom_only():
  band = band_for(VS)
  assert edge_request(0.0, band) == edge_request(-1.9 * MPH, band) == edge_request(3.0, band) == 0.0
  assert edge_request(-3.6 * MPH, band) == EDGE_REQUEST
  # continuous with the seek where it starts, and never falling as the speed falls
  asks = [max(deadband_cruise_request(-x * MPH / 100, band), edge_request(-x * MPH / 100, band)) for x in range(0, 500)]
  assert all(0.0 <= b - a < 0.01 for a, b in zip(asks, asks[1:]))
  assert edge_request(-1.0, band_for(40 * MPH)) == edge_request(-0.9 * MPH, band_for(56 * MPH)) == 0.0
