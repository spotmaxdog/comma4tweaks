"""Where an Accord light stop ends (EnhancedStop with the OP planner's candidate), closed loop. The line is where the model's path ends."""
from dataclasses import replace

import pytest

from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, StopFrame, vehicle_tune
from openpilot.starpilot.longitudinal.upstream import force_stop_port as port

DT, ACCORD = .05, vehicle_tune('HONDA_ACCORD')


def stop(line, v=15., tune=ACCORD, offset=0):
  owner, x, a, hardest = EnhancedStop(), 0., 0., 0.
  for k in range(1200):
    h = max(line(x) - x, 0.)
    plan = owner.step(replace(StopFrame(100_000_000_000 + k * 50_000_000, v, h, h < v * 7, h < 1. and v < .5, False, v == 0., True, False,
                                        False, False, 200., 0., False, 0., False, 0.), model_min_speed_mps=0.), tune, offset)
    asked = port.candidate(plan, plan.tracked_distance_m + offset * .3048 - tune.handoff_m, speed=v, prev_accel=a, dt=DT)
    a = min(asked or 0., -.6 if plan.should_stop else 0.)
    hardest = min(hardest, a)
    v = max(0., v + a * DT)
    x += v * DT
    if v == 0.:
      break
  return x, hardest


def test_it_stops_close_to_the_line_and_gently():
  x, hardest = stop(lambda x: 100.)
  assert 94. < x < 98. and hardest > -1.6


def test_one_short_reading_does_not_move_the_stop():
  dip = lambda x: 90. if 65. < x < 70. else 100.
  assert stop(dip)[0] == pytest.approx(stop(lambda x: 100.)[0], abs=2.0)
  before = replace(ACCORD, light_range_tau_s=None)         # the shortest reading, as other cars still have it
  assert stop(dip, tune=before)[0] < stop(lambda x: 100., tune=before)[0] - 4.
  assert vehicle_tune('OTHER').light_range_tau_s is None and vehicle_tune('OTHER').handoff_m == 6.


def test_a_stop_point_that_runs_away_is_followed_only_a_little():
  assert stop(lambda x: 100. + max(0., x - 40.) * .5)[0] < 103.


def test_a_nearer_line_is_followed():
  assert stop(lambda x: 100. if x < 30. else 85.)[0] < 85.


def test_a_sign_stop_keeps_the_shortest_reading():
  owner = EnhancedStop()
  for k in range(40):
    owner.step(replace(StopFrame(100_000_000_000 + k * 50_000_000, 8., 40. if k < 20 else 30. if k < 25 else 40., True, False, False, False,
                                 True, False, False, False, 200., 0., False, 0., False, 0.), sign=True, model_min_speed_mps=0.), ACCORD, 0)
  assert owner.sign_seen and owner.distance <= 30.
