"""Accord: a light stop needs the driving model to plan a stop (two false stops, 2026-12-21)."""
from dataclasses import replace
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, StopFrame, vehicle_tune

BASE = 100_000_000_000
TICK = 50_000_000
ACCORD = vehicle_tune('HONDA_ACCORD')


def frame(tick, **changes):
  # 10 m/s, a light seen, an 80 m model path
  return replace(StopFrame(BASE + tick * TICK, 10., 80., True, False, False, False, True, False,
                           False, False, 200., 30., False, 0., False, 0.), **changes)


def run(owner, ticks, tune=ACCORD, **changes):
  plan = None
  for tick in ticks:
    plan = owner.step(frame(tick, **changes), tune)
  return plan


class ModelPlanTests(unittest.TestCase):
  def test_only_the_accord_checks_the_model_plan(self):
    self.assertEqual(ACCORD.model_stop_speed_mps, 5.0)
    for other in ('OTHER', 'HYUNDAI_IONIQ_6', 'TOYOTA_CAMRY_TSS2', 'HYUNDAI_SANTA_FE_2022'):
      self.assertIsNone(vehicle_tune(other).model_stop_speed_mps)
      self.assertTrue(run(EnhancedStop(), range(20), vehicle_tune(other), model_min_speed_mps=8.).forcing)

  def test_no_stop_is_started_while_the_model_plans_to_keep_going(self):
    self.assertFalse(run(EnhancedStop(), range(40), model_min_speed_mps=7.).forcing)

  def test_a_planned_stop_commits_no_later_than_before(self):
    for slowest in (0., 4.3, 5.0, None, float('nan')):
      new, old = EnhancedStop(), EnhancedStop()
      for tick in range(20):
        sample = frame(tick, model_min_speed_mps=slowest)
        self.assertEqual(new.step(sample, ACCORD).forcing, old.step(sample, vehicle_tune('OTHER')).forcing, (slowest, tick))
      self.assertTrue(new.forcing, slowest)

  def test_it_lets_go_only_after_a_full_second_without_a_planned_stop(self):
    owner = EnhancedStop()
    self.assertTrue(run(owner, range(20), model_min_speed_mps=2.).forcing)
    self.assertTrue(run(owner, range(20, 39), model_min_speed_mps=8.).forcing)    # 0.95 s: still held
    plan = run(owner, range(39, 42), model_min_speed_mps=8.)
    self.assertFalse(plan.forcing)
    self.assertIsNone(plan.speed_ceiling_mps)
    self.assertFalse(run(owner, range(42, 80), model_min_speed_mps=8.).forcing)    # and it does not come straight back
    self.assertTrue(run(owner, range(80, 100), model_min_speed_mps=2.).forcing)    # until the model plans a stop again

  def test_a_flicker_does_not_let_go(self):
    owner = EnhancedStop()
    run(owner, range(20), model_min_speed_mps=2.)
    for tick in range(20, 120):
      plan = owner.step(frame(tick, model_min_speed_mps=2. if tick % 15 == 0 else 8.), ACCORD)
      self.assertTrue(plan.forcing, tick)

  def test_a_stop_sign_is_never_let_go_or_blocked(self):
    owner = EnhancedStop()
    self.assertTrue(run(owner, range(20), horizon_m=40., sign=True, light=False, model_min_speed_mps=8.).forcing)
    owner = EnhancedStop()
    run(owner, range(20), horizon_m=40., sign=True, model_min_speed_mps=2.)
    self.assertTrue(run(owner, range(20, 70), horizon_m=40., sign=True, model_min_speed_mps=8.).forcing)

  def test_the_models_own_should_stop_keeps_it(self):
    owner = EnhancedStop()
    run(owner, range(20), model_min_speed_mps=2.)
    self.assertTrue(run(owner, range(20, 80), model_min_speed_mps=8., model_should_stop=True).forcing)

  def test_a_car_already_held_at_a_light_is_not_released_by_this(self):
    owner = EnhancedStop()
    run(owner, range(20), model_min_speed_mps=2.)
    held = run(owner, range(20, 24), speed_mps=0., standstill=True, model_min_speed_mps=2.)
    self.assertTrue(held.should_stop)
    self.assertTrue(run(owner, range(24, 50), speed_mps=0., standstill=True, model_min_speed_mps=8., horizon_m=20.).should_stop)


if __name__ == '__main__':
  unittest.main()
