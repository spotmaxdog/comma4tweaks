"""bosch_a_upstream: the hybrid Accord additions as a subclass of the hash-pinned upstream planner."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from opendbc.car import structs
from opendbc.car.honda.bosch_lead_hold import FollowLead
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.set_speed import ACCORD_HYBRID_SET_SPEED_FACTOR
from opendbc.car.honda.tests.test_set_speed import params
from opendbc.car.honda.values import CarControllerParams
from openpilot.starpilot.longitudinal import bosch_a_upstream, planner_selection
from openpilot.starpilot.longitudinal.upstream import mpc, planner
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID, OTHER_CARS, crawl_sm
from openpilot.starpilot.longitudinal.tests.test_bosch_a_toggles import RecordingSolver

V_SET = 40.0 / 3.6 * ACCORD_HYBRID_SET_SPEED_FACTOR  # crawl_sm's vCruise is 40 km/h, held at the vEgo that shows it


def build(cp, dead_zone):
  with patch.object(mpc, 'AcadosOcpSolverCython', RecordingSolver), \
       patch.object(bosch_a_upstream, 'cruise_deadband_enabled', lambda _cp: dead_zone):
    return bosch_a_upstream.LongitudinalPlanner(cp)


def run(p, v_ego, frames=12):
  out = []
  for frame in range(frames):
    p.update(crawl_sm(frame, v_ego=v_ego, d_rel=150.0, v_lead=30.0))
    out.append(float(p.a_cruise))
  return out


class TestDeadZoneRouting(unittest.TestCase):
  def test_dead_zone_changes_only_the_cruise_candidate_on_the_accord(self):
    stock, dwl = build(ACCORD_HYBRID, False), build(ACCORD_HYBRID, True)
    self.assertIsNone(stock.cruise_deadband)
    self.assertTrue(dwl.cruise_deadband.enabled)
    over = V_SET + 0.1  # inside the speed band above the set speed: stock asks -0.1, the dead zone nothing
    a_stock, a_dwl = run(stock, over), run(dwl, over)
    self.assertLess(a_stock[-1], -0.05)
    self.assertAlmostEqual(a_dwl[-1], 0.0, places=6)

  def test_module_function_restored_after_update(self):
    p = build(ACCORD_HYBRID, True)
    stock = planner.get_cruise_accel
    run(p, V_SET, frames=2)
    self.assertIs(planner.get_cruise_accel, stock)

  def test_other_cars_run_the_pinned_update_untouched(self):
    for cp in OTHER_CARS:
      p = build(cp, False)
      self.assertIsNone(p.cruise_deadband)
      self.assertFalse(p.start_speed_floor)
      with patch.object(mpc, 'AcadosOcpSolverCython', RecordingSolver):
        base = planner.LongitudinalPlanner(cp)
      self.assertEqual(run(p, V_SET + 0.1), run(base, V_SET + 0.1), cp)

  def test_run_selected_swaps_the_subclass_into_plannerd(self):
    plannerd = SimpleNamespace(LongitudinalPlanner=planner.LongitudinalPlanner, main=lambda: 'ran')
    params = SimpleNamespace()
    with patch.object(planner_selection, 'read_selection', lambda _p: SimpleNamespace(starpilot=False)):
      self.assertEqual(planner_selection.run_selected(params, lambda: 'starpilot', importer=lambda _: plannerd), 'ran')
    self.assertIs(plannerd.LongitudinalPlanner, bosch_a_upstream.LongitudinalPlanner)


class TestSetSpeedCorrection(unittest.TestCase):
  def settled(self, p, v_ego, ceiling=None):
    for frame in range(40):
      p.update(crawl_sm(frame, v_ego=v_ego, d_rel=150.0, v_lead=30.0), cruise_ceiling=ceiling)
    return float(p.a_cruise)

  def test_the_corrected_speed_is_held_with_and_without_the_dead_zone(self):
    raw = V_SET / ACCORD_HYBRID_SET_SPEED_FACTOR
    for dead_zone in (False, True):
      self.assertAlmostEqual(self.settled(build(ACCORD_HYBRID, dead_zone), V_SET), 0.0, places=3)
      self.assertGreater(self.settled(build(ACCORD_HYBRID, dead_zone), raw), 0.02)

  def test_the_planner_and_both_held_gases_use_the_same_speed_corrected_once(self):
    kph, seen = 112.0, {}

    def watch(name, owner, method, position):
      real = getattr(owner, method)

      def call(*args, **kwargs):
        seen.setdefault(name, []).append(kwargs['v_set'] if 'v_set' in kwargs else args[position])
        return real(*args, **kwargs)
      setattr(owner, method, call)

    p = build(ACCORD_HYBRID, True)
    watch('planner', p.cruise_deadband, 'error', None)
    for frame in range(3):
      sm = crawl_sm(frame, v_ego=31.5, d_rel=150.0, v_lead=40.0)
      sm['carState'].vCruise = kph
      p.update(sm)
    cp = params()
    lon = BoschLongitudinal(cp, CarControllerParams(cp))
    lon.set_dwl(True)
    watch('band', lon.dwl, 'update', 2)
    watch('open road', lon.dwl.throttle, 'update', 2)
    watch('lead', lon.lead_hold, 'update', 2)
    cc = structs.CarControl(longActive=True)
    cc.actuators.longControlState = 'pid'
    cc.hudControl.setSpeed = kph / 3.6  # controlsd: the number on the dash
    cs = SimpleNamespace(out=SimpleNamespace(vEgo=31.8, aEgo=0.0, gasPressed=False, brakePressed=False, standstill=False))
    lon.set_follow_lead(FollowLead(70.0, 31.8, 0.0, float('inf'), 0.0))
    for source in ('cruise', 'lead0'):
      lon.set_plan_source(source)
      for _ in range(60):
        lon.update(cc, cs, 0.0)
    self.assertEqual(set(seen), {'planner', 'band', 'open road', 'lead'})
    for name, speeds in seen.items():
      for speed in speeds:
        self.assertAlmostEqual(speed, kph / 3.6 * ACCORD_HYBRID_SET_SPEED_FACTOR, places=3, msg=name)

  def test_module_functions_restored(self):
    select = planner.select_cruise_ceiling
    self.settled(build(ACCORD_HYBRID, True), V_SET)
    self.assertIs(planner.select_cruise_ceiling, select)


if __name__ == '__main__':
  unittest.main()
