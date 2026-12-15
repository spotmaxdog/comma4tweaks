"""BOSCH-A MPC start speed floor (bosch_a_upstream.floor_start_speed, subclassing the pinned upstream planner): hybrid Accord on the Bosch-A harness only.

Incident shape: route 7 seg 10 t646.9-648.8, the car crawling at vEgo 0.43-0.47 behind a stopped car 2.2-3.1 m away while
the MPC start speed (v_desired_filter) read 0.11-0.12. The real-MPC tests run the acados solver when it is built (the
device tree) and skip otherwise; the planner tests use the recording solver stand-in from test_bosch_a_toggles.
"""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from opendbc.car.honda.values import HondaFlags
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan
from openpilot.starpilot.longitudinal.tests.test_bosch_a_toggles import RecordingSolver, submaster
from openpilot.starpilot.longitudinal.upstream import mpc
from openpilot.starpilot.longitudinal import bosch_a_upstream as planner
from openpilot.starpilot.longitudinal.upstream.mpc import T_IDXS as T_IDXS_MPC

from openpilot.starpilot.longitudinal.upstream.planner import CONTROL_N_T_IDX


def car(fingerprint='HONDA_ACCORD', brand='honda', long=True, radar_unavailable=False,
        flags=int(HondaFlags.BOSCH | HondaFlags.HYBRID)):
  return SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long, flags=flags,
                         radarUnavailable=radar_unavailable, pcmCruise=False, longitudinalActuatorDelay=0.15,
                         vEgoStopping=0.5, vEgoStarting=0.5, stopAccel=-2.0, stoppingDecelRate=0.8,
                         steerRatio=15.38, wheelbase=2.83)


ACCORD_HYBRID = car()
OTHER_CARS = (
  car(flags=int(HondaFlags.BOSCH)),                            # gas Accord on the same harness
  car(radar_unavailable=True),                                 # hybrid Accord, vision-only (no Bosch-A harness)
  car(flags=int(HondaFlags.BOSCH | HondaFlags.HYBRID | HondaFlags.BOSCH_ALT_RADAR)),
  car(long=False),
  car('HONDA_CIVIC_BOSCH'),
  car('HONDA_CRV_HYBRID'),
  car('TOYOTA_RAV4_TSS2_2023', brand='toyota'),
)


def lead(d_rel=2.7, v_lead=0.0, present=True):
  return SimpleNamespace(present=present, dRel=d_rel, vLead=v_lead, aLeadK=0.0, aLeadTau=1.5, modelProb=0.9, radar=True)


def require_solver():
  try:
    mpc.LongitudinalMpc()
  except Exception as e:  # the native solver is only built on the device tree
    raise unittest.SkipTest(f'acados long MPC not built: {e}')


def mpc_accel(v_start, a_start, lead_one, frames=20):
  """Lead MPC aTarget with the start state held for 1 s (20 frames) so the warm-started solver settles, as on the car
  (t646.9-647.9 held about 1 s)."""
  m = mpc.LongitudinalMpc()
  radar_state = SimpleNamespace(leadOne=lead_one, leadTwo=lead(present=False))
  for _ in range(frames):
    m.set_weights(True)
    m.set_cur_state(v_start, a_start)
    m.update(radar_state)
  v = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, m.v_solution)
  a = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, m.a_solution)
  return get_accel_from_plan(v, a, CONTROL_N_T_IDX, action_t=0.2)


class TestFloorLogic(unittest.TestCase):
  def test_incident_start_speed_is_lifted(self):
    self.assertAlmostEqual(planner.floor_start_speed(0.12, 0.45, lead(2.7, 0.08)), 0.40)  # t647
    self.assertAlmostEqual(planner.floor_start_speed(0.0, 0.33, lead(2.03, 0.04)), 0.28)  # t648.45
    self.assertAlmostEqual(planner.floor_start_speed(0.12, 0.45, lead(2.7, 0.42)), 0.40)  # stopped Audi's radar noise

  def test_never_lowers_and_stays_non_negative(self):
    for v_start, v_ego in ((1.0, 0.45), (0.42, 0.45), (2.5, 2.0)):
      self.assertEqual(planner.floor_start_speed(v_start, v_ego, lead()), v_start)
    for v_start in np.linspace(0.0, 4.0, 21):
      for v_ego in np.linspace(0.0, 4.0, 41):
        for v_lead in (0.0, 0.3, 1.0):
          out = planner.floor_start_speed(float(v_start), float(v_ego), lead(2.5, v_lead))
          self.assertGreaterEqual(out, v_start)
          self.assertGreaterEqual(out, 0.0)

  def test_off_at_standstill_and_above_crawl(self):
    for v_ego in (0.0, 0.03, 0.05, 3.0, 5.0, 20.0):
      self.assertEqual(planner.floor_start_speed(0.0, v_ego, lead()), 0.0, v_ego)

  def test_off_without_a_close_stopped_lead(self):
    self.assertEqual(planner.floor_start_speed(0.12, 0.45, None), 0.12)
    self.assertEqual(planner.floor_start_speed(0.12, 0.45, lead(present=False)), 0.12)
    self.assertEqual(planner.floor_start_speed(0.12, 0.45, lead(planner.START_FLOOR_D_MAX, 0.0)), 0.12)
    # departing: 0.1 m/s faster than us, and at least 0.3 m/s
    self.assertEqual(planner.floor_start_speed(0.12, 0.45, lead(2.7, 0.55)), 0.12)
    self.assertEqual(planner.floor_start_speed(0.0, 0.1, lead(2.7, 0.3)), 0.0)
    self.assertAlmostEqual(planner.floor_start_speed(0.0, 0.1, lead(2.7, 0.29)), 0.05)


class TestGate(unittest.TestCase):
  def test_hybrid_accord_bosch_a_only(self):
    self.assertTrue(planner.start_speed_floor_enabled(ACCORD_HYBRID))
    for cp in OTHER_CARS:
      self.assertFalse(planner.start_speed_floor_enabled(cp), cp)
    self.assertFalse(planner.start_speed_floor_enabled(None))
    self.assertFalse(planner.start_speed_floor_enabled(SimpleNamespace(openpilotLongitudinalControl=True)))


def crawl_sm(frame, v_ego=0.45, d_rel=2.7, v_lead=0.0, a_lead=0.0):
  sm = submaster(frame)
  cs = sm['carState']
  cs.vEgo, cs.aEgo, cs.vCruise, cs.standstill = v_ego, 0.0, 40.0, False
  sm['modelV2'].velocity.x = [v_ego] * 33
  for one in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    one.dRel, one.vLead, one.vLeadK, one.aLeadK = d_rel, v_lead, v_lead, a_lead
  sm['radarState'].leadTwo.dRel = d_rel + 8.0
  return sm


class TestPlanner(unittest.TestCase):
  def build(self, cp):
    with patch.object(mpc, 'AcadosOcpSolverCython', RecordingSolver):
      return planner.LongitudinalPlanner(cp)

  def test_floor_reaches_mpc_start_state_only(self):
    on, off = self.build(ACCORD_HYBRID), self.build(ACCORD_HYBRID)
    self.assertTrue(on.start_speed_floor)
    off.start_speed_floor = False
    for p in (on, off):
      p.update(crawl_sm(0))  # engage frame: filter reset to vEgo
      p.v_desired_filter.x = 0.12  # the lagged start speed of t646.9-647.9
      p.update(crawl_sm(1))
    self.assertGreaterEqual(on.mpc.x0[1], 0.45 - planner.START_FLOOR_MARGIN - 1e-6)  # x0 is float32
    self.assertLess(off.mpc.x0[1], 0.2)
    self.assertLess(on.v_desired_filter.x, 0.2)  # the filter keeps its stock (lagged) state

  def test_other_cars_byte_identical(self):
    # Off the hybrid Accord the floor never runs: same trace (outputs and every solver call) as with the flag forced off.
    def trace(cp, guard):
      p = self.build(cp)
      self.assertFalse(p.start_speed_floor)
      out = []
      ctx = patch.object(planner, 'floor_start_speed', side_effect=AssertionError('floor ran')) if guard else \
        patch.object(p, 'start_speed_floor', False)
      with ctx:
        for frame in range(8):
          if frame == 1:
            p.v_desired_filter.x = 0.12
          p.update(crawl_sm(frame))
          out.append((float(p.output_a_target), bool(p.output_should_stop), float(p.v_desired_filter.x), p.mpc.x0.tolist()))
      return out, p.mpc.solver.calls
    for cp in OTHER_CARS:
      self.assertEqual(trace(cp, True), trace(cp, False), cp)


class TestRealMpc(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    require_solver()

  def test_incident_state_asks_more_braking(self):
    # t647: stopped lead at 2.7 m, last aTarget -0.19; stock start 0.12, floored 0.40 (vEgo 0.45).
    # device: stock -0.19 (logged aTarget -0.16..-0.20), floored -0.52 (RCA replay variant A -0.48..-0.54)
    base = mpc_accel(0.12, -0.19, lead(2.7, 0.0))
    floored = mpc_accel(planner.floor_start_speed(0.12, 0.45, lead(2.7, 0.0)), -0.19, lead(2.7, 0.0))
    self.assertLess(base, 0.0)
    self.assertGreater(base, -0.25)
    self.assertLess(floored, base - 0.25, (base, floored))

  def test_switch_frame_holds_braking(self):
    # t648.4-648.75: start 0.00 at vEgo 0.33, lead 2.3 m. device: stock +0.11 (the release; logged +0.02), floored -0.44
    # (RCA replay variant A -0.36)
    base = mpc_accel(0.0, -0.1, lead(2.3, 0.0))
    floored = mpc_accel(planner.floor_start_speed(0.0, 0.33, lead(2.3, 0.0)), -0.1, lead(2.3, 0.0))
    self.assertGreater(base, 0.0)
    self.assertLess(floored, -0.3, (base, floored))

  def test_planner_incident_crawl_brakes_harder(self):
    # The whole upstream planner (every Bosch-A shaper) held in the t647 state for 1 s.
    def last(enabled):
      p = planner.LongitudinalPlanner(ACCORD_HYBRID)
      p.start_speed_floor = enabled
      for frame in range(21):
        if frame == 1:
          p.v_desired_filter.x = 0.12
        p.update(crawl_sm(frame))
      return float(p.output_a_target)
    stock, floored = last(False), last(True)
    self.assertLess(floored, stock - 0.15, (stock, floored))

  def test_pull_away_not_delayed(self):
    # Crawl at 0.45 m/s with the start speed lagged at 0.12 (creep plant: commands above -0.6 do not slow the car, RCA:
    # -0.45..-0.55 held aEgo ~0), then the lead departs. The first positive aTarget with the floor must come no more
    # than 0.1 s after the stock one.
    def first_positive(enabled, d0, t_dep, a_lead):
      p = planner.LongitudinalPlanner(ACCORD_HYBRID)
      p.start_speed_floor = enabled
      v, d, v_lead = 0.45, d0, 0.0
      for frame in range(120):
        t = frame * p.dt
        a_l = a_lead if t >= t_dep else 0.0
        v_lead += a_l * p.dt
        if frame == 1:
          p.v_desired_filter.x = 0.12
        p.update(crawl_sm(frame, v_ego=v, d_rel=d, v_lead=v_lead, a_lead=a_l))
        a = float(p.output_a_target)
        if t >= t_dep and a > 0.0:
          return t
        v = v + a * p.dt if a > 0.0 else max(0.0, v + min(0.0, a + 0.6) * p.dt)
        d += (v_lead - v) * p.dt
      return None
    for d0, t_dep, a_lead in ((2.5, 0.5, 0.5), (3.0, 1.0, 1.0), (4.0, 0.5, 2.0), (4.4, 0.5, 2.0), (4.4, 1.0, 0.5),
                              (6.0, 1.0, 0.5)):
      stock, floored = first_positive(False, d0, t_dep, a_lead), first_positive(True, d0, t_dep, a_lead)
      self.assertIsNotNone(stock)
      self.assertIsNotNone(floored)
      self.assertLessEqual(floored, stock + 0.1 + 1e-9, (d0, t_dep, a_lead, stock, floored))


if __name__ == '__main__':
  unittest.main()
