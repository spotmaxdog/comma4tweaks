"""Hard-braking radar lead (human_following.HardLeadPaths) and the MPC start state while braking (bosch_a_upstream): pure python
plus the upstream planner with the recording solver from test_bosch_a_toggles. No road evidence.

Shapes from owner route 00000038--ffd311547d (2026-12-22): seg 232 t33-34, 11.7 m/s behind a lead braking at -3 at 18 m."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from openpilot.starpilot.longitudinal import bosch_a_upstream, follow_distance, human_following as hf
from openpilot.starpilot.longitudinal.honda_bosch_a_long import NEWBORN_LEAD_FRAMES, NewbornLeadHold
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID, crawl_sm
from openpilot.starpilot.longitudinal.tests.test_bosch_a_toggles import BOSCH_A, NOT_BOSCH_A, RADAR_OFF, RecordingSolver
from openpilot.starpilot.longitudinal.upstream import mpc, planner

V_EGO = 11.7
NONE = SimpleNamespace(present=False, radar=False, radarTrackId=-1, dRel=0.0, vRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=0.3, modelProb=0.0)
MODEL_PATH = np.column_stack((18.0 + 8.5 * mpc.T_IDXS, 9.0 - 0.1 * mpc.T_IDXS))  # the camera expects the lead to ease off


def lead(a=-2.0, v=9.0, d=18.0, track=49, radar=True):
  return SimpleNamespace(present=True, radar=radar, radarTrackId=track, dRel=d, vRel=v - V_EGO, vLead=v, aLeadK=a, aLeadTau=0.3, modelProb=0.99)


def radar_state(one, two=NONE):
  return SimpleNamespace(leadOne=one, leadTwo=two)


def raw_path(one):
  return mpc.LongitudinalMpc.extrapolate_lead(one.dRel, one.vLead, one.aLeadK, one.aLeadTau)


def paths_for(seen=NEWBORN_LEAD_FRAMES + 1, track=49):
  """HardLeadPaths that has followed a gentle lead long enough for its track not to be newborn."""
  p = hf.HardLeadPaths(raw_path, NewbornLeadHold())
  for _ in range(seen):
    p.frame(radar_state(lead(a=-0.2, v=V_EGO, track=track)), 0.0, V_EGO)
  return p


def ask(p, *leads):
  rs = radar_state(*leads)
  p.frame(rs, 0.0, V_EGO)
  with patch.object(hf, 'upstream_lead_paths', lambda *_: tuple(MODEL_PATH.copy() if x.present else None for x in (rs.leadOne, rs.leadTwo))):
    return p.upstream_lead_paths(None, rs, V_EGO)


class TestHardLeadPaths(unittest.TestCase):
  def test_a_hard_braking_lead_gets_the_nearer_and_slower_of_both_forecasts(self):
    one = lead()
    path, other = ask(paths_for(), one, NONE)
    np.testing.assert_allclose(path, np.minimum(MODEL_PATH, raw_path(one)))
    self.assertLess(path[-1, 0], MODEL_PATH[-1, 0] - 10.0)
    self.assertIsNone(other)

  def test_never_farther_or_faster_than_the_model_path(self):
    rng = np.random.default_rng(1)
    for _ in range(200):
      one = lead(a=float(rng.uniform(-3, 1)), v=float(rng.uniform(0, 20)), d=float(rng.uniform(3, 80)))
      path = ask(paths_for(), one, NONE)[0]
      self.assertTrue(np.all(path <= MODEL_PATH + 1e-9))

  def test_an_ordinary_lead_keeps_the_model_path_exactly(self):
    for one in (lead(a=-1.4), lead(a=-3.0, v=V_EGO - 0.4), lead(a=-3.0, v=V_EGO + 2.0), lead(a=-3.0, radar=False, track=-1)):
      np.testing.assert_array_equal(ask(paths_for(), one, NONE)[0], MODEL_PATH)

  def test_a_missing_model_path_stays_missing(self):
    # None = the MPC's own aLeadK extrapolation, as before
    p = paths_for()
    p.frame(radar_state(lead()), 0.0, V_EGO)
    self.assertEqual(p.upstream_lead_paths(None, radar_state(lead()), V_EGO), (None, None))

  def test_noise_around_the_threshold_does_not_chatter(self):
    p = paths_for()
    on = [ask(p, lead(a=a), NONE) and p.weights.get(49, 0.0) for a in (-1.6, -1.4, -1.6, -1.2, -1.45, -1.05)]
    self.assertEqual(on, [1.0] * 6)

  def test_it_fades_out_and_never_steps_back(self):
    p = paths_for()
    ask(p, lead(), NONE)
    last = []
    for _ in range(hf.HARD_LEAD_FADE_FRAMES + 2):
      last.append(float(ask(p, lead(a=0.0), NONE)[0][-1, 0]))
    self.assertTrue(np.all(np.diff(last) >= -1e-9))
    self.assertEqual(last[-1], MODEL_PATH[-1, 0])
    self.assertLess(max(np.diff(last)), 4.0)

  def test_a_newborn_track_must_be_confirmed_by_its_own_range(self):
    # the aLeadK of a new track is still converging: held at -1.0 for 2 s unless the range really closes that way
    p = hf.HardLeadPaths(raw_path, NewbornLeadHold())
    for _ in range(NEWBORN_LEAD_FRAMES - 1):
      np.testing.assert_array_equal(ask(p, lead(a=-3.0, v=9.0, d=30.0), NONE)[0], MODEL_PATH)
    p = hf.HardLeadPaths(raw_path, NewbornLeadHold())
    for i in range(NEWBORN_LEAD_FRAMES - 1):
      t = 0.05 * i
      ask(p, lead(a=-3.0, v=9.0, d=30.0 - 1.5 * t * t), NONE)
    self.assertEqual(p.weights, {49: 1.0})

  def test_state_follows_the_track_between_lead_one_and_two(self):
    p = paths_for()
    ask(p, lead(), NONE)
    two = ask(p, lead(a=0.0, track=50), lead(a=-1.2))[1]  # -1.2 alone would not start it
    self.assertLess(two[-1, 0], MODEL_PATH[-1, 0] - 1.0)
    ask(p, lead(a=0.0, track=50), NONE)
    self.assertEqual(p.weights, {})


class TestBrakingStartSpeed(unittest.TestCase):
  def update(self, b, v_start=10.0, a=-1.5, v_ego=10.5, one=None):
    return b.update(v_start, a, v_ego, radar_state(lead(v=6.0) if one is None else one))

  def test_lifts_to_the_real_speed_over_half_a_second(self):
    b = bosch_a_upstream.BrakingStartSpeed(0.05)
    out = [self.update(b) for _ in range(15)]
    self.assertAlmostEqual(out[0], 10.05)
    self.assertAlmostEqual(out[-1], 10.5)
    self.assertLessEqual(max(np.diff(out)), 0.0501)

  def test_never_lowers_the_start_speed(self):
    b = bosch_a_upstream.BrakingStartSpeed(0.05)
    self.assertEqual([self.update(b, v_start=11.0) for _ in range(12)], [11.0] * 12)

  def test_only_while_braking_for_a_closing_radar_lead(self):
    for kw in (dict(a=-0.2), dict(a=0.5), dict(one=lead(v=10.2)), dict(one=lead(v=6.0, radar=False)), dict(one=NONE)):
      b = bosch_a_upstream.BrakingStartSpeed(0.05)
      self.assertEqual([self.update(b, **kw) for _ in range(12)], [10.0] * 12, kw)

  def test_a_far_lead_closing_slowly_stays_a_coast(self):
    # seg 131 t54.9: 37.4 m/s, lead 34.2 m/s at 86 m, not braking: the lift alone turned the coast into a -0.5 brake touch
    far = SimpleNamespace(**{**lead().__dict__, 'dRel': 86.0, 'vLead': 34.2, 'vRel': -3.2, 'aLeadK': 0.0})
    b = bosch_a_upstream.BrakingStartSpeed(0.05)
    self.assertEqual([b.update(37.0, -0.4, 37.4, radar_state(far)) for _ in range(12)], [37.0] * 12)
    # the same lead braking, or close, is urgent; it then stays so through noise
    for change, noise in (({'aLeadK': -1.2}, {'aLeadK': -0.7}), ({'dRel': 30.0}, {'dRel': 40.0})):
      b = bosch_a_upstream.BrakingStartSpeed(0.05)
      for i in range(20):
        far_now = SimpleNamespace(**{**far.__dict__, **(noise if i % 2 else change)})
        out = b.update(37.0, -0.4, 37.4, radar_state(far_now))
      self.assertAlmostEqual(out, 37.4)

  def test_lets_go_gradually(self):
    b = bosch_a_upstream.BrakingStartSpeed(0.05)
    for _ in range(12):
      self.update(b)
    out = [self.update(b, one=NONE) for _ in range(12)]
    self.assertGreaterEqual(min(np.diff(out)), -0.0501)
    self.assertEqual(out[-1], 10.0)


class TestStoppedLeadShift(unittest.TestCase):
  def test_gone_at_once_behind_a_hard_braking_lead_and_back_slowly(self):
    s = bosch_a_upstream.StoppedLeadShift(follow_distance.STOPPED_LEAD_SHIFT_M, 0.05)
    self.assertAlmostEqual(s.update(radar_state(lead(a=0.0))), 0.6)
    self.assertAlmostEqual(s.update(radar_state(lead(a=-1.25))), 0.3)
    self.assertEqual(s.update(radar_state(lead(a=-1.5))), 0.0)
    self.assertEqual(s.update(radar_state(lead(a=0.0), lead(a=-2.0))), 0.0)  # either lead
    back = [s.update(radar_state(lead(a=0.0))) for _ in range(41)]
    self.assertAlmostEqual(back[0], 0.015)
    self.assertAlmostEqual(back[-1], 0.6)

  def test_no_lead_leaves_the_full_shift(self):
    s = bosch_a_upstream.StoppedLeadShift(0.6, 0.05)
    self.assertEqual(s.update(radar_state(NONE)), 0.6)


class TestPlanner(unittest.TestCase):
  def build(self, cp, cls=bosch_a_upstream.LongitudinalPlanner):
    with patch.object(mpc, 'AcadosOcpSolverCython', RecordingSolver):
      return cls(cp)

  def test_gate_is_any_bosch_a_honda_with_the_radar(self):
    for cp in (BOSCH_A, ACCORD_HYBRID):
      p = self.build(cp)
      self.assertIsNotNone(p.hard_lead_paths)
      self.assertIs(p.bosch_a_human[0], p.hard_lead_paths)
      self.assertIsNotNone(p.braking_start_speed)
      self.assertIsNotNone(p.stopped_lead_shift)
    for cp in (RADAR_OFF, *NOT_BOSCH_A):
      p = self.build(cp)
      self.assertIsNone(p.hard_lead_paths, cp)
      self.assertIsNone(p.braking_start_speed, cp)
      self.assertIsNone(p.stopped_lead_shift, cp)

  def trace(self, p, frames=70, **kw):
    out = []
    for frame in range(frames):
      p.update(crawl_sm(frame, **kw))
      out.append((float(p.output_a_target), p.mpc.x0.tolist(), p.mpc.params[:, 2].tolist()))
    return out, p.mpc.solver.calls

  def test_other_cars_run_the_pinned_update_untouched(self):
    for cp in (RADAR_OFF, *NOT_BOSCH_A):
      kw = dict(v_ego=12.0, d_rel=20.0, v_lead=8.0, a_lead=-3.0)
      self.assertEqual(self.trace(self.build(cp), 8, **kw), self.trace(self.build(cp, planner.LongitudinalPlanner), 8, **kw), cp)

  def test_a_hard_braking_lead_moves_the_mpc_obstacle_closer_and_a_gentle_one_does_not(self):
    # 60 gentle frames so the track is not newborn, then the lead brakes
    def last(p, a_lead):
      self.trace(p, 60, v_ego=12.0, d_rel=30.0, v_lead=11.0, a_lead=-0.2)
      for frame in range(60, 63):
        sm = crawl_sm(frame, v_ego=12.0, d_rel=30.0, v_lead=11.0, a_lead=a_lead)
        for one, model_lead in zip((sm['radarState'].leadOne, sm['radarState'].leadTwo), sm['modelV2'].leadsV3, strict=False):
          model_lead.x = [one.dRel + 1.52 + 11.0 * t for t in model_lead.t]
          model_lead.v = [11.0] * len(model_lead.t)
        with patch.object(hf, 'upstream_lead_paths', lambda *_: (raw_path(lead(a=0.0, v=11.0, d=30.0)),) * 2):
          p.update(sm)
      return p.mpc.params[:, 2]
    new, old = self.build(ACCORD_HYBRID), self.build(ACCORD_HYBRID)
    old.bosch_a_human = (hf, *old.bosch_a_human[1:])
    self.assertLess(last(new, -3.0)[-1], last(old, -3.0)[-1] - 20.0)
    new, old = self.build(ACCORD_HYBRID), self.build(ACCORD_HYBRID)
    old.bosch_a_human = (hf, *old.bosch_a_human[1:])
    np.testing.assert_array_equal(last(new, -1.0), last(old, -1.0))

  def test_only_the_mpc_copy_of_the_speed_is_lifted(self):
    p = self.build(ACCORD_HYBRID)
    p.update(crawl_sm(0, v_ego=12.0, d_rel=20.0, v_lead=8.0))
    for frame in range(1, 12):
      p.v_desired_filter.x = 11.0
      p.output_a_target = -1.5
      p.update(crawl_sm(frame, v_ego=12.0, d_rel=20.0, v_lead=8.0))
    self.assertAlmostEqual(float(p.mpc.x0[1]), 12.0, places=5)
    self.assertLess(p.v_desired_filter.x, 11.2)


if __name__ == '__main__':
  unittest.main()
