"""bosch_a_upstream.HighwayFollow (0.9, 1.2 and 1.5 s behind a lead on the highway) and the Set Speed Assist bend limit."""
import math
from types import SimpleNamespace
import unittest

import numpy as np
from openpilot.cereal import log
from openpilot.starpilot.longitudinal import bosch_a_upstream as planner
from openpilot.starpilot.longitudinal.set_speed_assist.controller import FADE_LAT_BP
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID, OTHER_CARS, crawl_sm
from openpilot.starpilot.longitudinal.tests.test_bosch_a_upstream import build

MPH = 0.44704
DT = 0.05
BASE, TARGET = 1.25, 0.7
TIMES = ((1.25, 0.7), (1.45, 1.0), (1.75, 1.3))  # 0.9, 1.2 and 1.5 s without the MPC's 6 m


def lead(v=31.0, a=0.0, present=True, radar=True):
  return SimpleNamespace(present=present, dRel=45.0, vLead=v, aLeadK=a, radar=radar)


def radar(one=None, two=None):
  return SimpleNamespace(leadOne=one or lead(), leadTwo=two or lead(present=False))


def run(follow, seconds, leads=None, v_ego=31.0, base=BASE, eligible=True, target=TARGET):
  out = [follow.update(leads or radar(), v_ego, base, target, eligible) for _ in range(round(seconds / DT))]
  return [base if x is None else x for x in out]


def settled():
  follow = planner.HighwayFollow(DT)
  run(follow, 20)
  return follow


class TestHighwayFollow(unittest.TestCase):
  def test_shortens_slowly_to_the_target(self):
    out = run(planner.HighwayFollow(DT), 20)
    self.assertEqual(out[:38], [BASE] * 38)
    self.assertAlmostEqual(out[-1], TARGET)
    self.assertLessEqual(max(np.abs(np.diff(out))), planner.HIGHWAY_FOLLOW_SHORTEN * DT + 1e-9)
    self.assertGreaterEqual(min(out), TARGET - 1e-9)

  def test_the_distance_hardly_shrinks_with_speed(self):
    for base, target in TIMES:
      gaps = []
      for mph in np.arange(20, 91, 1.0):
        follow = planner.HighwayFollow(DT)
        run(follow, 14, base=base, target=target)
        gaps.append(run(follow, DT, v_ego=mph * MPH, base=base, target=target)[-1] * mph * MPH)
      self.assertGreater(np.min(np.array(gaps) - np.maximum.accumulate(gaps)), -2.0)  # m, from 52 to 65 mph with 0.9 s
    self.assertEqual(run(settled(), DT, v_ego=35 * MPH)[-1], BASE)

  def test_a_braking_or_closed_on_lead_gets_the_full_time_back(self):
    for leads in (radar(lead(a=-1.0)), radar(lead(v=28.0)), radar(two=lead(a=-1.0)), radar(two=lead(v=28.0))):
      out = run(settled(), 0.6, leads)
      self.assertLess(BASE - out[0], BASE - TARGET)
      self.assertAlmostEqual(out[-1], BASE)
      self.assertAlmostEqual(run(planner.HighwayFollow(DT), 20, leads)[-1], BASE)

  def test_unsure_means_the_full_time(self):
    for leads in (radar(lead(radar=False)), radar(lead(present=False)), radar(lead(v=math.nan)), radar(lead(a=math.nan)),
                  radar(two=lead(radar=False))):
      self.assertAlmostEqual(run(settled(), 0.6, leads)[-1], BASE)
    self.assertEqual(run(settled(), DT, v_ego=math.nan)[-1], BASE)
    self.assertEqual(run(settled(), DT, eligible=False)[-1], BASE)

  def test_radar_noise_behind_a_steady_car_keeps_the_time(self):
    self.assertAlmostEqual(min(run(settled(), 1.0, radar(lead(a=-0.9)))), TARGET)
    self.assertAlmostEqual(max(run(settled(), 1.0, radar(lead(a=-0.9)))), TARGET)

  def test_flicker_never_shortens(self):
    follow = planner.HighwayFollow(DT)
    for i in range(1200):
      out = follow.update(radar(lead(a=-1.0 if i % 30 == 0 else 0.0)), 31.0, BASE, TARGET, True)
      self.assertIsNone(out)

  def test_never_longer_than_the_personality_nor_under_the_target(self):
    rng = np.random.default_rng(3)
    follow = planner.HighwayFollow(DT)
    for _ in range(4000):
      out = follow.update(radar(lead(v=rng.uniform(29, 33), a=rng.uniform(-.7, .5))), float(rng.uniform(15, 36)), BASE, TARGET, bool(rng.random() > .001))
      if out is not None:
        self.assertGreaterEqual(out, TARGET - 1e-9)
        self.assertLess(out, BASE)


class TestPlanner(unittest.TestCase):
  def follow_times(self, cp, personality, seconds=20, lane_change=None, long_active=True):
    p, seen = build(cp, False), []
    solve = p.mpc.run

    def record():
      seen.append(float(p.mpc.params[0, 4]))
      return solve()
    p.mpc.run = record
    for frame in range(round(seconds / DT)):
      sm = crawl_sm(frame, v_ego=31.0, d_rel=45.0, v_lead=31.0)
      sm['selfdriveState'].personality = personality
      sm['carControl'].longActive = long_active
      if lane_change is not None:
        p.lane_change_gap.step = lambda *a, **k: lane_change
      p.update(sm)
    return seen

  def test_each_personality_on_this_car_only(self):
    who = log.LongitudinalPersonality
    self.assertAlmostEqual(self.follow_times(ACCORD_HYBRID, who.aggressive)[-1], 0.9 - 6 / 31, places=5)  # 0.9 s with the MPC's own 6 m
    self.assertAlmostEqual(self.follow_times(ACCORD_HYBRID, who.standard)[-1], 1.2 - 6 / 31, places=5)
    self.assertAlmostEqual(self.follow_times(ACCORD_HYBRID, who.relaxed)[-1], 1.5 - 6 / 31, places=5)
    self.assertAlmostEqual(self.follow_times(ACCORD_HYBRID, who.aggressive, long_active=False)[-1], 1.25, places=5)
    for cp in OTHER_CARS:
      if not planner.long_tuning_active(cp):
        self.assertAlmostEqual(self.follow_times(cp, who.aggressive, 5)[-1], 1.25, places=5)

  def test_a_lane_change_keeps_its_shorter_time(self):
    who = log.LongitudinalPersonality.aggressive
    self.assertAlmostEqual(self.follow_times(ACCORD_HYBRID, who, lane_change=0.55)[-1], 0.55, places=5)
    self.assertAlmostEqual(self.follow_times(ACCORD_HYBRID, who, lane_change=1.2)[-1], 0.9 - 6 / 31, places=5)


class TestBendLimit(unittest.TestCase):
  def test_wider_only_on_these_cars(self):
    self.assertEqual(build(ACCORD_HYBRID, False).set_speed_assist.fade_lat_bp, planner.SET_SPEED_BEND_LAT)
    for cp in OTHER_CARS:
      want = planner.SET_SPEED_BEND_LAT if planner.long_tuning_active(cp) else FADE_LAT_BP
      self.assertEqual(build(cp, False).set_speed_assist.fade_lat_bp, want)


if __name__ == '__main__':
  unittest.main()
