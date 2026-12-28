"""chosen_gap.gap_m, the controller's copy of the planner's following distance, and how card hands it on."""
import math
from types import SimpleNamespace as NS
import unittest

import numpy as np
from openpilot.starpilot.car.honda import drive_with_load_caller as caller
from openpilot.starpilot.longitudinal import bosch_a_upstream as planner, traffic_driving as td, traffic_personality as tp
from openpilot.starpilot.longitudinal.chosen_gap import SPEED, gap_m
from openpilot.starpilot.longitudinal.upstream import planner as upstream

NOW = 10**10


def planner_gap(personality, traffic, v):
  """the settled HighwayFollow and the MPC's standing distance"""
  follow, base = planner.HighwayFollow(0.05), upstream.get_T_FOLLOW(personality)
  one = NS(present=True, dRel=1.5 * v + 6, vLead=v, aLeadK=0.0, radar=True)
  out = None
  for _ in range(400):
    out = follow.update(NS(leadOne=one, leadTwo=NS(present=False)), v, base, planner.follow_target(personality, v), True, td.LOW_FOLLOW_S if traffic else None)
  return upstream.STOP_DISTANCE + v * (base if out is None else out) if hasattr(upstream, 'STOP_DISTANCE') else 6.0 + v * (base if out is None else out)


def state(personality=0, traffic=False, valid=True, age=0):
  class Sub(dict):
    pass
  sm = Sub(selfdriveState=NS(personality=personality, deprecated=NS(alertSound=tp.ON if traffic else tp.OFF)))
  sm.valid, sm.logMonoTime = {'selfdriveState': valid}, {'selfdriveState': NOW - age}
  return sm


class TestChosenGap(unittest.TestCase):
  def test_the_planners_own_numbers(self):
    for personality, traffic in ((0, False), (1, False), (2, False), (0, True)):
      for v in (*np.arange(10.0, 40.0, 0.5), *SPEED):
        self.assertAlmostEqual(gap_m(personality, traffic, float(v)), planner_gap(personality, traffic, float(v)), delta=0.1, msg=(personality, traffic, v))

  def test_the_owners_times_on_the_highway(self):
    for personality, seconds in ((0, 0.9), (1, 1.2), (2, 1.5)):
      self.assertAlmostEqual(gap_m(personality, False, 31.0) / 31.0, seconds, places=6)
    self.assertAlmostEqual(gap_m(0, True, 31.0) / 31.0, 0.9, places=6)

  def test_unknown_is_none(self):
    self.assertIsNone(gap_m(3, False, 30.0))
    self.assertIsNone(gap_m(0, False, math.nan))

  def test_card_only_believes_a_fresh_valid_state(self):
    self.assertEqual(caller.chosen(state(1), 31.0, NOW), (gap_m(1, False, 31.0), False))
    self.assertEqual(caller.chosen(state(0, traffic=True), 20.0, NOW), (gap_m(0, True, 20.0), True))
    for sm in (state(valid=False), state(age=10**9), state(personality=7), {}):
      self.assertEqual(caller.chosen(sm, 31.0, NOW), (None, False))


if __name__ == '__main__':
  unittest.main()
