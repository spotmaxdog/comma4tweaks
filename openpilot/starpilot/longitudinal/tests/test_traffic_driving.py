"""The driving of the Traffic personality (traffic_driving.py) in the planner: following time, gap filling, who wins over it."""
import math
from types import SimpleNamespace as NS
import unittest
from unittest import mock

import numpy as np
from opendbc.car.honda import bosch_lead_hold
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.cereal import log
from openpilot.starpilot.longitudinal import traffic_driving as td, traffic_personality as tp
from openpilot.starpilot.longitudinal.tests.test_bosch_a_highway_follow import BASE, TARGET, DT, MPH, lead as follow_lead, radar, run as follow_run
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID, OTHER_CARS
from openpilot.starpilot.longitudinal.tests.test_bosch_a_upstream import build
from openpilot.starpilot.longitudinal import bosch_a_upstream as planner

NOW = 5_000_000_000
AGGRESSIVE = log.LongitudinalPersonality.aggressive


class Sub(dict):
  pass


def frame(mph=30, gap=60.0, closing=0.0, a_lead=0.0, a_model=0.0, radar=True, traffic=True, v_end=None, lead_end=None, yaw=0.0, stop=False,
          track=1, stamp=NOW, present=True, gas=False, brake=False, state='pid', v_set=130.0, personality=AGGRESSIVE):
  """the gap is the distance to the lead in m; v_end, lead_end: the model's speeds at the end of its paths"""
  v = mph * MPH
  sm = Sub()
  one = NS(present=present, dRel=gap, yRel=0.0, vRel=-closing, vLead=v - closing, vLeadK=v - closing, aLeadK=a_lead, aLeadTau=1.5, modelProb=0.9,
           radar=radar, radarTrackId=track)
  gone = NS(present=False, dRel=0.0, yRel=0.0, vRel=0.0, vLead=0.0, vLeadK=0.0, aLeadK=0.0, aLeadTau=0.0, modelProb=0.0, radar=False, radarTrackId=-1)
  t = np.array([0.0, 2.0, 4.0, 6.0, 8.0, 10.0])
  lead_v = np.linspace(v - closing, v - closing if lead_end is None else lead_end, 6)
  path = NS(prob=0.9, t=t.tolist(), x=(gap + 1.52 + (v - closing) * t).tolist(), y=[0.0] * 6, v=lead_v.tolist(), a=[0.0] * 6)
  far = NS(prob=0.0, t=t.tolist(), x=[200.0] * 6, y=[0.0] * 6, v=[30.0] * 6, a=[0.0] * 6)
  signal = tp.ON if traffic else tp.OFF
  sm.update({
    'carState': NS(vEgo=v, aEgo=0.0, vCruise=v_set, gasPressed=gas, brakePressed=brake, standstill=False, steeringAngleDeg=0.0, canValid=True,
                   canTimeout=False, leftBlinker=False, rightBlinker=False, buttonEvents=[]),
    'radarState': NS(leadOne=one, leadTwo=gone, mdMonoTime=stamp),
    'modelV2': NS(leadsV3=[path, far, far], velocity=NS(x=np.linspace(v, v if v_end is None else v_end, 33).tolist(), t=(10 * (np.arange(33) / 32) ** 2).tolist()),
                  position=NS(x=[0.0] * 33, y=[0.0] * 33, t=(10 * (np.arange(33) / 32) ** 2).tolist()), orientation=NS(z=[0.0] * 33), orientationRate=NS(z=[yaw] * 33), acceleration=NS(x=[0.0] * 33),
                  action=NS(desiredAcceleration=a_model, shouldStop=stop, desiredCurvature=0.0),
                  meta=NS(disengagePredictions=NS(gasPressProbs=[1.0] * 6), hardBrakePredicted=False, laneChangeState='off', laneChangeDirection='none'),
                  timestampEof=stamp, frameId=1),
    'controlsState': NS(longControlState=state, forceDecel=False, curvature=0.0),
    'carControl': NS(orientationNED=[0.0, 0.0, 0.0], longActive=state != 'off'),
    'vehicleParameters': NS(angleOffsetDeg=0.0, roll=0.0),
    'selfdriveState': NS(enabled=True, experimentalMode=True, personality=personality, deprecated=NS(alertSound=signal))})
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  sm.recv_time = dict.fromkeys(sm, stamp / 1e9)
  sm.valid = sm.alive = sm.seen = dict.fromkeys(sm, True)
  return sm


def fill(seconds=3.0, gap_fill=None, on=True, plan=0.0, follow=0.75, blocked=False, **kw):
  gap_fill = gap_fill or td.GapFill(DT)
  out = [gap_fill.update(frame(**kw), on, plan, follow, BASE, blocked) for _ in range(round(seconds / DT))]
  return gap_fill, [0.0 if a is None else a for a, _ in out], [share for _, share in out]


VETOES = dict(lead_brakes=dict(a_lead=-0.6), model_brakes=dict(a_model=-0.16), model_stops=dict(stop=True), camera_only=dict(radar=False), no_lead=dict(present=False),
              bad_speed=dict(closing=math.nan), bad_accel=dict(a_lead=math.nan), bad_model=dict(a_model=math.nan), red_light=dict(v_end=0.0),
              model_sees_the_lead_slow=dict(lead_end=8.0), bend=dict(yaw=0.13), gas=dict(gas=True), brake=dict(brake=True), plan_brakes=dict(plan=-0.16),
              blocked=dict(blocked=True))


class TestGapFill(unittest.TestCase):
  def test_brisk_and_with_a_bounded_jerk(self):
    for mph, most in ((20, 1.8), (45, 1.2), (70, 0.8)):
      _, out, share = fill(5.0, mph=mph, gap=100.0)
      self.assertAlmostEqual(out[-1], most, places=5)
      self.assertEqual(max(out[:18]), 0.0)  # the same lead for FILL_STEADY_S first
      self.assertLessEqual(max(np.diff(out)), td.FILL_JERK * DT + 1e-9)
      self.assertLessEqual(max(np.diff(share)), td.SHARE_RATE * DT + 1e-9)

  def test_anything_against_it_ends_it_in_the_same_frame(self):
    for name, change in VETOES.items():
      gap_fill, before, _ = fill(gap=100.0)
      self.assertGreater(before[-1], 1.0)
      _, after, share = fill(1.5, gap_fill, **{'gap': 100.0, **change})
      self.assertEqual((max(after), max(share)), (0.0, 0.0), name)

  def test_a_model_that_only_half_minds_gets_less_of_it(self):
    full, some = fill(gap=100.0)[1][-1], fill(gap=100.0, a_model=-0.1)[1][-1]
    self.assertGreater(some, 0.2)
    self.assertLess(some, 0.5 * full)

  def test_no_push_at_the_wanted_gap_nor_faster_than_it_can_undo(self):
    self.assertEqual(max(fill(gap=6 + 0.75 * 30 * MPH)[1]), 0.0)
    for mph in (20, 30, 45, 60, 75):
      for gap in range(10, 120, 5):
        for closing in np.arange(0.0, 8.0, 0.5):
          if fill(1.5, mph=mph, gap=gap, closing=closing)[1][-1] > 0.0:
            room = gap - 6 - 0.75 * mph * MPH
            self.assertLess(closing ** 2 / (2 * td.FILL_UNDO), room)
            self.assertLessEqual(closing, td.FILL_CLOSING)

  def test_another_lead_starts_over(self):
    gap_fill, _, _ = fill(gap=100.0)
    self.assertEqual(fill(DT, gap_fill, gap=100.0, track=2)[1], [0.0])

  def test_another_lead_ends_the_share_in_the_same_frame(self):
    for on in (True, False):
      with mock.patch.object(bosch_lead_hold, 'CLOSE_UP', True):
        gap_fill, _, share = fill(on=on, mph=65, gap=100.0)
        self.assertEqual(share[-1], 1.0)
        self.assertEqual(max(fill(0.9, gap_fill, on=on, mph=65, gap=100.0, track=2)[2]), 0.0, on)

  def test_at_the_wanted_gap_the_share_ends_in_the_same_frame_in_traffic(self):
    gap_fill, _, share = fill(mph=65, gap=100.0)
    self.assertEqual(share[-1], 1.0)
    self.assertEqual(fill(DT, gap_fill, mph=65, gap=6 + 0.75 * 65 * MPH - 1.0)[2], [0.0])

  def test_the_share_fades_with_the_models_request(self):
    with mock.patch.object(bosch_lead_hold, 'CLOSE_UP', True):
      share = [fill(on=False, mph=65, gap=100.0, a_model=a)[2][-1] for a in (0.0, -0.05, -0.12, -0.149, -0.151)]
    self.assertEqual((share[0], share[-1]), (1.0, 0.0))
    self.assertEqual(share, sorted(share, reverse=True))
    self.assertTrue(0.1 < share[2] < 0.3 and share[3] < 0.01, share)

  def test_calm_leaves_the_model_its_request_except_in_traffic(self):
    with mock.patch.object(bosch_lead_hold, 'CLOSE_UP', False):
      self.assertEqual(max(fill(on=False, mph=65, gap=100.0)[2]), 0.0)
      self.assertEqual(fill(on=True, mph=65, gap=100.0)[2][-1], 1.0)

  def test_switched_off_it_ramps_away(self):
    gap_fill, before, _ = fill(gap=100.0)
    _, out, share = fill(2.0, gap_fill, on=False, gap=100.0)
    self.assertGreaterEqual(min(np.diff([before[-1], *out])), -td.FILL_JERK * DT - 1e-9)
    self.assertEqual((out[-1], share[-1]), (0.0, 0.0))

  def test_never_from_a_crawl(self):
    self.assertEqual(max(fill(mph=4)[1]), 0.0)


class TestFollowTime(unittest.TestCase):
  def settle(self, mph, low):
    follow = planner.HighwayFollow(DT)
    v = mph * MPH
    for _ in range(round(20 / DT)):
      out = follow.update(radar(follow_lead(v=v)), v, BASE, planner.follow_target(AGGRESSIVE, v), True, low)
    return follow, BASE if out is None else out

  def test_closer_at_low_speed_the_same_on_the_highway(self):
    for mph in (25, 30, 35):
      self.assertAlmostEqual(self.settle(mph, td.LOW_FOLLOW_S)[1], 0.75)
      self.assertAlmostEqual(self.settle(mph, None)[1], BASE)
    for mph in (65, 70, 85):
      self.assertAlmostEqual(self.settle(mph, td.LOW_FOLLOW_S)[1], self.settle(mph, None)[1])
    for mph in range(35, 66):
      self.assertGreaterEqual(self.settle(mph, td.LOW_FOLLOW_S)[1], 0.68)
    self.assertAlmostEqual(self.settle(5, td.LOW_FOLLOW_S)[1], BASE)  # it stops where it always did

  def test_given_back_when_the_lead_brakes_or_is_unsure(self):
    v = 30 * MPH
    for one in (follow_lead(v=v, a=-1.0), follow_lead(v=v - 2.0), follow_lead(v=v, radar=False), follow_lead(v=math.nan)):
      follow = self.settle(30, td.LOW_FOLLOW_S)[0]
      out = [follow.update(radar(one), v, BASE, 1.0, True, td.LOW_FOLLOW_S) for _ in range(12)]
      self.assertGreater(out[0], 0.75)
      self.assertIsNone(out[-1])

  def test_switched_off_it_comes_back_slowly(self):
    follow, v = self.settle(30, td.LOW_FOLLOW_S)[0], 30 * MPH
    out = follow_run(follow, 6.0, radar(follow_lead(v=v)), v, target=TARGET)
    self.assertLessEqual(max(np.diff([0.75, *out])), td.FADE * DT + 1e-9)
    self.assertAlmostEqual(out[-1], BASE)


class TestKeepGap(unittest.TestCase):
  def test_light_and_only_when_short_and_not_opening(self):
    want = 6 + 0.75 * 45 * MPH
    self.assertEqual(td.keep_gap(frame(45, want), 0.75), math.inf)
    self.assertEqual(td.keep_gap(frame(45, want - 3, closing=-1.0), 0.75), math.inf)
    self.assertEqual(td.keep_gap(frame(45, math.nan), 0.75), math.inf)
    self.assertEqual(td.keep_gap(frame(45, want, present=False), 0.75), math.inf)
    self.assertAlmostEqual(td.keep_gap(frame(45, want - 3), 0.75), -0.16)
    self.assertAlmostEqual(td.keep_gap(frame(45, 5.0, closing=5.0), 0.75), -td.SHORT_MOST)


class TestPlanner(unittest.TestCase):
  """The real planner around the recording solver stand-in: its lead plan is 0, so what is above that comes from here."""
  def drive(self, cp=ACCORD_HYBRID, seconds=4.0, p=None, **kw):
    p = p or build(cp, False)
    out = []
    for i in range(round(seconds / DT)):
      p.update(frame(**{'gap': 90.0, 'state': 'off' if i == 0 and p.gap_fill is not None and not p.gap_fill.steady_s else 'pid', **kw}), now_ns=NOW)
      out.append(float(p.output_a_target))
    return p, out

  def test_fills_the_gap_past_a_mild_model(self):
    on, off = (self.drive(traffic=x, a_model=0.05)[1] for x in (True, False))
    self.assertGreater(on[-1], 1.0)
    self.assertLessEqual(max(off[2:]), 0.06)
    self.assertLessEqual(max(on), ACCEL_MAX)

  def test_the_set_speed_still_wins(self):
    p, _ = self.drive(seconds=2.0, a_model=2.0, v_set=27 * 1.609)
    for _ in range(80):
      self.drive(p=p, seconds=DT, a_model=2.0, v_set=27 * 1.609)
      self.assertLessEqual(p.output_a_target, max(p.a_cruise, 0.0) + 1e-6)
    self.assertLess(p.output_a_target, 0.5 * p.gap_fill.accel)

  def test_the_model_and_a_braking_lead_win_at_once(self):
    for change in (dict(a_model=-0.5), dict(a_model=-0.16), dict(a_lead=-1.5), dict(radar=False)):
      p, out = self.drive()
      self.assertGreater(out[-1], 1.0)
      after = self.drive(p=p, seconds=DT, **change)[1][0]
      self.assertLess(after, 0.05, change)

  def test_an_old_signal_is_aggressive(self):
    p = build(ACCORD_HYBRID, False)
    p.update(frame(), now_ns=NOW)
    self.assertTrue(p._traffic)
    p.update(frame(), now_ns=NOW + tp.STALE_NS + 1)
    self.assertFalse(p._traffic)
    p.update(frame(personality=log.LongitudinalPersonality.relaxed), now_ns=NOW)
    self.assertFalse(p._traffic)

  @mock.patch.object(bosch_lead_hold, 'CLOSE_UP', True)
  def test_the_gap_wins_over_a_mild_model_with_every_personality(self):
    for personality in (0, 1, 2):
      for mph, wins in ((65, True), (30, False)):
        kw = dict(traffic=False, personality=personality, mph=mph, gap=90.0)
        self.assertEqual(self.drive(a_model=-0.1, **kw)[1][-1] > -0.02, wins, (personality, mph))
        for real in (-0.16, -0.5, -2.0):
          p, _ = self.drive(a_model=-0.1, **kw)
          self.assertLessEqual(self.drive(p=p, seconds=DT, a_model=real, **kw)[1][0], -0.09)
          self.assertEqual(p._fill_share, 0.0)

  @mock.patch.object(bosch_lead_hold, 'CLOSE_UP', True)
  def test_aggressive_is_what_it_was_in_town(self):
    def trace(p):
      return [self.drive(p=p, seconds=2.0, traffic=False, a_model=a, gap=g)[1] for a, g in ((0.05, 90.0), (0.6, 40.0), (-0.4, 25.0))]
    plain = build(ACCORD_HYBRID, False)
    lead_, gate = type(plain.bosch_a_long).lead, type(plain.follow_gate).update
    plain.bosch_a_long.lead = lambda **kw: lead_(plain.bosch_a_long, **kw)
    plain.follow_gate.update = lambda sm, **kw: gate(plain.follow_gate, sm, **kw)
    self.assertEqual(trace(build(ACCORD_HYBRID, False)), trace(plain))

  def test_other_cars_have_none_of_it(self):
    for cp in OTHER_CARS:
      p = build(cp, False)
      self.assertIsNone(p.gap_fill)
      self.assertFalse(p._traffic)


if __name__ == '__main__':
  unittest.main()
