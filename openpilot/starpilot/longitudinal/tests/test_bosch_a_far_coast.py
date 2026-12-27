"""bosch_a_upstream.FarCoast: coast first for a far, slower car; every doubt gives the planner's whole request back on that frame."""
import math
from types import SimpleNamespace
import unittest

import numpy as np
from openpilot.cereal import log
from openpilot.starpilot.longitudinal import bosch_a_upstream as planner
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID, OTHER_CARS, crawl_sm
from openpilot.starpilot.longitudinal.tests.test_bosch_a_upstream import build

MPH = 0.44704
DT = 0.05
V = 86.0 * MPH * 1.025
FOLLOW = {'aggressive': 0.9 - 6.0 / V, 'standard': 1.2 - 6.0 / V, 'relaxed': 1.5 - 6.0 / V}
ASK = -1.0


def lead(d=126.0, v=V - 15 * MPH, a=0.0, present=True):
  return SimpleNamespace(present=present, dRel=d, vLead=v, vRel=v - V, aLeadK=a, radar=True)


GONE = lead(present=False)


def camera(v=V - 15 * MPH, loss=0.0, ego=V):
  one = SimpleNamespace(t=[0.0, 2.0, 4.0, 6.0, 8.0, 10.0], v=[v, v - loss / 2, v - loss, v - loss, v - loss, v - loss])
  return SimpleNamespace(leadsV3=[one, one, one], velocity=SimpleNamespace(x=[ego] * 33))


def ready():
  coast = planner.FarCoast(DT)
  for _ in range(25):
    coast.update(0.2, (GONE, GONE), camera(), V, FOLLOW['standard'], True)
  for _ in range(planner.FAR_COAST_CONFIRM - 1):  # a lead that has proven itself
    coast.update(ASK, (lead(), GONE), camera(), V, FOLLOW['standard'], True)
  return coast


def ask(coast, one=None, two=GONE, model=None, v_ego=V, follow_s=FOLLOW['standard'], allowed=True, target=ASK):
  one = one or lead()
  return coast.update(target, (one, two), model or camera(v=one.vLead), v_ego, follow_s, allowed)


class TestFarCoast(unittest.TestCase):
  def test_the_owners_example_coasts_and_then_brakes_lightly(self):
    for follow_s in FOLLOW.values():
      coast = ready()
      self.assertAlmostEqual(ask(coast, follow_s=follow_s), -0.20)
      # closer, and slower by what the coast took, where 0.5 m/s^2 is needed: a brake that is light but more than the need
      v = V - 8.5 * MPH
      near = lead(d=(follow_s + planner.FAR_COAST_GAP_MARGIN) * v + 6.0 + (V - v) ** 2 / (2 * 0.5), v=v)
      self.assertAlmostEqual(coast.need((near, GONE), camera(v=v), V, follow_s), 0.5)
      self.assertAlmostEqual(ask(coast, near, follow_s=follow_s), -0.5, delta=0.05)

  def test_the_whole_request_comes_back_on_the_same_frame(self):
    now = {
      'braking lead': dict(one=lead(a=-0.5)),
      'forecast to slow': dict(model=camera(loss=1.5)),
      'second lead brakes': dict(two=lead(a=-1.0)),
      'stopped lead': dict(one=lead(d=150.0, v=0.0)),
    }
    for_good = {
      'now only following': dict(one=lead(d=45.0, v=V - 0.5)),
      'something else brakes': dict(allowed=False),
      'no fresh model': dict(model=SimpleNamespace(leadsV3=[])),
    }
    for name, case in {**now, **for_good}.items():
      coast = ready()
      self.assertGreater(ask(coast), ASK, name)
      self.assertEqual(ask(coast, **case), ASK, name)
      self.assertEqual(ask(coast) == ASK, name in for_good, name)  # one reading does not end the coast
      for _ in range(3):
        self.assertEqual(ask(coast, **case), ASK, name)
      self.assertEqual({ask(coast) for _ in range(100)}, {ASK}, name)  # three do

  def test_a_stray_speed_reading_changes_nothing(self):
    stray = {
      'needs more': dict(one=lead(d=92.0, v=V - 19.5 * MPH)),
      'over 20 mph': dict(one=lead(d=200.0, v=V - 22 * MPH)),
      'camera sees it slower': dict(model=camera(v=V - 26 * MPH)),
      'slow lead': dict(one=lead(d=400.0, v=17.0)),
    }
    for name, case in stray.items():
      coast = ready()
      before = ask(coast)
      self.assertGreater(before, ASK, name)
      self.assertEqual([ask(coast, **case) for _ in range(2)], [before] * 2, name)
      self.assertGreater(ask(coast), ASK, name)
      coast = ready()
      ask(coast)
      self.assertEqual([ask(coast, **case) == ASK for _ in range(4)], [False, False, True, True], name)  # 0.1 s later it is believed
      self.assertEqual({ask(coast) for _ in range(100)}, {ASK}, name)

  def test_not_in_normal_following(self):
    near = planner.FAR_COAST_FAR_S * V
    for gap, closing, coasts in ((near + 5.0, 6.0, True), (near - 1.0, 6.0, False), (near - 1.0, 1.0, False), (50.0, 1.0, False)):
      coast = planner.FarCoast(DT)
      for _ in range(25):
        coast.update(0.2, (GONE, GONE), camera(), V, FOLLOW['aggressive'], True)
      for _ in range(10):
        out = ask(coast, lead(d=gap, v=V - closing), follow_s=FOLLOW['aggressive'])
      self.assertEqual(out > ASK, coasts, (gap, closing))
    coast = ready()
    self.assertGreater(ask(coast), ASK)
    self.assertGreater(ask(coast, lead(d=near - 5.0, v=V - 4.0)), ASK)  # it began far out and the car is still slower
    self.assertEqual(ask(coast, lead(d=near - 5.0, v=V - 1.5)), ASK)    # now it is following
    self.assertEqual({ask(coast, lead(d=near - 5.0, v=V - 4.0)) for _ in range(100)}, {ASK})

  def test_only_up_to_20_mph(self):
    for mph, coasts in ((10, True), (20, True), (21, False), (30, False)):
      coast = planner.FarCoast(DT)
      one, out = lead(d=250.0, v=V - mph * MPH), []
      for _ in range(25):
        coast.update(0.2, (GONE, GONE), camera(), V, FOLLOW['standard'], True)
      out = [ask(coast, one) for _ in range(20)]
      self.assertEqual(out[:4], [ASK] * 4)  # not proven yet
      self.assertEqual(out[4] > ASK, coasts, mph)
      self.assertEqual(out[-1] > ASK, coasts, mph)

  def test_a_new_lead_has_to_prove_itself(self):
    coast = ready()
    self.assertGreater(ask(coast), ASK)
    for _ in range(10):  # a dropout
      ask(coast, GONE, target=0.2, model=camera())
    self.assertGreater(ask(coast), ASK)
    for _ in range(25):
      ask(coast, GONE, target=0.2, model=camera())
    self.assertEqual([ask(coast) == ASK for _ in range(6)], [True] * 4 + [False] * 2)
    # one wrong reading first only starts the count again
    coast = ready()
    for _ in range(25):
      ask(coast, GONE, target=0.2, model=camera())
    ask(coast, lead(v=V - 40 * MPH))
    self.assertEqual([ask(coast) == ASK for _ in range(6)], [True] * 4 + [False] * 2)

  def test_short_time_to_contact(self):
    coast = ready()
    coast_need = planner.FAR_COAST_NEED
    try:
      planner.FAR_COAST_NEED = (0.35, 100.0)
      self.assertEqual(ask(coast, lead(d=79.0, v=V - 10.0)), ASK)
    finally:
      planner.FAR_COAST_NEED = coast_need

  def test_a_number_that_is_not_finite_is_as_without_it(self):
    for bad in (math.nan, math.inf, -math.inf):
      forecast = camera()
      forecast.leadsV3[0].v[2] = bad
      for case in (dict(one=lead(d=bad), model=camera()), dict(one=lead(v=bad), model=camera()), dict(one=lead(a=bad)), dict(model=camera(v=bad)),
                   dict(model=camera(ego=bad)), dict(v_ego=bad), dict(follow_s=bad), dict(model=forecast)):
        coast = ready()
        self.assertGreater(ask(coast), ASK)
        self.assertEqual(ask(coast, **case), ASK, (bad, case))
      coast = ready()
      np.testing.assert_equal(ask(coast, target=bad), bad)
      self.assertEqual(ask(coast), ASK)

  def test_never_more_brake_and_never_gas(self):
    rng = np.random.default_rng(1)
    coast = ready()
    for _ in range(5000):
      target = float(rng.uniform(-3.5, 2.0))
      one = lead(d=rng.uniform(20, 160), v=rng.uniform(0, 40), a=rng.choice([0.0, 0.0, 0.0, -1.0]), present=bool(rng.random() < .9))
      out = ask(coast, one, target=target, model=camera(v=one.vLead + rng.normal()))
      self.assertGreaterEqual(out, target)
      if out != target:
        self.assertLessEqual(out, planner.FAR_COAST_ACCEL[0])

  def test_a_jumping_camera_lead_gives_one_brake(self):
    # 0.4 s seen, 0.2 s gone, and the speed jumps by 12 mph every second
    coast, out = ready(), []
    for i in range(400):
      seen = i % 12 < 8
      one = lead(d=115.0, v=V - (12 if i % 40 < 20 else 24) * MPH, present=seen)
      out.append((seen, ask(coast, one, model=camera(v=one.vLead), target=ASK if seen else 0.3)))
    asked = [x for seen, x in out if seen]
    first = next(i for i, x in enumerate(asked) if x == ASK)
    self.assertEqual(set(asked[first:]), {ASK})  # once given back it stays: today's behaviour, no second coast
    # and a speed that jumps under the limit only deepens the light brake; it eases off slowly
    coast, out = ready(), []
    for i in range(200):
      one = lead(d=115.0, v=V - (12 if i % 20 < 10 else 17) * MPH)
      out.append(ask(coast, one))
    self.assertLessEqual(max(np.diff(out)), planner.FAR_COAST_EASE * DT + 1e-9)
    self.assertNotIn(ASK, out)

  def test_a_coast_starts_only_after_a_quiet_second(self):
    coast = planner.FarCoast(DT)
    self.assertEqual([ask(coast) for _ in range(40)], [ASK] * 40)  # engaged while already braking
    for _ in range(25):
      ask(coast, target=0.0)
    self.assertGreater(ask(coast), ASK)


def far_sm(frame, one=126.0, v_lead=V - 15 * MPH, e2e=0.0):
  sm = crawl_sm(frame, v_ego=V, d_rel=one, v_lead=v_lead)
  sm['carState'].vCruise = 160.0
  sm['modelV2'].action.desiredAcceleration = e2e
  sm['selfdriveState'].experimentalMode = True
  return sm


class TestPlanner(unittest.TestCase):
  def test_only_the_accord_hybrid(self):
    p = build(ACCORD_HYBRID, False)
    self.assertIsNotNone(p.far_coast)
    self.assertIsNotNone(p.bosch_a_long)
    for cp in OTHER_CARS:
      other = build(cp, False)
      self.assertIsNone(other.far_coast)
      if other.bosch_a_long is not None:
        self.assertNotIn('lead', vars(other.bosch_a_long))

  def lead_candidate(self, p, sm, **kwargs):
    """the lead candidate for a plan of ASK, through the planner's own hook"""
    p._frame_sm, p.a_cruise = sm, kwargs.pop('a_cruise', 0.5)
    p.bosch_a_long.camera_model = camera()
    args = dict(lead_one=lead(), lead_two=GONE, target=ASK, v_ego=V, stopping=False, standstill=False, reset_state=False, fcw=False, floor=False)
    return p.bosch_a_long.lead(**{**args, **kwargs})

  def test_what_lets_go_in_the_planner(self):
    for name, args, change in (
        ('stop', dict(stopping=True), None), ('warning', dict(fcw=True), None), ('engaging', dict(reset_state=True), None),
        ('cruise brakes', dict(a_cruise=-0.6), None), ('model brakes', {}, lambda sm: setattr(sm['modelV2'].action, 'desiredAcceleration', -0.6)),
        ('model stops', {}, lambda sm: setattr(sm['modelV2'].action, 'shouldStop', True)),
        ('forced', {}, lambda sm: setattr(sm['controlsState'], 'forceDecel', True))):
      p = build(ACCORD_HYBRID, False)
      for _ in range(25):
        self.lead_candidate(p, far_sm(1), target=0.2)
      self.assertAlmostEqual(self.lead_candidate(p, far_sm(1)), -0.20, places=2, msg=name)
      sm = far_sm(1)
      if change is not None:
        change(sm)
      self.assertLess(self.lead_candidate(p, sm, **args), -0.55, name)

  def test_not_in_traffic(self):
    p = build(ACCORD_HYBRID, False)
    for _ in range(25):
      self.lead_candidate(p, far_sm(1), target=0.2)
    self.assertAlmostEqual(self.lead_candidate(p, far_sm(1)), -0.20, places=2)
    p._traffic = True
    self.assertLess(self.lead_candidate(p, far_sm(1)), -0.55)

  def test_another_brake_is_never_softened(self):
    for e2e in (-0.25, -0.45, -0.8, -2.0):
      out = []
      for coast_on in (True, False):
        p = build(ACCORD_HYBRID, False)
        if not coast_on:
          p.far_coast.update = lambda target, *a, **k: target
        for frame in range(60):
          p.update(far_sm(frame, e2e=0.0 if frame < 40 else e2e))
        out.append(float(p.output_a_target))
      self.assertLessEqual(out[0], max(e2e, out[1]) + 1e-6)

  def test_the_following_time_it_aims_at_is_the_owners(self):
    who = log.LongitudinalPersonality
    for person, seconds, native in ((who.aggressive, 0.9, 1.25), (who.standard, 1.2, 1.45), (who.relaxed, 1.5, 1.75)):
      self.assertAlmostEqual(planner.owner_follow_s(person, 35.0) + 6.0 / 35.0, seconds)
      self.assertAlmostEqual(planner.owner_follow_s(person, 15.0), native)
    self.assertEqual(planner.owner_follow_s(99, 35.0), math.inf)
    self.assertEqual(planner.owner_follow_s(who.standard, math.nan), math.inf)


if __name__ == '__main__':
  unittest.main()
