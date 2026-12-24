"""Static tests for bosch_a_stop_gap (stop hold + no gas inside the stop gap). Not road evidence."""
import random
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from openpilot.starpilot.longitudinal import bosch_a_stop_gap as sg

BOSCH_A = SimpleNamespace(brand="honda", carFingerprint="HONDA_CIVIC_BOSCH", openpilotLongitudinalControl=True,
                          radarUnavailable=False)
NO_RADAR = SimpleNamespace(brand="honda", carFingerprint="HONDA_CIVIC_BOSCH", openpilotLongitudinalControl=True,
                           radarUnavailable=True)
NONE = SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0)


def lead(d, v, radar=True, trk=None):
  out = SimpleNamespace(present=True, radar=radar, dRel=d, vLead=v)
  if trk is not None:
    out.radarTrackId = trk
  return out


def step(gap, l1, target, should_stop, v_ego, standstill=False, l2=NONE, reset_state=False):
  return gap.step(lead_one=l1, lead_two=l2, target=target, should_stop=should_stop, v_ego=v_ego, standstill=standstill,
                  reset_state=reset_state)


def depart(gap, d0, v=1.0, target=0.5, n=40, trk=None, v_ego=0.0, standstill=True):
  """The held lead drives off at v m/s, the gap opening v * DT_MDL a tick. A radar hold now releases on the low-passed lead speed and
  range (bosch_a_stop_gap RELEASE_FILTER_*), not on one frame, so a release takes tens of ticks, not one. Returns the outputs."""
  return [step(gap, lead(d0 + v * sg.DT_MDL * (i + 1), v, trk=trk), target, False, v_ego, standstill=standstill) for i in range(n)]


class TestStopHold(unittest.TestCase):
  def test_route46_flicker_keeps_the_stop(self):
    # 46 15:37.92: stopped 4.11 m behind the stopped Audi, the model's shouldStop drops for two frames
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(4.11, 0.2), -0.4, True, 0.0, standstill=True), (-0.4, True))
    for target in (-0.10, -0.06):
      out, stop = step(gap, lead(4.11, 0.42), target, False, 0.0, standstill=True)
      self.assertTrue(stop)
      self.assertLessEqual(out, sg.NO_GAS_ACCEL)

  def test_lead_pulling_off_releases(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(4.5, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertTrue(gap.holding)
    outs = depart(gap, 4.5, v=1.0, target=0.4)
    self.assertEqual(outs[0], (sg.NO_GAS_ACCEL, True))  # one frame of a departing lead does not release
    self.assertEqual(outs[-1], (0.4, False))
    self.assertLess(outs.index((0.4, False)) * sg.DT_MDL, 1.0)  # released inside a second
    self.assertFalse(gap.holding)

  def test_one_raw_frame_at_release_speed_does_not_release(self):
    # route 26 206-245 s: a stopped car read vLead >= 0.6 for 1-12 frames at a time (sd 0.42 m/s); the old raw rule released on each
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(4.5, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertEqual(step(gap, lead(4.8, 0.82), 0.4, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    self.assertTrue(gap.holding)

  def test_lost_lead_and_disengage_release(self):
    for kwargs in ({'l1': NONE}, {'l1': lead(4.5, 0.0), 'reset_state': True}, {'l1': lead(4.5, 0.0, radar=False)}):
      gap = sg.BoschAStopGap(BOSCH_A)
      step(gap, lead(4.5, 0.0), -0.3, True, 0.0, standstill=True)
      self.assertEqual(step(gap, target=0.3, should_stop=False, v_ego=0.0, standstill=True, **kwargs), (0.3, False))

  def test_no_hold_behind_a_far_or_moving_lead(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(sg.HOLD_D_M + 0.1, 0.0), 0.2, False, 0.0, standstill=True), (0.2, False))
    self.assertEqual(step(gap, lead(4.0, 1.0), 0.2, False, 0.0, standstill=True), (0.2, False))
    self.assertFalse(gap.holding)

  def test_not_a_bosch_a_car_with_radar(self):
    gap = sg.BoschAStopGap(NO_RADAR)
    self.assertEqual(step(gap, lead(4.0, 0.0), 0.2, False, 0.0, standstill=True), (0.2, False))


class TestCameraLeadHold(unittest.TestCase):
  """000001db 16:50: Anchor-Only publishes the close, stopped van without radar; the car crept from 3.7 to 1.9 m."""
  @staticmethod
  def camera(d, v, prob=1.0):
    return SimpleNamespace(present=True, radar=False, dRel=d, vLead=v, modelProb=prob, radarTrackId=-1)

  def test_creep_behind_a_stopped_camera_lead_is_held_through_flicker(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, self.camera(3.7, 0.06), -0.54, False, 0.49), (-0.54, True))
    for v_ego, should_stop in ((0.40, False), (0.31, False), (0.29, True), (0.35, False)):
      self.assertEqual(step(gap, self.camera(3.5, 0.08), -0.2, should_stop, v_ego), (sg.NO_GAS_ACCEL, True))

  def test_departing_camera_lead_releases(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, self.camera(4.0, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertTrue(gap.holding)
    self.assertEqual(step(gap, self.camera(4.2, 0.7), 0.4, False, 0.0, standstill=True), (0.4, False))

  def test_gap_growth_releases_a_slow_camera_departure(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, self.camera(4.0, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertFalse(step(gap, self.camera(4.45, 0.35), 0.3, False, 0.0, standstill=True)[1])

  def test_unsure_far_or_moving_camera_lead_does_nothing(self):
    for l1 in (self.camera(3.7, 0.0, prob=0.8), self.camera(8.5, 0.0), self.camera(3.7, 1.2)):
      gap = sg.BoschAStopGap(BOSCH_A)
      self.assertEqual(step(gap, l1, 0.2, False, 0.0, standstill=True), (0.2, False))
      self.assertFalse(gap.holding)

  def test_camera_hold_never_ends_the_radar_hold_early(self):
    # 000001db 8702: a camera range below the radar's opened the shared gap-growth release first
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, self.camera(4.9, 0.0), -0.3, True, 0.0, standstill=True)
    step(gap, lead(5.29, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertEqual(step(gap, lead(5.48, 0.31), 0.32, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_never_less_stopping_than_the_radar_only_hold(self):
    rng = random.Random(1)
    full, base = sg.BoschAStopGap(BOSCH_A), sg.BoschAStopGap(BOSCH_A)
    base.creep_gap = None
    d = 5.0
    for _ in range(20000):
      d = min(max(d + rng.uniform(-0.3, 0.3), 1.0), 10.0)
      v, v_ego, radar = rng.choice((0.0, 0.2, 0.35, 0.7, 1.2)), rng.choice((0.0, 0.0, 0.2, 0.45, 0.9)), rng.random() < 0.5
      l1 = SimpleNamespace(present=rng.random() < 0.95, radar=radar, dRel=d, vLead=v, modelProb=1.0, radarTrackId=7 if radar else -1)
      args = (l1, rng.uniform(-0.6, 0.6), rng.random() < 0.3, v_ego)
      (a, stop), (a_base, stop_base) = step(full, *args, standstill=v_ego == 0.0), step(base, *args, standstill=v_ego == 0.0)
      self.assertLessEqual(a, a_base)
      self.assertTrue(stop or not stop_base)

  def test_no_early_hold_at_speed_or_with_room(self):
    for l1, v_ego in ((self.camera(3.7, 0.0), 0.6), (self.camera(6.5, 0.0), 0.45), (self.camera(3.7, 0.4), 0.45)):
      gap = sg.BoschAStopGap(BOSCH_A)
      self.assertFalse(step(gap, l1, -0.5, False, v_ego)[1])


class TestCrawlCap(unittest.TestCase):
  def test_route46_crawl_gets_no_gas(self):
    # 46 15:52.06: 0.68 m/s, 3.67 m behind the Audi rolling at 0.69, target +0.12
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(3.67, 0.69), 0.12, False, 0.68), (sg.NO_GAS_ACCEL, False))

  def test_harder_brake_passes(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(3.0, 0.2), -1.0, False, 1.0), (-1.0, False))

  def test_lead_pulling_away_gets_gas(self):
    # 46 15:54.30: 0.39 m/s, the Audi at 0.95 and the gap growing
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(2.98, 0.95), 0.11, False, 0.39), (0.11, False))

  def test_outside_the_gap_or_faster_untouched(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(sg.CRAWL_D_M + 0.1, 0.5), 0.3, False, 1.0), (0.3, False))
    self.assertEqual(step(gap, lead(4.7, 1.0), 0.3, False, 1.0), (0.3, False))  # matched speed past CRAWL_CLOSE_D_M
    self.assertEqual(step(gap, lead(sg.CRAWL_D_M - 0.3, 0.7), 0.3, False, 1.0), (sg.NO_GAS_ACCEL, False))  # closing
    self.assertEqual(step(gap, lead(5.0, 2.0), 0.3, False, sg.CRAWL_V_MAX), (0.3, False))

  def test_closest_radar_lead_is_used(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(20.0, 5.0), 0.3, False, 1.0, l2=lead(3.5, 0.5)), (sg.NO_GAS_ACCEL, False))


class TestConstants(unittest.TestCase):
  def test_no_gas_is_under_the_bosch_gas_floor(self):
    from opendbc.car.honda.values import CarControllerParams
    self.assertLess(sg.NO_GAS_ACCEL, CarControllerParams.BOSCH_GAS_LOOKUP_BP[0])

  def test_release_speed_matches_breakaway(self):
    from openpilot.starpilot.longitudinal.lead_takeoff import BREAKAWAY_MIN_LEAD_SPEED
    self.assertEqual(sg.RELEASE_LEAD_V, BREAKAWAY_MIN_LEAD_SPEED)


class TestGapGrowthRelease(unittest.TestCase):
  def test_gap_opening_releases_before_the_lead_reaches_release_speed_and_stays_released(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    self.assertEqual(step(gap, lead(4.7, 0.0), 0.5, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    # route 7c 16:58.5: the lead creeps off at 0.45 m/s, still under RELEASE_LEAD_V; the low-passed gap opens 0.4 m after about 1.5 s
    outs = depart(gap, 4.7, v=0.45, n=60)
    self.assertEqual(outs[0], (sg.NO_GAS_ACCEL, True))
    self.assertEqual(outs[-1], (0.5, False))
    self.assertLess(outs.index((0.5, False)) * sg.DT_MDL, 2.5)
    self.assertFalse(gap.holding)
    # still standstill and still under RELEASE_LEAD_V: the latch keeps it from re-holding next tick
    self.assertEqual(step(gap, lead(5.8, 0.5), 0.5, False, 0.0, standstill=True), (0.5, False))
    self.assertEqual(step(gap, lead(5.9, 0.7), 0.5, False, 0.1, standstill=False), (0.5, False))

  def test_close_release_is_not_capped_by_the_crawl_gap(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(2.98, 0.0), 0.5, False, 0.0, standstill=True)  # route 46 15:46.9 launch, hold_d 2.98
    self.assertEqual(depart(gap, 2.98, v=0.54, n=50)[-1], (0.5, False))

  def test_route46_stopped_audi_doppler_does_not_release(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    for d in (4.10, 4.12, 4.16, 4.14):  # 15:37.9: vLead 0.29-0.32 on a stopped car, gap opens 0.06 m
      self.assertEqual(step(gap, lead(d, 0.32), 0.5, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_gap_growth_with_a_too_slow_lead_or_a_closing_gap_holds_again(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(4.0, 0.0), 0.5, False, 0.0, standstill=True)
    # a gap that opens with the lead under RELEASE_GROWTH_LEAD_V holds
    for _ in range(40):
      self.assertEqual(step(gap, lead(4.5, 0.2), 0.5, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    self.assertEqual(depart(gap, 4.5, v=0.4, n=60)[-1], (0.5, False))
    # the lead stops again inside the opened gap: once its low-passed speed is under RELEASE_GROWTH_LEAD_V the latch clears and the stop is held
    outs = [step(gap, lead(4.3, 0.0), 0.5, False, 0.0, standstill=True) for _ in range(30)]
    self.assertEqual(outs[-1], (sg.NO_GAS_ACCEL, True))
    self.assertTrue(gap.holding)


ACCORD = SimpleNamespace(brand="honda", carFingerprint="HONDA_ACCORD", openpilotLongitudinalControl=True,
                         radarUnavailable=False, flags=4 | 2048)  # BOSCH | HYBRID
ACCORD_NO_RADAR = SimpleNamespace(brand="honda", carFingerprint="HONDA_ACCORD", openpilotLongitudinalControl=True,
                                  radarUnavailable=True, flags=4 | 2048)
CIVIC = SimpleNamespace(brand="honda", carFingerprint="HONDA_CIVIC_BOSCH", openpilotLongitudinalControl=True,
                        radarUnavailable=False, flags=4)
TOYOTA = SimpleNamespace(brand="toyota", carFingerprint="TOYOTA_RAV4", openpilotLongitudinalControl=True,
                         radarUnavailable=False, flags=0)
TICKS_PER_S = round(1.0 / sg.DT_MDL)


# Under CAMERA_LEAD_PROB: these classes see the Accord's radar-confirmed vision hold alone. The TestConfident* classes below run the same
# sequences with a camera lead sure enough for the creep instance as well.
VISION_PROB = 0.8


def vision(d, v, prob=None):
  return SimpleNamespace(present=True, radar=False, dRel=d, vLead=v, modelProb=VISION_PROB if prob is None else prob)


def route7_event1(gap):
  """Route 7 seg 10, 645.9-648.9: radar lead to 646.21 (4.30 m), then vision only to the stop (d 2.96 -> 1.85).
  Returns the (target, should_stop) outputs from the stop on; the model's shouldStop flickers off at 648.96."""
  for _ in range(6):
    step(gap, lead(4.3, 0.0), -0.3, False, 0.45)
  n = round(2.37 * TICKS_PER_S)
  for i in range(n):  # 646.21 -> 648.58: crawl at 0.45 m/s on vision only
    d = 2.96 - (2.96 - 1.85) * i / n
    step(gap, vision(d, 0.0), -0.2, False, 0.45)
  outs = [step(gap, vision(1.85, 0.0), -0.3, True, 0.29)]  # 648.58: v under 0.3
  for target in (0.02, 0.1, 0.2):  # 648.78-648.96: the lead MPC ramps toward gas, stop flag off
    outs.append(step(gap, vision(1.8, 0.05), target, False, 0.1))
  for _ in range(40):
    outs.append(step(gap, vision(1.8, 0.1), 0.2, False, 0.0, standstill=True))
  return outs


class TestVisionHold(unittest.TestCase):
  def test_gates(self):
    self.assertTrue(sg.vision_hold_supported(ACCORD))
    self.assertTrue(sg.BoschAStopGap(ACCORD).vision_enabled)
    for cp in (CIVIC, BOSCH_A, NO_RADAR, ACCORD_NO_RADAR, TOYOTA, None):
      self.assertFalse(sg.BoschAStopGap(cp).vision_enabled)

  def test_route7_event1_holds_after_radar_dropout(self):
    gap = sg.BoschAStopGap(ACCORD)
    for out, stop in route7_event1(gap):
      self.assertTrue(stop)
      self.assertLessEqual(out, sg.NO_GAS_ACCEL)
    self.assertTrue(gap.holding)

  def test_route7_event2_holds(self):
    # 744.41 radar=False (vision d 3.96); 745.07 v under 0.3 at vision d 3.03, 0.66 s later
    gap = sg.BoschAStopGap(ACCORD)
    step(gap, lead(4.17, 0.0), -0.4, False, 0.5)
    for _ in range(round(0.66 * TICKS_PER_S)):
      step(gap, vision(3.5, 0.0), -0.4, False, 0.45)
    self.assertEqual(step(gap, vision(3.03, 0.0), -0.3, True, 0.25), (-0.3, True))
    self.assertEqual(step(gap, vision(3.03, 0.0), 0.1, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_radar_hold_survives_radar_dropout(self):
    gap = sg.BoschAStopGap(ACCORD)
    step(gap, lead(4.3, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertTrue(gap.holding)
    for _ in range(200):  # a long red light on vision only: the confirmation window gates the start only
      self.assertEqual(step(gap, vision(3.1, 0.1), 0.2, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_other_cars_unchanged(self):
    # the same incident sequence: on every other car the output equals the old code (= no stop gap after the dropout)
    for cp in (CIVIC, BOSCH_A, ACCORD_NO_RADAR, TOYOTA):
      gap = sg.BoschAStopGap(cp)
      outs = route7_event1(gap)
      self.assertEqual(outs[0], (-0.3, True))
      self.assertEqual(outs[1:], [(0.02, False), (0.1, False), (0.2, False)] + [(0.2, False)] * 40)
      self.assertFalse(gap.holding)

  def test_no_phantom_hold_without_radar_confirmation(self):
    gap = sg.BoschAStopGap(ACCORD)  # vision-only approach, radar never saw it
    for _ in range(20):
      self.assertEqual(step(gap, vision(3.0, 0.0), 0.1, False, 0.0, standstill=True), (0.1, False))
    gap = sg.BoschAStopGap(ACCORD)  # radar lead under HOLD_D_M seen, but longer ago than VISION_CONFIRM_S
    step(gap, lead(5.0, 0.0), -0.3, False, 1.0)
    for _ in range(round(sg.VISION_CONFIRM_S * TICKS_PER_S) + 1):
      step(gap, vision(3.0, 0.0), -0.3, False, 0.5)
    self.assertEqual(step(gap, vision(3.0, 0.0), 0.1, False, 0.0, standstill=True), (0.1, False))
    gap = sg.BoschAStopGap(ACCORD)  # radar lead only far away
    step(gap, lead(sg.HOLD_D_M + 2.0, 0.0), -0.3, False, 1.0)
    self.assertEqual(step(gap, vision(3.0, 0.0), 0.1, False, 0.0, standstill=True), (0.1, False))

  def test_low_prob_far_or_moving_vision_lead_does_not_hold(self):
    for vl in (vision(3.0, 0.0, prob=sg.VISION_MIN_PROB), vision(sg.HOLD_D_M + 0.1, 0.0), vision(3.0, sg.RELEASE_LEAD_V)):
      gap = sg.BoschAStopGap(ACCORD)
      step(gap, lead(4.3, 1.0), -0.3, False, 0.45)
      self.assertEqual(step(gap, vl, 0.1, False, 0.0, standstill=True), (0.1, False))
      self.assertFalse(gap.holding)

  def test_vision_lead_lost_releases(self):
    gap = sg.BoschAStopGap(ACCORD)
    route7_event1(gap)
    self.assertEqual(step(gap, NONE, 0.3, False, 0.0, standstill=True), (0.3, False))
    self.assertEqual(step(gap, vision(1.8, 0.0, prob=0.3), 0.3, False, 0.0, standstill=True), (0.3, False))

  def test_radar_return_mid_hold_rebases(self):
    # vision reads about 1 m under radar: the radar coming back must not read as the gap opening, nor block its release
    gap = sg.BoschAStopGap(ACCORD)
    route7_event1(gap)
    self.assertEqual(step(gap, lead(3.1, 0.35), 0.2, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    outs = depart(gap, 3.1, v=0.4, target=0.2, n=60)  # radar gap growth, low-passed
    self.assertEqual(outs[0], (sg.NO_GAS_ACCEL, True))
    self.assertEqual(outs[-1], (0.2, False))


class TestVisionHoldRelease(unittest.TestCase):
  """Pull-away latency: the vision hold never releases later than the radar hold on the same departing lead."""

  def release_tick(self, gap, mk, seq):
    for i, (d, v) in enumerate(seq):
      _, stop = step(gap, mk(d, v), 0.5, False, 0.0, standstill=True)
      if not stop:
        return i
    return None

  def held(self, cp, mk, d0):
    gap = sg.BoschAStopGap(cp)
    step(gap, lead(d0 + 1.2, 0.0), -0.3, False, 0.4)  # the radar saw it on the approach
    step(gap, mk(d0, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertTrue(gap.holding)
    return gap

  def test_departure_releases_no_later_than_radar(self):
    # lead accelerating off at 1 m/s^2 from 3.0 m, and the 7c 16:58.5 creep-off (under RELEASE_LEAD_V, gap opening)
    launch = [(3.0 + 0.5 * (0.05 * i) ** 2, 1.0 * 0.05 * i) for i in range(40)]
    creep = [(3.0 + 0.02 * i, 0.4) for i in range(40)]
    for seq in (launch, creep):
      radar_t = self.release_tick(self.held(ACCORD, lead, 3.0), lead, seq)
      vision_t = self.release_tick(self.held(ACCORD, vision, 3.0), vision, seq)
      self.assertIsNotNone(radar_t)
      self.assertIsNotNone(vision_t)
      self.assertLessEqual(vision_t, radar_t)

  def test_noisy_vision_vlead_does_not_release_late(self):
    # vision vLead under-reads the departing lead by 0.1 and jitters: vLead >= 0.6 alone releases (no RELEASE_DV wait)
    gap = self.held(ACCORD, vision, 2.5)
    seq = [(2.5, 0.0), (2.5, 0.3), (2.52, 0.65), (2.55, 0.5), (2.6, 0.45), (2.7, 0.55)]
    self.assertEqual(self.release_tick(gap, vision, seq), 2)
    # after the release the jitter back under RELEASE_LEAD_V must not re-hold the launch
    for d, v in seq[3:]:
      self.assertEqual(step(gap, vision(d, v), 0.5, False, 0.0, standstill=True), (0.5, False))

  def test_gap_growth_release_does_not_rehold_on_vision_noise(self):
    gap = self.held(ACCORD, vision, 2.0)
    self.assertEqual(step(gap, vision(2.45, 0.35), 0.5, False, 0.0, standstill=True), (0.5, False))
    # vision dRel snaps back (0.3-0.55 m of crawl noise on route 7 seg 10) with the lead still slow
    for d, v in ((2.1, 0.35), (2.0, 0.2), (2.3, 0.4)):
      self.assertEqual(step(gap, vision(d, v), 0.5, False, 0.0, standstill=True), (0.5, False))

  def test_radar_release_then_radar_dropout_does_not_rehold(self):
    # the Bosch-A radar drops a launching lead at about 3 m; the vision vLead lags under RELEASE_LEAD_V at launch
    gap = sg.BoschAStopGap(ACCORD)  # pulling_away release
    step(gap, lead(3.5, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertTrue(gap.holding)
    self.assertEqual(depart(gap, 3.5, v=0.7, n=40)[-1], (0.5, False))
    for i in range(10):
      self.assertEqual(step(gap, vision(3.65 + 0.02 * i, 0.4), 0.5, False, 0.0, standstill=True), (0.5, False))
    gap = sg.BoschAStopGap(ACCORD)  # gap-growth release
    step(gap, lead(3.5, 0.0), -0.3, True, 0.0, standstill=True)
    self.assertEqual(depart(gap, 3.5, v=0.4, n=60)[-1], (0.5, False))
    for i in range(10):
      self.assertEqual(step(gap, vision(3.0 + 0.02 * i, 0.2), 0.5, False, 0.0, standstill=True), (0.5, False))
    self.assertFalse(gap.holding)

  def test_radar_last_seen_departing_does_not_confirm(self):
    gap = sg.BoschAStopGap(ACCORD)  # creeping at 0.2 behind a lead pulling off at 0.9 when the radar drops it
    step(gap, lead(3.4, 0.9), 0.3, False, 0.2)
    self.assertEqual(step(gap, vision(3.3, 0.3), 0.3, False, 0.0, standstill=True), (0.3, False))
    self.assertFalse(gap.holding)

  def test_far_stationary_radar_lead_two_does_not_carry_a_vision_hold(self):
    gap = sg.BoschAStopGap(ACCORD)
    route7_event1(gap)
    # red light: the near vision lead stays put, a parked car 30 m out on radar: still held
    for _ in range(10):
      self.assertEqual(step(gap, vision(1.8, 0.1), 0.2, False, 0.0, standstill=True, l2=lead(30.0, 0.0)),
                       (sg.NO_GAS_ACCEL, True))
    # green: the near lead departs at 0.8 m/s, released on the first tick
    for i in range(10):
      self.assertEqual(step(gap, vision(1.8 + 0.5 * i, 0.8), 0.2, False, 0.0, standstill=True, l2=lead(30.0, 0.0)),
                       (0.2, False))
    # creep-off under RELEASE_LEAD_V: released by gap growth on the vision baseline, not held on the far object
    gap = sg.BoschAStopGap(ACCORD)
    route7_event1(gap)
    outs = [step(gap, vision(1.8 + 0.25 * i, 0.4), 0.2, False, 0.0, standstill=True, l2=lead(30.0, 0.0))
            for i in range(10)]
    self.assertEqual(outs[2:], [(0.2, False)] * 8)  # 0.5 m open by the 3rd tick (0.1 s)

  def test_nearer_other_radar_object_drops_the_vision_hold(self):
    gap = sg.BoschAStopGap(ACCORD)
    route7_event1(gap)
    # a radar object 5.5 m out (3.7 m past the vision lead) departing at 0.8: not the held lead, the hold drops and the
    # radar logic runs as before (no hold on a departing lead)
    self.assertEqual(step(gap, vision(2.3, 0.8), 0.2, False, 0.0, standstill=True, l2=lead(5.5, 0.8)), (0.2, False))
    self.assertFalse(gap.holding)

  def test_other_cars_unchanged_with_far_radar_lead_two(self):
    for cp in (CIVIC, BOSCH_A, ACCORD_NO_RADAR, TOYOTA):
      gap = sg.BoschAStopGap(cp)
      route7_event1(gap)
      for i in range(10):
        self.assertEqual(step(gap, vision(1.8 + 0.5 * i, 0.8), 0.2, False, 0.0, standstill=True,
                              l2=lead(30.0, 0.0)), (0.2, False))


class ConfidentCamera(unittest.TestCase):
  def setUp(self):
    patcher = patch.dict(globals(), VISION_PROB=1.0)
    patcher.start()
    self.addCleanup(patcher.stop)


class TestConfidentVisionHoldRelease(ConfidentCamera, TestVisionHoldRelease):
  """Every launch rule above also holds with both holds armed: the creep instance must not re-hold or cut the gas."""


class TestConfidentVisionHold(ConfidentCamera):
  test_route7_event1_holds_after_radar_dropout = TestVisionHold.test_route7_event1_holds_after_radar_dropout
  test_route7_event2_holds = TestVisionHold.test_route7_event2_holds
  test_radar_hold_survives_radar_dropout = TestVisionHold.test_radar_hold_survives_radar_dropout
  test_radar_return_mid_hold_rebases = TestVisionHold.test_radar_return_mid_hold_rebases

  def test_route7_is_held_on_every_bosch_a_car(self):
    for cp in (CIVIC, BOSCH_A, ACCORD):
      for out, stop in route7_event1(sg.BoschAStopGap(cp)):
        self.assertTrue(stop)
        self.assertLessEqual(out, sg.NO_GAS_ACCEL)
    for cp in (ACCORD_NO_RADAR, TOYOTA):
      self.assertFalse(route7_event1(sg.BoschAStopGap(cp))[-1][1])

  def test_accord_holds_a_sure_camera_lead_the_radar_never_saw(self):
    gap = sg.BoschAStopGap(ACCORD)
    self.assertEqual(step(gap, vision(3.0, 0.0), 0.1, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    for _ in range(400):  # longer than VISION_CONFIRM_S and RELAUNCH_GUARD_S
      self.assertEqual(step(gap, vision(3.05, 0.1), 0.3, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    self.assertEqual(step(gap, vision(3.4, 0.7), 0.3, False, 0.0, standstill=True), (0.3, False))

  def test_far_parked_radar_car_does_not_carry_a_camera_hold(self):
    for cp in (ACCORD, CIVIC):
      gap = sg.BoschAStopGap(cp)
      step(gap, vision(3.0, 0.0), 0.1, False, 0.0, standstill=True, l2=lead(30.0, 0.0))
      self.assertTrue(gap.holding)
      for i in range(10):
        self.assertEqual(step(gap, vision(3.2 + 0.1 * i, 0.9), 0.3, False, 0.0, standstill=True, l2=lead(30.0, 0.0)), (0.3, False))
        self.assertFalse(gap.holding)

  def test_a_lead_that_stops_again_is_held_after_the_guard(self):
    gap = sg.BoschAStopGap(ACCORD)
    step(gap, vision(3.0, 0.0), 0.1, False, 0.0, standstill=True)
    step(gap, vision(3.3, 0.9), 0.3, False, 0.0, standstill=True)
    outs = [step(gap, vision(3.6, 0.0), 0.3, False, 0.0, standstill=True) for _ in range(round(sg.RELAUNCH_GUARD_S * TICKS_PER_S) + 3)]
    self.assertEqual(outs[0], (0.3, False))
    self.assertEqual(outs[-1], (sg.NO_GAS_ACCEL, True))
    # the radar seeing it stopped does not wait
    gap = sg.BoschAStopGap(ACCORD)
    step(gap, lead(4.0, 0.9, trk=5), 0.3, False, 0.2)
    step(gap, lead(4.0, 0.0, trk=5), 0.3, False, 0.0, standstill=True)
    self.assertTrue(gap.holding)

  def test_closing_on_a_camera_lead_gets_no_gas_even_right_after_a_departure(self):
    gap = sg.BoschAStopGap(ACCORD)
    step(gap, lead(3.4, 0.9), 0.3, False, 0.2)
    self.assertEqual(step(gap, vision(3.3, 0.3), 0.3, False, 0.4), (0.3, False))
    self.assertEqual(step(gap, vision(3.3, 0.3), 0.3, False, 0.9), (sg.NO_GAS_ACCEL, False))


def launch(gap, d0, v=1.0, trk=None, target=0.8):
  """Drive the held lead off at v m/s until the hold drops; returns the lead's range at that frame."""
  for i in range(1, 81):
    d = d0 + v * sg.DT_MDL * i
    if not step(gap, lead(d, v, trk=trk), target, False, 0.0, standstill=True)[1]:
      return d
  raise AssertionError('the hold never released')


class TestRelaunchGuard(unittest.TestCase):
  """Route 000000f6--f374eb69f9 29:07-29:11, radarState leadOne at 10 Hz (d, vLead, radar) and vEgo. Radar track 15
  drives off, the radar drops it (camera lead), then tracks 53 and 2 come up reading slow. Recorded when HOLD_D_M was 8.0
  (the guard does not depend on it; the 7-8 m tracks of the log must still be inside the hold zone), so the class runs at 8.0."""

  def setUp(self):
    patcher = patch.object(sg, 'HOLD_D_M', 8.0)
    patcher.start()
    self.addCleanup(patcher.stop)

  F6 = [(5.9, 0.0, True, 0.0), (6.0, 0.1, True, 0.0), (6.1, 0.3, True, 0.0), (6.2, 0.4, True, 0.0), (6.4, 0.8, True, 0.0),
        (6.5, 1.0, True, 0.0), (6.7, 1.7, True, 0.0), (6.9, 1.8, True, 0.0), (7.1, 1.9, True, 0.0), (7.5, 1.9, True, 0.0),
        (6.2, 2.3, False, 0.0), (6.7, 2.4, False, 0.0), (6.8, 2.4, False, 0.0), (7.1, 2.6, False, 0.0),
        (7.8, 0.1, True, 0.0), (7.6, 0.2, True, 0.0), (7.7, 0.3, True, 0.4), (7.9, 0.6, True, 0.5),
        (8.9, 3.6, False, 0.6), (9.3, 3.9, False, 0.7), (10.1, 3.9, False, 0.7), (10.6, 4.0, False, 0.7),
        (11.0, 0.9, True, 0.7), (12.2, 1.0, True, 0.6), (12.2, 1.1, True, 0.5), (12.4, 1.1, True, 0.4)]

  def run_f6(self, gap):
    out = []
    for n, (d, v, radar, v_ego) in enumerate(self.F6):
      for _ in range(2):  # the planner runs at 20 Hz
        trk = (15 if n < 10 else 53 if n < 18 else 2) if radar else -1
        out.append(step(gap, lead(d, v, radar=radar, trk=trk), 0.8, False, v_ego, standstill=v_ego < 0.1))
    return out

  def test_f6_new_track_after_the_departure_does_not_hold_again(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    for _ in range(20):
      self.assertEqual(step(gap, lead(5.9, 0.0, trk=15), 0.8, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    out = self.run_f6(gap)
    self.assertEqual(out[:6], [(sg.NO_GAS_ACCEL, True)] * 6)  # held until the low-passed gap has opened 0.4 m
    first = out.index((0.8, False))
    self.assertLessEqual(first, 12)  # 0.6 s after the departure shows (the raw rule: 0.4 s)
    self.assertEqual(out[first:], [(0.8, False)] * (len(out) - first))
    self.assertFalse(gap.holding)

  def test_guard_runs_out(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.9, 0.0), 0.8, False, 0.0, standstill=True)
    launch(gap, 5.9)
    frames = int(round(sg.RELAUNCH_GUARD_S / gap.dt))
    for _ in range(frames - 1):
      self.assertEqual(step(gap, lead(7.0, 0.0), 0.8, False, 0.0, standstill=True), (0.8, False))
    self.assertEqual(step(gap, lead(7.0, 0.0), 0.8, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_camera_lead_driving_off_after_the_radar_lost_it_starts_the_guard(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.9, 0.0), 0.8, False, 0.0, standstill=True)
    self.assertEqual(step(gap, lead(6.2, 2.3, radar=False), 0.8, False, 0.0, standstill=True), (0.8, False))
    self.assertEqual(step(gap, lead(7.8, 0.1), 0.8, False, 0.0, standstill=True), (0.8, False))
    self.assertFalse(gap.holding)

  def test_radar_flicker_on_a_stopped_lead_still_holds_again(self):
    for lost in (NONE, lead(5.8, 0.2, radar=False)):
      gap = sg.BoschAStopGap(BOSCH_A)
      step(gap, lead(5.9, 0.0), 0.8, False, 0.0, standstill=True)
      self.assertEqual(step(gap, lost, 0.8, False, 0.0, standstill=True), (0.8, False))
      self.assertEqual(step(gap, lead(5.9, 0.1), 0.8, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_same_track_stopping_again_is_held_at_once(self):
    # 0000009d 9:15-9:19: track 7 creeps at 0.67-0.74 m/s from 5.7 to 6.9 m and stops again
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.3, 0.15, trk=7), 0.8, False, 0.0, standstill=True)
    launch(gap, 5.3, trk=7)
    self.assertEqual(step(gap, lead(6.4, 0.21, trk=7), 0.8, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))
    # a different track in its place is not held inside the guard
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.3, 0.15, trk=7), 0.8, False, 0.0, standstill=True)
    launch(gap, 5.3, trk=7)
    self.assertEqual(step(gap, lead(6.4, 0.21, trk=8), 0.8, False, 0.0, standstill=True), (0.8, False))

  def test_camera_departure_then_the_old_track_back_and_slow_is_held(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.9, 0.0, trk=15), 0.8, False, 0.0, standstill=True)
    step(gap, lead(6.2, 2.3, radar=False), 0.8, False, 0.0, standstill=True)
    self.assertEqual(step(gap, lead(6.4, 0.1, trk=15), 0.8, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))

  def test_guard_leaves_the_crawl_cap_and_harder_braking_alone(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.9, 0.0), 0.8, False, 0.0, standstill=True)
    launch(gap, 5.9)
    self.assertEqual(step(gap, lead(4.0, 0.0), 0.8, False, 0.5), (sg.NO_GAS_ACCEL, False))
    self.assertEqual(step(gap, lead(7.0, 0.0), -1.2, True, 0.0, standstill=True), (-1.2, True))

  def test_disengage_clears_the_guard(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    step(gap, lead(5.9, 0.0), 0.8, False, 0.0, standstill=True)
    launch(gap, 5.9)
    step(gap, lead(7.0, 0.0), 0.8, False, 0.0, standstill=True, reset_state=True)
    self.assertEqual(step(gap, lead(7.0, 0.0), 0.8, False, 0.0, standstill=True), (sg.NO_GAS_ACCEL, True))


if __name__ == "__main__":
  unittest.main()
