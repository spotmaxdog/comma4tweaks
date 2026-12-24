"""Bosch-A stop-and-go: hold the stop behind a stopped car, and no gas while crawling inside the stop gap.

Owner 2026-10-29, route 46 (00000046--852fb6caa2, 15:30-15:55, a white Audi braking over and over at walking speed):
"comma still got a little too close at times". From the car's own log (rlog seg 15, sendcan ACC_CONTROL):
  15:37.92: stopped 4.1 m behind the stopped Audi (radar vLead <= 0.42). The model's shouldStop dropped for 2 frames and
    the MPC's own stop flag was false, so longcontrol went stopping -> pid -> stopping. Those 0.1 s sent
    STANDSTILL_RELEASE=1, BRAKE_REQUEST=0 and gas 35-38; back in stopping the brake restarted from -0.06 at 0.3 m/s^3.
    The car rolled off at 15:38.40 with no pedal pressed, reached 0.73 m/s and stopped again at 2.98 m.
  15:39 and 15:52: crawling at 0.55-0.82 m/s, 3.6 m behind the Audi rolling at 0.7. The planner's own speed (the MPC
    start state) read 0.07-0.29, so its gap law saw nothing to brake for; the model asked +0.11 at 3.67 m and the car
    closed to 2.86 m.

So, on a Bosch-A Honda, with a radar lead:
  1. Stop hold: once stopped with the lead closer than HOLD_D_M and slower than RELEASE_LEAD_V, shouldStop stays on
     (no standstill release, no gas) until the lead pulls off (vLead >= RELEASE_LEAD_V and at least RELEASE_DV faster
     than us) or the radar loses it. RELEASE_LEAD_V is Dom's breakaway lead speed
     (lead_takeoff.BREAKAWAY_MIN_LEAD_SPEED), so a real departure still releases. After such a departure no new hold
     starts on a different radar track for RELAUNCH_GUARD_S (see the constant).
  2. Crawl cap: under CRAWL_V_MAX the target is capped at NO_GAS_ACCEL inside CRAWL_CLOSE_D_M unless the lead is pulling
     away at least RELEASE_DV faster than us, and from there out to CRAWL_D_M (long_mpc STOP_DISTANCE) only while the
     gap is closing. Applied across the whole 6 m on seg 15 it also cut the gas at 5-6 m while following at matched
     speed (15:26, 15:31, the lead 0.0-0.1 m/s slower), which would only make the crawl jerkier. NO_GAS_ACCEL is just under the Honda Bosch gas
     floor (CarControllerParams.BOSCH_GAS_LOOKUP_BP[0] = -0.2): above it the car sends gas, below it a brake request.
  3. Vision-lead hold (Accord only: CAR.HONDA_ACCORD on the Bosch-A harness). Incident route 7 seg 10/12 (stoplight,
     crawled at about 0.45 m/s to about 3 ft): the Bosch-A bank stops reporting a near in-lane object at about 3 m of
     true gap (last sweeps rr 112 at 645.99 and rr 110 at 744.17), so leadOne went radar=False at 646.21 (vision d 2.96)
     and 744.41 (vision d 3.96) and this shaper switched off before the stop. With the hold on the vision lead it would
     have latched shouldStop from 648.58 (vision d 1.85) and 745.07 (d 3.03) and kept longcontrol out of the
     stopping -> pid exits at 648.96 and 745.4. So the hold (not the crawl cap: it would have deepened the plan there by
     at most 0.08) may start on a vision-only lead if a stationary (not departing) radar lead closer than HOLD_D_M was
     seen within VISION_CONFIRM_S and no hold has released since. It releases on the vision vLead reaching
     RELEASE_LEAD_V (no RELEASE_DV: vision vLead is noisy and the release must not wait on it), on the gap-growth
     release, or when the vision lead is gone. Every radar release is kept, so a departing lead is never held longer
     than the radar hold would hold it, and a stop with a radar lead runs exactly as before. A radar lead past HOLD_D_M
     (or SAME_OBJECT_M beyond the vision lead) is another object and never carries a vision hold. Open-loop replay of
     routes 3-7 (no confirmation window): extra holds only on route 5 seg 4 and the two route 7 events, no phantom
     holds, both releases before the real launch.
  4. Hold stability and the 5 m stop (owner 2026-12-21, route 00000026--c244d75759 206-245 s): the car sat 36 s about 7.7 m
     behind a stopped car and the brake request flipped 8 times (hard brake ramp, release, gas 35, re-brake). The radar vLead of
     a stopped car there had sd 0.42 m/s and dRel ranged 7.36-8.46 m; 7 of the 8 releases were ONE raw frame at vLead >= 0.6
     (RELEASE_LEAD_V) with v_ego 0, the 8th the raw gap-growth test against the running minimum of a noisy dRel. Each release
     sent shouldStop 0 and a +0.44 target (gas 35), longcontrol left stopping, and the stopping ramp restarted from -0.003, so
     the brake never held and the 8 s resume window (which counts stopping frames) never completed. A radar hold is now
     released only by a low-passed departure: lead speed (tau RELEASE_FILTER_V_S) and range (tau RELEASE_FILTER_D_S) must both
     show the lead leaving, the range past the hold's own filtered minimum by RELEASE_GROWTH_M. On that log the worst noise
     reaches 0.48 of the release threshold, a real departure releases about 0.3 s later than the raw rule (7 launches in the
     12-15 and 12-21 logs). The stop itself moved from 8 m to STOP_GAP_TARGET_M (follow_distance.py): HOLD_D_M and CRAWL_D_M
     follow it. The hold never ends on distance alone, so there is no entry/exit chatter around HOLD_D_M.
  5. Creep instance (upstream 2026-12-22, see CAMERA_LEAD_PROB and CREEP_HOLD_V): a second hold that also takes a confident
     camera-only lead no radar ever confirmed, and may start under CREEP_HOLD_V. It runs beside 1-4 with its own memory and the
     two results are combined by min / or. Both are kept: 3. needs a radar sighting within VISION_CONFIRM_S, so a lead the radar
     never published was not held by it, and 3. keeps a hold on a camera lead less certain than CAMERA_LEAD_PROB. Its radar
     leads release on the same filtered departure as 4., so it cannot flicker where 4. does not. Two rules of 3. are carried
     over so it cannot spoil a launch: a radar object past HOLD_D_M (or SAME_OBJECT_M past the camera lead) never carries a
     camera hold on, and once a lead was seen leaving no camera-only hold (nor the close crawl cap on a camera lead, which would
     cut the launch gas) starts for RELAUNCH_GUARD_S unless the radar sees it stopped again.
All only ever add braking. dRel, vLead and the radar points are untouched (D-041/D-042). Static and log evidence only.
"""
import math

from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.longitudinal.bosch_a_toggles import vehicle_supported
from openpilot.starpilot.longitudinal.follow_distance import STOP_GAP_TARGET_M

HOLD_MARGIN_M = 1.0       # radar noise on a stopped lead: dRel sd 0.18 m, range 1.1 m over 36 s (route 26 206-245 s)
HOLD_D_M = STOP_GAP_TARGET_M + HOLD_MARGIN_M  # stopped this close behind a stopped radar lead: hold (was 8.0 = the old 6 m + 2 m; it held the car at 7.6-8.3 m)
RELEASE_LEAD_V = 0.6     # m/s, lead_takeoff.BREAKAWAY_MIN_LEAD_SPEED; the stopped Audi read up to 0.42
RELEASE_DV = 0.25        # m/s faster than us counts as pulling away (lead_takeoff.departure_floor close case; 0.3 cut
                         # 46 15:48.50, the lead 0.28 faster and accelerating away)
STANDSTILL_V = 0.3       # drive_helpers.should_stop speed
CRAWL_V_MAX = 2.0        # m/s
CRAWL_D_M = STOP_GAP_TARGET_M  # no gas while closing inside the stop gap (was long_mpc STOP_DISTANCE 6.0)
CLOSING_DV = 0.2         # m/s slower than us counts as closing (46 15:26.95 cut the gas at 0.03)
CRAWL_CLOSE_D_M = 4.5    # no gas unless the lead pulls away (46: stopped at 4.17 m was already close for the owner)
NO_GAS_ACCEL = -0.25     # m/s^2, just under the Bosch gas floor -0.2
# Earlier release (owner-approved road test 2026-11-03, route 0000007c--0ea998a750 16:59 "didn't want to move"): the gap
# opening this far past the hold minimum with the lead at least this fast also releases, and counts as pulling away until
# the gap closes again. Open-loop replay on 7c/72/75/76 + 46 seg 15: release 0/0.25/0.51 s earlier on the 8 launches that
# hold (median 0.25 s); 10 triggers in 23 standstill episodes, all real pull-aways. The stopped Audi on 46 at 15:37.9
# (vLead 0.29-0.32) opened 0.06 m. Replay only; nothing here is road-validated.
RELEASE_GROWTH_M = 0.4
RELEASE_GROWTH_LEAD_V = 0.3
# A radar hold is released on the LOW-PASSED lead speed and range, never on one raw frame (item 4 above): a stopped car read
# vLead >= 0.6 for 1-12 frames at a time with v_ego 0, and dRel moved 0.3 m with it. First-order filters, seeded at the hold.
RELEASE_FILTER_V_S = 0.4
RELEASE_FILTER_D_S = 0.3
# Vision-lead hold (Accord only, see 3. above). radard's own vision-lead gate is lead_prob > 0.5, so a held vision lead
# is exactly one radard still publishes. The radar lead must have been under HOLD_D_M within VISION_CONFIRM_S before a
# vision hold may start (no phantom holds on a vision-only approach): radar=False came 2.37 s before the hold point in
# event 1 (646.21 -> 648.58) and 0.66 s in event 2 (744.41 -> 745.07); the 1.0 s window first proposed misses event 1.
# The window only gates the start; a started hold lasts while the vision lead does.
# The confirmation is a stationary lead only: a radar sighting of a departing lead (pulling_away, or a gap-growth release
# still open) and every hold release use it up, so the Bosch-A radar dropping a launching lead at about 3 m cannot hand
# the launch to a vision hold (the lagging vision vLead is still under RELEASE_LEAD_V there).
VISION_MIN_PROB = 0.5
VISION_CONFIRM_S = 3.0
# A radar lead this much farther than the vision lead is another object (radar reads 1.0-1.6 m long at close range and
# vision 0.3-0.55 m noisy on the 7 seg 10 crawl, 2.15 m together): a vision hold does not move onto it.
SAME_OBJECT_M = 3.0
# No second hold right after the lead drove off (route 000000f6--f374eb69f9 29:09, owner bookmark "launch re-brake"):
# held 5.9 m behind a car that pulled away (radar vLead 0.8 -> 1.9, release at 29:08.8, gas on). The radar then dropped
# the track for 0.4 s and a new track came up at 7.8 m reading vLead 0.1-0.6 for 0.4 s (camera lead: 2.8-3.3 m/s, gap
# opening). Still under STANDSTILL_V, that started a new hold: gas cut and a brake request just as the car began to
# roll (0.75 -> 0.40 m/s) until the owner pressed the gas. A car that has just pulled away cannot be stopped again
# inside HOLD_D_M this soon, and a new radar track's first speeds are not evidence that it is. For RELAUNCH_GUARD_S after
# the lead was last seen pulling away out of a hold (radar, or the camera lead once the radar has dropped it) no new hold
# starts on a radar track other than the one that drove off; the crawl cap and the planner's own lead braking are
# untouched. The same track reading slow again is the lead really stopping again and is held at once, as before
# (0000009d 9:17, 000000a0 12:57 and 13:21: the lead crept at 0.6-0.7 m/s and stopped, camera agreeing). The gap-growth
# release alone does not start the guard either. Open-loop replay, 30 drives / 250 engaged min (radar-tracks/work/stops/
# REPORT_sg_replay.md): the only holds this removes are f6 29:09 and 000000ad 7:34 (same pattern: new track reading
# 0.1 m/s under a camera lead at 2.9 m/s, the owner on the gas 0.8 s later). Replay only, not road-validated.
RELAUNCH_GUARD_S = 2.5
# Camera-only lead (route 000001db--205f7db862 16:50, a cargo van): in Anchor-Only mode the close lead is often published without
# radar, so nothing above ran. The planner's speed plan was 0 but it asked for only -0.2, the model's shouldStop flickered
# around 0.3 m/s (7 flips, each restarting the stopping brake) and the car crept from 3.7 m to 1.9 m in 6 s. With no radar lead,
# a camera lead this confident, inside HOLD_D_M and not pulling away is used instead.
CAMERA_LEAD_PROB = 0.9
# The hold may also start while still rolling, once inside CRAWL_D_M (our 5 m stop target) behind a stopped lead: waiting for STANDSTILL_V let the
# car idle along at 0.3-0.45 m/s. Only adds braking. Replay only, not road-validated.
CREEP_HOLD_V = 0.5       # m/s
CREEP_LEAD_V = 0.3       # m/s, lead counts as stopped


def closest_radar_lead(leads):
  radar = [lead for lead in leads if lead is not None and bool(getattr(lead, 'present', False)) and
           bool(getattr(lead, 'radar', False)) and float(lead.dRel) > 0.0]
  return min(radar, key=lambda lead: float(lead.dRel)) if radar else None


def closest_vision_lead(leads):
  """Stop-gap-only: the closest present vision-only lead radard still trusts (closest_radar_lead is shared)."""
  vision = [lead for lead in leads if lead is not None and bool(getattr(lead, 'present', False)) and
            not bool(getattr(lead, 'radar', False)) and float(lead.dRel) > 0.0 and
            float(getattr(lead, 'modelProb', 0.0)) > VISION_MIN_PROB]
  return min(vision, key=lambda lead: float(lead.dRel)) if vision else None


def vision_hold_supported(CP) -> bool:
  """The Bosch-A harness Accord (cruise_deadband's car gate without the Drive with Load switch). False when unreadable."""
  try:
    from opendbc.car.honda.bosch_longitudinal import bosch_a_harness
    from opendbc.car.honda.values import CAR
    return bool(vehicle_supported(CP) and CP.carFingerprint == CAR.HONDA_ACCORD and bosch_a_harness(CP))
  except Exception:
    return False


def close_camera_lead(leads, v_ego: float):
  camera = [lead for lead in leads if lead is not None and bool(getattr(lead, 'present', False)) and
            not bool(getattr(lead, 'radar', False)) and 0.0 < float(lead.dRel) < HOLD_D_M and
            float(getattr(lead, 'modelProb', 0.0)) >= CAMERA_LEAD_PROB and not pulling_away(lead, v_ego)]
  return min(camera, key=lambda lead: float(lead.dRel)) if camera else None


def camera_lead_pulling_away(leads, v_ego: float) -> bool:
  return any(lead is not None and bool(getattr(lead, 'present', False)) and not bool(getattr(lead, 'radar', False)) and
             float(lead.dRel) > 0.0 and pulling_away(lead, v_ego) for lead in leads)


def track_id(lead) -> int:
  return int(getattr(lead, 'radarTrackId', -1))


def pulling_away(lead, v_ego: float) -> bool:
  v_lead = float(lead.vLead)
  return v_lead >= RELEASE_LEAD_V and v_lead - v_ego >= RELEASE_DV


class BoschAStopGap:
  def __init__(self, CP, dt: float = DT_MDL, *, creep: bool = False):
    # honda_bosch_a_long.active_for's gate (radar on), via the exception-safe vehicle_supported
    self.enabled = vehicle_supported(CP) and not bool(getattr(CP, 'radarUnavailable', True))
    # our confirmed vision hold (3. in the docstring) belongs to the first instance; the creep instance has its own camera lead
    self.vision_enabled = self.enabled and not creep and vision_hold_supported(CP)
    self.dt = dt
    # The camera-only lead and the early (creep) hold live in a second instance with its own gap memory. Sharing one let a shorter
    # camera range open the gap-growth release early (replay: 000001db 8702.4, stop released 0.5 s before the radar-only hold).
    # step() combines them, so on the same inputs the result never asks for less stopping than the radar-only hold.
    self.creep = creep
    self.creep_gap = None if creep else BoschAStopGap(CP, dt, creep=True)
    self.hold_d = None  # closest dRel while holding; None while not holding (replay/debug)
    self.released_d = None  # hold minimum of a gap-growth release, latched while the gap stays open
    self.hold_vision = False  # the hold_d / released_d baseline is a vision range (vision reads ~1 m under radar)
    self.radar_age = VISION_CONFIRM_S + 1.0  # s since a stationary radar lead under HOLD_D_M (vision-hold confirmation)
    self.camera_wait = 0.0  # creep instance: s before a camera-only hold may start again after a departure (consume)
    self.relaunch_t = None  # seconds since the lead drove off out of a hold; None once RELAUNCH_GUARD_S has passed
    self.depart_id = -1     # radar track that drove off
    self.last_id = -1       # radar track of the previous frame's lead
    self.vf = 0.0           # low-passed radar vLead / dRel of the lead while a radar hold (or its gap-growth release) is up
    self.df = 0.0
    self.base_f = 0.0       # running minimum of df over the hold: what the gap must open past

  def reset(self):
    self.hold_d = None
    self.released_d = None
    self.hold_vision = False
    self.relaunch_t = None
    self.depart_id = -1
    self.last_id = -1
    self.vf = self.df = self.base_f = 0.0
    self.radar_age = VISION_CONFIRM_S + 1.0
    self.camera_wait = 0.0

  def consume(self):
    # The lead was just seen leaving. Use up the vision-hold confirmation (VISION_CONFIRM_S): only a fresh stationary radar
    # sighting restores it. The creep instance's camera-only hold, which needs no confirmation, waits RELAUNCH_GUARD_S instead.
    self.radar_age = VISION_CONFIRM_S + 1.0
    self.camera_wait = RELAUNCH_GUARD_S

  def guarded(self, lead) -> bool:
    # an unknown id (-1) never counts as the track that drove off
    return self.relaunch_t is not None and (track_id(lead) < 0 or track_id(lead) != self.depart_id)

  def drop_lead(self):
    # the hold (radar or vision) ends; the relaunch guard and the vision confirmation are not touched
    self.hold_d = None
    self.released_d = None
    self.hold_vision = False

  def opened(self, lead, base_d) -> bool:
    return base_d is not None and float(lead.dRel) - base_d >= RELEASE_GROWTH_M and \
      float(lead.vLead) >= RELEASE_GROWTH_LEAD_V

  def track(self, lead):
    """Radar lead: seed the filters until a hold or release is up, then low-pass them; a new radar track restarts them."""
    d, v, tid = float(lead.dRel), float(lead.vLead), track_id(lead)
    if self.hold_d is None and self.released_d is None:
      self.vf, self.df, self.base_f = v, d, d
    elif tid >= 0 and self.last_id >= 0 and tid != self.last_id:
      # a new track's first speeds and ranges are not evidence of a departure: restart the confirmation from here
      self.df = self.base_f = d
      if self.hold_d is not None:
        self.vf = 0.0
      if self.released_d is not None:
        self.released_d = d - RELEASE_GROWTH_M
    else:
      self.vf += (1.0 - math.exp(-self.dt / RELEASE_FILTER_V_S)) * (v - self.vf)
      self.df += (1.0 - math.exp(-self.dt / RELEASE_FILTER_D_S)) * (d - self.df)
      self.base_f = min(self.base_f, self.df)

  def gap_opened(self, base) -> bool:
    return base is not None and self.df - base >= RELEASE_GROWTH_M and self.vf >= RELEASE_GROWTH_LEAD_V

  def departing(self, v_ego: float) -> bool:
    """The held lead is really leaving: filtered speed past RELEASE_LEAD_V and RELEASE_DV above ours, filtered gap open."""
    return (self.vf >= RELEASE_LEAD_V and self.vf - v_ego >= RELEASE_DV and
            self.df - self.base_f >= RELEASE_GROWTH_M)

  @property
  def holding(self) -> bool:
    return self.hold_d is not None or (self.creep_gap is not None and self.creep_gap.holding)

  def step(self, *, target: float, should_stop: bool, **kwargs) -> tuple[float, bool]:
    """Last shaper before the final clip. Returns (target, should_stop); both only move toward more braking."""
    out, stop = self._step(target=target, should_stop=should_stop, **kwargs)
    if self.creep_gap is not None:
      creep_out, creep_stop = self.creep_gap._step(target=target, should_stop=should_stop, **kwargs)
      out, stop = min(out, creep_out), stop or creep_stop
    return out, stop

  def _step(self, *, lead_one, lead_two, target: float, should_stop: bool, v_ego: float, standstill: bool,
           reset_state: bool) -> tuple[float, bool]:
    if not self.enabled or reset_state:
      self.reset()
      return float(target), bool(should_stop)
    self.camera_wait = max(0.0, self.camera_wait - self.dt)
    if self.relaunch_t is not None:
      self.relaunch_t += self.dt
      if self.relaunch_t > RELAUNCH_GUARD_S - 1e-6:  # dt sums are not exact
        self.relaunch_t = None
    lead = closest_radar_lead((lead_one, lead_two))
    vision = closest_vision_lead((lead_one, lead_two)) if self.vision_enabled or self.creep else None
    if vision is not None and float(vision.dRel) >= HOLD_D_M:
      vision = None
    # Accord only: the near object is vision-only and any radar lead is past HOLD_D_M (no hold and no crawl cap for it
    # below), e.g. a stationary radar leadTwo 30 m out while the Bosch-A radar has dropped leadOne.
    if self.vision_enabled and vision is not None and (lead is None or float(lead.dRel) >= HOLD_D_M):
      self.radar_age += self.dt
      return self.vision_step(vision, target, should_stop, v_ego, standstill)
    camera = False  # creep instance only: this frame's lead is the camera-only one
    if self.creep and (lead is None or float(lead.dRel) >= HOLD_D_M):
      near = close_camera_lead((lead_one, lead_two), v_ego)
      if near is not None:
        lead, camera = near, True
      elif self.hold_vision:
        lead = None  # the held camera lead left: a radar object past HOLD_D_M (a parked car 30 m out) never carries its hold
    if lead is None:
      # the radar lost the lead: the hold ends as before. If the camera lead is driving off, that is a departure too.
      if (self.hold_d is not None or self.released_d is not None) and \
          camera_lead_pulling_away((lead_one, lead_two), v_ego):
        self.relaunch_t, self.depart_id = 0.0, self.last_id
        self.camera_wait = RELAUNCH_GUARD_S
      self.drop_lead()
      self.radar_age += self.dt
      return float(target), bool(should_stop)
    d_rel = float(lead.dRel)
    if camera:
      if not self.hold_vision:
        self.rebase(d_rel, vision=True)  # a camera range is never read against a radar baseline (about 1 m apart)
    elif self.hold_vision:
      if vision is not None and d_rel - float(vision.dRel) > SAME_OBJECT_M:
        # a nearer radar object that is not the held vision lead: drop the vision hold and run the radar logic as before
        self.drop_lead()
        self.consume()
      else:
        self.rebase(d_rel, vision=False)
    self.track(lead)
    # departure out of a hold (or out of its gap-growth release): the guard runs from the last frame that shows it. A hold
    # starts the guard only on the filtered departure; one raw noisy vLead frame must not.
    if (self.hold_d is not None and self.departing(v_ego)) or \
        (self.released_d is not None and pulling_away(lead, v_ego)):
      self.relaunch_t, self.depart_id = 0.0, track_id(lead)
    self.last_id = track_id(lead)

    # A radar lead releases on the filtered departure and gap; a camera lead on its raw range, like vision_step (its raw speed
    # departure is close_camera_lead no longer returning it).
    if not (self.opened(lead, self.released_d) if camera else self.gap_opened(self.released_d)):
      self.released_d = None
    if self.hold_d is not None:
      base = self.hold_d if camera else self.base_f
      if not camera and self.departing(v_ego):
        self.drop_lead()
      elif self.opened(lead, base) if camera else self.gap_opened(base):
        self.released_d, self.hold_d = base, None
      else:
        self.hold_d = min(self.hold_d, d_rel)
    elif (standstill or v_ego < STANDSTILL_V or
          (self.creep and v_ego < CREEP_HOLD_V and d_rel < CRAWL_D_M and abs(float(lead.vLead)) < CREEP_LEAD_V)) and d_rel < HOLD_D_M and \
        float(lead.vLead) < RELEASE_LEAD_V and self.released_d is None and not self.guarded(lead) and \
        not (camera and self.camera_wait > 0.0):
      self.hold_d = d_rel
    if d_rel >= HOLD_D_M:
      self.radar_age += self.dt
    elif pulling_away(lead, v_ego) or self.released_d is not None:
      self.consume()  # departing (or released): no vision hold may start from this sighting
    elif not camera:
      self.radar_age = self.camera_wait = 0.0
    if self.hold_d is not None:
      return float(min(target, NO_GAS_ACCEL)), True

    # Just after a departure the camera's range and speed lag the lead (dRel snaps back 0.3-0.55 m, vLead reads 0.2-0.5 at launch), so
    # "not pulling away" on a camera lead is no reason to cut the launch gas then. Closing on it still is.
    launching = camera and self.camera_wait > 0.0
    if v_ego < CRAWL_V_MAX and ((d_rel < CRAWL_CLOSE_D_M and not pulling_away(lead, v_ego) and
                                 self.released_d is None and not launching) or
                                (d_rel < CRAWL_D_M and float(lead.vLead) < v_ego - CLOSING_DV)):
      target = min(target, NO_GAS_ACCEL)
    return float(target), bool(should_stop)

  def rebase(self, d_rel: float, vision: bool):
    # Radar <-> vision handoff: the two ranges differ by about 1 m here (radar reads 1.0-1.6 m long at close range), so a
    # baseline from one must not be read against the other. Restart the hold minimum at the new source's range; a
    # gap-growth release stays released while the gap keeps open from here.
    self.hold_vision = vision
    self.df = self.base_f = d_rel
    self.vf = 0.0  # restart the radar release filters at the new source's range
    if self.hold_d is not None:
      self.hold_d = d_rel
    if self.released_d is not None:
      self.released_d = d_rel - RELEASE_GROWTH_M

  def vision_step(self, lead, target: float, should_stop: bool, v_ego: float, standstill: bool) -> tuple[float, bool]:
    """The hold on a vision-only lead (Accord only). No crawl cap here; the hold only adds braking."""
    d_rel = float(lead.dRel)
    if not self.hold_vision:
      self.rebase(d_rel, vision=True)
    if not self.opened(lead, self.released_d):
      self.released_d = None
    if self.hold_d is not None:
      if float(lead.vLead) >= RELEASE_LEAD_V or pulling_away(lead, v_ego):
        self.drop_lead()
        # a released vision hold needs a fresh radar sighting to start again, so a noisy vision vLead or dRel on a
        # departing lead (vision read 0.3-0.55 m long on the 7 seg 10 crawl) cannot re-hold the launch
        self.consume()
      elif self.opened(lead, self.hold_d):
        self.released_d, self.hold_d = self.hold_d, None
        self.consume()
      else:
        self.hold_d = min(self.hold_d, d_rel)
    elif (standstill or v_ego < STANDSTILL_V) and float(lead.vLead) < RELEASE_LEAD_V and self.released_d is None and \
        self.radar_age <= VISION_CONFIRM_S:
      self.hold_d = d_rel
    if self.hold_d is not None:  # this instance's own hold (holding also counts the creep instance)
      return float(min(target, NO_GAS_ACCEL)), True
    return float(target), bool(should_stop)
