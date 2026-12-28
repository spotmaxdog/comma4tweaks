"""Hybrid Accord (Bosch-A harness) additions to the pinned upstream planner, kept OUT of upstream/planner.py.

upstream/planner.py is pinned by its sha256 in upstream/provenance.json (tests/test_planner_selection.py), so every
project change to the planner's arithmetic lives here as a subclass instead. planner_selection.run_selected swaps this
class into upstream.plannerd when the owner runs the upstream planner (UseStarPilotLongitudinalPlanner = 0). The additions
below are inert on every other car (the subclass then runs the pinned update() untouched):

- Drive with Load cruise dead zone (cruise_deadband.py): the pinned update() calls get_cruise_accel for the cruise
  candidate; while the dead zone is enabled that call is routed through speed_error=cruise_deadband.error(...), computed
  once per frame (the engage-init call reuses it), exactly as the in-tree edit did.
- MPC start speed floor (below): the MPC's start speed is lifted for the crawl; the planner's own filter is not touched.
- Traffic (traffic_personality.py): the fourth personality, closer still and quick to fill a gap, on the hybrid Accord only.
- Set speed correction (opendbc honda set_speed.py): the driver's set speed becomes the vEgo at which the dash shows it.
- Braking start speed (BrakingStartSpeed): max(filter, vEgo) as the MPC start speed while braking for a closing radar lead, on
  any Bosch-A Honda with the radar on.
- Stopped-lead shift (StoppedLeadShift): taken back while the lead brakes hard, same cars.
- Set Speed Assist in bends (SET_SPEED_BEND_LAT): the lift stays on in moderate bends, same cars.
- Highway following time (HighwayFollow): shorter than each personality's own while steadily following, same cars.
- Coast first for a far, slower car (FarCoast): a cap on the lead candidate's braking only, hybrid Accord as above.
- Hard-braking radar lead (human_following.HardLeadPaths): any Bosch-A Honda with the radar on.
- Camera model for Stock Brake Feel (camera_model): the model frame the pinned update() qualified for the lead paths, or None.
"""
import math
import time

import numpy as np

from opendbc.car.honda.set_speed import SAME_SPEED_TOL, set_speed_factor
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.starpilot.longitudinal import human_following, traffic_driving, traffic_personality
from openpilot.starpilot.longitudinal.upstream.mpc import STOP_DISTANCE
from openpilot.starpilot.longitudinal.bosch_a_toggles import long_tuning_active
from openpilot.starpilot.longitudinal.honda_bosch_a_long import NewbornLeadHold
from openpilot.starpilot.longitudinal.upstream import planner as _upstream
from openpilot.starpilot.longitudinal.cruise_ceiling import CeilingDecision
from openpilot.starpilot.longitudinal.cruise_deadband import CruiseDeadband, enabled_for as cruise_deadband_enabled

# ---- BOSCH-A MPC start speed floor (hybrid Accord on the Bosch-A harness only; not in upstream 521db4c8; was inline in upstream/planner.py) ----
# v_desired_filter (the MPC start speed) is fed vEgo through a 2 s filter and then integrated with the planner's own
# output, so when the car does not follow a braking command it settles a*(rc+dt) = 0.19*2.05 = 0.39 m/s under vEgo.
# The two-motor hybrid's creep does exactly that at a crawl: route 7 seg 10 t646.9-647.9 the start speed read 0.11-0.12
# at vEgo 0.43-0.47 behind a stopped car 2.2-3.1 m away, so the lead MPC asked only -0.17..-0.20; at the
# experimental-mode release (t648.55) the same collapsed speed (0.00 from t648.4, vEgo 0.33) handed back +0.02 and let
# the car close to about 3 ft. Started at vEgo - START_FLOOR_MARGIN the open-loop replay asked -0.48..-0.54 there and
# held -0.36 at t648.75 (base +0.02); the sim stop gap went 1.10 -> 1.98 m (event 2: 2.08 -> 2.51 m).
# Only the MPC's start state is lifted; the filter itself keeps its stock state, so the moment the floor lets go the MPC
# starts exactly where stock would. It lets go:
# - at or below START_FLOOR_V_MIN: at standstill vEgo - margin goes negative (the RCA sim showed a floor there drives the
#   start speed below 0), and at or above START_FLOOR_V_MAX, out of the crawl case;
# - with no lead (the MPC's fake 50 m lead only ever asks for gas; a higher start speed would only trim it), or with the
#   lead START_FLOOR_D_MAX or farther (the incident crawls were at 2.2-3.1 m and 4.4-4.5 m in event 2; at 5-6 m stock
#   creeps up toward its stop distance and the floor would only hold that back);
# - on a departing lead (vLead >= vEgo + START_FLOOR_RELEASE_DV and >= START_FLOOR_RELEASE_LEAD_V). A start speed held up
#   at vEgo makes the MPC ask less gas than stock for the same departing lead (device sim, real MPC: the first positive
#   aTarget came 0.2-1.75 s later than stock when the floor stayed on through the launch), so it must be off by then.
#   With both releases the same sim (2.5-6 m, lead departing at 0.5-2 m/s^2) is at most 0.1 s later than stock, and the
#   route 5 t295-330 stop and launch replays identically from t297.1 on.
# With a stopped or closing lead it only lifts the start speed, so the lead MPC asks equal or more braking; the cruise
# candidate reads vEgo directly and is unchanged.
START_FLOOR_V_MIN = 0.05  # m/s
START_FLOOR_V_MAX = 3.0  # m/s
START_FLOOR_MARGIN = 0.05  # m/s under vEgo (keeps the filter's smoothing of vEgo noise; RCA variant A)
# 0.1 m/s faster than us counts as departing; never below 0.3 so a stopped radar lead (the stopped Audi on route 46 read
# up to 0.42, bosch_a_stop_gap RELEASE_LEAD_V) does not release the floor at the 0.43-0.47 incident crawl
START_FLOOR_RELEASE_DV = 0.1  # m/s
START_FLOOR_RELEASE_LEAD_V = 0.3  # m/s
START_FLOOR_D_MAX = 4.5  # m, bosch_a_stop_gap CRAWL_CLOSE_D_M (no gas inside it unless the lead pulls away)


def start_speed_floor_enabled(CP) -> bool:
  """HONDA_ACCORD two-motor hybrid on the classic (not alt-radar) Bosch-A harness with openpilot longitudinal; False for anything unreadable."""
  if CP is None:
    return False
  try:
    from opendbc.car.honda.bosch_longitudinal import bosch_a_harness
    from opendbc.car.honda.values import CAR, HondaFlags
    return bool(CP.brand == "honda" and CP.carFingerprint == CAR.HONDA_ACCORD and CP.openpilotLongitudinalControl and
                CP.flags & HondaFlags.HYBRID and not CP.flags & HondaFlags.BOSCH_ALT_RADAR and bosch_a_harness(CP))
  except Exception:
    return False


def floor_start_speed(v_start, v_ego, lead):
  """The MPC start speed with the crawl floor max(v_start, vEgo - margin), or v_start unchanged where it lets go."""
  if not (START_FLOOR_V_MIN < v_ego < START_FLOOR_V_MAX) or lead is None or not lead.present:
    return v_start
  if lead.dRel >= START_FLOOR_D_MAX or lead.vLead >= max(v_ego + START_FLOOR_RELEASE_DV, START_FLOOR_RELEASE_LEAD_V):
    return v_start
  return max(v_start, v_ego - START_FLOOR_MARGIN)


# ---- BOSCH-A braking start speed (any Bosch-A Honda with the radar on; not in upstream 521db4c8) ----
# v_desired_filter is advanced by the requested accel as if the car delivered it at once; the car lags about 0.3 s, so while a
# brake builds it reads under vEgo (route 00000038--ffd311547d, aTarget under -1.5: median -0.27, p5 -0.64 m/s) and the MPC
# asks for less brake than the real speed needs. While braking for a closing lead the MPC starts from max(filter, vEgo). Only
# the MPC's copy is lifted, as with the crawl floor, and by a weight that moves over BRAKE_SPEED_RAMP_S, so neither end steps.
BRAKE_SPEED_ON = -0.3        # m/s^2, last output at or below this
BRAKE_SPEED_OFF = -0.1       # m/s^2, and it lasts until the output is above this
BRAKE_SPEED_CLOSING = 0.5    # m/s
BRAKE_SPEED_CLOSING_OFF = 0.0  # m/s
BRAKE_SPEED_TTC = 10.0       # s, time to contact at or under this, or
BRAKE_SPEED_TTC_OFF = 14.0   # s
BRAKE_SPEED_A_LEAD = -1.0    # m/s^2, the closing lead's aLeadK at or below this. Without either (a far lead closing slowly on the
BRAKE_SPEED_A_LEAD_OFF = -0.5  # highway) the lift only turned a coast into a light brake touch
BRAKE_SPEED_RAMP_S = 0.5     # s, weight 0 to 1


class BrakingStartSpeed:
  """The MPC start speed while braking for a closing radar lead: moved from the filter's toward max(filter, vEgo), never lowered."""
  def __init__(self, dt: float):
    self.step = dt / BRAKE_SPEED_RAMP_S
    self.on = False
    self.weight = 0.0

  def urgent(self, lead, v_ego: float) -> bool:
    if not (lead.present and lead.radar):
      return False
    closing = float(v_ego) - float(lead.vLead)
    if not closing > (BRAKE_SPEED_CLOSING_OFF if self.on else BRAKE_SPEED_CLOSING):
      return False
    return (float(lead.dRel) <= closing * (BRAKE_SPEED_TTC_OFF if self.on else BRAKE_SPEED_TTC) or
            float(lead.aLeadK) <= (BRAKE_SPEED_A_LEAD_OFF if self.on else BRAKE_SPEED_A_LEAD))

  def update(self, v_start: float, a_prev: float, v_ego: float, radar_state) -> float:
    self.on = (a_prev <= (BRAKE_SPEED_OFF if self.on else BRAKE_SPEED_ON) and
               (self.urgent(radar_state.leadOne, v_ego) or self.urgent(radar_state.leadTwo, v_ego)))
    self.weight = min(1.0, self.weight + self.step) if self.on else max(0.0, self.weight - self.step)
    return float(v_start + self.weight * max(0.0, v_ego - v_start))


# ---- BOSCH-A stopped-lead shift behind a braking lead (any Bosch-A Honda with the radar on) ----
# follow_distance.STOPPED_LEAD_SHIFT_M moves a slow lead's obstacle 0.6 m away so the car settles at the 5 m target. Behind a
# lead that brakes hard to a stop the car already ends up closer than the target, so there the 0.6 m is taken back.
SHIFT_FADE_ACCEL = (-1.5, -1.0)  # m/s^2, the lead's aLeadK: no shift at or below the first, all of it at or above the second
SHIFT_RETURN_MPS = 0.3           # m/s, how fast it comes back (2 s for all of it); it goes at once


class StoppedLeadShift:
  """mpc.stopped_lead_shift_m for this frame."""
  def __init__(self, shift_m: float, dt: float):
    self.full = shift_m
    self.step = SHIFT_RETURN_MPS * dt
    self.value = shift_m

  def update(self, radar_state) -> float:
    a_lead = min((float(lead.aLeadK) for lead in (radar_state.leadOne, radar_state.leadTwo) if lead.present), default=0.0)
    want = self.full * float(np.interp(a_lead, SHIFT_FADE_ACCEL, (0.0, 1.0)))
    self.value = min(want, self.value + self.step)
    return self.value


# ---- BOSCH-A Set Speed Assist in bends (any Bosch-A Honda with the radar on) ----
# Owner 2026-12-27: the car sat several mph under the set speed in bends it steers through easily. The assist let go from 0.6 to
# 1.0 m/s^2 of lateral acceleration at the current speed; on route 0000003e that was 57 % of the clear-road time over 2 mph under.
# It still lets go at once when the model eases off for a bend, and well before the 3 m/s^2 the steering is limited to.
SET_SPEED_BEND_LAT = [1.5, 2.0]  # m/s^2: the whole lift at the first, none at the second


# ---- BOSCH-A highway following time (any Bosch-A Honda with the radar on) ----
# Owner 2026-12-27: these times behind the car ahead at highway speed, as measured on the road: the MPC adds STOP_DISTANCE (6 m) to
# time * speed, so it is taken off here. Its own 1.25, 1.45 and 1.75 s (get_T_FOLLOW) are without it. Only in steady
# following of radar leads: while one brakes or is being closed on, the personality's own time comes back, HIGHWAY_FOLLOW_RESTORE.
# HIGHWAY_FOLLOW_V: a narrower blend would make the distance (time * speed) shrink more as the car speeds up (now 1.5 m from 52 to 65 mph at 0.9 s).
HIGHWAY_FOLLOW_S = {log.LongitudinalPersonality.aggressive: 0.9, log.LongitudinalPersonality.standard: 1.2,
                    log.LongitudinalPersonality.relaxed: 1.5}
HIGHWAY_FOLLOW_V = (35.0 * CV.MPH_TO_MS, 65.0 * CV.MPH_TO_MS)  # the personality's own time below, all of HIGHWAY_FOLLOW_S above
# (-0.6, -0.3) until 2026-12-27: aLeadK dips to -0.9 for a moment behind a car at constant speed, which reset the time 3 times a minute.
HIGHWAY_FOLLOW_A_LEAD = (-1.0, -0.5)   # m/s^2, a lead's aLeadK: at or below the first it brakes, until above the second
HIGHWAY_FOLLOW_CLOSING = (2.0, 1.0)    # m/s, at or above the first it is closed on, until below the second
HIGHWAY_FOLLOW_CLEAR_S = 2.0           # s without either before the time shortens
HIGHWAY_FOLLOW_SHORTEN = 0.05          # s per s
HIGHWAY_FOLLOW_RESTORE = 1.0           # s per s


class HighwayFollow:
  """The following time for this frame, or None for the personality's own."""
  def __init__(self, dt: float):
    self.dt = dt
    self.cut = 0.0  # s taken off
    self.low_cut = 0.0  # s, the most of it at low speed: Traffic only
    self.clear_s = 0.0
    self.urgent = False

  def _steady(self, leads, v_ego: float) -> bool:
    if not leads or not all(lead.radar for lead in leads):
      return False
    values = [(float(lead.vLead), float(lead.aLeadK)) for lead in leads]
    if not np.all(np.isfinite(values)):
      return False
    off = 1 if self.urgent else 0
    self.urgent = any(a <= HIGHWAY_FOLLOW_A_LEAD[off] or v_ego - v >= HIGHWAY_FOLLOW_CLOSING[off] for v, a in values)
    return not self.urgent

  def update(self, radar_state, v_ego: float, base: float, target: float, eligible: bool, low: float | None = None) -> float | None:
    """low: the time at low speed (Traffic), or None for the personality's own there."""
    leads = [lead for lead in (radar_state.leadOne, radar_state.leadTwo) if lead.present]
    steady = eligible and np.isfinite(v_ego) and self._steady(leads, float(v_ego))
    self.clear_s = min(self.clear_s + self.dt, HIGHWAY_FOLLOW_CLEAR_S) if steady else 0.0
    self.low_cut = max(0.0, base - low) if low is not None else max(0.0, self.low_cut - traffic_driving.FADE * self.dt)
    low_cut = self.low_cut * float(np.interp(v_ego, traffic_driving.LOW_FOLLOW_V, (0.0, 1.0)))
    # the speed limit on the cut holds in every frame: slowing down gives the time back at once
    most = float(np.interp(v_ego, HIGHWAY_FOLLOW_V, (low_cut, max(0.0, base - target)))) if np.isfinite(v_ego) else 0.0
    if not eligible:
      self.cut = 0.0
    elif not steady:
      self.cut = max(0.0, self.cut - HIGHWAY_FOLLOW_RESTORE * self.dt)
    elif self.clear_s >= HIGHWAY_FOLLOW_CLEAR_S - 1e-6:
      shorten = HIGHWAY_FOLLOW_SHORTEN
      if low is not None:
        shorten = max(shorten, min(traffic_driving.SHORTEN, traffic_driving.SHORTEN_MPS / max(v_ego, 1.0)))
      self.cut += shorten * self.dt
    self.cut = min(self.cut, most)
    return base - self.cut if self.cut > 0.0 else None


def follow_target(personality, v_ego: float) -> float:
  # == rather than a dict lookup: a message's enum value equals the number but does not hash like it
  seconds = next((seconds for who, seconds in HIGHWAY_FOLLOW_S.items() if personality == who), math.inf)
  return seconds - STOP_DISTANCE / max(v_ego, HIGHWAY_FOLLOW_V[0]) if math.isfinite(v_ego) else math.inf


# ---- BOSCH-A coast first for a far, slower car (hybrid Accord on the Bosch-A harness only) ----
# Owner 2026-12-27: at 86 mph a car 415 ft ahead and about 15 mph slower got -0.82 m/s^2 when about 0.26 was enough. The foot comes off
# first, and the brake follows the need: the steady deceleration that ends at the lead's speed FAR_COAST_GAP_MARGIN outside the owner's
# following time. Under the first FAR_COAST_NEED the car coasts, from there on a light brake grows a little faster than the need (0.5 for
# a need of 0.5), and from the second on the planner's whole request passes. With no light brake in between the whole request came late
# and harder than without this. Only the lead MPC candidate is held back (min() with the model's, the cruise's and a stop's comes after
# it), so no other brake is ever softened and no gas is added. Any doubt (FarCoast.need) gives the whole request back on that frame, and
# it stays back until the lead has asked for no braking for FAR_COAST_REARM_S: one brake, never pulses. SIMULATED ONLY.
# Owner 2026-12-27: only up to 20 mph of closing speed, and proven by readings in a row, so that one stray reading neither starts a coast
# nor brakes. A coast needs FAR_COAST_CONFIRM good frames in a row. Doubt about the lead counts up by one a frame and fades slowly; at
# FAR_COAST_DOUBTS the request is back for good. Until then a doubt that is only a speed reading, with FAR_COAST_HOLD_TTC to spare even
# if it is true, changes nothing (at most 0.1 s); every other doubt passes the whole request on its own frame.
# Never in normal following: there a lead that eases off gently is braked for at once, as without this (in simulation the coast made 3 more
# contacts of 24 when such a lead then braked at 5 m/s^2). It starts from FAR_COAST_FAR_S on, and inside that ends with the closing.
FAR_COAST_V = (27.0, 31.0, 37.0)          # m/s, vEgo
FAR_COAST_ACCEL = (-0.14, -0.17, -0.20)   # m/s^2, what the car loses with the foot off on a flat road (measured 0.14, 0.17, 0.23); not
                                          # under -0.20, where the controller would brake. On a descent it does brake for this much.
FAR_COAST_NEED = (0.35, 0.7)              # m/s^2
FAR_COAST_BRAKE = -0.85                   # m/s^2, at the second: more than the need, so the need falls again
FAR_COAST_EASE = 0.1                      # m/s^2 per s, how fast the light brake may ease off: a jumping camera speed does not pulse it
FAR_COAST_MIN_V = 45.0 * CV.MPH_TO_MS * 1.025  # m/s, vEgo reads 2.5 % high
FAR_COAST_MIN_V_LEAD = 40.0 * CV.MPH_TO_MS     # m/s, a slower or stopped car is braked for as ever
FAR_COAST_MIN_TTC = 8.0                   # s
FAR_COAST_MAX_CLOSING = 20.5 * CV.MPH_TO_MS  # m/s, 20 mph as read
FAR_COAST_CONFIRM = 5                     # frames of 0.05 s
FAR_COAST_DOUBTS = 3                      # frames
FAR_COAST_DOUBT_FADE = 0.2                # frames, for each good one
FAR_COAST_HOLD_TTC = 5.0                  # s
FAR_COAST_SETTLE_S = 0.5                  # s, a new lead may ask for a brake this long while its readings are being proven
FAR_COAST_GONE_S = 1.0                    # s without a lead: the next one is new and has to prove itself
FAR_COAST_FAR_S = 2.5                     # s of dRel / vEgo
FAR_COAST_NEAR_CLOSING = 2.0              # m/s, a coast that began farther out goes on inside it while a lead is this much slower
FAR_COAST_GAP_MARGIN = 0.2                # s over the following time
FAR_COAST_A_LEAD = -0.5                   # m/s^2, the lead's aLeadK at or below this
FAR_COAST_LEAD_LOSS = 1.5                 # m/s, or this much less speed in the camera's forecast
FAR_COAST_LEAD_LOSS_T = 4.0               # s
FAR_COAST_OTHER_BRAKE = -0.5              # m/s^2, the model or the cruise candidate asks for this much itself (less than that is sent as asked)
FAR_COAST_REARM = -0.1                    # m/s^2
FAR_COAST_REARM_S = 1.0                   # s


class FarCoast:
  """The lead candidate, held at a coast or a light brake while every lead is far enough for it."""
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.armed = False
    self.quiet_s = 0.0
    self.settle_s = 0.0
    self.cap = 0.0
    self.gone_s = 0.0
    self.good = 0
    self.doubts = 0.0
    self.speed_only = False

  def following(self, leads, v_ego: float) -> bool:
    """Near a car that is not much slower (any more): normal following, not a far, slower car."""
    near = [lead for lead in leads if lead.present and float(lead.dRel) < FAR_COAST_FAR_S * v_ego]
    return bool(near) and (not self.armed or max(v_ego - float(lead.vLead) for lead in near) < FAR_COAST_NEAR_CLOSING)

  @staticmethod
  def camera_speeds(model, index: int, v_ego: float) -> tuple[float, float]:
    """(the camera's speed for this lead, the speed it loses within FAR_COAST_LEAD_LOSS_T)"""
    lead = model.leadsV3[index]
    speeds = [float(v) for v, t in zip(lead.v, lead.t, strict=True) if t <= FAR_COAST_LEAD_LOSS_T]
    loss = speeds[0] - min(speeds) if np.all(np.isfinite(speeds)) else math.inf
    return v_ego + speeds[0] - float(model.velocity.x[0]), loss

  def need(self, leads, model, v_ego: float, follow_s: float) -> float:
    """The most deceleration any present lead needs (m/s^2), or inf: no coast. follow_s: the following time without STOP_DISTANCE.

    speed_only: the inf is for a speed reading alone, and even that speed leaves FAR_COAST_HOLD_TTC."""
    self.speed_only = False
    if not v_ego >= FAR_COAST_MIN_V:
      return math.inf
    need, speed_doubt = 0.0, False
    for i, lead in enumerate(leads):
      if not lead.present:
        continue
      d_rel, v_lead, a_lead = float(lead.dRel), float(lead.vLead), float(lead.aLeadK)
      v_camera, loss = self.camera_speeds(model, i, v_ego)
      if not math.isfinite(d_rel + v_lead + a_lead + v_camera + loss + follow_s):
        return math.inf
      slowest = min(v_lead, v_camera)
      closing, room = max(v_ego - slowest, 0.0), d_rel - (follow_s + FAR_COAST_GAP_MARGIN) * v_lead - STOP_DISTANCE
      if a_lead <= FAR_COAST_A_LEAD or loss >= FAR_COAST_LEAD_LOSS or room <= 0.0 or d_rel <= FAR_COAST_HOLD_TTC * closing:
        return math.inf
      lead_need = closing ** 2 / (2.0 * room)
      speed_doubt |= (slowest < FAR_COAST_MIN_V_LEAD or closing > FAR_COAST_MAX_CLOSING or d_rel <= FAR_COAST_MIN_TTC * closing or
                      lead_need >= FAR_COAST_NEED[1])
      need = max(need, lead_need)
    self.speed_only = speed_doubt
    return math.inf if speed_doubt else need

  def update(self, target: float, leads, model, v_ego: float, follow_s: float, allowed: bool) -> float:
    """allowed: nothing else brakes, stops or warns. Never under target; over it only up to the coast or the light brake."""
    if not math.isfinite(target):
      self.reset()
      return target
    if target >= FAR_COAST_REARM:
      self.quiet_s += self.dt
    else:
      if self.quiet_s >= FAR_COAST_REARM_S:
        self.settle_s = FAR_COAST_SETTLE_S
      self.quiet_s = 0.0
    self.settle_s -= self.dt
    if allowed and not any(lead.present for lead in leads):  # nothing to coast for
      self.gone_s += self.dt
      if self.gone_s > FAR_COAST_GONE_S:
        self.armed, self.good, self.doubts, self.cap = False, 0, 0.0, 0.0
      return target
    self.gone_s = 0.0
    if self.following(leads, float(v_ego)):
      self.reset()
      return target
    try:
      need = self.need(leads, model, float(v_ego), follow_s) if allowed else math.inf
    except (AttributeError, IndexError, TypeError, ValueError):  # no fresh model frame, or one without leads
      need, self.speed_only, allowed = math.inf, False, False
    if need == math.inf:
      self.good, self.doubts = 0, self.doubts + 1.0
      if not allowed or self.doubts >= FAR_COAST_DOUBTS:
        if self.armed or not allowed:
          self.quiet_s = self.settle_s = 0.0
        self.armed, self.cap = False, 0.0
      return max(target, self.cap) if self.armed and self.speed_only else target
    self.good, self.doubts = self.good + 1, max(0.0, self.doubts - FAR_COAST_DOUBT_FADE)
    if not self.armed:
      self.cap = 0.0
      if self.good < FAR_COAST_CONFIRM or max(self.quiet_s - FAR_COAST_REARM_S, self.settle_s) < 0.0:
        return target
      self.armed, self.doubts = True, 0.0
    coast = float(np.interp(v_ego, FAR_COAST_V, FAR_COAST_ACCEL))
    self.cap = min(float(np.interp(need, FAR_COAST_NEED, (coast, FAR_COAST_BRAKE))), self.cap + FAR_COAST_EASE * self.dt)
    return max(target, self.cap)


def owner_follow_s(personality, v_ego: float) -> float:
  """The following time HighwayFollow settles at, without STOP_DISTANCE; inf (no coast) for an unknown personality."""
  target = follow_target(personality, v_ego)
  if not math.isfinite(target):
    return math.inf
  base = _upstream.get_T_FOLLOW(personality)
  return float(np.interp(v_ego, HIGHWAY_FOLLOW_V, (base, min(base, target))))


def cruise_deadband_for(CP):
  """A CruiseDeadband for the Bosch-A Accord with Drive with Load on, else None (nothing is read or changed)."""
  try:
    return CruiseDeadband(True) if cruise_deadband_enabled(CP) else None
  except Exception:  # a CP without the Honda fields is not the Accord
    return None


class LongitudinalPlanner(_upstream.LongitudinalPlanner):
  def __init__(self, CP, *args, **kwargs):
    super().__init__(CP, *args, **kwargs)
    self.cruise_deadband = cruise_deadband_for(CP)  # Drive with Load speed band; None (stock) on other cars
    self.set_speed_factor = set_speed_factor(CP)  # vEgo over true speed; 1.0 on other cars
    self.start_speed_floor = start_speed_floor_enabled(CP)  # crawl floor (floor_start_speed); False elsewhere
    self.braking_start_speed = BrakingStartSpeed(self.dt) if long_tuning_active(CP) else None
    self._frame_sm = None
    self._frame_speed_error = None
    self._frame_set_speed = False  # this frame's v_cruise is the corrected set speed, not a ceiling
    stock_set_cur_state = self.mpc.set_cur_state

    def set_cur_state(v, a):
      # the pinned update() passes v_desired_filter.x; only the MPC's copy is lifted, the filter keeps its stock state
      sm = self._frame_sm
      if self.start_speed_floor and sm is not None:
        v = floor_start_speed(v, sm['carState'].vEgo, sm['radarState'].leadOne)
      if self.braking_start_speed is not None and sm is not None:
        v = self.braking_start_speed.update(v, a, sm['carState'].vEgo, sm['radarState'])
      stock_set_cur_state(v, a)
    self.mpc.set_cur_state = set_cur_state
    self.stopped_lead_shift = None if self.mpc.stopped_lead_shift_m is None else StoppedLeadShift(self.mpc.stopped_lead_shift_m, self.dt)
    if long_tuning_active(CP):
      self.set_speed_assist.fade_lat_bp = SET_SPEED_BEND_LAT
    self.highway_follow = HighwayFollow(self.dt) if long_tuning_active(CP) else None
    stock_mpc_update = self.mpc.update

    def mpc_update(radarstate, personality=log.LongitudinalPersonality.standard, **kwargs):
      # the pinned update() passes follow_seconds only for a lane change; the shorter of the two is used
      sm = self._frame_sm
      if self.highway_follow is not None and sm is not None:
        follow = self.highway_follow.update(radarstate, sm['carState'].vEgo, _upstream.get_T_FOLLOW(personality),
                                            follow_target(personality, sm['carState'].vEgo), sm['carControl'].longActive,
                                            traffic_driving.LOW_FOLLOW_S if self._traffic else None)
        if follow is not None:
          lane_change = kwargs.get('follow_seconds')
          kwargs['follow_seconds'] = follow if lane_change is None else min(follow, lane_change)
      return stock_mpc_update(radarstate, personality=personality, **kwargs)
    self.mpc.update = mpc_update
    self._traffic = False
    self.gap_fill = None
    if self.highway_follow is not None and self.bosch_a_long is not None and traffic_personality.this_car(CP):
      self.gap_fill = traffic_driving.GapFill(self.dt)
      self._fill_share = 0.0
      stock_lead, stock_gate = self.bosch_a_long.lead, self.follow_gate.update

      def lead(**kwargs):
        # one more candidate for the lead plan, only ever above it; the min() with the set speed, every ceiling and a stop stays
        out, sm = stock_lead(**kwargs), self._frame_sm
        blocked = any(kwargs.get(name, True) for name in ('stopping', 'standstill', 'reset_state', 'fcw', 'driver_override'))
        fill, self._fill_share = self.gap_fill.update(sm, self._traffic, min(out, kwargs['target']), float(self.mpc.params[0, 4]),
                                                      _upstream.get_T_FOLLOW(sm['selfdriveState'].personality), blocked)
        if fill is not None:
          return max(out, fill)
        return min(out, traffic_driving.keep_gap(sm, float(self.mpc.params[0, 4]))) if self._traffic and not blocked else out

      def follow_gate(sm, *, a_e2e, a_mpc, **kwargs):
        # behind a gap wider than wanted the lead plan also takes the place of the model's mild request (GapFill)
        floor = stock_gate(sm, a_e2e=a_e2e, a_mpc=a_mpc, **kwargs)
        if self._fill_share <= 0.0 or not a_e2e >= traffic_driving.MODEL_BRAKES or a_mpc <= a_e2e:
          return floor
        mine = a_e2e + self._fill_share * (a_mpc - a_e2e)
        return mine if floor is None else max(floor, mine)
      self.bosch_a_long.lead, self.follow_gate.update = lead, follow_gate
    # the pinned update() asks element 0 of this tuple for the lead paths
    self.hard_lead_paths = None
    if long_tuning_active(CP) and self.bosch_a_model_leads is not None:
      self.hard_lead_paths = human_following.HardLeadPaths(self.mpc.process_lead, NewbornLeadHold())
      self.bosch_a_human = (self.hard_lead_paths, *self.bosch_a_human[1:])
    if self.bosch_a_long is not None and self.bosch_a_model_leads is not None:
      qualified_model_leads = self.bosch_a_human[2]

      def camera_model_leads(sm, now_ns, history=None):
        # the pinned update() asks for it once per frame, before bosch_a_long.lead() and step()
        self.bosch_a_long.camera_model = qualified_model_leads(sm, now_ns, history)
        return self.bosch_a_long.camera_model
      self.bosch_a_human = (*self.bosch_a_human[:2], camera_model_leads, *self.bosch_a_human[3:])
    self.far_coast = None
    if self.start_speed_floor and self.bosch_a_long is not None:  # the Accord hybrid: the coast figures and the controller's coast band are its own
      self.far_coast = FarCoast(self.dt)
      shaped_lead = self.bosch_a_long.lead

      def coast_first_lead(**kwargs):
        # the pinned update() shapes the lead candidate here, after this frame's cruise candidate and before min(candidates)
        target = shaped_lead(**kwargs)
        sm = self._frame_sm
        if sm is None or kwargs['reset_state'] or kwargs['standstill'] or self._traffic:  # Traffic closes in faster: its brake is not eased
          self.far_coast.reset()
          return target
        action, v_ego = sm['modelV2'].action, kwargs['v_ego']
        allowed = bool(not (kwargs['stopping'] or kwargs['fcw'] or self.bosch_a_long.emergency or action.shouldStop or
                            sm['controlsState'].forceDecel) and
                       action.desiredAcceleration > FAR_COAST_OTHER_BRAKE and self.a_cruise > FAR_COAST_OTHER_BRAKE)
        return self.far_coast.update(target, (kwargs['lead_one'], kwargs['lead_two']), self.bosch_a_long.camera_model, v_ego,
                                     owner_follow_s(sm['selfdriveState'].personality, v_ego), allowed)
      self.bosch_a_long.lead = coast_first_lead

  def _dead_zone_error(self, sm, v_cruise, v_ego):
    """cruise_deadband.error for this frame, as the in-tree edit computed it (active outside reset_state)."""
    long_off = sm['controlsState'].longControlState == LongCtrlState.off
    reset_state = long_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    reset_state = reset_state or sm['carState'].vCruise == V_CRUISE_UNSET
    return self.cruise_deadband.error(v_cruise, v_ego, active=not reset_state, dt=self.dt,
                                      v_set=min(sm['carState'].vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS * self.set_speed_factor)

  def update(self, sm, **kwargs):
    # forwards every keyword plannerd passes (cruise_ceiling, stop_plan, stop_room, wheel_coast, ...): the pinned update()
    # gains new ones with each upstream merge, and a fixed list here would crash the planner on the Accord
    self._frame_sm = sm
    if self.gap_fill is not None:
      now_ns = kwargs.get('now_ns')
      self._traffic = traffic_personality.active(sm, time.monotonic_ns() if now_ns is None else now_ns)
    self._frame_speed_error = None
    self._frame_set_speed = False
    if self.bosch_a_long is not None:
      self.bosch_a_long.camera_model = None  # never last frame's
    if self.stopped_lead_shift is not None:
      self.mpc.stopped_lead_shift_m = self.stopped_lead_shift.update(sm['radarState'])
    if self.hard_lead_paths is not None:
      self.hard_lead_paths.frame(sm['radarState'], sm['carState'].aEgo, sm['carState'].vEgo, sm['modelV2'])
    stock_get_cruise_accel = _upstream.get_cruise_accel
    stock_select_cruise_ceiling = _upstream.select_cruise_ceiling

    def select_cruise_ceiling(ceiling, *, driver_v_cruise_kph, driver_cruise_mps, **kwargs):
      # the ceiling is compared with the speed the driver set, so one equal to it still does not bind; only with no ceiling
      # is the corrected set speed handed back, as the frame's v_cruise
      decision = stock_select_cruise_ceiling(ceiling, driver_v_cruise_kph=driver_v_cruise_kph, driver_cruise_mps=driver_cruise_mps,
                                             **kwargs)
      binds = decision.effective_mps is not None and decision.effective_mps < driver_cruise_mps - SAME_SPEED_TOL
      if binds or driver_v_cruise_kph == V_CRUISE_UNSET:
        return decision
      self._frame_set_speed = True
      return CeilingDecision(driver_cruise_mps * self.set_speed_factor, decision.status)

    def get_cruise_accel(e2e, v_cruise, v_ego, *args, **kwargs):
      # one dead-zone step per frame: the engage-init call (jerk_limit=False) reuses the first call's error. The pinned
      # get_cruise_accel clips v_cruise - v_ego (predicted_speed ignored, as the dead zone's own error always was).
      if self._frame_speed_error is None:
        self._frame_speed_error = self._dead_zone_error(self._frame_sm, v_cruise, v_ego)
      kwargs.pop('predicted_speed', None)
      return stock_get_cruise_accel(e2e, self._frame_speed_error + v_ego, v_ego, *args, **kwargs)

    def get_cruise_accel_set_speed(*args, **kwargs):
      # Drive with Load off: the pinned update() drops the predicted speed under a ceiling, and this is not one
      if self._frame_set_speed and not sm['controlsState'].forceDecel and 'predicted_speed' in kwargs:
        kwargs['predicted_speed'] = self.v_desired_filter.x
      return stock_get_cruise_accel(*args, **kwargs)

    try:
      if self.set_speed_factor != 1.0:
        _upstream.select_cruise_ceiling = select_cruise_ceiling
        _upstream.get_cruise_accel = get_cruise_accel_set_speed
      if self.cruise_deadband is not None:
        _upstream.get_cruise_accel = get_cruise_accel  # the pinned update() resolves it at call time; single-threaded
      return super().update(sm, **kwargs)
    finally:
      _upstream.get_cruise_accel = stock_get_cruise_accel
      _upstream.select_cruise_ceiling = stock_select_cruise_ceiling
      self._frame_sm = None
