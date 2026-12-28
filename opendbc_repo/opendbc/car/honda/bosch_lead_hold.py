"""Steady throttle behind a lead (Drive with Load, Bosch-A Accord): hold one gas position that keeps the speed instead of pulsing
between the glide gas and a push.

Route 00000038--ffd311547d, 90 min over 20 m/s: the lead-following coast band can only send the glide gas (20) or about 190 and
up, but the car needs about 85-150 to hold its speed, so it switched between coasting, pushing and braking 10 times a minute.
While the lead drives steadily the foot stays still here:
  - the held gas is the gas that holds this speed on this grade (a slow grade estimate), plus a small trim toward the lead's
    speed and the planner's gap. It stays put until the wanted gas is HOLD_STILL away, then moves slowly.
  - the gas also stays under Drive with Load's cap while the lead is what holds the car back (cap_share).
  - it lets go on the same frame for anything that may need the brake: the source's own band brakes, a plan under
    HOLD_PLAN_MIN, a short time to contact or time gap, a braking lead, a closing speed or a speed error past the band.
  - outside the hold, a plan of zero or more (or one no lower than HOLD_PLAN_MIN behind a lead that is not closing) gets the same gas
    map plus the plan, so the gas is continuous there too. Any other plan gets the coast band's glide, as without the hold.
It never requests or delays a brake: the caller (bosch_longitudinal) runs the source's band first, with that source's own brake
threshold, and asks for a held gas only when that band is not braking. No lead, or a missing or stale one, is no hold.
Simulation of that drive through the real planner and controller only (numpy MPC, fitted car model); never driven.
Under 45 mph: see LOW_SPEED."""
import math

import numpy as np

from opendbc.car.honda.bosch_dwl import GLIDE_GAS, GLIDE_GAS_RAMP, HOLD_GAS_BP, HOLD_GAS_V, KICKOUT_SHARE, MPH, kickout_gas
from opendbc.car.honda.bosch_mild_brake import glide_accel

# The gas that holds the speed on a flat road is the open road's table (bosch_dwl.HOLD_GAS_V, from a car model) less this: a second
# fit of the same drive, from 20 s windows, was 10-19 units lower (95 / 116 / 138 at 29 / 32 / 35 m/s), and behind a lead too little gas
# only opens the gap. The car had held 90-160 for only 34 s of that drive, so both are interpolated, not observed.
LEAD_GAS_LESS = 15.0
GAS_PER_ACCEL = 455.0  # gas units per m/s^2 (same fit, gas 60-240)
GAS_PER_HILL = 380.0   # and per m/s^2 of hill term: the fit felt 0.84 of the pitch's grade; 1 % is about 37 units
HOLD_GAS_MAX = 1600.0  # end of the gas lookup

HOLD_MIN_SPEED = 9.5       # m/s; stop-and-go is not for a held gas
HOLD_MIN_SPEED_IN = 10.0
HOLD_BAND = 3.0 * MPH      # m/s off the lead's speed (or the set speed, the lower one)
HOLD_BAND_IN = 0.8 * HOLD_BAND
# m/s^2, the planner's request. At -0.10 the gas stayed on where the car without a hold already coasted: a little closer at times
HOLD_PLAN_MIN = -0.06
HOLD_PLAN_MIN_IN = -0.03
HOLD_PLAN_MAX = 0.40       # more than this is a real speed-up, not a trim
HOLD_PLAN_MAX_IN = 0.32
HOLD_MIN_TTC = 15.0        # s
HOLD_MIN_TIME_GAP = 1.2    # s
HOLD_LEAD_ACCEL = -0.5     # m/s^2, the lead's own accel (aLeadK)
HOLD_LEAD_ACCEL_IN = -0.4
HOLD_CLOSING = 3.0 * MPH   # m/s
HOLD_CLOSING_IN = 1.0
HOLD_SETTLE_S = 0.3        # s the entry conditions last before the gas is held

HOLD_HILL_TAU = 1.5        # s
HOLD_LEAD_TAU = 2.0        # s, the lead's speed
HOLD_SPEED_GAIN = 0.06     # m/s^2 per m/s off the lead's speed
# The planner's own request is the gap error. A small share of a positive one keeps the gap from growing until HOLD_PLAN_MAX and a push
# (once a minute behind a perfectly steady lead); more of it, or a negative one, followed closer in the simulation
HOLD_PLAN_GAIN = 0.15
HOLD_PLAN_TAU = 4.0        # s
HOLD_TRIM_MAX = 0.12       # m/s^2
HOLD_STILL = 15.0          # gas units the wanted gas may differ before the foot moves (it stops within HOLD_STILL_END)
HOLD_STILL_END = 3.0
HOLD_SLEW = 10.0           # gas units per s while it moves; a large error (a crest, a long hill) is closed in HOLD_CATCH_UP_S
HOLD_CATCH_UP_S = 3.0
HOLD_GAS_RISE = 100.0      # gas units per s (0.2 m/s^3) into the hold and on the map; GLIDE_GAS_RAMP down, and up for a real speed-up
# Under 45 mph (owner 2026-12-24: the same pulsing there). The highway's slow foot carried a climb's gas over the crest, came up on the
# lead and braked all the way down; so here the foot follows the hill as it comes, is off early over a crest, and a slow trim finds
# the level: two fits disagree about it (62 and 124 units at 20 m/s). Fit of 5690 samples at 20-45 mph. All of it fades out over
# LOW_SPEED: from 23 m/s on the hold is the highway's. SIMULATED ONLY.
LOW_SPEED = (20.0, 23.0)   # m/s
LOW_GAS_BP = [11.0, 15.6, 20.0]
LOW_GAS_V = [100.0, 105.0, 105.0]
LOW_GAS_PER_HILL = 440.0
LOW_GAS_PER_DESCENT = 700.0  # downhill the foot comes off early, before the car runs up on the lead
LOW_HILL_TAU = 1.0         # s
LOW_CREST_TAU = 0.3        # s: a hill that falls away faster than LOW_HILL_TAU follows it is a crest,
LOW_CREST_GAIN = 2.0       # and that difference counts this much on top
# m/s^2: it rests where the planner would still close up a little, 2.1 s back at 42 mph, 2.6 at 25
LOW_PLAN_REST = 0.18
LOW_MAP_PER_ACCEL = 530.0  # GAS_PER_ACCEL of a real speed-up, so that pulling away is not slower than without the hold
LOW_PULL_AWAY = (1.0, 2.0) # m/s the lead is faster: from none to all of it
LOW_SPEED_GAIN = 0.15      # HOLD_SPEED_GAIN here: a car that needs more gas than the table must not fall back until the plan pushes
LOW_SLEW = 100.0           # gas units per s up: a 6 % ramp needs 260 more
LOW_SLEW_DOWN = 150.0      # and down
LOW_STILL = 12.0           # gas units
LOW_LEVEL_TAU = 12.0       # s
LOW_LEVEL_MAX = 60.0       # gas units
LOW_CUT_PLAN = -0.10       # m/s^2: a model's plan under this cuts the gas at once, a milder one lets it ramp off
# Load cap (owner: the loss that matters is the engine kicking out of direct drive at the high end; all 48 kickouts of that drive were
# on lead and e2e plans). Behind a lead the gas stays under Drive with Load's own cap (bosch_dwl.load_cap: 85-95 % of the learned
# declutch force), which only opens the gap. It fades out over these ranges where the lead no longer holds the car back (it pulls
# away, or is far ahead), so following traffic up to speed is not held back for long, and below highway speed. No radar lead: no cap.
# The cap is a force; the gas for it comes from this file's own map (cap_gas), not from the lookup: the lookup's gas for one force
# follows the learned gas factor (0.3-0.85 over that drive), and with it the time past kickout went 3.4 -> 6.9 min, no better than no cap
CAP_PULL_AWAY = (2.0, 3.0)  # m/s the lead is faster
CAP_TIME_GAP = (2.5, 3.0)   # s
CAP_SPEED = (20.0, 22.0)    # m/s
CAP_WIND_FACTOR = 0.1       # the wind factor this car had saved when its declutch force was measured; a fresh install starts at 1.0
# The variant for Relaxed, Standard and Aggressive; Traffic drives the same with both.
#   False = CALM: the hold matches the lead's speed as before, only a descent takes the gas off (hill_share). Never more gas than before.
#   True  = FULL: it also closes up to the chosen gap and holds it (CLOSE_*), and the gap wins over the model's mild request
#           (traffic_driving.SHARE_V). Being closer costs contacts when the lead brakes at 4 m/s^2 or harder.
CLOSE_UP = False
# Closing up to the chosen gap (FollowLead.gap_m; None: as without it). Route 00000045, 2026-12-27: 0.9 s was chosen and the car sat at
# 1.7-2.5 s, because the hold only matched the lead's speed and passed 15 % of the plan. Now the foot aims at the lead's speed plus a
# closing speed that fades with the room that is left, so the last bit is a lifted foot and not a brake, and then at the lead's speed.
# This aim also limits the plan's push: a plan of +0.7 down a 3 % hill ended in a brake 3 s later. Traffic (quick) does the same faster,
# without the load cap: with no hold of its own it braked 22 times in 80 s behind a perfectly steady car on a 2.5 % descent.
# Every exit of the hold stays, but the short time gap follows the chosen one. SIMULATED ONLY.
# A light brake on a descent is never left out for a coast: every such rule tried either did nothing or met a braking lead faster.
CLOSE_SPEED = 0.9          # m/s over the lead's speed at most (owner: about 2 mph)
CLOSE_SPEED_QUICK = 1.8
CLOSE_ROOM_V = (23.0, 26.0)
CLOSE_ROOM = (1.0, 0.0)
CLOSE_FADE = 2.0           # closing speed per second of excess gap. Over 2.5 the MPC itself starts to brake for it (v^2 / 5)
CLOSE_OPEN = 0.6           # m/s, the most it falls back by when nearer than chosen
CLOSE_GAIN = 0.2           # m/s^2 per m/s
CLOSE_GAIN_QUICK = 0.3
CLOSE_BEHIND = 0.3         # on top, for each m/s under the lead's own speed
CLOSE_TRIM_MAX = 0.35      # m/s^2 of gas over the lead's speed inside the hold
CLOSE_PLAN = (-0.05, 0.03) # m/s^2, the low-passed plan: no closing up at the first, all of it at the second
CLOSE_FAR = (2.5, 3.5)     # s: from here on the plan speeds the car up as before, all of it at the second
CLOSE_NEAR = 0.85          # share of the chosen gap under which there is no hold
# s. Nearer than HOLD_MIN_TIME_GAP the hold was off, and with it the load cap. Same drive, seg 36, 0.9 s chosen, 3-4 % climb: the owner liked
# the steady 1.0-1.1 s there; it took 380 gas, and under the cap (270) the replay fell back to 1.9 s
CLOSE_CAP = (HOLD_MIN_TIME_GAP, HOLD_MIN_TIME_GAP + 0.2)
CLOSE_LEVEL_MAX = 60.0     # gas units, what the table may be off by
CLOSE_HILL = (0.11, 0.16)    # m/s^2 the car gains with the foot off: from the second on the hill closes the gap and the gas is the glide's,
CLOSE_HILL_AWAY = (0.0, 0.4)  # unless the lead is this much faster (m/s). From (1, 2) on a 2 % hill the gap opened for 30 s, 1.5 -> 2.1 s
# a lead that jumps this much between two frames is another car
NEW_LEAD_DISTANCE = 4.0    # m
NEW_LEAD_SPEED = 3.0       # m/s


class FollowLead:
  """The radar lead being followed (drive_with_load_caller.follow_lead). Distance, closing speed, time to contact and lead accel
  are the worst of both leads; v_lead is the first one's. gap_m: the distance the driver chose, None: not known; quick: Traffic."""
  __slots__ = ("d_rel", "v_lead", "closing", "ttc", "a_lead", "gap_m", "quick")

  def __init__(self, d_rel: float, v_lead: float, closing: float, ttc: float, a_lead: float, gap_m: float | None = None, quick: bool = False):
    self.d_rel, self.v_lead, self.closing, self.ttc, self.a_lead = d_rel, v_lead, closing, ttc, a_lead
    self.gap_m, self.quick = gap_m, quick


def low_share(v_ego: float) -> float:
  """1 under 45 mph, 0 from 51 mph."""
  return float(np.interp(v_ego, LOW_SPEED, (1.0, 0.0)))


def _mix(share: float, low: float, high: float) -> float:
  return high if share == 0.0 else high + share * (low - high)


def flat_gas(v_ego: float) -> float:
  """The gas that holds this speed on a flat road behind a lead."""
  high = float(np.interp(v_ego, HOLD_GAS_BP, HOLD_GAS_V)) - LEAD_GAS_LESS
  return _mix(low_share(v_ego), float(np.interp(v_ego, LOW_GAS_BP, LOW_GAS_V)), high)


def cap_gas(v_ego: float, cap: float, wind_brake: float) -> float:
  """The gas at the load cap (net force, m/s^2) whatever the learned factors are, and never over the measured kickout.
  wind_brake: the model's full wind at this speed."""
  return float(np.clip(flat_gas(v_ego) + GAS_PER_ACCEL * (cap - CAP_WIND_FACTOR * wind_brake), GLIDE_GAS, KICKOUT_SHARE * kickout_gas(v_ego)))


def lead_slows(lead: FollowLead | None, v_ego: float) -> bool:
  """The car ahead brakes, or closes in within CAP_TIME_GAP: no time to press the gas further. A far one that closes slowly does not
  count: the plan may speed the car up to it."""
  return lead is not None and (lead.a_lead < HOLD_LEAD_ACCEL or lead.closing > 0.0 and lead.d_rel < CAP_TIME_GAP[0] * v_ego)


def cap_share(lead: FollowLead, v_ego: float) -> float:
  """How much of the load cap applies behind this lead: 1 all of it, 0 none."""
  return float(min(np.interp(-lead.closing, CAP_PULL_AWAY, (1.0, 0.0)), np.interp(lead.d_rel / max(v_ego, 1.0), CAP_TIME_GAP, (1.0, 0.0)),
                   np.interp(v_ego, CAP_SPEED, (0.0, 1.0))))


def close_speed(lead: FollowLead, v_ego: float) -> float:
  """m/s over the lead's speed that fits the room left to the chosen gap; under 0: nearer than chosen."""
  room = float(np.interp(v_ego, CLOSE_ROOM_V, CLOSE_ROOM)) if lead.quick else 0.0
  return float(np.clip(CLOSE_FADE * (lead.d_rel - lead.gap_m - room) / max(v_ego, HOLD_MIN_SPEED), -CLOSE_OPEN, CLOSE_SPEED_QUICK if lead.quick else CLOSE_SPEED))


def hill_share(lead: FollowLead, v_ego: float, hill: float) -> float:
  """How much the hill closes the gap by itself: 1 the foot is off, 0 it counts like any other hill."""
  return float(min(np.interp(glide_accel(v_ego, hill), CLOSE_HILL, (0.0, 1.0)), np.interp(-lead.closing, CLOSE_HILL_AWAY, (1.0, 0.0)),
                   np.interp(lead.d_rel / max(v_ego, 1.0), CLOSE_FAR, (1.0, 0.0))))


class LeadHold:
  def __init__(self, dt: float):
    self.dt = dt
    self.level = 0.0  # what the low-speed table is off by, gas units: the car and the load, so a brake does not reset it
    self.reset()

  def reset(self):
    self.holding = False  # the gas is held (False with a gas returned: the map plus the plan)
    self.moving = False   # the held gas is on its way to the wanted one
    self.foot = 0.0
    self.settle_s = 0.0
    self.low = 0.0        # low_share of this frame
    self.level_share = 0.0  # how much of the level counts: low, or all of it when closing up to a known gap
    self.hill = None      # low-passed hill term
    self.hill_now = None  # and the quick one of LOW_CREST_TAU
    self.plan = None      # low-passed planner request
    self.v_lead = None    # low-passed lead speed
    self.last_lead = None
    self.cap_gas = HOLD_GAS_MAX  # the gas at the load cap, and how much of the cap applies (cap_share)
    self.cap_share = 0.0
    self.hill_share = 0.0  # how much of the gas over the glide's a descent takes off (hill_share)

  def _low_pass(self, state: float | None, x: float, tau: float) -> float:
    return x if state is None else state + (x - state) * self.dt / (tau + self.dt)

  def _see_lead(self, lead: FollowLead):
    last, self.last_lead = self.last_lead, lead
    if last is None or abs(lead.d_rel - last.d_rel) > NEW_LEAD_DISTANCE or abs(lead.v_lead - last.v_lead) > NEW_LEAD_SPEED:
      self.v_lead, self.holding, self.settle_s = None, False, 0.0
    self.v_lead = self._low_pass(self.v_lead, lead.v_lead, HOLD_LEAD_TAU)

  def _hill_gas(self) -> float:
    if self.low == 0.0:
      return GAS_PER_HILL * self.hill
    hill = self.hill + LOW_CREST_GAIN * min(self.hill_now - self.hill, 0.0)
    return _mix(self.low, (LOW_GAS_PER_HILL if hill > 0.0 else LOW_GAS_PER_DESCENT) * hill, GAS_PER_HILL * self.hill)

  def _gas(self, accel: float, v_ego: float) -> float:
    gas = (flat_gas(v_ego) + self.level_share * self.level + self._hill_gas() +
           GAS_PER_ACCEL * accel)
    gas -= self.cap_share * max(gas - self.cap_gas, 0.0)
    gas -= self.hill_share * max(gas - GLIDE_GAS, 0.0)
    return float(np.clip(gas, GLIDE_GAS, HOLD_GAS_MAX))

  def _ramped(self, gas: float, last_gas: float, rise: float = HOLD_GAS_RISE) -> float:
    last_gas = max(0.0, last_gas)  # in this order a NaN is dropped, not passed on for ever
    return float(np.clip(gas, last_gas - GLIDE_GAS_RAMP * self.dt, last_gas + rise * self.dt))

  def update(self, plan_accel: float, v_ego: float, v_set: float, hill: float, lead: FollowLead | None, last_gas: float,
             cap_gas: float = HOLD_GAS_MAX) -> float | None:
    """The gas for this frame, or None: the source's own path drives. plan_accel: the planner's request; hill: the hill term
    (m/s^2, uphill positive); last_gas: the gas of the last frame, which this one starts from; cap_gas: the gas at the load cap."""
    if not math.isfinite(plan_accel + v_ego + v_set + hill):
      self.reset()  # one bad number must not stay in the filters
      return None
    self.low = low_share(v_ego)
    self.hill = self._low_pass(self.hill, hill, _mix(self.low, LOW_HILL_TAU, HOLD_HILL_TAU))
    self.hill_now = self._low_pass(self.hill_now, hill, LOW_CREST_TAU)
    self.plan = self._low_pass(self.plan, plan_accel, HOLD_PLAN_TAU)
    if lead is None or v_ego < HOLD_MIN_SPEED:
      self.holding, self.settle_s, self.last_lead, self.v_lead = False, 0.0, None, None
      return None
    self._see_lead(lead)
    chosen = lead.gap_m is not None
    closes = chosen and (CLOSE_UP or lead.quick)  # else CALM, or no known gap
    self.level_share = 1.0 if closes else self.low
    self.cap_gas, self.cap_share = cap_gas, 0.0 if lead.quick else cap_share(lead, v_ego)
    if closes:
      self.cap_share *= float(np.interp(lead.d_rel / v_ego, CLOSE_CAP, (0.0, 1.0)))
    near = min(HOLD_MIN_TIME_GAP * v_ego, CLOSE_NEAR * lead.gap_m) if closes else HOLD_MIN_TIME_GAP * v_ego
    max_closing = max(HOLD_CLOSING, CLOSE_SPEED_QUICK + 0.4) if lead.quick else HOLD_CLOSING
    if (lead.ttc < HOLD_MIN_TTC or lead.d_rel < near or lead.closing > max_closing or
        lead.a_lead < HOLD_LEAD_ACCEL):
      self.holding, self.settle_s = False, 0.0
      return None

    speed_error = min(self.v_lead, v_set) - v_ego
    self.hill_share = hill_share(lead, v_ego, self.hill) if chosen else 0.0
    if closes:
      up = float(np.interp(self.plan, CLOSE_PLAN, (0.0, 1.0)))
      close = close_speed(lead, v_ego)
      aim = (CLOSE_GAIN_QUICK if lead.quick else CLOSE_GAIN) * (min(self.v_lead + (up * close if close > 0.0 else close), v_set) - v_ego)
      aim += CLOSE_BEHIND * max(speed_error, 0.0)
      if plan_accel > 0.0:
        far = float(np.interp(lead.d_rel / max(v_ego, 1.0), CLOSE_FAR, (0.0, 1.0)))
        plan_accel = min(plan_accel, max(aim, 0.0) + far * plan_accel)
    if self.holding:
      self.holding = HOLD_PLAN_MIN <= plan_accel <= HOLD_PLAN_MAX and abs(speed_error) <= HOLD_BAND
    # adding gas for a negative plan behind a closing lead is the glide's job, so a hold never starts there
    closing_down = plan_accel < 0.0 and lead.closing > (max(close, 0.0) if closes else 0.0)
    gap_plan = _mix(self.low, self.plan - LOW_PLAN_REST, max(self.plan, 0.0))
    trim = _mix(self.low, LOW_SPEED_GAIN, HOLD_SPEED_GAIN) * speed_error + HOLD_PLAN_GAIN * gap_plan
    if closes:
      trim = min(aim, CLOSE_TRIM_MAX)
    wanted = self._gas(float(np.clip(trim, -HOLD_TRIM_MAX, CLOSE_TRIM_MAX if closes else HOLD_TRIM_MAX)), v_ego)
    if not self.holding:
      ready = (HOLD_PLAN_MIN_IN <= plan_accel <= HOLD_PLAN_MAX_IN and abs(speed_error) <= HOLD_BAND_IN and not closing_down and
               lead.closing <= max(HOLD_CLOSING_IN, max_closing - 0.3 if closes else 0.0) and lead.a_lead >= HOLD_LEAD_ACCEL_IN and v_ego >= HOLD_MIN_SPEED_IN)
      self.settle_s = self.settle_s + self.dt if ready else 0.0
      if self.settle_s < HOLD_SETTLE_S:
        if closing_down or plan_accel < HOLD_PLAN_MIN:
          return None
        # more gas for the same plan behind a lead that pulls away at low speed: getting up to speed must not be slower than on the lookup
        speed_up = self.low * float(np.interp(-lead.closing, LOW_PULL_AWAY, (0.0, 1.0))) if plan_accel > 0.0 else 0.0
        asked = plan_accel * _mix(speed_up, LOW_MAP_PER_ACCEL, GAS_PER_ACCEL) / GAS_PER_ACCEL
        return self._ramped(self._gas(asked, v_ego), last_gas, HOLD_GAS_RISE if plan_accel <= HOLD_PLAN_MAX and not lead.quick else GLIDE_GAS_RAMP)
      self.holding, self.moving, self.settle_s, self.foot = True, False, 0.0, wanted
    # the level is wrong only when the speed and the gap say the same: right after a push or a hill they do not
    if closes:
      # not while a limit or a descent holds the gas back, nor on the way up to the lead's speed: that is not the table's error
      if GLIDE_GAS < wanted < (HOLD_GAS_MAX if self.cap_share == 0.0 else self.cap_gas) and abs(trim) < HOLD_TRIM_MAX and glide_accel(v_ego, self.hill) < 0.0:
        self.level = float(np.clip(self.level + GAS_PER_ACCEL * trim * self.dt / LOW_LEVEL_TAU, -CLOSE_LEVEL_MAX, CLOSE_LEVEL_MAX))
    elif self.low > 0.0 and GLIDE_GAS < wanted < HOLD_GAS_MAX and speed_error * gap_plan > 0.0:
      self.level = float(np.clip(self.level + GAS_PER_ACCEL * trim * self.low * self.dt / LOW_LEVEL_TAU, -LOW_LEVEL_MAX, LOW_LEVEL_MAX))
    error = wanted - self.foot
    if abs(error) > _mix(self.low, LOW_STILL, HOLD_STILL) or self.low > 0.0 and wanted <= GLIDE_GAS < self.foot:
      self.moving = True
    elif abs(error) < HOLD_STILL_END:
      self.moving = False
    if self.moving:
      step = max(_mix(self.low, LOW_SLEW if error > 0.0 else LOW_SLEW_DOWN, HOLD_SLEW), abs(error) / HOLD_CATCH_UP_S) * self.dt
      self.foot += float(np.clip(error, -step, step))
    return self._ramped(self.foot, last_gas)
