"""Clear road, the driving model's own plan, Accord: coast instead of a brake request that would slow the car far more than asked.

A brake request on this car has a least effect. 8.5 min of light requests in the owner's logs (2026-12-21..25, above 18 mph): asked
-0.10..0 the car slowed 0.36 m/s^2, asked -0.20..-0.10 0.36, asked -0.30..-0.20 0.39; only from about -0.4 does it follow the
request. The zero-torque glide (20.5 min) slows it by a road load of 0.02..0.17 plus the hill. On a slight descent the brake edge's
force (plan + hill + learned wind, the last one stuck at its floor) passed -0.20 on plans of -0.06, and the edge then held the brake
until the force was back at -0.02: route 0000003c, 12 times in 7 min, 21 mph lost in all.

So the brake waits until the plan is nearer to that least braking than to the glide. Never for a plan of ALWAYS_BRAKE or harder; on
steeper descents the threshold moves up to zero, and a coast that gains SPEED_GAIN under a plan that wants to slow ends in the brake.

Once coasting it goes on until the plan wants more than the glide gives. Without that the gas lookup came back at 100..150 as soon as
the force was over -0.20 again, and the light brakes became gas pulses (replay of the same drive). A coast stands in for a brake
request: the stock edge runs on beside it, and when the coast ends for any other reason (a lead, a stop, an unknown source, a harder
plan) the brake is on if that edge has it on. Only CLEAR_S of clear road lets a request be left out; losing it acts at once."""
import math

import numpy as np

LEAST_BRAKE = 0.37     # m/s^2, what the lightest request gives
ALWAYS_BRAKE = -0.20   # m/s^2, a plan this hard is never held back (the stock edge's threshold on a flat road)
RELEASE_MARGIN = 0.04  # m/s^2, braking ends this far above the on threshold
CLEAR_S = 1.0          # s of clear road before a request may be left out: a lead that drops out for a moment ends no brake
SPEED_GAIN = 0.7       # m/s
GAS_MARGIN = 0.05      # m/s^2, the coast ends when the plan is this far above what the glide gives
# the glide's road load, at or under the measured medians: too low a load only brakes earlier
GLIDE_LOAD_BP = [8.0, 15.0, 28.0]   # m/s
GLIDE_LOAD_V = [0.02, 0.05, 0.09]   # m/s^2

# a present lead (radar or camera) leaves the road clear only when it is this far ahead and not being closed on
CLEAR_GAP_S = 5.0
CLEAR_GAP_M = 60.0
CLEAR_TTC_S = 12.0


def glide_accel(v_ego: float, hill: float) -> float:
  return -hill - float(np.interp(v_ego, GLIDE_LOAD_BP, GLIDE_LOAD_V))


def brake_threshold(v_ego: float, hill: float) -> float:
  """The plan (m/s^2) below which the brake is nearer to it than the glide. hill: g*sin(pitch), positive uphill."""
  return float(np.clip((glide_accel(v_ego, hill) - LEAST_BRAKE) / 2.0, ALWAYS_BRAKE, 0.0))


def coast_instead(plan: float, v_ego: float, hill: float, braking: bool) -> bool:
  """braking: the brake request is on (and past its minimum hold)."""
  return plan > brake_threshold(v_ego, hill) + (RELEASE_MARGIN if braking else 0.0)


def keep_coasting(plan: float, v_ego: float, hill: float) -> bool:
  """A coast that has begun goes on: the plan does not want more than the glide gives. The brake edge decides about braking."""
  return plan <= glide_accel(v_ego, hill) + GAS_MARGIN


def lead_is_clear(d_rel: float, v_rel: float, v_ego: float) -> bool:
  """False for any number that is not finite."""
  return bool(math.isfinite(v_ego) and d_rel > max(CLEAR_GAP_M, CLEAR_GAP_S * v_ego) and (v_rel >= 0.0 or v_rel < 0.0 and d_rel > CLEAR_TTC_S * -v_rel))


COAST, BRAKE, RESTORE, GAS = "coast", "brake", "restore", "gas"
SOURCES = ("e2e", "cruise")  # the model's plan; a cruise plan for a moment, before Drive with Load takes it


class MildCoast:
  """What to do this tick: COAST; or, on the tick a coast ends, BRAKE (a request with its minimum hold), RESTORE (the request it stood
  in for, past its hold), GAS (the stock path has no brake on: the gas ramps in); or None: nothing, the stock path."""
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.on = False
    self.clear_s = 0.0
    self.v_start: float | None = None  # speed at the first coast of a run; a brake in between does not start it anew

  def update(self, driving: bool, clear: bool, source: str | None, handed_over: bool, wanted: bool, braking: bool, plan: float,
             v_ego: float, hill: float, dip: bool = False) -> str | None:
    """driving: long control in its pid state, no pedal. clear: no lead near, no stop planned, fast enough. handed_over: Drive with Load
    has the plan now. wanted: the stock edge has the brake on, or turns it on now (while coasting: the edge that runs beside).
    braking: a request is on now. dip: bosch_lane_change_dip leaves this request out, whatever the thresholds here say."""
    if not driving:
      self.reset()
      return None
    clear = clear and source in SOURCES
    self.clear_s = self.clear_s + self.dt if clear else 0.0
    # the reference holds until the speed is back at it: brakes between coasts cannot walk it up a step at a time
    if not self.on and self.v_start is not None and v_ego <= self.v_start:
      self.v_start = None
    if not self.on:
      if wanted and source == "e2e" and (dip and clear or self.clear_s >= CLEAR_S and self.v_start is None and
                                         coast_instead(plan, v_ego, hill, braking)):
        self.on, self.v_start = True, v_ego
        return COAST
      return None
    self.on = False
    if not clear:
      return RESTORE if wanted else GAS
    if handed_over:
      return GAS
    if wanted and not dip and (not coast_instead(plan, v_ego, hill, False) or v_ego > self.v_start + SPEED_GAIN):
      return BRAKE
    if not keep_coasting(plan, v_ego, hill):
      self.v_start = None
      return GAS
    self.on = True
    return COAST
