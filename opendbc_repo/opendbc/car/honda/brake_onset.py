"""Civic Bosch brake-onset overshoot compensation.

The Civic's ACC ECU decelerates past the ACCEL_COMMAND while a brake request is
deepening, then settles back near the command. Evidence (log analysis, limited
road evidence), dongle 11c8fa231c0499ed routes 0d/0e/0f/10/13/1a, 2026-10-24:
  - 45 brake steps (command falling faster than 2 m/s^3): peak aEgo / peak command
    median 1.19 (p25 1.11, p75 1.27), about 0.35 m/s^2 deeper, at every speed band.
  - Steady braking after the 0.2 s lag is near 1.0-1.1, inside pitch uncertainty,
    so this is a transient, not a gain error.
  - Ten flagged brake events at 20 Hz: aEgo(t+0.25 s) ~= u + C*(u_f - LP(u_f)) when
    deepening, u_f = min(u, 0), LP first order. Best fit C 0.4..0.5, tau 1.0..1.5 s.
    RMSE 0.37 -> 0.27 m/s^2, better on every event (e.g. 0f t=774: 0.63 -> 0.44).

The compensation inverts that model, so the predicted decel equals the planner's
command: it only reduces a deepening brake command, never adds braking, and never
touches a release. C is set below the fit so an over-predicted overshoot costs at
most the cap. The relief fades out for commands approaching full braking so a
maximum brake request is always sent as asked.
"""

import math

import numpy as np

from opendbc.car.honda.values import CAR

# Fit C 0.4..0.5; 0.35 keeps a margin toward under-compensation.
OVERSHOOT_GAIN = 0.35
# Fit tau 1.0..1.5 s; the shorter end limits how long a release-then-rebrake keeps relief.
OVERSHOOT_TAU_S = 1.0
# Largest command reduction. The measured step excess median is 0.35 m/s^2.
MAX_RELIEF_MPS2 = 0.5
# Relief is full at or above FADE_START and zero at or below FADE_END (BOSCH_ACCEL_MIN is -3.5).
FADE_START_MPS2 = -3.0
FADE_END_MPS2 = -3.5

# Per-car (gain, tau_s[, max_relief]) calibrations. Unlisted cars keep (OVERSHOOT_GAIN, OVERSHOOT_TAU_S, MAX_RELIEF_MPS2).
# HONDA_ACCORD (owner 2026-12-18; replay of 19 min of lead-following through this class, REPLAY ONLY): gain 0.2 / relief cap 0.3
# removes the frames where a request of -0.35 or deeper was sent more than 0.3 m/s^2 softer (42 -> 0) at the price of a slightly
# harder first touch (onset jerk p95 0.93 -> 1.05); the first-touch ramp (bosch_dwl.lead_soft_start) now owns the softness.
# HONDA_ODYSSEY_5G_MMR: static fit on 5 sustained braking events in route 156aa9e7e57ea4f6/00000009--040a14bfea
# (segs 11, 12, 15, 23, 24; highway >= 18 m/s RMSE 0.220 -> 0.166 m/s^2, all-events RMSE 0.201 -> 0.184 m/s^2;
# peak overshoot 1.43x-2.21x vs Civic 1.19x). MAX_RELIEF_MPS2 = 0.5 and -3.0..-3.5 fade unchanged; static/replay
# only, not road-validated.
BRAKE_ONSET_CALIB = {
  CAR.HONDA_ODYSSEY_5G_MMR: (0.50, 2.0),
  CAR.HONDA_ACCORD: (0.20, 1.0, 0.3),
}


# Relief behind a closing radar lead (route 00000038--ffd311547d seg 232, 2026-12-22: 0.21 m/s^2 on average, 0.29 at most, taken off the brake for 1.5 s
# while the lead braked at -3; the car stopped 2.0 m behind it). Full at the second value of each pair, none at the first,
# the smallest of the three counts. Known only when the caller passes a lead (LeadBrake); without one nothing changes.
LEAD_FADE_CLOSING = 0.5          # m/s
LEAD_FADE_TTC_S = (4.0, 6.0)     # s
LEAD_FADE_ACCEL = (-1.5, -1.0)   # m/s^2, the lead's own accel
LEAD_FADE_REQUEST = (-1.0, -0.6)  # m/s^2, our request
# How fast the share of relief may move: with at most 0.3 m/s^2 of relief (Accord) taking it away adds at most 0.75 m/s^3
LEAD_FADE_OUT_S = 0.4            # s, full to none
LEAD_FADE_IN_S = 1.0             # s, none to full


class LeadBrake:
  """The closing radar lead as the car controller sees it (drive_with_load_caller.lead_brake)."""
  __slots__ = ("closing", "ttc", "a_lead")

  def __init__(self, closing: float, ttc: float, a_lead: float):
    self.closing, self.ttc, self.a_lead = closing, ttc, a_lead


class LeadReliefFade:
  """The share (0..1) of the onset relief to keep; rate limited, so the command never steps when a lead turns urgent."""
  def __init__(self, dt: float):
    self.dt = dt
    self.keep = 1.0

  def update(self, lead: LeadBrake | None, accel: float) -> float:
    want = 1.0
    if lead is not None and lead.closing > LEAD_FADE_CLOSING:
      want = min(float(np.interp(x, bp, (0.0, 1.0))) for x, bp in
                 ((lead.ttc, LEAD_FADE_TTC_S), (lead.a_lead, LEAD_FADE_ACCEL), (accel, LEAD_FADE_REQUEST)))
    if math.isfinite(want):
      self.keep = min(max(want, self.keep - self.dt / LEAD_FADE_OUT_S), self.keep + self.dt / LEAD_FADE_IN_S)
    return self.keep


class BrakeOnsetCompensation:
  def __init__(self, dt: float, gain: float = OVERSHOOT_GAIN, tau_s: float = OVERSHOOT_TAU_S,
               max_relief: float = MAX_RELIEF_MPS2):
    self.gain = gain
    self.max_relief = max_relief
    self.alpha = dt / (tau_s + dt)
    self.reset()

  def reset(self):
    self.state = None
    self.relief = 0.0

  def update(self, accel: float, active: bool, keep: float = 1.0) -> float:
    """keep: the share of the relief to apply (LeadReliefFade)."""
    braking = min(accel, 0.0)
    if not active or self.state is None:
      self.state = braking
      self.relief = 0.0
      return accel

    out = accel
    if braking < self.state:
      k = self.gain * (1.0 - self.alpha)
      inverse = (braking + k * self.state) / (1.0 + k)
      relief = min(inverse - braking, self.max_relief)
      if accel <= FADE_END_MPS2:
        relief = 0.0
      elif accel < FADE_START_MPS2:
        relief *= (accel - FADE_END_MPS2) / (FADE_START_MPS2 - FADE_END_MPS2)
      out = accel + max(relief * keep, 0.0)
    self.relief = out - accel
    # The filter follows what the ECU was actually asked for.
    self.state += self.alpha * (min(out, 0.0) - self.state)
    return out
