"""The driving of the Traffic personality (traffic_personality.py): the following times and GapFill, for bosch_a_upstream.py.
With the other personalities GapFill pushes nothing; in the FULL variant the chosen gap wins over the model's mild request (SHARE_*)."""
import math

import numpy as np

from opendbc.car.honda import bosch_lead_hold
from openpilot.common.constants import CV
from openpilot.starpilot.longitudinal.set_speed_assist.controller import HORIZON_MASK, lateral_accel_ahead, lead_confirmed
from openpilot.starpilot.longitudinal.upstream.mpc import COMFORT_BRAKE, STOP_DISTANCE

LOW_FOLLOW_S = 0.75     # s without the MPC's 6 m, up to 35 mph (Aggressive 1.25): 53 instead of 75 ft at 30 mph
LOW_FOLLOW_V = (3.0, 9.0)  # m/s: the personality's own time below the first, all of the shorter one above the second: it stops where it always did
SHORTEN = 0.15          # s per s
SHORTEN_MPS = 2.0       # m/s, but the gap no faster than this (0.065 s per s at 70 mph): quicker is closing in, which gives the time back
FADE = 0.1              # s per s, how the shorter time goes when Traffic is switched off

FILL_ACCEL_V = [mph * CV.MPH_TO_MS for mph in (25.0, 45.0, 65.0)]
FILL_ACCEL = [1.8, 1.2, 0.8]     # m/s^2, the most it asks for
FILL_MIN_V = (2.0, 4.0)          # m/s, the slower of the two cars: none below, all above. Moving off is the planner's own
FILL_JERK = 2.0                  # m/s^3 up, and down when Traffic is switched off
FILL_GAIN = 0.6                  # 1/s, accel per m/s of missing closing speed
FILL_UNDO = 1.0                  # m/s^2, the slowdown that takes the closing speed off in the room that is left
FILL_LAG_S = 0.8                 # s, closing on until that slowdown is there
FILL_MPC = (0.7, 1.2)            # share of the closing speed at which the MPC itself starts to slow the car, at FILL_MPC_M of excess gap:
FILL_MPC_M = (8.0, 20.0)         # m. Over 1 it brakes lightly; the last metres are left to a coast, which takes off little at 45 mph
FILL_CLOSING = 5.0               # m/s, never closes in faster
FILL_CLOSING_NEAR = 1.4          # m/s, inside the personality's own gap: at 2 HighwayFollow gives the time back
FILL_STEADY_S = 1.0              # s, the same radar lead, not braking, model agreeing, before it starts (again)
FILL_LEAD_BRAKES = (-0.6, -0.3)  # m/s^2, a lead's aLeadK: at or below the first it brakes, until above the second
MODEL_BRAKES = -0.15             # m/s^2, the model's own request: below this it always wins
MILD = (MODEL_BRAKES, 0.0)       # m/s^2, the lower of the model's request and the lead plan's: no push at the first, all of it at the second
MILD_RISE = 0.25                 # 1/s, how fast it comes back: pushing until the model objects, again and again, is a pulse
MODEL_LEAD_SLOWS = 1.5           # m/s, over the model's path for the lead
MODEL_SLOWS = 2.0                # m/s, on the model's own path within 10 s (follow_gate.PLAN_DROP_STOP)
BEND_LAT = (0.8, 1.5)            # m/s^2, all of the push at the first, none at the second
SHORT_M = 1.0                    # m under the wanted gap before keep_gap() asks for anything
SHORT_GAIN = (0.08, 0.3)         # m/s^2 per m short, and per m/s of closing speed
SHORT_MOST = 0.4                 # m/s^2, a light brake. The MPC asks for more by itself
SHARE_RATE = 1.0                 # 1/s up, and down when Traffic is switched off: no step from the model's request to the lead plan's
SHARE_M = 3.0                    # m of excess gap over which the lead plan takes over from the model's mild request
# Not Traffic, and only in the FULL variant (bosch_lead_hold.CLOSE_UP). Owner 2026-12-27: the gap setting wins over the model's "just hold".
# MILD fades that out too: all of it from 0.0 up, little is left at -0.12 (a steady lead is still followed at 1.6-2.5 s), nothing at
# MODEL_BRAKES (the car falls back). In town the model's mild request may be for more than the lead, and it keeps it
SHARE_V = (15.6, 20.0)           # m/s, none of it at the first (35 mph), all of it at the second


class GapFill:
  """Closes a gap wider than wanted behind a radar lead. update() returns (accel, share): the acceleration to raise the lead plan to
  (None: leave it), and how much of the model's mild request the lead plan replaces."""
  def __init__(self, dt: float):
    self.dt = dt
    self.mild = 1.0
    self.reset()

  def reset(self) -> None:
    self.accel = self.share = 0.0
    self.steady_s = 0.0
    self.track = None
    self.braking = False

  def _held_back(self, sm, a_lead_plan: float, blocked: bool) -> float:
    """0 when anything speaks against closing up, up to 1 for all of the push."""
    cs, md, one = sm['carState'], sm['modelV2'], sm['radarState'].leadOne
    leads = [lead for lead in (one, sm['radarState'].leadTwo) if lead.present]
    if blocked or not one.present or not all(lead.radar for lead in leads):
      return 0.0
    v_ego, accel = float(cs.vEgo), [float(lead.aLeadK) for lead in leads]
    vel = np.asarray(md.velocity.x, dtype=float)
    yaw_rate = np.asarray(md.orientationRate.z, dtype=float)
    model_lead = md.leadsV3[0]
    v_model = np.asarray(model_lead.v, dtype=float)
    a_model = float(md.action.desiredAcceleration)
    numbers = (v_ego, *accel, *(float(x) for lead in leads for x in (lead.dRel, lead.vLead)), a_model, a_lead_plan)
    if (len(vel) != len(HORIZON_MASK) or len(yaw_rate) != len(vel) or not len(v_model) or not np.isfinite(vel).all() or
        not np.isfinite(yaw_rate).all() or not np.isfinite(v_model).all() or not all(math.isfinite(x) for x in numbers)):
      return 0.0
    self.braking = min(accel) <= FILL_LEAD_BRAKES[1 if self.braking else 0]
    self.mild = min(self.mild + MILD_RISE * self.dt, float(np.interp(min(a_model, a_lead_plan), MILD, (0.0, 1.0))))
    if (self.braking or md.action.shouldStop or md.meta.hardBrakePredicted or a_model < MODEL_BRAKES or a_lead_plan < MODEL_BRAKES or
        cs.gasPressed or cs.brakePressed or getattr(cs, 'stockFcw', False) or getattr(cs, 'stockAeb', False) or
        not lead_confirmed(sm, one) or v_model[0] - v_model.min() > MODEL_LEAD_SLOWS or
        v_ego - float(vel[HORIZON_MASK].min()) > MODEL_SLOWS):
      return 0.0
    bend = lateral_accel_ahead(vel, yaw_rate, v_ego, float(sm['controlsState'].curvature) * v_ego ** 2)
    return float(self.mild * np.interp(bend, BEND_LAT, (1.0, 0.0)) *
                 np.interp(min(v_ego, *(float(lead.vLead) for lead in leads)), FILL_MIN_V, (0.0, 1.0)))

  def update(self, sm, on: bool, a_lead_plan: float, follow_s: float, base_s: float, blocked: bool) -> tuple[float | None, float]:
    """follow_s: the time the MPC follows at now; base_s: the personality's own."""
    try:
      room = self._held_back(sm, a_lead_plan, blocked)
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
      room = 0.0
    if room <= 0.0 or not math.isfinite(follow_s):
      braking = self.braking
      self.reset()
      self.braking = braking
      return None, 0.0
    lead = sm['radarState'].leadOne
    if lead.radarTrackId != self.track:
      self.track, self.steady_s, self.accel, self.share = lead.radarTrackId, 0.0, 0.0, 0.0
    self.steady_s = min(self.steady_s + self.dt, FILL_STEADY_S)
    v_ego, v_lead, d_rel = float(sm['carState'].vEgo), float(lead.vLead), float(lead.dRel)
    closing, v = v_ego - v_lead, max(v_ego, v_lead)
    excess = d_rel - STOP_DISTANCE - follow_s * v - FILL_LAG_S * max(closing, 0.0)
    outside = d_rel - STOP_DISTANCE - max(base_s, follow_s) * v - FILL_LAG_S * max(closing, 0.0)
    want = 0.0
    # the MPC wants (v_ego^2 - v_lead^2) / (2 COMFORT_BRAKE) of room for a closing speed
    mpc_closing = float(np.interp(excess, FILL_MPC_M, FILL_MPC)) * 2.0 * COMFORT_BRAKE * excess / max(v_ego + v_lead, 1.0)
    if on and self.steady_s >= FILL_STEADY_S - 1e-6 and excess > 0.0:
      wanted_closing = min(math.sqrt(2.0 * FILL_UNDO * excess), mpc_closing,
                           FILL_CLOSING_NEAR + math.sqrt(2.0 * FILL_UNDO * max(outside, 0.0)), FILL_CLOSING)
      want = room * min(max(FILL_GAIN * (wanted_closing - closing), 0.0), float(np.interp(v_ego, FILL_ACCEL_V, FILL_ACCEL)))
    if want > self.accel:
      # up from what the plan asks anyway, at a bounded rate
      self.accel = min(want, max(self.accel, min(a_lead_plan, want)) + FILL_JERK * self.dt)
    else:
      self.accel = want if on else max(want, self.accel - FILL_JERK * self.dt)
    share = min(excess / SHARE_M, 1.0) if self.steady_s >= FILL_STEADY_S - 1e-6 and excess > 0.0 else 0.0
    if not on:
      share = max(share * float(np.interp(v_ego, SHARE_V, (0.0, 1.0))) if bosch_lead_hold.CLOSE_UP else 0.0, self.share - SHARE_RATE * self.dt)
    self.share = min(share, self.share + SHARE_RATE * self.dt)
    return (self.accel if self.accel > 0.0 else None), room * self.share


def keep_gap(sm, follow_s: float) -> float:
  """At most this acceleration (0 or a light slowdown, inf: no say) while the car drifts closer than wanted. Outside the
  steady lead hold nothing else corrects a gas that is a little too much; the MPC alone asks for too little to be felt until it is metres short."""
  lead, v_ego = sm['radarState'].leadOne, float(sm['carState'].vEgo)
  if not lead.present:
    return math.inf
  short = STOP_DISTANCE + follow_s * v_ego - float(lead.dRel) - SHORT_M
  accel = -SHORT_GAIN[0] * short - SHORT_GAIN[1] * (v_ego - float(lead.vLead))
  if not (short > 0.0 and accel < 0.0):  # also for a NaN
    return math.inf
  return max(accel, -SHORT_MOST) * float(np.interp(v_ego, LOW_FOLLOW_V, (0.0, 1.0)))
