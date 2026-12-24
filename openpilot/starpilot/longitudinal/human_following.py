"""HumanFollowing: the MPC lead path follows the model's lead trajectory instead of the aLeadK extrapolation.

Ported from openpilot-radar (ns-bosch-radar-testing, STATUS 62/63/118/120), which follows FrogPilot-Testing
728f65472 `process_lead`. The StarPilot planner calls `install(mpc)` when `enabled_for(CP)`; otherwise StarPilot's own
guarded `build_model_lead_trajectory` stays in place. long_mpc.py is not edited (it is a codegen source). The upstream
planner (upstream/planner.py) has no model-lead input, so it calls `upstream_lead_paths()` and hands the result to its
MPC (same builder, same freshness-qualified model leads).

Differences from StarPilot's builder:
- The model lead counts above LEAD_DETECTION_PROBABILITY (0.35) rather than 0.5.
- No aLeadK < -0.5 or 7 s TTC hand-back. Those guards produced the felt -3.5 m/s^2 peaks on route 24f
  (STATUS 62/63). Only a 2.0 s closing-TTC hand-back to the raw extrapolation is kept (owner, 2026-09-28,
  after a 3.0/2.5/2.0/1.5/1.0 s replay sweep).
- Forward movement is bounded by the distance the lead's speed can cover (x_lead_max).

Kept from StarPilot: the model-horizon freshness check (`lead_horizon_matches` geometry, model_t equality).
A failed check returns None, so the raw extrapolation is used, which is never softer.

Upstream planner on a Bosch-A Honda with the radar: HardLeadPaths (below) stops the model forecast from hiding a hard-braking
radar lead.

Known cost (STATUS 120, replay): later than stock ACC on 0262 379.4 (+1.05 s) and 25e 1002.0 (+0.35 s), where
the model has the lead speeding up while radar aLeadK reads -1 to -2. Replay evidence only; not road-validated.
"""
import math

import numpy as np
from opendbc.car.interfaces import ACCEL_MIN

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_T_IDXS_MODEL, T_DIFFS, T_IDXS
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.starpilot.longitudinal.bosch_a_toggles import vehicle_supported

LEAD_DETECTION_PROBABILITY = 0.35
MAX_CLOSING_TTC = 2.0
MIN_CLOSING_SPEED = 0.75
# Always on for verified Bosch-A Hondas with openpilot longitudinal radar on or off (owner 2026-11-13: no toggle, default
# for all Bosch-A cars; it was an owner toggle, default Off, until then). It also switches HumanAcceleration, which
# shares enabled_for(). The car gate is the only switch.


def enabled_for(CP) -> bool:
  """The car is a Honda with a verified Bosch-A radar and openpilot longitudinal, radar on or off (vision-only shares it;
  owner 2026-11-13: HumanFollowing and HumanAcceleration keep running vision-only)."""
  return vehicle_supported(CP)


def _horizon_matches(model_lead, lead, v_ego, model_v_ego) -> bool:
  """StarPilot's lead_horizon_matches with the 0.35 detection threshold in place of 0.5."""
  try:
    values = tuple(float(value) for value in (model_lead.prob, lead.modelProb, model_lead.x[0], model_lead.y[0],
      model_lead.v[0], lead.dRel, lead.yRel, lead.vLead, v_ego, model_v_ego))
    if not all(math.isfinite(value) for value in values):
      return False
    probability, matched_probability, model_x, model_y, model_v, distance, lateral, speed, ego, model_ego = values
    p_min = LEAD_DETECTION_PROBABILITY
    if not p_min < probability <= 1. or not p_min < matched_probability <= 1. or distance <= 0. or speed < 0.:
      return False
    expected_distance = model_x - RADAR_TO_CAMERA
    expected_speed = ego + model_v - model_ego
    if type(lead.radar) is not bool or type(lead.radarTrackId) is not int:
      return False
    if lead.radar:
      return bool(lead.radarTrackId >= 0 and
        abs(distance - expected_distance) < max(5., .25 * expected_distance) and
        abs(lateral + model_y) < 1. and abs(speed - expected_speed) < 2.)
    return bool(lead.radarTrackId == -1 and abs(distance - expected_distance) <= .001 and
      abs(lateral + model_y) <= .001 and math.isfinite(float(lead.vRel)) and
      abs(float(lead.vRel) - (model_v - model_ego)) <= .001)
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return False


def build_trajectory(model_lead, radar_lead, v_ego, model_v_ego=None):
  """Radar (or vision) dRel/vLead anchor plus the model's future deltas; None selects the raw extrapolation."""
  if model_lead is None or radar_lead is None or not bool(getattr(radar_lead, "present", False)):
    return None
  try:
    model_x = np.asarray(model_lead.x, dtype=np.float64)
    model_v = np.asarray(model_lead.v, dtype=np.float64)
    model_y = np.asarray(model_lead.y, dtype=np.float64)
    model_t = np.asarray(model_lead.t, dtype=np.float64)
  except (AttributeError, TypeError, ValueError):
    return None

  expected_len = len(LEAD_T_IDXS_MODEL)
  if any(value.shape != (expected_len,) for value in (model_x, model_v, model_y, model_t)):
    return None
  if (any(not np.all(np.isfinite(value)) for value in (model_x, model_v, model_y, model_t)) or
      not np.array_equal(model_t, LEAD_T_IDXS_MODEL) or not _horizon_matches(model_lead, radar_lead, v_ego, model_v_ego)):
    return None

  raw_d_rel = float(getattr(radar_lead, "dRel", float("nan")))
  raw_v_lead = float(getattr(radar_lead, "vLead", float("nan")))
  if not np.isfinite(raw_d_rel) or not np.isfinite(raw_v_lead) or not np.isfinite(v_ego):
    return None

  # Urgent closing: hand the lead back to the raw aLeadK extrapolation.
  v_ego = float(v_ego)
  closing = v_ego - raw_v_lead
  if closing > MIN_CLOSING_SPEED and raw_d_rel / closing < MAX_CLOSING_TTC:
    return None

  # The model contributes future deltas only; the current lead distance and speed stay the anchor.
  x_lead_traj = raw_d_rel + (model_x - model_x[0])
  v_lead_traj = raw_v_lead + (model_v - model_v[0])

  # MPC will not converge if an immediate crash is expected: clip to what is still possible to brake for.
  v_lead_0 = v_lead_traj[0]
  min_x_lead = ((v_ego + v_lead_0) / 2.0) * (v_ego - v_lead_0) / (-ACCEL_MIN * 2.0)
  x_lead_traj[0] = max(x_lead_traj[0], min_x_lead)
  v_lead_traj = np.clip(v_lead_traj, 0.0, 1e8)

  x_lead_mpc = np.maximum.accumulate(np.interp(T_IDXS, LEAD_T_IDXS_MODEL, x_lead_traj))
  v_lead_mpc = np.interp(T_IDXS, LEAD_T_IDXS_MODEL, v_lead_traj)

  # Forward movement cannot exceed the distance covered by the corrected speed.
  x_lead_max = x_lead_mpc[0] + np.cumsum(T_DIFFS[1:] * (v_lead_mpc[:-1] + v_lead_mpc[1:]) / 2)
  x_lead_mpc[1:] = np.minimum(x_lead_mpc[1:], x_lead_max)
  return np.column_stack((x_lead_mpc, v_lead_mpc))


def upstream_lead_paths(model, radar_state, v_ego):
  """(path for leadOne, path for leadTwo) for the upstream MPC; None for a lead keeps its raw aLeadK extrapolation.

  `model` must come from long_mpc.qualified_model_leads (the StarPilot planner's freshness check); None gives
  (None, None). Mirrors StarPilot's long_mpc.update pairing: model leadsV3[0] with leadOne, [1] with leadTwo, and
  model_v_ego = model.velocity.x[0]."""
  if model is None:
    return None, None
  try:
    model_leads = getattr(model, 'leadsV3', ())
    velocity = getattr(getattr(model, 'velocity', None), 'x', ())
    model_v_ego = velocity[0] if len(velocity) else None
    return tuple(build_trajectory(model_leads[i] if len(model_leads) > i else None, lead, v_ego, model_v_ego)
                 for i, lead in enumerate((radar_state.leadOne, radar_state.leadTwo)))
  except (AttributeError, IndexError, TypeError, ValueError):
    return None, None


# Hard-braking lead (owner route 00000038--ffd311547d, 2026-12-22): four stops ended 1.6-2.7 m behind a lead that braked at
# -2..-3 m/s^2 to a stop. The path above takes the lead's future from the model alone, and the model expected each one to ease
# off (seg 232 at 34.0 s: 3.2 m/s in 1.7 s against 1.2 m/s from aLeadK). While a radar lead closes and brakes this hard the MPC
# gets the nearer and slower of the two forecasts at every step; it is never softer than the model path alone. Only for a lead
# that is near in time: on that drive the rule also made 23 brakes firmer that already had over 6 s TTC and 1.2 s headway. This
# gate leaves 20 of them and changes none of the stops it is for (closed-loop simulation). TTC alone cannot tell them apart (two of
# those stops started at 23 and 27 s) and as the only gate it made seg 107 brake later and harder.
HARD_LEAD_ACCEL = -1.5       # m/s^2, aLeadK at or below this starts it
HARD_LEAD_ACCEL_EXIT = -1.0  # m/s^2, and it lasts until aLeadK is above this (aLeadK noise around one threshold would chatter)
HARD_LEAD_CLOSING = 0.5      # m/s
HARD_LEAD_CLOSING_EXIT = 0.2  # m/s
HARD_LEAD_TTC = 10.0         # s, time to contact at or under this, or
HARD_LEAD_TTC_EXIT = 14.0    # s
HARD_LEAD_HEADWAY = 2.0      # s, time gap at or under this, or
HARD_LEAD_HEADWAY_EXIT = 2.3  # s
HARD_LEAD_NEAR = 20.0        # m, distance at or under this
HARD_LEAD_NEAR_EXIT = 23.0   # m
HARD_LEAD_FADE_FRAMES = 20   # 1.0 s back to the model path once it ends: the brake is not let off in one step


def nearer_path(path, raw, weight=1.0):
  """path moved toward the elementwise minimum of path and raw (distance and speed) by weight; never farther or faster than path."""
  return path + float(np.clip(weight, 0.0, 1.0)) * (np.minimum(path, raw) - path)


class HardLeadPaths:
  """upstream_lead_paths plus the hard-braking lead rule. frame() once per planner frame, before upstream_lead_paths().

  raw_path(lead): the MPC's own aLeadK extrapolation (LongitudinalMpc.process_lead). hold: a NewbornLeadHold. The upstream
  planner has no newborn bound in front of its MPC, so a new track's converging aLeadK is bounded here before this rule may use
  it. State is per radar track, so a lead moving between leadOne and leadTwo keeps it."""
  def __init__(self, raw_path, hold):
    self.raw_path = raw_path
    self.hold = hold
    self.leads = (None, None)  # this frame's leads with the newborn bound applied
    self.weights: dict[int, float] = {}

  @staticmethod
  def hard(lead, v_ego: float, on: bool) -> bool:
    """A radar lead that closes, brakes hard and is near in time; on: it was on the last frame."""
    closing = float(v_ego) - float(lead.vLead)
    if not (float(lead.aLeadK) <= (HARD_LEAD_ACCEL_EXIT if on else HARD_LEAD_ACCEL) and
            closing > (HARD_LEAD_CLOSING_EXIT if on else HARD_LEAD_CLOSING)):
      return False
    return float(lead.dRel) <= max(closing * (HARD_LEAD_TTC_EXIT if on else HARD_LEAD_TTC),
                                   float(v_ego) * (HARD_LEAD_HEADWAY_EXIT if on else HARD_LEAD_HEADWAY),
                                   HARD_LEAD_NEAR_EXIT if on else HARD_LEAD_NEAR)

  def frame(self, radar_state, a_ego: float, v_ego: float, model_v2=None):
    from openpilot.starpilot.longitudinal.honda_bosch_a_long import bound_newborn_leads
    bounded = bound_newborn_leads(radar_state, a_ego, self.hold, model_v2=model_v2)
    self.leads = (bounded.leadOne, bounded.leadTwo)
    weights = {}
    for lead in self.leads:
      if not (lead.present and lead.radar):
        continue
      track = int(lead.radarTrackId)
      last = self.weights.get(track, 0.0)
      if self.hard(lead, v_ego, last >= 1.0):
        weights[track] = 1.0
      elif last > 0.0:
        weights[track] = max(0.0, last - 1.0 / HARD_LEAD_FADE_FRAMES)
    self.weights = weights  # a track that is no longer a lead is forgotten

  def upstream_lead_paths(self, model, radar_state, v_ego):
    paths = upstream_lead_paths(model, radar_state, v_ego)
    out = []
    for path, lead in zip(paths, self.leads, strict=True):
      weight = self.weights.get(int(lead.radarTrackId), 0.0) if path is not None and lead is not None and lead.present and lead.radar else 0.0
      out.append(nearer_path(path, self.raw_path(lead), weight) if weight > 0.0 else path)
    return tuple(out)


def install(mpc):
  """Route mpc.process_lead through build_trajectory; on None, StarPilot's raw aLeadK extrapolation."""
  base = type(mpc).process_lead

  def process_lead(lead, model_lead=None, *, model_v_ego=None):
    path = build_trajectory(model_lead, lead, mpc.x0[1], model_v_ego)
    # model_lead=None makes StarPilot's builder decline, so base runs the raw extrapolation only.
    return path if path is not None else base(mpc, lead, None, model_v_ego=model_v_ego)

  mpc.process_lead = process_lead
  return mpc
