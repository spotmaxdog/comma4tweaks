"""Cruise speed dead zone for Drive with Load (opendbc/car/honda/bosch_coast.py): the planner's cruise speed error.

get_cruise_accel asks 1 m/s^2 per 1 m/s of speed error (route 00000005--252bea28c6: -1.02 * overspeed, residual
+-0.03), so the plan crosses zero at every small drift and the car trades gas for brake around the set speed. With the
dead zone the cruise candidate asks nothing inside the car controller's own speed band (bosch_coast.band_for: the city
band, or above 55 mph set the highway band of the chosen profile), so the car holds its load and the speed drifts.
Outside it the request is graduated, never a step:

  inside the band (v_set - band.below .. v_set + band.above)  0: no cruise accel either way
  below the band          RECOVER_GAIN * the error to the set speed, until the speed is back to the band middle
  above the band          OVERSPEED_GAIN * the overspeed beyond the band, no deeper than OVERSPEED_MAX_DECEL
  both                    the request builds by at most RAMP_RATE per second and falls back toward 0 at once

get_cruise_accel uses the returned value as its accel target (gain 1), so these values are m/s^2 targets; its own clip
and jerk limit still apply after them.

Only the cruise candidate changes: the lead MPC, curve and speed-limit ceilings and experimental mode stay as they were,
and the planner still takes the lowest candidate, so any lead or curve braking passes through untouched and is never
slowed by the ramp here.
"""
from opendbc.car.honda.bosch_coast import DEADBAND_OVERSPEED_GAIN, DEADBAND_OVERSPEED_MAX_DECEL, MIN_SPEED, band_for
from opendbc.car.honda.bosch_longitudinal import bosch_a_harness
from opendbc.car.honda.values import CAR
from openpilot.starpilot.car.honda.longitudinal import DRIVE_WITH_LOAD_FLAG, read_drive_with_load

# m/s^2 per m/s. Recover aims at the set speed but ends at the band middle, so it still asks something there and
# crosses it (aimed at the middle it would only approach it and never end). City band: 0.4 at the band bottom
# (1.0 m/s under), 0.08 at the middle. Highway narrow band: 0.89 at 5 mph under, 0.18 at the middle; wide: 1.25 at
# 7 mph under. get_cruise_accel clips at about 0.72-0.75 at 65-70 mph (get_max_accel), and on the Bosch-A Accord the
# HumanAcceleration cap (relaxed/standard) holds the planner's output to about 0.58 there.
RECOVER_GAIN = 0.4
# Above the band: 0.5 per m/s past the edge (0.5 m/s past asks -0.25), never deeper than 0.45 so the over-speed hold
# stays regen. Shared with the car side (bosch_coast.py), which glides any plan within 0.1 of this ask and brakes
# anything deeper. Leads and curves are other planner candidates and are not limited. Was 1.0 per m/s over the set.
OVERSPEED_GAIN = DEADBAND_OVERSPEED_GAIN
OVERSPEED_MAX_DECEL = DEADBAND_OVERSPEED_MAX_DECEL
# m/s^2 per s the request may grow by (a 0.4 recover start takes 1 s); shrinking toward 0 is never limited
RAMP_RATE = 0.4
# A ceiling (curve speed, speed limit, navigation) lowering the cruise speed under the driver's set speed by more than
# this turns the dead zone off: those slowdowns travel through the cruise candidate and must reach the car unchanged
CEILING_TOL = 0.3  # m/s


def enabled_for(CP, flag_path: str = DRIVE_WITH_LOAD_FLAG) -> bool:
  """The Bosch-A Accord with openpilot longitudinal and the Drive with Load switch on, read once at planner start."""
  return bool(CP.brand == "honda" and CP.carFingerprint == CAR.HONDA_ACCORD and CP.openpilotLongitudinalControl and
              bosch_a_harness(CP) and read_drive_with_load(flag_path)[0])


class CruiseDeadband:
  def __init__(self, enabled: bool, profile: str | None = None, flag_path: str = DRIVE_WITH_LOAD_FLAG):
    self.enabled = enabled
    # the same highway band the car controller reads (openpilot/starpilot/car/honda/longitudinal.py)
    self.profile = profile if profile is not None else read_drive_with_load(flag_path)[1]
    self.recovering = False
    self.request = 0.0

  def reset(self):
    self.recovering = False
    self.request = 0.0

  def target(self, error: float, v_cruise: float) -> float:
    """The graduated request for this cruise error (v_set - v_ego), before the ramp."""
    band = band_for(v_cruise, self.profile)
    if error > band.below:
      self.recovering = True
    elif error <= -band.mid:
      self.recovering = False
    if self.recovering:
      return RECOVER_GAIN * error
    if error < -band.above:
      return max(-OVERSPEED_MAX_DECEL, OVERSPEED_GAIN * (error + band.above))
    return 0.0

  def error(self, v_cruise: float, v_ego: float, active: bool, dt: float, v_set: float | None = None) -> float:
    """Speed error for get_cruise_accel (its accel target): v_cruise - v_ego, or the dead-zone request.
    v_cruise: the cruise speed after every ceiling; v_set: the driver's set speed (None: no ceiling is assumed)."""
    error = v_cruise - v_ego
    ceiling = v_set is not None and v_cruise < v_set - CEILING_TOL
    if not (self.enabled and active and v_ego >= MIN_SPEED and v_cruise > 0.0) or ceiling:
      self.reset()
      return error
    # the band and its error from the driver's set speed, as the car side (bosch_coast) sees it from hudControl.setSpeed:
    # a ceiling just inside CEILING_TOL would otherwise move the planner's band top under the car's and its over-band
    # trim past the car's cruise_only tolerance
    base = v_set if v_set is not None else v_cruise
    target = self.target(base - v_ego, base)
    step = RAMP_RATE * dt
    if target >= 0.0:
      # building a request is ramped; easing it back toward 0 (or crossing to the other side) is immediate
      self.request = min(target, max(self.request, 0.0) + step)
    else:
      self.request = max(target, min(self.request, 0.0) - step)
    return self.request
