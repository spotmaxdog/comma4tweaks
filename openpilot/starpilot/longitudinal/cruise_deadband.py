"""Cruise speed dead zone for Drive with Load (opendbc/car/honda/bosch_dwl.py): the planner's cruise speed error.

get_cruise_accel asks 1 m/s^2 per 1 m/s of speed error (route 00000005--252bea28c6: -1.02 * overspeed, residual
+-0.03), so the plan crosses zero at every small drift and the car trades gas for brake around the set speed. With the
dead zone the cruise candidate asks nothing inside the car controller's own speed band (bosch_dwl.band_for: the city
band, or above 55 mph set the highway band of the chosen profile), so the car holds its load and the speed drifts.
Outside it the request is graduated, never a step:

  under the set speed     the seek: SEEK_GAIN per m/s short, up to SEEK_MAX (the car caps the load at the lockup point)
  near the band bottom    highway: more, enough to reach the load just under the lockup point (edge_request)
  set speed .. band top   0: the car holds its load and the speed drifts
  below the band          RECOVER_GAIN * the error to the set speed, until RECOVER_END_TOL short of it
  above the band          OVERSPEED_GAIN * the overspeed beyond the band, no deeper than OVERSPEED_MAX_DECEL
  both                    the request builds by at most RAMP_RATE per second and falls back toward 0 at once

From a 58 mph set speed the car's gas does not follow this request once it is at the set speed (bosch_dwl.HighwayThrottle holds
its own). It is then what tells the car that nothing but cruise is asking (anything deeper is a real slowdown and brakes), the
over-speed trim, the way up to a set speed, and the limit on the load near the band bottom.

get_cruise_accel uses the returned value as its accel target (gain 1), so these values are m/s^2 targets; its own clip
and jerk limit still apply after them.

Only the cruise candidate changes: the lead MPC, curve and speed-limit ceilings and experimental mode stay as they were,
and the planner still takes the lowest candidate, so any lead or curve braking passes through untouched and is never
slowed by the ramp here.
"""
from opendbc.car.honda.bosch_dwl import (DEADBAND_OVERSPEED_GAIN, DEADBAND_OVERSPEED_MAX_DECEL, MIN_SPEED, RECOVER_END_TOL,
                                           band_for, deadband_cruise_request, edge_request)
from opendbc.car.honda.bosch_longitudinal import bosch_a_harness
from opendbc.car.honda.values import CAR
from openpilot.starpilot.car.honda.longitudinal import DRIVE_WITH_LOAD_FLAG, read_drive_with_load

# m/s^2 per m/s below the band: 0.89 at 5 mph under (highway narrow). get_cruise_accel clips at about 0.72-0.75 at
# 65-70 mph (get_max_accel), and on the Bosch-A Accord the HumanAcceleration cap (relaxed/standard) holds the planner's
# output to about 0.58 there. It ends RECOVER_END_TOL (0.5 mph) short of the set speed; the seek finishes from there.
RECOVER_GAIN = 0.4
# Above the band: 0.5 per m/s past the edge (0.5 m/s past asks -0.25), never deeper than 0.45 so the over-speed hold
# stays regen. Shared with the car side (bosch_dwl.py), which glides any plan within 0.1 of this ask and brakes
# anything deeper. Leads and curves are other planner candidates and are not limited. Was 1.0 per m/s over the set.
OVERSPEED_GAIN = DEADBAND_OVERSPEED_GAIN
OVERSPEED_MAX_DECEL = DEADBAND_OVERSPEED_MAX_DECEL
# m/s^2 per s the request may grow by (a 0.4 recover start takes 1 s); shrinking toward 0 is never limited
RAMP_RATE = 0.4
# A ceiling (curve speed, speed limit, navigation) lowering the cruise speed under the driver's set speed by more than
# this turns the dead zone off: those slowdowns travel through the cruise candidate and must reach the car unchanged
CEILING_TOL = 0.05  # m/s (rounding only: a ceiling just under the set speed is still a ceiling)


def accord_bosch_a(CP) -> bool:
  """The car gate for everything Drive with Load: the Bosch-A Accord with openpilot longitudinal. False for any other
  car, and for a CP that cannot be read (a stub); decided from the CP alone, before any flag file is read."""
  try:
    return bool(CP.brand == "honda" and CP.carFingerprint == CAR.HONDA_ACCORD and CP.openpilotLongitudinalControl and
                bosch_a_harness(CP))
  except Exception:
    return False


def enabled_for(CP, flag_path: str = DRIVE_WITH_LOAD_FLAG) -> bool:
  """The Bosch-A Accord with openpilot longitudinal and the Drive with Load switch on, read once at planner start.
  The car is checked first: any other car never reads the flag file."""
  return bool(accord_bosch_a(CP) and read_drive_with_load(flag_path)[0])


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
    """The graduated request for this cruise error (v_set - v_ego), before the ramp: the shared
    bosch_dwl.deadband_cruise_request (seek under the set speed, 0 up to the band top, trim over it), and below the
    band the larger RECOVER push until RECOVER_END_TOL short of the set speed."""
    band = band_for(v_cruise, self.profile)
    if error > band.below:
      self.recovering = True
    elif error <= RECOVER_END_TOL:
      self.recovering = False
    request = max(deadband_cruise_request(-error, band), edge_request(-error, band)) if error > 0.0 else deadband_cruise_request(-error, band)
    if self.recovering:
      return max(RECOVER_GAIN * error, request)
    return request

  def accel_request(self, v_cruise: float, v_ego: float, active: bool, dt: float, v_set: float | None = None) -> float | None:
    """The dead-zone accel target for get_cruise_accel's dwl_error, or None when the dead zone does not apply (off, not
    active, below MIN_SPEED, a ceiling): None leaves the stock speed error and its response-time scaling untouched."""
    if not self.enabled:
      return None
    if not (active and v_ego >= MIN_SPEED and v_cruise > 0.0) or (v_set is not None and v_cruise < v_set - CEILING_TOL):
      self.reset()
      return None
    return self.error(v_cruise, v_ego, active, dt, v_set)

  def error(self, v_cruise: float, v_ego: float, active: bool, dt: float, v_set: float | None = None) -> float:
    """Speed error for get_cruise_accel (its accel target): v_cruise - v_ego, or the dead-zone request.
    v_cruise: the cruise speed after every ceiling; v_set: the driver's set speed (None: no ceiling is assumed)."""
    error = v_cruise - v_ego
    ceiling = v_set is not None and v_cruise < v_set - CEILING_TOL
    if not (self.enabled and active and v_ego >= MIN_SPEED and v_cruise > 0.0) or ceiling:
      self.reset()
      return error
    # the band and its error from the driver's set speed, as the car side (bosch_dwl) sees it from hudControl.setSpeed:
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
