"""Drive with load for Bosch Hondas: capped, efficient powertrain load inside a speed band, zero load (no regen) when
the plan wants less.

Forces here are net powertrain forces in m/s^2, the gas_pedal_force of bosch_longitudinal.py: planner accel plus road
load (grade + wind). At 0 the powertrain neither drives nor brakes. The mode returns a force target that goes
through the normal gas lookup, except GLIDE, which sends the fixed GLIDE_GAS (about zero motor torque: the lookup's own
force 0 still pushes on the Accord hybrid).

  LOAD     clip(plan, 0, cap): the engine stays at or under its efficient load; the speed drifts in the band
  GLIDE    0 when the plan wants less than zero load (downhill, easing behind a lead): no engine load, no regen
  RECOVER  the plan uncapped, from below the band until the speed is back to the band middle (a plan that slows
           the car there passes through instead, brakes allowed)
  PASS     the plan unchanged, brakes allowed: real braking asked (lead), over-speed past the band, or outside the mode

Two speed bands, chosen by the set speed (band_for): the city band below HIGHWAY_SET_MIN, and above it the highway band,
where the goal is the Honda two-motor hybrid's direct drive: the lockup clutch engaged and the engine near its efficient
load. On the highway:
  - the band is wider (two profiles, HIGHWAY_PROFILES) and its floor never goes under HIGHWAY_FLOOR (55 mph)
  - the cap is the flat road load plus HIGHWAY_CAP_HEADROOM, under HIGHWAY_CAP_MAX, and LockupTrim lowers it whenever the
    engine leaves the lockup ratio by revving up (a kickdown to serial mode) while LOAD sits at the cap
  - over the set speed by HIGHWAY_GLIDE_ABOVE the car glides back down instead of holding the extra speed with load
  - the over-speed hold starts just past the band top (HIGHWAY_OVERSPEED_MARGIN) and the planner's ask there is small, so
    it is pedal-up regen and light brake requests (regen-only below about -0.5 m/s^2 on route 00000005--252bea28c6)
Safety stays where it was: a lead or curve the planner brakes for passes through on the same frame, any brake deeper
than the cruise trim passes, and the driver's pedals end the mode.
"""
from dataclasses import dataclass

import numpy as np

from opendbc.car import structs

LongCtrlState = structs.CarControl.Actuators.LongControlState

MPH = 0.44704  # m/s


@dataclass(frozen=True)
class Band:
  below: float              # m/s under the set speed the speed may drift before RECOVER
  above: float              # m/s over the set speed before the over-speed side
  overspeed_margin: float   # m/s past `above` where brakes may hold the speed
  glide_above: float | None = None  # m/s over the set speed where the car glides back down (None: never)
  highway: bool = False

  @property
  def mid(self) -> float:
    """Band middle as a speed error (v_ego - v_set): RECOVER ends here."""
    return (self.above - self.below) / 2.0


# City band (set speed under HIGHWAY_SET_MIN): 1.0 m/s ~ 2.2 mph under, 0.6 m/s ~ 1.3 mph over
CITY_BAND = Band(below=1.0, above=0.6, overspeed_margin=1.0)
# Highway: the set speed at or above 55 mph
HIGHWAY_SET_MIN = 55.0 * MPH
# The band floor never goes under 55 mph (a rolling hazard on a climb), but always leaves at least 1 mph of band
HIGHWAY_FLOOR = 55.0 * MPH
HIGHWAY_MIN_BELOW = 1.0 * MPH
HIGHWAY_OVERSPEED_MARGIN = 0.3  # m/s past the band top
HIGHWAY_GLIDE_ABOVE = 1.5 * MPH
# "narrow" is the default (closer to the city behavior); "wide" is the -7/+4 mph of the Drive with Load write-up
HIGHWAY_PROFILES = {
  "narrow": Band(below=4.0 * MPH, above=3.0 * MPH, overspeed_margin=HIGHWAY_OVERSPEED_MARGIN,
                 glide_above=HIGHWAY_GLIDE_ABOVE, highway=True),
  "wide": Band(below=7.0 * MPH, above=4.0 * MPH, overspeed_margin=HIGHWAY_OVERSPEED_MARGIN,
               glide_above=HIGHWAY_GLIDE_ABOVE, highway=True),
}
DEFAULT_PROFILE = "narrow"


def band_for(v_set: float, profile: str | None = DEFAULT_PROFILE) -> Band:
  """The speed band for this set speed. profile None, or "city", keeps the city band at every speed."""
  hw = HIGHWAY_PROFILES.get(profile or "")
  if hw is None or v_set < HIGHWAY_SET_MIN:
    return CITY_BAND
  below = max(HIGHWAY_MIN_BELOW, min(hw.below, v_set - HIGHWAY_FLOOR))
  return Band(below=below, above=hw.above, overspeed_margin=hw.overspeed_margin, glide_above=hw.glide_above, highway=True)


# The plan asking for this much net braking passes through, brakes allowed, unless it is only the cruise trim below
BRAKE_PASS_FORCE = -0.45
# Over the set speed on a free road the cruise planner asks accel = -CRUISE_TRIM_GAIN * (v - v_set): route
# 00000005--252bea28c6, 427 samples at 0.05-1.5 m/s over, residual +-0.03. Inside the band that decel is the set-speed
# trim, not a lead: the car glides instead (that drive braked every 4-5 s at +0.3-0.5 m/s on a light downhill). Any
# decel deeper than the trim by CRUISE_TRIM_TOL (a closing lead, a curve, a speed limit) still brakes. With the planner's
# dead zone (starpilot/longitudinal/cruise_deadband.py) the cruise ask is smaller still, so it always counts as the trim.
CRUISE_TRIM_GAIN = 1.02
CRUISE_TRIM_TOL = 0.10
# Once braking has passed through, the mode takes over again only after the plan eases above this and the speed is
# back under the band top (hysteresis: the brake and the glide must not alternate frame to frame)
BRAKE_RESUME_FORCE = -0.10
# Below this speed the normal gas/brake path runs (stop-and-go)
MIN_SPEED = 8.0  # m/s, ~18 mph

# GLIDE gas: a fixed command at about zero motor torque. The lookup's force 0 (gas ~145) is not zero torque on the Accord
# hybrid: route 00000005--252bea28c6 measured 0x130 GAS_PEDAL_2.ENGINE_TORQUE_ESTIMATE +144 Nm at gas 145 (and the car
# still accelerating +0.19 m/s^2 over a true coast, 56 s of glide), -70 at gas 0-50, +51 at 50-100; zero near gas 20-50.
GLIDE_GAS = 30.0
# Gas falls to GLIDE_GAS at this rate (units/s) so entering a glide from cruise (~290) is not a ~-0.25 m/s^2 step
GLIDE_GAS_RAMP = 250.0

# City load cap, net force m/s^2
CITY_LOAD_CAP = 0.30
# Highway cap: flat road load + headroom, a 1.5 % grade of margin before the speed starts to bleed. At 60 mph that is
# 0.20 + 0.15 = 0.35, about gas 400 through the lookup: route 00000005--252bea28c6 held lockup up to about gas 414 and
# 400 Nm (p99, 35-46 mph) with no kickdown, and nothing is measured at highway speed yet, so LockupTrim backs it off.
HIGHWAY_CAP_HEADROOM = 0.15
HIGHWAY_CAP_MAX = 0.45
# The cap never trims under the flat road load plus this (else the car could not hold speed on a flat road)
HIGHWAY_CAP_MIN_HEADROOM = 0.03

# Lockup (direct drive) on the Accord hybrid: engine rpm locked to road speed. Route 00000005--252bea28c6: a single
# narrow peak at 75-80 rpm per m/s (1164 samples at 35-46 mph); 60 mph locked is about 2080 rpm.
LOCKUP_RPM_PER_MPS = 77.5
LOCKUP_RATIO_TOL = 4.0         # rpm per m/s
ENGINE_ON_RPM = 300.0
KICKDOWN_RPM_MARGIN = 150.0    # rpm over the locked rpm: the engine revving free of the wheels (serial mode)
TRIM_RATE = 0.04               # m/s^2 per s the cap comes down while kicked down at the cap
TRIM_RELAX_RATE = 0.005        # m/s^2 per s it comes back while locked
TRIM_MAX = 0.15

MODE_PASS, MODE_LOAD, MODE_GLIDE, MODE_RECOVER = "pass", "load", "glide", "recover"


def lockup_state(engine_rpm: float | None, v_ego: float) -> str:
  """'locked', 'kickdown' (engine over the locked rpm), 'off' (engine stopped) or 'unknown'."""
  if engine_rpm is None or v_ego < 5.0:
    return "unknown"
  if engine_rpm < ENGINE_ON_RPM:
    return "off"
  ratio = engine_rpm / v_ego
  if abs(ratio - LOCKUP_RPM_PER_MPS) < LOCKUP_RATIO_TOL:
    return "locked"
  if engine_rpm > LOCKUP_RPM_PER_MPS * v_ego + KICKDOWN_RPM_MARGIN:
    return "kickdown"
  return "unknown"


class LockupTrim:
  """Lowers the highway cap while the engine kicks down out of lockup with LOAD at the cap; relaxes it while locked."""
  def __init__(self, dt: float):
    self.dt = dt
    self.trim = 0.0
    self.state = "unknown"

  def update(self, engine_rpm: float | None, v_ego: float, at_cap: bool) -> float:
    self.state = lockup_state(engine_rpm, v_ego)
    if self.state == "kickdown" and at_cap:
      self.trim = min(TRIM_MAX, self.trim + TRIM_RATE * self.dt)
    elif self.state == "locked":
      self.trim = max(0.0, self.trim - TRIM_RELAX_RATE * self.dt)
    return self.trim


def load_cap(v_ego: float, band: Band, road_load: float | None = None, trim: float = 0.0) -> float:
  """Efficient powertrain load ceiling (net force, m/s^2). road_load: the flat-road load (wind) at v_ego."""
  if not band.highway or road_load is None:
    return CITY_LOAD_CAP
  cap = min(HIGHWAY_CAP_MAX, road_load + HIGHWAY_CAP_HEADROOM) - trim
  return float(max(cap, road_load + HIGHWAY_CAP_MIN_HEADROOM))


class DriveWithLoad:
  def __init__(self, dt: float, profile: str | None = DEFAULT_PROFILE):
    self.dt = dt
    self.profile = profile
    self.lockup = LockupTrim(dt)
    self.band = CITY_BAND
    self.cap = CITY_LOAD_CAP
    self.reset()

  def reset(self):
    self.mode = MODE_PASS
    self.recovering = False
    self.braking = False
    self.gliding_down = False

  def update(self, plan_force: float, v_ego: float, v_set: float, active: bool, long_state,
             raw_plan_force: float | None = None, plan_accel: float | None = None,
             road_load: float | None = None, engine_rpm: float | None = None) -> tuple[float, bool]:
    """(force target, brakes allowed). active: long control on and no driver pedal. plan_accel: the planner's own
    accel request; without it no decel counts as the cruise trim (brakes on the plan alone, the safe side).
    raw_plan_force: the planner's force before brake-onset shaping; the brake decision uses the deeper of the two, so
    shaping that softens a lead's brake request can never hold the car in a glide. road_load and engine_rpm feed the
    highway cap and its lockup trim; without them the city cap applies."""
    brake_force = plan_force if raw_plan_force is None else min(plan_force, raw_plan_force)
    self.band = band = band_for(v_set, self.profile)
    self.cap = load_cap(v_ego, band, road_load, self.lockup.trim)
    # the trim learns on every frame the engine runs, but only moves while LOAD sits at the cap
    self.lockup.update(engine_rpm, v_ego, at_cap=self.mode == MODE_LOAD and plan_force >= self.cap)
    if not (active and long_state == LongCtrlState.pid and v_ego >= MIN_SPEED and v_set > 0.0):
      self.reset()
      return plan_force, True

    speed_error = v_ego - v_set
    overspeed = speed_error > band.above + band.overspeed_margin
    cruise_trim = (plan_accel is not None and speed_error > 0.0 and
                   plan_accel >= -CRUISE_TRIM_GAIN * speed_error - CRUISE_TRIM_TOL)
    if overspeed or (brake_force < BRAKE_PASS_FORCE and not cruise_trim):
      self.braking = True
    elif self.braking and speed_error <= band.above and (brake_force > BRAKE_RESUME_FORCE or cruise_trim):
      # the cruise trim keeps asking for decel until the set speed, so back in the band is enough
      self.braking = False
    if self.braking:
      self.mode, self.recovering, self.gliding_down = MODE_PASS, False, False
      return plan_force, True

    if speed_error < -band.below:
      self.recovering = True
    elif speed_error >= band.mid:
      self.recovering = False
    if self.recovering:
      self.gliding_down = False
      if plan_force < 0.0:
        # under the band but the plan slows the car (a curve, a speed limit, a lead): pass it through, brakes allowed
        self.mode = MODE_PASS
        return plan_force, True
      self.mode = MODE_RECOVER
      return plan_force, False

    # highway: over the set speed by glide_above, glide back down to it rather than hold the extra speed with load
    if band.glide_above is not None:
      if speed_error > band.glide_above:
        self.gliding_down = True
      elif speed_error <= 0.0:
        self.gliding_down = False
    else:
      self.gliding_down = False
    if plan_force <= 0.0 or self.gliding_down:
      self.mode = MODE_GLIDE
      return 0.0, False
    self.mode = MODE_LOAD
    return float(np.clip(plan_force, 0.0, self.cap)), False
