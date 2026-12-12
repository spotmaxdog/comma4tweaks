"""Drive with load for Bosch Hondas: capped, efficient powertrain load inside a speed band, zero load (no regen) when
the plan wants less.

Forces here are net powertrain forces in m/s^2, the gas_pedal_force of bosch_longitudinal.py: planner accel plus road
load (grade + wind). At 0 the powertrain neither drives nor brakes. The mode returns a force target that goes
through the normal gas lookup, except GLIDE, which sends the fixed GLIDE_GAS (about zero motor torque: the lookup's own
force 0 still pushes on the Accord hybrid).

  LOAD     clip(plan, 0, cap): the engine stays at or under its efficient load (the seek included)
  GLIDE    0 when the plan wants less than zero load (downhill, easing behind a lead): no engine load, no regen
  RECOVER  the plan uncapped, from below the band until the speed is within RECOVER_END_TOL of the set speed
Under the set speed the planner also asks a small seek back toward it (SEEK_GAIN, SEEK_MAX); LOAD clips it at the cap,
so the car seeks the set speed up to the lockup (declutch) load and holds that load from there.
  PASS     the plan unchanged, brakes allowed: a real slowdown past the brake threshold (lead, curve, speed limit),
           over-speed past the band, or outside the mode
A real slowdown (the plan deeper than the dead zone's own cruise ask) brakes from OVERSPEED_GLIDE_FORCE, the brake's own
threshold, exactly as without Drive with Load; gentler than that it gets zero torque at once, never a push.

Two speed bands, chosen by the set speed (band_for): the city band below HIGHWAY_SET_MIN, and above it the highway band,
where the goal is the Honda two-motor hybrid's direct drive: the lockup clutch engaged and the engine near its efficient
load. On the highway:
  - the band is wider (two profiles, HIGHWAY_PROFILES: -5/+3 mph default, -7/+4 wide) and its floor never goes under HIGHWAY_FLOOR (55 mph)
  - the cap is the flat road load plus HIGHWAY_CAP_HEADROOM, under HIGHWAY_CAP_MAX, and LockupTrim lowers it whenever the
    engine leaves the lockup ratio by revving up (a kickdown to serial mode) while LOAD sits at the cap
  - over the set speed by HIGHWAY_GLIDE_ABOVE the car glides back down instead of holding the extra speed with load
  - the over-speed hold starts just past the band top (HIGHWAY_OVERSPEED_MARGIN) and the planner's ask there is small, so
    it is pedal-up regen and light brake requests (regen-only below about -0.5 m/s^2 on route 00000005--252bea28c6)
Safety: any slowdown deeper than the cruise ask (a lead, a curve) brakes on the same frame and at the same force threshold
as without the mode, a gentler one is a zero-torque glide (more decel than the stock gas lookup gives it), and the
driver's pedals end the mode.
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


# City band (set speed under HIGHWAY_SET_MIN): 1.0 m/s ~ 2.2 mph under, 0.6 m/s ~ 1.3 mph over
CITY_BAND = Band(below=1.0, above=0.6, overspeed_margin=1.0)
# Highway: the set speed at or above 55 mph
HIGHWAY_SET_MIN = 54.5 * MPH  # a displayed 55 is 88.0 kph = 54.68 mph (1.6 kph steps), so compare at 54.5
# The band floor never goes under 55 mph (a rolling hazard on a climb), but always leaves at least 1 mph of band
HIGHWAY_FLOOR = 55.0 * MPH
HIGHWAY_MIN_BELOW = 1.0 * MPH
HIGHWAY_OVERSPEED_MARGIN = 0.3  # m/s past the band top
HIGHWAY_GLIDE_ABOVE = 1.5 * MPH
# "narrow" is the default, -5/+3 mph (owner 2026-12-12: slower than that would hold up traffic); "wide" is the -7/+4 mph
# of the Drive with Load write-up
HIGHWAY_PROFILES = {
  "narrow": Band(below=5.0 * MPH, above=3.0 * MPH, overspeed_margin=HIGHWAY_OVERSPEED_MARGIN,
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


# The planner's cruise ask under the dead zone (starpilot/longitudinal/cruise_deadband.py imports these): 0 inside the
# band, and over it -DEADBAND_OVERSPEED_GAIN per m/s past the band top, no deeper than DEADBAND_OVERSPEED_MAX_DECEL
# (regen-only on route 00000005--252bea28c6: brake asks above -0.5 m/s^2 met with ~no friction, 0x20D ~0).
DEADBAND_OVERSPEED_GAIN = 0.5
DEADBAND_OVERSPEED_MAX_DECEL = 0.45
# A plan within this of that ask is the cruise trim: the car glides it instead of braking. Anything deeper (a closing
# lead, a curve, a speed limit, or the stock planner's own -1.02 per m/s trim when the dead zone is off under a ceiling)
# is a real decel and brakes. (Fitted to the stock -1.02 trim before, the tolerance grew with overspeed: at 3 mph over a
# lead asking -1.47 m/s^2 counted as trim and glided.)
CRUISE_TRIM_TOL = 0.10


# Seek: under the set speed (inside the band or below it) the planner asks a small accel back toward it, SEEK_GAIN per
# m/s of shortfall up to SEEK_MAX. LOAD clips the force at the load cap (the lockup / declutch ceiling on the highway),
# so the seek closes the gap only while it fits under the cap; at the cap it is Drive with Load: hold the cap and let
# the speed bleed (owner 2026-12-12). It only ever asks accel, never decel, so it cannot bring back a gas/brake cycle.
SEEK_GAIN = 0.15   # m/s^2 per m/s: 1 mph short asks 0.07, the 5 mph band bottom 0.20
SEEK_MAX = 0.20
# RECOVER (below the band, uncapped) runs until this close to the set speed, then the seek (capped) finishes: a pure
# proportional push aimed exactly at the set speed only approaches it, so it would never end and never cap
RECOVER_END_TOL = 0.5 * MPH


def deadband_cruise_request(speed_error: float, band: Band) -> float:
  """The dead zone's cruise accel ask for this speed error (v_ego - v_set), before its build-up ramp and without the
  planner's RECOVER push (which is never smaller than this): the seek under the set speed, 0 from the set speed to the
  band top, the gentle over-band trim above it."""
  if speed_error < 0.0:
    return min(SEEK_MAX, -SEEK_GAIN * speed_error)
  if speed_error <= band.above:
    return 0.0
  return max(-DEADBAND_OVERSPEED_MAX_DECEL, -DEADBAND_OVERSPEED_GAIN * (speed_error - band.above))
# Once braking has passed through, the mode takes over again only after the ask eases above this and the speed is
# back under the band top (hysteresis: the brake and the glide must not alternate frame to frame). Without the old
# "or cruise trim" exit, a descent steeper than road load holds at the band top on regen instead of cycling brake/glide
# every ~4 s (4-6 % at 70 mph in the review's closed-loop model).
BRAKE_RESUME_FORCE = -0.10
# Brake/glide threshold for any slowdown: under OVERSPEED_GLIDE_FORCE (the Bosch-A brake request's own on threshold,
# bosch_longitudinal.BOSCH_A_BRAKE_FORCE_ON) the car brakes; a gentler force glides at zero torque rather than going
# through the gas lookup (force -0.1 is gas ~70, a push). Hysteresis while braking: zero-torque glide again only above
# OVERSPEED_GLIDE_RESUME (without it a 3 % descent at 60 mph switched glide/brake 749 times in a minute).
OVERSPEED_GLIDE_FORCE = -0.20
OVERSPEED_GLIDE_RESUME = -0.05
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
    self.hold_braking = False
    self.gliding_down = False
    self.fast_glide = False  # GLIDE for a real slowdown: the glide gas is applied at once, not ramped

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
    # cruise_only: the plan is no more than the dead zone's own cruise ask (0 in the band, the gentle over-band trim
    # above it, the recover push below it). Anything deeper is a real slowdown (a lead, a curve, a speed limit, or the
    # stock trim with the dead zone off under a ceiling), and real slowdowns are decided on the plan's accel, not on the
    # net force: a lead asking -0.6 at 70 mph is only force -0.33, which the old -0.45 force threshold glided.
    cruise_only = plan_accel is not None and plan_accel >= deadband_cruise_request(speed_error, band) - CRUISE_TRIM_TOL
    real_decel = not cruise_only and brake_force < 0.0
    self.fast_glide = False
    if overspeed or (real_decel and brake_force < OVERSPEED_GLIDE_FORCE):
      self.braking = True
    elif self.braking and speed_error <= band.above and brake_force > BRAKE_RESUME_FORCE:
      # back under the band top and the ask has eased; on a descent steeper than road load the force stays under
      # BRAKE_RESUME_FORCE, so the hold keeps the speed at the band top on regen rather than gliding back over it
      self.braking = False
      self.hold_braking = False
    if self.braking:
      self.recovering, self.gliding_down = False, False
      # brake/glide hysteresis on the deeper (unshaped) ask: brakes under OVERSPEED_GLIDE_FORCE, zero-torque glide again
      # only above OVERSPEED_GLIDE_RESUME. A force between them never goes through the gas lookup (force -0.1 is gas
      # ~70 and force +0.2 gas ~255, both pushes), so the car never drives while it is meant to be slowing.
      if self.hold_braking:
        self.hold_braking = brake_force <= OVERSPEED_GLIDE_RESUME
      else:
        self.hold_braking = brake_force < OVERSPEED_GLIDE_FORCE
      if not self.hold_braking:
        self.mode, self.fast_glide = MODE_GLIDE, not cruise_only
        return 0.0, False
      self.mode = MODE_PASS
      return plan_force, True

    if real_decel:
      # a slowdown gentler than the brake: zero torque at once (no ramp from the cruise gas), never a push
      self.recovering, self.gliding_down = False, False
      self.mode, self.fast_glide = MODE_GLIDE, True
      return 0.0, False

    if speed_error < -band.below:
      self.recovering = True
    elif speed_error >= -RECOVER_END_TOL:
      self.recovering = False
    if self.recovering:
      self.gliding_down = False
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
