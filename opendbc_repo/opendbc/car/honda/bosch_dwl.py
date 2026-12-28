"""Drive with load for Bosch Hondas: capped, efficient powertrain load inside a speed band, zero load (no regen) when
the plan wants less.

Forces here are net powertrain forces in m/s^2, the gas_pedal_force of bosch_longitudinal.py: planner accel plus road
load (grade + wind). At 0 the powertrain neither drives nor brakes. The mode returns a force target that goes
through the normal gas lookup, except GLIDE, which sends the fixed GLIDE_GAS (about zero motor torque: the lookup's own
force 0 still pushes on the Accord hybrid), and HOLD, which sends its own gas.

  LOAD     clip(plan, 0, cap): the engine stays at or under its efficient load (the seek included)
  GLIDE    0 when the plan wants less than zero load (downhill, easing behind a lead): no engine load, no regen
  RECOVER  the plan uncapped, from below the band until the speed is within RECOVER_END_TOL of the set speed
  HOLD     highway (set speeds from 58 mph), once at the set speed: one slowly moving gas the plan does not steer
           (HighwayThrottle). It rises to just under the declutch point as the speed nears the band bottom, and past it
           (RECOVER) gradually, no further than it needs, once the car fell out of the band. LOAD / GLIDE / RECOVER are
           there only the way up to a set speed (engaging, a raised set speed, after slower traffic). Under a ceiling
           below the set speed (a speed limit, a curve) its gas fades to the glide gas as the plan asks less (ceiling_ease)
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
  - the cap is dwl_fraction(v) of the declutch force at this speed (85 % to 70 mph, 95 % from 75 mph, where drag leaves
    little headroom), which DeclutchLearner learns from the car's own
    kickdowns out of lockup (engine rpm leaving the locked ratio upward under load) and from lockup holding under load
  - once there, the gas holds still and the speed drifts; the car glides only near the over-speed brake point
  - the over-speed hold starts just past the band top (HIGHWAY_OVERSPEED_MARGIN) and the planner's ask there is small, so
    it is pedal-up regen and light brake requests (regen-only below about -0.5 m/s^2 on route 00000005--252bea28c6)
Safety: the mode reshapes only a plan the cruise candidate made (BoschLongitudinal passes active=False for any other plan
source: a lead, the e2e model, a stop, or an unknown or stale source), so every non-cruise plan takes the stock gas/brake
path unchanged, brake hold included (behind a radar lead over 9.5 m/s bosch_lead_hold.py sends the gas of a lead or e2e plan
that is not braking). Within cruise plans, any slowdown deeper than the dead zone's own ask (a ceiling the
dead zone stepped aside for) brakes at the stock threshold, a gentler one is a zero-torque glide (on the highway the gas fades
to it), and the driver's pedals end the mode.
"""
from dataclasses import dataclass, replace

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


# Over-speed allowance (owner 2026-12-21): a brake request for over-speed comes only past this fraction over the set speed (+10 %
# on the fast side). The band top is raised to it, less the brake margin, wherever that is above the profile's own top, so a
# car coasting down a grade drifts over the set speed at zero torque and the brake is asked for only past the allowance. It
# never tightens a band: at low set speeds the profile's own top (0.6 m/s city, 3 / 4 mph highway) is already the larger.
OVERSPEED_BRAKE_FRACTION = 0.10


def _with_allowance(band: Band, v_set: float) -> Band:
  above = max(band.above, OVERSPEED_BRAKE_FRACTION * v_set - band.overspeed_margin)
  return band if above == band.above else replace(band, above=above)


def band_for(v_set: float, profile: str | None = DEFAULT_PROFILE) -> Band:
  """The speed band for this set speed. profile None, or "city", keeps the city band at every speed."""
  hw = HIGHWAY_PROFILES.get(profile or "")
  if hw is None or v_set < HIGHWAY_SET_MIN:
    return _with_allowance(CITY_BAND, v_set)
  below = max(HIGHWAY_MIN_BELOW, min(hw.below, v_set - HIGHWAY_FLOOR))
  return _with_allowance(Band(below=below, above=hw.above, overspeed_margin=hw.overspeed_margin, glide_above=hw.glide_above,
                              highway=True), v_set)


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


# Highway edge load (owner 2026-12-23): "go up to the threshold of engine decoupling, hold that, determine if acceleration is
# happening, and if that does not happen, then push past into the less efficient mode", the push at 5 mph under and gradual.
# The edge is tried inside the band: between these fractions of the way down to its bottom (2 to 3.5 mph under for a 5 mph
# band) the gas rises to the edge and the planner asks enough to reach it (edge_request: a headwind is in no force here,
# so a plan built on the grade alone would hold well short of it). Still falling out of the band is the proof that the edge
# was not enough; the push comes on top. Accelerating up to a set speed (engaging, a raised set speed, after slower
# traffic) is a plain RECOVER, never held back.
EDGE_LOAD_FRACTION = 0.95      # of the learned declutch force: closer than LOAD's cap, still under it
EDGE_BAND_FRACTIONS = (0.4, 0.7)
EDGE_MIN_BAND = 2.5 * MPH      # narrower bands (set speeds displayed under 58 mph) have no room for it: the fractions would be a step.
                               # Nor for the hold below, which would fall out of them again and again: LOAD / GLIDE stay there
EDGE_REQUEST = 0.6             # m/s^2, above any edge: the car side clips it there
EDGE_MIN_ACCEL = MPH / 5.0     # m/s^2 (0.089): 1 mph every 5 s (owner)
PUSH_RATE = 0.10               # m/s^2 per s the push past the edge grows or shrinks by
PUSH_RELEASE_RATE = 0.20       # m/s^2 per s what is left of the push goes away by once it is over, not a step off the gas
PUSH_END_FRACTION = 0.4        # of the band under the set speed (2 mph for a 5 mph band): the push is over, the hold takes it from there
PUSH_ACCEL_TAU = 1.0           # s, the speed trend the push is decided on (aEgo alone is too noisy for 0.09 m/s^2)
EDGE_MEMORY_S = 3.0            # a cruise plan interrupted for less than this (one-frame source flips) is the same episode ...
SLOWED_TOL = 0.5 * MPH         # ... unless a lead, a curve or the model took more speed off than this: the way back is a new way up

# Highway hold (owner 2026-12-24: a steady foot, the speed may drift). LOAD could not send less than gas ~145 (the lookup's
# force 0) and GLIDE sends 20, while a flat road needs 103 / 126 / 152 at 60 / 70 / 80 mph: the car pulsed between them ~9
# times a minute. The hold owns the gas itself, in GAS_COMMAND units, so nothing in between is out of reach:
#   gas = HOLD_GAS(set speed) + trim + CENTER_GAIN * speed error + GRADE_GAS * grade
# All numbers are fitted to one drive (2026-12-22) and SIMULATED ONLY, never driven (drive-analysis/cruise-study/REPORT.md).
# The gas that holds a speed on a flat road (car model); trim learns the rest. bosch_lead_hold.py uses it too, blended in from 20 m/s
HOLD_GAS_BP = [20.0, 22.0, 24.6, 26.8, 31.3, 35.8, 40.2]     # m/s (45, 49, 55, 60, 70, 80, 90 mph)
HOLD_GAS_V = [77.0, 84.0, 93.0, 103.0, 126.0, 152.0, 184.0]
# The gas at which the engine of the same drive was out of direct drive 25-30 % of the time. The learned declutch force alone put the
# limit above it (320-440 gas against 280-370 at 60-75 mph): half a second of lockup during a push already raises the estimate, and the
# lookup's gas for a force moves with the learned gas factor. The open road's edge load stays at or under this (the push goes past it), the
# hold behind a lead KICKOUT_SHARE of it.
KICKOUT_GAS_BP = [22.5, 26.5, 29.5, 32.5, 37.0]  # m/s
KICKOUT_GAS_V = [240.0, 280.0, 320.0, 370.0, 400.0]
KICKOUT_SHARE = 0.95
CENTER_GAIN = 11.4             # gas per m/s (5 per mph): closes a speed error in ~40 s at 0.0022 m/s^2 per unit
CENTER_FIRM = 3.0              # over the set speed the centering firms up to this many times ...
CENTER_FIRM_BP = [1.6 * MPH, 4.0 * MPH]  # ... between these. Under it the edge load does that job
TRIM_TAU = 60.0                # s in which trim takes over what the centering (and on a flat road the edge load) is holding
TRIM_RANGE = (-60.0, 90.0)     # gas; +90 is about a 22 mph headwind at 85 mph
TRIM_MAX_GRADE = 0.1           # m/s^2 (1 %): steeper, the edge load is there for the hill and leaves with it, so trim must not
GRADE_GAS = 153.0              # gas per m/s^2 of grade: 40 % of what a hill takes (15 per 1 %), the speed gives for the rest
GRADE_TAU = 5.0                # s
# With a ground map (hill_preview.py) the foot follows the mean grade of the next HIGHWAY_AHEAD_S instead of the one the car has been
# on: gas before a climb, off before its top. That far the driving model's path is on the road; longer was no better in the bench. The
# map's grade is brought to the car's own pitch slowly (HIGHWAY_BIAS_TAU): matching it point by point put the map's noise in the gas.
# SIMULATED ONLY.
HIGHWAY_AHEAD_S = 8.0
HIGHWAY_AHEAD_GAS = 240.0      # gas per m/s^2 of that mean: more of the hill than GRADE_GAS, so the edge load is needed less
HIGHWAY_AHEAD_TAU = 1.0        # s
HIGHWAY_AHEAD_MAX = (-0.35, 0.35)  # m/s^2 the mean may differ from the grade the car is on; the gas also stays under the kickout limit
HIGHWAY_AHEAD_OVER = (1.0 * MPH, 2.5 * MPH)  # over the set speed the added gas fades out: a little run-up to a climb is wanted, no more
HIGHWAY_BIAS_TAU = 20.0        # s
HIGHWAY_BIAS_MAX = 0.15        # m/s^2
HOLD_SPEED_TAU = 0.4           # s
CEILING_TOL = 0.02             # m/s^2 a plan may ask under the dead zone's own ask and still be plain cruise (ceiling_ease)
HOLD_DEAD_GAS = 10.0           # still foot: the gas stays put until it is this far off, then moves until within HOLD_DONE_GAS
                               # (both go to nothing over the last quarter of the edge load: 10 units short of it can lose the hill)
HOLD_DONE_GAS = 2.0
HOLD_GAS_RATE = 25.0           # units/s; up to GLIDE_GAS_RAMP as the edge load comes in, and while taking over from another path
EDGE_RELEASE_RATE = 0.25       # per s the edge load's share goes away by: 4 s from all of it to none
HIGH_GLIDE_SPAN = 2.0 * MPH    # GLIDE_GAS from this far under the over-speed brake point, until twice as far under it
                               # (and from HIGHWAY_GLIDE_ABOVE down to a set speed that was lowered)
HIGH_GLIDE_RATE = 50.0         # units/s


# Low-speed hold (owner 2026-12-24, 35 mph on a clear road: LOAD and GLIDE switched gas 20 <-> 200 21 times a minute while the speed
# needed about 108). The same still foot as on the highway, for the bands too narrow for it: tighter, since the band is only
# 2.2 mph under and about 3.5 over, and with all of a hill's gas. SIMULATED ONLY.
CITY_HOLD_MIN_SET = 10.9        # m/s, a displayed 25 mph
CITY_HOLD_BP = [11.0, 15.6, 22.0, 26.0]   # m/s
CITY_HOLD_V = [85.0, 95.0, 95.0, 103.0]   # start value; trim finds the rest within half a minute
CITY_CENTER_GAIN = 45.0         # gas per m/s: a speed error closes in about 10 s
CITY_TRIM_TAU = 12.0            # s
CITY_TRIM_RANGE = (-75.0, 120.0)
CITY_GRADE_GAS = 380.0          # gas per m/s^2 of grade: all of it
CITY_GRADE_TAU = 1.0            # s
# The grade ahead (hill_preview.py): the foot goes down before a climb and comes off before a crest, as a driver's does, instead of
# after the speed has changed. The filter, the pedal rate and the car together are about this late; from 2 s on it comes off too early
# at the top of a short hill. Bench, 300 m of 5 % at 35 mph: it sags 0.7 mph instead of 1.6. SIMULATED ONLY.
CITY_AHEAD_S = 1.5
CITY_DEAD_GAS, CITY_DONE_GAS = 12.0, 3.0
CITY_GAS_RATE = 40.0            # units/s
CITY_FADE = 0.5                 # m/s over the band top in which the gas fades to the glide gas
CITY_MAX_GAS = 330.0            # a 5 % climb at 35 mph; more than this is RECOVER's job


def city_hold_applies(band: Band, v_set: float) -> bool:
  return v_set >= CITY_HOLD_MIN_SET and not edge_load_applies(band)


def edge_load_applies(band: Band) -> bool:
  return band.highway and band.below >= EDGE_MIN_BAND


def edge_request(speed_error: float, band: Band) -> float:
  """The planner's cruise ask near the band bottom, 0 where the seek is enough. Only ever a cruise candidate: a lead or a
  curve asking less still wins in the planner."""
  if not edge_load_applies(band):
    return 0.0
  depth = -speed_error / band.below
  if depth <= EDGE_BAND_FRACTIONS[0]:
    return 0.0
  seek = min(SEEK_MAX, SEEK_GAIN * EDGE_BAND_FRACTIONS[0] * band.below)
  return float(np.interp(depth, EDGE_BAND_FRACTIONS, (seek, EDGE_REQUEST)))


def ceiling_ease(plan_accel: float | None, own: float, road: float) -> float:
  """How much of its gas the highway hold keeps, 1 .. 0. own (deadband_cruise_request) is the least a plain cruise plan asks, on the
  road to within 0.014 m/s^2; a plan under it is a ceiling below the set speed (a speed limit, a curve). Its gas fades with
  that plan to the glide gas: at CRUISE_TRIM_TOL under zero, and never later than where the brake would start (road: hill and
  wind force). So the car settles at the ceiling on a steady gas, and has let go of it before a brake."""
  if plan_accel is None:
    return 0.0
  brake = min(own - CRUISE_TRIM_TOL, OVERSPEED_GLIDE_FORCE - road)
  return float(np.interp(plan_accel, (max(min(own, 0.0) - CRUISE_TRIM_TOL, brake), own - CEILING_TOL), (0.0, 1.0)))


def deadband_cruise_request(speed_error: float, band: Band) -> float:
  """The dead zone's cruise accel ask for this speed error (v_ego - v_set), before its build-up ramp and without the
  planner's RECOVER push (which is never smaller than this): the seek under the set speed, 0 from the set speed to the
  band top, the gentle over-band trim above it."""
  if speed_error < 0.0:
    return min(SEEK_MAX, -SEEK_GAIN * speed_error)
  if speed_error <= band.above:
    return 0.0
  return max(-DEADBAND_OVERSPEED_MAX_DECEL, -DEADBAND_OVERSPEED_GAIN * (speed_error - band.above))
# GLIDE starts at a plan force of 0 and gives way to LOAD only above GLIDE_EXIT_FORCE (hysteresis: on a grade where road
# load and the downhill cancel, frame noise flipped LOAD/GLIDE hundreds of times a minute, the gas jumping 30 <-> 145).
GLIDE_EXIT_FORCE = 0.03
# The over-speed hold (braking) lets go - into a glide, or out of braking once under the band top - only when the car
# would slow by itself in a glide: the ask's force above GLIDE_EXIT_FORCE (drag beats the grade). At -0.10 or -0.05 the
# hold let go at the band top of any descent within ~0.1 of road load, the glide sped the car back over, and it braked
# again every ~10 s (3.5-4.25 % at 70 mph: 5-7 onsets a minute); with the learned wind factor in the force the release
# point also drifted. Now the ACC holds the plan's ~0 accel at the band top on regen until the grade eases.
BRAKE_RESUME_FORCE = GLIDE_EXIT_FORCE
# Brake/glide threshold for any slowdown: under OVERSPEED_GLIDE_FORCE (the Bosch-A brake request's own on threshold,
# bosch_longitudinal.BOSCH_A_BRAKE_FORCE_ON) the car brakes; a gentler force glides at zero torque rather than going
# through the gas lookup (force -0.1 is gas ~70, a push). Hysteresis while braking: zero-torque glide again only above
# OVERSPEED_GLIDE_RESUME (without it a 3 % descent at 60 mph switched glide/brake 749 times in a minute).
OVERSPEED_GLIDE_FORCE = -0.20
OVERSPEED_GLIDE_RESUME = GLIDE_EXIT_FORCE
# Below this speed the normal gas/brake path runs (stop-and-go)
MIN_SPEED = 8.0  # m/s, ~18 mph

# Lead following (owner 2026-12-18). Under a lead plan the stock path ran the gas lookup right down to force 0 and the gas
# dithered (a 0.3 s dip to ~30 and back, 5.8 times a minute on routes 0d-17; real brake requests were only 1.4 a minute and
# mostly real: median deepest ask -1.2 m/s^2). Replay of those 19 min with this band (force domain, REPLAY ONLY, never driven):
# A-B-A reversals within 3 s 5.25 -> 1.18 a minute, episodes under 1 s 5.35 -> 1.70 a minute, 33 % of the time coasting, the
# force asked but not delivered while coasting 0.09 mean / 0.23 p95 m/s^2. The band does not make braking rarer: the real brakes stay.
# Under a lead plan the plan's force stays in a coast band: zero-torque glide from LEAD_BRAKE_FORCE up to LEAD_LOAD_ENTER, gas only
# above it (back to the glide under LEAD_LOAD_EXIT), a brake request only below LEAD_BRAKE_FORCE (was -0.20, the stock edge's).
# Once braking, the brake edge owns the release (its -0.02 release and 1.5 s hold), so a request that wobbles near zero cannot
# end a brake early. No minimum hold on the coast: a hold would delay real braking (replay: up to 196 hard-brake frames).
LEAD_BRAKE_FORCE = -0.30
LEAD_LOAD_ENTER = 0.15
LEAD_LOAD_EXIT = 0.08
# First touch (the brake-edge on threshold moved from -0.20 to -0.30, so the first request can be 0.1 harder): a brake request that
# turns on under a lead ramps in from zero over this long, so the car does not step from a
# coast into the request. A request at or below LEAD_SOFT_START_SKIP is sent in full at once (never delays a real brake).
LEAD_SOFT_START_S = 0.5
LEAD_SOFT_START_SKIP = -0.6
# Hard-braking lead (route 00000038--ffd311547d seg 232, 2026-12-22: the lead braked at -2 and the first real brake went out about
# 0.3 s late, 0.1 s of it from the -0.30 threshold and the rest from the soft start). While a radar lead closes and brakes this
# hard the brake turns on at the stock edge's -0.20 and is sent in full. Enter and exit differ so aLeadK noise cannot chatter.
HARD_LEAD_ACCEL = -1.5         # m/s^2, the lead's own accel
HARD_LEAD_ACCEL_EXIT = -1.0
HARD_LEAD_CLOSING = 0.5        # m/s
HARD_LEAD_CLOSING_EXIT = 0.2


def hard_lead(lead, active: bool) -> bool:
  """lead (brake_onset.LeadBrake or None) is closing and braking hard; active: it was on the last frame."""
  if lead is None:
    return False
  return bool(lead.a_lead <= (HARD_LEAD_ACCEL_EXIT if active else HARD_LEAD_ACCEL) and
              lead.closing > (HARD_LEAD_CLOSING_EXIT if active else HARD_LEAD_CLOSING))


def lead_soft_start(accel: float, elapsed_s: float) -> float:
  """The brake request ramped in over LEAD_SOFT_START_S from zero; never harder than accel, sent in full after the ramp or
  for a request at or below LEAD_SOFT_START_SKIP."""
  if accel >= 0.0 or accel <= LEAD_SOFT_START_SKIP or elapsed_s >= LEAD_SOFT_START_S:
    return accel
  return accel * max(elapsed_s, 0.0) / LEAD_SOFT_START_S

# GLIDE gas: a fixed command at about zero motor torque. The lookup's force 0 (gas ~145) is not zero torque on the Accord
# hybrid: route 00000005--252bea28c6 measured 0x130 GAS_PEDAL_2.ENGINE_TORQUE_ESTIMATE +144 Nm at gas 145 (and the car
# still accelerating +0.19 m/s^2 over a true coast, 56 s of glide), -70 at gas 0-50, +51 at 50-100; zero near gas 20-50.
GLIDE_GAS = 20.0  # was 30: 30 read slightly positive on the power gauge (owner 2026-12-18); 20 is the floor test_glide_gas allows
# Gas falls to GLIDE_GAS at this rate (units/s) so entering a glide from cruise (~290) is not a ~-0.25 m/s^2 step
GLIDE_GAS_RAMP = 250.0

# City load cap, net force m/s^2
CITY_LOAD_CAP = 0.30
# Highway cap: DWL_FRACTION of the learned declutch force at this speed (owner 2026-12-12: "declutch point minus 15 %"),
# never under the flat road load plus HIGHWAY_CAP_MIN_HEADROOM (else the car could not hold speed on a flat road).
# The declutch force is the net powertrain force (m/s^2) at which the hybrid leaves lockup (direct drive) for serial
# mode; DeclutchLearner learns it per speed from the car's own kickdowns and from lockup holding under load.
DWL_FRACTION = 0.85        # up to DWL_FRACTION_BP[0]
# Above about 75 mph drag alone is most of a 0.85 x declutch cap (80 mph: drag 0.354 against a prior cap of 0.383), so
# the margin narrows to 5 % there (owner 2026-12-12: "hold throttle 5 % below it vs 15 %"). The learner ends a little
# under the true point (bracketed by the last force lockup held), and a kickdown at the cap lowers it again.
DWL_FRACTION_BP = [31.3, 33.5]   # m/s (70, 75 mph)
DWL_FRACTION_V = [DWL_FRACTION, 0.95]


def dwl_fraction(v_ego: float) -> float:
  return float(np.interp(v_ego, DWL_FRACTION_BP, DWL_FRACTION_V))

HIGHWAY_CAP_MIN_HEADROOM = 0.03
# Prior for an unlearned speed: route 00000005--252bea28c6 held lockup to about force 0.37 (gas 414, p99, 35-46 mph)
# with no kickdown, so the declutch force is above that; 0.45 gives a first cap of 0.38.
DECLUTCH_PRIOR = 0.45
DECLUTCH_MIN = 0.25
DECLUTCH_MAX = 0.90
# m/s (49, 58, 67, 76, 80, 90 mph). Each speed learns into its own neighbouring bins; nothing is learned outside
# DECLUTCH_BP[0] - 2 .. DECLUTCH_BP[-1] + 1 m/s (90 mph and up no longer pulls the 76 mph value).
DECLUTCH_BP = [22.0, 26.0, 30.0, 34.0, 36.0, 40.0]
# Lockup (direct drive) on the Accord hybrid: engine rpm locked to road speed. Route 00000005--252bea28c6: a single
# narrow peak at 75-80 rpm per m/s (1164 samples at 35-46 mph); 60 mph locked is about 2080 rpm.
LOCKUP_RPM_PER_MPS = 77.5
LOCKUP_RATIO_TOL = 4.0         # rpm per m/s
ENGINE_ON_RPM = 300.0
KICKDOWN_RPM_MARGIN = 150.0    # rpm over the locked rpm: the engine revving free of the wheels (serial mode)
# Learning brackets the declutch force from both sides, only while Drive with Load drives (cruise plan, no pedals):
#  - lockup held at force f for HOLD_CONFIRM_S (the lowest force of that window) means declutch >= f: the estimate rises
#    to f at once (a measured lower bound)
#  - a kickdown (KICK_CONFIRM_S of rpm over the locked line, after LOCK_MIN_S locked) at force f moves the estimate
#    KICK_LEARN of the way to f, up or down. f is the last force lockup still held: the force can step past the declutch
#    in one frame (RECOVER rises up to 60 gas per frame), so the kickdown frame's own force overstates it
#  - LOAD at the cap never raises it (it holds 85 % of the estimate, below it by design): the upward evidence comes from
#    the pushes past the cap the mode already makes (RECOVER below the band). A probe that crept the cap up in LOAD
#    settled where the cap, not the estimate, met the declutch: the 15 % margin gone and a kickdown every ~30 s of climb
#  - a kickdown still on at the cap KICK_REPEAT_S after a confirmed one counts again (the cap is still too high; at worst
#    the estimate undershoots by the hybrid's relock hysteresis, and the next push past the cap raises it again); one that starts
#    without a second of lockup before it (a climb pushing straight through) counts once it has stayed on at the cap for
#    KICK_REPEAT_S. Either way never from a force under road load + KICK_ABOVE_ROAD, so a long serial-mode stretch at
#    a steady cruise force can pull the cap down at most to that, and the next push past the cap raises it again
# Kickdowns that say nothing about the declutch are ignored: under KICK_MIN_FRACTION of the estimate or under road load
# + KICK_ABOVE_ROAD (a low-load unlock: charging, an engine restart), or with the flat-road load already at
# DRAG_FORCED_FRACTION of the estimate (drag forces it, e.g. 90 mph).
LOCK_MIN_S = 1.0
KICK_CONFIRM_S = 0.3
KICK_MIN_FRACTION = 0.6
KICK_ABOVE_ROAD = 0.02   # a charging unlock on a flat road happens at road load itself
DRAG_FORCED_FRACTION = 0.95
KICK_LEARN = 0.5
KICK_REPEAT_S = 2.0
HOLD_CONFIRM_S = 0.5
DECLUTCH_VERSION = 2       # version 1 maps (four bins to 76 mph) are refused: the prior is used instead

# HOLD: HighwayThrottle's gas, and BoschLongitudinal's name for the steady throttle behind a lead (bosch_lead_hold.py) too
MODE_PASS, MODE_LOAD, MODE_GLIDE, MODE_RECOVER, MODE_HOLD = "pass", "load", "glide", "recover", "hold"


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


class DeclutchLearner:
  """The declutch force (net force, m/s^2) per speed, bracketed from lockup holding (a lower bound) and kickdowns."""
  def __init__(self, dt: float):
    self.dt = dt
    self.est = [DECLUTCH_PRIOR] * len(DECLUTCH_BP)
    self.state = "unknown"
    self.events = 0          # kickdowns learned this drive
    self.changed = False
    self._reset_episode()

  def _reset_episode(self):
    self.locked_s = 0.0
    self.kick_s = 0.0
    self.hold_window: list[float] = []
    self.kick_onset_force = None
    self.last_locked_force = None
    self.first_kick = None

  def estimate(self, v_ego: float) -> float:
    return float(np.interp(v_ego, DECLUTCH_BP, self.est))

  @staticmethod
  def _weights(v_ego: float):
    if not DECLUTCH_BP[0] - 2.0 <= v_ego <= DECLUTCH_BP[-1] + 1.0:
      return None
    idx = int(np.clip(np.searchsorted(DECLUTCH_BP, v_ego) - 1, 0, len(DECLUTCH_BP) - 2))
    frac = float(np.clip((v_ego - DECLUTCH_BP[idx]) / (DECLUTCH_BP[idx + 1] - DECLUTCH_BP[idx]), 0.0, 1.0))
    return ((idx, 1.0 - frac), (idx + 1, frac))

  def _learn(self, v_ego: float, target: float, gain: float, raise_only: bool = False):
    for k, weight in self._weights(v_ego) or ():
      new = self.est[k] + gain * weight * (target - self.est[k])
      if raise_only:
        new = max(new, self.est[k])
      self.est[k] = float(np.clip(new, DECLUTCH_MIN, DECLUTCH_MAX))
    self.changed = True

  def _informative(self, f_kick: float, est: float, road_load: float | None) -> bool:
    if road_load is not None and (f_kick < road_load + KICK_ABOVE_ROAD or road_load >= DRAG_FORCED_FRACTION * est):
      return False
    return f_kick >= KICK_MIN_FRACTION * est

  def observe(self, force: float, v_ego: float, engine_rpm: float | None, active: bool,
              road_load: float | None = None, at_cap: bool = False):
    """One frame: the net force actually commanded (after the gas ramps), only while Drive with Load drives."""
    self.state = lockup_state(engine_rpm, v_ego)
    if not active or self._weights(v_ego) is None:
      self._reset_episode()
      return
    est = self.estimate(v_ego)
    if self.state == "locked":
      self.locked_s += self.dt
      self.kick_s = 0.0
      self.kick_onset_force = None
      self.last_locked_force = force
      self.first_kick = None
      self.hold_window.append(force)
      del self.hold_window[:-max(1, int(round(HOLD_CONFIRM_S / self.dt)))]
      held = min(self.hold_window)
      if self.locked_s >= HOLD_CONFIRM_S and held > est:
        self._learn(v_ego, held, 1.0, raise_only=True)  # lockup held there: the declutch is at least that
    elif self.state == "kickdown":
      self.hold_window.clear()
      if self.kick_onset_force is None:
        self.kick_onset_force = force if self.last_locked_force is None else min(force, self.last_locked_force)
      self.kick_s += self.dt
      if self.first_kick is None:
        after_lock = self.locked_s >= LOCK_MIN_S and self.kick_s >= KICK_CONFIRM_S
        # a climb can push the force through the declutch before a full second of lockup: a kickdown that stays on at the
        # cap for KICK_REPEAT_S, clearly above road load, is the cap's own (bounded: never under road load + 0.02)
        at_cap_kick = at_cap and self.kick_s >= KICK_REPEAT_S
        if after_lock or at_cap_kick:
          f_kick = self.kick_onset_force  # where lockup let go, also when counted late (the cap force would overstate it)
          if self._informative(f_kick, est, road_load):
            self._learn(v_ego, f_kick, KICK_LEARN)
            self.events += 1
            self.first_kick = f_kick
            self.kick_s = 0.0
          self.locked_s = 0.0
      elif at_cap and self.kick_s >= KICK_REPEAT_S:
        if self._informative(force, est, road_load):
          self._learn(v_ego, force, KICK_LEARN)
          self.events += 1
        self.kick_s = 0.0
    else:
      self._reset_episode()

  def to_dict(self) -> dict:
    return {"version": DECLUTCH_VERSION, "bp": list(DECLUTCH_BP), "est": [round(x, 4) for x in self.est]}

  def load(self, data) -> bool:
    try:
      if data.get("version") != DECLUTCH_VERSION or list(data.get("bp", [])) != list(DECLUTCH_BP):
        return False
      est = [float(x) for x in data["est"]]
      if len(est) != len(DECLUTCH_BP) or not all(DECLUTCH_MIN <= x <= DECLUTCH_MAX for x in est):
        return False
    except (AttributeError, KeyError, TypeError, ValueError):
      return False
    self.est = est
    return True


def load_cap(v_ego: float, band: Band, road_load: float | None = None, declutch: float = DECLUTCH_PRIOR) -> float:
  """Efficient powertrain load ceiling (net force, m/s^2): on the highway dwl_fraction(v) of the declutch force, never under
  the flat road load (wind at v_ego) plus HIGHWAY_CAP_MIN_HEADROOM."""
  if not band.highway or road_load is None:
    return CITY_LOAD_CAP
  return float(max(dwl_fraction(v_ego) * declutch, road_load + HIGHWAY_CAP_MIN_HEADROOM))


def kickout_gas(v_ego: float) -> float:
  """The most gas either hold sends to stay in direct drive, whatever was learned."""
  return float(np.interp(v_ego, KICKOUT_GAS_BP, KICKOUT_GAS_V))


class HighwayThrottle:
  """The cruise gas on the highway once the car is at its set speed: one foot that moves slowly, with one lever (`edge_share`)
  that raises it to the edge load as the speed nears the band bottom, and the push past that load after falling out of the
  band. It only ever decides gas: every brake decision is made before it, on the plan. Its position is the gas last sent."""
  def __init__(self, dt: float):
    self.dt = dt
    self.trim = 0.0            # gas this car, wind and road need over HOLD_GAS; kept between episodes
    self.bias = 0.0            # m/s^2 the car's own pitch reads over the map; kept too
    self.clear()

  def clear(self):
    self.v_set = None          # the set speed this episode belongs to
    self.approach = False      # still on the way up to the set speed: the plan drives
    self.fell_out = False      # the hold itself lost the band bottom (a hill, a headwind), until PUSH_END_FRACTION
    self.slowed = 0.0          # m/s other plans asked off lately
    self.push = 0.0            # m/s^2 past the edge load
    self.edge_share = 0.0      # 0: the hold alone .. 1: the edge load (plus the push)
    self.glide_until = None    # m/s over the set speed at which the glide in progress ends
    self.taking_over = True    # another path sent the last gas: from there at GLIDE_GAS_RAMP
    self.moving = True         # still-foot hysteresis
    self.idle_s = 0.0
    self.v_slow = None         # speed through PUSH_ACCEL_TAU: v_ego less this, over the tau, is the trend
    self.v_hold = self.hill = 0.0  # speed and grade the hold sees, set on the first frame
    self.ahead = 0.0           # gas the map adds or takes

  def idle(self, plan_accel: float | None = None, same_episode: bool = False):
    """A frame another path drives, asking plan_accel. The episode is remembered for EDGE_MEMORY_S, or as long as it lasts
    (same_episode: the over-speed brake)."""
    self.taking_over = self.moving = True
    self.idle_s += self.dt
    self.slowed += max(0.0, -(plan_accel or 0.0)) * self.dt
    if self.slowed > SLOWED_TOL:
      self.approach, self.fell_out, self.slowed = True, False, 0.0
    if self.idle_s > EDGE_MEMORY_S and not same_episode:
      self.clear()

  def same_set(self, v_set: float) -> bool:
    return self.v_set is not None and abs(v_set - self.v_set) <= 0.1

  def update(self, plan_force: float, v_ego: float, v_set: float, band: Band, cap: float, edge: float, hill: float,
             last_gas: float, gas_of, ease: float = 1.0, preview=None) -> float | None:
    """The gas for this frame, or None while the plan drives an approach to the set speed. cap, edge: net forces;
    gas_of: the gas lookup for a net force; last_gas: the gas sent on the last frame, whoever sent it; ease: ceiling_ease;
    preview: the grade ahead or None."""
    dt, short, top = self.dt, v_set - v_ego, min(gas_of(cap), KICKOUT_SHARE * kickout_gas(v_ego))
    if not self.same_set(v_set):
      self.clear()             # a new set speed is a new way up (or down) to it
      self.v_set = v_set
      self.approach = short > RECOVER_END_TOL
      self.glide_until = 0.0 if -short > HIGHWAY_GLIDE_ABOVE else None
    fresh = self.v_slow is None or self.idle_s > PUSH_ACCEL_TAU / 2
    if fresh:
      self.v_slow = self.v_hold = v_ego  # no trend across a gap (a one-frame source flip is not one)
      self.hill = hill
    self.idle_s = 0.0
    self.slowed *= 1.0 - dt / EDGE_MEMORY_S
    accel = (v_ego - self.v_slow) / PUSH_ACCEL_TAU
    self.v_slow += accel * dt
    self.v_hold += (v_ego - self.v_hold) * dt / HOLD_SPEED_TAU
    self.hill += (hill - self.hill) * dt / GRADE_TAU
    ahead = 0.0
    if preview is not None:
      self.bias += (float(np.clip(hill - preview.here(v_ego), -HIGHWAY_BIAS_MAX, HIGHWAY_BIAS_MAX)) - self.bias) * dt / HIGHWAY_BIAS_TAU
      mean = hill + float(np.clip(preview.mean(v_ego, HIGHWAY_AHEAD_S, hill - self.bias) + self.bias - hill, *HIGHWAY_AHEAD_MAX))
      ahead = HIGHWAY_AHEAD_GAS * mean - GRADE_GAS * self.hill
      if ahead > 0.0:          # never against a plan that slows the car
        ahead *= float(np.interp(-short, HIGHWAY_AHEAD_OVER, (1.0, 0.0))) if ease == 1.0 else 0.0
    self.ahead = ahead if fresh else self.ahead + (ahead - self.ahead) * dt / HIGHWAY_AHEAD_TAU
    error = v_set - self.v_hold

    # out of the band: a car this hold let go gets the edge load and the push, one still on its way up the plan
    in_band = short <= band.below
    if not in_band:
      self.fell_out = not self.approach
    elif short <= PUSH_END_FRACTION * band.below:
      self.fell_out = False
    if not self.fell_out:
      self.push = max(self.push - PUSH_RELEASE_RATE * dt, 0.0)
    elif accel < EDGE_MIN_ACCEL:
      self.push = min(self.push + PUSH_RATE * dt, max(plan_force - edge, 0.0))
    elif accel - self.push >= EDGE_MIN_ACCEL:
      self.push = max(self.push - PUSH_RATE * dt, 0.0)  # the edge load would gain that by itself
    near = 1.0 if self.fell_out else float(np.interp(error / band.below, EDGE_BAND_FRACTIONS, (0.0, 1.0)))
    self.edge_share = 0.0 if self.approach else max(near, self.edge_share - EDGE_RELEASE_RATE * dt)

    # over the set speed: a glide just under the over-speed brake point, and down to a set speed that was lowered
    brake_at = band.above + band.overspeed_margin
    if self.glide_until is None and -short > brake_at - HIGH_GLIDE_SPAN:
      self.glide_until = brake_at - 2.0 * HIGH_GLIDE_SPAN
    elif self.glide_until is not None and -short <= self.glide_until:
      self.glide_until = None
    gliding = self.glide_until is not None

    # what the foot wants: the hold, raised to the edge load by its share
    center = CENTER_GAIN * error * float(np.interp(-error, CENTER_FIRM_BP, (1.0, CENTER_FIRM)))
    want = float(np.interp(v_set, HOLD_GAS_BP, HOLD_GAS_V)) + self.trim + center + GRADE_GAS * self.hill + self.ahead
    want = GLIDE_GAS if gliding else float(np.clip(want, GLIDE_GAS, top))
    edge_gas = min(gas_of(edge), kickout_gas(v_ego)) + gas_of(edge + self.push) - gas_of(edge)
    lift = self.edge_share * max(min(gas_of(plan_force), edge_gas) - want, 0.0)

    if short <= RECOVER_END_TOL or in_band and ease == 1.0 and (plan_force <= 0.0 or gas_of(min(plan_force, cap)) <= want):
      self.approach = False    # there, or the hold asks as much as the plan
    if in_band and not gliding and ease == 1.0:
      rate = (center + (lift if self.hill < TRIM_MAX_GRADE else 0.0)) / TRIM_TAU
      if GLIDE_GAS < want < top or (rate > 0.0) == (want <= GLIDE_GAS):  # not further into a limit
        self.trim = float(np.clip(self.trim + rate * dt, *TRIM_RANGE))
    if self.approach:
      if ease == 1.0:
        self.taking_over = self.moving = True
        return None
      # held up by a ceiling: the plan's own load (under LOAD's cap in the band, RECOVER's below it), eased
      want, lift = max(gas_of(max(min(plan_force, cap) if in_band else plan_force, 0.0)), GLIDE_GAS), 0.0

    gas = max(GLIDE_GAS, last_gas)  # in this order a NaN is dropped, not passed on for ever
    miss = GLIDE_GAS + ease * (want + lift - GLIDE_GAS) - gas
    share = self.edge_share if ease == 1.0 else 0.0  # under a ceiling a slow foot in the edge zone too
    still = 0.0 if gliding else min(4.0 * (1.0 - share), 1.0)
    self.moving = abs(miss) > still * (HOLD_DONE_GAS if self.moving else HOLD_DEAD_GAS)
    self.taking_over = self.taking_over and self.moving
    if not self.moving:
      return gas
    up = GLIDE_GAS_RAMP if self.taking_over else HOLD_GAS_RATE + share * (GLIDE_GAS_RAMP - HOLD_GAS_RATE)
    down = GLIDE_GAS_RAMP if ease < 1.0 else HIGH_GLIDE_RATE if gliding else up
    return gas + float(np.clip(miss, -down * dt, up * dt))


class CityHold:
  """The cruise gas at set speeds under the highway hold's. It decides gas only: brakes, and the push from below the band, are
  decided without it."""
  def __init__(self, dt: float):
    self.dt = dt
    self.trim = 0.0
    self.clear()

  def clear(self):
    self.v_set = None
    self.approach = True    # on the way up to the set speed the plan drives
    self.moving = self.taking_over = True
    self.idle_s = 0.0
    self.v_hold = self.hill = None
    self.ahead = 0.0        # what the map adds to the hill

  def same_set(self, v_set: float) -> bool:
    return self.v_set is not None and abs(v_set - self.v_set) <= 0.1

  def idle(self):
    self.taking_over = self.moving = True
    self.idle_s += self.dt
    if self.idle_s > EDGE_MEMORY_S:
      self.clear()

  def update(self, plan_force: float, v_ego: float, v_set: float, band: Band, cap: float, hill: float, last_gas: float, gas_of,
             ease: float, preview=None) -> float | None:
    if not self.same_set(v_set):
      self.clear()
      self.v_set = v_set
    fresh = self.hill is None or self.idle_s > PUSH_ACCEL_TAU / 2  # a one-frame source flip keeps what the map added
    self.idle_s = 0.0
    short = v_set - v_ego
    self.v_hold = v_ego if self.v_hold is None else self.v_hold + (v_ego - self.v_hold) * self.dt / HOLD_SPEED_TAU
    ahead = 0.0
    if preview is not None:
      ahead = preview.change(v_ego, CITY_AHEAD_S)
      if ahead > 0.0:  # the map alone never adds gas over the set speed, nor against a plan that slows the car
        ahead *= float(np.interp(-short, (0.0, band.above), (1.0, 0.0))) if ease == 1.0 else 0.0
    self.ahead = ahead if fresh else self.ahead + (ahead - self.ahead) * self.dt / CITY_GRADE_TAU
    self.hill = hill if self.hill is None else self.hill + (hill - self.hill) * self.dt / CITY_GRADE_TAU
    if short > band.below:
      self.approach = True    # RECOVER
    error = v_set - self.v_hold
    center = CITY_CENTER_GAIN * error
    want = float(np.interp(v_set, CITY_HOLD_BP, CITY_HOLD_V)) + self.trim + center + CITY_GRADE_GAS * (self.hill + self.ahead)
    fade = float(np.interp(-short, (band.above, band.above + CITY_FADE), (1.0, 0.0)))
    want = GLIDE_GAS + min(ease, fade) * (float(np.clip(want, GLIDE_GAS, CITY_MAX_GAS)) - GLIDE_GAS)
    if self.approach and short <= band.below and (short <= RECOVER_END_TOL or gas_of(min(plan_force, cap)) <= want):
      self.approach = False
    if self.approach:
      self.taking_over = self.moving = True
      return None
    if ease == 1.0 and fade == 1.0 and (GLIDE_GAS < want < CITY_MAX_GAS or (center > 0.0) == (want <= GLIDE_GAS)):
      self.trim = float(np.clip(self.trim + center * self.dt / CITY_TRIM_TAU, *CITY_TRIM_RANGE))
    gas = max(GLIDE_GAS, last_gas)  # in this order a NaN is dropped
    miss = want - gas
    self.moving = abs(miss) > (CITY_DONE_GAS if self.moving else CITY_DEAD_GAS)
    self.taking_over = self.taking_over and self.moving
    if not self.moving:
      return gas
    down = GLIDE_GAS_RAMP if ease < 1.0 or self.taking_over else CITY_GAS_RATE
    return gas + float(np.clip(miss, -down * self.dt, (GLIDE_GAS_RAMP if self.taking_over else CITY_GAS_RATE) * self.dt))


class DriveWithLoad:
  def __init__(self, dt: float, profile: str | None = DEFAULT_PROFILE):
    self.dt = dt
    self.profile = profile
    self.declutch = DeclutchLearner(dt)
    self.throttle = HighwayThrottle(dt)
    self.city = CityHold(dt)
    self.band = CITY_BAND
    self.cap = CITY_LOAD_CAP
    self.reset()

  def reset(self):
    self.mode = MODE_PASS
    self.gas = None          # the gas HighwayThrottle sends this frame; None: the force target goes through the lookup
    self.recovering = False
    self.braking = False
    self.hold_braking = False
    self.gliding_down = False
    self.gliding = False     # LOAD/GLIDE hysteresis state
    self.fast_glide = False  # GLIDE for a real slowdown: the glide gas is applied at once, not ramped
    self.lead_active = False   # update_lead_follow owns this frame (a lead plan source)
    self.lead_loading = False  # lead-following gas/glide hysteresis state

  def cruise_request(self, v_ego: float, v_set: float) -> float:
    """What a plain cruise plan asks inside the band and over it (starpilot/longitudinal/cruise_deadband.py)."""
    band = band_for(v_set, self.profile)
    return max(deadband_cruise_request(v_ego - v_set, band), edge_request(v_ego - v_set, band))

  def update(self, plan_force: float, v_ego: float, v_set: float, active: bool, long_state,
             raw_plan_force: float | None = None, plan_accel: float | None = None,
             road_load: float | None = None, engine_rpm: float | None = None, hill: float = 0.0, last_gas: float = 0.0,
             gas_of=None, resuming: bool = False, preview=None) -> tuple[float, bool]:
    """(force target, brakes allowed). active: long control on and no driver pedal. plan_accel: the planner's own
    accel request; without it no decel counts as the cruise trim (brakes on the plan alone, the safe side).
    raw_plan_force: the planner's force before brake-onset shaping; the brake decision uses the deeper of the two, so
    shaping that softens a lead's brake request can never hold the car in a glide. road_load feeds the highway cap
    (without it the city cap applies); engine_rpm is unused here: the declutch learner observes the commanded force
    after the gas ramps through observe_commanded(). hill, last_gas, gas_of: for HighwayThrottle, whose gas is left in
    self.gas (without gas_of it is off). resuming: an inactive frame, but only because the plan has not been cruise for
    long enough yet, or is the model's for a moment: the brakes are stock, and a hold it interrupted keeps the gas. preview: the grade ahead, for both holds."""
    self.gas = None
    brake_force = plan_force if raw_plan_force is None else min(plan_force, raw_plan_force)
    self.band = band = band_for(v_set, self.profile)
    self.cap = load_cap(v_ego, band, road_load, self.declutch.estimate(v_ego))
    speed_error = v_ego - v_set
    # cruise_only: the plan is no more than the dead zone's own cruise ask (0 in the band, the gentle over-band trim
    # above it, the recover push below it). Anything deeper is a real slowdown (a lead, a curve, a speed limit, or the
    # stock trim with the dead zone off under a ceiling), and real slowdowns are decided on the plan's accel, not on the
    # net force: a lead asking -0.6 at 70 mph is only force -0.33, which the old -0.45 force threshold glided.
    own = deadband_cruise_request(speed_error, band)
    cruise_only = plan_accel is not None and plan_accel >= own - CRUISE_TRIM_TOL
    ease = ceiling_ease(plan_accel, own, brake_force - (plan_accel or 0.0))
    in_range = long_state == LongCtrlState.pid and v_ego >= MIN_SPEED and v_set > 0.0
    steady = in_range and ease > 0.0 and road_load is not None and gas_of is not None
    can_hold = steady and edge_load_applies(band)
    can_city = steady and city_hold_applies(band, v_set)
    edge = max(EDGE_LOAD_FRACTION * self.declutch.estimate(v_ego), self.cap)
    if not (active and in_range):
      self.reset()
      if resuming and can_hold and self.throttle.same_set(v_set):
        self.gas = self.throttle.update(plan_force, v_ego, v_set, band, self.cap, edge, hill, last_gas, gas_of, ease, preview)
      else:
        self.throttle.idle(plan_accel)
      if resuming and can_city and self.city.same_set(v_set):
        self.gas = self.city.update(plan_force, v_ego, v_set, band, self.cap, hill, last_gas, gas_of, ease, preview)
      else:
        self.city.idle()
      return plan_force, True

    overspeed = speed_error > band.above + band.overspeed_margin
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
      self.throttle.idle(None if cruise_only else plan_accel, same_episode=cruise_only)
      self.city.idle()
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
      # hand the brake edge the force that decided the brake: the onset-shaped one can sit above its -0.20 on threshold
      # while the unshaped one is under it, and the edge would then send lookup gas (a push) with no brake request
      # Within the hold the edge must actually brake: after a glide frame it starts fresh and turns on only under its
      # -0.20 threshold, so a force between that and the hold's release (-0.05) would send lookup gas (a push) instead.
      # The ACCEL_COMMAND stays the plan's (BoschLongitudinal does not shift it on brake frames), so on a descent the ACC
      # holds the plan's ~0 accel at the band top on regen rather than cycling brake/glide.
      self.mode = MODE_PASS
      return min(plan_force, brake_force, OVERSPEED_GLIDE_FORCE - 0.01), True

    if can_hold:
      self.gas = self.throttle.update(plan_force, v_ego, v_set, band, self.cap, edge, hill, last_gas, gas_of, ease, preview)
    else:
      self.throttle.idle(plan_accel)  # a real slowdown, if a gentle one: the plan drives again on this frame
    if can_city:
      self.gas = self.city.update(plan_force, v_ego, v_set, band, self.cap, hill, last_gas, gas_of, ease, preview)
    else:
      self.city.idle()
    if self.gas is not None:
      self.recovering = self.gliding_down = self.gliding = False
      # past the edge a kickdown is expected and its force says nothing about the declutch point
      self.mode = MODE_RECOVER if self.throttle.push > 0.0 else MODE_HOLD
      return plan_force, False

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
    self.gliding = plan_force <= (GLIDE_EXIT_FORCE if self.gliding else 0.0)
    if self.gliding or self.gliding_down:
      self.mode = MODE_GLIDE
      return 0.0, False
    self.mode = MODE_LOAD
    load_max = self.cap
    if edge_load_applies(band) and road_load is not None:
      load_max = float(np.interp(-speed_error / band.below, EDGE_BAND_FRACTIONS, (self.cap, edge)))
    return float(np.clip(plan_force, 0.0, load_max)), False

  def update_lead_follow(self, plan_force: float, v_ego: float, long_state, edge_braking: bool,
                         hard: bool = False) -> tuple[float, bool]:
    """(force target, brakes allowed) for a lead plan source (the cruise logic above never sees one). edge_braking: the brake
    edge is on, so the edge keeps the decision until it releases. hard: hard_lead(), the stock threshold instead of the band's.
    Below MIN_SPEED or off the pid state it is stock."""
    self.lead_active = False
    if not (long_state == LongCtrlState.pid and v_ego >= MIN_SPEED):
      self.reset()
      self.lead_loading = False
      return plan_force, True
    self.lead_active = True
    self.recovering = self.braking = self.hold_braking = self.gliding_down = self.gliding = self.fast_glide = False
    if edge_braking or plan_force < (OVERSPEED_GLIDE_FORCE if hard else LEAD_BRAKE_FORCE):
      self.mode = MODE_PASS
      self.lead_loading = False
      return plan_force, True
    self.lead_loading = plan_force > (LEAD_LOAD_EXIT if self.lead_loading else LEAD_LOAD_ENTER)
    if self.lead_loading:
      self.mode = MODE_LOAD
      return plan_force, False
    self.mode = MODE_GLIDE
    return 0.0, False

  def observe_commanded(self, force: float, v_ego: float, engine_rpm: float | None, active: bool,
                        road_load: float | None = None):
    """The net force the car actually commanded this frame (after the gas ramps), for the declutch learner. active:
    Drive with Load drives this plan (the same condition update() got): stock lead/e2e frames teach nothing."""
    at_cap = self.mode in (MODE_LOAD, MODE_HOLD) and force >= 0.95 * self.cap
    self.declutch.observe(force, v_ego, engine_rpm, active and self.mode != MODE_PASS, road_load, at_cap)
