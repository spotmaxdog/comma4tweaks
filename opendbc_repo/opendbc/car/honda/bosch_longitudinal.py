import math

import numpy as np

from opendbc.car import ACCEL_MAX_TAKEOFF, ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, structs
from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
from opendbc.car.common.pid import PIDController
from opendbc.car.honda.bosch_gas_alpha import ALPHA_MAX, ALPHA_MIN, GasAlphaStore
from opendbc.car.honda.bosch_coast_learner import CivicCoastLearner, clamp_decel, coast_prior
from opendbc.car.honda.bosch_launch import LaunchGainLearner, LaunchWindow
from opendbc.car.honda.brake_onset import (BRAKE_ONSET_CALIB, BrakeOnsetCompensation, LeadBrake, LeadReliefFade, OVERSHOOT_GAIN,
                                             OVERSHOOT_TAU_S)
from opendbc.car.honda.bosch_dwl import (DEFAULT_PROFILE, GLIDE_GAS, GLIDE_GAS_RAMP, MIN_SPEED, MODE_GLIDE, MODE_HOLD, MODE_LOAD, MODE_PASS,
                                           DriveWithLoad, hard_lead, lead_soft_start)
from opendbc.car.honda.bosch_lead_hold import (HOLD_GAS_MAX, HOLD_LEAD_ACCEL, HOLD_MIN_SPEED, HOLD_PLAN_MIN, LOW_CUT_PLAN, LOW_SPEED, FollowLead,
                                               LeadHold, cap_gas, lead_slows)
from opendbc.car.honda.bosch_lane_change_dip import LaneChangeDip
from opendbc.car.honda.bosch_mild_brake import BRAKE, COAST, GAS, RESTORE, MildCoast
from opendbc.car.honda.hill_preview import HillPreview
from opendbc.car.honda.bosch_creep_approach import CreepApproachGate
from opendbc.car.honda.bosch_resume_window import StandstillResumeWindow
from opendbc.car.honda.bosch_low_speed_brake import LowSpeedBrakeAssist
from opendbc.car.honda import odyssey_gas_response
from opendbc.car.honda.set_speed import set_speed_factor
from opendbc.car.honda.bosch_gas_learner import CIVIC_CALIB, CRV_CALIB, ODYSSEY_CALIB, CivicGasLearner, LEARN_VERSION, gas_lookup_accel
from opendbc.car.honda.insight_long import InsightLearners
from opendbc.car.honda.values import CAR, CruiseButtons, HondaFlags, insight_gas_offset_enabled

LongCtrlState = structs.CarControl.Actuators.LongControlState
# Cars on the ns live gas learner, each with its own calibration; every other car keeps the shared learner.
GAS_LEARNER_CALIB = {CAR.HONDA_CIVIC_BOSCH: CIVIC_CALIB, CAR.HONDA_CRV_5G: CRV_CALIB, CAR.HONDA_ODYSSEY_5G_MMR: ODYSSEY_CALIB}

# Insight wind tuning shared by the original and signed gas profiles. Evidence for the original:
# replay + limited road evidence, one 5.2 h drive by the Insight user.
# Wind factor: it drifted 1.0 -> 2.36 on that drive (compensation for the hill bias and the gas-map offset, not real wind;
# pinning it to 1.0 would under-supply gas in replay). Bounded here to [0.5, 1.5] and learned 3x slower: the step is
# 1 + wind_brake / speed, so a LARGER speed is a slower learner. The signed profile learns only during propulsion.
# Cars not listed keep speed 1000 (RDX 100) and the clip [0.1, 3.0] exactly.
WIND_LEARN_TUNE = {CAR.HONDA_INSIGHT: (3000.0, 0.5, 1.5)}  # (learn speed, wind factor lo, hi)

# Issue #305: after a Jetlink big->small model handover locationd's pitch jumped up to 23 deg in under a second and stayed wrong
# for over a minute, and the hill term turned it into near-full gas on a flat road. Real grades rarely exceed ~17 % (~10 deg)
# and rarely change faster than ~2 deg/s, so the pitch used for the hill term is clipped to +-BOSCH_HILL_PITCH_MAX and slew
# limited to BOSCH_HILL_PITCH_RATE (rad/s). The raw observed pitch (self.pitch) is unchanged and still feeds logging.
BOSCH_HILL_PITCH_MAX = math.radians(10.0)
BOSCH_HILL_PITCH_RATE = math.radians(2.0)  # rad/s

BOSCH_BRAKE_FORCE_ON = -0.12
BOSCH_BRAKE_FORCE_RELEASE = -0.02
# Bosch-A stop-and-go brake cycling, measured on the Civic (STATUS 263/265, route 0000001f--39b2448f7d). At 2-4 m/s with a command of
# -0.1..-0.3 the brake request toggled 15-25 times a minute: brake-on cut the gas from ~30-40 to 0, and every release
# jumped the gas straight to the 60-unit cap. Replay of this class on 1f's logged command, open loop, 50 Hz, with
# long-control drops resetting it, against the old path on the same harness (the state machine reproduces the
# logged BRAKE_REQUEST on 90.4 % of frames; no closed-loop gap or jerk numbers):
#   BOSCH_A_BRAKE_FORCE_ON: brake request only below -0.20, the bottom of the gas lookup, so the band between it and
#     -0.12 coasts with the gas off instead of braking. The only change that cuts toggles: 3.69 -> 3.17 per minute
#     (an earlier sim that ignored long-control drops said 2.11).
#   BOSCH_A_BRAKE_MIN_HOLD_S: once on, the request stays on this long unless the command asks for real acceleration
#     (above BOSCH_A_BRAKE_HOLD_ESCAPE). Holds under 1.5 s 27.6 % -> 16.7 %; the rest are long-control drops and the
#     escape (about 0.2 per minute, each shortening a hold by 0.04-0.4 s).
#   BOSCH_A_RELEASE_GAS_START / _RAMP_S: after a release the gas starts at most at 35 and reaches the lookup over 1 s,
#     instead of the 60 cap. Gas on the release frame 60 -> 35; mean over the first second 121 -> 81.
#   BOSCH_A_LAUNCH_GAS_RAMP_S: a release straight out of stopping (a launch from a stop, not a stop-and-go brake cycle)
#     ramps over 0.5 s instead. Route 0000007c--0ea998a750 16:59 (owner bookmark, "didn't want to move, I tapped the
#     gas"): openpilot released and sent gas 36 -> 232 over 0.8 s with no motion; clean launches on 7c/72/75/76 take
#     0.9-1.7 s from release to motion. Replay cannot model the car's standstill release, so the gain is unmeasured:
#     owner-approved road test 2026-11-03. The brake-cycling releases above keep the 1 s ramp.
# Stopping still forces the request on, and a long-control drop still clears it, exactly as before.
# Runs on every car with the Bosch-A radar harness (bosch_a_harness), owner 2026-10-24: the CR-V 5G is static only.
BOSCH_A_BRAKE_FORCE_ON = -0.20
# Accord only (measured on the car 2026-12-28: r48 segs 9-18, 28-29 and r45 raw CAN). With BRAKE_REQUEST=1 the car regens at a fixed
# coast floor (0x130 -154 Nm, 0.44 m/s^2 own decel, the same as the gas sentinel -30000 gives with no brake bit) for every
# ACCEL_COMMAND from +0.1 down to about -0.40. The r48 downhill brake taps latched this request on plans of -0.008..+0.03 that the
# hill term alone pushed under the force threshold; the brake bit changed nothing the sentinel coast was not already giving, and it
# added the BRAKE_LIGHTS bit, the 1.5 s hold and the release gas ramp. So the plan must ask for at least this much deceleration to
# start a brake request: a plan closer to zero coasts on the sentinel instead (the force under the lookup floor already sends it).
# Once on, the edge keeps its rules: the hold, the escape and the release (accel <= 0) are unchanged. Other cars keep accel <= 0.
BOSCH_A_BRAKE_PLAN_MIN = 0.02  # m/s^2
# Regen-paddle rolloff for a shallow brake request (Accord, measured on the same logs). The paddle's steady decel is a staircase of
# small steps: stage 0/1 = 0.42-0.45 m/s^2 (the coast floor the gas sentinel gives with no brake bit), stage 2 = 0.59, stage 3 =
# 0.82, stage 4 = 0.95; each pull adds 0.16-0.23 m/s^2. The car is not a slower actuator (a paddle step and a brake step both settle
# in 0.3-0.5 s; the brake's torque step has tau ~0.09 s and about 9 % overshoot at 38-40 mph): the owner reads decel generated this
# way as smooth up to the fourth step, so the controller gives the same deceleration path without the steps. Below about -0.40 the
# brake command tracks ACCEL_COMMAND about 1:1: -0.6 / -0.85 / -1.05 gave stage 2 / 3 / 4 (0.57-0.61 / 0.83-0.84 / 0.90-0.92 own
# decel at 32-39 mph). So a shallow brake request comes on as the paddle does: the brake bit turns on at the floor (-0.45, no step:
# the sentinel coast is already at that regen) and ACCEL_COMMAND ramps smoothly down to the request. Only the commanded accel moves;
# the brake edge and the gas do not see it.
BOSCH_A_PADDLE_FLOOR = -0.45       # m/s^2; where the ramp starts: just past the floor edge, about the sentinel coast the car is at
BOSCH_A_PADDLE_RATE = 0.6          # m/s^2 per s; from the floor to the paddle's deepest stage (-1.05) in 1.0 s
BOSCH_A_PADDLE_DEEPEST = -1.05     # m/s^2; the paddle's deepest stage (stage 4, 0.95-1.0): deeper requests are sent in full at once
BOSCH_A_PADDLE_SHALLOWEST = -0.40  # m/s^2; at or above this the car gives only the coast floor whatever the command: no ramp
BOSCH_A_PADDLE_MIN_V = 3.0         # m/s; below about 7 mph regen fades and the car blends friction: stock onset
BOSCH_A_BRAKE_MIN_HOLD_S = 1.5
BOSCH_A_BRAKE_HOLD_ESCAPE = 0.2
BOSCH_A_RELEASE_GAS_START = 35.0
BOSCH_A_RELEASE_GAS_RAMP_S = 1.0
BOSCH_A_LAUNCH_GAS_RAMP_S = 0.5
# Launch tune (Accord + Bosch-A, big-turbo swap; off by default, see set_launch_tune): the learner sees zero
# acceleration through the ~1 s launch dead time and winds the gas factor up 0.29-1.29 inside 3 s of a launch.
# A window opens at a controlled stop and ends FREEZE_S after first motion; inside it the learner is frozen and
# the lookup uses a fixed launch factor. 16 recorded launches: on a normal end the factor
# hand-over keeps the gas step-free; an abort (driver gas/brake, long-control drop) leaves the factors as found.
BOSCH_A_LAUNCH_FREEZE_S = 1.0        # s; the launch window ends this long after vEgo first exceeds BOSCH_A_LAUNCH_MOVE_V
BOSCH_A_LAUNCH_MOVE_V = 0.3          # m/s; the car counts as moving once vEgo first exceeds this
BOSCH_A_LAUNCH_FACTOR = 1.1          # fixed gas factor used by the lookup while the window is open
# plan sources the lead-following coast band (bosch_dwl.update_lead_follow) handles: a lead plan, and a cruise plan with a lead
# present ("cruise_shaped", drive_with_load_caller.plan_source: the lead shapers lower the target after the source was picked, so
# it is a lead-following plan in all but its label). A cruise plan that should stop is "cruise_stop" and stays stock.
# The Traffic personality fills gaps: the gas follows the plan up quicker than GLIDE_GAS_RAMP (1.5 m/s^2 in about a second), and a push
# that ends goes in half a second, not in three.
TRAFFIC_GAS_UP = 600.0     # units/s
TRAFFIC_GAS_DOWN = 1500.0  # units/s
LEAD_FOLLOW_SOURCES = frozenset({"lead0", "lead1", "cruise_shaped"})
CRUISE_SOURCE_DWELL_S = 0.5          # s of cruise plan source before Drive with Load reshapes the plan
# On a clear road the model and the cruise plan can ask the same to within 0.01 m/s^2, and the source then flips between them 8 times a
# second (route 00000045 seg 41, 74 mph): the hold came and went with it, 57 gas reversals in 20 s. So the hold rides through a model plan
# this short after a cruise one that asks no more than this under the cruise plan's own ask; anything deeper passes at once.
MODEL_FLIP_S = 0.5
MODEL_FLIP_TOL = 0.05                # m/s^2
MODEL_SAME_TOL = 0.02                # m/s^2: this near it the model asks what the cruise plan does, however long it is the source
# The lookup gives about 145 units for no force at all, whatever was learned, while 45 mph can take 70 to hold. So when a hold ends the
# plan's own gas can be far over the one that held the speed: the car sped up on a plan of -0.02. What the lookup was over the held gas
# therefore stays off it afterwards, whoever makes the plan, less this for every m/s the car falls behind the plan (a climb) and more
# for every one it runs ahead. It only ever lowers the lookup's gas, and a plan that speeds the car up ends it. What a held plan asked
# for itself is no part of it: 3 mph short on a 3 % climb that is +0.44, and taken off a plan of -0.01 the gas fell from 257 to 133
# units, the car sagged on, and the push back up went past KICKOUT_GAS. SIMULATED ONLY.
HOLD_OVER_GAIN = 200.0               # units per m/s
HOLD_OVER_END = 0.1                  # m/s^2; inside the band the cruise plan asks less
HOLD_OVER_MAX = 120.0                # units; a long descent must not store up more, the climb after it waits for it
# Accord hybrid creep feedforward (Bosch-A harness Accord with the HYBRID flag only). Incident route 7 (stop behind a
# stopped car at a light, crawl at 0.42-0.47 m/s to ~3 ft until the driver braked): with BRAKE_REQUEST=1, no pedals,
# aEgo 0.3 s after the command minus ACCEL_COMMAND, median by speed over the low-speed stops of routes 5 and 7
# (RCA stop-control, both verifiers): +0.46..+0.59 at 0.15-0.3 m/s, +0.53..+0.55 at 0.3-0.45, +0.46..+0.47 at
# 0.45-0.7, +0.18..+0.21 at 0.7-1.0, +0.16..+0.18 at 1.0-1.5, +0.07..+0.13 at 1.5-2.0. The same in stopping (+0.46)
# as in pid (+0.54) and not grade. So a -0.5 command held aEgo at ~0 (ev1 646-648) and -0.85 gave only -0.15 (ev2
# 744.5-746.6), and longcontrol has no integral (kiV [0.0], kp 0) to make it up. The table adds that shortfall back
# under a braking plan (target below CREEP_FF_TARGET_MAX); a plan above it (a pull-away, a lead departing) gets
# nothing on the same frame. Fitted-plant sim variant F: ev1 stops 3.33 m back (base 1.10 m), ev2 4.01 m (2.08 m);
# the plant was fitted to the same data, so that gain is optimistic.
CREEP_FF_BP = [0.05, 0.6, 1.0, 2.0]  # m/s, vEgo
CREEP_FF_V = [0.5, 0.5, 0.25, 0.0]   # m/s^2 of extra brake
CREEP_FF_TARGET_MAX = -0.1           # m/s^2; the plan target must be below this
CREEP_FF_V_MIN = 0.01                # m/s; none at a standstill

# Coast Before Braking (HondaBoschCoast, default on; replayed only, never road-tested). Level-road deceleration of the 2019
# Civic with no gas and no brake: 32 zero-pedal stretches, 56 s, fit docs/replays/2026-12-09-coast-replay.md section 2
# (95% CI on c0 is 0.12 to 0.29, so this is a first estimate). The wind term is added on both sides of the compare, so it
# cancels against the learner-scaled wind term inside the pedal force.
BOSCH_A_COAST_BP = [8.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0]  # m/s
BOSCH_A_COAST_DECEL = [0.214, 0.218, 0.225, 0.233, 0.242, 0.254, 0.268]  # m/s^2, positive = slowing
BOSCH_A_COAST_MIN_V = 8.0  # below it the brake edge and the gas are untouched
BOSCH_A_COAST_BRAKE_MARGIN = 0.15  # brake on below coast_force - this (never above BOSCH_A_BRAKE_FORCE_ON)
BOSCH_A_COAST_RELEASE_MARGIN = 0.03  # brake release above coast_force - this (never above BOSCH_BRAKE_FORCE_RELEASE)
# Coast never holds off the brake past this REQUEST, whatever the learned fit or wind convention says (2026-12-14 audit; ATM ports
# measured -0.68 without it). Static: our worst case is -0.538. Here the pedal force keeps the wind term (force = request + wind),
# so the edge compares force against FLOOR + that tick's wind term + its positive hill term.
BOSCH_A_COAST_BRAKE_ON_FLOOR = -0.50
BOSCH_A_COAST_RESUME_MARGIN = 0.10  # once coasting, gas resumes only when the force exceeds coast_force + this (replay D_M10)
# Coast dwell. Without it coast ended the first tick the force passed coast_force + RESUME_MARGIN, so planner noise of a few hundredths
# bounced gas -> coast -> gas. Evidence (2026-12-13 routes 163/165/166/167, open-loop replay of the real BoschLongitudinal with the
# learner bins seeded as on the car, 99.6 min engaged above 8 m/s; docs/replays/2026-12-13-coast-dwell-replay.md): the coast->gas
# exits all sit at force - coast_force = 0.11, i.e. at the 0.10 margin. Baseline 245 coast episodes (32 under 0.3 s), 51.2/h
# gas-coast-gas within 3 s, 5.31 transitions/min. Dwell sweep at override 0.30: 0.8 s 26.5/h, 1.2 s 23.5/h, 1.5 s 19.3/h,
# 1.6 s 6.6/h gas-coast-gas (episodes 190/186/161/161); 1.5 s is the top of the 1.0-1.5 s range asked for. The 3 s metric is noisy
# between 1.5 and 1.6 s, so the choice is the range limit, not a fitted optimum. Largest force-over-coast held in the replay
# was 0.297, so no tick was held that the 0.30 override would have released. REPLAY ONLY, no road evidence.
# For DWELL_S after coast starts the gas resumes only past coast_force + DWELL_OVERRIDE_MARGIN; after that the 0.10 margin above
# applies. Brake is not touched: braking ends coast on the same tick, and the brake edge thresholds are unchanged.
# Entry (2026-12-14): coast engages only when the gas request is at or below coast_force + ENTRY_MARGIN (the margin is the
# whole fix; a time delay was tried in replay and removed: it cut the coast share and raised the gas-coast-gas flicker). The
# plausibility of the learned fit is decided once per drive (CivicCoastLearner.freeze_plausible), so it cannot flip mid-drive.
BOSCH_A_COAST_ENTRY_MARGIN = 0.05        # m/s^2
BOSCH_A_COAST_DWELL_S = 1.5             # s
BOSCH_A_COAST_DWELL_OVERRIDE_MARGIN = 0.30  # m/s^2; a request this far above the coast force is real demand, not noise
# Brake soft start (coast band on only). A brake request that turns on straight out of a coast ramps the commanded accel
# from the coast force (converted to accel terms) to the request over SOFT_START_S, so the car does not step from a zero-pedal
# coast into a full request. It never brakes harder than the request and never softer than the coast force, ends at the request
# after SOFT_START_S, and is skipped for a request at or below SOFT_START_SKIP and while stopping. The brake edge is untouched.
# Values: Edward, EdwardApollo/openpilot-ptm-private 707bbcecae (ramp, skip) and fccd5862e0 (ramp starts from the coast force in
# accel terms), Accord. NOT yet validated on the Civic: static tests only.
BOSCH_A_COAST_SOFT_START_S = 0.5      # s; Edward 707bbcecae, Accord; not yet validated on the Civic
BOSCH_A_COAST_SOFT_START_SKIP = -1.0  # m/s^2; Edward 707bbcecae, Accord; not yet validated on the Civic (a request at or below it is sent in full)
# Coast guard (coast band on only). While the coast holds the gas closed over a gas the lookup would give (coast_withhold), a
# measured accel (aEgo, low-passed) that stays GUARD_DEFICIT below the commanded accel for GUARD_S hands the gas back to the
# lookup (coast_in and coast_withhold cleared), and the coast may not hold the gas closed again until the commanded accel has
# dropped GUARD_CLEAR below its value at the trip or GUARD_HOLD_S has passed. A brake request, a long-control drop, a pedal, a
# stop or leaving the coast speed range clear it too. The brake request is decided before the guard and never sees it.
# Values: Edward, EdwardApollo/openpilot-ptm-private dba1efd593, Accord (his replay: 13 drives, trips on 3 of 4 stretches that
# lost >= 0.25 m/s^2 against the request and on none of 35 others). NOT yet validated on the Civic: static tests only.
BOSCH_A_COAST_GUARD_DEFICIT = 0.25   # m/s^2; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_S = 0.7          # s; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_TAU = 0.3        # s, low-pass on aEgo for the deficit; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_CLEAR = 0.25     # m/s^2; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_HOLD_S = 10.0    # s; Edward dba1efd593, Accord; not yet validated on the Civic

# Low-speed brake PID and stopping ramp, ported from MVL (mvl-boston opendbc 0112-op-honda): 741ecc6bf (squash),
# c5138a28a (k_i 0.5 -> 1.0), 34ff44694 (error uses the accel before the PID), 87cbbd552 (stopping ramp via
# last_applied_brake), 770d31735 (stopping flag requires accel <= 0). Static and unit-test evidence only.
BOSCH_BRAKE_PID_V_MAX = 3.0
BOSCH_BRAKE_PID_RELEASE = 0.02          # per 50 Hz frame, MVL "release 1 m/s2 @ 50 Hz"
BOSCH_STOPPING_DECEL_RATE = 0.1         # m/s^2 per s; MVL 0.002 per 50 Hz frame
# Gas-alpha learner (see bosch_gas_alpha.py for the MVL mapping). Window is relative to the gas-on threshold.
GAS_ALPHA_WINDOW_LO = -0.5
GAS_ALPHA_WINDOW_HI = 0.1
GAS_ALPHA_MIN_SPEED = 1.0

# Grade fix (proposal, see WheelSpeedGrade): locationd's pose filter splits the accelerometer's forward force into
# gravity (pitch) and acceleration with the help of the vision speed. When the vision speed runs away from the
# wheel speed the acceleration it believes is wrong and the pitch takes the difference: 000000e8--abe091b90b
# t=693-705, vision speed +2.6 m/s over the wheels, filter acceleration +0.24 over the wheels, hill term -0.25..-0.36
# on a level road. The wheel speed knows the real acceleration, so the low-passed (filter acceleration - aEgo) is
# added back to the hill term. 8 drives, 147 min: mean |hill - reference| 0.059 -> 0.050, rows over 0.15 5.8 -> 3.1 %.
BOSCH_A_GRADE_FIX_TAU = 2.0          # s; low-pass on (pose-filter acceleration - aEgo)
BOSCH_A_GRADE_FIX_MAX = 0.5          # m/s^2; the most the fix moves the hill term
BOSCH_A_GRADE_FIX_BP = [5.0, 8.0]    # m/s; the fix fades in over this speed range (launches and crawling keep the plain pitch)

CLASSIC_BOSCH_CARS = frozenset((
  CAR.HONDA_NBOX_2G,
  CAR.HONDA_ACCORD,
  CAR.HONDA_CIVIC_BOSCH,
  CAR.HONDA_CIVIC_BOSCH_DIESEL,
  CAR.HONDA_CIVIC_2022,
  CAR.HONDA_CRV_5G,
  CAR.HONDA_CRV_HYBRID,
  CAR.HONDA_HRV_3G,
  CAR.HONDA_CITY_7G,
  CAR.ACURA_RDX_3G,
  CAR.ACURA_RDX_3G_MMR,
  CAR.HONDA_INSIGHT,
  CAR.HONDA_E,
  CAR.HONDA_E_ADVANCE,
  CAR.ACURA_MDX_4G,
  CAR.HONDA_ODYSSEY_5G_MMR,
  CAR.ACURA_TLX_2G,
  CAR.HONDA_FIT_4G,
  CAR.ACURA_INTEGRA,
  CAR.ACURA_ADX,
))
HONDA_BOSCH_RADARLESS = frozenset((
  CAR.HONDA_CIVIC_2022,
  CAR.HONDA_HRV_3G,
  CAR.HONDA_CITY_7G,
  CAR.HONDA_FIT_4G,
  CAR.ACURA_INTEGRA,
  CAR.ACURA_ADX,
))

def update_honda_bosch_braking(braking: bool, gas_pedal_force: float, stopping: bool, long_active: bool, accel: float = 0.0) -> bool:
  # accel is the planner request: while it asks for gas (> 0) the brake never comes on or stays on (downhill hill term alone
  # must not brake on a gas request), same rule as BoschABrakeEdge.
  if not long_active:
    return False
  if stopping:
    return True
  if braking:
    return accel <= 0.0 and gas_pedal_force <= BOSCH_BRAKE_FORCE_RELEASE
  return accel <= 0.0 and gas_pedal_force < BOSCH_BRAKE_FORCE_ON

class BoschABrakeEdge:
  """Bosch-A harness brake request with a deeper on threshold, a minimum hold and a gas ramp after release."""
  def __init__(self, dt: float, plan_min: float = 0.0):
    self.dt = dt
    # plan_min: m/s^2 the plan must ask for as decel before a brake request starts (the Accord, BOSCH_A_BRAKE_PLAN_MIN);
    # 0.0 = the stock rule, accel <= 0.0
    self.plan_min = float(plan_min)
    self.reset()

  def reset(self):
    self.braking = False
    self.hold_s = 0.0
    self.release_s = math.inf
    self.stopping = False
    self.ramp_s = BOSCH_A_RELEASE_GAS_RAMP_S
    self.limited = False  # read-only: the last limit_gas call lowered the gas (the launch learner reads it)

  def update(self, gas_pedal_force: float, stopping: bool, long_active: bool, coast_force: float | None = None,
             wind_force: float = 0.0, hill_brake: float = 0.0, accel: float = 0.0) -> bool:
    """coast_force None = the thresholds as they always were. Given, the on and release thresholds move down to it, and the
    brake-on floor applies. wind_force and hill_brake are the terms this tick added to gas_pedal_force: the floor is a request,
    so it adds the wind term and a positive hill term (a downhill, negative hill term never delays the brake).
    accel is the planner request: while it asks for gas (> 0) the brake never comes on or stays on past the hold, so a downhill
    hill term alone cannot push the force under the brake threshold (ports bob-unify-car 336bf04370)."""
    brake_on = BOSCH_A_BRAKE_FORCE_ON
    brake_release = BOSCH_BRAKE_FORCE_RELEASE
    if coast_force is not None:
      # the floor never rises above the stock on threshold (a steep uphill would otherwise put it there and brake earlier than coast
      # off), and the release never above the stock release
      floor_force = min(BOSCH_A_COAST_BRAKE_ON_FLOOR + wind_force + max(hill_brake, 0.0), BOSCH_A_BRAKE_FORCE_ON)
      brake_on = max(min(brake_on, coast_force - BOSCH_A_COAST_BRAKE_MARGIN), floor_force)
      brake_release = min(max(min(brake_release, coast_force - BOSCH_A_COAST_RELEASE_MARGIN),
                              brake_on + BOSCH_A_COAST_BRAKE_MARGIN - BOSCH_A_COAST_RELEASE_MARGIN), BOSCH_BRAKE_FORCE_RELEASE)
    if not long_active:
      self.reset()
      return False
    was_braking = self.braking
    was_stopping = self.stopping
    self.stopping = stopping
    if stopping:
      self.braking = True
    elif self.braking:
      held = self.hold_s < BOSCH_A_BRAKE_MIN_HOLD_S and gas_pedal_force <= BOSCH_A_BRAKE_HOLD_ESCAPE
      self.braking = held or (accel <= 0.0 and gas_pedal_force <= brake_release)
    else:
      # a request starts only when the plan asks for plan_min of decel (0.0: any non-positive request); once on, the hold and
      # the release below are unchanged
      self.braking = accel <= -self.plan_min and gas_pedal_force < brake_on
    if self.braking:
      self.hold_s = self.hold_s + self.dt if was_braking else 0.0
      self.release_s = math.inf
    else:
      if was_braking:
        self.release_s = 0.0
        self.ramp_s = BOSCH_A_LAUNCH_GAS_RAMP_S if was_stopping else BOSCH_A_RELEASE_GAS_RAMP_S
      else:
        self.release_s += self.dt
    return self.braking

  def release(self):
    """End the request now with no release gas ramp, as if it had never been made (limit_gas passes the gas through)."""
    if self.braking:
      self.braking = False
      self.release_s = math.inf

  def limit_gas(self, gas: float) -> float:
    """Gas after a brake release rises from BOSCH_A_RELEASE_GAS_START to the lookup over ramp_s (shorter for a launch)."""
    self.limited = False
    if self.braking or self.release_s >= self.ramp_s or gas <= BOSCH_A_RELEASE_GAS_START:
      return gas
    self.limited = True
    return BOSCH_A_RELEASE_GAS_START + (gas - BOSCH_A_RELEASE_GAS_START) * self.release_s / self.ramp_s


class ShallowBrakeRamp:
  """The regen paddle's gentle rolloff for a shallow brake request (Accord, BOSCH_A_PADDLE_*): ACCEL_COMMAND starts at the coast
  floor and ramps smoothly down to the request at BOSCH_A_PADDLE_RATE, the paddle's deceleration path without its steps. Never
  harder than the request (an easing request is followed at once) and never softer. A request deeper than BOSCH_A_PADDLE_DEEPEST,
  or one while stopping, behind a hard-braking lead, below BOSCH_A_PADDLE_MIN_V or already braking when the ramp was not running,
  is left to the stock path and sent in full at once."""
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.active = False
    self.level = 0.0  # the commanded accel being sent while the ramp runs, m/s^2

  def update(self, accel: float, braking: bool, was_braking: bool, stopping: bool, hard: bool, v_ego: float,
             soft_start: bool = False) -> float:
    """accel: the request this tick (m/s^2, after the onset relief and the lead first-touch ramp); braking: the brake edge's
    decision this tick; was_braking: last tick's; hard: behind a hard-braking lead; soft_start: the lead first-touch ramp owns
    this onset. Returns the accel to command."""
    if not braking:
      self.reset()
      return accel
    if not self.active:
      if was_braking or soft_start or stopping or hard or v_ego < BOSCH_A_PADDLE_MIN_V or not (BOSCH_A_PADDLE_DEEPEST < accel < BOSCH_A_PADDLE_SHALLOWEST):
        return accel
      self.active, self.level = True, max(accel, BOSCH_A_PADDLE_FLOOR)  # the floor first; a request above it starts at the request
      return self.level
    if stopping or hard or v_ego < BOSCH_A_PADDLE_MIN_V or accel <= BOSCH_A_PADDLE_DEEPEST:
      self.reset()  # urgent, deeper than the paddle or low speed: in full at once
      return accel
    if accel >= self.level:
      self.level = accel  # easing request: follow it at once, never harder than the request
    else:
      self.level = max(accel, self.level - BOSCH_A_PADDLE_RATE * self.dt)
    return self.level


# Civic creep gas trim (2026-12-22, ported from bob-unify-car): at 1.5-9 m/s a small request gets more than it asks for. One Civic in stop
# and go (gas on, brake off, request held within 0.15 m/s^2 for 1.2 s) ran +0.12 m/s^2 over at 1-2 m/s and +0.20..+0.28 at 2-8 m/s.
# Requests of 0.5 and up were about right, so the gas factor cannot fix it (it scales). The car then overshoots a creeping lead and brakes.
# The trim is taken off the gas table input: 0.25 = 136 gas = about 0.19 m/s^2 measured, less than the full error on purpose.
# The gas only goes down and never to zero where it was on (that added gas on/off flicker in the replay). The brake decision and the
# Smooth Launch window do not see it. Sized on bob-unify-car with ECON on; that branch also shapes the request in ECON and adds
# 0.037 m/s^2 to the Civic pedal force, which this branch does not. Replay only (on that branch), not driven.
CIVIC_CREEP_TRIM_V_BP = [1.5, 3.0, 7.0, 9.0]  # m/s
CIVIC_CREEP_TRIM_V = [0.0, 0.25, 0.25, 0.0]  # table input, m/s^2
CIVIC_CREEP_TRIM_FLOOR = 0.04  # table input above the zero-gas point, about 22 gas
CIVIC_CREEP_TRIM_ACCEL_BP = [0.3, 0.65]  # m/s^2 requested; full trim below, none above


def civic_creep_trim(v_ego: float, accel: float) -> float:
  return float(np.interp(v_ego, CIVIC_CREEP_TRIM_V_BP, CIVIC_CREEP_TRIM_V) * np.interp(accel, CIVIC_CREEP_TRIM_ACCEL_BP, [1.0, 0.0]))


def get_honda_bosch_wind_brake_mps2(v_ego: float) -> float:
  return float(np.interp(v_ego, [0.0, 13.4, 22.4, 31.3, 40.2], [0.0, 0.049, 0.136, 0.267, 0.441]))

def get_honda_bosch_coast_force(v_ego: float, wind_factor: float, decel: float | None = None) -> float:
  """Pedal force at which a closed throttle already gives the requested decel: -decel + wind(v) * wind_factor.
  decel is the total zero-pedal decel at v_ego. None (never passed by the controller: coast is off until the car's own learner
  is trusted) reads the 2019 Civic reference table, clamped; that table is a reference for tests, not a fallback."""
  if decel is None:
    decel = clamp_decel(float(np.interp(v_ego, BOSCH_A_COAST_BP, BOSCH_A_COAST_DECEL)))
  return -decel + get_honda_bosch_wind_brake_mps2(v_ego) * wind_factor


class WheelSpeedGrade:
  """Pitch for the hill term with the pose filter's acceleration error taken out (see BOSCH_A_GRADE_FIX_TAU)."""
  def __init__(self, dt: float):
    self.alpha = dt / (BOSCH_A_GRADE_FIX_TAU + dt)
    self.leak = 0.0  # low-passed (pose-filter acceleration along the car - wheel acceleration), m/s^2

  def update(self, pitch: float, filter_accel: float, a_ego: float, v_ego: float) -> float:
    if not (math.isfinite(pitch) and math.isfinite(filter_accel) and math.isfinite(a_ego) and math.isfinite(v_ego)):
      return pitch
    self.leak += self.alpha * ((filter_accel - a_ego) - self.leak)
    fix = float(np.clip(self.leak, -BOSCH_A_GRADE_FIX_MAX, BOSCH_A_GRADE_FIX_MAX)) * float(
      np.interp(v_ego, BOSCH_A_GRADE_FIX_BP, [0.0, 1.0]))
    return math.asin(float(np.clip(math.sin(pitch) + fix / ACCELERATION_DUE_TO_GRAVITY, -0.5, 0.5)))


def bosch_a_harness(cp):
  """A verified classic Bosch car running the Bosch-A radar harness (same car gate as BoschARadar)."""
  return (cp.carFingerprint in VERIFIED_BOSCH_A_CARS and not cp.radarUnavailable and
          not cp.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD))


def wheel_speed_grade_for(cp, coast_band_on: bool, dt: float) -> WheelSpeedGrade | None:
  """The wheel-speed grade fix, and only for an Accord on the Bosch-A harness with the coast band on (else None)."""
  if not (cp.brand == "honda" and cp.carFingerprint == CAR.HONDA_ACCORD and bosch_a_harness(cp) and coast_band_on):
    return None
  return WheelSpeedGrade(dt)


def corrected_orientation(grade: WheelSpeedGrade | None, orientation_xyz: list[float], filter_accel_x: float,
                          a_ego: float, v_ego: float) -> list[float]:
  """The orientation sent to the car controller: the pitch has the pose-filter acceleration error taken out only
  when the wheel-speed grade fix is active. The input list is returned unchanged when the fix is off; with it on,
  a new list is returned with only the pitch (index 1) changed, roll and yaw bit-identical."""
  if grade is None:
    return orientation_xyz
  out = list(orientation_xyz)
  out[1] = grade.update(out[1], filter_accel_x, a_ego, v_ego)
  return out


def qualified(cp):
  return (cp.brand == "honda" and cp.carFingerprint in CLASSIC_BOSCH_CARS and cp.flags & HondaFlags.BOSCH and
          not cp.flags & HondaFlags.BOSCH_CANFD and cp.openpilotLongitudinalControl and
          not cp.passive and not cp.dashcamOnly and not cp.notCar and
          bool(cp.flags & HondaFlags.BOSCH_RADARLESS) == (cp.carFingerprint in HONDA_BOSCH_RADARLESS))


class BoschLongitudinal:
  def __init__(self, cp, params, launch_tune=None):
    if not qualified(cp):
      raise ValueError("Honda road load requires its admitted classic Bosch profile")
    self.CP = cp
    self.params = params
    self.pitch = 0.0
    self.hill_pitch = 0.0  # guarded pitch for the hill term (issue #305): clipped and slew limited from self.pitch
    self.hill_pitch_seeded = False
    wind_tune = WIND_LEARN_TUNE.get(cp.carFingerprint)
    self.wind_bounds = (wind_tune[1], wind_tune[2]) if wind_tune is not None else None
    if wind_tune is not None:
      self.wind_learn_speed = wind_tune[0]
    else:
      self.wind_learn_speed = 100.0 if cp.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR) else 1000.0
    self.accel = 0.0
    self.gas = 0.0
    self.bosch_braking = False
    self.bosch_last_gas = 0.0
    # Civic Bosch runs the ns live gas learner (bosch_gas_learner.py); every other car keeps the shared learner below.
    calib = GAS_LEARNER_CALIB.get(cp.carFingerprint)
    self.civic_learner = CivicGasLearner(calib=calib) if calib is not None else None
    self.learner_version = LEARN_VERSION if self.civic_learner is not None else None
    # Odyssey 5G MMR only: the gas-response loop trims the gas in counts, so the learner is frozen while it is on
    # (two integrators on the same aEgo error would fight). Every other car keeps learn_enabled = True and no loop.
    self.gas_response = None
    self.gas_bridge_active = False
    self._prev_gas_positive = False
    if odyssey_gas_response.ODYSSEY_GAS_RESPONSE_ENABLED and cp.carFingerprint == CAR.HONDA_ODYSSEY_5G_MMR:
      self.gas_response = odyssey_gas_response.OdysseyGasResponse()
      self.civic_learner.learn_enabled = False
    self.learner_start_gas = calib.start_gasfactor if calib is not None else 1.0
    # Bosch-A harness cars only (owner 2026-10-24). The brake_onset.py fit and the edge numbers are from the Civic;
    # on the CR-V 5G they are static only. update() runs every other control frame.
    self.insight_learners = (InsightLearners(cp.longitudinalActuatorDelay, self.wind_learn_speed, self.wind_bounds)
                             if insight_gas_offset_enabled(cp) else None)
    bosch_a = self.insight_learners is None and bosch_a_harness(cp)
    onset_gain, onset_tau, *onset_cap = BRAKE_ONSET_CALIB.get(cp.carFingerprint, (OVERSHOOT_GAIN, OVERSHOOT_TAU_S))
    self.brake_onset = BrakeOnsetCompensation(2 * DT_CTRL, gain=onset_gain, tau_s=onset_tau, **(
      {"max_relief": onset_cap[0]} if onset_cap else {})) if bosch_a else None
    # The closing radar lead (or None), handed in with the plan source below; it fades the onset relief out (LeadReliefFade)
    self.lead_brake: LeadBrake | None = None
    self.lead_relief_fade = LeadReliefFade(2 * DT_CTRL)
    # the 10th-gen Accord on the Bosch-A harness (the same car gate as Drive with Load): the brake floor and the paddle
    # rolloff are measured on it
    accord_bosch = bool(bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD)
    self.brake_edge = BoschABrakeEdge(2 * DT_CTRL, plan_min=BOSCH_A_BRAKE_PLAN_MIN if accord_bosch else 0.0) if bosch_a else None
    self.paddle_ramp = ShallowBrakeRamp(2 * DT_CTRL) if accord_bosch else None
    # the Accord keeps its extra brake down to a crawl (bosch_low_speed_brake.V_HOLD_MIN); every other car as before
    self.low_speed_brake = LowSpeedBrakeAssist(2 * DT_CTRL, hold_to_crawl=cp.carFingerprint == CAR.HONDA_ACCORD) if bosch_a else None
    # Accord hybrid creep feedforward (CREEP_FF_*); creep_ff is the extra brake it added this frame (<= 0)
    self.creep_ff_enabled = bool(bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD and cp.flags & HondaFlags.HYBRID)
    self.creep_ff = 0.0
    # True while the brake request is on only because the creep feedforward pushed the force under
    # BOSCH_A_BRAKE_FORCE_ON: that request must not keep its BOSCH_A_BRAKE_MIN_HOLD_S hold (no gas, up to 1.5 s) into a
    # pull-away the plain force would have driven
    self.creep_ff_edge = False
    self.creep_approach = CreepApproachGate(2 * DT_CTRL)  # when creep braking may apply (bosch_creep_approach.py)
    # Standstill auto-resume window mirror (bosch_resume_window.py): selfdrived owns the hold and the alert; here only a
    # driver resume (RES or gas) out of a hold disarms the creep feedforward. RES is read as the SCM_BUTTONS level and
    # edged here, since update() runs every other frame and would miss half of the one-frame buttonEvents.
    self.resume_window = StandstillResumeWindow(2 * DT_CTRL) if self.creep_ff_enabled else None
    self.resume_button_prev = False
    # Drive with load (bosch_dwl.py): capped load in a speed band, zero load without regen. Bosch-A Accord only,
    # off until set_dwl
    self.dwl = DriveWithLoad(2 * DT_CTRL) if (bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD) else None
    self.dwl_enabled = False
    self.set_speed_factor = set_speed_factor(cp)  # the planner holds the corrected set speed: the band is around that one
    self.dwl_mode = MODE_PASS
    # The planner's plan source, handed in by card (openpilot/starpilot/car/honda/drive_with_load_caller.py) before each
    # apply. Drive with Load reshapes only a plan the cruise candidate made; anything else (lead, e2e, unknown) is stock.
    self.plan_source = None
    self.since_cruise_s = math.inf   # s since the last cruise plan
    self.cruise_under = 0.0          # m/s^2 that plan was under its usual ask (a ceiling below the set speed)
    self.hold_over = 0.0             # units the lookup gives over the gas the open road's hold found (HOLD_OVER_GAIN)
    self.cruise_source_s = 0.0
    self.dwl_active = False
    self.lead_follow_active = False  # a lead plan source, handled by DriveWithLoad.update_lead_follow (coast band, first-touch ramp)
    self.lead_hard = False           # bosch_dwl.hard_lead of lead_brake: no coast band threshold and no first-touch ramp
    self.lead_soft_s = None          # s into the first-touch brake ramp; None = not ramping
    # Steady throttle behind a lead (bosch_lead_hold.py); follow_lead is the radar lead card hands in, None = none or unknown
    self.lead_hold = LeadHold(2 * DT_CTRL)
    self.follow_lead: FollowLead | None = None
    # closing up to the chosen gap: the car it was simulated for, as traffic_personality.this_car
    self.closes_up = bool(self.creep_ff_enabled and not cp.flags & HondaFlags.BOSCH_ALT_RADAR)
    self.traffic = False             # the Traffic personality, from card (set_traffic); False: as without it
    self.traffic_limited = False     # its gas ramp held the last gas under the lookup's: plan - aEgo says nothing about the factors
    self.traffic_release = False     # just switched off: its gas ramps to the glide's instead of dropping
    self.road_clear = False          # no lead near and no stop planned (set_road_clear)
    self.mild = MildCoast(2 * DT_CTRL)  # a light brake request left out for a coast (bosch_mild_brake)
    self.road_empty = False          # no lead of any kind, not even suspected, no stop planned (set_road_empty)
    self.lane_dip = LaneChangeDip(2 * DT_CTRL) if self.creep_ff_enabled else None  # a short dip at the end of a lane change
    self.mild_edge = BoschABrakeEdge(2 * DT_CTRL)  # the stock edge, run on beside a coast
    self.hill_preview: HillPreview | None = None  # the grade ahead from card, None = unknown; only the clear-road cruise holds read it
    self.hold_release = False        # the gas is still on its way from a held gas to the path that took over
    # Launch tune: freeze the learner through a launch and boost the launch gas. Off until set_launch_tune
    # applies the saved preference (the launch_tune argument is a test override).
    self.launch_tune_enabled = bool(bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD and launch_tune is True)
    self.launch_window_open = False
    self.launch_window_s = 0.0
    self.launch_move_s = None
    # Coast Before Braking (HondaBoschCoast). Off unless set_coast(True); bosch_a cars only (the brake edge is theirs).
    # coast_enabled is the saved toggle: it feeds and persists the learner. The band itself (brake thresholds, gas hold, soft
    # start, guard) runs only where _coast_band_ready() is true: every car, once its own
    # learner is trusted and has covered a speed bin (the Civic included; no table or seed fallback, owner decision 2026-12-13).
    self.coast_enabled = False
    self.coast_in = False       # gas -> coast hysteresis state: True from the first tick the gas is off until the force clears the band
    self.coast_dwell_s = 0.0     # s since the current coast began (see BOSCH_A_COAST_DWELL_S)
    self.coast_withhold = False  # this tick the gas is held at zero inside the band although the request alone would give gas
    self.coast_active = False    # last tick: no brake request, coast band active, and coasting (see _update_braking); the soft start reads it
    self.soft_start_s = 0.0      # s into the brake soft-start ramp; 0.0 = not ramping
    self.soft_start_from = 0.0   # the coast force in accel terms when the ramp began
    self.coast_a_ego = None      # low-passed aEgo for the coast guard; None until the first sample with the toggle on
    self.coast_guard_s = 0.0     # s the measured accel has been GUARD_DEFICIT below the command with the gas withheld
    self.coast_guard_hold_s = 0.0  # s left of the block after a guard hand-back; 0.0 = not blocked
    self.coast_guard_accel = 0.0   # the commanded accel when the guard tripped
    # Learns the zero-pedal decel behind the table (bosch_coast_learner.py). Updated and persisted whenever the toggle is on,
    # whether or not the band is running, from driver coasts and engaged zero-gas stretches alike.
    self.coast_learner = CivicCoastLearner(2 * DT_CTRL, coast_prior(cp.carFingerprint)) if bosch_a else None
    # Smooth Launch: always on for every Bosch-A harness car, no toggle, except while OdysseyGasResponse owns the gas
    # error (its frozen 0.5 gasfactor would otherwise jump to LAUNCH_FACTOR 1.1 / GAIN_MIN 0.9 on launch). The Accord
    # launch tune above replaces it on that car when it is enabled (the two never stack): launch_open stays False while launch_tune_enabled.
    smooth_launch = bosch_a and self.gas_response is None
    self.launch_window = LaunchWindow(2 * DT_CTRL) if smooth_launch else None
    self.launch_open = False
    self.launch_learner = LaunchGainLearner() if smooth_launch else None
    self.pitch_valid = False
    # MVL low-speed brake PID. Never on Bosch-A harness cars: BrakeOnsetCompensation / LowSpeedBrakeAssist already own
    # that regime and the two must not stack.
    self.brake_pid = None
    if self.brake_onset is None and self.low_speed_brake is None:
      self.brake_pid = PIDController(k_p=0.0, k_i=1.0, pos_limit=0.0, neg_limit=-2.0, rate=round(1.0 / (2 * DT_CTRL)))
    self.last_applied_brake = 0.0
    self.pre_pid_accel = 0.0
    # Learned zero-gas offset (MVL gasalpha), added to the force before the gas lookup; 0.0 = unchanged behaviour.
    # The Insight signed profile persists all three factors together, separately from the shared signed-around-zero alpha.
    self.gas_alpha_store = GasAlphaStore() if self.insight_learners is None else None
    self.gas_alpha = self.gas_alpha_store.last_saved if self.gas_alpha_store is not None else 0.0
    self.set_factors(self.learner_start_gas, 1.0)

  def _launch_release_ramp(self):
    if self.launch_window_open and self.launch_move_s is None and self.brake_edge.release_s == 0.0:
      # launch tune: a release at a standstill inside the launch window is a launch also when the long-control
      # state left stopping a few frames before the brake request dropped (the planner starting from a small
      # negative request): it gets the launch gas ramp, not the 1 s brake-cycle ramp. 2026-12-09: the 5 launches
      # released that way had 394-848 gas units at first motion against 995-1339 on the launch ramp, and 4 of
      # them trailed the request by 0.8-1.0 m/s^2.
      self.brake_edge.ramp_s = BOSCH_A_LAUNCH_GAS_RAMP_S

  def set_launch_tune(self, enabled: bool):
    """Apply the saved launch-tune preference; the Bosch-A Accord gate stays in this class."""
    self.launch_tune_enabled = bool(enabled and bosch_a_harness(self.CP) and self.CP.carFingerprint == CAR.HONDA_ACCORD)
    if not self.launch_tune_enabled:
      self.launch_window_open = False
      self.launch_window_s = 0.0
      self.launch_move_s = None

  def set_dwl(self, enabled: bool, profile: str | None = DEFAULT_PROFILE):
    """Apply the saved Drive with Load preference; only cars built with a DriveWithLoad can use it.
    profile: the highway band (bosch_dwl.HIGHWAY_PROFILES), or "city" for the city band at every speed."""
    self.dwl_enabled = bool(enabled and self.dwl is not None)
    if self.dwl is not None:
      self.dwl.profile = profile
      if not self.dwl_enabled:
        self.dwl.reset()
        self.lead_hold.reset()
        self.hold_release = False
        self.hold_over = 0.0
        self.dwl_mode = MODE_PASS

  def _lookup_gas(self, force: float) -> float:
    """The gas the lookup gives for this net force (no launch window: highway speeds only)."""
    return float(np.interp((force + self.gas_alpha) * self.bosch_gas_factor, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))

  def set_plan_source(self, source: str | None):
    self.plan_source = source

  def set_lead_brake(self, lead: LeadBrake | None):
    """The closing radar lead from card (drive_with_load_caller.lead_brake); None: none, or unknown (nothing changes)."""
    self.lead_brake = lead
    self.lead_hard = hard_lead(lead, self.lead_hard)

  def set_follow_lead(self, lead: FollowLead | None):
    """The radar lead being followed, from card (drive_with_load_caller.follow_lead); None: none, or unknown (no held gas)."""
    if lead is not None and not self.closes_up:
      lead.gap_m, lead.quick = None, False
    self.follow_lead = lead

  def set_road_clear(self, clear: bool):
    """No lead near and no stop planned, from card (drive_with_load_caller.road_clear). False: a lead, a stop, or unknown."""
    self.road_clear = bool(clear)

  def set_road_empty(self, empty: bool):
    """No lead at all, radar or camera, not even suspected, and no stop planned (drive_with_load_caller.road_empty). False: any of these, or unknown."""
    self.road_empty = bool(empty)

  def set_traffic(self, on: bool):
    """The Traffic personality (drive_with_load_caller.traffic): a steady hold only with a known gap, and a quicker gas. False: off or unknown."""
    self.traffic_release = not on and (self.traffic or self.traffic_release)
    self.traffic = bool(on)

  def set_hill_preview(self, preview: HillPreview | None):
    """The grade ahead from card (drive_with_load_caller.hill_preview); None: unknown (nothing changes)."""
    self.hill_preview = preview

  def set_coast(self, enabled: bool):
    self.coast_enabled = bool(enabled and self.brake_edge is not None)
    if self.coast_enabled and self.coast_learner is not None:
      self.coast_learner.freeze_plausible()  # decided here, held for the drive
    if not self.coast_enabled:
      self._clear_coast_band()
      self.coast_a_ego = None

  def _clear_coast_band(self):
    self.coast_in = self.coast_withhold = False
    self.coast_dwell_s = 0.0
    self.coast_active = False
    self.soft_start_s = self.soft_start_from = 0.0
    self.coast_guard_s = self.coast_guard_hold_s = self.coast_guard_accel = 0.0

  def _coast_band_ready(self):
    """Every car, the Civic and the Accord included: only once its own learner is trusted (TRUST_SAMPLES accepted samples, the
    stored HondaCoastSamples) and plausible over the span, decided once per drive at load()/set_coast(). No table or seed makes coast active before that."""
    learner = self.coast_learner
    return learner is not None and learner.active

  def set_factors(self, gas, wind):
    if self.civic_learner is not None:
      self.civic_learner.load(gas, wind)
      self.bosch_gas_factor = self.civic_learner.raw_gasfactor
      self.bosch_wind_factor = self.civic_learner.raw_windfactor
      return
    self.bosch_gas_factor = float(gas) if math.isfinite(gas) and 0.01 <= gas <= 3.0 else 1.0
    if self.insight_learners is not None:
      self.bosch_gas_factor = max(.1, self.bosch_gas_factor)
    self.bosch_wind_factor = float(wind) if math.isfinite(wind) and 0.1 <= wind <= 5.0 else 1.0
    if self.wind_bounds is not None:
      # a saved factor from before the bound (Insight: up to 2.36) is clipped at load, so the brake ratchet cannot restore it
      self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor, *self.wind_bounds))
    self.bosch_wind_factor_before_brake = self.bosch_wind_factor
    self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
    self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor

  def observe_orientation(self, orientation):
    if len(orientation) == 3 and math.isfinite(orientation[1]):
      self.pitch = orientation[1]
      self.pitch_valid = True

  def _update_launch_window(self, stopping: bool, long_active: bool, gas_pressed: bool, brake_pressed: bool, v_ego: float):
    """Launch window: open at a controlled stop, ends FREEZE_S after first motion, or at once on driver input."""
    dt = 2 * DT_CTRL
    if not self.launch_window_open:
      if long_active and (stopping or v_ego < 0.05) and not gas_pressed and not brake_pressed:
        self.launch_window_open = True
        self.launch_window_s = dt
        self.launch_move_s = None
      return
    if v_ego > BOSCH_A_LAUNCH_MOVE_V and self.launch_move_s is None and not stopping:
      # still rolling to a stop in the stopping state is not a launch: the timer starts only once long control pulls away
      self.launch_move_s = 0.0
    elif self.launch_move_s is not None:
      self.launch_move_s += dt
    self.launch_window_s += dt
    normal_end = self.launch_move_s is not None and self.launch_move_s >= BOSCH_A_LAUNCH_FREEZE_S
    ended = normal_end or (not long_active) or gas_pressed or brake_pressed
    if ended:
      # A normal end hands the fixed launch factor to the learner so the lookup (and the gas) has no step; an
      # abort (driver gas/brake, long-control drop) leaves the learned factors exactly as they were.
      if normal_end:
        self.bosch_gas_factor = float(np.clip(BOSCH_A_LAUNCH_FACTOR, 0.1, 3.0))
      self.launch_window_open = False
      self.launch_window_s = 0.0
      self.launch_move_s = None

  def _step_hill_pitch(self):
    """Move hill_pitch toward the observed pitch by at most BOSCH_HILL_PITCH_RATE (update() runs every 2nd control frame),
    clipped to +-BOSCH_HILL_PITCH_MAX. The first valid observation snaps (still clipped) so a real hill at engage is not ramped."""
    if not self.pitch_valid:
      return
    if not self.hill_pitch_seeded:
      self.hill_pitch = float(np.clip(self.pitch, -BOSCH_HILL_PITCH_MAX, BOSCH_HILL_PITCH_MAX))
      self.hill_pitch_seeded = True
      return
    step = BOSCH_HILL_PITCH_RATE * 2 * DT_CTRL
    self.hill_pitch = float(np.clip(self.hill_pitch + np.clip(self.pitch - self.hill_pitch, -step, step),
                                    -BOSCH_HILL_PITCH_MAX, BOSCH_HILL_PITCH_MAX))

  def update(self, CC, CS, accel):
    actuators = CC.actuators
    self._step_hill_pitch()
    hill_brake = math.sin(self.hill_pitch) * ACCELERATION_DUE_TO_GRAVITY
    wind_brake_mps2 = get_honda_bosch_wind_brake_mps2(CS.out.vEgo)
    if self.insight_learners is not None:
      return self._update_insight(CC, CS, accel, hill_brake, wind_brake_mps2)
    min_gas = self.params.BOSCH_GAS_LOOKUP_BP[0]
    # upper bound = the panda's 3.5 m/s^2 (StarPilot Faster Takeoffs); without it the planner never asks above BOSCH_ACCEL_MAX
    self.accel = float(np.clip(accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    target = self.accel
    if self.brake_onset is not None:
      self.accel = self.brake_onset.update(self.accel, active=bool(
        CC.longActive and actuators.longControlState == LongCtrlState.pid and
        not CS.out.gasPressed and not CS.out.brakePressed), keep=self.lead_relief_fade.update(self.lead_brake, self.accel))
    if self.low_speed_brake is not None:
      lcs = actuators.longControlState
      self.accel = self.low_speed_brake.update(target, self.accel, CS.out.aEgo, CS.out.vEgo,
        active=bool(CC.longActive and lcs in (LongCtrlState.pid, LongCtrlState.stopping) and
                    not CS.out.gasPressed and not CS.out.brakePressed),
        stopping=lcs == LongCtrlState.stopping)
      self.accel = float(np.clip(self.accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    pre_pid_accel = self.accel
    if self.brake_pid is not None:
      self.accel = self._update_brake_pid(CC, CS, self.accel)
    if self.low_speed_brake is None and actuators.longControlState == LongCtrlState.stopping:
      # MVL 87cbbd552: while stopping the request may fall at most 0.1 m/s^2 per s (Bosch-A: LowSpeedBrakeAssist has its own)
      # A renewed Insight stop must not inherit the previous positive launch demand.
      previous = min(self.last_applied_brake, 0.0) if self.CP.carFingerprint == CAR.HONDA_INSIGHT else self.last_applied_brake
      self.accel = max(self.accel, previous - BOSCH_STOPPING_DECEL_RATE * 2 * DT_CTRL)
    self.last_applied_brake = self.accel
    self.accel = float(np.clip(self.accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    self.pre_pid_accel = pre_pid_accel
    self.creep_ff = 0.0
    if self.resume_window is not None:
      res = getattr(CS, "cruise_buttons", 0) == CruiseButtons.RES_ACCEL
      if self.resume_window.update(long_active=bool(CC.longActive),
                                   stopping=actuators.longControlState == LongCtrlState.stopping,
                                   standstill=bool(getattr(CS.out, "standstill", False)), v_ego=CS.out.vEgo,
                                   gas_pressed=bool(CS.out.gasPressed),
                                   resume_pressed=res and not self.resume_button_prev):
        self.creep_approach.disarm_for_launch()
      self.resume_button_prev = res
    # gate: bosch_creep_approach.py (armed while engaged; the owner accepts a later launch over a missed crawl; a driver
    # resume out of the standstill hold disarms it until ARM_V)
    approach = self.creep_ff_enabled and self.creep_approach.update(CS.out.vEgo, CC.longActive)
    if (approach and CC.longActive and not CS.out.gasPressed and not CS.out.brakePressed and
        target < CREEP_FF_TARGET_MAX and CS.out.vEgo > CREEP_FF_V_MIN):
      # in ACCEL_COMMAND and the force, so the brake request and edge see it; the learner below does not (learn_*)
      ff = float(np.interp(CS.out.vEgo, CREEP_FF_BP, CREEP_FF_V))
      creeped = float(np.clip(min(self.accel, self.accel - ff), self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
      self.creep_ff = min(0.0, creeped - self.accel)
      self.accel = creeped
    if self.launch_tune_enabled:
      self._update_launch_window(actuators.longControlState == LongCtrlState.stopping, CC.longActive,
                                 CS.out.gasPressed, CS.out.brakePressed, CS.out.vEgo)
    if self.launch_window is not None:
      if self.launch_tune_enabled:  # the Accord launch tune owns the launch: Smooth Launch is skipped, never stacked
        self.launch_window.reset()
        self.launch_open = False
      else:
        self.launch_open = self.launch_window.update(actuators.longControlState == LongCtrlState.stopping, bool(CC.longActive),
                                                     bool(CS.out.gasPressed or CS.out.brakePressed), CS.out.vEgo)
    if self.coast_enabled and self.brake_edge is not None:
      a_ego = float(CS.out.aEgo)
      dt = self.brake_edge.dt
      self.coast_a_ego = a_ego if self.coast_a_ego is None else (
        self.coast_a_ego + (a_ego - self.coast_a_ego) * dt / (BOSCH_A_COAST_GUARD_TAU + dt))
    if self.civic_learner is not None:
      return self._update_civic(CC, CS, hill_brake, wind_brake_mps2, min_gas)
    gas_pedal_force = self.accel + hill_brake
    wind_force = 0.0
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      wind_force = wind_brake_mps2 * self.bosch_wind_factor
      gas_pedal_force += wind_force
    brakes_allowed = True
    held_gas = None  # Drive with Load holds the gas (the open road's HighwayThrottle or LeadHold): a gas of its own, not the lookup's
    if self.dwl_enabled:
      # a driver press counts as inactive, so the mode resets instead of resuming where it left off
      # only a cruise-sourced plan: a lead, the e2e model or an unknown source runs the stock path unchanged. The mode
      # engages after CRUISE_SOURCE_DWELL_S of cruise (in experimental mode min() can alternate cruise/e2e frame to
      # frame) and drops on the first frame of anything else. Only the held gas outlives such a frame (MODEL_FLIP_S): the brakes are
      # stock on every model frame
      v_set = CC.hudControl.setSpeed * self.set_speed_factor  # corrected here, once, for all of Drive with Load
      self.cruise_source_s = self.cruise_source_s + 2 * DT_CTRL if self.plan_source == "cruise" else 0.0
      driving = bool(CC.longActive and not CS.out.gasPressed and not CS.out.brakePressed)
      if not driving:
        self.dwl.throttle.clear()  # the driver took over: what comes after is a new way up (or down) to the set speed
      cruise_plan = driving and self.cruise_source_s > 0.0
      own = self.dwl.cruise_request(CS.out.vEgo, v_set)
      if self.plan_source == "cruise":
        self.cruise_under = max(own - target, 0.0)
      own -= self.cruise_under
      model_plan = driving and self.plan_source == "e2e" and self.road_clear and self.follow_lead is None
      same_ask = cruise_plan or model_plan and abs(target - own) <= MODEL_SAME_TOL
      self.since_cruise_s = 0.0 if same_ask else self.since_cruise_s + 2 * DT_CTRL if driving else math.inf
      model_flip = model_plan and self.since_cruise_s <= MODEL_FLIP_S and target >= own - MODEL_FLIP_TOL
      self.dwl_active = cruise_plan and self.cruise_source_s >= CRUISE_SOURCE_DWELL_S
      dwl_target, brakes_allowed = self.dwl.update(
        gas_pedal_force, CS.out.vEgo, v_set, self.dwl_active,
        actuators.longControlState,
        raw_plan_force=gas_pedal_force + target - self.accel, plan_accel=max(target, own) if model_flip else target,
        road_load=wind_brake_mps2 * self.bosch_wind_factor, engine_rpm=getattr(CS, "engine_rpm", None),
        hill=hill_brake, last_gas=0.0 if self.bosch_braking else self.bosch_last_gas,  # no gas was sent on a brake frame
        gas_of=self._lookup_gas, resuming=model_flip or cruise_plan and not self.dwl_active, preview=self.hill_preview)
      held_gas = self.dwl.gas
      lead_follow = bool(not self.dwl_active and self.plan_source in LEAD_FOLLOW_SOURCES and driving)
      # the model's own plan behind a radar lead (HOLD_MIN_SPEED): the plan source flips between the two about once a second, so it gets
      # the same coast band, but with the stock brake threshold it has today and no first-touch ramp
      e2e_follow = bool(driving and self.plan_source == "e2e" and self.follow_lead is not None and CS.out.vEgo >= HOLD_MIN_SPEED)
      mild = self._mild_coast(driving and actuators.longControlState == LongCtrlState.pid, gas_pedal_force, target, CS.out.vEgo, hill_brake,
                             CC, CS.out, v_set)
      self.traffic_release = bool(self.traffic_release and (lead_follow or e2e_follow) and self.bosch_last_gas > GLIDE_GAS and
                                  target >= LOW_CUT_PLAN and self.follow_lead is not None and self.follow_lead.a_lead >= HOLD_LEAD_ACCEL)
      if lead_follow or e2e_follow:
        dwl_target, brakes_allowed = self.dwl.update_lead_follow(
          gas_pedal_force, CS.out.vEgo, actuators.longControlState,
          bool(self.brake_edge.braking) if self.brake_edge is not None else bool(self.bosch_braking), self.lead_hard or e2e_follow or self.traffic)
        if (CS.out.vEgo < LOW_SPEED[0] and self.dwl.mode == MODE_GLIDE and
            (e2e_follow and target < LOW_CUT_PLAN or lead_slows(self.follow_lead, CS.out.vEgo))):
          # a push may be 600 there, over 2 s of ramp: a model's plan that slows the car, or a lead that slows down, cuts it at once
          self.dwl.fast_glide = not self.traffic_release
        if (self.traffic and self.dwl.mode == MODE_GLIDE and self.follow_lead is not None and
            self.follow_lead.a_lead >= HOLD_LEAD_ACCEL):
          # outside the hold: the plan's own gas in the coast band too, not the glide's and then a push. When the car brakes is
          # still the band's to say
          self.dwl.mode, dwl_target = MODE_LOAD, gas_pedal_force
      self.lead_follow_active = bool(lead_follow and self.dwl.lead_active)
      self.dwl_mode = self.dwl.mode
      if mild == COAST:
        dwl_target, brakes_allowed, held_gas = 0.0, False, None
        self.dwl_mode, self.dwl.fast_glide = MODE_GLIDE, True  # the gas goes to the glide's at once, never above the lookup's
      if (lead_follow or e2e_follow) and not brakes_allowed and (not self.traffic or self.follow_lead is not None and self.follow_lead.gap_m is not None):
        # the source's band above is not braking: the gas may be held. The deeper of the plan and its shaped copy decides. Never
        # on a frame of the open road's hold: that one needs a cruise plan, which has no lead
        held_gas = self.lead_hold.update(min(target, self.accel), CS.out.vEgo, v_set, hill_brake, self.follow_lead,
                                         self.bosch_last_gas,
                                         cap_gas(CS.out.vEgo, self.dwl.cap, wind_brake_mps2) if self.dwl.band.highway else HOLD_GAS_MAX)
        if held_gas is not None:
          self.dwl_mode = MODE_HOLD
      else:
        self.lead_hold.reset()
      if held_gas is not None:
        # without the plan's own speed-up (HOLD_OVER_GAIN); behind a lead: the lead hold's own rules
        over = self._lookup_gas(gas_pedal_force - max(target, 0.0)) - held_gas if self.dwl.gas is not None else 0.0
        self.hold_over = float(np.clip(over, 0.0, HOLD_OVER_MAX))
      elif not driving or self.bosch_braking or target >= HOLD_OVER_END:
        self.hold_over = 0.0
      elif self.hold_over > 0.0:
        self.hold_over = float(np.clip(self.hold_over - HOLD_OVER_GAIN * (target - CS.out.aEgo) * 2 * DT_CTRL, 0.0, HOLD_OVER_MAX))
      if held_gas is not None:
        # the force the lookup would need for this gas, as for any other gas; never under 0, where the gas could be cut
        held_force = max(float(np.interp(held_gas, self.params.BOSCH_GAS_LOOKUP_V, self.params.BOSCH_GAS_LOOKUP_BP)) /
                         max(self.bosch_gas_factor, 0.1) - self.gas_alpha, 0.0)
        self.hold_release = True
        if not brakes_allowed:
          dwl_target = held_force
      if dwl_target != gas_pedal_force:
        if not brakes_allowed:
          # ACCEL_COMMAND (and the learner's plan) becomes the accel the force target implies: plan - aEgo stays a fair
          # gas error. On a brake frame it stays the plan's: the ACC brakes to it, and only the brake edge sees the target
          self.accel += dwl_target - gas_pedal_force
        gas_pedal_force = dwl_target
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      if held_gas is not None or self.dwl_enabled and e2e_follow and CS.out.vEgo < LOW_SPEED[0] and self.dwl_mode == MODE_GLIDE:
        # The wind factor is in the force the brake starts on, and too high a one starts it late. With no plan to learn from it
        # falls here, as fast as the learner ever lets it: a brake after a hold is never later than with the learner running
        wind_lo = self.wind_bounds[0] if self.wind_bounds is not None else 0.1
        self.bosch_wind_factor = max(self.bosch_wind_factor / (1.0 + wind_brake_mps2 / self.wind_learn_speed), wind_lo)
        self.bosch_wind_factor_before_brake = min(self.bosch_wind_factor_before_brake, self.bosch_wind_factor)
        self.bosch_wind_factor_before_gasmax = min(self.bosch_wind_factor_before_gasmax, self.bosch_wind_factor)
      # GLIDE sends a fixed gas and HOLD its own, not the lookup's: plan - aEgo there says nothing about the gas factor. Out of
      # the open road's band it is the lookup's (the edge load, the push, both under the plan), and must learn: with a factor that was
      # low the plan's own gas can be too little for a headwind, and the car would sit far under the set speed. Never behind a lead
      if (actuators.longControlState == LongCtrlState.pid and (not CS.out.gasPressed) and not self.coast_in and
          not self.launch_window_open and not self.launch_open and not self.traffic_limited and self.dwl_mode != MODE_GLIDE and
          (held_gas is None and not self.hold_release or self.dwl.gas is not None and self.dwl.throttle.fell_out and not brakes_allowed)):
        # the learner sees the command and force without the creep feedforward (creep_ff is 0 on every other car)
        learn_force = gas_pedal_force - self.creep_ff
        gas_error = self.accel - self.creep_ff - CS.out.aEgo
        if gas_error != 0.0 and learn_force > min_gas:
          if self.CP.carFingerprint == CAR.HONDA_INSIGHT:
            gas_learn_speed = 150.0
          elif self.CP.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR):
            gas_learn_speed = 300.0
          else:
            gas_learn_speed = 50.0
          gas_learn_force = learn_force
          self.bosch_gas_factor = float(np.clip(self.bosch_gas_factor + gas_error / gas_learn_speed * gas_learn_force, 0.1, 3.0))
        if held_gas is None and gas_error != 0.0 and (not CS.out.brakePressed) and (CS.out.vEgo > 0.0):
          wind_lo, wind_hi = self.wind_bounds if self.wind_bounds is not None else (0.1, 3.0)
          wind_adjust = 1.0 + wind_brake_mps2 / self.wind_learn_speed
          if gas_error > 0.0:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor * wind_adjust, wind_lo, wind_hi))
          else:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor / wind_adjust, wind_lo, wind_hi))
        if learn_force <= 0.0:
          self.bosch_wind_factor = max(self.bosch_wind_factor, self.bosch_wind_factor_before_brake)
        else:
          self.bosch_wind_factor_before_brake = self.bosch_wind_factor
        # gas saturation, not the accel clip: the gas lookup tops out at BOSCH_ACCEL_MAX, so the learners freeze there
        if learn_force >= self.params.BOSCH_ACCEL_MAX:
          self.bosch_gas_factor = min(self.bosch_gas_factor, self.bosch_gas_factor_before_gasmax)
          self.bosch_wind_factor = min(self.bosch_wind_factor, self.bosch_wind_factor_before_gasmax)
        else:
          self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
          self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor
    launch_factor = self.bosch_gas_factor
    if self.launch_window_open:
      launch_factor = BOSCH_A_LAUNCH_FACTOR
    elif self.launch_open and self.launch_learner is not None:
      launch_factor = self.launch_learner.gain
    gas_lookup_input = (gas_pedal_force + self.gas_alpha) * launch_factor
    self.gas = float(np.interp(gas_lookup_input, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    if self.dwl_mode != MODE_GLIDE and held_gas is None and not self.hold_release and not self.traffic_limited:
      self._learn_gas_alpha(CC, CS, gas_pedal_force - self.creep_ff, min_gas)
    if self.hold_over > 0.0:  # never under the glide's gas for it
      self.gas = max(self.gas - self.hold_over, min(self.gas, GLIDE_GAS))
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    traffic = bool(self.traffic and self.dwl_enabled and (lead_follow or e2e_follow))
    if traffic and self.dwl_mode == MODE_LOAD:
      self.gas = max(self.gas, GLIDE_GAS)
    lookup_gas = self.gas
    if held_gas is not None:
      self.gas = held_gas
    elif self.dwl_mode == MODE_GLIDE:
      # zero motor torque: the fixed glide gas, reached at GLIDE_GAS_RAMP from wherever the gas was for a cruise glide
      # (drift, downhill); at once for a real slowdown (a lead or curve gentler than the brake), which a ramp from the
      # cruise gas would answer with up to 1.8 s of push
      if self.dwl.fast_glide:
        self.gas = min(GLIDE_GAS, self.gas) if self.gas >= 0.0 else GLIDE_GAS
      else:
        self.gas = max(GLIDE_GAS, self.bosch_last_gas - (TRAFFIC_GAS_DOWN if traffic else GLIDE_GAS_RAMP) * 2 * DT_CTRL)
      self.hold_release = self.hold_release and self.gas > GLIDE_GAS  # all the way down: what comes next starts from the glide
    elif self.dwl_mode == MODE_LOAD or self.hold_release:
      # back out of a glide or a held gas (or any load rise) at the same rate, not the shared +60 per frame (30 -> 292 in 0.1 s);
      # from a held gas also down, unless the plan slows the car: then what it asks is sent at once
      ramp = GLIDE_GAS_RAMP * 2 * DT_CTRL
      ramped = min(self.gas, self.bosch_last_gas + (TRAFFIC_GAS_UP * 2 * DT_CTRL if traffic else ramp))
      slows = self.hold_release and lead_slows(self.follow_lead, CS.out.vEgo)
      # behind a lead that slows down no gas lingers below LOW_SPEED: a push of 575 would take over 2 s to ramp off
      if self.hold_release and target >= HOLD_PLAN_MIN and not (slows and CS.out.vEgo < LOW_SPEED[0]):
        ramped = max(ramped, self.bosch_last_gas - ramp)
      if slows:
        # a lead that starts to brake ends the hold while the plan is still positive: the lookup's gas for that plan is far above
        # the held one (119 -> 244 in half a second), so the car would surge at it and then brake
        ramped = min(ramped, max(self.bosch_last_gas, GLIDE_GAS))
      self.hold_release = self.hold_release and CC.longActive and ramped != self.gas
      self.gas = ramped
    self.traffic_limited = traffic and self.gas < lookup_gas - 1.0
    stopping = self.stopping_flag(actuators.longControlState)
    was_braking = self.bosch_braking
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive, CS.out.vEgo,
                                              bool(CS.out.gasPressed or CS.out.brakePressed), wind_force, hill_brake,
                                              brakes_allowed)
    if self.bosch_braking:
      self.hold_release = False
    self._update_lead_soft_start(was_braking, stopping)
    if self.paddle_ramp is not None:
      self.accel = self.paddle_ramp.update(self.accel, self.bosch_braking, was_braking, stopping, self.lead_hard, CS.out.vEgo,
                                           soft_start=self.lead_soft_s is not None)
    if self.creep_ff_enabled and self.brake_edge is not None:
      self._limit_creep_ff_edge(gas_pedal_force - self.creep_ff, target, stopping, was_braking)
    if held_gas is not None and brakes_allowed and not self.bosch_braking:
      # held while the brakes are still stock (the wait before a cruise plan counts): the same ACCEL_COMMAND rule as any held gas
      self.accel += held_force - gas_pedal_force
    self._update_launch_learner(CS.out.aEgo, actuators.longControlState == LongCtrlState.stopping)
    if self.coast_enabled:
      self._update_coast_learner(CC, CS, gas_pedal_force)
    self.bosch_last_gas = self.gas
    assert self.gas_alpha_store is not None
    self.gas_alpha_store.maybe_save(self.gas_alpha)
    if self.dwl_enabled:
      # the declutch learner sees the force the gas actually asks for (after the ramps), not the mode's target
      if self.bosch_braking:
        commanded = gas_pedal_force
      else:
        # inverse of the lookup: gas_lookup_input = (force + gas_alpha) * launch_factor, so the force is the input / factor - alpha
        commanded = float(np.interp(self.gas, self.params.BOSCH_GAS_LOOKUP_V, self.params.BOSCH_GAS_LOOKUP_BP)) / max(launch_factor, 0.1) - self.gas_alpha
      self.dwl.observe_commanded(commanded, CS.out.vEgo, getattr(CS, "engine_rpm", None), self.dwl_active,
                                   road_load=wind_brake_mps2 * self.bosch_wind_factor)
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

  def _mild_coast(self, driving: bool, force: float, target: float, v_ego: float, hill_brake: float, CC, out, v_set: float) -> str | None:
    """bosch_mild_brake for this tick, before anything reads the brake edge. Not while Coast Before Braking has its own, deeper brake
    threshold. A coast that ends gives its request back to the edge, which then holds or releases it by its own rules."""
    if self.brake_edge is None or self.coast_enabled and self._coast_band_ready():
      return None
    edge = self.brake_edge
    if self.mild.on:
      wanted = self.mild_edge.update(force, False, driving, accel=self.accel)
    elif edge.braking:
      wanted = edge.hold_s >= BOSCH_A_BRAKE_MIN_HOLD_S and self.accel <= 0.0 and force <= BOSCH_BRAKE_FORCE_RELEASE
    else:
      wanted = self.accel <= 0.0 and force < BOSCH_A_BRAKE_FORCE_ON
    was_on = self.mild.on
    plan = min(target, self.accel)
    dip = False
    if self.lane_dip is not None:
      # controlsd's blinker request is on for as long as the lane change runs, the driver's own signal ends about half way
      lateral = v_ego ** 2 * math.radians(float(getattr(out, "steeringAngleDeg", math.nan))) / (self.CP.steerRatio * self.CP.wheelbase)
      dip = self.lane_dip.update(driving, bool(CC.leftBlinker or CC.rightBlinker),
                                 bool(getattr(out, "leftBlinker", False) or getattr(out, "rightBlinker", False)),
                                 self.road_empty and self.follow_lead is None, self.plan_source == "e2e", wanted, edge.braking,
                                 plan, v_ego, v_set, lateral, hill_brake)
    found = self.mild.update(driving, self.road_clear and self.follow_lead is None and v_ego >= MIN_SPEED, self.plan_source,
                             self.dwl_active, wanted, edge.braking, plan, v_ego, hill_brake, dip)
    if found == COAST and not was_on:
      self.mild_edge.reset()
      self.mild_edge.braking, self.mild_edge.hold_s = True, edge.hold_s
    elif found in (BRAKE, RESTORE):
      edge.braking = True
      edge.hold_s = 0.0 if found == BRAKE else self.mild_edge.hold_s
    elif found == GAS:
      self.hold_release = True  # the gas ramps back in as after a held gas
    return found

  def _update_lead_soft_start(self, was_braking: bool, stopping: bool):
    """First touch under a lead plan (bosch_dwl.lead_soft_start): a brake request that turns on ramps ACCEL_COMMAND in from zero
    over LEAD_SOFT_START_S. Never while stopping or behind a hard-braking lead, never for a request at or below
    LEAD_SOFT_START_SKIP, and a request that gets harder mid-ramp ends it. Only the commanded accel moves; the brake edge and the gas are untouched."""
    if not (self.lead_follow_active and self.bosch_braking) or stopping or self.lead_hard:
      self.lead_soft_s = None
      return
    if self.lead_soft_s is None:
      if was_braking:
        return
      self.lead_soft_s = 0.0
    ramped = lead_soft_start(self.accel, self.lead_soft_s)
    if ramped == self.accel:
      self.lead_soft_s = None if self.accel < 0.0 else self.lead_soft_s
      if self.lead_soft_s is not None and self.lead_soft_s >= 0.5:
        self.lead_soft_s = None
      return
    self.accel = float(np.clip(ramped, self.accel, 0.0))
    self.lead_soft_s += 2 * DT_CTRL

  def _update_insight(self, CC, CS, accel, hill_brake, drag):
    # Apply the existing 50 Hz integral brake assist and pitch guard. The renewed
    # stop ramp must never start from a previous positive launch request.
    self.pre_pid_accel = accel
    target = self._update_brake_pid(CC, CS, accel)
    if CC.actuators.longControlState == LongCtrlState.stopping:
      target = max(target, min(self.last_applied_brake, 0.0) - BOSCH_STOPPING_DECEL_RATE * 2 * DT_CTRL)
    self.last_applied_brake = target
    self.accel = float(np.clip(target, self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))

    # Alpha is the learned 0..0.4 force bias in this profile. Include it once,
    # before both the brake hysteresis and the zero-based gas lookup.
    force = target + drag * self.bosch_wind_factor + hill_brake + self.gas_alpha
    lookup = float(np.interp(force * self.bosch_gas_factor, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self.gas = min(lookup, max(60.0, self.bosch_last_gas + 60.0))
    # The inactive word is not a ramp sample. Do not build up a launch while
    # the driver is on a pedal or the controller is not sending propulsion.
    if not CC.enabled or not CC.longActive or CS.out.gasPressed or CS.out.brakePressed:
      self.gas = 0.
    self.bosch_last_gas = self.gas
    self.bosch_braking = bool(CC.longActive and (force <= BOSCH_BRAKE_FORCE_RELEASE if self.bosch_braking else force < BOSCH_BRAKE_FORCE_ON))
    self.insight_force = force
    self.insight_drag = drag
    self.insight_limited = self.gas < lookup or target != accel or self.accel != target
    return self.accel, self.gas, force, self.bosch_braking

  def reset_insight_propulsion(self):
    assert self.insight_learners is not None
    self.bosch_last_gas = 0.
    self.insight_learners.last_propulsion_frame = -3
    self.insight_learners.last_factor_frame = -3
    self.insight_learners.alpha.last_frame = -3

  def observe_insight_commands(self, frame, CC, state, acc_commands, profile_valid):
    """Called after packing ACC_CONTROL so the learners see the actual signed gas word."""
    if self.insight_learners is not None:
      self.gas_alpha, self.bosch_wind_factor, self.bosch_gas_factor = self.insight_learners.observe(
        frame, CC, state, acc_commands, profile_valid=profile_valid, braking=self.bosch_braking, request=self.pre_pid_accel,
        force=self.insight_force, gas=self.gas, limited=self.insight_limited, drag=self.insight_drag, params=self.params,
        alpha=self.gas_alpha, wind=self.bosch_wind_factor, factor=self.bosch_gas_factor)

  def stopping_flag(self, long_control_state) -> bool:
    """MVL 770d31735: stopping needs accel <= 0 as well, so a positive request is never held as a stop."""
    return long_control_state == LongCtrlState.stopping and self.accel <= 0.0

  def _update_brake_pid(self, CC, CS, accel: float) -> float:
    """MVL integral-only extra brake: active for accel < 1e-3 and vEgo < 3 except |vEgo| < 1e-3 (standstill); elsewhere
    released 0.02 per frame.
    The error uses the accel before the PID (34ff44694). Never adds gas. Also released when long control is not
    active or the driver is on the gas (the integrator must not wind while openpilot is not commanding)."""
    pid = self.brake_pid
    v_ego = CS.out.vEgo
    if CC.longActive and not CS.out.gasPressed and accel < 1e-3 and v_ego < BOSCH_BRAKE_PID_V_MAX and not (-1e-3 < v_ego < 1e-3):
      addon = pid.update(error=accel - CS.out.aEgo, speed=v_ego)
      return min(accel, accel + float(addon))
    if pid.i < 0.0:
      pid.i = min(0.0, pid.i + BOSCH_BRAKE_PID_RELEASE)
    else:
      pid.reset()
    return min(accel, accel + pid.i)

  def _learn_gas_alpha(self, CC, CS, gas_pedal_force: float, min_gas: float):
    """MVL gasalpha update: alpha += (accel_before_pid - aEgo) / learn_speed / 10, in a force window relative to the
    gas-on threshold, above 1 m/s, long control in pid and no driver gas. Also not while the driver brakes."""
    if self.gas_response is not None:
      return  # the Odyssey gas-response loop owns this error; the saved alpha stays applied but stops learning
    if not (CC.longActive and CC.actuators.longControlState == LongCtrlState.pid and not CS.out.gasPressed and
            not CS.out.brakePressed and CS.out.vEgo > GAS_ALPHA_MIN_SPEED):
      return
    if not (min_gas + GAS_ALPHA_WINDOW_LO < gas_pedal_force < min_gas + GAS_ALPHA_WINDOW_HI):
      return
    fp = self.CP.carFingerprint
    if fp in (CAR.HONDA_INSIGHT, CAR.HONDA_CIVIC_BOSCH):
      learn_speed = 150.0
    elif fp in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR):
      learn_speed = 300.0
    else:
      learn_speed = 50.0
    gas_error = self.pre_pid_accel - CS.out.aEgo
    if math.isfinite(gas_error):
      self.gas_alpha = float(np.clip(self.gas_alpha + gas_error / learn_speed / 10.0, ALPHA_MIN, ALPHA_MAX))

  def _limit_creep_ff_edge(self, plain_force, target, stopping, was_braking):
    """Creep feedforward cars only: a brake request the feedforward alone started ends on the first frame the plan asks
    for >= 0, with no release gas ramp, instead of holding the gas off for the rest of BOSCH_A_BRAKE_MIN_HOLD_S. Once the plain force would have
    requested the brake too, the hold restarts from there, so it is never shorter than without the feedforward."""
    if not self.bosch_braking or stopping:
      self.creep_ff_edge = False
      return
    if plain_force < BOSCH_A_BRAKE_FORCE_ON:
      if self.creep_ff_edge:
        self.brake_edge.hold_s = 0.0
      self.creep_ff_edge = False
    elif not was_braking:
      self.creep_ff_edge = True
    if self.creep_ff_edge and target >= 0.0:
      # no BOSCH_A_RELEASE_GAS_RAMP_S ramp either: without the feedforward this request never existed, so the gas is
      # what it would have been (a 1.0 s ramp from BOSCH_A_RELEASE_GAS_START measured ~0.9 s late on a +0.13 pull-away)
      self.brake_edge.release()
      self.bosch_braking = False
      self.creep_ff_edge = False

  def _update_civic(self, CC, CS, hill_brake, wind_brake_mps2, min_gas):
    actuators = CC.actuators
    learner = self.civic_learner
    wind_force = wind_brake_mps2 * learner.windfactor
    gas_pedal_force = self.accel + hill_brake + wind_force
    at_accel_max = gas_pedal_force >= self.params.BOSCH_ACCEL_MAX
    if not at_accel_max and learner.calib.guard_lookup_saturation:
      # applied factor from before this tick's update: the factor may not rise while the gas table is already saturated
      at_accel_max = gas_lookup_accel(gas_pedal_force, hill_brake, learner.gasfactor, min_gas,
                                      learner.calib) >= self.params.BOSCH_GAS_LOOKUP_BP[-1]
    learner.update(self.accel, CS.out.aEgo, gas_pedal_force, wind_brake_mps2,
                   engaged=CC.longActive and actuators.longControlState == LongCtrlState.pid and not self.coast_in and not self.launch_open,
                   gas_pressed=CS.out.gasPressed, brake_pressed=CS.out.brakePressed, v_ego=CS.out.vEgo,
                   pitch=self.hill_pitch, at_accel_max=at_accel_max)
    # Saved values are the learned factors; the applied ones trail them through the filter.
    self.bosch_gas_factor = learner.raw_gasfactor
    self.bosch_wind_factor = learner.raw_windfactor
    lookup = gas_lookup_accel(gas_pedal_force + self.gas_alpha, hill_brake,
                              self.launch_learner.gain if self.launch_open and self.launch_learner is not None else learner.gasfactor, min_gas, learner.calib)
    if self.CP.carFingerprint == CAR.HONDA_CIVIC_BOSCH and not self.launch_open:
      floor = min_gas + CIVIC_CREEP_TRIM_FLOOR
      lookup = max(lookup - civic_creep_trim(CS.out.vEgo, self.accel), min(lookup, floor))
    self.gas = float(np.interp(lookup, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self._learn_gas_alpha(CC, CS, gas_pedal_force, min_gas)
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    stopping = self.stopping_flag(actuators.longControlState)
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive, CS.out.vEgo,
                                              bool(CS.out.gasPressed or CS.out.brakePressed), wind_force, hill_brake)
    self._update_launch_learner(CS.out.aEgo, actuators.longControlState == LongCtrlState.stopping)
    if self.coast_enabled:
      self._update_coast_learner(CC, CS, gas_pedal_force)
    self.bosch_last_gas = self.gas  # the base gas; the response trim below is not fed back into the ramp limit
    if self.gas_response is not None:
      self.gas = odyssey_gas_response.apply_gas_response(
        self.gas_response, self.gas, self.accel, CS.out.aEgo, CC.longActive, self.bosch_braking, CS.out.gasPressed,
        self.params.BOSCH_GAS_LOOKUP_V[-1])
      self.gas_bridge_active, bridge_gas = odyssey_gas_response.update_gas_bridge(
        self.accel, CS.out.vEgo, gas_pedal_force, min_gas, bool(CC.longActive), self.bosch_braking,
        self.coast_withhold, bool(CS.out.gasPressed), self._prev_gas_positive, self.gas_bridge_active)
      if bridge_gas is not None:
        self.gas = bridge_gas
        self.bosch_last_gas = 0.0
        self.gas_response.reset()
      self._prev_gas_positive = bool(CC.longActive and not self.bosch_braking and not self.coast_withhold and
                                     gas_pedal_force > min_gas and self.gas > 0.0)
    assert self.gas_alpha_store is not None
    self.gas_alpha_store.maybe_save(self.gas_alpha)
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

  def _update_braking(self, gas_pedal_force, stopping, long_active, v_ego=math.inf, driver_pedal=False, wind_force=0.0, hill_brake=0.0,
                      brakes_allowed=True):
    """Brake request; on Bosch-A harness cars also the minimum hold and the gas ramp after release (self.gas).
    brakes_allowed False (a Drive with Load glide/load frame): no request, and the edge is reset so it holds no phantom
    brake (its 1.5 s hold, then a release gas ramp nobody planned) while the mode drives. While Drive with Load owns
    the cruise throttle (dwl_active) Coast Before Braking stands down: the two would fight over the same gas and brake."""
    if not brakes_allowed:
      if self.brake_edge is not None:
        self.brake_edge.reset()
      self._clear_coast_band()
      return False
    if self.brake_edge is None:
      return update_honda_bosch_braking(self.bosch_braking, gas_pedal_force, stopping, long_active, self.accel)
    if self.dwl_enabled and (self.dwl_active or self.lead_follow_active) or not (self.coast_enabled and self._coast_band_ready()):
      if self.coast_in or self.coast_active or self.soft_start_s or self.coast_guard_hold_s:
        self._clear_coast_band()
      braking = self.brake_edge.update(gas_pedal_force, stopping, long_active, accel=self.accel)
      self._launch_release_ramp()
      self.gas = self.brake_edge.limit_gas(self.gas)
      return braking
    coast_force = None
    coast_decel = self._coast_decel(v_ego) if not stopping and v_ego >= BOSCH_A_COAST_MIN_V else None
    if coast_decel is not None:  # None = this car's learner is not trusted or not plausible: coast is off (no table fallback)
      wind_factor = self.civic_learner.windfactor if self.civic_learner is not None else self.bosch_wind_factor
      coast_force = get_honda_bosch_coast_force(v_ego, wind_factor, coast_decel)
    braking = self.brake_edge.update(gas_pedal_force, stopping, long_active, coast_force, wind_force, hill_brake, self.accel)
    self._launch_release_ramp()
    self.gas = self.brake_edge.limit_gas(self.gas)
    was_coasting = self.coast_active
    self._update_coast(gas_pedal_force, stopping, long_active, v_ego, driver_pedal, braking, coast_force)
    self._update_soft_start(braking, stopping, coast_force, was_coasting, gas_pedal_force)
    self.coast_active = coast_force is not None and not braking and (
      gas_pedal_force < BOSCH_A_BRAKE_FORCE_ON or self.coast_in)
    return braking

  def _update_launch_learner(self, a_ego, stopping):
    """After the ramp step, so it sees this tick's brake_edge.limited; no output depends on it. Idle while the Accord tune owns the launch."""
    if self.launch_window is None or self.launch_learner is None or self.brake_edge is None or self.launch_tune_enabled:
      return
    self.launch_learner.update(self.launch_window, self.accel, a_ego, stopping, self.brake_edge.limited)

  def _update_soft_start(self, braking, stopping, coast_force, was_coasting, gas_pedal_force):
    """Brake soft start (see BOSCH_A_COAST_SOFT_START_S). Only reached with the coast toggle on. A request that turns on out
    of a coast ramps self.accel from the coast force in accel terms to the request; the ramp is clipped between the two, so it
    is never harder than the request nor softer than its origin, and it ends at once if the request rises above it."""
    if not braking or coast_force is None:
      self.soft_start_s = 0.0
      return
    if self.soft_start_s == 0.0:
      if not (was_coasting and not stopping and self.accel > BOSCH_A_COAST_SOFT_START_SKIP):
        return
      # coast_force is in the force domain (accel + hill + wind); the ramp runs on the commanded accel
      self.soft_start_from = coast_force - (gas_pedal_force - self.accel)
    elif self.accel <= BOSCH_A_COAST_SOFT_START_SKIP:
      # not in Edward's code: a request that turns hard mid-ramp ends the ramp, so a hard brake is never delayed by it
      self.soft_start_s = 0.0
      return
    ramped = self.soft_start_from + (self.accel - self.soft_start_from) * min(
      self.soft_start_s / BOSCH_A_COAST_SOFT_START_S, 1.0)
    if self.accel >= ramped:
      self.soft_start_s = 0.0
      return
    self.accel = float(np.clip(ramped, min(self.accel, self.soft_start_from), max(self.accel, self.soft_start_from)))
    self.soft_start_s += 2 * DT_CTRL

  def _coast_decel(self, v_ego):
    """Total zero-pedal decel for the brake edge: None (coast off) unless the learner's frozen decision (decided at load and at
    set_coast, CivicCoastLearner.freeze_plausible) is trusted and plausible over 8..32 m/s, then the live fit clamped to
    decel_max(v) (0.35 at 8 m/s .. 0.55 at 32). No per-drive speed coverage is required."""
    learner = self.coast_learner
    if learner is None:
      return None
    d = learner.coast_decel(v_ego)
    return None if d is None else clamp_decel(d, v_ego)

  def _update_coast_learner(self, CC, CS, gas_pedal_force):
    """Feed one tick to the coast learner: engaged coast (zero gas command, no brake) or a driver coast (not engaged)."""
    learner = self.coast_learner
    if learner is None:
      return
    no_pedals = not (CS.out.gasPressed or CS.out.brakePressed)
    if CC.longActive:
      gas_off = gas_pedal_force <= self.params.BOSCH_GAS_LOOKUP_BP[0] or self.gas <= 0.0 or self.coast_withhold
      zero_cmd = gas_off and not self.bosch_braking
    else:
      zero_cmd = True
    learner.update(CS.out.vEgo, CS.out.aEgo, self.hill_pitch, self.pitch_valid, getattr(CS.out, "steeringAngleDeg", 0.0), no_pedals, zero_cmd)

  def _update_coast(self, gas_pedal_force, stopping, long_active, v_ego, driver_pedal, braking, coast_force):
    """Gas <-> coast hysteresis, the replay's D_M10 (docs/replays/2026-12-09-coast-replay.md). Gas counts as on when openpilot
    is active, not braking, the force is above the gas table's floor and the (ramped) gas is above zero. The first tick it is
    not, and the force is at or below coast_force + BOSCH_A_COAST_ENTRY_MARGIN, coast starts; it ends when braking starts,
    stopping, a pedal, speed <= 8 m/s, or the force passes coast_force + margin. Inside that band the gas is held at zero
    (coast_withhold)."""
    gas_on = long_active and not braking and gas_pedal_force > self.params.BOSCH_GAS_LOOKUP_BP[0] and self.gas > 0.0
    self.coast_withhold = False
    if not (long_active and v_ego > BOSCH_A_COAST_MIN_V and not driver_pedal) or braking or stopping or coast_force is None:
      self.coast_in = False
      self.coast_dwell_s = 0.0
      self.coast_guard_s = self.coast_guard_hold_s = 0.0
      return
    dt = 2 * DT_CTRL
    if self.coast_guard_hold_s > 0.0:
      # blocked after a guard hand-back: the gas follows the lookup until the request really drops or the block runs out
      self.coast_guard_hold_s -= dt
      if self.coast_guard_hold_s < 0.5 * dt or self.accel <= self.coast_guard_accel - BOSCH_A_COAST_GUARD_CLEAR:
        self.coast_guard_hold_s = 0.0
      if self.coast_guard_hold_s > 0.0:
        self.coast_in = False
        self.coast_dwell_s = 0.0
        return
    if self.coast_in:
      self.coast_dwell_s += dt  # total time in coast, gas-off ticks included
    else:
      self.coast_dwell_s = 0.0
    if not self.coast_in:
      # Entry: the gas is off AND the request is at or below the coast band (a dip under the gas floor that the request climbs
      # out of again must not start a coast that ends at once).
      if not gas_on and gas_pedal_force <= coast_force + BOSCH_A_COAST_ENTRY_MARGIN:
        self.coast_in = True
    elif not gas_on:
      pass
    else:
      margin = BOSCH_A_COAST_DWELL_OVERRIDE_MARGIN if self.coast_dwell_s < BOSCH_A_COAST_DWELL_S else BOSCH_A_COAST_RESUME_MARGIN
      if gas_pedal_force > coast_force + margin:
        self.coast_in = False
      else:
        self.coast_withhold = True
    # Coast guard: the gas withheld while the car slows more than asked for GUARD_S is handed back to the lookup.
    if self.coast_withhold and self.coast_a_ego is not None and self.accel - self.coast_a_ego > BOSCH_A_COAST_GUARD_DEFICIT:
      self.coast_guard_s += dt
      if self.coast_guard_s >= BOSCH_A_COAST_GUARD_S - 1e-9:
        self.coast_withhold = False
        self.coast_in = False
        self.coast_dwell_s = 0.0
        self.coast_guard_s = 0.0
        self.coast_guard_hold_s = BOSCH_A_COAST_GUARD_HOLD_S
        self.coast_guard_accel = self.accel
    else:
      self.coast_guard_s = 0.0
