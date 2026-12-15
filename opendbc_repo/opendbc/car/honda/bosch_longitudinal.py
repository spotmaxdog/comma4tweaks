import math

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, structs
from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
from opendbc.car.honda.brake_onset import BrakeOnsetCompensation
from opendbc.car.honda.bosch_coast import (DEFAULT_PROFILE, GLIDE_GAS, GLIDE_GAS_RAMP, MODE_GLIDE, MODE_LOAD, MODE_PASS,
                                           DriveWithLoad)
from opendbc.car.honda.bosch_creep_approach import CreepApproachGate
from opendbc.car.honda.bosch_resume_window import StandstillResumeWindow
from opendbc.car.honda.bosch_low_speed_brake import LowSpeedBrakeAssist
from opendbc.car.honda.bosch_gas_learner import CIVIC_CALIB, CRV_CALIB, CivicGasLearner, LEARN_VERSION, gas_lookup_accel
from opendbc.car.honda.values import CAR, CruiseButtons, HondaFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState
# Cars on the ns live gas learner, each with its own calibration; every other car keeps the shared learner.
GAS_LEARNER_CALIB = {CAR.HONDA_CIVIC_BOSCH: CIVIC_CALIB, CAR.HONDA_CRV_5G: CRV_CALIB}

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
CRUISE_SOURCE_DWELL_S = 0.5          # s of cruise plan source before Drive with Load reshapes the plan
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

def update_honda_bosch_braking(braking: bool, gas_pedal_force: float, stopping: bool, long_active: bool) -> bool:
  if not long_active:
    return False
  if stopping:
    return True
  if braking:
    return gas_pedal_force <= BOSCH_BRAKE_FORCE_RELEASE
  return gas_pedal_force < BOSCH_BRAKE_FORCE_ON

class BoschABrakeEdge:
  """Bosch-A harness brake request with a deeper on threshold, a minimum hold and a gas ramp after release."""
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.braking = False
    self.hold_s = 0.0
    self.release_s = math.inf
    self.stopping = False
    self.ramp_s = BOSCH_A_RELEASE_GAS_RAMP_S

  def update(self, gas_pedal_force: float, stopping: bool, long_active: bool) -> bool:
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
      self.braking = held or gas_pedal_force <= BOSCH_BRAKE_FORCE_RELEASE
    else:
      self.braking = gas_pedal_force < BOSCH_A_BRAKE_FORCE_ON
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
    if self.braking or self.release_s >= self.ramp_s or gas <= BOSCH_A_RELEASE_GAS_START:
      return gas
    return BOSCH_A_RELEASE_GAS_START + (gas - BOSCH_A_RELEASE_GAS_START) * self.release_s / self.ramp_s


def get_honda_bosch_wind_brake_mps2(v_ego: float) -> float:
  return float(np.interp(v_ego, [0.0, 13.4, 22.4, 31.3, 40.2], [0.0, 0.049, 0.136, 0.267, 0.441]))

def bosch_a_harness(cp):
  """A verified classic Bosch car running the Bosch-A radar harness (same car gate as BoschARadar)."""
  return (cp.carFingerprint in VERIFIED_BOSCH_A_CARS and not cp.radarUnavailable and
          not cp.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_ALT_RADAR))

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
    self.accel = 0.0
    self.gas = 0.0
    self.bosch_braking = False
    self.bosch_last_gas = 0.0
    # Civic Bosch runs the ns live gas learner (bosch_gas_learner.py); every other car keeps the shared learner below.
    calib = GAS_LEARNER_CALIB.get(cp.carFingerprint)
    self.civic_learner = CivicGasLearner(calib=calib) if calib is not None else None
    self.learner_version = LEARN_VERSION if self.civic_learner is not None else None
    self.learner_start_gas = calib.start_gasfactor if calib is not None else 1.0
    # Bosch-A harness cars only (owner 2026-10-24). The brake_onset.py fit and the edge numbers are from the Civic;
    # on the CR-V 5G they are static only. update() runs every other control frame.
    bosch_a = bosch_a_harness(cp)
    self.brake_onset = BrakeOnsetCompensation(2 * DT_CTRL) if bosch_a else None
    self.brake_edge = BoschABrakeEdge(2 * DT_CTRL) if bosch_a else None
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
    # Drive with load (bosch_coast.py): capped load in a speed band, zero load without regen. Bosch-A Accord only,
    # off until set_coast
    self.coast = DriveWithLoad(2 * DT_CTRL) if (bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD) else None
    self.coast_enabled = False
    self.coast_mode = MODE_PASS
    # The planner's plan source, handed in by card (openpilot/starpilot/car/honda/drive_with_load_caller.py) before each
    # apply. Drive with Load reshapes only a plan the cruise candidate made; anything else (lead, e2e, unknown) is stock.
    self.plan_source = None
    self.cruise_source_s = 0.0
    self.coast_active = False
    # Launch tune: freeze the learner through a launch and boost the launch gas. Off until set_launch_tune
    # applies the saved preference (the launch_tune argument is a test override).
    self.launch_tune_enabled = bool(bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD and launch_tune is True)
    self.launch_window_open = False
    self.launch_window_s = 0.0
    self.launch_move_s = None
    self.set_factors(self.learner_start_gas, 1.0)

  def set_launch_tune(self, enabled: bool):
    """Apply the saved launch-tune preference; the Bosch-A Accord gate stays in this class."""
    self.launch_tune_enabled = bool(enabled and bosch_a_harness(self.CP) and self.CP.carFingerprint == CAR.HONDA_ACCORD)
    if not self.launch_tune_enabled:
      self.launch_window_open = False
      self.launch_window_s = 0.0
      self.launch_move_s = None

  def set_coast(self, enabled: bool, profile: str | None = DEFAULT_PROFILE):
    """Apply the saved Drive with Load preference; only cars built with a DriveWithLoad can use it.
    profile: the highway band (bosch_coast.HIGHWAY_PROFILES), or "city" for the city band at every speed."""
    self.coast_enabled = bool(enabled and self.coast is not None)
    if self.coast is not None:
      self.coast.profile = profile
      if not self.coast_enabled:
        self.coast.reset()
        self.coast_mode = MODE_PASS

  def set_plan_source(self, source: str | None):
    self.plan_source = source

  def set_factors(self, gas, wind):
    if self.civic_learner is not None:
      self.civic_learner.load(gas, wind)
      self.bosch_gas_factor = self.civic_learner.raw_gasfactor
      self.bosch_wind_factor = self.civic_learner.raw_windfactor
      return
    self.bosch_gas_factor = float(gas) if math.isfinite(gas) and 0.01 <= gas <= 3.0 else 1.0
    self.bosch_wind_factor = float(wind) if math.isfinite(wind) and 0.1 <= wind <= 5.0 else 1.0
    self.bosch_wind_factor_before_brake = self.bosch_wind_factor
    self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
    self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor

  def observe_orientation(self, orientation):
    if len(orientation) == 3 and math.isfinite(orientation[1]):
      self.pitch = orientation[1]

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

  def update(self, CC, CS, accel):
    actuators = CC.actuators
    hill_brake = math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY
    wind_brake_mps2 = get_honda_bosch_wind_brake_mps2(CS.out.vEgo)
    min_gas = self.params.BOSCH_GAS_LOOKUP_BP[0]
    self.accel = float(np.clip(accel, self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
    target = self.accel
    if self.brake_onset is not None:
      self.accel = self.brake_onset.update(self.accel, active=bool(
        CC.longActive and actuators.longControlState == LongCtrlState.pid and
        not CS.out.gasPressed and not CS.out.brakePressed))
    if self.low_speed_brake is not None:
      lcs = actuators.longControlState
      self.accel = self.low_speed_brake.update(target, self.accel, CS.out.aEgo, CS.out.vEgo,
        active=bool(CC.longActive and lcs in (LongCtrlState.pid, LongCtrlState.stopping) and
                    not CS.out.gasPressed and not CS.out.brakePressed),
        stopping=lcs == LongCtrlState.stopping)
      self.accel = float(np.clip(self.accel, self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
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
    if self.civic_learner is not None:
      return self._update_civic(CC, CS, hill_brake, wind_brake_mps2, min_gas)
    gas_pedal_force = self.accel + hill_brake
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      gas_pedal_force += wind_brake_mps2 * self.bosch_wind_factor
    brakes_allowed = True
    if self.coast_enabled:
      # a driver press counts as inactive, so the mode resets instead of resuming where it left off
      # only a cruise-sourced plan: a lead, the e2e model or an unknown source runs the stock path unchanged. The mode
      # engages after CRUISE_SOURCE_DWELL_S of cruise (in experimental mode min() can alternate cruise/e2e frame to
      # frame) and drops on the first frame of anything else
      self.cruise_source_s = self.cruise_source_s + 2 * DT_CTRL if self.plan_source == "cruise" else 0.0
      self.coast_active = bool(CC.longActive and not CS.out.gasPressed and not CS.out.brakePressed and
                               self.cruise_source_s >= CRUISE_SOURCE_DWELL_S)
      coast_target, brakes_allowed = self.coast.update(
        gas_pedal_force, CS.out.vEgo, CC.hudControl.setSpeed, self.coast_active,
        actuators.longControlState,
        raw_plan_force=gas_pedal_force + target - self.accel, plan_accel=target,
        road_load=wind_brake_mps2 * self.bosch_wind_factor, engine_rpm=getattr(CS, "engine_rpm", None))
      self.coast_mode = self.coast.mode
      if coast_target != gas_pedal_force:
        if not brakes_allowed:
          # ACCEL_COMMAND (and the learner's plan) becomes the accel the force target implies: plan - aEgo stays a fair
          # gas error. On a brake frame it stays the plan's: the ACC brakes to it, and only the brake edge sees the target
          self.accel += coast_target - gas_pedal_force
        gas_pedal_force = coast_target
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      # GLIDE sends a fixed gas, not the lookup's: plan - aEgo there says nothing about the gas factor
      if (actuators.longControlState == LongCtrlState.pid and (not CS.out.gasPressed) and not self.launch_window_open and
          self.coast_mode != MODE_GLIDE):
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
        if gas_error != 0.0 and (not CS.out.brakePressed) and (CS.out.vEgo > 0.0):
          wind_learn_speed = 100.0 if self.CP.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR) else 1000.0
          wind_adjust = 1.0 + wind_brake_mps2 / wind_learn_speed
          if gas_error > 0.0:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor * wind_adjust, 0.1, 3.0))
          else:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor / wind_adjust, 0.1, 3.0))
        if learn_force <= 0.0:
          self.bosch_wind_factor = max(self.bosch_wind_factor, self.bosch_wind_factor_before_brake)
        else:
          self.bosch_wind_factor_before_brake = self.bosch_wind_factor
        if learn_force >= self.params.BOSCH_ACCEL_MAX:
          self.bosch_gas_factor = min(self.bosch_gas_factor, self.bosch_gas_factor_before_gasmax)
          self.bosch_wind_factor = min(self.bosch_wind_factor, self.bosch_wind_factor_before_gasmax)
        else:
          self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
          self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor
    launch_factor = self.bosch_gas_factor
    if self.launch_window_open:
      launch_factor = BOSCH_A_LAUNCH_FACTOR
    gas_lookup_input = gas_pedal_force * launch_factor
    self.gas = float(np.interp(gas_lookup_input, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    if self.coast_mode == MODE_GLIDE:
      # zero motor torque: the fixed glide gas, reached at GLIDE_GAS_RAMP from wherever the gas was for a cruise glide
      # (drift, downhill); at once for a real slowdown (a lead or curve gentler than the brake), which a ramp from the
      # cruise gas would answer with up to 1.8 s of push
      if self.coast.fast_glide:
        self.gas = min(GLIDE_GAS, self.gas) if self.gas >= 0.0 else GLIDE_GAS
      else:
        self.gas = max(GLIDE_GAS, self.bosch_last_gas - GLIDE_GAS_RAMP * 2 * DT_CTRL)
    elif self.coast_mode == MODE_LOAD:
      # back out of a glide (or any load rise) at the same rate, not the shared +60 per frame (30 -> 292 in 0.1 s)
      self.gas = min(self.gas, self.bosch_last_gas + GLIDE_GAS_RAMP * 2 * DT_CTRL)
    stopping = actuators.longControlState == LongCtrlState.stopping
    was_braking = self.bosch_braking
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive, brakes_allowed)
    if self.creep_ff_enabled and self.brake_edge is not None:
      self._limit_creep_ff_edge(gas_pedal_force - self.creep_ff, target, stopping, was_braking)
    self.bosch_last_gas = self.gas
    if self.coast_enabled:
      # the declutch learner sees the force the gas actually asks for (after the ramps), not the mode's target
      if self.bosch_braking:
        commanded = gas_pedal_force
      else:
        commanded = float(np.interp(self.gas, self.params.BOSCH_GAS_LOOKUP_V, self.params.BOSCH_GAS_LOOKUP_BP)) / max(launch_factor, 0.1)
      self.coast.observe_commanded(commanded, CS.out.vEgo, getattr(CS, "engine_rpm", None), self.coast_active,
                                   road_load=wind_brake_mps2 * self.bosch_wind_factor)
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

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
    gas_pedal_force = self.accel + hill_brake + wind_brake_mps2 * learner.windfactor
    at_accel_max = gas_pedal_force >= self.params.BOSCH_ACCEL_MAX
    if not at_accel_max and learner.calib.guard_lookup_saturation:
      # applied factor from before this tick's update: the factor may not rise while the gas table is already saturated
      at_accel_max = gas_lookup_accel(gas_pedal_force, hill_brake, learner.gasfactor, min_gas,
                                      learner.calib) >= self.params.BOSCH_GAS_LOOKUP_BP[-1]
    learner.update(self.accel, CS.out.aEgo, gas_pedal_force, wind_brake_mps2,
                   engaged=CC.longActive and actuators.longControlState == LongCtrlState.pid,
                   gas_pressed=CS.out.gasPressed, brake_pressed=CS.out.brakePressed, v_ego=CS.out.vEgo,
                   pitch=self.pitch, at_accel_max=at_accel_max)
    # Saved values are the learned factors; the applied ones trail them through the filter.
    self.bosch_gas_factor = learner.raw_gasfactor
    self.bosch_wind_factor = learner.raw_windfactor
    lookup = gas_lookup_accel(gas_pedal_force, hill_brake, learner.gasfactor, min_gas, learner.calib)
    self.gas = float(np.interp(lookup, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    stopping = actuators.longControlState == LongCtrlState.stopping
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive)
    self.bosch_last_gas = self.gas
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

  def _update_braking(self, gas_pedal_force, stopping, long_active, brakes_allowed=True):
    """Brake request; on Bosch-A harness cars also the minimum hold and the gas ramp after release (self.gas).
    brakes_allowed False (a Drive with Load glide/load frame): no request, and the edge is reset so it holds no phantom
    brake (its 1.5 s hold, then a release gas ramp nobody planned) while the mode drives."""
    if not brakes_allowed:
      if self.brake_edge is not None:
        self.brake_edge.reset()
      return False
    if self.brake_edge is None:
      return update_honda_bosch_braking(self.bosch_braking, gas_pedal_force, stopping, long_active)
    braking = self.brake_edge.update(gas_pedal_force, stopping, long_active)
    self.gas = self.brake_edge.limit_gas(self.gas)
    return braking
