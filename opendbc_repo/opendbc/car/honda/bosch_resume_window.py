"""Bosch-A Accord standstill auto-resume window (owner decision 2026-12-13).

After a true standstill under openpilot long control the car may pull away by itself (the plan launching off a departing
lead or a green light) only within RESUME_WINDOW_S of stopping. The timer counts while longcontrol is in stopping at a
standstill, and restarts when the car moves, disengages or the driver resumes. A launch that is called off before the car
moved does not restart it (2026-12-25; a restart let the car try again 14, 17 and 21 s after a stop, route 00000026 seg 3):
the time runs on, no launch in progress is caught, and the hold takes over when long control is back in stopping.
Once it runs out the car holds (longcontrol stopping: STANDSTILL=1, STANDSTILL_RELEASE=0, BRAKE_REQUEST=1, no
GAS_COMMAND) until the driver resumes with RES (accelCruise / resumeCruise press) or the gas pedal, and openpilot shows
its existing resumeRequired alert. A driver resume out of a hold is a certain launch, so it also disarms the Accord
hybrid creep braking (bosch_creep_approach.CreepApproachGate.disarm_for_launch).

Two instances of one state machine, fed the same carState stream:
  - selfdrived (openpilot/selfdrive/car/car_events.py): the authority. It sees every carState (buttonEvents included) and
    adds EventName.resumeRequired while holding. controlsd reads that event back from onroadEvents and holds the stopping
    state (starpilot/longitudinal/extension.py, via LongitudinalContext.resume_required), so the alert and the hold can
    never disagree for more than a frame.
  - bosch_longitudinal.BoschLongitudinal (card, 50 Hz): a mirror whose only output is the creep feedforward disarm.
    controlsd's own creep floor gate disarms on the event clearing by a driver resume (extension.py).
A brake press disengages Honda long control (long_active False), which resets the window as before. Only ever holds or
delays a launch; it never adds gas.

Hold length: nothing on the openpilot side times a stop out. hondacan sends STANDSTILL=1 / STANDSTILL_RELEASE=0 for any
stopping_counter > 0 (the counter only gates IDLESTOP_ALLOW, radarless only), BoschLongitudinal requests the brake on
every stopping frame, and longcontrol holds CP.stopAccel (-2.0). On the car, two engaged stops on this Accord already ran
far past the window in stopping: route 00000005--252bea28c6 297.0-412.75 s (115.7 s) and 00000007--9df3627544
747.5-832.5 s (85 s). sendcan ACC_CONTROL was STANDSTILL=1, BRAKE_REQUEST=1, STANDSTILL_RELEASE=0, no GAS_COMMAND on every
frame, the car stayed stopped, and brakeHoldActive / parkingBrake never came on (a VSA brake hold or EPB handoff would
raise openpilot's brakeHold / parkingBrake events and disengage, with the car still held). Stops longer than ~2 min are
not in the logs. Unit tests and log evidence only; the window itself is not road-validated.
"""

RESUME_WINDOW_S = 8.0  # s, owner: automatic resume only this long after a true standstill
MOVED_V = 0.3          # m/s, the car really left the place where it stopped
STANDSTILL_V = 0.05    # m/s, true standstill (bosch_creep_approach.DISARM_V); the Honda CS.standstill is vEgo < 1e-5


def supported(cp) -> bool:
  """HONDA_ACCORD on the Bosch-A harness with openpilot longitudinal (extension.bosch_a_accord); False if unreadable."""
  try:
    from opendbc.car.honda.bosch_longitudinal import bosch_a_harness
    from opendbc.car.honda.values import CAR
    return bool(cp.brand == "honda" and cp.openpilotLongitudinalControl and cp.carFingerprint == CAR.HONDA_ACCORD and
                bosch_a_harness(cp))
  except Exception:
    return False


class StandstillResumeWindow:
  def __init__(self, dt: float):
    self.dt = dt
    # whole frames, so the boundary does not drift with float accumulation (800 x 0.01 s sums to 7.99999...)
    self.window_frames = int(round(RESUME_WINDOW_S / dt))
    self.reset()

  def reset(self):
    self.stopped_frames = 0
    self.holding = False

  @property
  def stopped_s(self) -> float:
    return self.stopped_frames * self.dt

  def update(self, *, long_active: bool, stopping: bool, standstill: bool, v_ego: float, gas_pressed: bool,
             resume_pressed: bool) -> bool:
    """Call every frame with the frame's inputs (stopping: longControlState is stopping; resume_pressed: a new RES press
    this frame). Returns True on the frame a driver resume ends a hold."""
    if gas_pressed or resume_pressed:
      # the driver resumes (a gas press always overrides, as before): the window restarts from zero
      resumed = self.holding
      self.reset()
      return resumed
    if not long_active:
      self.reset()  # disengaged (brake press, cancel, fault)
    elif self.holding:
      pass  # held until the driver resumes or long control disengages, even if the car creeps under the brake
    elif not standstill and abs(v_ego) > MOVED_V:
      self.stopped_frames = 0  # a later stop starts a new window
    elif self.stopped_frames or stopping and (standstill or v_ego < STANDSTILL_V):
      self.stopped_frames += 1
      # Only from stopping: a launch counts from the command, not from motion. The Bosch-A car takes 0.9-1.7 s from the standstill
      # release to moving (bosch_longitudinal BOSCH_A_LAUNCH_GAS_RAMP_S notes), so a lead departing at 7.9 s must not be
      # caught by the hold at 8.0 s while the car is still stationary.
      self.holding = stopping and (standstill or v_ego < STANDSTILL_V) and self.stopped_frames >= self.window_frames
    return False
