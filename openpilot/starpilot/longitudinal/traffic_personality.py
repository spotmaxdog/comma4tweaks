"""Traffic: a fourth driving personality on the distance button, for the Bosch-A Accord on the upstream planner.

To everything else it is Aggressive: the saved setting and the published enum stay aggressive, so a program that does not know Traffic
drives as Aggressive. selfdrived owns the choice (TrafficButton) in memory only: a restart is Aggressive again. It travels in
selfdriveState, in the unused deprecated.alertSound: the same 100 Hz message as the personality it belongs to, so the two can not
disagree, it is in the logs, and it goes stale with selfdrived. No new Params key, no schema change.

The planner (traffic_driving.py, bosch_a_upstream.py) follows closer and fills gaps; the controller
(opendbc honda/bosch_longitudinal.py) closes up faster, up to that gap (bosch_lead_hold.py)."""
from collections import deque
import math

from opendbc.car.honda.values import HondaFlags
from openpilot.starpilot.controllers.wheel_actions import WheelConsumer
from openpilot.starpilot.longitudinal.bosch_a_toggles import long_tuning_active
from openpilot.starpilot.longitudinal.cruise_deadband import accord_bosch_a
from openpilot.starpilot.longitudinal.planner_selection import read_selection
from openpilot.starpilot.saved_source import read_saved

AGGRESSIVE = 0
STALE_NS = 300_000_000  # 0.3 s, as Drive with Load's plan source
OFF, ON = 'engage', 'prompt'  # deprecated.alertSound; 'none' (every other car, an old build): the button is not selfdrived's


# ---- the signal ----
def mark(state, on: bool | None) -> None:
  """on: None leaves selfdriveState as on any other car."""
  if on is not None:
    state.deprecated.alertSound = ON if on else OFF


def owned(sm) -> bool:
  """selfdrived steps the personality for the wheel button (the UI must not do it too)."""
  try:
    return str(sm['selfdriveState'].deprecated.alertSound) in (OFF, ON)
  except (AttributeError, KeyError):
    return False


def selected(state) -> bool:
  try:
    return str(state.deprecated.alertSound) == ON and int(getattr(state.personality, 'raw', state.personality)) == AGGRESSIVE
  except (AttributeError, TypeError, ValueError):
    return False


def shown(sm) -> bool:
  try:
    return selected(sm['selfdriveState'])
  except KeyError:
    return False


def active(sm, now_ns: int) -> bool:
  """Traffic from a selfdriveState of the last STALE_NS. Anything missing, old or invalid is Aggressive."""
  try:
    stamp = sm.logMonoTime['selfdriveState']
    return bool(sm.valid['selfdriveState'] and stamp > 0 and abs(now_ns - stamp) <= STALE_NS and selected(sm['selfdriveState']))
  except (AttributeError, KeyError, TypeError):
    return False


def this_car(CP) -> bool:
  """The hybrid Accord on the Bosch-A harness with its radar: the only car the gap filling was measured and simulated for."""
  return bool(accord_bosch_a(CP) and CP.flags & HondaFlags.HYBRID and not CP.flags & HondaFlags.BOSCH_ALT_RADAR and long_tuning_active(CP))


def supported(CP, params) -> bool:
  """this_car() with the upstream planner (the StarPilot planner has a Traffic Mode of its own)."""
  return this_car(CP) and not read_selection(params).starpilot


# ---- the button (selfdrived) ----
SHORT_PRESS, LONG_PRESS = 1, 6    # wheel_actions.ACTIONS: Cycle personality, Traffic mode
SAVE_S = 1.0                      # the setting is written in the background: what is read back this soon after may be the old value
SLOW_SAVE_S = 10.0                # and a value from before the button's own write is not someone else's choice this long
HOLD_S = 3.0                      # a press held on may send Traffic mode a second time (as the very long press, 2 s later)
HELD_ON = 'VeryLongDistanceButtonControl'


class _Frame:
  """selfdrived's SubMaster with the carState it reads from a socket of its own."""
  def __init__(self, sm, CS, car_ns: int, car_valid: bool):
    self.sm, self.CS = sm, CS
    self.logMonoTime = _With(sm.logMonoTime, car_ns)
    self.recv_time = _With(sm.recv_time, car_ns * 1e-9)
    self.seen, self.alive, self.valid = (_With(x, car_valid) for x in (sm.seen, sm.alive, sm.valid))

  def __getitem__(self, name):
    return self.CS if name == 'carState' else self.sm[name]


class _With:
  def __init__(self, values, car):
    self.values, self.car = values, car

  def __getitem__(self, name):
    return self.car if name == 'carState' else self.values[name]


class TrafficButton:
  """Relaxed, Standard, Aggressive, Traffic, Relaxed, ... one step per press; a long press turns Traffic on or off."""
  def __init__(self, CP, params, personality: int):
    self.CP, self.params = CP, params
    self.personality = int(personality)
    self.traffic = False
    self.consumer = WheelConsumer()
    self.pending = deque(maxlen=32)
    self.saved_s = -math.inf
    self.old: tuple[int, ...] = ()  # the button's own earlier values, until the last one is read back
    self.long_s = -math.inf

  def offer(self, event) -> None:
    wire = event.slcCruiseEvent
    if event.valid and str(wire.kind) == 'wheelAction' and int(wire.wheelAction.actionCode) in (SHORT_PRESS, LONG_PRESS):
      self.pending.append(event)

  def _choose(self, personality: int, traffic: bool, now_s: float) -> None:
    self.traffic = traffic
    if personality != self.personality:
      self.saved_s = now_s  # before the personality: saved() runs in selfdrived's settings thread
      self.old += (self.personality,)
      self.personality = personality
      self.params.put('LongitudinalPersonality', personality)

  def update(self, sm, CS, car_ns: int, car_valid: bool, now_ns: int) -> bool:
    """True when a press changed the personality."""
    if not self.pending:
      return False
    frame, changed, waiting = _Frame(sm, CS, car_ns, car_valid), False, []
    while self.pending:
      event = self.pending.popleft()
      wire = event.slcCruiseEvent.wheelAction
      if now_ns <= int(wire.validUntilMonoTime) and (int(wire.sourceCarStateMonoTime) > car_ns or
                                                     int(wire.sourceCarControlMonoTime) > int(sm.logMonoTime['carControl'])):
        waiting.append(event)  # it names a message newer than the ones here: these come within a frame
        continue
      command = self.consumer.accept(event, self.params, self.CP, frame, now_ns=now_ns)
      safe, readable = read_saved(self.params, 'SafeMode', 8)
      if command is None or not readable or safe not in (None, b'0'):
        continue
      now_s = now_ns * 1e-9
      if command.action == SHORT_PRESS:
        if self.personality == AGGRESSIVE and not self.traffic:
          self._choose(AGGRESSIVE, True, now_s)
        else:
          self._choose((self.personality - 1) % 3, False, now_s)
        changed = True
      elif command.key != HELD_ON or now_s - self.long_s > HOLD_S:
        self._choose(AGGRESSIVE, not self.traffic, now_s)
        self.long_s = now_s
        changed = True
    self.pending.extend(waiting)
    return changed

  def saved(self, value: int, now_ns: int) -> bool:
    """The setting as read back. True when someone else changed it: that choice counts, and Traffic ends."""
    if self.traffic:
      safe, readable = read_saved(self.params, 'SafeMode', 8)
      if not readable or safe not in (None, b'0'):
        self.traffic = False  # the button can not turn it off any more
    value, age_s = int(value), now_ns * 1e-9 - self.saved_s
    if age_s < SAVE_S:
      return False
    if value == self.personality:
      self.old = ()
      return False
    if value in self.old and age_s < SLOW_SAVE_S:
      return False
    self.personality, self.traffic, self.old = value, False, ()
    return True
