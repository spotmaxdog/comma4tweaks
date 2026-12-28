"""What openpilot is doing, on the car's own head-up display: how far the car ahead is, and one short line of text.

The only channel the head unit gives us for it is turn-by-turn (nav_status.py), so the distance to the car ahead goes where
the distance to the turn would, the text where the street would, and the arrow stays straight. Display only.
"""
from __future__ import annotations

import math
import time

from opendbc.car.honda.bosch_dwl import lockup_state
from openpilot.starpilot.longitudinal.traffic_personality import selected
from openpilot.starpilot.system.starport.fuel import FuelEconomy, FuelReader
from openpilot.starpilot.system.starport.hud_symbols import SymbolTest
from openpilot.starpilot.system.starport.nav_status import UNIT_FEET, UNIT_METERS
from openpilot.starpilot.ui.onroad_drive_notes import CAR_AHEAD, STOP, SLOWING as SLOWING_AT, SlowNote, slow_reason

# The 2018 Accord's windshield display cut "Car 1.3s 27mpg*" to "Car 1.3s 27mp" (2026-12-27); its instrument panel shows two more.
WIDTH = 13
OFF, GAS, STEERING_ONLY, PAUSED = "Off", "Gas override", "LKAS", "Paused"  # short, so the mpg, engine speed and gear sign fit after them
STOPPED, STOPPING = "Stop", "Stopping"
# Following, close behind and cruising say nothing in words (the seconds alone when following: "1.2s", "0.5s"; "42 2380*" on the
# open road): the words took the room the owner wanted for the engine speed (2026-12-28).
SLOW_LEAD, SLOWING, CLOSE, FOLLOWING, CRUISING = "Slow for car", "Slowing", "", "", ""
LOCKED = "*"  # the engine drives the wheels directly; plain until a gear sign is seen to work on the car (hud_symbols.py)
UNLOCKED = "\u00a0"  # holds the sign's place so the mpg does not move; an ordinary space at the end may be trimmed off

FRESH_S = 1.0          # older than this: nothing is sent, rather than something old
LEAD_LOST_S = 0.75     # a lead can drop out for a moment
SETTLE_S = 0.5         # another text has to last this long to show
READ_S = 2.0           # and a text stays at least this long
FOLLOWING_S = 3.0      # farther than this is only a car up the road
CLOSE_S, NOT_CLOSE_S = 0.6, 0.7  # under the shortest following time the owner asked for (0.9 s)
GAP_EVERY_S = 1.0      # the seconds after "Car" change at most this often: the car asks for 1 s between messages
GAP_STEP = 0.08        # and not back and forth between two tenths
CLOSE_FROM = 9.0       # m/s; in slow traffic seconds say nothing
STOP_AHEAD = 1.0       # m/s: the model sees the car this slow at the end of its 10 s path
LOCK_SETTLE_S = 0.5    # a change of the lock has to last this long to show
AT_ONCE = (OFF, GAS, STEERING_ONLY, PAUSED, STOPPED, STOPPING)


def lead_display(meters: float | None, metric: bool) -> tuple[int, int]:
  """(value x 1000, unit) in steps of 10 ft or 5 m; 0 only when there is nothing to show a distance to."""
  size, unit = (meters or 0.0, UNIT_METERS) if metric else ((meters or 0.0) * 3.28084, UNIT_FEET)
  step = 5 if metric else 10
  return (max(1, round(size / step)) * step * 1000 if size > 0.0 else 0), unit


class TrafficNote:
  """"Traffic on" and "Traffic off" for a moment after the distance button changed it. Never in the place of AT_ONCE's."""
  def __init__(self):
    self._on: bool | None = None
    self._until_s = -math.inf

  def update(self, now_s: float, on: bool, text: str) -> str:
    if self._on is not None and on != self._on:
      self._until_s = now_s + READ_S
    self._on = on
    return ("Traffic on" if on else "Traffic off") if now_s < self._until_s and text not in AT_ONCE else text


class DriveStatus:
  def __init__(self):
    self._note = SlowNote()
    self._lead: float | None = None
    self._lead_s = -math.inf
    self._close = False
    self._text: str | None = None
    self._wanted: str | None = None
    self._wanted_s = self._shown_s = 0.0
    self._gap: float | None = None
    self._gap_s = -math.inf
    self._locked = False
    self._lock_s: float | None = None  # since when it differs from what is shown

  def _following(self, now_s: float, lead: float | None, speed: float) -> str:
    if lead is None:
      self._close = False
      return CRUISING
    gap = lead / max(speed, 0.1)
    self._close = speed > CLOSE_FROM and gap < (NOT_CLOSE_S if self._close else CLOSE_S)
    return CLOSE if self._close else FOLLOWING if gap < FOLLOWING_S else CRUISING

  def _seconds(self, now_s: float, speed: float) -> str:
    """" 1.2s" behind the car ahead, bumper to radar, no margin taken off."""
    if self._lead is None or speed < 1.0:
      self._gap = None
      return ""
    gap = min(self._lead / speed, 9.9)
    if self._gap is None or abs(gap - self._gap) > GAP_STEP and not 0.0 <= now_s - self._gap_s < GAP_EVERY_S:
      self._gap, self._gap_s = round(gap, 1), now_s
    return f" {self._gap:.1f}s"

  def _lock(self, now_s: float, locked: bool) -> str:
    if locked == self._locked:
      self._lock_s = None
    elif self._lock_s is None or now_s < self._lock_s:
      self._lock_s = now_s
    elif now_s - self._lock_s >= LOCK_SETTLE_S:
      self._locked, self._lock_s = locked, None
    return LOCKED if self._locked else UNLOCKED

  def update(self, now_s: float, *, speed: float, standstill: bool, lead: float | None, enabled: bool, long_active: bool,
             lat_active: bool, a_target: float | None, should_stop: bool, source: str, force_stop: bool, model_end: float | None = None,
             model_stop: float | None = None, gas: bool = False, economy: str = '', locked: bool = False,
             rpm: float | None = None) -> dict:
    if lead is not None and math.isfinite(lead) and lead > 0.0:
      self._lead, self._lead_s = lead, now_s
    elif not 0.0 <= now_s - self._lead_s <= LEAD_LOST_S:
      self._lead = None
    long_active = enabled and long_active
    # The plan's own stop request only comes at walking speed; slowing on the model's path to a stop is stopping too.
    should_stop = should_stop or source == 'e2e' and model_end is not None and model_end < STOP_AHEAD and a_target is not None and a_target < SLOWING_AT
    reason = slow_reason(a_target, should_stop, source, force_stop, False, speed, None, None)
    note = self._note.update(now_s, long_active and not standstill, reason)
    following = self._following(now_s, self._lead, speed)
    if not long_active:
      text = GAS if enabled and gas else STEERING_ONLY if lat_active else PAUSED if enabled else OFF
    elif standstill:
      text = STOPPED
    elif note is not None:
      text = {CAR_AHEAD: SLOW_LEAD, STOP: STOPPING}.get(note, SLOWING)
    else:
      text = following
    if text != self._wanted:
      self._wanted, self._wanted_s = text, now_s
    settled = not 0.0 <= now_s - self._wanted_s < SETTLE_S and not 0.0 <= now_s - self._shown_s < READ_S
    if text != self._text and (self._text is None or text in AT_ONCE or settled):
      self._text, self._shown_s = text, now_s
    # Without a car ahead, a stop shows how far off the model puts it.
    distance = self._lead or (model_stop if self._text == STOPPING and model_end is not None and model_end < STOP_AHEAD else None)
    seconds = self._seconds(now_s, speed)
    lock = self._lock(now_s, locked)
    # The mpg, engine speed and gear sign sit in the same places on the car's 13 characters, so they do not move as the word before
    # them changes: 4 for the state (1.2s, 0.5s, LKAS, Off, Stop; blank while cruising), mpg right-aligned in 2, engine speed
    # right-aligned in 4, the gear sign. Non-breaking spaces hold every empty place and every gap: the car trims or collapses a plain
    # one (owner, 2026-12-28).
    if self._text in (FOLLOWING, CRUISING, STEERING_ONLY, OFF, STOPPED):
      near = self._lead is not None and speed >= 1.0 and self._lead / speed < FOLLOWING_S  # following, close and cruising share the empty word
      head = seconds.strip() if self._text == FOLLOWING and near and seconds else self._text
      rpm_text = ''
      if rpm is not None and math.isfinite(rpm) and rpm >= 0.0:
        rpm_text = f"{min(int(round(rpm / 10.0)) * 10, 9990)}"
      shown = UNLOCKED.join((head.ljust(4, UNLOCKED), economy.rjust(2, UNLOCKED), rpm_text.rjust(4, UNLOCKED) + lock))
      # 1.2s 42 2380* | 0.5s 42 2380* | LKAS 42 2380* | Off  42 2380* | Stop    750* |      42 2380* (cruising)
    else:
      shown = self._text  # the note words: Slow for car, Slowing, Stopping, Gas override, Paused
    return {'state': 'guiding', 'road': shown, 'type': 'continue', 'modifier': 'straight', 'distance': max(distance or 0.0, 0.0)}


def direct_drive(car) -> bool:
  """The Accord hybrid's lockup clutch is closed: engine speed in a fixed ratio to road speed (96 % of the highway time on 2026-12-27)."""
  try:
    return lockup_state(float(car.deprecated.engineRpm), float(car.vEgo)) == 'locked'
  except (AttributeError, TypeError, ValueError):
    return False


def engine_rpm(car) -> float | None:
  try:
    return float(car.deprecated.engineRpm)
  except (AttributeError, TypeError, ValueError):
    return None


class DriveReader:
  """DriveStatus from openpilot's messages; called on the NavFeed thread, off the Android Auto loop."""
  SERVICES = ('carState', 'carControl', 'selfdriveState', 'radarState', 'longitudinalPlan', 'starpilotLongitudinalPlan', 'modelV2')

  def __init__(self, sm=None, params=None):
    self.sm, self.params, self.status = sm, params, DriveStatus()
    self.symbols = SymbolTest()
    self.fuel, self.economy = FuelReader(), FuelEconomy()
    self.traffic = TrafficNote()

  def _economy(self, now_s: float, car, metric: bool) -> str:
    if metric:
      return ''
    speed = float(car.vEgoCluster)  # vEgo reads 2.5 % high on the Accord, the dash does not
    try:
      found = self.fuel(now_s)
    except Exception:  # the rest of the line does not depend on it
      return ''
    if found is not None:
      self.economy.add(*found, speed)
    return self.economy.text(now_s, speed)

  def __call__(self) -> dict | None:
    if self.sm is None:
      from openpilot.cereal import messaging
      from openpilot.common.params import Params
      self.sm, self.params = messaging.SubMaster(list(self.SERVICES)), Params()
    sm = self.sm
    sm.update(0)
    now_ns = time.monotonic_ns()
    fresh = {name: sm.seen[name] and 0 <= now_ns - sm.logMonoTime[name] <= FRESH_S * 1e9 for name in self.SERVICES}
    car = sm['carState']
    parked = fresh['carState'] and str(car.gearShifter) == 'park' and abs(car.vEgo) < 0.1
    if (symbol := self.symbols.update(now_ns / 1e9, parked)) is not None:
      return symbol
    if not all(fresh[name] for name in ('carState', 'carControl', 'selfdriveState', 'radarState')):
      self.status = DriveStatus()
      return None
    control, lead, plan = sm['carControl'], sm['radarState'].leadOne, sm['longitudinalPlan']
    planned, stop = fresh['longitudinalPlan'], sm['starpilotLongitudinalPlan']
    path, ahead = (sm['modelV2'].velocity.x, sm['modelV2'].position.x) if fresh['modelV2'] else ((), ())
    metric = self.params.get_bool('IsMetric')
    snap = self.status.update(now_ns / 1e9, speed=float(car.vEgo), standstill=bool(car.standstill),
                              lead=float(lead.dRel) if lead.present else None, enabled=bool(sm['selfdriveState'].enabled),
                              long_active=bool(control.longActive), lat_active=bool(control.latActive),
                              a_target=float(plan.aTarget) if planned else None, should_stop=bool(planned and plan.shouldStop),
                              source=str(plan.longitudinalPlanSource),
                              force_stop=bool(fresh['starpilotLongitudinalPlan'] and (stop.forceStopBraking or stop.forceStopHolding)),
                              model_end=float(path[-1]) if len(path) else None,
                              model_stop=float(ahead[-1]) if len(ahead) else None, gas=bool(car.gasPressed),
                              economy=self._economy(now_ns / 1e9, car, metric), locked=direct_drive(car), rpm=engine_rpm(car))
    snap['road'] = self.traffic.update(now_ns / 1e9, selected(sm['selfdriveState']), snap['road'])
    return {**snap, 'metric': metric, 'display': lead_display(snap['distance'], metric)}
