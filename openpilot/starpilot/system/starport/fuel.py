"""Instantaneous miles per gallon, from the car's own fuel counter. Display only.

CRUISE (804, 10 Hz) carries TRIP_FUEL_CONSUMED: 0 at ignition, then up with the fuel used; it stands still while the car drives on
the battery. One count is taken as 0.1 mL: with that the owner's 2018 Accord Hybrid gives 34 to 44 mpg over the parts of a drive on
2026-12-27. Not yet compared with the dash. The owner asked for the instantaneous value (2026-12-28), not an average: the counter is
read about once a second, so the value is the fuel used and the distance driven since the reading before the newest one.
"""
from __future__ import annotations

import math

FUEL_ADDRESS, FUEL_BUS = 804, 1
GALLON_COUNTS = 37854.1   # 3.78541 L at 0.1 mL a count
MILE = 1609.344           # m
ELECTRIC = "\u26a1"       # no fuel used: driving on the battery
GAP_S = 2.5               # no counter for this long: start anew
MOVING = 3.0              # m/s; slower says nothing
MAX_PER_S = 150           # counts; the most seen was 6 in 0.1 s
MOST = 99
SCAN_EVERY_S = 0.9
SCAN = 11                 # messages of 10 ms: one of them has the counter


class FuelEconomy:
  """Miles per gallon since the reading before the newest one (about a second): the instantaneous value, not an average."""
  def __init__(self):
    self._prev: tuple[float, int, float] | None = None  # the reading before the newest: time, counter, speed
    self._shown, self._shown_s = "", -math.inf

  def reset(self) -> None:
    self._prev = None
    self._shown, self._shown_s = "", -math.inf

  def add(self, at_s: float, raw: int, speed: float) -> None:
    if not math.isfinite(speed):
      return self.reset()
    prev, self._prev = self._prev, (at_s, raw, speed)
    if prev is None:
      return
    dt, used = at_s - prev[0], (raw - prev[1]) % 65536
    if not 0.0 < dt <= GAP_S or used > MAX_PER_S * dt:
      self._shown, self._shown_s = "", -math.inf
      return
    meters = max(0.5 * (prev[2] + speed), 0.0) * dt
    self._shown = ELECTRIC if used == 0 else f"{min(MOST, max(1, round(meters / MILE * GALLON_COUNTS / used)))}"
    self._shown_s = at_s

  def text(self, now_s: float, speed: float) -> str:
    """"42" (no pump sign: its place went to the engine speed), the bolt with no fuel used, or "" when it is not known."""
    if not 0.0 <= now_s - self._shown_s <= GAP_S or not speed >= MOVING:
      return ""
    return self._shown


class FuelReader:
  """The newest counter off the CAN socket. About once a second it looks through the last 0.11 s; the rest is thrown away unread."""
  def __init__(self, receive=None):
    self._receive = receive
    self._next_s = -math.inf

  def __call__(self, now_s: float) -> tuple[float, int] | None:
    if self._receive is None:
      from openpilot.cereal import messaging
      sock = messaging.sub_sock('can')
      self._receive = lambda: [messaging.log_from_bytes(raw) for raw in messaging.drain_sock_raw(sock)[-SCAN:]]
    if 0.0 <= self._next_s - now_s <= SCAN_EVERY_S:
      return None
    self._next_s = now_s + SCAN_EVERY_S
    for event in reversed(self._receive()):
      for frame in event.can:
        if frame.address == FUEL_ADDRESS and frame.src == FUEL_BUS and len(frame.dat) >= 4:
          return event.logMonoTime / 1e9, frame.dat[2] << 8 | frame.dat[3]
    return None
