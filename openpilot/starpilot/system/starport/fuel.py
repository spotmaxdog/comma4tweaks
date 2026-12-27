"""Miles per gallon of the last seconds, from the car's own fuel counter. Display only.

CRUISE (804, 10 Hz) carries TRIP_FUEL_CONSUMED: 0 at ignition, then up with the fuel used; it stands still while the car drives on
the battery. One count is taken as 0.1 mL: with that the owner's 2018 Accord Hybrid gives 34 to 44 mpg over the parts of a drive on
2026-12-27. Not yet compared with the dash.
"""
from __future__ import annotations

import math
from collections import deque

FUEL_ADDRESS, FUEL_BUS = 804, 1
GALLON_COUNTS = 37854.1   # 3.78541 L at 0.1 mL a count
MILE = 1609.344           # m
MPG = "\u26fd"            # a gas pump, one character for "mpg" on the windshield display's 13; the owner's choice
ELECTRIC = "\u26a1"       # no fuel used: driving on the battery
WINDOW_S = 5.0
ENOUGH_S = 4.0
GAP_S = 2.5               # no counter for this long: start anew
SHOW_EVERY_S = 2.0
MOVING = 3.0              # m/s; slower says nothing
MAX_PER_S = 150           # counts; the most seen was 6 in 0.1 s
MOST = 99
SCAN_EVERY_S = 0.9
SCAN = 11                 # messages of 10 ms: one of them has the counter


class FuelEconomy:
  def __init__(self):
    self._points: deque[tuple[float, float, float]] = deque()  # time, counts since the first, meters since the first
    self._raw = 0
    self._shown, self._shown_s = "", -math.inf

  def reset(self) -> None:
    self._points.clear()
    self._shown, self._shown_s = "", -math.inf

  def add(self, at_s: float, raw: int, speed: float) -> None:
    if not math.isfinite(speed):
      return self.reset()
    if self._points:
      last_s, counts, meters = self._points[-1]
      dt, used = at_s - last_s, (raw - self._raw) % 65536
      if dt == 0.0:
        return
      if not 0.0 < dt <= GAP_S or used > MAX_PER_S * dt:
        self.reset()
      else:
        self._points.append((at_s, counts + used, meters + max(speed, 0.0) * dt))
    if not self._points:
      self._points.append((at_s, 0, 0.0))
    self._raw = raw
    while len(self._points) > 2 and at_s - self._points[1][0] >= WINDOW_S:
      self._points.popleft()

  def text(self, now_s: float, speed: float) -> str:
    """"42" and the gas pump, the bolt with no fuel used, or "" when it is not known."""
    if not self._points or not 0.0 <= now_s - self._points[-1][0] <= GAP_S or not speed >= MOVING:
      self._shown, self._shown_s = "", -math.inf
      return ""
    (t0, c0, m0), (t1, c1, m1) = self._points[0], self._points[-1]
    if t1 - t0 >= ENOUGH_S and not 0.0 <= now_s - self._shown_s < SHOW_EVERY_S:
      used = c1 - c0
      self._shown = ELECTRIC if used == 0 else f"{min(MOST, max(1, round((m1 - m0) / MILE * GALLON_COUNTS / used)))}{MPG}"
      self._shown_s = now_s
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
