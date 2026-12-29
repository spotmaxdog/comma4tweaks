"""Engine and battery power, split from the car's own signals. Display only.

Two broadcast frames on bus 1 carry what the split needs:
  T130 (0x130, bytes 0-1, big-endian, signed, Nm): torque at the front axle. Wheel power = torque x 3.00 N/Nm x speed.
  0x324 (bytes 2-3, big-endian, 10 Hz): the trip fuel counter (0.1 mL a count; it stands still on the battery).
Engine power = fuel rate x 0.36 L/h per count/s x 2.9 kW per L/h; battery power = wheel - engine, so it is positive when the
motor assists and negative when it charges the battery or the car regens. Checked against the owner's route 51 (2026-12-28):
peaks of +61 kW and -53 kW at the wheels, an EV launch with the engine at 0, and a locked cruise with the engine charging.
"""
from __future__ import annotations

from collections import deque
import math

TORQUE_ADDRESS, FUEL_ADDRESS, BUS = 0x130, 804, 1
DRIVE_FORCE_N_PER_NM = 3.0    # T130 Nm -> force at the road, N (wheel radius 0.333 m)
ENGINE_KW_PER_LPH = 2.9       # 34.2 MJ/L at about 31 % efficiency
LPH_PER_COUNT_S = 0.36        # 0.1 mL a count, in litres per hour per count per second
ENGINE_WINDOW_S = 1.0         # the fuel rate is taken over about this long
RATE_GAP_S = 2.5              # no counter for this long: the old window says nothing about the rate now
MAX_PER_S = 150               # counts; the most seen was 6 in 0.1 s
TORQUE_STALE_S = 0.6
TORQUE_TAU_S = 0.2            # wheel power smoothing
SCAN_EVERY_S = 0.1
SCAN = 12                     # messages of 10 ms: covers the gap between two looks


class PowerReader:
  """The newest axle torque and fuel counter off the CAN socket. Ten times a second it looks through the last 0.12 s; the rest is thrown away unread."""
  def __init__(self, receive=None):
    self._receive = receive
    self._next_s = -math.inf

  def __call__(self, now_s: float) -> tuple[tuple[float, float] | None, tuple[float, int] | None]:
    """((time s, Nm) or None, (time s, counter) or None); (None, None) between looks."""
    if self._receive is None:
      from openpilot.cereal import messaging
      sock = messaging.sub_sock('can')
      self._receive = lambda: [messaging.log_from_bytes(raw) for raw in messaging.drain_sock_raw(sock)[-SCAN:]]
    if 0.0 <= self._next_s - now_s <= SCAN_EVERY_S:
      return None, None
    self._next_s = now_s + SCAN_EVERY_S
    torque = fuel = None
    for event in reversed(self._receive()):
      at_s = event.logMonoTime / 1e9
      for frame in reversed(event.can):  # newest first
        if frame.src != BUS:
          continue
        if torque is None and frame.address == TORQUE_ADDRESS and len(frame.dat) >= 2:
          torque = (at_s, int.from_bytes(frame.dat[0:2], 'big', signed=True))
        elif fuel is None and frame.address == FUEL_ADDRESS and len(frame.dat) >= 4:
          fuel = (at_s, frame.dat[2] << 8 | frame.dat[3])
      if torque is not None and fuel is not None:
        break
    return torque, fuel


class PowerSplit:
  """Smoothed engine and battery power from the torque and fuel readings. Battery is positive assisting, negative charging or regen."""
  def __init__(self):
    self._torque: tuple[float, float] | None = None
    self._fuel: deque[tuple[float, int]] = deque()
    self._engine_kw: float | None = None
    self._engine_at = -math.inf
    self._wheel_kw: float | None = None
    self._wheel_at = -math.inf

  def add(self, torque: tuple[float, float] | None = None, fuel: tuple[float, int] | None = None) -> None:
    """New readings: (time s, axle Nm) and (time s, fuel counter); either may be None."""
    if torque is not None:
      self._torque = torque
    if fuel is None:
      return
    at_s, raw = fuel
    if self._fuel:
      last_s, last_raw = self._fuel[-1]
      if at_s <= last_s or at_s - last_s > RATE_GAP_S or (raw - last_raw) % 65536 > MAX_PER_S * (at_s - last_s):
        self._fuel.clear()  # a gap or a jump: nothing older says anything about the rate now
        self._engine_kw, self._engine_at = None, -math.inf
    self._fuel.append((at_s, raw))
    while at_s - self._fuel[0][0] > RATE_GAP_S:
      self._fuel.popleft()
    anchor = next((sample for sample in reversed(self._fuel) if at_s - sample[0] >= ENGINE_WINDOW_S), self._fuel[0])
    dt = at_s - anchor[0]
    counts = (raw - anchor[1]) % 65536
    if dt >= 0.4:
      if counts <= MAX_PER_S * dt:
        self._engine_kw = counts / dt * LPH_PER_COUNT_S * ENGINE_KW_PER_LPH
        self._engine_at = at_s
      else:
        self._engine_kw, self._engine_at = None, -math.inf

  def values(self, now_s: float, speed: float) -> tuple[float | None, float | None]:
    """(engine kW, battery kW); battery positive assisting, negative charging or regen; None when not known."""
    wheel = None
    if self._torque is not None and math.isfinite(speed) and 0.0 <= now_s - self._torque[0] <= TORQUE_STALE_S:
      target = self._torque[1] * DRIVE_FORCE_N_PER_NM * speed / 1000.0
      if self._wheel_kw is None or not 0.0 < now_s - self._wheel_at <= TORQUE_STALE_S:
        self._wheel_kw = target
      else:
        self._wheel_kw += (1.0 - math.exp(-(now_s - self._wheel_at) / TORQUE_TAU_S)) * (target - self._wheel_kw)
      self._wheel_at = now_s
      wheel = self._wheel_kw
    else:
      self._wheel_kw, self._wheel_at = None, -math.inf
    engine = self._engine_kw if self._engine_kw is not None and 0.0 <= now_s - self._engine_at <= RATE_GAP_S else None
    electric = None if wheel is None or engine is None else wheel - engine
    return engine, electric
