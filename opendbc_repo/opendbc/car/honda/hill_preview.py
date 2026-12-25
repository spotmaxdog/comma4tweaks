"""The road's grade just ahead, for the cruise gas (bosch_dwl.CityHold). Made by openpilot/starpilot/car/honda/hill_previewd.py from a
local ground map and handed over in a small shared-memory file: no map, no program, an old or a broken file all mean "unknown",
and then the gas is what it is without this. Only the CHANGE of the grade counts: the car's own pitch knows the grade it is on better."""
import math
import struct
import zlib

import numpy as np

PATH = "/dev/shm/honda_hill_preview"
STEP = 10.0            # m between the points
POINTS = 17            # 0 .. 160 m ahead of the fix
STALE_NS = 800_000_000
CHANGE_DOWN_MAX = 0.6  # m/s^2 (6 %)
CHANGE_UP_MAX = 0.35   # a false climb adds this much of a hill's gas at most: under 3 mph in the bench
_BODY = struct.Struct(f"<4sq{POINTS}f")
_CRC = struct.Struct("<I")
SIZE = _BODY.size + _CRC.size
MAGIC = b"HIL1"


class HillPreview:
  """hill: the hill term (m/s^2, uphill positive) every STEP metres from where the car was at stamp_ns (monotonic)."""
  __slots__ = ("stamp_ns", "hill", "age_s")

  def __init__(self, stamp_ns: int, hill, age_s: float = 0.0):
    self.stamp_ns, self.hill, self.age_s = int(stamp_ns), tuple(float(h) for h in hill), age_s

  def _at(self, distance: float) -> float:
    x = min(max(distance / STEP, 0.0), POINTS - 1.0)
    i = min(int(x), POINTS - 2)
    return self.hill[i] + (self.hill[i + 1] - self.hill[i]) * (x - i)

  def change(self, v_ego: float, ahead_s: float) -> float:
    """How much the hill term changes from here to ahead_s seconds on."""
    here = v_ego * self.age_s
    return float(np.clip(self._at(here + v_ego * ahead_s) - self._at(here), -CHANGE_DOWN_MAX, CHANGE_UP_MAX))


def encode(stamp_ns: int, hill) -> bytes:
  body = _BODY.pack(MAGIC, int(stamp_ns), *hill)
  return body + _CRC.pack(zlib.crc32(body))


def decode(raw: bytes, now_ns: int) -> HillPreview | None:
  if len(raw) != SIZE or _CRC.unpack_from(raw, _BODY.size)[0] != zlib.crc32(raw[:_BODY.size]):
    return None
  magic, stamp, *hill = _BODY.unpack_from(raw)
  if magic != MAGIC or not 0 <= now_ns - stamp <= STALE_NS or not all(math.isfinite(h) and abs(h) < 3.0 for h in hill):
    return None
  return HillPreview(stamp, hill, (now_ns - stamp) * 1e-9)
