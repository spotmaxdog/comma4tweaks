"""The road's grade just ahead, for the cruise gas (bosch_dwl.CityHold and HighwayThrottle). Made by openpilot/starpilot/car/honda/hill_previewd.py from a
local ground map and handed over in a small shared-memory file: no map, no program, an old or a broken file all mean "unknown",
and then the gas is what it is without this. The car's own pitch knows the grade it is on better: the map only tells what changes."""
import math
import struct
import zlib

import numpy as np

PATH = "/dev/shm/honda_hill_preview"
STEP = 10.0            # m between the points
POINTS = 41            # 0 .. 400 m ahead of the fix: 10 s at 85 mph and the age of the fix
STALE_NS = 800_000_000
CHANGE_DOWN_MAX = 0.6  # m/s^2 (6 %)
CHANGE_UP_MAX = 0.35   # a false climb adds this much of a hill's gas at most: under 3 mph in the bench
_BODY = struct.Struct(f"<4sqi{POINTS}f")
_CRC = struct.Struct("<I")
SIZE = _BODY.size + _CRC.size
MAGIC = b"HIL2"


class HillPreview:
  """hill: the hill term (m/s^2, uphill positive) every STEP metres from where the car was at stamp_ns (monotonic)."""
  __slots__ = ("stamp_ns", "hill", "age_s", "known")

  def __init__(self, stamp_ns: int, hill, age_s: float = 0.0, known: int = POINTS):
    """known: how many points are the map's own; the last of them is repeated after that."""
    self.stamp_ns, self.hill, self.age_s, self.known = int(stamp_ns), tuple(float(h) for h in hill), age_s, int(known)

  def _at(self, distance: float) -> float:
    x = min(max(distance / STEP, 0.0), POINTS - 1.0)
    i = min(int(x), POINTS - 2)
    return self.hill[i] + (self.hill[i + 1] - self.hill[i]) * (x - i)

  def change(self, v_ego: float, ahead_s: float) -> float:
    """How much the hill term changes from here to ahead_s seconds on."""
    here = v_ego * self.age_s
    return float(np.clip(self._at(here + v_ego * ahead_s) - self._at(here), -CHANGE_DOWN_MAX, CHANGE_UP_MAX))


  def here(self, v_ego: float) -> float:
    return self._at(v_ego * self.age_s)

  def mean(self, v_ego: float, ahead_s: float, unknown: float) -> float:
    """The mean hill term over the next ahead_s seconds; unknown: the hill term taken where the map has no points of its own."""
    end, total = (self.known - 1) * STEP, 0.0
    for k in range(21):
      x = v_ego * (self.age_s + ahead_s * k / 20.0)
      total += self._at(x) if x <= end else unknown
    return total / 21.0


def encode(stamp_ns: int, hill, known: int = POINTS) -> bytes:
  body = _BODY.pack(MAGIC, int(stamp_ns), int(known), *hill)
  return body + _CRC.pack(zlib.crc32(body))


def decode(raw: bytes, now_ns: int) -> HillPreview | None:
  if len(raw) != SIZE or _CRC.unpack_from(raw, _BODY.size)[0] != zlib.crc32(raw[:_BODY.size]):
    return None
  magic, stamp, known, *hill = _BODY.unpack_from(raw)
  if magic != MAGIC or not 0 <= now_ns - stamp <= STALE_NS or not all(math.isfinite(h) and abs(h) < 3.0 for h in hill):
    return None
  return HillPreview(stamp, hill, (now_ns - stamp) * 1e-9, known)
