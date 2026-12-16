"""Count-up clock for a stop at a traffic light or stop sign. Display only; never feeds control."""

from dataclasses import dataclass


SECOND_NS = 1_000_000_000
WHITE = (255, 255, 255)
AMBER = (255, 176, 32)
RED = (232, 56, 56)
AMBER_AFTER_S = 30
RED_AFTER_S = 90
DRIVE_GEARS = frozenset(('drive', 'sport', 'low', 'brake', 'eco', 'manumatic'))


def pill_size(profile: str) -> tuple[int, int]:
  return (180, 66) if profile == "large" else (120, 44)


def pill_position(profile: str) -> tuple[int, int]:
  """Top-left corner. Large is centred in a 2160 px wide canvas, clear of the stopped timer box at y 520."""
  return (990, 440) if profile == "large" else (18, 190)


@dataclass
class LightStopTimer:
  drive_key: tuple[int, int] | None = None
  standstill_started_ns: int | None = None
  latched: bool = False
  last_ns: int | None = None

  def reset(self) -> None:
    self.drive_key = None
    self.standstill_started_ns = None
    self.latched = False
    self.last_ns = None

  def step(self, now_ns: int, drive_key: tuple[int, int] | None, car_fresh: bool, standstill: bool,
           reverse: bool, qualifies: bool, enabled: bool) -> int | None:
    if drive_key is None or (self.last_ns is not None and now_ns < self.last_ns):
      self.reset()
      if drive_key is None:
        return None
    self.last_ns = now_ns
    if drive_key != self.drive_key:
      self.drive_key = drive_key
      self.standstill_started_ns = None
      self.latched = False
    if not enabled or not car_fresh or not standstill or reverse:
      self.standstill_started_ns = None
      self.latched = False
      return None
    if self.standstill_started_ns is None:
      self.standstill_started_ns = now_ns
    if qualifies:
      self.latched = True
    if not self.latched:
      return None
    seconds = (now_ns - self.standstill_started_ns) // SECOND_NS
    return seconds if seconds > 0 else None


def format_clock(seconds: int) -> str:
  minutes, remainder = divmod(max(0, int(seconds)), 60)
  return f"{minutes}:{remainder:02d}"


def clock_color(seconds: int) -> tuple[int, int, int]:
  if seconds < AMBER_AFTER_S:
    return WHITE
  return AMBER if seconds <= RED_AFTER_S else RED
