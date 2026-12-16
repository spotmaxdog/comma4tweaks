"""Count-up clock for a stop at a traffic light or stop sign. Display only; never feeds control."""

from dataclasses import dataclass


SECOND_NS = 1_000_000_000
WHITE = (255, 255, 255)
AMBER = (255, 176, 32)
RED = (232, 56, 56)
AMBER_AFTER_S = 30
RED_AFTER_S = 90
QUALIFY_WINDOW_S = 4
STALE_GRACE_NS = SECOND_NS
DRIVE_GEARS = frozenset(('drive', 'sport', 'low', 'brake', 'eco', 'manumatic'))


def pill_size(profile: str) -> tuple[int, int]:
  return (180, 66) if profile == "large" else (120, 44)


def pill_position(profile: str, viewport_width: float = 2160.0) -> tuple[float, int]:
  """Top-left corner. Large is centred in the viewport, clear of the stopped timer box at y 520.
  Compact clears the default steering wheel (x 27-77, y 170-220), the accel bar and the rail."""
  if profile == "large":
    return ((viewport_width - pill_size(profile)[0]) / 2, 440)
  return (88, 190)


def light_stop_hard_ok(gear_drive: bool, longitudinal_active: bool, longitudinal_overridden: bool, alert_full: bool) -> bool:
  """Conditions that must hold for the whole stop; failing any of them ends the clock."""
  return bool(gear_drive and longitudinal_active and not longitudinal_overridden and not alert_full)


def light_stop_qualifies(onroad_like, gear_drive: bool, cem_stop: bool = False) -> bool:
  """Start-of-stop test on plain values. onroad_like needs visual_preview, longitudinal_active,
  longitudinal_overridden, force_stop, traffic_mode, lead_detected and alert_full. cem_stop is the real
  CEM stop reason, which the caller computes lazily only when the cheap checks pass."""
  if onroad_like.visual_preview is not None:
    return False
  if not light_stop_hard_ok(gear_drive, onroad_like.longitudinal_active, onroad_like.longitudinal_overridden,
                            onroad_like.alert_full):
    return False
  return bool((onroad_like.force_stop or cem_stop) and not onroad_like.traffic_mode and not onroad_like.lead_detected)


@dataclass
class LightStopTimer:
  drive_key: tuple[int, int] | None = None
  standstill_started_ns: int | None = None
  latched: bool = False
  last_ns: int | None = None
  stale_since_ns: int | None = None
  prior_qualified: bool = False  # qualified on the last moving frame: braking to a committed stop
  armed: bool = False

  def reset(self) -> None:
    self.drive_key = None
    self.standstill_started_ns = None
    self.latched = False
    self.last_ns = None
    self.stale_since_ns = None
    self.prior_qualified = False
    self.armed = False

  def _end_episode(self) -> None:
    self.standstill_started_ns = None
    self.latched = False
    self.armed = False

  def _seconds(self, now_ns: int) -> int | None:
    if not self.latched or self.standstill_started_ns is None:
      return None
    seconds = (now_ns - self.standstill_started_ns) // SECOND_NS
    return seconds if seconds > 0 else None

  def step(self, now_ns: int, drive_key: tuple[int, int] | None, car_fresh: bool, standstill: bool,
           reverse: bool, qualifies: bool, enabled: bool, hard_ok: bool = True) -> int | None:
    if drive_key is None or (self.last_ns is not None and now_ns < self.last_ns):
      self.reset()
      if drive_key is None:
        return None
    self.last_ns = now_ns
    if drive_key != self.drive_key:
      self.reset()
      self.drive_key = drive_key
      self.last_ns = now_ns
    if not car_fresh:
      if self.stale_since_ns is None:
        self.stale_since_ns = now_ns
      if now_ns - self.stale_since_ns >= STALE_GRACE_NS:
        self._end_episode()
        self.prior_qualified = False
        return None
      return self._seconds(now_ns)
    self.stale_since_ns = None
    if not enabled or reverse:
      self._end_episode()
      self.prior_qualified = False
      return None
    if not standstill:
      self._end_episode()
      self.prior_qualified = bool(qualifies and hard_ok)
      return None
    if self.standstill_started_ns is None:
      self.standstill_started_ns = now_ns
      self.armed = self.prior_qualified
    if not hard_ok:
      self.latched = False
      return None
    if not self.latched and (qualifies or self.armed) and now_ns - self.standstill_started_ns <= QUALIFY_WINDOW_S * SECOND_NS:
      self.latched = True
    return self._seconds(now_ns)


def format_clock(seconds: int) -> str:
  minutes, remainder = divmod(max(0, int(seconds)), 60)
  return f"{minutes}:{remainder:02d}"


def clock_color(seconds: int) -> tuple[int, int, int]:
  if seconds < AMBER_AFTER_S:
    return WHITE
  return AMBER if seconds <= RED_AFTER_S else RED
