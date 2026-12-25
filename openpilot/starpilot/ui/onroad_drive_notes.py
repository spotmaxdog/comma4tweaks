"""Seconds behind the car ahead, and why the car is slowing. Display only: nothing reads either to drive.

GapMeter is adapted from gap_meter.py in tjinp20/sunnypilot (branch c4-screens):
  Copyright (c) 2021-, sunnypilot, and a number of other contributors. MIT License:
  Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files
  (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge,
  publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do
  so, subject to the following conditions: The above copyright notice and this permission notice shall be included in all copies or
  substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
  BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
  OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
"""
import math

MPH = 0.44704
CLOSE_S, VERY_CLOSE_S, COMFORTABLE_S = 1.8, 1.0, 2.0  # shown under the first, until over the last
FAST_ENOUGH, TOO_SLOW = 20 * MPH, 15 * MPH  # in slow traffic seconds say nothing
LOST_S = 0.5         # a car can drop out for a moment
READ_S = 1.5         # the number stays at least this long
SMOOTHING_S = 0.2
OTHER_CAR_M, OTHER_CAR_S = 3.0, 0.45  # a jump like this, sideways or in the gap, is another car

SLOWING = -0.3       # m/s^2 the planner asks for: less is easing off, not slowing
REASON_AFTER_S = 0.4
REASON_AT_LEAST_S = 2.0
CAR_AHEAD, STOP, CURVE, LIMIT, SET_SPEED, OTHER = "Car ahead", "Stop ahead", "Curve", "Speed limit", "Set speed", "Slowing"
MAX_STEP_S = 1.0     # frames further apart than this start over


class GapMeter:
  def __init__(self):
    self.clear()

  def clear(self) -> None:
    self.gap: float | None = None
    self.side = self.shown = 0.0
    self._last_s: float | None = None
    self._seen_s = -math.inf
    self._close_since: float | None = None
    self._moving = False

  def update(self, now_s: float, lead: tuple[float, float] | None, speed: float | None) -> float | None:
    """The gap to show in seconds, or None. lead: metres ahead of the bumper, metres to the side."""
    step = 0.0 if self._last_s is None else now_s - self._last_s
    if not 0.0 <= step <= MAX_STEP_S:
      self.clear()
      step = 0.0
    self._last_s = now_s
    self._moving = speed is not None and speed > (TOO_SLOW if self._moving else FAST_ENOUGH)
    if lead is not None and speed is not None and self._moving and all(map(math.isfinite, lead)) and lead[0] > 0.0:
      ahead, side = lead
      gap = ahead / speed
      if self.gap is None or abs(side - self.side) > OTHER_CAR_M or abs(gap - self.gap) > OTHER_CAR_S:
        self.gap, self.side = gap, side
      else:
        part = step / (SMOOTHING_S + step)
        self.gap += part * (gap - self.gap)
        self.side += part * (side - self.side)
      self._seen_s = now_s
    if not self._moving or now_s - self._seen_s > LOST_S:
      self.gap = self._close_since = None
      return None
    if self.gap is None:
      return None
    if self._close_since is None:
      if self.gap >= CLOSE_S:
        return None
      self._close_since, self.shown = now_s, round(self.gap, 1)
    elif self.gap > COMFORTABLE_S and now_s - self._close_since > READ_S:
      self._close_since = None
      return None
    if abs(self.gap - self.shown) > 0.08:  # does not flip between two tenths
      self.shown = round(self.gap, 1)
    return self.shown


def slow_reason(target: float | None, should_stop: bool, source: str, force_stop: bool, curve: bool, speed: float | None,
                set_speed: float | None, limit: float | None) -> str | None:
  """What the planner is slowing for in this frame, from the candidate that won. Speeds in m/s; limit: the held speed limit cap."""
  if target is None or not math.isfinite(target) or not (target < SLOWING or should_stop):
    return None
  if source.startswith("lead"):
    return CAR_AHEAD
  if should_stop or force_stop:
    return STOP
  if source != "cruise":
    return OTHER
  if curve:
    return CURVE
  if limit is not None and (set_speed is None or limit < set_speed - 0.25):
    return LIMIT
  return SET_SPEED if speed is not None and set_speed is not None and speed > set_speed else OTHER


class SlowNote:
  """Holds a reason long enough to read; one planner frame of another reason does not show."""
  def __init__(self):
    self.clear()

  def clear(self) -> None:
    self.note: str | None = None
    self._shown_s = self._last_reason_s = 0.0
    self._wanted: str | None = None
    self._wanted_since = 0.0
    self._last_s: float | None = None

  def update(self, now_s: float, active: bool, reason: str | None) -> str | None:
    """active: openpilot has the speed. Without that the note goes at once."""
    if not active or self._last_s is not None and not 0.0 <= now_s - self._last_s <= MAX_STEP_S:
      self.clear()
    self._last_s = now_s
    if not active:
      return None
    if reason != self._wanted:
      self._wanted, self._wanted_since = reason, now_s
    if reason is not None and reason == self.note:
      self._last_reason_s = now_s
    readable = self.note is None or now_s - self._shown_s >= REASON_AT_LEAST_S
    if reason is not None and reason != self.note and readable and now_s - self._wanted_since >= REASON_AFTER_S:
      self.note, self._shown_s, self._last_reason_s = reason, now_s, now_s
    elif self.note is not None and readable and now_s - self._last_reason_s >= REASON_AFTER_S and reason is None:
      self.note = None
    return self.note


def gap_text(gap_s: float) -> str:
  return f"{gap_s:.1f} s"


def gap_color(gap_s: float) -> tuple[int, int, int]:
  return (255, 90, 80) if gap_s < VERY_CLOSE_S else (255, 190, 60)


def below_speed(speed: tuple[float, float, float, float] | None, viewport_width: float) -> float:
  """The car screen's y: its speed usually stands where the comma has room, so the box goes under it. speed: x, y, width, height."""
  x, y, width, height = notes_box("large", viewport_width)
  if speed is None or speed[0] >= x + width or speed[0] + speed[2] <= x or not speed[1] < y + height or speed[1] + speed[3] <= y:
    return y
  return min(speed[1] + speed[3] + 8, 440 - 8 - height)  # above the stoplight timer


def notes_box(profile: str, viewport_width: float = 2160.0) -> tuple[float, float, float, float]:
  """The most room (x, y, width, height): the free space at the top, between the speed on the left and the sign or wheel on the right.
  Large puts both on one line, compact stacks them."""
  if profile == "large":
    return (viewport_width - 460) / 2, 85, 460, 76
  return 156, 6, 152, 60
