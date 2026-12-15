"""Lighter bottom-only fade used instead of onroad_fade.png when bright video is on."""

import time

from openpilot.starpilot.ui.raylib import rl

REFERENCE_HEIGHT = 240.0
# (row at REFERENCE_HEIGHT, opacity) ramp of the stock fade's bottom; transparent above the first row.
FADE_RAMP = ((150.0, 0.0), (160.0, 0.12), (180.0, 0.33), (200.0, 0.59), (220.0, 0.84), (240.0, 0.84))
FADE_START = FADE_RAMP[0][0] / REFERENCE_HEIGHT


def fade_alpha_at(fraction: float) -> float:
  """Opacity (0..1) of the fade at a vertical fraction (0 top, 1 bottom) of the frame."""
  y = min(max(fraction, 0.0), 1.0) * REFERENCE_HEIGHT
  if y <= FADE_RAMP[0][0]:
    return 0.0
  for (y0, a0), (y1, a1) in zip(FADE_RAMP, FADE_RAMP[1:]):
    if y <= y1:
      return a0 + (a1 - a0) * (y - y0) / (y1 - y0)
  return FADE_RAMP[-1][1]


def draw_bright_fade(frame: rl.Rectangle) -> None:
  # The gradient is linear, so draw one segment per ramp knee to follow the stock curve.
  scale = frame.height / REFERENCE_HEIGHT
  for (y0, a0), (y1, a1) in zip(FADE_RAMP, FADE_RAMP[1:]):
    if y1 <= y0 or (a0 == 0.0 and a1 == 0.0):
      continue
    rl.draw_rectangle_gradient_v(int(frame.x), int(frame.y + y0 * scale), int(frame.width), max(1, round((y1 - y0) * scale)),
                                 rl.Color(0, 0, 0, round(a0 * 255)), rl.Color(0, 0, 0, round(a1 * 255)))


_ENABLED = [float("-inf"), True]  # [last read time, value]


def bright_video_enabled(params, now: float | None = None) -> bool:
  """The BrightVideo setting, re-read at most once a second (the camera draws every frame). Missing or unreadable means on."""
  now = time.monotonic() if now is None else now
  if now - _ENABLED[0] >= 1.0:
    from openpilot.starpilot.ui.appearance_preferences import read_visibility
    try:
      _ENABLED[1] = read_visibility(params, "BrightVideo").value is not False
    except (AttributeError, OSError, TypeError, ValueError):
      _ENABLED[1] = True
    _ENABLED[0] = now
  return _ENABLED[1]
