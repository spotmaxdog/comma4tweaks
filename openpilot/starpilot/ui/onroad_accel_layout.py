"""Pure geometry for the acceleration bar and the large confidence number (no raylib, testable anywhere)."""
from dataclasses import dataclass

FRAME_HEIGHT = 240  # the compact frame the bar's default numbers were drawn for
MIDDLE = FRAME_HEIGHT / 2
MAX_ACCEL = 2.5  # m/s^2 that reaches the top/bottom of the frame
GLIDE_HALF_HEIGHT = 2.0

BAR_WIDTH = 10
BAR_GAP = 2  # px between the bar and the border stroke
FRAME_RIGHT = 476  # the compact video frame's right edge; the rail starts here

THROTTLE_COLOR = (0, 220, 90, 235)
BRAKE_COLOR = (255, 45, 45, 235)
GLIDE_COLOR = (80, 200, 255, 235)
TRACK_COLOR = (0, 0, 0, 140)
TICK_COLOR = (255, 255, 255, 190)

# Large (Android Auto head unit) canvas: head-unit bezels hide the outer edge, so keep clear of it.
LARGE_SAFE_MARGIN = 40
LARGE_BAR_WIDTH = 40
LARGE_SCALE = 4.0  # glide slot and tick weight, 4x the compact 240 px frame
LARGE_NUMBER_SIZE = 120
LARGE_NUMBER_TOP = 75  # the steering wheel's row
LARGE_WHEEL_SIZE = 192
LARGE_WHEEL_MARGIN = 80  # the wheel's right edge sits this far from the canvas edge
LARGE_NUMBER_GAP = 40


@dataclass(frozen=True)
class BarFrame:
  x: float  # left edge of the bar track
  y: float  # top of the track
  width: float
  height: float
  scale: float = 1.0  # multiplies the glide half height and the tick overhang/weight

  @property
  def middle(self) -> float:
    return self.height / 2


def compact_frame(frame_x: float, frame_y: float, border: float) -> BarFrame:
  return BarFrame(frame_x + FRAME_RIGHT - border - BAR_GAP - BAR_WIDTH, frame_y, BAR_WIDTH, FRAME_HEIGHT)


def large_frame(width: float, height: float, border: float = 30.0) -> BarFrame:
  """Full-height bar down the right edge, at least LARGE_SAFE_MARGIN from the canvas edge and clear of the border stroke."""
  right = width - max(LARGE_SAFE_MARGIN, border + 10)
  top = max(LARGE_SAFE_MARGIN, border + 10)
  return BarFrame(right - LARGE_BAR_WIDTH, top, LARGE_BAR_WIDTH, height - 2 * top, LARGE_SCALE)


def bar_geometry(accel: float, glide: bool = False, height: float = FRAME_HEIGHT, scale: float = 1.0) -> tuple[float, float]:
  """(y_top, y_bottom) of the filled bar; positive accel fills upward from the middle."""
  middle = height / 2
  fraction = max(-1.0, min(1.0, accel / MAX_ACCEL))
  extent = middle * fraction
  top, bottom = (middle - extent, middle) if extent >= 0 else (middle, middle - extent)
  if glide:  # zero torque: the fixed slot at the middle, whatever the small command was
    half = GLIDE_HALF_HEIGHT * scale
    top, bottom = middle - half, middle + half
  return top, bottom


def bar_color(accel: float, glide: bool = False) -> tuple[int, int, int, int]:
  if glide:
    return GLIDE_COLOR
  return BRAKE_COLOR if accel < 0 else THROTTLE_COLOR


def large_number_right(width: float) -> float:
  """Right edge of the large confidence number: just left of the steering wheel, in the wheel's row."""
  return width - LARGE_WHEEL_MARGIN - LARGE_WHEEL_SIZE - LARGE_NUMBER_GAP
