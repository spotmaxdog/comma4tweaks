"""Compact onroad acceleration bar: throttle fills up from mid-screen, braking fills down."""
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.system.ui.lib.application import gui_app
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadState

FRAME_RIGHT = 476  # the video frame's right edge; the rail starts here
BAR_WIDTH = 10
BAR_GAP = 2  # px between the bar and the border stroke
FRAME_HEIGHT = 240
MIDDLE = FRAME_HEIGHT / 2
MAX_ACCEL = 2.5  # m/s^2 that reaches the top/bottom of the frame
GLIDE_HALF_HEIGHT = 2.0

THROTTLE_COLOR = (0, 220, 90, 235)
BRAKE_COLOR = (255, 45, 45, 235)
GLIDE_COLOR = (80, 200, 255, 235)
TRACK_COLOR = (0, 0, 0, 140)
TICK_COLOR = (255, 255, 255, 190)


def bar_geometry(accel: float, glide: bool = False) -> tuple[float, float]:
  """(y_top, y_bottom) of the filled bar; positive accel fills upward from the middle."""
  fraction = max(-1.0, min(1.0, accel / MAX_ACCEL))
  extent = MIDDLE * fraction
  top, bottom = (MIDDLE - extent, MIDDLE) if extent >= 0 else (MIDDLE, MIDDLE - extent)
  if glide:  # zero torque: the fixed slot at the middle, whatever the small command was
    top, bottom = MIDDLE - GLIDE_HALF_HEIGHT, MIDDLE + GLIDE_HALF_HEIGHT
  return top, bottom


def bar_color(accel: float, glide: bool = False) -> tuple[int, int, int, int]:
  if glide:
    return GLIDE_COLOR
  return BRAKE_COLOR if accel < 0 else THROTTLE_COLOR


class AccelBarWidget:
  def __init__(self):
    self._filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._drive_frame = None

  def render(self, frame, state: OnroadState, border: float = 6.0) -> None:
    """border: the video border's stroke width in px; the bar sits just inside it, left of the rail."""
    from openpilot.starpilot.ui.raylib import rl
    drive_frame = getattr(state, 'torque_drive_frame', None)
    if drive_frame != self._drive_frame:
      self._filter.x = self._alpha.x = 0.0
      self._drive_frame = drive_frame
    if (not state.appearance.show_accel_bar or not state.accel_source_available or state.accel_command is None or
        state.alert.size == AlertSize.FULL):
      self._filter.x = self._alpha.x = 0.0
      return
    accel = self._filter.update(max(-MAX_ACCEL, min(MAX_ACCEL, state.accel_command)))
    alpha = self._alpha.update(1.0)
    top, bottom = bar_geometry(accel, state.accel_glide)
    x, y = int(frame.x + FRAME_RIGHT - border - BAR_GAP - BAR_WIDTH), int(frame.y)
    rl.draw_rectangle(x, y, BAR_WIDTH, FRAME_HEIGHT, rl.Color(*TRACK_COLOR[:3], int(TRACK_COLOR[3] * alpha)))
    r, g, b, a = bar_color(accel, state.accel_glide)
    rl.draw_rectangle(x, y + int(top), BAR_WIDTH, max(1, int(round(bottom - top))), rl.Color(r, g, b, int(a * alpha)))
    tick = rl.Color(*TICK_COLOR[:3], int(TICK_COLOR[3] * alpha))
    rl.draw_rectangle(x - 2, y + int(MIDDLE) - 1, BAR_WIDTH + 4, 2, tick)
