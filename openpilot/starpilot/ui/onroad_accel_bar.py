"""Onroad acceleration bar: throttle fills up from mid-screen, braking fills down (compact and large profiles)."""
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.system.ui.lib.application import gui_app
from openpilot.starpilot.ui.onroad_accel_layout import (BAR_GAP, BAR_WIDTH, BRAKE_COLOR, FRAME_HEIGHT, FRAME_RIGHT, GLIDE_COLOR,  # noqa: F401
                                                        GLIDE_HALF_HEIGHT, MAX_ACCEL, MIDDLE, THROTTLE_COLOR, TICK_COLOR, TRACK_COLOR,  # noqa: F401
                                                        BarFrame, bar_color, bar_geometry, compact_frame, large_frame)  # noqa: F401
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadState


class AccelBarWidget:
  def __init__(self):
    self._filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._drive_frame = None

  def render(self, frame, state: OnroadState, border: float = 6.0, *, bar: BarFrame | None = None) -> None:
    """Compact: border is the video border's stroke width; the bar sits just inside it, left of the rail.
    Large: pass the bar frame (see large_frame)."""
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
    if bar is None:
      bar = compact_frame(frame.x, frame.y, border)
    top, bottom = bar_geometry(accel, state.accel_glide, bar.height, bar.scale)
    x, y, width = int(bar.x), int(bar.y), int(bar.width)
    rl.draw_rectangle(x, y, width, int(bar.height), rl.Color(*TRACK_COLOR[:3], int(TRACK_COLOR[3] * alpha)))
    r, g, b, a = bar_color(accel, state.accel_glide)
    rl.draw_rectangle(x, y + int(top), width, max(1, int(round(bottom - top))), rl.Color(r, g, b, int(a * alpha)))
    tick = rl.Color(*TICK_COLOR[:3], int(TICK_COLOR[3] * alpha))
    overhang, weight = int(2 * bar.scale), int(2 * bar.scale)
    rl.draw_rectangle(x - overhang, y + int(bar.middle) - weight // 2, width + 2 * overhang, weight, tick)
