"""Engine readout for the Android Auto and onroad screen: engine speed, instantaneous mpg and the lockup clutch. Display only."""
import math

from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.presentation import FontRole, Profile
from openpilot.starpilot.ui.onroad_customization import ENGINE_WIDGET, placement, rgba, widget_size
from openpilot.starpilot.ui.onroad_widget_style import draw_widget_frame

LOCK_TEXT = {"locked": "LOCKED", "kickdown": "KICKDOWN", "off": "ENGINE OFF"}  # lockup_state(); unknown shows a dash


def rpm_text(rpm: float | None) -> str:
  if rpm is None or not math.isfinite(rpm):
    return "\u2014 rpm"
  return f"{min(int(round(rpm / 10.0)) * 10, 9990)} rpm"


def mpg_text(mpg: str) -> str:
  if not mpg:
    return "\u2014 mpg"
  return "EV" if mpg == "\u26a1" else f"{mpg} mpg"


def engine_lines(state) -> tuple[str, str]:
  """Engine speed, then the instantaneous mpg and the lockup state."""
  return rpm_text(state.engine_rpm), f"{mpg_text(state.engine_mpg)}  {LOCK_TEXT.get(state.engine_lock, '\u2014')}"


def render_engine_info(fonts, state, center_shift=0):
  profile = fonts.profile
  position = placement(state.customization, profile, ENGINE_WIDGET)
  width, height = widget_size(state.customization, profile, ENGINE_WIDGET)
  x, y = position["x"] + center_shift, position["y"]
  draw_widget_frame(rl.Rectangle(x, y, width, height), state.customization, profile, ENGINE_WIDGET)
  large = profile == Profile.LARGE
  size = 40 if large else 15
  pad = height * 0.10 if large else 4
  color = rl.Color(*rgba(state.customization, "text", profile, ENGINE_WIDGET))
  first, second = engine_lines(state)
  fonts.draw(first, FontRole.SEMI_BOLD, size, x + pad, y + pad, color)
  fonts.draw(second, FontRole.SEMI_BOLD, size * 0.8, x + pad, y + height / 2 + (2 if large else 1), color)
