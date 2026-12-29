"""Engine readout for the Android Auto and onroad screen: engine speed, instantaneous mpg, the lockup clutch and the engine/battery power split. Display only."""
import math

from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.presentation import FontRole, Profile
from openpilot.starpilot.ui.onroad_customization import ENGINE_WIDGET, placement, rgba, widget_size
from openpilot.starpilot.ui.onroad_widget_style import draw_widget_frame

LOCK_TEXT = {"locked": "LOCKED", "off": "ENGINE OFF"}  # lockup_state(); kickdown shows nothing, unknown shows a dash
GEAR = "\u2699"  # locked (clutch closed, direct drive) is drawn as this cog instead of the word
LOCK_COLOR = {"locked": (159, 240, 196, 255), "off": (127, 216, 255, 255)}  # green, blue
DASH_COLOR = (154, 163, 181, 255)
EV_COLOR = (127, 216, 255, 255)
POWER_FULL_KW = 60.0           # a full bar; the most seen at the wheels was 61 kW
ENGINE_COLOR = (255, 180, 94, 255)  # #ffb45e
ASSIST_COLOR = (127, 216, 255, 255)  # #7fd8ff: the motor drives the wheels
CHARGE_COLOR = (159, 240, 196, 255)  # #9ff0c4: the motor charges the battery or regens
TRACK_COLOR = (255, 255, 255, 26)


def rpm_text(rpm: float | None) -> str:
  if rpm is None or not math.isfinite(rpm):
    return "\u2014 rpm"
  return f"{min(int(round(rpm / 10.0)) * 10, 9990)} rpm"


def mpg_text(mpg: str) -> str:
  if not mpg:
    return "\u2014 mpg"
  return "EV" if mpg == "\u26a1" else f"{mpg} mpg"


def engine_parts(state) -> tuple[str, str, str]:
  """Engine speed, the instantaneous mpg and the lockup state: "" for kickdown, a dash when unknown."""
  lock = "" if state.engine_lock == "kickdown" else LOCK_TEXT.get(state.engine_lock, "\u2014")
  return rpm_text(state.engine_rpm), mpg_text(state.engine_mpg), lock


def engine_lines(state) -> tuple[str, str]:
  """Engine speed, then the instantaneous mpg and the lockup state; locked is the gear icon alone, kickdown shows nothing."""
  first, mpg, lock = engine_parts(state)
  lock = GEAR if state.engine_lock == "locked" else lock
  return first, f"{mpg}  {lock}" if lock else mpg


def draw_gear(cx: float, cy: float, radius: float, color: rl.Color) -> None:
  """A cog for the locked (clutch closed) state."""
  body = radius * 0.66
  rl.draw_ring(rl.Vector2(cx, cy), radius * 0.34, body, 0.0, 360.0, 32, color)
  for i in range(8):
    angle = i * math.pi / 4
    ca, sa = math.cos(angle), math.sin(angle)
    rl.draw_line_ex(rl.Vector2(cx + ca * body * 0.9, cy + sa * body * 0.9),
                    rl.Vector2(cx + ca * radius, cy + sa * radius), max(2.0, radius * 0.36), color)


def draw_power_bars(left: float, y: float, width: float, height: float, large: bool,
                    engine_kw: float | None, electric_kw: float | None) -> None:
  """Two thin bars along the bottom: the engine (grows right from the left) above the battery (grows right when assisting, left when charging or regening)."""
  bar_h = 5 if large else 3
  gap = 3 if large else 2
  bottom = 7 if large else 3
  left_i, w_i = int(round(left)), int(round(width))
  mid_i = left_i + w_i // 2
  battery_y = int(round(y + height - bottom - bar_h))
  engine_y = battery_y - gap - bar_h
  rl.draw_rectangle(left_i, engine_y, w_i, bar_h, rl.Color(*TRACK_COLOR))
  rl.draw_rectangle(left_i, battery_y, w_i, bar_h, rl.Color(*TRACK_COLOR))
  if engine_kw is not None and math.isfinite(engine_kw):
    fill = int(round(w_i * max(0.0, min(engine_kw, POWER_FULL_KW)) / POWER_FULL_KW))
    if fill > 0:
      rl.draw_rectangle(left_i, engine_y, fill, bar_h, rl.Color(*ENGINE_COLOR))
  if electric_kw is not None and math.isfinite(electric_kw):
    span = (left_i + w_i - mid_i) if electric_kw >= 0.0 else (mid_i - left_i)
    half = int(round(span * min(1.0, abs(electric_kw) / POWER_FULL_KW)))
    if half > 0:
      if electric_kw >= 0.0:
        rl.draw_rectangle(mid_i, battery_y, half, bar_h, rl.Color(*ASSIST_COLOR))
      else:
        rl.draw_rectangle(mid_i - half, battery_y, half, bar_h, rl.Color(*CHARGE_COLOR))
  rl.draw_rectangle(mid_i, battery_y, 1, bar_h, rl.Color(255, 255, 255, 110))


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
  first, mpg, lock = engine_parts(state)
  fonts.draw(first, FontRole.SEMI_BOLD, size, x + pad, y + pad, color)
  small = size * 0.8
  px = small * profile.font_scale  # drawn text height, px
  line_y = y + height / 2 + (2 if large else 1) - (4 if large else 2)  # nudged up to clear the power bars
  mpg_color = rl.Color(*EV_COLOR) if mpg == "EV" else rl.Color(*DASH_COLOR) if mpg.startswith("\u2014") else color
  fonts.draw(mpg, FontRole.SEMI_BOLD, small, x + pad, line_y, mpg_color)
  after = x + pad + fonts.measure(mpg + "  ", FontRole.SEMI_BOLD, small).width
  if state.engine_lock == "locked":
    draw_gear(after + px * 0.36, line_y + px * 0.52, px * 0.34, rl.Color(*LOCK_COLOR["locked"]))
  elif lock:
    lock_color = LOCK_COLOR.get(state.engine_lock, DASH_COLOR) if lock != "\u2014" else DASH_COLOR
    fonts.draw(lock, FontRole.SEMI_BOLD, small, after, line_y, rl.Color(*lock_color))
  draw_power_bars(x + pad, y, width - 2 * pad, height, large,
                  getattr(state, "engine_power_kw", None), getattr(state, "electric_power_kw", None))
