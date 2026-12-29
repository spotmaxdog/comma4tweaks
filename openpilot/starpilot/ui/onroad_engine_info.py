"""Engine readout for the Android Auto and onroad screen: instantaneous mpg and the lockup clutch on top, then bars for engine speed and the engine/battery power split. Display only."""
import math

from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.presentation import FontRole, Profile
from openpilot.starpilot.ui.onroad_customization import ENGINE_WIDGET, placement, rgba, widget_size
from openpilot.starpilot.ui.onroad_widget_style import draw_widget_frame

LOCK_TEXT = {"off": "ENGINE OFF"}  # lockup_state(); locked is the gear, kickdown shows nothing, unknown shows a dash
GEAR = "\u2699"  # locked (clutch closed, direct drive) is drawn as this cog instead of the word
LOCK_COLOR = {"locked": (159, 240, 196, 255), "off": (127, 216, 255, 255)}  # green, blue
DASH_COLOR = (154, 163, 181, 255)
EV_COLOR = (127, 216, 255, 255)
RPM_FULL = 6000.0              # a full engine speed bar
RPM_COLOR = (199, 174, 247, 255)  # #c7aef7, the mockup's rpm bar
POWER_FULL_KW = 60.0           # a full power bar; the most seen at the wheels was 61 kW
ENGINE_COLOR = (255, 180, 94, 255)  # #ffb45e
ASSIST_COLOR = (127, 216, 255, 255)  # #7fd8ff: the motor drives the wheels
CHARGE_COLOR = (159, 240, 196, 255)  # #9ff0c4: the motor charges the battery or regens
TRACK_COLOR = (255, 255, 255, 26)


def rpm_text(rpm: float | None) -> str:
  if rpm is None or not math.isfinite(rpm):
    return "\u2014 rpm"
  return f"{min(int(round(rpm / 10.0)) * 10, 9990)} rpm"


def kw_text(kw: float | None, signed: bool = False) -> str:
  if kw is None or not math.isfinite(kw):
    return "\u2014 kW"
  whole = int(round(kw))
  return "0 kW" if whole == 0 else f"{whole:+d} kW" if signed else f"{whole} kW"


def mpg_text(mpg: str) -> str:
  if not mpg:
    return "\u2014 mpg"
  return "EV" if mpg == "\u26a1" else f"{mpg} mpg"


def engine_parts(state) -> tuple[str, str]:
  """Instantaneous mpg and the lockup indicator: the gear token for locked, "" for kickdown, ENGINE OFF, or a dash when unknown."""
  if state.engine_lock == "locked":
    lock = GEAR
  elif state.engine_lock == "kickdown":
    lock = ""
  else:
    lock = LOCK_TEXT.get(state.engine_lock, "\u2014")
  return mpg_text(state.engine_mpg), lock


def engine_line(state) -> str:
  """The widget's text line: instantaneous mpg, then the lockup indicator (the gear when locked, nothing on kickdown)."""
  mpg, lock = engine_parts(state)
  return f"{mpg}  {lock}" if lock else mpg


def draw_gear(cx: float, cy: float, radius: float, color: rl.Color) -> None:
  """A cog for the locked (clutch closed) state."""
  body = radius * 0.66
  rl.draw_ring(rl.Vector2(cx, cy), radius * 0.34, body, 0.0, 360.0, 32, color)
  for i in range(8):
    angle = i * math.pi / 4
    ca, sa = math.cos(angle), math.sin(angle)
    rl.draw_line_ex(rl.Vector2(cx + ca * body * 0.9, cy + sa * body * 0.9),
                    rl.Vector2(cx + ca * radius, cy + sa * radius), max(2.0, radius * 0.36), color)


def draw_bars(fonts, left: float, y: float, width: float, height: float, large: bool, color: rl.Color,
              rpm: float | None, engine_kw: float | None, electric_kw: float | None) -> None:
  """Three bars along the bottom: engine speed (purple), the engine (orange, grows right from the left), and the battery (grows right when assisting, left when charging or regening). The large widget writes each value inside its bar, right-justified."""
  bar_h = 28 if large else 3
  gap = 8 if large else 2
  bottom = 12 if large else 3
  left_i, w_i = int(round(left)), int(round(width))
  mid_i = left_i + w_i // 2
  battery_y = int(round(y + height - bottom - bar_h))
  engine_y = battery_y - gap - bar_h
  rpm_y = engine_y - gap - bar_h
  for bar_y in (rpm_y, engine_y, battery_y):
    rl.draw_rectangle(left_i, bar_y, w_i, bar_h, rl.Color(*TRACK_COLOR))
  if rpm is not None and math.isfinite(rpm):
    fill = int(round(w_i * max(0.0, min(rpm, RPM_FULL)) / RPM_FULL))
    if fill > 0:
      rl.draw_rectangle(left_i, rpm_y, fill, bar_h, rl.Color(*RPM_COLOR))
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
  tick_w = 2 if large else 1
  rl.draw_rectangle(mid_i - tick_w // 2, battery_y, tick_w, bar_h, rl.Color(255, 255, 255, 110))
  if large:
    size = 14
    px = size * fonts.profile.font_scale
    inset = 8
    labels = ((rpm_y, rpm_text(rpm)), (engine_y, kw_text(engine_kw)), (battery_y, kw_text(electric_kw, signed=True)))
    for bar_y, text in labels:
      text_w = fonts.measure(text, FontRole.SEMI_BOLD, size).width
      tx = left_i + w_i - inset - text_w
      ty = bar_y + bar_h / 2 - px * 0.585  # centres the visible glyphs in the bar
      fonts.draw(text, FontRole.SEMI_BOLD, size, tx + 1, ty + 1, rl.Color(0, 0, 0, 170))
      fonts.draw(text, FontRole.SEMI_BOLD, size, tx, ty, color)


def render_engine_info(fonts, state, center_shift=0):
  profile = fonts.profile
  position = placement(state.customization, profile, ENGINE_WIDGET)
  width, height = widget_size(state.customization, profile, ENGINE_WIDGET)
  x, y = position["x"] + center_shift, position["y"]
  draw_widget_frame(rl.Rectangle(x, y, width, height), state.customization, profile, ENGINE_WIDGET)
  large = profile == Profile.LARGE
  size = 34 if large else 15
  lock_size = 26 if large else 11
  pad = height * 0.10 if large else 4
  color = rl.Color(*rgba(state.customization, "text", profile, ENGINE_WIDGET))
  mpg, lock = engine_parts(state)
  line_y = y + pad
  mpg_color = rl.Color(*EV_COLOR) if mpg == "EV" else rl.Color(*DASH_COLOR) if mpg.startswith("\u2014") else color
  fonts.draw(mpg, FontRole.SEMI_BOLD, size, x + pad, line_y, mpg_color)
  after = x + pad + fonts.measure(mpg + "  ", FontRole.SEMI_BOLD, size).width
  px = size * profile.font_scale  # drawn text height, px
  if state.engine_lock == "locked":
    draw_gear(after + px * 0.36, line_y + px * 0.52, px * 0.34, rl.Color(*LOCK_COLOR["locked"]))
  elif lock:
    lock_color = LOCK_COLOR.get(state.engine_lock, DASH_COLOR) if lock != "\u2014" else DASH_COLOR
    lock_y = line_y + (size - lock_size) * profile.font_scale * 0.8  # shared baseline with the mpg text
    fonts.draw(lock, FontRole.SEMI_BOLD, lock_size, after, lock_y, rl.Color(*lock_color))
  draw_bars(fonts, x + pad, y, width - 2 * pad, height, large, color,
            getattr(state, "engine_rpm", None), getattr(state, "engine_power_kw", None), getattr(state, "electric_power_kw", None))
