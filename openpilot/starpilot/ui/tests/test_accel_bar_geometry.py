from openpilot.starpilot.ui.onroad_accel_bar import (BRAKE_COLOR, GLIDE_COLOR, GLIDE_HALF_HEIGHT, MAX_ACCEL, MIDDLE, THROTTLE_COLOR,
                                                     bar_color, bar_geometry)


def test_zero_is_middle():
  assert bar_geometry(0.0) == (MIDDLE, MIDDLE)


def test_direction():
  top, bottom = bar_geometry(1.25)
  assert bottom == MIDDLE and top == MIDDLE / 2
  top, bottom = bar_geometry(-1.25)
  assert top == MIDDLE and bottom == MIDDLE * 1.5


def test_symmetric_clipping():
  assert bar_geometry(MAX_ACCEL) == (0, MIDDLE)
  assert bar_geometry(10) == (0, MIDDLE)
  assert bar_geometry(-10) == (MIDDLE, 240)


def test_glide_marker_and_color():
  top, bottom = bar_geometry(0.0, True)
  assert (top, bottom) == (MIDDLE - GLIDE_HALF_HEIGHT, MIDDLE + GLIDE_HALF_HEIGHT)
  assert bar_geometry(-0.2, True) == (top, bottom) == bar_geometry(0.3, True)  # glide never shows the small command
  assert bar_color(0.0, True) == GLIDE_COLOR
  assert bar_color(0.5) == THROTTLE_COLOR and bar_color(-0.5) == BRAKE_COLOR


def test_confidence_number():
  from openpilot.starpilot.ui.onroad_compact_widgets import number_color, number_text
  assert number_text(0.876, True, False) == '88'
  assert number_text(1.2, True, False) == '100'
  assert number_text(-0.5, False, False) == '--'
  assert number_color(-0.5, False, False)[:3] == (110, 110, 110)
  assert number_color(1.0, True, False)[1] == 255 and number_color(1.0, True, False)[0] == 0
  assert number_color(0.0, True, False)[:2] == (255, 40)
  assert number_color(0.5, True, False)[:2] == (255, 255)
