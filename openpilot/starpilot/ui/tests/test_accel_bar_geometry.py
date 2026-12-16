from openpilot.starpilot.ui.onroad_accel_layout import (BRAKE_COLOR, GLIDE_COLOR, GLIDE_HALF_HEIGHT, MAX_ACCEL, MIDDLE, THROTTLE_COLOR,
                                                     bar_color, bar_geometry, compact_frame, large_frame, large_number_right)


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


def test_compact_frame_matches_the_original_numbers():
  frame = compact_frame(0, 0, 6.0)
  assert (frame.x, frame.y, frame.width, frame.height, frame.scale) == (476 - 6 - 2 - 10, 0, 10, 240, 1.0)
  assert frame.middle == MIDDLE


def test_scaled_geometry_keeps_the_proportions():
  frame = large_frame(2160, 1080)
  assert frame.height == 1000 and frame.middle == 500
  assert bar_geometry(0.0, height=frame.height) == (500, 500)
  assert bar_geometry(MAX_ACCEL, height=frame.height) == (0, 500)
  assert bar_geometry(-10, height=frame.height) == (500, 1000)
  assert bar_geometry(1.25, height=frame.height) == (250, 500)
  top, bottom = bar_geometry(0.7, True, frame.height, frame.scale)
  assert (top, bottom) == (500 - GLIDE_HALF_HEIGHT * 4, 500 + GLIDE_HALF_HEIGHT * 4)


def test_large_bar_stays_inside_the_safe_area_and_clear_of_the_wheel():
  for width in (1860, 2160, 2880):
    frame = large_frame(width, 1080)
    assert width - (frame.x + frame.width) >= 40 and frame.y >= 40 and frame.y + frame.height <= 1080 - 40
    assert frame.x + frame.width <= width - 40 and frame.x >= width - 80 - 1  # bar sits right of the wheel's right edge (width - 80)
  wide_border = large_frame(2160, 1080, border=60)
  assert 2160 - (wide_border.x + wide_border.width) >= 70 and wide_border.y >= 70


def test_large_number_sits_left_of_the_steering_wheel():
  # the wheel's default box is x width-272 .. width-80, y 75..267; the number right-aligns 40 px before it
  assert large_number_right(2160) == 2160 - 80 - 192 - 40 == 1848
  assert large_number_right(2160) < 2160 - 272
