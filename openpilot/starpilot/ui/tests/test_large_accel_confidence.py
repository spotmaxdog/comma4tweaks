"""Large-profile acceleration bar and confidence number: draw hooks and visibility rules (needs raylib)."""
from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.starpilot.ui import onroad
from openpilot.starpilot.ui.onroad_accel_layout import LARGE_NUMBER_SIZE, large_frame, large_number_right
from openpilot.starpilot.ui.onroad_state import AlertSize


def view(show=True, tracker=(0.9, True, False, True), text_width=100, text_height=120):
  v = onroad.OnroadView.__new__(onroad.OnroadView)
  v.fonts = Mock()
  v.fonts.measure.return_value = SimpleNamespace(width=text_width, height=text_height)
  v.large_confidence = Mock()
  v.large_confidence.update.return_value = tracker
  v.accel_bar = Mock()
  return v


def state(show=True, size=AlertSize.NONE, camera_view=None, reverse=False):
  return SimpleNamespace(appearance=SimpleNamespace(show_confidence_number=show, camera_view=camera_view or onroad.CameraViewChoice.AUTO),
                         alert=SimpleNamespace(size=size), reverse_driver_camera=reverse)


def test_number_is_drawn_left_of_the_wheel_in_its_row():
  v = view()
  v._draw_large_confidence_number(state(), 2160)
  text, _role, size, x, y, _color = v.fonts.draw.call_args.args
  assert (text, size) == ('90', LARGE_NUMBER_SIZE)
  assert x + 100 == large_number_right(2160) == 1848
  assert y == 75 + 96 - 60


def test_number_hidden_by_toggle_full_alert_and_driver_camera():
  for st in (state(show=False), state(size=AlertSize.FULL), state(reverse=True),
             state(camera_view=onroad.CameraViewChoice.DRIVER)):
    v = view()
    v._draw_large_confidence_number(st, 2160)
    v.fonts.draw.assert_not_called()


def test_number_is_dashes_when_not_engaged():
  v = view(tracker=(-0.5, False, False, False))
  v._draw_large_confidence_number(state(), 2160)
  assert v.fonts.draw.call_args.args[0] == '--'


def test_bar_gets_the_large_frame_and_skips_the_driver_camera():
  v = view()
  v._draw_large_accel_bar(state(), 2160, 1080, 30)
  assert v.accel_bar.render.call_args.kwargs['bar'] == large_frame(2160, 1080, 30)
  v = view()
  v._draw_large_accel_bar(state(reverse=True), 2160, 1080, 30)
  v.accel_bar.render.assert_not_called()
