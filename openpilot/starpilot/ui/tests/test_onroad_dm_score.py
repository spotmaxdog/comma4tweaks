"""Driver attentiveness score: which percent is shown, how it is coloured, where it sits."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.ui.onroad_dm_score import (GREY, RED, WHITE, YELLOW, attention_score, score_color, score_origin,
                                                    score_text)


def monitor(vision=100, wheel=100):
  return NS(visionPolicyState=NS(awarenessPercent=vision), wheeltouchPolicyState=NS(awarenessPercent=wheel))


def test_score_comes_from_the_active_policy_only():
  m = monitor(vision=72, wheel=15)
  assert attention_score(m, True) == 72
  assert attention_score(m, False) == 15


@pytest.mark.parametrize('bad', [None, math.nan, math.inf, -1, 101, 'x'])
def test_unreadable_or_out_of_range_percent_is_none(bad):
  assert attention_score(monitor(vision=bad), True) is None
  assert attention_score(NS(), True) is None
  assert score_text(None) == '--' and score_color(None, True) == GREY


def test_text_is_the_plain_integer():
  assert score_text(87) == '87' and score_text(0) == '0' and score_text(100) == '100'


@pytest.mark.parametrize('score,vision,color', [
  (100, True, WHITE), (62, True, WHITE), (61, True, YELLOW), (39, True, YELLOW), (38, True, RED), (0, True, RED),
  (100, False, WHITE), (81, False, WHITE), (80, False, YELLOW), (41, False, YELLOW), (40, False, RED), (0, False, RED),
])
def test_colour_steps_follow_the_policys_alert_thresholds(score, vision, color):
  assert score_color(score, vision) == color


def test_score_is_centred_under_the_indicator():
  x, y = score_origin(NS(x=100., y=50., width=60., height=60.), text_width=20., text_height=20.)
  assert x == 120. and y == 112.


def test_every_raylib_call_in_the_monitor_layer_exists():
  # 2026-12-21: rl.measure_text is not in this raylib build, so the UI crashed on every onroad frame
  import inspect
  import re
  from openpilot.starpilot.ui import onroad_dm
  names = set(re.findall(r'\brl\.([A-Za-z_]\w*)', inspect.getsource(onroad_dm)))
  assert names and not [name for name in names if not hasattr(onroad_dm.rl, name)]


def _layer(profile='compact'):
  from openpilot.starpilot.ui.onroad_dm import DriverMonitorLayer
  from openpilot.starpilot.ui.presentation import Profile
  layer = object.__new__(DriverMonitorLayer)
  layer.profile, layer.score_failed = Profile(profile), False
  return layer


def _message(percent=72):
  from openpilot.cereal import log, messaging
  message = messaging.new_message('driverMonitoringState')
  message.driverMonitoringState.activePolicy = log.DriverMonitoringState.MonitoringPolicy.vision
  message.driverMonitoringState.visionPolicyState.awarenessPercent = percent
  return message.driverMonitoringState


@pytest.mark.parametrize('profile', ['compact', 'large'])
def test_score_is_drawn_from_a_real_message(profile):
  drawn = []
  fonts = NS(measure=lambda *_: NS(width=20., height=20.), draw=lambda text, *_: drawn.append(text))
  layer = _layer(profile)
  layer._draw_score(NS(appearance=NS()), _message(72), NS(x=22., y=16., width=60., height=60.), True, fonts)
  assert drawn == ['72', '72'] and not layer.score_failed


def test_a_drawing_error_turns_the_score_off_instead_of_crashing_the_ui():
  def broken(*_):
    raise AttributeError('no such call')
  layer = _layer()
  for _ in range(2):
    layer._draw_score(NS(appearance=NS()), _message(), NS(x=22., y=16., width=60., height=60.), True, NS(measure=broken, draw=broken))
  assert layer.score_failed
