"""Driver monitoring runs one third as sensitive: every alert timeout is three times the stock one, the ladder is unchanged."""
import pytest

from openpilot.common.realtime import DT_DMON
from openpilot.selfdrive.monitoring.policy import DRIVER_MONITOR_SETTINGS, DriverMonitoring, monitoring_settings_for
from openpilot.starpilot.monitoring_sensitivity import TIMEOUT_ATTRS, TIMEOUT_SCALE, apply


class Params:
  def __init__(self, silent=None):
    self.silent = silent

  def get(self, key, return_default=False):
    return self.silent


def test_scale_is_three():
  assert TIMEOUT_SCALE == 3.0


def test_hook_in_policy_scales_stock_timeouts():
  stock = DRIVER_MONITOR_SETTINGS(night_star_timing=False)
  got = monitoring_settings_for(Params(False))
  for name in TIMEOUT_ATTRS:
    assert getattr(got, name) == pytest.approx(3.0 * getattr(stock, name)), name
  assert (got._VISION_POLICY_ALERT_1_TIMEOUT, got._VISION_POLICY_ALERT_2_TIMEOUT, got._VISION_POLICY_ALERT_3_TIMEOUT) == (15., 24., 39.)
  assert (got._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT, got._WHEELTOUCH_POLICY_ALERT_2_TIMEOUT,
          got._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT) == (15., 45., 75.)


def test_unset_or_unreadable_setting_is_scaled_too():
  assert monitoring_settings_for(Params(None))._VISION_POLICY_ALERT_3_TIMEOUT == 39.


def test_thresholds_and_lockout_are_stock():
  stock = DRIVER_MONITOR_SETTINGS(night_star_timing=False)
  got = monitoring_settings_for(Params(False))
  for name in ('_POSE_PITCH_THRESHOLD', '_POSE_YAW_THRESHOLD', '_BLINK_THRESHOLD', '_PHONE_THRESH', '_SLEEP_THRESH', '_FACE_THRESHOLD',
               '_MAX_ALERT_3', '_MAX_NO_RESPONSE', '_LOCKOUT_TIMES', '_NO_RESPONSE_TIMEOUT', '_ALERT_MIN_SPEED'):
    assert getattr(got, name) == getattr(stock, name), name


def test_alert_fractions_unchanged_and_awareness_decays_three_times_slower():
  stock = DriverMonitoring(settings=DRIVER_MONITOR_SETTINGS(night_star_timing=False))
  slow = DriverMonitoring(settings=monitoring_settings_for(Params(False)))
  assert slow.threshold_alert_1 == pytest.approx(stock.threshold_alert_1)
  assert slow.threshold_alert_2 == pytest.approx(stock.threshold_alert_2)
  assert slow.step_change == pytest.approx(stock.step_change / 3.0)
  assert slow.step_change == pytest.approx(DT_DMON / 39.0)


def test_testing_mode_is_left_alone():
  silent = DRIVER_MONITOR_SETTINGS(night_star_timing=True)
  before = [getattr(silent, name) for name in TIMEOUT_ATTRS]
  assert apply(silent) is silent
  assert [getattr(silent, name) for name in TIMEOUT_ATTRS] == before
  assert monitoring_settings_for(Params(True))._VISION_POLICY_ALERT_3_TIMEOUT == 86400.
