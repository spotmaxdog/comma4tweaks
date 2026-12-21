"""Pure logic for the onroad acceleration state (validity, glide test, OnroadState validation)."""
import math

import pytest

from openpilot.starpilot.ui.onroad_state import OnroadState, SpeedLimitObservation, accel_source_ok, accel_value, honda_glide


def glide(**kw):
  args = dict(gate=True, long_active=True, brake_pressed=False, gas_pressed=False, raw_gas=20, accel_output=0.0)
  args.update(kw)
  return honda_glide(**args)


def test_accel_value_rejects_non_finite():
  assert accel_value(None) is None
  assert accel_value(math.nan) is None
  assert accel_value(math.inf) is None
  assert accel_value("x") is None
  assert accel_value(-1.5) == -1.5


def test_source_ok():
  assert accel_source_ok(0.3, True, True)
  assert not accel_source_ok(0.3, True, False)  # long control inactive: the 0 is not a command
  assert not accel_source_ok(0.3, False, True)
  assert not accel_source_ok(None, True, True)


def test_glide_true_cases():
  assert glide()
  assert glide(raw_gas=22.5)
  assert glide(raw_gas=17.5)
  assert glide(accel_output=-0.3)
  assert glide(accel_output=0.4)


@pytest.mark.parametrize('kw', [
  dict(gate=False), dict(long_active=False), dict(brake_pressed=True), dict(gas_pressed=True),
  dict(raw_gas=0), dict(raw_gas=35), dict(raw_gas=27), dict(raw_gas=25), dict(raw_gas=17), dict(raw_gas=30), dict(raw_gas=100), dict(raw_gas=None), dict(raw_gas=math.nan),
  dict(accel_output=-0.31), dict(accel_output=0.41), dict(accel_output=None), dict(accel_output=math.nan),
])
def test_glide_false_cases(kw):
  assert not glide(**kw)


def _state(**kw):
  base = dict(engaged=False, camera_available=False, speed_mps=None, cruise_kph=None, speed_limit=SpeedLimitObservation())
  base.update(kw)
  return OnroadState(**base)


def test_defaults_and_validation():
  state = _state()
  assert state.accel_command is None and state.accel_output is None
  assert not state.accel_glide and not state.accel_source_available
  _state(accel_command=0.5, accel_output=-1.0, accel_source_available=True)
  for bad in (math.nan, math.inf, -math.inf):
    with pytest.raises(ValueError):
      _state(accel_command=bad)
    with pytest.raises(ValueError):
      _state(accel_output=bad)


def test_accel_bar_stays_available_across_an_android_auto_frame_gap():
  """The AA frame samples carControl late (older than the strict 20 ms control window, inside the 200 ms display window).
  The bar must stay available: gating on the strict window made it vanish and fade back in (flicker)."""
  from types import SimpleNamespace as NS
  from openpilot.starpilot.ui.runtime_snapshot import RuntimeSnapshotAdapter
  from openpilot.starpilot.ui.shell import ShellMode
  from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, ui_fake
  ui = ui_fake()
  for age_ms, want in ((5, True), (60, True), (150, True), (400, False)):
    ui.sm.put('carControl', NS(latActive=True, longActive=True, actuators=NS(accel=0.4, torque=0.3), hudControl=NS(lanesVisible=True)),
              age_ns=age_ms * 1_000_000)
    state = RuntimeSnapshotAdapter(ui).build(ShellMode.ONROAD, now_ns=NOW).onroad
    assert state.accel_source_available is want, age_ms
    assert (state.accel_command is not None) is want, age_ms
