"""The Accord's standstill flicker does not restart the stop clocks or cut a departure notice short."""
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.drive_state.standstill import looks_stopped
from openpilot.starpilot.ui.onroad_light_stop_timer import LightStopTimer


@pytest.mark.parametrize('standstill,speed,stopped', [(True, 0., True), (False, .003, True), (False, -.085, True), (False, .2, False), (False, 5., False)])
def test_looks_stopped(standstill, speed, stopped):
  assert looks_stopped(NS(standstill=standstill, vEgo=speed)) is stopped


def test_a_source_without_a_speed_goes_by_standstill():
  assert looks_stopped(NS(standstill=True)) and not looks_stopped(NS(standstill=False))


def test_the_clock_runs_through_the_flicker():
  timer = LightStopTimer()
  for frame in range(400):
    cs = NS(standstill=frame % 10 != 0, vEgo=0. if frame % 10 else .003)
    shown = timer.step(1_000_000_000 + frame * 50_000_000, (1, 1), True, looks_stopped(cs), False, True, True)
  assert shown == 19
