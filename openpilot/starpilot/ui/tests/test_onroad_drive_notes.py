import math

import pytest

from openpilot.starpilot.ui.onroad_drive_notes import (CAR_AHEAD, CURVE, LIMIT, OTHER, SET_SPEED, STOP, GapMeter, SlowNote, below_speed,
                                                       gap_text, notes_box, slow_reason)

V = 30.0


def run(meter, t, seconds, gap, speed=V, side=0.0):
  out = None
  for _ in range(round(seconds * 20)):
    t += 0.05
    out = meter.update(t, None if gap is None else (gap * speed, side), speed)
  return t, out


def test_gap_shows_only_while_close_and_without_flicker():
  m = GapMeter()
  t, out = run(m, 0.0, 1.0, 1.9)
  assert out is None
  t, out = run(m, t, 2.0, 1.5)
  assert out == 1.5 and gap_text(out) == "1.5 s"
  t, out = run(m, t, 2.0, 1.9)  # between the two limits it stays
  assert out == pytest.approx(1.9)
  t, out = run(m, t, 1.0, 2.2)
  assert out is None


def test_gap_bridges_a_short_dropout_and_ignores_slow_traffic():
  m = GapMeter()
  t, _ = run(m, 0.0, 2.0, 1.2)
  t, out = run(m, t, 0.3, None)
  assert out == 1.2
  t, out = run(m, t, 0.5, None)
  assert out is None
  assert run(GapMeter(), 0.0, 2.0, 1.2, speed=6.0)[1] is None


def test_gap_goes_straight_to_another_car_and_survives_bad_input():
  m = GapMeter()
  t, _ = run(m, 0.0, 2.0, 1.6)
  assert m.update(t + 0.05, (0.8 * V, 0.0), V) == 0.8
  for lead, speed in (((math.nan, 0.0), V), ((-1.0, 0.0), V), ((20.0, 0.0), None), ((20.0, 0.0), 0.0)):
    m.update(t + 0.1, lead, speed)
  assert m.update(t - 50.0, (1.4 * V, 0.0), V) == 1.4  # the clock went back: start over


def reason(target=-1.0, stop=False, source="cruise", force=False, curve=False, speed=30.0, set_speed=31.0, limit=None):
  return slow_reason(target, stop, source, force, curve, speed, set_speed, limit)


def test_the_reason_is_the_plan_that_won():
  assert reason(source="lead0") == reason(source="lead1", stop=True) == CAR_AHEAD
  assert reason(source="e2e", stop=True) == reason(source="e2e", force=True) == reason(force=True) == STOP
  assert reason(source="e2e") == OTHER
  assert reason(curve=True, limit=20.0) == CURVE
  assert reason(limit=20.0) == LIMIT
  assert reason(speed=33.0, limit=31.0) == SET_SPEED
  assert reason(target=-0.2, source="lead0") is None and reason(target=None) is None and reason(target=math.nan) is None


def notes(sequence):
  note, t, out = SlowNote(), 0.0, []
  for seconds, active, why in sequence:
    for _ in range(round(seconds * 20)):
      t += 0.05
      out.append(note.update(t, active, why))
  return out


def test_a_blip_does_not_show_and_a_note_can_be_read():
  assert set(notes([(0.3, True, CAR_AHEAD), (1.0, True, None)])) == {None}
  out = notes([(0.6, True, CAR_AHEAD), (3.0, True, None)])
  assert 1.9 <= out.count(CAR_AHEAD) / 20 <= 2.3 and out[-1] is None
  flicker = notes([(1.0, True, CAR_AHEAD)] + [(0.1, True, OTHER), (0.1, True, CAR_AHEAD)] * 20)
  assert OTHER not in flicker
  assert notes([(3.0, True, CAR_AHEAD), (1.0, True, STOP)])[-1] == STOP


def test_the_note_goes_at_once_when_the_driver_takes_over():
  assert notes([(1.0, True, STOP), (0.05, False, STOP)])[-1] is None


def test_the_box_is_clear_of_the_default_widgets():
  x, y, w, h = notes_box("compact")
  assert x >= 152 and x + w <= 314 and y + h < 80
  for width in (1860, 2160, 2600):
    x, y, w, h = notes_box("large", width)
    assert x >= 668 and x + w <= width - 700


def test_the_view_shows_both_from_the_messages():
  """The wiring in runtime_snapshot: a slowing plan is a negative number, and a message without its fields shows nothing."""
  from dataclasses import dataclass
  from types import SimpleNamespace as NS

  from openpilot.starpilot.ui.runtime_snapshot import RuntimeSnapshotAdapter

  @dataclass(frozen=True)
  class State:
    visual_preview: object = None
    curve: object = None
    force_stop: bool = False
    longitudinal_active: bool = True
    longitudinal_overridden: bool = False
    gap_seconds: float | None = None
    slow_note: str | None = None

  def shown(look, plan, state=State(), radar=NS(leadOne=NS(present=True, dRel=36.0, yRel=0.1))):
    adapter = NS(_gap_meter=GapMeter(), _slow_note=SlowNote(), _appearance_value=look)
    for i in range(20):
      out = RuntimeSnapshotAdapter._with_drive_notes(adapter, state, int((10 + i * 0.05) * 1e9), True,
                                                     NS(vEgo=30.0, vCruise=110.0, standstill=False), radar, plan, None)
    return out.gap_seconds, out.slow_note

  both, plan = NS(show_gap_meter=True, show_slowdown_notes=True), NS(aTarget=-1.0, shouldStop=False, longitudinalPlanSource="lead0")
  assert shown(both, plan) == (1.2, CAR_AHEAD)
  assert shown(NS(show_gap_meter=False, show_slowdown_notes=True), plan) == (None, CAR_AHEAD)
  assert shown(NS(show_gap_meter=True, show_slowdown_notes=False), plan) == (1.2, None)
  assert shown(both, plan, State(longitudinal_overridden=True)) == (1.2, None)
  assert shown(both, NS(), radar=NS()) == (None, None)


def test_the_box_goes_under_a_speed_that_stands_in_its_place():
  assert below_speed((670, 30, 580, 300), 1920) == 338  # the car screen's own default
  assert below_speed((670, 30, 580, 420), 1920) + 76 <= 440  # the stoplight timer starts there
  for elsewhere in (None, (30, 30, 580, 300), (670, 700, 580, 300)):
    assert below_speed(elsewhere, 1920) == notes_box("large", 1920)[1]
