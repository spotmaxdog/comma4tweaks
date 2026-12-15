"""The status state while the car has not given the screen: only the Honda head-unit fix reports waiting_for_focus."""
from types import SimpleNamespace

from openpilot.starpilot.system.starport import supervisor as S


def _session(focused=False, focus_retry=False, waiting=False):
  return SimpleNamespace(focused=focused, focus_retry=focus_retry, waiting_for_focus=waiting)


def test_projecting_is_streaming_whatever_else_is_set():
  assert S.projection_state(_session(focused=True, focus_retry=True, waiting=True)) == "streaming"


def test_fix_active_and_never_granted_waits_for_the_car():
  assert S.projection_state(_session(focus_retry=True, waiting=True)) == "waiting_for_focus"


def test_every_other_session_keeps_the_old_two_states():
  # no head-unit fix: the car showing its own screen stays "suspended", exactly as before
  assert S.projection_state(_session(focus_retry=False, waiting=True)) == "suspended"
  # fix active but the screen was granted at some point (or video flowed): the car took it back, not "waiting"
  assert S.projection_state(_session(focus_retry=True, waiting=False)) == "suspended"
  # a session object without the new attributes (older fakes) behaves as before
  assert S.projection_state(SimpleNamespace(focused=False)) == "suspended"
  assert S.projection_state(SimpleNamespace(focused=True)) == "streaming"


def test_label_exists_and_is_plain_language():
  assert S.STATE_LABELS["waiting_for_focus"] == "Waiting for the car to show Android Auto"
  assert S.STATE_LABELS["suspended"] == "Car showing its own screen"
