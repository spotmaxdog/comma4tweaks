"""Honda tva head unit (2018 Accord, 39540-TWA-A91): act like a phone before the screen request and ask again when the car says native.

The incident (session 000001, 2026-12-14): the car answered video focus native and never granted projection while StarPort
reported streaming; no car-data, Bluetooth or vendor channel had been opened. Everything here is bounded and Honda-tva-only."""
import time

import pytest

from openpilot.starpilot.system.starport import head_unit_fixes as hf
from openpilot.starpilot.system.starport import session as S
from openpilot.starpilot.system.starport.quirk_state import QuirkState
from openpilot.starpilot.system.starport.tests.fake_head_unit import (
  BLUETOOTH_CHANNEL, SENSOR_CHANNEL, VENDOR_CHANNEL, FakeHeadUnit, make_identity)
from openpilot.starpilot.system.starport.tests.test_starport import connect, pump_until

HONDA_LABELS = {"car_make": "Honda", "car_model": "tva", "car_year": "2018", "head_unit_make": "HONDA/01",
                "head_unit_model": "39540-TWA-A91*", "head_unit_software_version": "18AA-2186-001"}
ADDRESS = "39:90:21:64:07:00"
FAST = (0.05, 0.05, 0.05, 0.05)


@pytest.fixture(scope="module")
def identity(tmp_path_factory):
  return make_identity(tmp_path_factory.mktemp("honda-identity"))


@pytest.fixture(autouse=True)
def fresh_budget(monkeypatch):
  monkeypatch.setattr(S.ProjectionSession, "focus_retry_budget", S.FocusRetryBudget())


def select(labels, tmp_path, config=None, transport=hf.WIRED, car_type="builtin", profile="default"):
  return hf.select(config or {}, labels, transport, QuirkState(tmp_path / "q.json"), "usb:x", car_type=car_type, profile=profile)


def start(identity, tmp_path, *, fix=True, delays=FAST, config=None, budget=None, **hu_options):
  """A session against a fake head unit; returns (hu, session, events). The caller pumps and must call finish()."""
  hu = FakeHeadUnit(identity, **hu_options)
  session = connect(hu, identity)
  events = []
  session._log = lambda name, **values: events.append((name, values))
  session.own_address = lambda: ADDRESS
  session.focus_retry_delays = delays
  if budget is not None:
    session.focus_retry_budget = budget
  quirks = QuirkState(tmp_path / "q.json")
  if fix:
    session.on_discovered = lambda info: getattr(
      hf.select(config or {}, hf.head_unit_labels(info), hf.WIRED, quirks, "usb:x", car_type="builtin", profile="default"), "actions", ())
  session.authenticate()
  session.start("StarPilot", "comma.ai")
  return hu, session, events


def finish(hu, session):
  try:
    session.shutdown()
  except Exception:
    pass
  session.peer.close()
  hu.thread.join(5)
  assert hu.error is None, hu.error


def names(events):
  return [name for name, _ in events]


def run_until(session, predicate, timeout=5.0):
  """Pump and run the periodic check the streaming loop runs, as the supervisor does."""
  deadline = time.monotonic() + timeout
  while not predicate():
    assert time.monotonic() < deadline, "condition not reached"
    session.pump(0.02)
    session.check_progress()


def run_for(session, seconds):
  deadline = time.monotonic() + seconds
  while time.monotonic() < deadline:
    session.pump(0.02)
    session.check_progress()


# ------------------------------------------------------------------ selection

def test_the_real_head_unit_fields_select_the_fix(tmp_path):
  info = {"2": ["Honda"], "3": ["tva"], "4": ["2018"], "5": ["redacted"], "6": [3], "7": ["HONDA/01"], "8": ["39540-TWA-A91*"],
          "9": [{"hex": ""}], "10": ["18AA-2186-001"], "13": [0]}
  assert hf.head_unit_labels(info) == HONDA_LABELS
  selection = select(hf.head_unit_labels(info), tmp_path)
  assert selection is not None and selection.rule is hf.HONDA_TVA_PHONE
  assert selection.actions == (hf.PHONE_SERVICES, hf.RETRY_FOCUS)


def test_only_honda_tva_gets_the_fix(tmp_path):
  assert select({**HONDA_LABELS, "car_model": "Civic"}, tmp_path) is None
  assert select({**HONDA_LABELS, "car_make": "Acura"}, tmp_path) is None
  assert select({"car_make": "Honda"}, tmp_path) is None
  assert select({}, tmp_path) is None
  assert select({"car_make": "Chevrolet", "car_model": "myChevrolet", "car_year": "2021", "head_unit_make": "Chevrolet",
                 "head_unit_model": "myChevrolet", "head_unit_software_version": "W28E-V155.3.8-MIHS21A-107"}, tmp_path) is None


def test_the_fix_never_applies_behind_an_adapter_a_profile_wireless_or_when_switched_off(tmp_path):
  assert select(HONDA_LABELS, tmp_path, car_type="adapter") is None
  assert select(HONDA_LABELS, tmp_path, profile="aawireless") is None
  assert select(HONDA_LABELS, tmp_path, transport=hf.WIRELESS) is None
  assert select(HONDA_LABELS, tmp_path, config={"honda_tva_phone_services": False}) is None
  assert select(HONDA_LABELS, tmp_path, config={"honda_tva_phone_services": True}) is not None


def test_the_fix_is_not_a_toggle_or_a_trial(tmp_path):
  assert hf.HONDA_TVA_PHONE.id not in hf.experiment_ids()
  assert all(entry["id"] != hf.HONDA_TVA_PHONE.id for entry in hf.experimental_entries())
  assert hf.validate_rules() == []


# ------------------------------------------------------------- phone services

def test_phone_services_open_before_the_screen_request_and_send_nothing_on_the_vendor_channel(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, honda=True, vendor_greeting=b"\x01\x02")
  run_until(session, lambda: session.focused)
  finish(hu, session)
  assert {SENSOR_CHANNEL, BLUETOOTH_CHANNEL, VENDOR_CHANNEL} <= set(hu.opened)
  assert hu.sensor_requests == [13, 10]
  assert hu.pairing_requests == [(ADDRESS, 2)]
  assert hu.vendor_received == []
  order = names(events)
  assert order.index("phone_services_opened") < order.index("focus_requested")
  opened = dict(events)["phone_services_opened"]
  assert opened["sensors"] and opened["bluetooth"] and opened["pairing_request_sent"] and opened["vendor_extension"]
  assert "phone_services_skipped" not in order
  assert dict(events)["vendor_extension_open_response"]["read_only"] is True
  assert [v["n"] for n, v in events if n == "vendor_extension_message"] == [1]
  assert dict(events)["vendor_extension_summary"]["messages_received"] == 1


def test_no_aawireless_tuning_is_applied(identity, tmp_path):
  hu, session, _ = start(identity, tmp_path, honda=True)
  assert session.phone_services is False and session.connect_handsfree is None
  finish(hu, session)


def test_vendor_channel_stays_read_only_even_with_a_feed_attached(identity, tmp_path):
  class Feed:
    def __init__(self):
      self.calls = 0

    def attach_aa(self):
      self.calls += 1

    def drain_aa(self, *args, **kwargs):
      self.calls += 1
      return [b"x"]

  hu = FakeHeadUnit(identity, honda=True)
  session = connect(hu, identity)
  session.hu_feed = feed = Feed()
  session.own_address = lambda: ADDRESS
  session.on_discovered = lambda info: (hf.PHONE_SERVICES,)
  session.authenticate()
  session.start("StarPilot", "comma.ai")
  pump_until(session, lambda: session.focused)
  session.service_vendor()
  finish(hu, session)
  assert feed.calls == 0 and hu.vendor_received == []


def test_no_phone_address_still_opens_channels_and_says_why(identity, tmp_path):
  hu = FakeHeadUnit(identity, honda=True)
  session = connect(hu, identity)
  events = []
  session._log = lambda name, **values: events.append((name, values))
  session.own_address = lambda: ""
  session.on_discovered = lambda info: (hf.PHONE_SERVICES,)
  session.authenticate()
  session.start("StarPilot", "comma.ai")
  pump_until(session, lambda: session.focused)
  finish(hu, session)
  assert hu.pairing_requests == [] and BLUETOOTH_CHANNEL in hu.opened
  assert dict(events)["bluetooth_pairing_skipped"]["reason"] == "no_phone_address"


# ----------------------------------------------------------------- focus retry

def test_native_answer_then_grant_on_the_retry(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=1)
  assert not session.focused and session.waiting_for_focus
  run_until(session, lambda: session.focused)
  finish(hu, session)
  assert hu.focus_requests == [(1, 4), (1, 4)]
  assert hu.start_indications == [1]
  retry = [v for n, v in events if n == "focus_retry"]
  assert len(retry) == 1 and retry[0]["attempt"] == 1 and retry[0]["sensors"] and retry[0]["bluetooth"]
  assert not session.waiting_for_focus and session.focus_retry_due is None
  assert "focus_retry_ended" not in names(events)
  assert [v["focused"] for n, v in events if n == "video_focus"] == [False, True]
  assert dict(events)["vendor_extension_summary"]["focus_granted"] is True


def test_a_car_that_never_grants_is_asked_a_bounded_number_of_times(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=10 ** 6)
  run_for(session, 1.0)
  assert len(hu.focus_requests) == 1 + len(FAST)
  run_for(session, 0.5)  # nothing more, ever
  assert len(hu.focus_requests) == 1 + len(FAST)
  assert names(events).count("focus_retry") == len(FAST)
  ended = [v for n, v in events if n == "focus_retry_ended"]
  assert len(ended) == 1 and ended[0]["reason"] == "attempts_used" and ended[0]["frames_sent"] == 0
  assert names(events).count("waiting_for_focus") == 1
  assert session.waiting_for_focus and session.stats()["waiting_for_focus"] is True
  assert dict(events)["vendor_extension_summary"]["focus_granted"] is False
  finish(hu, session)


def test_the_drive_budget_caps_retries_across_sessions(identity, tmp_path):
  budget = S.FocusRetryBudget(limit=2, window=600.0)
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=10 ** 6, budget=budget)
  run_for(session, 0.8)
  assert len(hu.focus_requests) == 3
  assert [v["reason"] for n, v in events if n == "focus_retry_ended"] == ["drive_budget_used"]
  finish(hu, session)
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=10 ** 6, budget=budget)
  run_for(session, 0.5)
  assert len(hu.focus_requests) == 1  # budget spent: the second connection asks once
  finish(hu, session)
  assert budget.take(time.monotonic() + 601.0)  # and it recovers after the window


def test_a_later_unsolicited_grant_still_works_and_is_handled_once(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=10 ** 6)
  run_for(session, 0.6)
  asked = len(hu.focus_requests)
  hu.set_focus(True)  # the driver taps the Android Auto tile
  run_until(session, lambda: session.focused)
  run_for(session, 0.3)
  finish(hu, session)
  assert hu.start_indications == [1]
  assert len(hu.focus_requests) == asked
  assert session.focus_granted_at is not None and session.focus_retry_due is None
  assert [v["focused"] for n, v in events if n == "video_focus"][-1] is True


def test_a_grant_during_the_wait_cancels_the_pending_retry(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=10 ** 6, delays=(0.5, 0.5, 0.5, 0.5))
  assert session.focus_retry_due is None
  run_until(session, lambda: session.focus_retry_due is not None)
  hu.set_focus(True)
  run_until(session, lambda: session.focused)
  assert session.focus_retry_due is None
  run_for(session, 0.7)
  finish(hu, session)
  assert len(hu.focus_requests) == 1 and "focus_retry" not in names(events)


def test_a_head_unit_that_disconnects_ends_the_session_without_more_requests(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, honda=True, native_replies=10 ** 6, drop_on_focus_request=2)
  with pytest.raises((EOFError, OSError)):
    run_for(session, 3.0)
  assert len(hu.focus_requests) == 2
  assert names(events).count("focus_retry") == 1
  session.peer.close()
  hu.thread.join(5)


def test_the_status_is_honest_while_waiting(identity, tmp_path):
  hu, session, _ = start(identity, tmp_path, honda=True, native_replies=10 ** 6)
  assert session.waiting_for_focus and session.frames_sent == 0 and not session.focused
  finish(hu, session)


# -------------------------------------------------------- other head units

def test_other_head_units_keep_the_default_session(identity, tmp_path):
  # A Honda Civic (default fake identity) that answers native: asked once, nothing opened, nothing retried.
  hu, session, events = start(identity, tmp_path, phone_services=True, native_replies=10 ** 6)
  run_for(session, 0.5)
  finish(hu, session)
  assert hu.focus_requests == [(1, 4)]
  assert sorted(hu.opened) == [1, 3]
  assert session.focus_retry is False and "focus_retry" not in names(events) and "waiting_for_focus" not in names(events)
  assert "waiting_for_focus" not in session.stats()
  skipped = [v for n, v in events if n == "phone_services_skipped"]
  assert len(skipped) == 1 and skipped[0]["reason"] == "no_fix_for_this_head_unit" and skipped[0]["offered"]["sensors"] is True


def test_default_session_without_a_fix_selector_says_so(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, fix=False)
  pump_until(session, lambda: session.focused)
  finish(hu, session)
  assert [v["reason"] for n, v in events if n == "phone_services_skipped"] == ["no_fix_selection"]


def test_the_bolt_fix_path_is_unchanged(identity, tmp_path):
  hu, session, events = start(identity, tmp_path, bolt=True, config={"head_unit_experiments": True, "head_unit_experiment_rules": [hf.RULES[0].id]})
  pump_until(session, lambda: session.focused)
  finish(hu, session)
  assert session.focus_retry is False and "focus_retry" not in names(events)
