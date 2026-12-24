from unittest.mock import Mock

import pytest

from openpilot.starpilot.system.starport import supervisor as supervisor_module
from openpilot.starpilot.system.starport.supervisor import Supervisor

CAR = "F8:36:9B:0A:7D:C8"


def fixture(monkeypatch, *, paired=True, links=True):
  monkeypatch.setattr(supervisor_module, "WIRED_HFP_WAIT", 0.2)
  monkeypatch.setattr(supervisor_module, "WIRED_HFP_SETTLE", 0.0)
  unit = Supervisor.__new__(Supervisor)
  unit.config = {"receiver_address": "", "companion_address": "", "connection": "wired"}
  unit._wired_car = ""
  unit._pairing_until = 0.0
  unit._shared_bluetooth_owner = None
  unit._hfp_link = supervisor_module.threading.Event()
  unit._reset_wired_retry()
  unit.log = Mock()
  phone = Mock()
  phone.snapshot.return_value = True, {"paired": paired, "connected": False}
  phone.devices.return_value = [{"address": "AA:BB:CC:DD:EE:01", "paired": True}]
  phone.connect_handsfree.side_effect = lambda address: unit._hfp_link.set() if links else None
  unit._phone = Mock(return_value=phone)
  unit._adapter_address = Mock(return_value="39:90:21:64:07:00")
  unit._release_phone = Mock()
  return unit, phone


def test_linked_car_returns_this_comma_address(monkeypatch):
  unit, phone = fixture(monkeypatch)
  assert unit._wired_handsfree(CAR.lower()) == "39:90:21:64:07:00"
  phone.acquire.assert_called_once()
  phone.connect_handsfree.assert_called_once_with(CAR)
  assert unit._selected_receiver() == CAR and unit._hfp_accepts(CAR)
  unit._release_phone.assert_not_called()


def test_unpaired_car_is_left_alone(monkeypatch):
  unit, phone = fixture(monkeypatch, paired=False)
  assert unit._wired_handsfree(CAR) == ""
  phone.acquire.assert_not_called()
  assert unit._wired_car == ""
  assert unit.log.call_args.kwargs == {"outcome": "not_paired", "car_tail": "C8", "paired_tails": ["01"]}


def test_no_link_sends_nothing_but_keeps_hands_free_for_the_car(monkeypatch):
  unit, phone = fixture(monkeypatch, links=False)
  assert unit._wired_handsfree(CAR) == ""
  unit._release_phone.assert_not_called()
  assert unit._selected_receiver() == CAR and unit._hfp_accepts(CAR)
  unit._end_wired_handsfree()
  unit._release_phone.assert_called_once()
  assert unit._selected_receiver() == "" and unit._wired_handsfree_retry() is None


def test_unanswered_connect_keeps_hands_free_without_waiting_longer(monkeypatch):
  unit, phone = fixture(monkeypatch, links=False)
  monkeypatch.setattr(supervisor_module, "WIRED_HFP_WAIT", 30.0)
  phone.connect_handsfree.side_effect = TimeoutError
  assert unit._wired_handsfree(CAR) == ""
  unit._release_phone.assert_not_called()


def test_late_link_is_reported_once_after_it_settles(monkeypatch):
  unit, phone = fixture(monkeypatch, links=False)
  unit._wired_handsfree(CAR)
  clock = [1000.0]
  monkeypatch.setattr(supervisor_module.time, "monotonic", lambda: clock[0])
  monkeypatch.setattr(supervisor_module, "WIRED_HFP_SETTLE", 1.0)
  unit._hfp_link.set()
  assert unit._wired_handsfree_retry() == ""
  clock[0] += 1.1
  assert unit._wired_handsfree_retry() == "39:90:21:64:07:00"
  assert unit._wired_handsfree_retry() is None
  unit._release_phone.assert_not_called()


@pytest.mark.parametrize("granted", [True, False])
def test_waiting_ends_and_gives_back_bluetooth(monkeypatch, granted):
  unit, phone = fixture(monkeypatch, links=False)
  unit._wired_handsfree(CAR)
  if not granted:
    monkeypatch.setattr(supervisor_module.time, "monotonic", lambda: unit._wired_give_up_at)
  assert unit._wired_handsfree_retry(granted) is None
  unit._release_phone.assert_called_once()
  assert unit._wired_car == ""


def test_retry_pages_the_car_on_the_schedule(monkeypatch):
  unit, phone = fixture(monkeypatch, links=False)
  unit._wired_handsfree(CAR)
  clock = [unit._wired_retry_due - 0.1]
  monkeypatch.setattr(supervisor_module.time, "monotonic", lambda: clock[0])
  phone.connect_handsfree.reset_mock(side_effect=True)
  unit._wired_handsfree_retry()
  assert unit._wired_retry_thread is None
  for count, delay in enumerate((10.0, 20.0, 30.0, 30.0), start=1):
    clock[0] = unit._wired_retry_due
    unit._wired_handsfree_retry()
    unit._wired_retry_thread.join(2.0)
    assert phone.connect_handsfree.call_count == count
    assert unit._wired_retry_due == clock[0] + delay


def test_lease_failure_gives_back_bluetooth(monkeypatch):
  unit, phone = fixture(monkeypatch)
  phone.acquire.side_effect = RuntimeError("Bluetooth pairing is busy")
  assert unit._wired_handsfree(CAR) == ""
  unit._release_phone.assert_called_once()
  assert unit._wired_car == ""


def test_usb_cleanup_error_still_clears_the_wired_car(monkeypatch):
  from openpilot.starpilot.system.starport import usb_accessory
  unit, _ = fixture(monkeypatch)
  unit.config["usb_mode"] = "auto"
  unit._wired_car = CAR
  gadget = Mock()
  gadget.prepare.side_effect = RuntimeError("session ended")
  monkeypatch.setattr(supervisor_module, "wired_blocker", lambda: "")
  monkeypatch.setattr(supervisor_module.identity_store, "load_identity", lambda: None)
  monkeypatch.setattr(usb_accessory, "AccessoryGadget", lambda log: gadget)
  monkeypatch.setattr(usb_accessory, "UeventListener", Mock)
  unit._release_usb = Mock(side_effect=OSError("gadget busy"))
  try:
    unit._attempt_usb()
  except OSError:
    pass
  assert unit._wired_car == "" and unit._selected_receiver() == ""
  unit._release_phone.assert_called_once()


def test_losing_the_lease_while_waiting_keeps_the_projection(monkeypatch):
  unit, phone = fixture(monkeypatch, links=False)
  unit._wired_handsfree(CAR)
  bluez = Mock()
  bluez.lease.released, bluez.lease.session = True, None
  unit._bluez, unit._shared_bluetooth_owner = bluez, Mock()
  unit.recover_wifi, unit.stop = Mock(), Mock()
  unit._projection_enabled = lambda: True
  unit.maintain()
  unit.stop.assert_not_called()
  bluez.close.assert_called_once()
  assert unit._bluez is None and unit._wired_car == "" and unit._wired_handsfree_retry() is None


def test_phone_class_passes_btmgmt_the_shifted_minor_byte(monkeypatch):
  from openpilot.starpilot.bluetooth import owner
  from openpilot.starpilot.system.starport import bluez_phone
  calls = []
  monkeypatch.setattr(owner.subprocess, "run", lambda command, **_: calls.append(command) or Mock(returncode=0))
  phone = bluez_phone.BluezPhone.__new__(bluez_phone.BluezPhone)
  phone.log, phone._class_changed, phone._original_class = Mock(), False, None
  phone.adapter = Mock(return_value=("/org/bluez/hci0", {"Class": 0x240414}))
  phone.set_phone_class()
  phone.restore_class()
  assert [command[2:4] + command[-2:] for command in calls] == [["btmgmt", "--index", "2", "12"], ["btmgmt", "--index", "4", "20"]]


def test_linked_car_gets_the_phone_class(monkeypatch):
  unit, phone = fixture(monkeypatch)
  unit.config["phone_class"] = True
  unit._wired_handsfree(CAR)
  phone.set_phone_class.assert_called_once()
