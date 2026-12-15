"""The phone class command: btmgmt takes the minor pre-shifted and needs a stdin that is not at EOF."""
from types import SimpleNamespace as NS

from openpilot.starpilot.system.starport import bluez_phone
from openpilot.starpilot.system.starport.bluez_phone import PHONE_MAJOR_CLASS, PHONE_MINOR_CLASS, BluezPhone


def phone():
  owner = object.__new__(BluezPhone)
  owner.log = lambda *args, **kwargs: None
  return owner


def test_btmgmt_gets_the_shifted_minor_and_a_line_of_input(monkeypatch):
  calls = []
  monkeypatch.setattr(bluez_phone.shutil, "which", lambda name: "/usr/bin/" + name if name == "btmgmt" else None)
  monkeypatch.setattr(bluez_phone.subprocess, "run", lambda command, **kw: calls.append((command, kw)) or NS(returncode=0, stderr="", stdout=""))
  assert phone()._run_btmgmt(PHONE_MAJOR_CLASS, PHONE_MINOR_CLASS)
  command, kwargs = calls[0]
  assert command[-3:] == ["class", "2", "12"]  # smartphone: minor 3 << 2
  assert kwargs["input"] == "\n"


def test_hciconfig_fallback_still_writes_the_full_class(monkeypatch):
  calls = []
  monkeypatch.setattr(bluez_phone.shutil, "which", lambda name: "/usr/bin/" + name if name == "hciconfig" else None)
  monkeypatch.setattr(bluez_phone.subprocess, "run", lambda command, **kw: calls.append(command) or NS(returncode=0, stderr="", stdout=""))
  assert phone()._run_btmgmt(PHONE_MAJOR_CLASS, PHONE_MINOR_CLASS)
  assert calls[0][-1] == "0x00020c"


def test_restore_passes_the_original_minor_shifted_too(monkeypatch):
  calls = []
  monkeypatch.setattr(bluez_phone.shutil, "which", lambda name: "/usr/bin/btmgmt" if name == "btmgmt" else None)
  monkeypatch.setattr(bluez_phone.subprocess, "run", lambda command, **kw: calls.append(command) or NS(returncode=0, stderr="", stdout=""))
  owner = phone()
  owner._class_changed, owner._original_class = True, 0x00480000
  owner.restore_class()
  assert calls[0][-3:] == ["class", "0", "0"]
