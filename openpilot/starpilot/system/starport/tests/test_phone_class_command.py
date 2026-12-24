"""The phone class command: btmgmt takes the minor pre-shifted and needs a stdin that is not at EOF."""
import subprocess
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.bluetooth import owner as bluetooth_owner
from openpilot.starpilot.system.starport.bluez_phone import PHONE_MAJOR_CLASS, PHONE_MINOR_CLASS, BluezPhone


def phone():
  owner = object.__new__(BluezPhone)
  owner.log = lambda *args, **kwargs: None
  return owner


def record(monkeypatch, result):
  calls = []

  def run(command, **kwargs):
    calls.append((command, kwargs))
    return result(command)

  monkeypatch.setattr(bluetooth_owner.subprocess, "run", run)
  return calls


def test_btmgmt_gets_the_shifted_minor_and_a_line_of_input(monkeypatch):
  calls = record(monkeypatch, lambda command: NS(returncode=0))
  assert phone()._run_btmgmt(PHONE_MAJOR_CLASS, PHONE_MINOR_CLASS)
  (command, kwargs), = calls
  assert command[-3:] == ["class", "2", "12"]  # smartphone: minor 3 << 2
  assert kwargs["input"] == b"\n"
  assert "stdin" not in kwargs


@pytest.mark.parametrize("failure", ["status", "timeout", "missing"])
def test_hciconfig_fallback_still_writes_the_full_class(monkeypatch, failure):
  def result(command):
    if "btmgmt" not in command:
      return NS(returncode=0)
    if failure == "timeout":
      raise subprocess.TimeoutExpired(command, 5)
    if failure == "missing":
      raise FileNotFoundError("btmgmt")
    return NS(returncode=1)

  calls = record(monkeypatch, result)
  assert phone()._run_btmgmt(PHONE_MAJOR_CLASS, PHONE_MINOR_CLASS)
  assert [call[0][2] for call in calls] == ["btmgmt", "hciconfig"]
  assert calls[1][0][-1] == "0x00020c"


def test_restore_passes_the_original_minor_shifted_too(monkeypatch):
  calls = record(monkeypatch, lambda command: NS(returncode=0))
  owner = phone()
  owner._class_changed, owner._original_class = True, 0x00480000
  owner.restore_class()
  assert calls[0][0][-3:] == ["class", "0", "0"]
