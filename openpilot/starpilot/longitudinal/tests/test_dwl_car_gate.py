"""Drive with Load must be inert on every car except the Bosch-A Accord, even with the flag file present."""
from types import SimpleNamespace

import pytest

from opendbc.car.honda.values import CAR as HONDA
from openpilot.starpilot.car.honda import drive_with_load_caller
from openpilot.starpilot.longitudinal import cruise_deadband
from openpilot.starpilot.longitudinal.cruise_deadband import CruiseDeadband, enabled_for


@pytest.fixture
def flag(tmp_path, monkeypatch):
  path = tmp_path / "honda_drive_with_load"
  path.write_text("")
  import openpilot.starpilot.car.honda.longitudinal as hl
  monkeypatch.setattr(hl, "DRIVE_WITH_LOAD_FLAG", str(path))
  monkeypatch.setattr(hl.read_drive_with_load, "__defaults__", (str(path),))
  monkeypatch.setattr(cruise_deadband.read_drive_with_load, "__defaults__", (str(path),))
  assert hl.read_drive_with_load()[0]
  return str(path)


def stub(brand, fingerprint, long=True):
  return SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long, flags=0, safetyConfigs=[])


OTHER_CARS = (stub("toyota", "TOYOTA_CAMRY"), stub("gm", "CHEVROLET_VOLT"), stub("hyundai", "HYUNDAI_ELANTRA_2021"),
              stub("honda", HONDA.HONDA_CIVIC_BOSCH), stub("honda", HONDA.HONDA_CRV_5G), SimpleNamespace(),
              stub("honda", HONDA.HONDA_ACCORD, long=False))


@pytest.mark.parametrize("cp", OTHER_CARS)
def test_other_cars_never_subscribe_or_build_a_dead_zone(cp, flag):
  services = ["pandaStates", "carControl"]
  assert drive_with_load_caller.subscribe(cp, services) is False
  assert services == ["pandaStates", "carControl"]
  assert enabled_for(cp, flag) is False
  deadband = CruiseDeadband(enabled_for(cp, flag), flag_path=flag)
  assert deadband.accel_request(20.0, 19.0, True, 0.05, v_set=20.0) is None


@pytest.mark.parametrize("cp", OTHER_CARS)
def test_other_cars_never_read_the_flag_file(cp, monkeypatch):
  def boom(*args, **kwargs):
    raise AssertionError("flag file read for a non-Accord car")
  import openpilot.starpilot.car.honda.longitudinal as hl
  monkeypatch.setattr(hl, "read_drive_with_load", boom)
  monkeypatch.setattr(cruise_deadband, "read_drive_with_load", boom)
  assert drive_with_load_caller.subscribe(cp, []) is False
  assert enabled_for(cp) is False


def test_disabled_dead_zone_is_a_noop_for_the_planner():
  assert CruiseDeadband(False, "narrow").accel_request(20.0, 19.0, True, 0.05, v_set=20.0) is None


def test_accord_subscribes_only_with_the_flag(flag, monkeypatch, tmp_path):
  cp = stub("honda", HONDA.HONDA_ACCORD)
  monkeypatch.setattr(cruise_deadband, "bosch_a_harness", lambda _cp: True)
  services = ["pandaStates"]
  assert drive_with_load_caller.subscribe(cp, services) is True
  assert services == ["pandaStates", "longitudinalPlan", "radarState", "modelV2", "selfdriveState"]
  assert enabled_for(cp, flag) is True
  assert CruiseDeadband(True, "narrow", flag_path=flag).accel_request(20.0, 19.0, True, 0.05, v_set=20.0) is not None
