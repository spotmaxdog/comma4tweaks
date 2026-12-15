"""Unitless distance numbers: pure formatting helpers and the PathMarkerInput wiring."""
from types import SimpleNamespace as NS

from openpilot.starpilot.ui import path_markers as pm


def test_strip_units():
  assert pm.strip_units("45 ft") == "45"
  assert pm.strip_units("+3 mph") == "+3"
  assert pm.strip_units("-12 km/h") == "-12"
  assert pm.strip_units("7") == "7"
  assert pm.strip_units("") == ""


def test_stop_number_text():
  assert pm.stop_number_text(10.0, True) == "10"
  assert pm.stop_number_text(10.0, False) == "33"
  assert pm.stop_number_text(10.0, None) == ""  # unknown unit system
  assert pm.stop_number_text(10.4, True) == "10"
  assert pm.stop_number_text(-3.0, True) == "0"
  assert pm.stop_number_text(float("nan"), True) == ""
  assert pm.stop_number_text(None, True) == ""


def test_default_shows_numbers():
  assert pm.PathMarkerInput().show_distance_numbers is True


def _state(**appearance):
  base = dict(show_lead_indicator=True, lead_info_mode=1, lead_info_metric=False)
  return NS(appearance=NS(**base, **appearance), lead_indicator_source_fresh=True, lateral_active=False,
            force_stop=False, stop_committed=False)


def test_path_markers_wiring(monkeypatch):
  monkeypatch.setattr(pm, "stop_active", lambda state: False)
  assert pm.path_markers(_state(show_distance_numbers=False)).show_distance_numbers is False
  assert pm.path_markers(_state(show_distance_numbers=True)).show_distance_numbers is True
  assert pm.path_markers(_state()).show_distance_numbers is True  # missing attribute defaults on
  assert pm.path_markers(NS()).show_distance_numbers is True
