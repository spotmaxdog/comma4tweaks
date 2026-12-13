import pytest

import openpilot.starpilot.car.honda.radar as radar_mod


@pytest.fixture(autouse=True)
def _no_carparams_fingerprint(monkeypatch):
  """BoschALeadPolicy() without car_fingerprint falls back to the CarParams in Params (ACCORD_STOP_* gate). Tests must not depend on
  the Params of the machine they run on: the fallback reads '' (every car's R2 path); a test that wants the Accord passes it."""
  monkeypatch.setattr(radar_mod, '_car_fingerprint_from_params', lambda: '')
