import pytest

from opendbc.car.honda import bosch_gas_alpha


@pytest.fixture(autouse=True)
def isolate_gas_alpha_store(monkeypatch):
  """GasAlphaStore persists the learned gas offset to /data/honda_bosch_gas_alpha.json. Where /data is writable (a comma
  device) that file leaks one controller's learned alpha into the next controller built in the same test run, and lets
  the tests overwrite the live car's learned value. Point the default at a directory that does not exist: loads give 0.0
  and writes are skipped, exactly as on a CI host without /data. Tests that pass an explicit path are unaffected."""
  monkeypatch.setenv(bosch_gas_alpha.PATH_ENV, "/nonexistent-gas-alpha-dir/honda_bosch_gas_alpha.json")
