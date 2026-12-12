import json
import math
import os

from openpilot.starpilot.car.honda.bcan_turn_signals import _flag

# Records which learner version the saved Honda gas/wind factors belong to (ns used /data/honda_learner_meta.json;
# a separate file so ns's record cannot vouch for factors learned under star7's math).
LEARNER_META_PATH = "/data/star7_honda_gas_learner.json"
# Drive with Load's learned declutch (lockup) force per speed (opendbc/car/honda/bosch_coast.py DeclutchLearner)
DECLUTCH_MAP_PATH = "/data/honda_declutch_map.json"
DRIVE_WITH_LOAD_FLAG = "/data/honda_drive_with_load"
DRIVE_WITH_LOAD_PROFILES = ("narrow", "wide", "city")


def read_drive_with_load(path=DRIVE_WITH_LOAD_FLAG):
  """(on, profile) from the Drive with Load flag file; an unreadable or unknown profile is the default ("narrow")."""
  try:
    with open(path) as f:
      words = f.read(64).split()
  except OSError:
    return False, "narrow"
  profile = words[0].lower() if words else "narrow"
  return True, profile if profile in DRIVE_WITH_LOAD_PROFILES else "narrow"


def _meta_matches(path, version):
  try:
    with open(path) as f:
      return json.load(f).get("version") == version
  except (OSError, ValueError, AttributeError):
    return False


class BoschLearningParams:
  def __init__(self, params, owner, meta_path=LEARNER_META_PATH, declutch_path=DECLUTCH_MAP_PATH):
    self.params = params
    self.owner = owner
    factors = []
    for key in ("HondaGasFactorParams", "HondaWindFactorParams"):
      try:
        value = float(params.get(key, return_default=True))
        if not math.isfinite(value):
          value = 1.0
      except (TypeError, ValueError, OverflowError, RuntimeError):
        value = 1.0
      factors.append(value)
    version = getattr(owner, "learner_version", None)
    if version is not None and not _meta_matches(meta_path, version):
      # Saved factors came from different learner math: start this learner from its start value once and record it.
      start_gas = float(getattr(owner, "learner_start_gas", 1.0))
      factors = [start_gas, 1.0]
      params.put("HondaGasFactorParams", start_gas)
      params.put("HondaWindFactorParams", 1.0)
      try:
        tmp = meta_path + ".tmp"
        with open(tmp, "w") as f:
          json.dump({"version": version}, f)
        os.replace(tmp, meta_path)
      except OSError:
        pass
    owner.set_factors(*factors)
    self.saved = (owner.bosch_gas_factor, owner.bosch_wind_factor)
    # Drive with Load: the declutch map carries over between drives
    self.declutch_path = declutch_path
    self.declutch = getattr(getattr(owner, "coast", None), "declutch", None)
    if self.declutch is not None:
      try:
        with open(declutch_path) as f:
          self.declutch.load(json.load(f))
      except (OSError, ValueError):
        pass

  def persist(self, frame):
    self.persist_declutch(frame)
    if frame > 0 and frame % 6000 == 0:
      # Learning only moves while openpilot drives the pedals; skip rewriting unchanged values.
      factors = (self.owner.bosch_gas_factor, self.owner.bosch_wind_factor)
      if factors == self.saved:
        return
      self.params.put("HondaGasFactorParams", factors[0])
      self.params.put("HondaWindFactorParams", factors[1])
      self.saved = factors

  def persist_declutch(self, frame):
    if self.declutch is None or not self.declutch.changed or frame <= 0 or frame % 6000 != 0:
      return
    try:
      tmp = self.declutch_path + ".tmp"
      with open(tmp, "w") as f:
        json.dump(self.declutch.to_dict(), f)
        f.flush()
        os.fsync(f.fileno())
      os.replace(tmp, self.declutch_path)
      self.declutch.changed = False
    except OSError:
      pass


class BoschLaunchTunePreference:
  """The saved launch-tune toggle (HondaBoschLaunchTune), applied once at car start; takes effect the next start."""
  def __init__(self, params, owner):
    self.enabled = _flag(params, "HondaBoschLaunchTune", False)
    owner.set_launch_tune(self.enabled)
    # Drive with load (opendbc/car/honda/bosch_coast.py), test build: on while this file exists, applied at car start.
    # Its first word picks the highway band: empty or "narrow" (the default), "wide", or "city" (city band everywhere).
    self.drive_with_load, self.drive_with_load_profile = read_drive_with_load()
    if hasattr(owner, "set_coast"):
      owner.set_coast(self.drive_with_load, self.drive_with_load_profile)
