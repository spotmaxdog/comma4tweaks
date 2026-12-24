"""Acceleration bar, confidence number, distance numbers and bright video toggles (all default ON)."""

from pathlib import Path
import tempfile
import unittest

from openpilot.common.params import Params
from openpilot.starpilot.ui.appearance_owner import AppearanceOwner
from openpilot.starpilot.ui.appearance_preferences import OnroadAppearance, onroad_appearance, read_visibility
from openpilot.starpilot.ui.feature_settings_state import row_change
from openpilot.starpilot.ui.presentation import Profile

TOGGLES = {
  "AccelBarWidget": ("show_accel_bar", "Acceleration bar", False),
  "ConfidenceNumber": ("show_confidence_number", "Confidence as number", False),
  "DistanceNumbers": ("show_distance_numbers", "Distance numbers (no units)", False),
  "BrightVideo": ("bright_video", "Brighter driving video", True),
  "StoplightTimer": ("show_stoplight_timer", "Stoplight timer", False),
  "GapMeter": ("show_gap_meter", "Seconds behind the car ahead", False),
  "SlowdownNotes": ("show_slowdown_notes", "Why the car is slowing", False),
}


class NewOnroadTogglesSettingsTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    self.params = Params(temporary.name)
    self.owner = AppearanceOwner(self.params, lambda: True)

  def row(self, key, profile=Profile.COMPACT):
    return next(row for row in self.owner.snapshot(profile).rows if row.key == key)

  def path(self, key):
    return Path(self.params.get_param_path(key))

  def test_defaults_are_on(self):
    appearance = onroad_appearance(self.params)
    self.assertEqual(appearance, OnroadAppearance())
    for key, (field, label, _) in TOGGLES.items():
      self.assertTrue(getattr(appearance, field))
      self.assertIsNone(read_visibility(self.params, key).raw)
      self.assertEqual(self.params.get_type(key).name, "BOOL")
      self.assertEqual(self.params.get_default_value(key), True)
      row = self.row(key)
      self.assertEqual((row.label, row.value, row.default_value), (label, "On", "On"))

  def test_saved_values(self):
    for key, (field, _, _) in TOGGLES.items():
      self.path(key).write_bytes(b"0")
      appearance = onroad_appearance(self.params)
      self.assertFalse(getattr(appearance, field), key)
      for other, (other_field, _, _) in TOGGLES.items():
        if other != key:
          self.assertTrue(getattr(appearance, other_field))
      self.assertEqual(self.row(key).value, "Off")
      self.path(key).write_bytes(b"1")
      self.assertTrue(getattr(onroad_appearance(self.params), field))
      self.assertEqual(self.row(key).value, "On")
      self.path(key).write_bytes(b"garbage")
      self.assertTrue(getattr(onroad_appearance(self.params), field))
      self.assertEqual(self.row(key).value, "Invalid saved choice")
      self.assertEqual(self.path(key).read_bytes(), b"garbage")
      self.path(key).unlink()

  def test_rows_per_profile(self):
    large = {row.key for row in self.owner.snapshot(Profile.LARGE).rows}
    compact = {row.key for row in self.owner.snapshot(Profile.COMPACT).rows}
    for key, (_, _, compact_only) in TOGGLES.items():
      self.assertIn(key, compact)
      self.assertEqual(key in large, not compact_only, key)

  def test_writes_round_trip(self):
    for key, (field, _, _) in TOGGLES.items():
      request = row_change(self.row(key))
      assert request is not None
      self.assertTrue(self.owner.apply(request))
      self.assertEqual(self.path(key).read_bytes(), b"0")
      self.assertFalse(getattr(onroad_appearance(self.params), field))
      self.assertEqual(self.row(key).value, "Off")
      request = row_change(self.row(key))
      assert request is not None
      self.assertTrue(self.owner.apply(request))
      self.assertEqual(self.path(key).read_bytes(), b"1")
      self.assertTrue(getattr(onroad_appearance(self.params), field))
      self.assertEqual(self.row(key).value, "On")

  def test_garbage_repairs_to_default_on(self):
    self.path("BrightVideo").write_bytes(b"x")
    row = self.row("BrightVideo")
    self.assertEqual(row.repair_value, "On")
    request = row_change(row)
    assert request is not None
    self.assertTrue(self.owner.apply(request))
    self.assertEqual(self.path("BrightVideo").read_bytes(), b"1")


if __name__ == "__main__":
  unittest.main()
