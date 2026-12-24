from types import SimpleNamespace

from openpilot.starpilot.ui.onroad_confidence import ConfidenceTracker


class Rig:
  def __init__(self):
    self.now = 100.0
    self.tracker = ConfidenceTracker(clock=lambda: self.now)

  def draw(self, value=0.9, after=0.05, engaged=True, lateral=False, overriding=False, fresh=True, drive=1):
    self.now += after
    return self.tracker.update(SimpleNamespace(
      stock_confidence_source_fresh=fresh, stock_confidence_source_stamp_ns=int(self.now * 1e9) if fresh else None,
      stock_confidence_drive_frame=drive, model_confidence=value if fresh else None, model_confidence_engaged=engaged,
      lateral_active=lateral, model_confidence_overriding=overriding))


def test_a_late_frame_never_resets_the_number():
  rig = Rig()
  for gap in (0.05, 0.21, 0.4, 0.9, 1.5, 10.0):
    assert abs(rig.draw(after=gap)[0] - 0.9) < 1e-9


def test_missing_data_holds_the_number_and_then_drops_it():
  rig = Rig()
  rig.draw()
  assert rig.draw(after=0.3, fresh=False, engaged=False) == (0.9, True, False, True)
  assert rig.draw(after=0.3) == (0.9, True, False, True)
  assert rig.draw(after=1.1, fresh=False) == (-0.5, False, False, False)
  assert rig.draw(after=0.1)[0] == 0.9


def test_smoothing_takes_the_same_time_at_any_frame_rate():
  ends = []
  for fps in (20, 10, 5):
    rig = Rig()
    rig.draw(1.0)
    for _ in range(fps):
      out = rig.draw(0.0, after=1 / fps)
    ends.append(out[0])
  assert all(0.1 < x < 0.2 for x in ends)


def test_off_is_unavailable_and_engaging_shows_the_value_at_once():
  rig = Rig()
  assert rig.draw(engaged=False) == (-0.5, False, False, True)
  assert rig.draw(0.7)[0] == 0.7
  assert rig.draw(0.7, engaged=False, overriding=True) == (0.7, False, True, True)
  assert rig.draw(0.7, engaged=False, lateral=True)[:2] == (0.7, True)


def test_a_new_drive_or_an_older_stamp_does_not_mix_values():
  rig = Rig()
  rig.draw(0.2)
  assert rig.draw(0.8, drive=2)[0] == 0.8
  assert rig.draw(0.4, after=-0.5, drive=2)[0] == 0.4
  assert rig.draw(fresh=False, drive=3) == (-0.5, False, False, False)
