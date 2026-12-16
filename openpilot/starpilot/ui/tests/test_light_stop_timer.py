"""Stoplight count-up clock: state machine, gate, formatting and colours."""

import unittest
from types import SimpleNamespace

from openpilot.starpilot.ui.onroad_light_stop_timer import (AMBER, RED, WHITE, LightStopTimer, clock_color, format_clock,
                                                            light_stop_hard_ok, light_stop_qualifies, pill_position,
                                                            pill_size)

S = 1_000_000_000
KEY = (1, 1)
KEY2 = (1, 2)


def run(timer, second, **overrides):
  args = dict(drive_key=KEY, car_fresh=True, standstill=True, reverse=False, qualifies=True, enabled=True, hard_ok=True)
  args.update(overrides)
  return timer.step(int(second * S), **args)


def gate(**overrides):
  values = dict(visual_preview=None, longitudinal_active=True, longitudinal_overridden=False, force_stop=True,
                traffic_mode=False, lead_detected=False, alert_full=False)
  values.update(overrides)
  return SimpleNamespace(**values)


class LightStopTimerTests(unittest.TestCase):
  def test_shows_from_one_second_without_drive_wait(self):
    timer = LightStopTimer()
    self.assertIsNone(run(timer, 5))
    self.assertEqual(run(timer, 6), 1)
    self.assertEqual(run(timer, 11), 6)

  def test_requires_qualification(self):
    timer = LightStopTimer()
    for second in range(0, 10):
      self.assertIsNone(run(timer, second, qualifies=False))

  def test_counts_from_standstill_not_qualification(self):
    timer = LightStopTimer()
    run(timer, 0, qualifies=False)
    self.assertIsNone(run(timer, 3, qualifies=False))
    self.assertEqual(run(timer, 4), 4)

  def test_qualify_window_is_four_seconds(self):
    timer = LightStopTimer()
    run(timer, 0, qualifies=False)
    self.assertIsNone(run(timer, 4.5, qualifies=True))
    self.assertIsNone(run(timer, 30, qualifies=True))

  def test_qualified_before_standstill_arms_the_stop(self):
    timer = LightStopTimer()
    run(timer, 0, standstill=False, qualifies=True)
    self.assertIsNone(run(timer, 1, qualifies=False))
    self.assertEqual(run(timer, 3, qualifies=False), 2)

  def test_not_qualified_before_standstill_does_not_arm(self):
    timer = LightStopTimer()
    run(timer, 0, standstill=False, qualifies=False)
    self.assertIsNone(run(timer, 1, qualifies=False))
    self.assertIsNone(run(timer, 3, qualifies=False))

  def test_latches_through_flicker_and_lead(self):
    timer = LightStopTimer()
    run(timer, 0)
    self.assertEqual(run(timer, 2), 2)
    self.assertEqual(run(timer, 3, qualifies=False), 3)
    self.assertEqual(run(timer, 9, qualifies=False), 9)

  def test_hard_failure_drops_latch_and_late_recovery_does_not_requalify(self):
    timer = LightStopTimer()
    run(timer, 0)
    self.assertEqual(run(timer, 2), 2)
    self.assertIsNone(run(timer, 3, hard_ok=False))
    self.assertIsNone(run(timer, 3.5, hard_ok=False, qualifies=False))
    self.assertIsNone(run(timer, 20, hard_ok=True, qualifies=True))

  def test_hard_failure_recovery_within_window_requalifies(self):
    timer = LightStopTimer()
    run(timer, 0, hard_ok=False)
    self.assertIsNone(run(timer, 1, hard_ok=False))
    self.assertEqual(run(timer, 2), 2)

  def test_stale_grace(self):
    timer = LightStopTimer()
    run(timer, 0)
    self.assertEqual(run(timer, 5), 5)
    self.assertEqual(run(timer, 5.5, car_fresh=False), 5)
    self.assertEqual(run(timer, 6), 6)
    self.assertEqual(run(timer, 7, car_fresh=False), 7)
    self.assertIsNone(run(timer, 8, car_fresh=False))
    self.assertIsNone(run(timer, 9, qualifies=False))

  def test_stale_after_grace_resets_episode(self):
    timer = LightStopTimer()
    run(timer, 0)
    run(timer, 5)
    run(timer, 6, car_fresh=False)
    self.assertIsNone(run(timer, 7.5, car_fresh=False))
    # New episode begins at 8; qualification far outside its window never latches.
    self.assertIsNone(run(timer, 8, qualifies=False))
    self.assertIsNone(run(timer, 20, qualifies=True))

  def test_resets(self):
    cases = (("standstill", dict(standstill=False), KEY), ("reverse", dict(reverse=True), KEY),
             ("stale", dict(car_fresh=False), KEY), ("disabled", dict(enabled=False), KEY),
             ("drive", dict(drive_key=KEY2), KEY2), ("no drive", dict(drive_key=None), KEY2))
    for name, change, after in cases:
      with self.subTest(name):
        timer = LightStopTimer()
        run(timer, 0)
        self.assertEqual(run(timer, 5), 5)
        quiet = dict(qualifies=False, hard_ok=False)
        if name == "stale":
          self.assertEqual(run(timer, 5.5, **change), 5)  # grace holds the clock
          self.assertIsNone(run(timer, 6.6, **change, **quiet))
        else:
          self.assertIsNone(run(timer, 6, **change, **quiet))
        # Everything is fresh again from 7; the old clock would read 8 or more by 8.
        self.assertIsNone(run(timer, 7, drive_key=after, qualifies=False))
        self.assertIsNone(run(timer, 7.5, drive_key=after, qualifies=False))
        # Qualifying within 4 s of the new standstill (7 s, or 6 s when the key itself changed) counts from its start.
        self.assertEqual(run(timer, 9, drive_key=after), 3 if name == "drive" else 2)

  def test_backwards_clock_restarts(self):
    timer = LightStopTimer()
    run(timer, 100)
    self.assertEqual(run(timer, 110), 10)
    self.assertIsNone(run(timer, 50))
    self.assertEqual(run(timer, 52), 2)

  def test_format_clock(self):
    self.assertEqual([format_clock(s) for s in (1, 7, 59, 60, 65, 723)], ["0:01", "0:07", "0:59", "1:00", "1:05", "12:03"])

  def test_colours(self):
    self.assertEqual(clock_color(1), WHITE)
    self.assertEqual(clock_color(29), WHITE)
    self.assertEqual(clock_color(30), AMBER)
    self.assertEqual(clock_color(90), AMBER)
    self.assertEqual(clock_color(91), RED)

  def test_sizes(self):
    self.assertEqual(pill_size("compact"), (120, 44))
    self.assertEqual(pill_position("compact"), (88, 190))
    self.assertEqual(pill_position("large", 2160), (990, 440))
    self.assertEqual(pill_position("large", 1000)[0], 410)
    self.assertGreater(pill_size("large")[0], pill_size("compact")[0])
    self.assertLess(pill_position("large")[1] + pill_size("large")[1], 520)

  def test_compact_clears_default_wheel(self):
    x, y = pill_position("compact")
    self.assertGreaterEqual(x, 77)


class GateTests(unittest.TestCase):
  def test_force_stop_qualifies(self):
    self.assertTrue(light_stop_qualifies(gate(), True))

  def test_cem_stop_qualifies_without_force_stop(self):
    self.assertFalse(light_stop_qualifies(gate(force_stop=False), True))
    self.assertTrue(light_stop_qualifies(gate(force_stop=False), True, cem_stop=True))

  def test_gears(self):
    self.assertFalse(light_stop_qualifies(gate(), False))  # park, neutral, reverse

  def test_blockers(self):
    for name, change in (("lead", dict(lead_detected=True)), ("traffic", dict(traffic_mode=True)),
                         ("full alert", dict(alert_full=True)), ("overridden", dict(longitudinal_overridden=True)),
                         ("inactive", dict(longitudinal_active=False)), ("preview", dict(visual_preview=object()))):
      with self.subTest(name):
        self.assertFalse(light_stop_qualifies(gate(**change), True, cem_stop=True))

  def test_hard_ok(self):
    self.assertTrue(light_stop_hard_ok(True, True, False, False))
    for args in ((False, True, False, False), (True, False, False, False), (True, True, True, False), (True, True, False, True)):
      self.assertFalse(light_stop_hard_ok(*args))


if __name__ == "__main__":
  unittest.main()
