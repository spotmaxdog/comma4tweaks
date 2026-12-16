"""Stoplight count-up clock: state machine, formatting and colours."""

import unittest

from openpilot.starpilot.ui.onroad_light_stop_timer import (AMBER, RED, WHITE, LightStopTimer, clock_color,
                                                            format_clock, pill_position, pill_size)

S = 1_000_000_000
KEY = (1, 1)


def run(timer, second, **overrides):
  args = dict(drive_key=KEY, car_fresh=True, standstill=True, reverse=False, qualifies=True, enabled=True)
  args.update(overrides)
  return timer.step(second * S, **args)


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

  def test_latches_through_flicker_and_lead(self):
    timer = LightStopTimer()
    run(timer, 0)
    self.assertEqual(run(timer, 2), 2)
    self.assertEqual(run(timer, 3, qualifies=False), 3)
    self.assertEqual(run(timer, 9, qualifies=False), 9)

  def test_resets(self):
    for name, change in (("standstill", dict(standstill=False)), ("reverse", dict(reverse=True)),
                         ("stale", dict(car_fresh=False)), ("disabled", dict(enabled=False)),
                         ("drive", dict(drive_key=(1, 2))), ("no drive", dict(drive_key=None))):
      with self.subTest(name):
        timer = LightStopTimer()
        run(timer, 0)
        self.assertEqual(run(timer, 5), 5)
        self.assertIsNone(run(timer, 6, **change))
        # A new standstill starts at second 7; qualification then latches it.
        self.assertIsNone(run(timer, 7, qualifies=False))
        self.assertIsNone(run(timer, 20, qualifies=False))
        self.assertEqual(run(timer, 22), 15)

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
    self.assertEqual(pill_position("compact"), (18, 190))
    self.assertGreater(pill_size("large")[0], pill_size("compact")[0])
    self.assertLess(pill_position("large")[1] + pill_size("large")[1], 520)


if __name__ == "__main__":
  unittest.main()
