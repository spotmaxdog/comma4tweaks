"""Bosch-A Accord stop latch + hybrid creep floor (extension.transition / stopping_output). Static tests, not road evidence.

Incident shape: route 7 event 1, stopping at 648.85 (v 0.295), back to pid at 648.95 (v 0.329) with the plan still braking.
"""
from types import SimpleNamespace
import unittest

from opendbc.car import structs
from opendbc.car.honda.values import CAR, HondaFlags
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.starpilot.longitudinal import extension as ext

LIMITS = (-3.5, 2.0)


def honda_cp(fingerprint=CAR.HONDA_ACCORD, hybrid=True, radar=True, op_long=True):
  cp = structs.CarParams()
  cp.brand = "honda"
  cp.carFingerprint = fingerprint
  cp.openpilotLongitudinalControl = op_long
  cp.radarUnavailable = not radar
  cp.flags = HondaFlags.BOSCH.value | (HondaFlags.HYBRID.value if hybrid else 0)
  cp.stopAccel = -2.0
  cp.longitudinalTuning.kiBP = [0.0]
  cp.longitudinalTuning.kiV = [0.0]
  return cp


def cs(v, a=0.0, brake=False, gas=False, standstill=None):
  standstill = v < 0.01 if standstill is None else standstill
  return SimpleNamespace(vEgo=v, aEgo=a, brakePressed=brake, gasPressed=gas, standstill=standstill,
                         canValid=True, canTimeout=False, cruiseState=SimpleNamespace(standstill=False))


# (vEgo, aTarget, shouldStop): the plan released to ~0 in pid (648.78: aTarget +0.02, the ramp then began at -0.006), a 0.1 s
# shouldStop, then v back above 0.3 with the plan still braking.
EVENT1 = ([(0.30, -0.006, False)] * 5 + [(0.295, -0.20, True)] * 5 + [(0.329, -0.10, False)] * 10 +
          [(0.31, -0.15, False)] * 10)


def run(controller, rows):
  trace = []
  for v, target, stop in rows:
    out = controller.update(True, cs(v), target, stop, LIMITS)
    trace.append((controller.long_control_state, float(out)))
  return trace


class TestGate(unittest.TestCase):
  def test_gate(self):
    self.assertTrue(ext.bosch_a_accord(honda_cp()))
    self.assertTrue(ext.bosch_a_accord_hybrid(honda_cp()))
    self.assertTrue(ext.bosch_a_accord(honda_cp(hybrid=False)))
    self.assertFalse(ext.bosch_a_accord_hybrid(honda_cp(hybrid=False)))
    for cp in (honda_cp(radar=False), honda_cp(op_long=False), honda_cp(CAR.HONDA_CIVIC_BOSCH),
               honda_cp(CAR.HONDA_CRV_5G), structs.CarParams(), None):
      self.assertFalse(ext.bosch_a_accord(cp))
      self.assertFalse(ext.bosch_a_accord_hybrid(cp))

  def test_flags_reach_the_controller(self):
    controller = LongControl(honda_cp())
    self.assertTrue(controller.extension.bosch_a_stop_latch)
    self.assertTrue(controller.extension.bosch_a_creep_floor)


class TestIncident(unittest.TestCase):
  def test_route7_event1_stays_stopping_and_brakes(self):
    trace = run(LongControl(honda_cp()), EVENT1)
    states = [s for s, _ in trace]
    self.assertEqual(states[:5], [LongCtrlState.pid] * 5)
    self.assertEqual(states[5:], [LongCtrlState.stopping] * (len(EVENT1) - 5))
    for state, out in trace[5:]:
      self.assertLessEqual(out, ext.STOP_CREEP_FLOOR + 1e-9)
    # the ramp keeps deepening from the floor
    self.assertLess(trace[-1][1], trace[5][1])

  def test_native_exits_without_the_latch(self):
    # same rows on a non-Bosch-A Accord: the native 0.1 s stopping and the exit to pid (the incident)
    trace = run(LongControl(honda_cp(radar=False)), EVENT1)
    self.assertEqual(trace[5][0], LongCtrlState.stopping)
    self.assertEqual(trace[10][0], LongCtrlState.pid)
    self.assertGreater(trace[5][1], -0.1)  # ramp starts near zero

  def test_non_hybrid_latches_without_floor(self):
    trace = run(LongControl(honda_cp(hybrid=False)), EVENT1)
    self.assertTrue(all(s == LongCtrlState.stopping for s, _ in trace[5:]))
    self.assertGreater(trace[5][1], -0.1)

  def test_floor_only_while_rolling_then_ramp_to_stop_accel(self):
    controller = LongControl(honda_cp())
    controller.update(True, cs(0.2), -0.3, True, LIMITS)
    self.assertLessEqual(controller.last_output_accel, ext.STOP_CREEP_FLOOR)
    previous = float(controller.last_output_accel)
    for _ in range(int(3.0 / DT_CTRL / 0.3 * 2)):
      out = float(controller.update(True, cs(0.0), -0.3, True, LIMITS))
      self.assertLessEqual(out, previous + 1e-9)
      previous = out
    self.assertAlmostEqual(previous, -2.0, places=2)
    # at a standstill with the floor off, a fresh stop ramps from the native start (no floor)
    controller = LongControl(honda_cp())
    out = float(controller.update(True, cs(0.0), -0.3, True, LIMITS))
    self.assertAlmostEqual(out, -0.3 * DT_CTRL)


class TestRelease(unittest.TestCase):
  def stopped(self, cp=None):
    controller = LongControl(cp or honda_cp())
    for _ in range(20):
      controller.update(True, cs(0.0), -0.5, True, LIMITS)
    self.assertEqual(controller.long_control_state, LongCtrlState.stopping)
    return controller

  def test_pull_away_releases_same_frame(self):
    for target in (0.0, 0.05, 0.5):
      controller = self.stopped()
      controller.update(True, cs(0.0), target, False, LIMITS)
      self.assertEqual(controller.long_control_state, LongCtrlState.pid)

  def test_rolling_pull_away_releases(self):
    controller = self.stopped()
    controller.update(True, cs(0.4), 0.3, False, LIMITS)
    self.assertEqual(controller.long_control_state, LongCtrlState.pid)

  def test_held_only_while_plan_brakes_then_first_positive_releases(self):
    controller = self.stopped()
    controller.update(True, cs(0.0), -0.125, False, LIMITS)  # r5 412.75 shape
    self.assertEqual(controller.long_control_state, LongCtrlState.stopping)
    controller.update(True, cs(0.0), 0.02, False, LIMITS)
    self.assertEqual(controller.long_control_state, LongCtrlState.pid)

  def test_other_exits(self):
    # (a pressed brake already keeps the native state machine in stopping)
    for state in (cs(0.2, gas=True), cs(ext.STOP_LATCH_V)):
      controller = self.stopped()
      controller.update(True, state, -0.3, False, LIMITS)
      self.assertNotEqual(controller.long_control_state, LongCtrlState.stopping)
    controller = self.stopped()
    controller.update(False, cs(0.2), -0.3, False, LIMITS)
    self.assertEqual(controller.long_control_state, LongCtrlState.off)


class TestOtherCarsUnchanged(unittest.TestCase):
  ROWS = EVENT1 + [(0.0, -0.5, True)] * 20 + [(0.0, -0.1, False)] * 3 + [(0.5, 0.3, False)] * 5

  def test_trace_matches_with_the_new_paths_off(self):
    for cp in (honda_cp(radar=False), honda_cp(CAR.HONDA_CIVIC_BOSCH), honda_cp(CAR.HONDA_CRV_5G),
               honda_cp(CAR.HONDA_CRV_HYBRID), honda_cp(op_long=False)):
      controller = LongControl(cp)
      if controller.extension is not None:
        self.assertFalse(controller.extension.bosch_a_stop_latch)
        self.assertFalse(controller.extension.bosch_a_creep_floor)
      reference = LongControl(cp)
      if reference.extension is not None:
        # force the new branches off: any difference would come from the change
        reference.extension.bosch_a_stop_latch = False
        reference.extension.bosch_a_creep_floor = False
      self.assertEqual(run(controller, self.ROWS), run(reference, self.ROWS))

  def test_default_car_has_no_extension(self):
    cp = structs.CarParams()
    cp.longitudinalTuning.kiBP = [0.0]
    cp.longitudinalTuning.kiV = [0.1]
    self.assertIsNone(LongControl(cp).extension)


if __name__ == "__main__":
  unittest.main()
