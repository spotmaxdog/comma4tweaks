"""Bosch-A Accord standstill auto-resume window, closed loop: selfdrived's CarEvents (the authority, resumeRequired) ->
LongitudinalContext.resume_required -> LongControl (extension.py hold) -> the card's BoschLongitudinal and ACC_CONTROL.
Static tests with a toy plant (the car moves LAUNCH_DELAY_S after a positive command), not road evidence."""
from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda import hondacan
from opendbc.car.honda.bosch_creep_approach import ARM_V
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.bosch_resume_window import RESUME_WINDOW_S
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams, CruiseButtons, HondaFlags
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.starpilot.longitudinal.extension import STOP_CREEP_FLOOR, LongitudinalContext
from openpilot.starpilot.longitudinal.inputs import LongitudinalInputs

EventName = log.OnroadEvent.EventName
ButtonType = structs.CarState.ButtonEvent.Type
LIMITS = (-3.5, 2.0)
LAUNCH_DELAY_S = 1.0  # Bosch-A: 0.9-1.7 s from the standstill release to motion
STOP = (-0.5, True)   # plan (aTarget, shouldStop) behind the stopped lead
GO = (1.0, False)     # the lead departs / the light turns green


def honda(identity=CAR.HONDA_ACCORD, hybrid=True):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  if hybrid:
    cp.flags |= HondaFlags.HYBRID.value
  return cp


class FakePacker:
  def make_can_msg(self, name, bus, values):
    return name, dict(values)


class Sim:
  """One 100 Hz frame: selfdrived (CarEvents) -> controlsd (LongControl) -> card (BoschLongitudinal every other frame)."""
  def __init__(self, cp, use_events=True):
    self.cp = cp
    self.events = CarEvents(cp)
    self.loc = LongControl(cp)
    self.card = BoschLongitudinal(cp, CarControllerParams(cp))
    self.use_events = use_events
    self.cc = structs.CarControl()
    self.cs_prev = structs.CarState()
    self.v = 0.0
    self.go_s = 0.0
    self.frame = 0
    self.stopping_counter = 0
    self.acc = None
    self.alert = False
    self.out = 0.0

  def step(self, plan, *, active=True, gas=False, brake=False, res=False):
    a_target, should_stop = plan
    cs = structs.CarState(vEgo=self.v, aEgo=0.0, standstill=self.v < 1e-5, gasPressed=gas, brakePressed=brake,
                          canValid=True, gearShifter=structs.CarState.GearShifter.drive)
    cs.cruiseState.available = True
    cs.cruiseState.enabled = active
    if res:
      cs.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)]
    names = self.events.update(cs, self.cs_prev, self.cc).names
    self.alert = EventName.resumeRequired in names
    long_active = active and not gas and not brake
    context = LongitudinalContext(resume_required=self.alert and self.use_events)
    self.out = float(self.loc.update(long_active, cs, a_target, should_stop, LIMITS, context=context))
    self.cc = structs.CarControl(enabled=active, longActive=long_active)
    self.cc.actuators.longControlState = self.loc.long_control_state
    self.cc.actuators.accel = self.out
    if self.frame % 2 == 0:
      card_cs = SimpleNamespace(out=cs, cruise_buttons=CruiseButtons.RES_ACCEL if res else 0)
      accel, gas_cmd, force, braking = self.card.update(self.cc, card_cs, self.out)
      stopping = self.loc.long_control_state == LongCtrlState.stopping
      self.stopping_counter = self.stopping_counter + 1 if stopping else 0
      self.acc = dict(hondacan.create_acc_commands(FakePacker(), SimpleNamespace(pt=0), active, long_active, accel,
                                                   gas_cmd, self.stopping_counter, self.cp, gas_force=force,
                                                   braking=braking))["ACC_CONTROL"]
    self.frame += 1
    self.cs_prev = cs
    # toy plant: a positive command moves the car after LAUNCH_DELAY_S; the driver's gas moves it at once
    self.go_s = self.go_s + DT_CTRL if (self.out > 0.0 and long_active) else 0.0
    if gas:
      self.v += 1.0 * DT_CTRL
    elif long_active and self.go_s > LAUNCH_DELAY_S:
      self.v += self.out * DT_CTRL
    elif self.out < 0.0 or not long_active:
      self.v = max(0.0, self.v + min(self.out, 0.0) * DT_CTRL)

  def run(self, plan, seconds, **kw):
    for _ in range(int(round(seconds / DT_CTRL))):
      self.step(plan, **kw)

  def hold_ok(self):
    # held: stopping, standstill not released, brake requested, no gas
    return (self.loc.long_control_state == LongCtrlState.stopping and self.acc["STANDSTILL"] == 1 and
            self.acc["STANDSTILL_RELEASE"] == 0 and self.acc["BRAKE_REQUEST"] == 1 and
            self.acc["GAS_COMMAND"] == -30000 and self.out <= 0.0)


class Base(unittest.TestCase):
  def setUp(self):
    self.addCleanup(setattr, CarControllerParams, 'BOSCH_GAS_LOOKUP_V', list(CarControllerParams.BOSCH_GAS_LOOKUP_V))


class TestResumeWindow(Base):
  def test_lead_departs_at_7p9s_auto_resumes(self):
    sim = Sim(honda())
    sim.run(STOP, 7.9)
    self.assertTrue(sim.hold_ok())
    sim.run(GO, 3.0)
    self.assertGreater(sim.v, 0.5)
    self.assertEqual(sim.loc.long_control_state, LongCtrlState.pid)
    self.assertFalse(sim.alert)

  def test_lead_departs_at_8p1s_holds_with_the_alert_and_no_gas(self):
    sim = Sim(honda())
    sim.run(STOP, 8.1)
    self.assertTrue(sim.alert)
    for _ in range(int(5.0 / DT_CTRL)):
      sim.step(GO)
      self.assertTrue(sim.alert)
      self.assertTrue(sim.hold_ok())
    self.assertEqual(sim.v, 0.0)

  def test_boundary(self):
    # CarEvents reads controlsd's previous-frame state, so the window starts on the second engaged frame
    sim = Sim(honda())
    sim.step(STOP)
    sim.run(STOP, RESUME_WINDOW_S - DT_CTRL)
    self.assertFalse(sim.alert)
    sim.step(STOP)
    self.assertTrue(sim.alert)

  def test_long_hold_keeps_the_brake_request(self):
    sim = Sim(honda())
    sim.run(STOP, 8.1)
    for _ in range(int(120.0 / DT_CTRL)):
      sim.step(GO)
      self.assertTrue(sim.hold_ok())
    self.assertLessEqual(sim.out, sim.cp.stopAccel + 1e-9)
    self.assertEqual(sim.v, 0.0)

  def test_res_resumes_and_disarms_the_creep_gates(self):
    sim = Sim(honda())
    sim.run(STOP, 8.1)
    sim.run(GO, 10.0)
    sim.run(GO, 0.1, res=True)  # a 0.1 s press (the card samples the button level every other frame)
    self.assertFalse(sim.alert)
    self.assertNotEqual(sim.loc.long_control_state, LongCtrlState.stopping)
    self.assertTrue(sim.loc.extension.creep_approach.driver_launch)
    self.assertTrue(sim.card.creep_approach.driver_launch)
    sim.run(GO, LAUNCH_DELAY_S + 0.2)
    self.assertGreater(sim.v, 0.0)
    # the route 7 832.2 s launch shape: the plan dips back to a mild brake at a crawl; neither creep path adds brake
    for _ in range(20):
      sim.step((-0.2, False))
      self.assertGreater(sim.out, STOP_CREEP_FLOOR)
      self.assertEqual(sim.card.creep_ff, 0.0)
    sim.run(GO, 3.0)
    self.assertGreater(sim.v, ARM_V)
    self.assertFalse(sim.loc.extension.creep_approach.driver_launch)
    self.assertFalse(sim.card.creep_approach.driver_launch)

  def test_automatic_launch_keeps_the_creep_gates_armed(self):
    sim = Sim(honda())
    sim.run(STOP, 5.0)
    sim.run(GO, LAUNCH_DELAY_S + 0.2)
    self.assertFalse(sim.loc.extension.creep_approach.driver_launch)
    self.assertFalse(sim.card.creep_approach.driver_launch)
    sim.step((-0.2, False))
    self.assertTrue(sim.loc.extension.creep_floor_allowed)

  def test_gas_press_resumes(self):
    sim = Sim(honda())
    sim.run(STOP, 8.1)
    sim.run(GO, 2.0)
    sim.run(GO, 0.5, gas=True)
    self.assertFalse(sim.alert)
    self.assertTrue(sim.loc.extension.creep_approach.driver_launch)
    self.assertTrue(sim.card.creep_approach.driver_launch)
    sim.run(GO, 0.5)
    self.assertFalse(sim.alert)
    self.assertEqual(sim.loc.long_control_state, LongCtrlState.pid)
    self.assertGreater(sim.out, 0.0)

  def test_disengage_and_reengage_restarts_the_window_without_a_disarm(self):
    sim = Sim(honda())
    sim.run(STOP, 8.1)
    self.assertTrue(sim.alert)
    sim.run(STOP, 0.5, active=False, brake=True)
    self.assertFalse(sim.alert)
    self.assertFalse(sim.loc.extension.creep_approach.driver_launch)
    self.assertFalse(sim.card.creep_approach.driver_launch)
    sim.run(STOP, 7.5)
    self.assertFalse(sim.alert)
    sim.run(GO, 3.0)
    self.assertGreater(sim.v, 0.5)

  def test_brief_stops_behave_exactly_as_before(self):
    # the hold changes nothing while resumeRequired is down: same outputs with and without the event path
    rows = [STOP] * 300 + [GO] * 200 + [STOP] * 700 + [GO] * 300
    with_window, without = Sim(honda()), Sim(honda(), use_events=False)
    for plan in rows:
      with_window.step(plan)
      without.step(plan)
      self.assertFalse(with_window.alert)
      self.assertEqual(with_window.out, without.out)
      self.assertEqual(with_window.acc, without.acc)


class TestOtherCars(Base):
  def test_other_cars_have_no_window(self):
    for identity, hybrid in ((CAR.HONDA_CIVIC_BOSCH, False), (CAR.HONDA_CRV_5G, False)):
      sim = Sim(honda(identity, hybrid))
      self.assertIsNone(sim.events.resume_window)
      self.assertIsNone(sim.card.resume_window)
      sim.run(STOP, 8.1)
      self.assertFalse(sim.alert)
      sim.run(GO, 0.2)
      self.assertNotEqual(sim.loc.long_control_state, LongCtrlState.stopping)

  def test_other_cars_ignore_the_context_flag(self):
    for identity in (CAR.HONDA_CIVIC_BOSCH, CAR.HONDA_CRV_5G):
      cp = honda(identity, hybrid=False)
      a, b = LongControl(cp), LongControl(cp)
      cs = structs.CarState(vEgo=0.0, standstill=True, canValid=True)
      for plan in [STOP] * 900 + [GO] * 100:
        out_a = a.update(True, cs, *plan, LIMITS, context=LongitudinalContext(resume_required=True))
        out_b = b.update(True, cs, *plan, LIMITS)
        self.assertEqual(out_a, out_b)
        self.assertEqual(a.long_control_state, b.long_control_state)


class TestInputs(Base):
  def test_context_reads_the_event_on_the_accord_only(self):
    events = [SimpleNamespace(name=EventName.resumeRequired)]
    sm = {'onroadEvents': events}
    accord = LongitudinalInputs(honda(), None, lambda: sm)
    self.assertTrue(accord.bosch_a_resume_hold)
    self.assertTrue(accord._resume_required())
    events.clear()
    self.assertFalse(accord._resume_required())
    self.assertFalse(LongitudinalInputs(honda(CAR.HONDA_CIVIC_BOSCH, False), None, lambda: sm).bosch_a_resume_hold)


if __name__ == "__main__":
  unittest.main()
