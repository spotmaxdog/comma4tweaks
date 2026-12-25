"""Standstill auto-resume window (bosch_resume_window.py), the creep gate's driver-launch disarm and the card mirror.
Static tests only, not road evidence."""
from types import SimpleNamespace

import pytest

from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.honda import hondacan
from opendbc.car.honda.bosch_creep_approach import ARM_V, LAUNCH_START_S, CreepApproachGate
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.bosch_resume_window import RESUME_WINDOW_S, StandstillResumeWindow, supported
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams, CruiseButtons, HondaFlags


def step(window, n=1, *, active=True, stopping=True, v=0.0, gas=False, res=False):
  resumed = False
  for _ in range(n):
    resumed |= window.update(long_active=active, stopping=stopping, standstill=v < 1e-5, v_ego=v, gas_pressed=gas,
                             resume_pressed=res)
  return resumed


def frames(seconds, dt=DT_CTRL):
  return int(round(seconds / dt))


class TestWindow:
  def test_boundary_at_8s(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(RESUME_WINDOW_S) - 1)
    assert not w.holding
    step(w)
    assert w.holding and w.stopped_s == pytest.approx(RESUME_WINDOW_S)

  @pytest.mark.parametrize("launch_s, holds", [(7.9, False), (8.1, True)])
  def test_launch_command_inside_the_window_is_not_caught_while_the_car_is_still_stationary(self, launch_s, holds):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(launch_s))
    assert w.holding == holds
    # the plan launches: long control leaves stopping (pid) but the car takes ~1 s to move
    step(w, frames(1.5), stopping=False)
    assert w.holding == holds

  @pytest.mark.parametrize('noise', [0., .003, .06])
  def test_a_launch_called_off_before_the_car_moved_does_not_restart_the_window(self, noise):
    # route 00000026--c244d75759 seg 3: 0.05-0.2 s launches at rest let the car try again 14, 17 and 21 s after the stop
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(6.0))
    step(w, frames(0.2), stopping=False, v=noise)
    step(w, frames(1.7))
    assert not w.holding
    step(w, frames(0.2))
    assert w.holding

  def test_a_launch_under_way_at_8s_is_not_caught_but_its_end_at_rest_is(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(7.9))
    step(w, frames(1.0), stopping=False)
    assert not w.holding
    step(w)
    assert w.holding, 'called off after the window: held'
    w.reset()
    step(w, frames(7.9))
    step(w, frames(1.0), stopping=False)
    step(w, frames(0.5), stopping=False, v=0.5)
    step(w, frames(7.9))
    assert not w.holding, 'it drove: a new stop'

  def test_moving_or_disengage_restarts_the_window(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(7.0))
    step(w, v=0.4)  # moved
    step(w, frames(7.0))
    assert not w.holding
    step(w, active=False)
    step(w, frames(7.9))
    assert not w.holding
    step(w, frames(0.1))
    assert w.holding

  def test_hold_lasts_until_the_driver_and_reports_the_resume_once(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(RESUME_WINDOW_S))
    step(w, frames(120.0), stopping=True)
    step(w, frames(1.0), v=0.2)  # rolling under the hold does not end it
    assert w.holding
    assert step(w, res=True)
    assert not w.holding and not step(w, res=True)

  def test_gas_press_is_a_resume(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(RESUME_WINDOW_S))
    # a gas press is a long control override (long_active False), still a resume
    assert step(w, active=False, gas=True)
    assert not w.holding

  def test_brake_disengage_is_not_a_resume(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(RESUME_WINDOW_S))
    assert not step(w, active=False)
    assert not w.holding

  def test_resume_inside_the_window_restarts_it(self):
    w = StandstillResumeWindow(DT_CTRL)
    step(w, frames(6.0))
    assert not step(w, res=True)
    step(w, frames(7.9))
    assert not w.holding

  def test_gate(self):
    def cp(identity=CAR.HONDA_ACCORD, radar=True, op_long=True):
      p = structs.CarParams()
      p.brand = "honda"
      p.carFingerprint = identity
      p.openpilotLongitudinalControl = op_long
      p.radarUnavailable = not radar
      p.flags = HondaFlags.BOSCH.value | HondaFlags.HYBRID.value
      return p
    assert supported(cp())
    for other in (cp(radar=False), cp(op_long=False), cp(CAR.HONDA_CIVIC_BOSCH), cp(CAR.HONDA_CRV_5G),
                  structs.CarParams(), None):
      assert not supported(other)


class TestCreepGate:
  def test_driver_launch_disarms_until_arm_v(self):
    gate = CreepApproachGate()
    assert gate.update(0.0, True)
    gate.disarm_for_launch()
    for v in (0.0, 0.0, 0.1, 0.5, ARM_V):
      assert not gate.update(v, True)
    assert gate.update(ARM_V + 0.01, True)
    assert gate.update(0.4, True)  # a later slowdown is an approach again

  def test_disarm_survives_the_gas_override(self):
    gate = CreepApproachGate()
    gate.disarm_for_launch()
    assert not gate.update(0.0, False)
    assert not gate.update(0.3, True)

  def test_rearms_when_the_launch_stops_short(self):
    gate = CreepApproachGate()
    gate.disarm_for_launch()
    for v in (0.0, 0.2, 0.4, 0.1):
      assert not gate.update(v, True)
    assert gate.update(0.0, True)  # stopped again short of ARM_V
    assert gate.update(0.3, True)

  def test_rearms_when_the_resume_does_not_start_a_launch(self):
    gate = CreepApproachGate()
    gate.disarm_for_launch()
    for _ in range(frames(LAUNCH_START_S) - 1):
      assert not gate.update(0.0, True)
    assert gate.update(0.0, True)
    assert gate.update(0.3, True)


class FakePacker:
  def make_can_msg(self, name, bus, values):
    return name, dict(values)


def accord(identity=CAR.HONDA_ACCORD, hybrid=True):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  if hybrid:
    cp.flags |= HondaFlags.HYBRID.value
  return cp


def card_inputs(v, state, active=True, gas=False, res=False):
  cc = structs.CarControl(longActive=active)
  cc.actuators.longControlState = state
  out = SimpleNamespace(vEgo=v, aEgo=0.0, gasPressed=gas, brakePressed=False, standstill=v < 1e-5)
  return cc, SimpleNamespace(out=out, cruise_buttons=CruiseButtons.RES_ACCEL if res else 0)


class TestCardMirror:
  def test_only_the_bosch_a_accord_hybrid_runs_the_mirror(self):
    assert BoschLongitudinal(accord(), CarControllerParams(accord())).resume_window is not None
    for cp in (accord(hybrid=False), accord(CAR.HONDA_CIVIC_BOSCH)):
      assert BoschLongitudinal(cp, CarControllerParams(cp)).resume_window is None

  def run(self, owner, seconds, v, state, accel, **kw):
    out = None
    for _ in range(frames(seconds, 2 * DT_CTRL)):
      cc, cs = card_inputs(v, state, **kw)
      out = owner.update(cc, cs, accel)
    return out

  def test_long_hold_keeps_the_brake_request_and_no_gas(self):
    cp = accord()
    owner = BoschLongitudinal(cp, CarControllerParams(cp))
    counter = 0
    for _ in range(frames(120.0, 2 * DT_CTRL)):
      cc, cs = card_inputs(0.0, "stopping")
      accel, gas, force, braking = owner.update(cc, cs, -2.0)
      counter += 1
      msgs = dict(hondacan.create_acc_commands(FakePacker(), SimpleNamespace(pt=0), True, True, accel, gas, counter, cp,
                                               gas_force=force, braking=braking))
      acc = msgs["ACC_CONTROL"]
      assert acc["STANDSTILL"] == 1 and acc["STANDSTILL_RELEASE"] == 0
      assert acc["BRAKE_REQUEST"] == 1 and acc["GAS_COMMAND"] == -30000 and acc["ACCEL_COMMAND"] <= -2.0

  def test_res_out_of_a_hold_disarms_the_creep_feedforward(self):
    cp = accord()
    owner = BoschLongitudinal(cp, CarControllerParams(cp))
    self.run(owner, RESUME_WINDOW_S + 0.1, 0.0, "stopping", -2.0)
    assert owner.resume_window.holding
    self.run(owner, 2 * DT_CTRL, 0.0, "stopping", -2.0, res=True)
    assert owner.creep_approach.driver_launch
    # the launch: the plan dips back below CREEP_FF_TARGET_MAX at a crawl (route 7 832.2 s shape), no feedforward
    self.run(owner, 0.2, 0.1, "pid", -0.04)
    assert owner.creep_ff == 0.0

  def test_automatic_launch_inside_the_window_keeps_the_feedforward(self):
    cp = accord()
    owner = BoschLongitudinal(cp, CarControllerParams(cp))
    self.run(owner, RESUME_WINDOW_S - 0.1, 0.0, "stopping", -2.0)
    self.run(owner, 0.2, 0.1, "pid", -0.2)
    assert owner.creep_ff < 0.0

  def test_res_held_across_frames_is_one_press(self):
    cp = accord()
    owner = BoschLongitudinal(cp, CarControllerParams(cp))
    self.run(owner, RESUME_WINDOW_S + 0.1, 0.0, "stopping", -2.0)
    self.run(owner, 0.5, 0.0, "stopping", -2.0, res=True)
    assert not owner.resume_window.holding and owner.creep_approach.driver_launch
