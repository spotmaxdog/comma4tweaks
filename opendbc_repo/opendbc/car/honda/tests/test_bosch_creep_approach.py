"""CreepApproachGate: armed whenever long control is engaged (owner: a delayed launch over a missed crawl)."""
from opendbc.car.honda.bosch_creep_approach import ARM_V, DISARM_V, CreepApproachGate


def test_armed_through_an_approach_crawl_and_a_creep_off():
  gate = CreepApproachGate()
  # approach at speed, crawl, standstill, creep off again: braking stays allowed throughout
  for v in (9.0, 4.0, 1.0, 0.45, 0.3, 0.1, 0.0, 0.0, 0.06, 0.12, 0.8, 0.5, 0.2):
    assert gate.update(v, True)


def test_inching_restart_that_must_stop_again_is_covered():
  gate = CreepApproachGate()
  for v in (0.0, 0.2, 0.5, DISARM_V + 0.01, ARM_V - 0.01):
    assert gate.update(v, True)


def test_disengaged_is_never_armed_and_reengage_rearms():
  gate = CreepApproachGate()
  assert gate.update(0.45, True)
  assert not gate.update(0.45, False)
  assert gate.update(0.45, True)
  gate.reset()
  assert not gate.armed
