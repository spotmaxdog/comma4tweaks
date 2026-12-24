"""The Accord's set speed correction: the car gate, and Drive with Load's band around the speed the planner holds."""
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda.bosch_lead_hold import FollowLead
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.set_speed import ACCORD_HYBRID_SET_SPEED_FACTOR as FACTOR, set_speed_factor
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags

MPH = 0.44704


def params(candidate=CAR.HONDA_ACCORD, hybrid=True, long=True, flags=0):
  cp = CarInterface.get_params(candidate, gen_empty_fingerprint(), [], True, False, False)
  cp.openpilotLongitudinalControl = long
  cp.flags = int((cp.flags | HondaFlags.HYBRID if hybrid else cp.flags & ~HondaFlags.HYBRID) | flags)
  return cp


def test_only_the_measured_car_is_corrected():
  assert set_speed_factor(params()) == FACTOR
  for cp in (params(hybrid=False), params(long=False), params(flags=HondaFlags.BOSCH_ALT_RADAR), params(CAR.HONDA_CIVIC_BOSCH),
             SimpleNamespace(), None):
    assert set_speed_factor(cp) == 1.0


def band_center(cp, set_mph):
  lon = BoschLongitudinal(cp, CarControllerParams(cp))
  lon.set_dwl(True)
  lon.set_plan_source("cruise")
  seen = []
  update = lon.dwl.update
  lon.dwl.update = lambda force, v_ego, v_set, *args, **kwargs: (seen.append(v_set), update(force, v_ego, v_set, *args, **kwargs))[1]
  cc = structs.CarControl(longActive=True)
  cc.actuators.longControlState = "pid"
  cc.hudControl.setSpeed = set_mph * MPH
  lon.update(cc, SimpleNamespace(out=SimpleNamespace(vEgo=set_mph * MPH, aEgo=0.0, gasPressed=False, brakePressed=False,
                                                     standstill=False)), 0.0)
  return seen[-1], cc.hudControl.setSpeed


def test_the_car_side_band_is_around_the_corrected_set_speed():
  center, shown = band_center(params(), 85)
  assert abs(center - 85 * MPH * FACTOR) < 1e-3
  assert abs(shown - 85 * MPH) < 1e-3  # the number sent to the dash is the driver's
  assert abs(band_center(params(hybrid=False), 85)[0] - 85 * MPH) < 1e-3


def test_the_steady_gas_behind_a_lead_uses_the_same_corrected_set_speed():
  # its speed band is around the lead's speed or the set speed, the lower one: uncorrected it would sit 2 mph under the planner's
  for hybrid, factor in ((True, FACTOR), (False, 1.0)):
    cp = params(hybrid=hybrid)
    lon = BoschLongitudinal(cp, CarControllerParams(cp))
    lon.set_dwl(True)
    lon.set_plan_source("lead0")
    lon.set_follow_lead(FollowLead(60.0, 35.0, 0.0, float("inf"), 0.0))
    seen, update = [], lon.lead_hold.update
    lon.lead_hold.update = lambda plan, v_ego, v_set, *args: (seen.append(v_set), update(plan, v_ego, v_set, *args))[1]
    cc = structs.CarControl(longActive=True)
    cc.actuators.longControlState = "pid"
    cc.hudControl.setSpeed = 75 * MPH
    lon.update(cc, SimpleNamespace(out=SimpleNamespace(vEgo=33.0, aEgo=0.0, gasPressed=False, brakePressed=False,
                                                       standstill=False)), 0.0)
    assert len(seen) == 1 and abs(seen[0] - 75 * MPH * factor) < 1e-3
