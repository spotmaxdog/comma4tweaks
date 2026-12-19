"""Lead-following coast band and first-touch brake ramp through the real BoschLongitudinal (Accord, Drive with Load on)."""
from types import SimpleNamespace

from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.honda.bosch_dwl import GLIDE_GAS, LEAD_SOFT_START_S, MODE_GLIDE, MODE_LOAD, MODE_PASS
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams

DT = 2 * DT_CTRL
V = 18.0


def accord(source="lead0", dwl=True):
  cp = CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)
  lon = BoschLongitudinal(cp, CarControllerParams(cp))
  lon.set_dwl(dwl)
  lon.set_plan_source(source)
  return lon


def frame(state="pid", v=V, gas=False, brake=False):
  cc = structs.CarControl(longActive=True)
  cc.actuators.longControlState = state
  cc.hudControl.setSpeed = 26.0
  return cc, SimpleNamespace(out=SimpleNamespace(vEgo=v, aEgo=0.0, gasPressed=gas, brakePressed=brake, standstill=False))


def run(lon, accels, **kw):
  cc, cs = frame(**kw)
  return [lon.update(cc, cs, a) for a in accels]


def test_a_lead_plan_near_zero_coasts_at_the_glide_gas():
  lon = accord()
  out = run(lon, [0.0] * 150)  # 3 s: the gas ramps down to the glide gas
  accel, gas, force, braking = out[-1]
  assert lon.dwl_mode == MODE_GLIDE and lon.lead_follow_active and not braking
  assert gas == GLIDE_GAS


def test_a_cruise_plan_or_dwl_off_does_not_use_the_lead_band():
  for lon in (accord(source="cruise"), accord(source="e2e"), accord(source=None), accord(dwl=False)):
    run(lon, [-0.1] * 10)
    assert not lon.lead_follow_active


def test_a_mild_lead_slowdown_coasts_but_a_real_one_brakes():
  lon = accord()
  assert run(lon, [-0.25] * 30)[-1][3] is False        # between -0.30 and -0.20: coast, no brake request
  lon = accord()
  assert run(lon, [-0.4] * 30)[-1][3] is True          # below -0.30: brake request


def test_the_first_touch_ramps_in_over_the_soft_start_time():
  lon = accord()
  run(lon, [0.0] * 20)
  frames = run(lon, [-0.5] * 40)
  braking = [f for f in frames if f[3]]
  assert braking, "the brake request must turn on"
  first = braking[0][0]
  assert first > -0.1                                    # starts near zero, not at the request
  assert min(f[0] for f in braking) <= -0.45            # but reaches (about) the request
  n = int(LEAD_SOFT_START_S / DT) + 3
  # monotone: never softer after being harder during the ramp
  accels = [f[0] for f in braking[:n]]
  assert all(y <= x + 1e-9 for x, y in zip(accels, accels[1:]))


def test_a_hard_request_is_sent_in_full_with_no_ramp():
  lon = accord()
  run(lon, [0.0] * 20)
  frames = run(lon, [-1.5] * 10)
  braking = [f for f in frames if f[3]]
  assert braking and braking[0][0] <= -1.2


def test_below_min_speed_and_while_stopping_it_is_stock():
  lon = accord()
  assert run(lon, [-0.1] * 5, v=5.0)[-1][3] in (True, False) and not lon.lead_follow_active
  lon = accord()
  run(lon, [-0.1] * 5, state="stopping")
  assert not lon.lead_follow_active and lon.dwl_mode == MODE_PASS


def test_a_driver_press_drops_the_lead_band():
  lon = accord()
  run(lon, [0.0] * 5)
  run(lon, [0.0] * 5, gas=True)
  assert not lon.lead_follow_active
  run(lon, [0.0] * 5, brake=True)
  assert not lon.lead_follow_active


def test_gas_comes_back_above_the_load_threshold():
  lon = accord()
  run(lon, [0.0] * 150)
  out = run(lon, [0.4] * 100)
  assert lon.dwl_mode == MODE_LOAD and out[-1][1] > GLIDE_GAS
