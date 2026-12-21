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
  # at 18 m/s the road load is ~0.09, so plan accel -0.35 is force ~-0.26 (coast) and -0.5 is force ~-0.41 (brake)
  lon = accord()
  assert run(lon, [-0.35] * 30)[-1][3] is False
  lon = accord()
  assert run(lon, [-0.5] * 30)[-1][3] is True


def test_the_first_touch_ramps_in_over_the_soft_start_time():
  lon = accord()
  run(lon, [0.0] * 20)
  frames = run(lon, [-0.5] * 60)
  braking = [f for f in frames if f[3]]
  assert braking, "the brake request must turn on"
  assert braking[0][0] > -0.1                            # starts near zero, not at the request
  by_t = {round(i * DT, 3): f[0] for i, f in enumerate(braking)}
  half = by_t[round(int(LEAD_SOFT_START_S / 2 / DT) * DT, 3)]
  assert -0.35 < half < -0.15                            # about half of the request half way through the ramp
  assert braking[int(LEAD_SOFT_START_S / DT) + 5][0] <= -0.45   # at the request after the ramp
  accels = [f[0] for f in braking[:int(LEAD_SOFT_START_S / DT) + 3]]
  assert all(y <= x + 1e-9 for x, y in zip(accels, accels[1:]))   # never softer once it got harder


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


def test_a_cruise_plan_with_a_lead_present_uses_the_lead_band():
  # drive_with_load_caller tags a cruise plan with a lead "cruise_shaped" (the lead shapers lowered it after the source was
  # picked): it is a lead-following plan, so it coasts at the glide gas and brakes like a lead0 plan
  lon = accord(source="cruise_shaped")
  accel, gas, force, braking = run(lon, [0.0] * 150)[-1]
  assert lon.dwl_mode == MODE_GLIDE and lon.lead_follow_active and not braking and gas == GLIDE_GAS
  lon = accord(source="cruise_shaped")
  assert run(lon, [-0.5] * 30)[-1][3] is True
  lon = accord(source="cruise_shaped")
  assert run(lon, [0.4] * 30)[-1][1] > GLIDE_GAS and lon.dwl_mode == MODE_LOAD


def test_a_cruise_plan_that_should_stop_stays_stock():
  # "cruise_stop": the stop candidate the planner tags cruise. Never the lead band (its glide and first-touch ramp), never DWL
  for source in ("cruise_stop", "cruise", "e2e", None):
    lon = accord(source=source)
    run(lon, [-0.1] * 20)
    assert not lon.lead_follow_active and lon.dwl_mode == MODE_PASS
