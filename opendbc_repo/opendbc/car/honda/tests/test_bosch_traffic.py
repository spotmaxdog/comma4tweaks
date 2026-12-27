"""The Traffic personality in the real BoschLongitudinal (Accord, Drive with Load on): no steady hold behind a lead, a quicker gas."""
import numpy as np

from opendbc.car.honda.bosch_dwl import GLIDE_GAS, GLIDE_GAS_RAMP, MODE_HOLD, MODE_LOAD
from opendbc.car.honda.bosch_longitudinal import TRAFFIC_GAS_DOWN, TRAFFIC_GAS_UP
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, frame
from opendbc.car.honda.tests.test_bosch_lead_hold import V, car, drive, held, lead


def gases(lon, accel, s, who=None, v=V):
  return [drive(lon, accel, who or lead(v=v), DT, v=v)[1] for _ in range(round(s / DT))]


def test_off_by_default_and_then_nothing_changes():
  a, b = held(), held()
  assert a.traffic is False
  b.set_traffic(False)
  for accel in (0.05, 0.3, 0.8, 0.0, -0.1, -0.5, 0.2):
    for _ in range(40):
      assert drive(a, accel) == drive(b, accel)


def test_no_hold_and_the_plan_reaches_the_gas():
  lon = car()
  lon.set_traffic(True)
  for v in (12.0, V):
    steady = drive(lon, 0.05, lead(v=v), 5.0, v=v)[1]
    assert lon.dwl_mode == MODE_LOAD and not lon.lead_hold.holding
    more = drive(lon, 0.12, lead(v=v), 3.0, v=v)[1]
    assert more > steady + 20  # the hold passes 15 % of the plan, the coast band none of it


def test_a_push_comes_quickly_and_goes_quickly():
  slow, quick = car(), car()
  quick.set_traffic(True)
  for lon in (slow, quick):
    drive(lon, 0.0, lead(v=12.0), 3.0, v=12.0)
  a, b = gases(slow, 1.5, 1.0, v=12.0), gases(quick, 1.5, 1.0, v=12.0)
  assert b[-1] > a[-1] + 200
  assert max(np.diff(b)) <= TRAFFIC_GAS_UP * DT + 1e-6
  drive(quick, 1.5, lead(v=12.0), 3.0, v=12.0)
  gone = gases(quick, -0.1, 1.0, lead(v=12.0, a=-1.0), v=12.0)
  assert gone[-1] <= GLIDE_GAS
  assert gone[round(GLIDE_GAS_RAMP / TRAFFIC_GAS_DOWN / DT) + 25] <= GLIDE_GAS


def test_the_learned_factors_wait_for_the_gas():
  lon = car()
  lon.set_traffic(True)
  drive(lon, 0.0, lead(v=12.0), 3.0, v=12.0)
  gases(lon, 1.8, DT, v=12.0)
  factor = lon.bosch_gas_factor
  gases(lon, 1.8, 0.5, v=12.0)
  assert lon.traffic_limited and lon.bosch_gas_factor == factor


def test_brakes_no_later_than_without_it():
  for v in (6.0, 12.0, 20.0, V):
    for accel in np.arange(-0.05, -1.5, -0.05):
      first = []
      for on in (False, True):
        lon = car()
        lon.set_traffic(on)
        drive(lon, 0.05, lead(v=v), 3.0, v=v)
        out = [drive(lon, float(accel), lead(v=v, a=-1.0), DT, v=v) for _ in range(50)]
        first.append(next((i for i, o in enumerate(out) if o[3]), 99))
        if on and first[0] < 99:
          assert all(b[0] <= a[0] + 1e-6 for a, b in zip(before, out, strict=True) if a[3] and b[3]), (v, accel)
        before = out
      assert first[1] <= first[0], (v, accel)


def test_switching_does_not_step_the_gas():
  for v in (12.0, V):
    for accel in (0.05, 0.6, -0.08):
      lon = car()
      gas = drive(lon, accel, lead(v=v), 5.0, v=v)[1]
      for on in (True, False):
        lon.set_traffic(on)
        out = gases(lon, accel, 4.0, v=v)
        assert max(abs(np.diff([gas, *out]))) <= max(TRAFFIC_GAS_UP, TRAFFIC_GAS_DOWN if on else 0.0) * DT + 1e-6, (v, accel, on)
        gas = out[-1]
      assert accel != 0.05 or lon.dwl_mode == MODE_HOLD


def test_the_driver_and_a_plan_without_a_lead_are_as_before():
  a, b = car("cruise"), car("cruise")
  b.set_traffic(True)
  cc, cs = frame(v=V)
  for accel in (0.0, 0.4, -0.3, 1.0):
    for _ in range(60):
      assert a.update(cc, cs, accel) == b.update(cc, cs, accel)
