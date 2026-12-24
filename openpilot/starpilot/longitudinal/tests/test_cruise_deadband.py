"""Planner cruise dead zone (cruise_deadband.py): band parity with the car side, ramps, ceilings."""
from opendbc.car.honda.bosch_dwl import EDGE_BAND_FRACTIONS, EDGE_REQUEST, MPH, RECOVER_END_TOL, SEEK_GAIN, SEEK_MAX, band_for, deadband_cruise_request
from openpilot.starpilot.longitudinal.cruise_deadband import RAMP_RATE, RECOVER_GAIN, CruiseDeadband

DT = 0.05


def _settle(db, v_set, v_ego, n=200, v_cruise=None):
  out = None
  for _ in range(n):
    out = db.error(v_set if v_cruise is None else v_cruise, v_ego, True, DT, v_set=v_set)
  return out


def test_seek_under_set_and_zero_above_it_inside_band():
  for v_set_mph in (45, 70):
    v_set = v_set_mph * MPH
    band = band_for(v_set, "narrow")
    # from the set speed to the band top: nothing
    for over in (0.0, band.above / 2, band.above - 0.05):
      assert _settle(CruiseDeadband(True, "narrow"), v_set, v_set + over) == 0.0
    # under it: the seek, SEEK_GAIN per m/s, at most SEEK_MAX
    # (on the highway only down to where the ask for the edge load begins, bosch_dwl.edge_request)
    short = (EDGE_BAND_FRACTIONS[0] * band.below if band.highway else band.below) - 0.05
    assert abs(_settle(CruiseDeadband(True, "narrow"), v_set, v_set - short) - min(SEEK_MAX, SEEK_GAIN * short)) < 1e-9
    if band.highway:
      assert abs(_settle(CruiseDeadband(True, "narrow"), v_set, v_set - band.below + 0.05) - EDGE_REQUEST) < 1e-9
    assert abs(_settle(CruiseDeadband(True, "narrow"), v_set, v_set - 0.2) - SEEK_GAIN * 0.2) < 1e-9


def test_over_band_matches_car_side_request():
  # the car's cruise_only test compares the plan with deadband_cruise_request(); the planner must never ask deeper
  for profile in ("narrow", "wide", "city"):
    v_set = 70 * MPH
    band = band_for(v_set, profile)
    for past in (0.1, 0.5, 1.0, 3.0):
      speed_error = band.above + past
      assert abs(_settle(CruiseDeadband(True, profile), v_set, v_set + speed_error) -
                 deadband_cruise_request(speed_error, band)) < 1e-9


def test_recover_to_set_speed_and_ramp():
  v_set = 70 * MPH
  db = CruiseDeadband(True, "narrow")
  v = v_set - 6 * MPH
  first = db.error(v_set, v, True, DT, v_set=v_set)
  assert abs(first - RAMP_RATE * DT) < 1e-9  # builds at RAMP_RATE, no step
  assert abs(_settle(db, v_set, v) - RECOVER_GAIN * 6 * MPH) < 1e-9
  # recovering continues inside the band, all the way to RECOVER_END_TOL (0.5 mph) short of the set speed...
  assert abs(_settle(db, v_set, v_set - 1 * MPH) - RECOVER_GAIN * 1 * MPH) < 1e-9
  # ...then the seek finishes, and the change down to it is immediate (no ramp toward 0)
  short = RECOVER_END_TOL - 0.01
  assert abs(db.error(v_set, v_set - short, True, DT, v_set=v_set) - SEEK_GAIN * short) < 1e-9
  assert db.error(v_set, v_set + 0.1, True, DT, v_set=v_set) == 0.0


def test_ceiling_turns_it_off_and_band_follows_driver_set_speed():
  v_set = 70 * MPH
  # a curve or speed-limit ceiling 5 mph under the set: the raw error passes, no dead zone
  assert abs(CruiseDeadband(True, "narrow").error(65 * MPH, 66 * MPH, True, DT, v_set=v_set) - (-1 * MPH)) < 1e-9
  # even a ceiling only 0.25 m/s under the set is a ceiling (it would otherwise hold back up to a -1.2 stock trim)
  assert abs(CruiseDeadband(True, "narrow").error(v_set - 0.25, v_set + 1.5, True, DT, v_set=v_set) - (-1.75)) < 1e-9
  # a ceiling inside the tolerance keeps the dead zone, measured from the driver's set speed like the car side
  speed_error = band_for(v_set, "narrow").above + 0.5
  db = CruiseDeadband(True, "narrow")
  got = _settle(db, v_set, v_set + speed_error, v_cruise=v_set - 0.03)
  assert abs(got - deadband_cruise_request(speed_error, band_for(v_set, "narrow"))) < 1e-9


def test_disabled_and_inactive_pass_the_raw_error():
  v_set = 70 * MPH
  assert abs(CruiseDeadband(False, "narrow").error(v_set, 60 * MPH, True, DT) - 10 * MPH) < 1e-9
  assert abs(CruiseDeadband(True, "narrow").error(v_set, 60 * MPH, False, DT) - 10 * MPH) < 1e-9
