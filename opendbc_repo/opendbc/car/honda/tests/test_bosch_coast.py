"""Drive with Load (bosch_coast.py): bands, modes, safety pass-through and the highway lockup trim."""
import opendbc.car.honda.bosch_coast as bc
from opendbc.car.honda.bosch_coast import (CITY_BAND, GLIDE_GAS, HIGHWAY_PROFILES, MODE_GLIDE, MODE_LOAD, MODE_PASS,
                                           MODE_RECOVER, MPH, DriveWithLoad, LockupTrim, band_for, load_cap, lockup_state)

PID = bc.LongCtrlState.pid
DT = 0.02


def _run(dwl, n, plan_force, v, v_set, plan_accel=None, road_load=0.2, rpm=None, raw=None):
  out = None
  for _ in range(n):
    out = dwl.update(plan_force, v, v_set, True, PID, raw_plan_force=raw, plan_accel=plan_accel, road_load=road_load,
                     engine_rpm=rpm)
  return out


def test_band_selection():
  assert band_for(45 * MPH) == CITY_BAND
  assert band_for(60 * MPH, "city") == CITY_BAND
  narrow = band_for(60 * MPH, "narrow")
  assert narrow.highway and abs(narrow.below - 4 * MPH) < 1e-6 and abs(narrow.above - 3 * MPH) < 1e-6
  # the wide band's floor is clamped to 55 mph
  wide = band_for(60 * MPH, "wide")
  assert abs((60 * MPH - wide.below) - 55 * MPH) < 1e-6
  # just over 55 mph set, at least 1 mph of band remains
  assert abs(band_for(55.5 * MPH, "wide").below - 1 * MPH) < 1e-6
  # an unknown profile name keeps the city band (the flag reader maps unknown names to "narrow" before this)
  assert band_for(60 * MPH, "bogus") == CITY_BAND


def test_city_modes():
  v_set = 45 * MPH
  assert _run(DriveWithLoad(DT), 5, 0.15, v_set, v_set)[0] == 0.15                      # LOAD follows a mild plan
  d = DriveWithLoad(DT)
  assert _run(d, 5, 0.6, v_set, v_set)[0] == bc.CITY_LOAD_CAP and d.mode == MODE_LOAD   # capped
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.1, v_set, v_set) == (0.0, False) and d.mode == MODE_GLIDE         # zero load, no brakes
  d = DriveWithLoad(DT)
  assert _run(d, 5, 0.7, v_set - 1.2, v_set)[0] == 0.7 and d.mode == MODE_RECOVER       # below band: uncapped


def test_brake_passes_through():
  v_set = 60 * MPH
  d = DriveWithLoad(DT)
  assert _run(d, 1, -0.6, v_set, v_set, plan_accel=-0.8) == (-0.6, True) and d.mode == MODE_PASS  # a lead
  # brake-onset shaping softening the request cannot hold a glide: the raw request decides
  d = DriveWithLoad(DT)
  assert _run(d, 1, -0.4, v_set, v_set, plan_accel=-0.8, raw=-0.6)[1] is True
  # under the band with the plan slowing the car (curve, speed limit): pass through, brakes allowed
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.3, v_set - 5 * MPH, v_set, plan_accel=-0.4) == (-0.3, True) and d.mode == MODE_PASS
  # inactive (driver pedal, long off) always passes
  assert DriveWithLoad(DT).update(-0.3, v_set, v_set, False, PID) == (-0.3, True)


def test_cruise_trim_glides_but_overspeed_brakes():
  v_set = 45 * MPH
  # 0.45 m/s over with the planner's set-speed trim: glide, no brakes (route 00000005--252bea28c6 cycles)
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.47, v_set + 0.45, v_set, plan_accel=-0.46) == (0.0, False)
  # past the band top + margin: brakes hold the speed
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.3, v_set + CITY_BAND.above + CITY_BAND.overspeed_margin + 0.1, v_set, plan_accel=-0.3)[1]


def test_highway_glide_back_down():
  v_set = 60 * MPH
  d = DriveWithLoad(DT)
  # 2 mph over on a flat road: glide back to the set speed instead of holding the extra speed with load
  assert _run(d, 5, 0.2, v_set + 2 * MPH, v_set, plan_accel=0.0)[0] == 0.0 and d.mode == MODE_GLIDE
  # still gliding until the set speed...
  assert _run(d, 5, 0.2, v_set + 0.5 * MPH, v_set, plan_accel=0.0)[0] == 0.0
  # ...then back to LOAD
  assert _run(d, 5, 0.2, v_set - 0.1, v_set, plan_accel=0.0)[0] == 0.2 and d.mode == MODE_LOAD


def test_highway_cap_and_lockup_trim():
  narrow = HIGHWAY_PROFILES["narrow"]
  assert abs(load_cap(26.8, narrow, road_load=0.20) - 0.35) < 1e-6
  assert load_cap(35.0, narrow, road_load=0.40) == bc.HIGHWAY_CAP_MAX
  assert load_cap(26.8, CITY_BAND, road_load=0.20) == bc.CITY_LOAD_CAP
  # the trim never takes the cap under the flat road load + minimum headroom
  assert abs(load_cap(26.8, narrow, road_load=0.20, trim=1.0) - (0.20 + bc.HIGHWAY_CAP_MIN_HEADROOM)) < 1e-6

  v = 26.8
  locked = bc.LOCKUP_RPM_PER_MPS * v
  assert lockup_state(locked, v) == "locked"
  assert lockup_state(locked + 600, v) == "kickdown"
  assert lockup_state(0.0, v) == "off"
  assert lockup_state(None, v) == "unknown"
  t = LockupTrim(DT)
  for _ in range(150):  # 3 s kicked down at the cap
    t.update(locked + 600, v, at_cap=True)
  assert abs(t.trim - 3 * bc.TRIM_RATE) < 1e-6
  for _ in range(250):  # kicked down but not at the cap (RECOVER, a hard climb): no trim change
    t.update(locked + 600, v, at_cap=False)
  assert abs(t.trim - 3 * bc.TRIM_RATE) < 1e-6
  for _ in range(250):  # 5 s locked: relaxes
    t.update(locked, v, at_cap=True)
  assert abs(t.trim - (3 * bc.TRIM_RATE - 5 * bc.TRIM_RELAX_RATE)) < 1e-6
  for _ in range(1000):  # 20 s kicked down at the cap: never past TRIM_MAX
    t.update(locked + 600, v, at_cap=True)
  assert t.trim == bc.TRIM_MAX


def test_glide_gas_is_near_zero_torque():
  # 0x130 ENGINE_TORQUE_ESTIMATE crossed zero near gas 20-50 on route 00000005--252bea28c6; the lookup's 145 pushed
  assert 20.0 <= GLIDE_GAS <= 50.0
