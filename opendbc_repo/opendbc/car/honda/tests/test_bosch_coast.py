"""Drive with Load (bosch_coast.py): bands, modes, safety pass-through and the highway lockup trim.

Every case feeds a consistent plan: force = plan accel + hill + road load (flat unless a hill is given).
"""
import numpy as np

import opendbc.car.honda.bosch_coast as bc
from opendbc.car.honda.bosch_coast import (CITY_BAND, GLIDE_GAS, HIGHWAY_PROFILES, MODE_GLIDE, MODE_LOAD, MODE_PASS,
                                           MODE_RECOVER, MPH, DriveWithLoad, LockupTrim, band_for, load_cap, lockup_state)

PID = bc.LongCtrlState.pid
DT = 0.02
KPH = 1 / 3.6


def wind(v):  # bosch_longitudinal.get_honda_bosch_wind_brake_mps2, copied so these tests need no car interface
  return float(np.interp(v, [0.0, 13.4, 22.4, 31.3, 40.2], [0.0, 0.049, 0.136, 0.267, 0.441]))


def _run(dwl, n, plan_accel, v, v_set, hill=0.0, raw_accel=None, rpm=None):
  """n frames of a steady plan; returns the last (force target, brakes allowed)."""
  road = wind(v)
  force = plan_accel + hill + road
  raw = None if raw_accel is None else raw_accel + hill + road
  out = None
  for _ in range(n):
    out = dwl.update(force, v, v_set, True, PID, raw_plan_force=raw, plan_accel=plan_accel, road_load=road, engine_rpm=rpm)
  return out


def test_band_selection():
  assert band_for(45 * MPH) == CITY_BAND
  assert band_for(60 * MPH, "city") == CITY_BAND
  narrow = band_for(70 * MPH, "narrow")
  assert narrow.highway and abs(narrow.below - 5 * MPH) < 1e-6 and abs(narrow.above - 3 * MPH) < 1e-6
  # the floor is clamped to 55 mph (wide at a 60 set: 5 mph, not 7)
  assert abs((60 * MPH - band_for(60 * MPH, "wide").below) - 55 * MPH) < 1e-6
  # just over 55 mph set, at least 1 mph of band remains
  assert abs(band_for(55.5 * MPH, "wide").below - 1 * MPH) < 1e-6
  # a button-set displayed 55 mph is 88.0 kph = 54.68 mph (1.6 kph steps): it must be highway
  assert band_for(88.0 * KPH, "narrow").highway
  assert not band_for(53.0 * MPH, "narrow").highway
  # an unknown profile name keeps the city band (the flag reader maps unknown names to "narrow" before this)
  assert band_for(60 * MPH, "bogus") == CITY_BAND


def test_city_modes():
  v_set = 45 * MPH
  d = DriveWithLoad(DT)
  assert _run(d, 5, 0.0, v_set, v_set)[0] == wind(v_set) and d.mode == MODE_LOAD           # holds road load
  d = DriveWithLoad(DT)
  assert _run(d, 5, 0.6, v_set, v_set)[0] == bc.CITY_LOAD_CAP and d.mode == MODE_LOAD     # capped
  d = DriveWithLoad(DT)
  assert _run(d, 5, 0.0, v_set, v_set, hill=-0.3) == (0.0, False) and d.mode == MODE_GLIDE  # downhill: zero load
  assert not d.fast_glide                                                                    # cruise glide: ramped
  d = DriveWithLoad(DT)
  out = _run(d, 5, 0.4, v_set - 1.2, v_set)                                                  # below band: uncapped
  assert out == (0.4 + wind(v_set - 1.2), False) and d.mode == MODE_RECOVER


def test_lead_decels_brake_at_the_stock_threshold():
  # 70 mph, in the band, a lead asks -0.6: force -0.33. The old -0.45 force threshold glided this (0.33 m/s^2 short);
  # now any slowdown deeper than the cruise ask brakes from the brake's own -0.20, as without the mode
  v_set = 70 * MPH
  d = DriveWithLoad(DT)
  force, brakes = _run(d, 1, -0.6, v_set, v_set)
  assert brakes and d.mode == MODE_PASS and abs(force - (-0.6 + wind(v_set))) < 1e-9
  # 2 mph over the set (inside the +3 band), a lead asks -1.0: brakes
  d = DriveWithLoad(DT)
  assert _run(d, 1, -1.0, v_set + 2 * MPH, v_set)[1] and d.mode == MODE_PASS
  # a gentle lead ask (force between -0.20 and 0) gets zero torque at once, never the ramped cruise glide or a push
  d = DriveWithLoad(DT)
  assert _run(d, 1, -0.35, v_set, v_set) == (0.0, False) and d.mode == MODE_GLIDE and d.fast_glide
  # brake-onset shaping softening a lead's ask cannot hold a glide: the raw (deeper) ask decides
  d = DriveWithLoad(DT)
  assert _run(d, 1, -0.40, v_set, v_set, raw_accel=-0.9)[1] and d.mode == MODE_PASS
  # a lead on a 5 % descent asking -0.2 (force -0.42): brakes, not a glide that speeds the car toward it
  d = DriveWithLoad(DT)
  assert _run(d, 1, -0.2, v_set, v_set, hill=-0.49)[1] and d.mode == MODE_PASS


def test_slowdown_under_the_band_passes_through():
  v_set = 60 * MPH
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.4, v_set - 6 * MPH, v_set)[1] and d.mode == MODE_PASS   # a curve or speed limit, below the band
  assert DriveWithLoad(DT).update(-0.3, v_set, v_set, False, PID) == (-0.3, True)  # inactive (pedal, long off): passes


def test_stock_trim_with_dead_zone_off_brakes():
  # the stock planner's -1.02 per m/s trim only reaches the car with the dead zone off (a ceiling): a real slowdown
  v_set = 45 * MPH
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.46, v_set + 0.45, v_set)[1]
  # with the dead zone on the planner asks 0 there: LOAD, no brakes
  d = DriveWithLoad(DT)
  assert _run(d, 5, 0.0, v_set + 0.45, v_set) == (wind(v_set + 0.45), False)


def test_seek_is_capped_at_the_lockup_load_and_recover_ends_near_set_speed():
  v_set = 70 * MPH
  narrow = band_for(v_set, "narrow")
  # 2 mph short on a 2 % climb: the seek (0.13) plus the grade and drag is over the cap: LOAD holds the cap
  d = DriveWithLoad(DT)
  seek = bc.deadband_cruise_request(-2 * MPH, narrow)
  force, brakes = _run(d, 5, seek, v_set - 2 * MPH, v_set, hill=0.196)
  assert d.mode == MODE_LOAD and not brakes and abs(force - d.cap) < 1e-9
  # on a flat road the same seek fits under the cap: it is passed whole
  d = DriveWithLoad(DT)
  assert abs(_run(d, 5, seek, v_set - 2 * MPH, v_set)[0] - (seek + wind(v_set - 2 * MPH))) < 1e-9
  # RECOVER (uncapped) from below the band runs until 0.5 mph short of the set speed, then LOAD (capped) takes over
  d = DriveWithLoad(DT)
  _run(d, 5, 0.6, v_set - 6 * MPH, v_set)
  assert d.mode == MODE_RECOVER
  _run(d, 5, 0.3, v_set - 1 * MPH, v_set)
  assert d.mode == MODE_RECOVER
  _run(d, 5, 0.05, v_set - 0.4 * MPH, v_set)
  assert d.mode == MODE_LOAD


def test_highway_glide_back_down():
  v_set = 60 * MPH
  d = DriveWithLoad(DT)
  # 2 mph over on a flat road: glide back to the set speed instead of holding the extra speed with load
  assert _run(d, 5, 0.0, v_set + 2 * MPH, v_set)[0] == 0.0 and d.mode == MODE_GLIDE
  assert _run(d, 5, 0.0, v_set + 0.5 * MPH, v_set)[0] == 0.0  # still gliding until the set speed...
  assert _run(d, 5, 0.0, v_set - 0.1, v_set)[0] == wind(v_set - 0.1) and d.mode == MODE_LOAD  # ...then LOAD


def test_overspeed_hold_never_pushes():
  # after a pass at 79 mph with a 70 set: the hold must glide at zero torque while the ask is gentler than the brake,
  # never drive (it held 73 mph at gas ~255 for 40 s before this)
  v_set = 70 * MPH
  over = v_set + 4.0 * MPH  # past the band top (3 mph) + margin (0.3 m/s); the dead zone asks -0.22 here
  for plan in (-0.22, -0.05):
    d = DriveWithLoad(DT)
    assert _run(d, 5, plan, over, v_set) == (0.0, False) and d.mode == MODE_GLIDE and d.braking and not d.fast_glide
  # a gentle real slowdown in the hold (deeper than the trim, force still above -0.20) also glides, at once
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.45, over, v_set) == (0.0, False) and d.fast_glide
  # on a descent the hold brakes (regen) and stays braking through gentle forces, gliding again only above -0.05
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.22, over, v_set, hill=-0.29)[1] and d.mode == MODE_PASS     # force -0.21: brakes
  assert _run(d, 5, -0.12, over, v_set, hill=-0.29)[1]                              # force -0.11: still braking
  assert _run(d, 5, 0.0, over, v_set, hill=-0.29) == (0.0, False)                   # force +0.01: zero-torque glide
  # a lead's ask passes untouched
  d = DriveWithLoad(DT)
  assert _run(d, 5, -1.5, over, v_set) == (-1.5 + wind(over), True) and d.mode == MODE_PASS


def test_steep_descent_holds_at_band_top():
  # 5 % descent at a 70 set: the planner's ask is 0 at the band top, so the force is -0.49 + 0.29 = -0.20. The hold
  # must not exit into a glide that speeds back over the band (it cycled brake/glide every ~4 s before)
  v_set = 70 * MPH
  d = DriveWithLoad(DT)
  _run(d, 5, -0.3, v_set + 4 * MPH, v_set, hill=-0.49)
  assert d.braking
  assert _run(d, 50, 0.0, v_set + 2.9 * MPH, v_set, hill=-0.49)[1] and d.braking   # back under the top: still holding
  _run(d, 5, 0.0, v_set + 2.9 * MPH, v_set, hill=-0.1)                              # the grade eases: the hold ends
  assert not d.braking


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


def test_shared_deadband_request():
  narrow = HIGHWAY_PROFILES["narrow"]
  assert bc.deadband_cruise_request(narrow.above, narrow) == 0.0
  assert abs(bc.deadband_cruise_request(narrow.above + 0.5, narrow) + 0.25) < 1e-9
  assert bc.deadband_cruise_request(narrow.above + 5.0, narrow) == -bc.DEADBAND_OVERSPEED_MAX_DECEL


def test_glide_gas_is_near_zero_torque():
  # 0x130 ENGINE_TORQUE_ESTIMATE crossed zero near gas 20-50 on route 00000005--252bea28c6; the lookup's 145 pushed
  assert 20.0 <= GLIDE_GAS <= 50.0
