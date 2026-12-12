"""Drive with Load (bosch_coast.py): bands, modes, safety pass-through and the highway lockup trim.

Every case feeds a consistent plan: force = plan accel + hill + road load (flat unless a hill is given).
"""
import numpy as np

import opendbc.car.honda.bosch_coast as bc
from opendbc.car.honda.bosch_coast import (CITY_BAND, GLIDE_GAS, HIGHWAY_PROFILES, MODE_GLIDE, MODE_LOAD, MODE_PASS,
                                           MODE_RECOVER, MPH, DriveWithLoad, band_for, load_cap, lockup_state)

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
  # 1 mph short on a 2 % climb: the seek plus the grade and drag is over the cap: LOAD holds the cap (85 % of declutch)
  d = DriveWithLoad(DT)
  seek = bc.deadband_cruise_request(-1 * MPH, narrow)
  force, brakes = _run(d, 5, seek, v_set - 1 * MPH, v_set, hill=0.196)
  assert d.mode == MODE_LOAD and not brakes and abs(force - d.cap) < 1e-9
  # on a flat road the same seek fits under the cap: it is passed whole
  d = DriveWithLoad(DT)
  assert abs(_run(d, 5, seek, v_set - 1 * MPH, v_set)[0] - (seek + wind(v_set - 1 * MPH))) < 1e-9
  # RECOVER (uncapped) from below the band runs until 0.5 mph short of the set speed, then LOAD (capped) takes over
  d = DriveWithLoad(DT)
  _run(d, 5, 0.6, v_set - 6 * MPH, v_set)
  assert d.mode == MODE_RECOVER
  _run(d, 5, 0.3, v_set - 1 * MPH, v_set)
  assert d.mode == MODE_RECOVER
  _run(d, 5, 0.05, v_set - 0.4 * MPH, v_set)
  assert d.mode == MODE_LOAD


def test_load_glide_hysteresis():
  # a grade where the downhill and road load nearly cancel: GLIDE starts at force 0, gives way only above +0.03
  v_set = 70 * MPH
  d = DriveWithLoad(DT)
  road = wind(v_set)
  assert _run(d, 1, 0.0, v_set, v_set, hill=-road - 0.01) == (0.0, False) and d.mode == MODE_GLIDE
  assert _run(d, 1, 0.0, v_set, v_set, hill=-road + 0.02) == (0.0, False)         # +0.02: still gliding
  assert _run(d, 1, 0.0, v_set, v_set, hill=-road + 0.04)[0] > 0.0 and d.mode == MODE_LOAD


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
  # on a descent the hold brakes (regen) and stays braking until the car would slow by itself (force over +0.03)
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.22, over, v_set, hill=-0.29)[1] and d.mode == MODE_PASS     # force -0.21: brakes
  assert _run(d, 5, -0.12, over, v_set, hill=-0.29)[1]                              # force -0.11: still braking
  assert _run(d, 5, 0.0, over, v_set, hill=-0.29)[1]                                # force +0.01: still braking
  assert _run(d, 5, 0.0, over, v_set, hill=-0.25) == (0.0, False)                   # force +0.05: zero-torque glide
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


def test_highway_cap_is_85_percent_of_declutch():
  narrow = HIGHWAY_PROFILES["narrow"]
  assert abs(load_cap(26.8, narrow, road_load=0.20) - bc.DWL_FRACTION * bc.DECLUTCH_PRIOR) < 1e-9
  assert abs(load_cap(26.8, narrow, road_load=0.20, declutch=0.6) - 0.51) < 1e-9
  assert load_cap(26.8, CITY_BAND, road_load=0.20) == bc.CITY_LOAD_CAP
  # a low learned declutch never takes the cap under the flat road load + minimum headroom
  assert abs(load_cap(31.0, narrow, road_load=0.26, declutch=0.25) - (0.26 + bc.HIGHWAY_CAP_MIN_HEADROOM)) < 1e-9
  d = DriveWithLoad(DT)
  _run(d, 1, 0.0, 70 * MPH, 70 * MPH)
  assert abs(d.cap - bc.DWL_FRACTION * d.declutch.estimate(70 * MPH)) < 1e-9


def _drive(learner, seconds, force, v, rpm):
  for _ in range(int(round(seconds / DT))):
    learner.observe(force, v, rpm, True)


def test_declutch_learner():
  v = 26.0  # a breakpoint: all of the learning lands on one bin
  locked = bc.LOCKUP_RPM_PER_MPS * v
  kick = locked + 600
  dl = bc.DeclutchLearner(DT)
  assert lockup_state(locked, v) == "locked" and lockup_state(kick, v) == "kickdown"
  assert lockup_state(0.0, v) == "off" and lockup_state(None, v) == "unknown"
  # a kickdown at force 0.38 after 2 s locked: the estimate moves halfway from the prior (0.45) toward 0.38
  _drive(dl, 2.0, 0.38, v, locked)
  _drive(dl, 0.4, 0.38, v, kick)
  assert dl.events == 1 and abs(dl.estimate(v) - (0.45 + bc.KICK_LEARN * (0.38 - 0.45))) < 1e-6
  # staying kicked down under load counts again every KICK_REPEAT_S (the cap is still above the declutch point)
  e1 = dl.estimate(v)
  _drive(dl, bc.KICK_REPEAT_S + 0.05, 0.85 * e1, v, kick)
  assert dl.events == 2 and dl.estimate(v) < e1
  # converges under a real declutch of 0.30 within a climb's worth of time when the car holds 85 % of the estimate
  dl3 = bc.DeclutchLearner(DT)
  t = 0.0
  while dl3.estimate(v) * bc.DWL_FRACTION >= 0.30 and t < 60.0:
    force = bc.DWL_FRACTION * dl3.estimate(v)
    dl3.observe(force, v, kick if force > 0.30 else locked, True)
    t += DT
  assert t < 15.0, t
  # a low-load unlock (the hybrid's own choice, e.g. charging) teaches nothing
  e = dl.estimate(v)
  _drive(dl, 2.0, 0.10, v, locked)
  _drive(dl, 0.4, 0.10, v, kick)
  assert dl.estimate(v) == e
  # a short rpm blip (under KICK_CONFIRM_S) is not a kickdown (force under the estimate, so no hold learning either)
  _drive(dl, 2.0, 0.30, v, locked)
  _drive(dl, 0.1, 0.30, v, kick)
  _drive(dl, 0.1, 0.30, v, locked)
  assert dl.estimate(v) == e
  # lockup holding at a force over the estimate for longer than HOLD_MIN_S raises it, toward 1.02 x that force
  _drive(dl, 10.0, 0.50, v, locked)
  assert e < dl.estimate(v) < 0.51
  # never outside the bounds
  _drive(dl, 600.0, 2.0, v, locked)
  assert dl.estimate(v) <= bc.DECLUTCH_MAX
  # pedals or long control off: nothing is learned
  dl2 = bc.DeclutchLearner(DT)
  for _ in range(100):
    dl2.observe(0.40, v, locked, False)
  for _ in range(20):
    dl2.observe(0.40, v, kick, False)
  assert dl2.events == 0 and not dl2.changed


def test_declutch_map_round_trip():
  dl = bc.DeclutchLearner(DT)
  dl.est = [0.40, 0.42, 0.44, 0.46]
  data = dl.to_dict()
  fresh = bc.DeclutchLearner(DT)
  assert fresh.load(data) and fresh.est == [0.40, 0.42, 0.44, 0.46]
  # a map from different breakpoints, another version, or out of bounds is refused and the prior kept
  for bad in ({**data, "version": 0}, {**data, "bp": [1, 2, 3, 4]}, {**data, "est": [0.4, 0.4, 0.4]}, {**data, "est": [0.0] * 4},
              None, "x"):
    other = bc.DeclutchLearner(DT)
    assert not other.load(bad) and other.est == [bc.DECLUTCH_PRIOR] * len(bc.DECLUTCH_BP)


def test_shared_deadband_request():
  narrow = HIGHWAY_PROFILES["narrow"]
  assert bc.deadband_cruise_request(narrow.above, narrow) == 0.0
  assert abs(bc.deadband_cruise_request(narrow.above + 0.5, narrow) + 0.25) < 1e-9
  assert bc.deadband_cruise_request(narrow.above + 5.0, narrow) == -bc.DEADBAND_OVERSPEED_MAX_DECEL


def test_glide_gas_is_near_zero_torque():
  # 0x130 ENGINE_TORQUE_ESTIMATE crossed zero near gas 20-50 on route 00000005--252bea28c6; the lookup's 145 pushed
  assert 20.0 <= GLIDE_GAS <= 50.0
