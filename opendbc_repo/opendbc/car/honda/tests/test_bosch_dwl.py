"""Drive with Load (bosch_dwl.py): bands, modes, safety pass-through and the highway lockup trim.

Every case feeds a consistent plan: force = plan accel + hill + road load (flat unless a hill is given).
"""
import numpy as np

import opendbc.car.honda.bosch_dwl as bc
from opendbc.car.honda.bosch_dwl import (CITY_BAND, GLIDE_GAS, HIGHWAY_PROFILES, MODE_GLIDE, MODE_LOAD, MODE_PASS,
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
  # the city band top is raised to the +10 % over-speed allowance where that is above its own 0.6 m/s (45 mph: 2.0 - 1.0 m/s)
  city = band_for(45 * MPH)
  assert not city.highway and city.below == CITY_BAND.below and city.overspeed_margin == CITY_BAND.overspeed_margin
  assert abs(city.above - (0.10 * 45 * MPH - CITY_BAND.overspeed_margin)) < 1e-9 and city.above > CITY_BAND.above
  city60 = band_for(60 * MPH, "city")
  assert not city60.highway and city60.below == CITY_BAND.below and city60.above >= CITY_BAND.above
  narrow = band_for(70 * MPH, "narrow")
  assert narrow.highway and abs(narrow.below - 5 * MPH) < 1e-6
  assert abs(narrow.above - (0.10 * 70 * MPH - narrow.overspeed_margin)) < 1e-9 and narrow.above > 3 * MPH
  # the floor is clamped to 55 mph (wide at a 60 set: 5 mph, not 7)
  assert abs((60 * MPH - band_for(60 * MPH, "wide").below) - 55 * MPH) < 1e-6
  # just over 55 mph set, at least 1 mph of band remains
  assert abs(band_for(55.5 * MPH, "wide").below - 1 * MPH) < 1e-6
  # a button-set displayed 55 mph is 88.0 kph = 54.68 mph (1.6 kph steps): it must be highway
  assert band_for(88.0 * KPH, "narrow").highway
  assert not band_for(53.0 * MPH, "narrow").highway
  # an unknown profile name keeps the city band (the flag reader maps unknown names to "narrow" before this)
  assert band_for(60 * MPH, "bogus").above == band_for(60 * MPH, "city").above and not band_for(60 * MPH, "bogus").highway
  # the allowance never tightens a band: at a low set speed the profile's own top is the larger and stays
  assert band_for(10 * MPH) == CITY_BAND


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
  # only under 58 mph set, where the band is too narrow for the hold (owner 2026-12-24: from there a steady foot, the speed
  # drifts and the car glides only near the over-speed brake point: test_highway_throttle.py)
  v_set = 57 * MPH
  d = DriveWithLoad(DT)
  # 2 mph over on a flat road: glide back to the set speed instead of holding the extra speed with load
  assert _run(d, 5, 0.0, v_set + 2 * MPH, v_set)[0] == 0.0 and d.mode == MODE_GLIDE
  assert _run(d, 5, 0.0, v_set + 0.5 * MPH, v_set)[0] == 0.0  # still gliding until the set speed...
  assert _run(d, 5, 0.0, v_set - 0.1, v_set)[0] == wind(v_set - 0.1) and d.mode == MODE_LOAD  # ...then LOAD


def test_overspeed_hold_never_pushes():
  # after a pass at 79 mph with a 70 set: the hold must glide at zero torque while the ask is gentler than the brake,
  # never drive (it held 73 mph at gas ~255 for 40 s before this)
  v_set = 70 * MPH
  over = v_set + band_for(v_set, "narrow").above + 0.45  # past the band top + margin (0.3 m/s); the dead zone asks -0.22 here
  for plan in (-0.22, -0.05):
    d = DriveWithLoad(DT)
    assert _run(d, 5, plan, over, v_set) == (0.0, False) and d.mode == MODE_GLIDE and d.braking and not d.fast_glide
  # a gentle real slowdown in the hold (deeper than the trim, force still above -0.20) also glides, at once
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.45, over, v_set) == (0.0, False) and d.fast_glide
  # on a descent the hold brakes (regen) and stays braking until the car would slow by itself (force over +0.03)
  def grade(force, plan):  # the hill term that makes the net force `force` at this speed (wind changes with the band top)
    return force - plan - wind(over)
  d = DriveWithLoad(DT)
  assert _run(d, 5, -0.22, over, v_set, hill=grade(-0.21, -0.22))[1] and d.mode == MODE_PASS   # force -0.21: brakes
  assert _run(d, 5, -0.12, over, v_set, hill=grade(-0.11, -0.12))[1]                           # force -0.11: still braking
  assert _run(d, 5, 0.0, over, v_set, hill=grade(0.01, 0.0))[1]                                # force +0.01: still braking
  assert _run(d, 5, 0.0, over, v_set, hill=grade(0.05, 0.0)) == (0.0, False)                  # force +0.05: zero-torque glide
  # a lead's ask passes untouched
  d = DriveWithLoad(DT)
  assert _run(d, 5, -1.5, over, v_set) == (-1.5 + wind(over), True) and d.mode == MODE_PASS


def test_steep_descent_holds_at_band_top():
  # 5 % descent at a 70 set: the planner's ask is 0 at the band top, so the force is -0.49 + 0.29 = -0.20. The hold
  # must not exit into a glide that speeds back over the band (it cycled brake/glide every ~4 s before)
  v_set = 70 * MPH
  top = band_for(v_set, "narrow").above
  d = DriveWithLoad(DT)
  _run(d, 5, -0.3, v_set + top + 0.45, v_set, hill=-0.49)
  assert d.braking
  assert _run(d, 50, 0.0, v_set + top - 0.1, v_set, hill=-0.49)[1] and d.braking    # back under the top: still holding
  _run(d, 5, 0.0, v_set + top - 0.1, v_set, hill=-0.1)                              # the grade eases: the hold ends
  assert not d.braking


def test_overspeed_brake_is_requested_only_past_ten_percent_over_the_set_speed():
  # owner 2026-12-21: allow up to +10 % on the fast side before a braking command. A coasting car on a descent drifts at zero
  # torque; the first brake request comes past 1.10 x the set speed (the band top plus the 0.3 m/s margin), not before.
  for v_set in (60 * MPH, 70 * MPH, 75 * MPH):
    d = DriveWithLoad(DT)
    just_under = v_set * 1.10 - 0.05
    out = _run(d, 20, -0.05, just_under, v_set)
    assert out == (0.0, False) and not d.braking and d.mode == MODE_GLIDE, v_set      # coasting, no brake request
    d = DriveWithLoad(DT)
    out = _run(d, 20, -0.05, v_set * 1.10 + 0.05, v_set)
    assert d.braking, v_set                                                           # past 10 %: the hold brakes
  # a real slowdown (a lead, a curve) is not held back by the allowance: it brakes from the brake's own threshold
  d = DriveWithLoad(DT)
  assert _run(d, 5, -1.5, 70 * MPH, 70 * MPH)[1] is True
  # the brake margin makes the threshold exactly the 10 %, whatever the profile's own top is
  for profile in ("narrow", "wide"):
    b = band_for(70 * MPH, profile)
    assert abs((b.above + b.overspeed_margin) - 0.10 * 70 * MPH) < 1e-9, profile


def test_dwl_fraction_by_speed():
  assert bc.dwl_fraction(60 * MPH) == 0.85 and bc.dwl_fraction(70 * MPH) == 0.85
  assert bc.dwl_fraction(75 * MPH) == 0.95 and bc.dwl_fraction(85 * MPH) == 0.95
  assert 0.85 < bc.dwl_fraction(72.5 * MPH) < 0.95
  # 80 mph, declutch 0.55: the cap is 0.5225, 5 % under it
  assert abs(load_cap(80 * MPH, HIGHWAY_PROFILES["narrow"], wind(80 * MPH), declutch=0.55) - 0.5225) < 1e-9


def test_highway_cap_is_85_percent_of_declutch():
  narrow = HIGHWAY_PROFILES["narrow"]
  assert abs(load_cap(26.8, narrow, road_load=0.20) - bc.DWL_FRACTION * bc.DECLUTCH_PRIOR) < 1e-9
  assert abs(load_cap(26.8, narrow, road_load=0.20, declutch=0.6) - 0.51) < 1e-9
  assert load_cap(26.8, CITY_BAND, road_load=0.20) == bc.CITY_LOAD_CAP
  # a low learned declutch never takes the cap under the flat road load + minimum headroom
  assert abs(load_cap(31.0, narrow, road_load=0.26, declutch=0.25) - (0.26 + bc.HIGHWAY_CAP_MIN_HEADROOM)) < 1e-9
  d = DriveWithLoad(DT)
  _run(d, 1, 0.0, 70 * MPH, 70 * MPH)
  assert abs(d.cap - bc.dwl_fraction(70 * MPH) * d.declutch.estimate(70 * MPH)) < 1e-9


def _drive(learner, seconds, force, v, rpm, road=None, at_cap=False):
  for _ in range(int(round(seconds / DT))):
    learner.observe(force, v, rpm, True, road, at_cap)


def _climb_with_pushes(learner, v, true_dc, road, minutes=10.0, ramp=0.4):
  """A highway at v: steady LOAD at the cap, with a RECOVER push (ramping at `ramp` m/s^2 per s up to cap + 0.5) every
  20 s. The engine kicks down whenever the commanded force is over true_dc. Returns the final estimate."""
  locked = bc.LOCKUP_RPM_PER_MPS * v
  t, force, pushing = 0.0, 0.0, False
  while t < minutes * 60.0:
    cap = load_cap(v, HIGHWAY_PROFILES["narrow"], road, learner.estimate(v))
    if int(t / DT) % int(20.0 / DT) == 0:
      pushing = True
    target = cap + 0.5 if pushing else cap
    force = min(target, force + ramp * DT) if target > force else target
    if pushing and force >= cap + 0.5:
      pushing = False
    learner.observe(force, v, locked + 700 if force > true_dc else locked, True, road, at_cap=not pushing)
    t += DT
  return learner.estimate(v)


def test_declutch_learner_brackets_from_both_sides():
  v = 26.0  # a breakpoint: all of the learning lands on one bin
  locked = bc.LOCKUP_RPM_PER_MPS * v
  kick = locked + 600
  dl = bc.DeclutchLearner(DT)
  assert lockup_state(locked, v) == "locked" and lockup_state(kick, v) == "kickdown"
  assert lockup_state(0.0, v) == "off" and lockup_state(None, v) == "unknown"
  # lockup held at 0.55 for 0.5 s: the declutch is at least 0.55, at once
  _drive(dl, 1.0, 0.55, v, locked, road=0.1)
  assert abs(dl.estimate(v) - 0.55) < 1e-9
  # a kickdown at 0.50 after 1 s locked moves halfway to it (the onset force)
  _drive(dl, 1.0, 0.50, v, locked, road=0.1)
  _drive(dl, 0.4, 0.50, v, kick, road=0.1)
  assert dl.events == 1 and abs(dl.estimate(v) - 0.525) < 1e-9
  # a kickdown above the estimate raises it halfway (it used to be thrown away): lockup held to 0.52, then let go
  dl2 = bc.DeclutchLearner(DT)
  _drive(dl2, 0.3, 0.30, v, locked, road=0.1)
  _drive(dl2, 1.0, 0.52, v, locked, road=0.1)   # 0.5 s window min 0.52 > 0.45: the lower bound already lifts it to 0.52
  assert abs(dl2.estimate(v) - 0.52) < 1e-9
  _drive(dl2, 0.4, 0.60, v, kick, road=0.1)
  # the force stepped 0.52 -> 0.60 at the kickdown: the bracket is the last force lockup held (0.52), not 0.60
  assert dl2.events == 1 and abs(dl2.estimate(v) - 0.52) < 1e-9
  # a kick from a lower held force jumping past (a one-frame RECOVER step) moves the estimate toward the held force
  dl4 = bc.DeclutchLearner(DT)
  _drive(dl4, 1.5, 0.30, v, locked, road=0.1)
  _drive(dl4, 0.4, 0.65, v, kick, road=0.1)
  assert abs(dl4.estimate(v) - (0.45 + bc.KICK_LEARN * (0.30 - 0.45))) < 1e-9


def test_declutch_learner_ignores_what_says_nothing():
  v = 26.0
  locked = bc.LOCKUP_RPM_PER_MPS * v
  kick = locked + 600
  # 30 s in serial mode at a steady cruise force not at the cap (charging, an engine restart): no slide, no events
  dl = bc.DeclutchLearner(DT)
  _drive(dl, 30.0, 0.30, v, kick, road=0.20, at_cap=False)
  assert dl.events == 0 and dl.estimate(v) == bc.DECLUTCH_PRIOR
  # ...and at the cap it slides at most to road load + KICK_ABOVE_ROAD, never to the bottom
  dl_cap = bc.DeclutchLearner(DT)
  for _ in range(int(120 / DT)):
    cap = bc.DWL_FRACTION * dl_cap.estimate(v)
    dl_cap.observe(cap, v, kick, True, 0.20, at_cap=True)
  assert dl_cap.estimate(v) * bc.DWL_FRACTION >= 0.20 + bc.KICK_ABOVE_ROAD - 0.01
  # a low-load unlock after lockup (force under road load + 0.02): nothing
  _drive(dl, 2.0, 0.21, v, locked, road=0.20)
  _drive(dl, 0.4, 0.21, v, kick, road=0.20)
  assert dl.events == 0 and dl.estimate(v) == bc.DECLUTCH_PRIOR
  # a short rpm blip (under KICK_CONFIRM_S): nothing
  _drive(dl, 2.0, 0.40, v, locked, road=0.20)
  _drive(dl, 0.1, 0.40, v, kick, road=0.20)
  _drive(dl, 0.1, 0.40, v, locked, road=0.20)
  assert dl.estimate(v) == bc.DECLUTCH_PRIOR
  # drag-forced (flat-road load at 95 % of the estimate, e.g. 90 mph): a kickdown teaches nothing
  _drive(dl, 2.0, 0.44, v, locked, road=0.43)
  _drive(dl, 0.4, 0.44, v, kick, road=0.43)
  assert dl.events == 0
  # not driving (pedals, long off, or a stock lead/e2e plan): nothing
  dl3 = bc.DeclutchLearner(DT)
  for _ in range(100):
    dl3.observe(0.60, v, locked, False)
  assert dl3.estimate(v) == bc.DECLUTCH_PRIOR and not dl3.changed
  # outside the learned speeds (over 91 mph): nothing, and the 90 mph bin is untouched
  _drive(dl3, 5.0, 0.60, 42.0, bc.LOCKUP_RPM_PER_MPS * 42.0, road=0.45)
  assert dl3.est == [bc.DECLUTCH_PRIOR] * len(bc.DECLUTCH_BP)


def test_declutch_learner_finds_the_point_at_80_mph():
  # 80 mph is its own speed now, and RECOVER pushes bracket the declutch from both sides
  v = 80 * MPH
  road = wind(v)
  for true_dc in (0.55, 0.62):
    est = _climb_with_pushes(bc.DeclutchLearner(DT), v, true_dc, road)
    assert abs(est - true_dc) < 0.03, (true_dc, est)
  # a declutch under the prior is learned down where it stands clear of road load (60 mph: drag 0.20)
  v60 = 60 * MPH
  assert abs(_climb_with_pushes(bc.DeclutchLearner(DT), v60, 0.38, wind(v60)) - 0.38) < 0.03
  # a declutch just over drag (70 mph: drag 0.267, declutch 0.30) is still learned: the cap ends under it
  v70 = 70 * MPH
  est = _climb_with_pushes(bc.DeclutchLearner(DT), v70, 0.30, wind(v70))
  assert load_cap(v70, HIGHWAY_PROFILES["narrow"], wind(v70), est) < 0.30
  # in LOAD alone (no pushes) the cap never raises itself into a kickdown: a higher true declutch is not chased
  dl = bc.DeclutchLearner(DT)
  locked = bc.LOCKUP_RPM_PER_MPS * v
  for _ in range(int(600 / DT)):
    cap = load_cap(v, HIGHWAY_PROFILES["narrow"], road, dl.estimate(v))
    dl.observe(cap, v, locked + 700 if cap > 0.50 else locked, True, road, at_cap=True)
  assert dl.estimate(v) == bc.DECLUTCH_PRIOR and dl.events == 0
  # 80 mph learning stays near 80 mph: the 58 mph bin is untouched
  dl = bc.DeclutchLearner(DT)
  _climb_with_pushes(dl, v, 0.55, road, minutes=3.0)
  assert dl.est[1] == bc.DECLUTCH_PRIOR


def test_declutch_map_round_trip():
  dl = bc.DeclutchLearner(DT)
  dl.est = [0.40, 0.42, 0.44, 0.46, 0.48, 0.50]
  data = dl.to_dict()
  fresh = bc.DeclutchLearner(DT)
  assert fresh.load(data) and fresh.est == [0.40, 0.42, 0.44, 0.46, 0.48, 0.50]
  # the old 4-bin map, other breakpoints, wrong length or out of bounds are refused and the prior kept
  old = {"version": 1, "bp": [22.0, 26.0, 30.0, 34.0], "est": [0.4, 0.4, 0.4, 0.4]}
  for bad in (old, {**data, "version": 0}, {**data, "bp": [1, 2, 3, 4, 5, 6]}, {**data, "est": [0.4] * 5},
              {**data, "est": [0.0] * 6}, None, "x"):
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


# ---- lead following (update_lead_follow, lead_soft_start) -------------------------------------------------------------

LEAD_V = 16.0  # m/s, above MIN_SPEED


def _lead(dwl, force, edge_braking=False, v=LEAD_V, state=PID):
  return dwl.update_lead_follow(force, v, state, edge_braking)


def test_lead_follow_coasts_between_the_brake_and_the_load_thresholds():
  dwl = DriveWithLoad(DT)
  for force in (-0.29, -0.2, -0.05, 0.0, 0.05, 0.14):
    assert _lead(dwl, force) == (0.0, False)
    assert dwl.mode == MODE_GLIDE and dwl.lead_active and not dwl.fast_glide


def test_lead_follow_loads_above_the_enter_threshold_with_hysteresis():
  dwl = DriveWithLoad(DT)
  assert _lead(dwl, bc.LEAD_LOAD_ENTER + 0.01) == (bc.LEAD_LOAD_ENTER + 0.01, False) and dwl.mode == MODE_LOAD
  # stays loaded down to the exit threshold, glides again below it
  assert _lead(dwl, bc.LEAD_LOAD_EXIT + 0.01)[1] is False and dwl.mode == MODE_LOAD
  assert _lead(dwl, bc.LEAD_LOAD_EXIT - 0.01) == (0.0, False) and dwl.mode == MODE_GLIDE
  # and needs the enter threshold again to load
  assert _lead(dwl, bc.LEAD_LOAD_EXIT + 0.01) == (0.0, False) and dwl.mode == MODE_GLIDE


def test_lead_follow_brakes_only_below_the_brake_threshold():
  dwl = DriveWithLoad(DT)
  force, brakes = _lead(dwl, bc.LEAD_BRAKE_FORCE - 0.01)
  assert (force, brakes) == (bc.LEAD_BRAKE_FORCE - 0.01, True) and dwl.mode == MODE_PASS
  # a real slowdown is never coasted, however deep
  assert _lead(dwl, -2.0) == (-2.0, True)


def test_lead_follow_leaves_the_release_to_the_brake_edge():
  dwl = DriveWithLoad(DT)
  # the edge is braking (its own -0.02 release and 1.5 s hold decide): a force near zero must not coast it out
  for force in (-0.25, -0.1, -0.01, 0.1):
    assert _lead(dwl, force, edge_braking=True) == (force, True) and dwl.mode == MODE_PASS
  # once the edge has released the coast band takes over
  assert _lead(dwl, -0.1, edge_braking=False) == (0.0, False)


def test_lead_follow_is_stock_below_min_speed_and_off_pid():
  dwl = DriveWithLoad(DT)
  assert _lead(dwl, -0.1, v=bc.MIN_SPEED - 0.5) == (-0.1, True) and not dwl.lead_active and dwl.mode == MODE_PASS
  assert _lead(dwl, -0.1, state=bc.LongCtrlState.stopping) == (-0.1, True) and not dwl.lead_active
  assert _lead(dwl, -0.1, state=bc.LongCtrlState.off) == (-0.1, True) and not dwl.lead_active


def test_lead_follow_clears_the_cruise_state():
  dwl = DriveWithLoad(DT)
  _run(dwl, 20, -1.0, 22.0, 20.0, raw_accel=-1.0)  # a cruise-source brake hold
  _lead(dwl, 0.0)
  assert not (dwl.braking or dwl.hold_braking or dwl.recovering or dwl.gliding_down or dwl.fast_glide)


def test_lead_soft_start_ramps_in_from_zero_and_never_exceeds_the_request():
  assert bc.lead_soft_start(-0.4, 0.0) == 0.0
  assert abs(bc.lead_soft_start(-0.4, bc.LEAD_SOFT_START_S / 2) + 0.2) < 1e-9
  assert bc.lead_soft_start(-0.4, bc.LEAD_SOFT_START_S) == -0.4
  assert bc.lead_soft_start(-0.4, 5.0) == -0.4
  for t in np.linspace(0.0, 1.0, 21):
    assert -0.5 <= bc.lead_soft_start(-0.5, float(t)) <= 0.0


def test_lead_soft_start_never_delays_a_hard_request_or_touches_gas():
  assert bc.lead_soft_start(bc.LEAD_SOFT_START_SKIP, 0.0) == bc.LEAD_SOFT_START_SKIP
  assert bc.lead_soft_start(-2.5, 0.0) == -2.5
  assert bc.lead_soft_start(0.3, 0.0) == 0.3
  assert bc.lead_soft_start(0.0, 0.0) == 0.0


def test_glide_gas_is_20():
  assert GLIDE_GAS == 20.0
