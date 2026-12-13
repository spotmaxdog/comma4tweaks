"""ACCORD_STOP_* (P2e): the rule R2 stop bound extended to the approach for HONDA_ACCORD on the Bosch-A harness, with margin
hysteresis and a blend restart from the published range. Static unit tests shaped on route 00000007--9df3627544 event 1
(641-646.6 s); log replay evidence only, not road tested. Driven directly on XcpRangeAuthority."""
import math

import pytest

import openpilot.starpilot.car.honda.radar as radar_mod
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import KalmanParams
from openpilot.starpilot.car.honda.radar import (LEAD_STAB_STOP_MARGIN_M, STOP_BOUND_CAMERA_OFFSET_M, XCP_RANGE_BLEND_FRAMES,
                                                 BoschALeadPolicy, Track, XcpRangeAuthority, accord_stop_car)

KALMAN_PARAMS = KalmanParams(DT_MDL)
RADAR_ERR = 1.3  # the Accord decoder reads ~+1.26 m long (range-calibration RCA); radar = true + 1.3


class _ModelLead:
  def __init__(self, x_cam, prob=1.0, y=0.0, v=0.0):
    self.x, self.y, self.v, self.prob = [x_cam], [y], [v], prob


def _lead(d, *, v_rel, radar=True, tid=43, y=0.0):
  return {'present': True, 'radar': radar, 'radarTrackId': tid if radar else -1, 'dRel': d, 'yRel': y, 'vRel': v_rel,
          'vLead': 0.0, 'vLeadK': 0.0, 'aLeadK': 0.0, 'aLeadTau': 0.3, 'modelProb': 1.0, 'deprecated': {'fcw': False}}


def _tracks(tid=43):
  return {tid: Track(tid, 0.0, KALMAN_PARAMS)}


def _approach(xr, *, v0=2.9, decel=0.6, gap0=9.0, n=40, radar_err=RADAR_ERR, vision_err=0.0, tracks=None):
  """Close on a stopped lead from v0 at `decel`; radar reads gap + radar_err, vision x - 1.52 reads gap + vision_err."""
  tracks = _tracks() if tracks is None else tracks
  v, gap, out = v0, gap0, []
  for i in range(n):
    err = radar_err[i] if isinstance(radar_err, list) else radar_err
    ml = [_ModelLead(gap + vision_err + STOP_BOUND_CAMERA_OFFSET_M), _ModelLead(0.0, prob=0.0)]
    pub = xr.apply([_lead(gap + err, v_rel=-v), {'present': False}], tracks, None, v, ml, v)[0]
    out.append((v, gap, pub['dRel'], xr.stop_bound[0]))
    gap -= v * DT_MDL
    v = max(v - decel * DT_MDL, 0.0)
  return out


@pytest.fixture(autouse=True)
def _defaults():
  assert radar_mod.LEAD_STAB_STOP_BOUND and radar_mod.LEAD_STAB_DWELL


def test_gate_is_honda_accord_only():
  assert accord_stop_car('HONDA_ACCORD')
  for fp in ('HONDA_ACCORD_9G', 'HONDA_ACCORD_11G', 'HONDA_CIVIC_BOSCH', 'HONDA_CRV_5G', 'HONDA_INSIGHT', '', 'TOYOTA_RAV4'):
    assert not accord_stop_car(fp)
  assert BoschALeadPolicy(car_fingerprint='HONDA_ACCORD').xcp_range.accord_stop
  assert not BoschALeadPolicy(car_fingerprint='HONDA_CIVIC_BOSCH').xcp_range.accord_stop
  assert not BoschALeadPolicy(car_fingerprint='').xcp_range.accord_stop


def test_accord_approach_publishes_vision_bound_well_before_r2():
  """Incident shape: closing on a stopped lead below 3 m/s with the radar 1.3 m long. R2 alone (vEgo < 1.0, raw 1 s spread) never
  bounds while closing at > 1 m/s; the Accord bound engages within ~0.5 s of entering the zone and publishes vision x - 1.52."""
  base = _approach(XcpRangeAuthority())
  acc = _approach(XcpRangeAuthority(accord_stop=True))
  assert not any(sb for v, _, _, sb in base if v >= 1.0)  # R2 never acts on the approach
  first = next(i for i, (_, _, _, sb) in enumerate(acc) if sb)
  assert first <= radar_mod.ACCORD_STOP_MIN_FRAMES + 1 and acc[first][0] > 2.0
  for (_v, gap, d, sb), (_, _, d0, _) in zip(acc, base, strict=True):
    assert d <= d0 + 1e-9  # only ever lowers dRel
    if sb:
      assert d == pytest.approx(gap)  # vision x - 1.52 == true gap here
  assert sum(1 for *_, sb in acc[first:] if sb) == len(acc) - first


def test_accord_hysteresis_holds_between_hold_and_engage_margin():
  """radar-dropout RCA: the hard 1.0 m margin toggled (2.90 -> 3.84 m at 646.30 with excess 0.988). Once engaged the bound now
  holds while the excess stays > 0.2 m, releases at <= 0.2 m, and does not re-engage below the 1.0 m engage margin."""
  errs = [1.3] * 20 + [0.5] * 10 + [0.1] * 5 + [0.5] * 5
  out = _approach(XcpRangeAuthority(accord_stop=True), v0=2.5, decel=0.4, gap0=9.0, n=len(errs), radar_err=errs)
  sb = [x[3] for x in out]
  assert all(sb[10:30])            # engaged at 1.3 m excess and held through the 0.5 m excess phase
  assert not any(sb[30:])          # released at 0.1 m excess; 0.5 m does not re-engage
  for i, (_, gap, d, _) in enumerate(out):
    assert d == pytest.approx(gap if sb[i] else gap + errs[i])
  base = _approach(XcpRangeAuthority(), v0=2.5, decel=0.4, gap0=9.0, n=len(errs), radar_err=errs)
  assert not any(x[3] for x in base[20:30])  # without hysteresis 0.5 m excess passes through


def test_accord_no_engage_without_stable_vision_or_outside_zone():
  # vision snapping +-0.5 m every cycle (spread 1.0 m > ACCORD_STOP_STABLE_M): nothing
  xr, tracks, v, gap = XcpRangeAuthority(accord_stop=True), _tracks(), 2.0, 8.0
  for k in range(30):
    ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M + (0.5 if k % 2 else -0.5)), _ModelLead(0.0, prob=0.0)]
    xr.apply([_lead(gap + RADAR_ERR + 0.5, v_rel=-v), {'present': False}], tracks, None, v, ml, v)
    assert not xr.stop_bound[0]
    gap -= v * DT_MDL
  # above 3.0 m/s, or radar dRel >= 12 m: nothing
  assert not any(sb for *_, sb in _approach(XcpRangeAuthority(accord_stop=True), v0=3.5, decel=0.0, gap0=11.0, n=20))
  assert not any(sb for *_, sb in _approach(XcpRangeAuthority(accord_stop=True), v0=2.5, decel=0.0, gap0=14.0, n=20))


def test_accord_pull_away_is_not_bounded_longer_than_r2():
  """Stopped behind the lead with the bound engaged, then the lead departs (vRel > 0.3): the Accord path is exactly R2,
  so the published range follows the radar as soon as R2 releases; the Accord extension adds no delay."""
  def run(accord):
    xr, tracks, gap = XcpRangeAuthority(accord_stop=accord), _tracks(), 3.0
    ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M), _ModelLead(0.0, prob=0.0)]
    for _ in range(40):  # standstill, radar 1.3 m long: R2 bounds
      xr.apply([_lead(gap + RADAR_ERR, v_rel=0.0), {'present': False}], tracks, None, 0.0, ml, 0.0)
    assert xr.stop_bound[0]
    out, v_lead = [], 0.0
    for _ in range(40):  # lead pulls away at 1.5 m/s^2, ego still stopped
      v_lead += 1.5 * DT_MDL
      gap += v_lead * DT_MDL
      ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M, v=v_lead), _ModelLead(0.0, prob=0.0)]
      out.append(xr.apply([_lead(gap + RADAR_ERR, v_rel=v_lead), {'present': False}], tracks, None, 0.0, ml, 0.0)[0]['dRel'])
    return out
  base, acc = run(False), run(True)
  depart = next(i for i in range(40) if 1.5 * DT_MDL * (i + 1) > radar_mod.ACCORD_STOP_DEPART_VREL)  # vRel > 0.3 from here
  assert depart * DT_MDL <= 0.25
  assert acc[depart:] == pytest.approx(base[depart:])  # departing: identical to R2, no added hold
  assert all(a <= b + 1e-9 for a, b in zip(acc, base, strict=True))
  assert base[-1] > 3.0 + RADAR_ERR  # R2 released and the radar range is published (lead pulled away)


def test_accord_handoff_blends_from_published_bound_not_dead_track():
  """Event 1 646.2 s shape: the bound holds dRel at vision while track 43 is alive; the track vanishes and the lead flips to vision.
  Before, the blend started from the unbounded 4.26 m and published 3.84 m against vision 2.85 m at n=3. Now it starts from the
  published bound (or skips straight to the nearer vision value) and never exceeds vision."""
  def run(accord):
    xr, tracks, v, gap = XcpRangeAuthority(accord_stop=accord), _tracks(), 0.42, 3.2
    for _ in range(30):
      ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M), _ModelLead(0.0, prob=0.0)]
      xr.apply([_lead(gap + 1.3, v_rel=-v), {'present': False}], tracks, None, v, ml, v)
      gap -= v * DT_MDL
    out = []
    for _ in range(XCP_RANGE_BLEND_FRAMES + 2):  # track 43 gone; lead is vision-only
      ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M), _ModelLead(0.0, prob=0.0)]
      out.append((gap, xr.apply([_lead(gap, v_rel=-v, radar=False), {'present': False}], {}, None, v, ml, v)[0]['dRel']))
      gap -= v * DT_MDL
    return out
  base, acc = run(False), run(True)
  assert max(d - g for g, d in base) > 0.5  # the old farther jump is reproduced
  assert all(d <= g + 1e-6 for g, d in acc)
  assert all(da <= db + 1e-9 for (_, da), (_, db) in zip(acc, base, strict=True))


def test_other_cars_unchanged_byte_identical():
  """accord_stop False (every other car) gives the same published leads as the code path before ACCORD_STOP_*, on a mixed
  approach / standstill / handoff / departure sequence; the Accord path is never farther than it."""
  import random
  rnd = random.Random(11)
  plain, acc = XcpRangeAuthority(), XcpRangeAuthority(accord_stop=True)
  ref = XcpRangeAuthority()
  ref._stop_bound = lambda index, lead, model_leads: _r2_reference(ref, index, lead, model_leads)  # the pre-change R2 body
  tracks_a, tracks_b = _tracks(), _tracks()
  for k in range(600):
    v = rnd.choice([0.0, 0.4, 0.9, 1.5, 2.5, 4.0])
    gap = rnd.uniform(2.0, 14.0)
    radar = k % 37 < 30
    ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M + rnd.uniform(-0.3, 0.3), prob=rnd.choice([1.0, 0.5])), _ModelLead(0.0, prob=0.0)]
    ld = [_lead(gap + rnd.uniform(-0.5, 2.0), v_rel=rnd.uniform(-2.0, 1.0), radar=radar), {'present': False}]
    if k % 53 == 0:
      ld[0] = {'present': False}
    tr = tracks_a if k % 41 < 35 else {}
    a = plain.apply([dict(x) for x in ld], tr, None, v, ml, v)[0]
    b = ref.apply([dict(x) for x in ld], tr, None, v, ml, v)[0]
    c = acc.apply([dict(x) for x in ld], tracks_b if tr else {}, None, v, ml, v)[0]
    assert a == b
    if a.get('present'):
      assert c['dRel'] <= a['dRel'] + 1e-9 or not math.isfinite(a['dRel'])


def _old_path():
  """XcpRangeAuthority with the pre-ACCORD_STOP_* rule R2 body: what every car, the Accord included, published before."""
  ref = XcpRangeAuthority()
  ref._stop_bound = lambda index, lead, model_leads: _r2_reference(ref, index, lead, model_leads)
  return ref


def test_params_fallback_is_isolated_in_tests():
  assert radar_mod._car_fingerprint_from_params() == ''  # conftest: no dependence on the device's CarParams
  assert not BoschALeadPolicy().xcp_range.accord_stop


@pytest.mark.parametrize('nearer', [0.8, 1.2, 1.6, 1.9, 2.5])
def test_accord_handoff_to_nearer_source_while_track_alive_never_farther(nearer):
  """Reviewer repro: 0.5 m/s, bound engaged with the radar 1.3 m long, track 43 still in `tracks`, then the lead flips to a
  non-radar source `nearer` m inside vision x - 1.52. The Accord path must never publish farther than the old code on any cycle."""
  def run(xr):
    tracks, v, gap, out = _tracks(), 0.5, 4.0, []
    for k in range(40):
      ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M), _ModelLead(0.0, prob=0.0)]
      ld = _lead(gap + RADAR_ERR, v_rel=-v) if k < 25 else _lead(gap - nearer, v_rel=-v, radar=False)
      out.append(xr.apply([ld, {'present': False}], tracks, None, v, ml, v)[0]['dRel'])
      gap -= v * DT_MDL
    return out
  old, acc = run(_old_path()), run(XcpRangeAuthority(accord_stop=True))
  assert all(a <= b + 1e-9 for a, b in zip(acc, old, strict=True)), [(round(a, 3), round(b, 3)) for a, b in zip(acc, old, strict=True)]


@pytest.mark.parametrize('seed', range(12))
def test_accord_never_farther_than_old_code_on_continuous_trajectories(seed):
  """Continuous standstill / creep trajectories (stable vision, radar 2.3-2.5 m long so R2 sits on its margin, mixed source
  handoffs with the old track alive or gone, dwell holds, dropouts, departures): Accord <= old code on every cycle, and the
  non-Accord authority is identical to the old code."""
  import random
  rnd = random.Random(seed)
  old, plain, acc = _old_path(), XcpRangeAuthority(), XcpRangeAuthority(accord_stop=True)
  gap, v, v_lead, tid, radar, err = 6.0, 0.0, 0.0, 43, True, 2.4
  for k in range(800):
    if k % 60 == 0:
      v = rnd.choice([0.0, 0.0, 0.05, 0.3, 0.6, 1.5, 2.5])
      v_lead = rnd.choice([0.0, 0.0, 0.0, 0.5])
    if rnd.random() < 0.04:
      radar = not radar
    if rnd.random() < 0.02:
      tid = rnd.choice([43, 44, 45])
    if rnd.random() < 0.05:
      err = rnd.uniform(2.3, 2.5) if rnd.random() < 0.7 else rnd.uniform(-1.0, 1.5)
    gap = max(gap + (v_lead - v) * DT_MDL, 1.0)
    if gap <= 1.0:
      v = 0.0
    tracks = {tid: Track(tid, 0.0, KALMAN_PARAMS)} if rnd.random() < 0.85 else {}
    ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M + rnd.uniform(-0.05, 0.05)), _ModelLead(0.0, prob=0.0)]
    d = gap + err + rnd.uniform(-0.05, 0.05) if radar else gap + rnd.uniform(-0.8, 0.3)
    ld = [_lead(d, v_rel=v_lead - v, radar=radar, tid=tid), {'present': False}]
    if k % 97 == 0:
      ld[0] = {'present': False}
    a = old.apply([dict(x) for x in ld], tracks, None, v, ml, v)[0]
    b = plain.apply([dict(x) for x in ld], tracks, None, v, ml, v)[0]
    c = acc.apply([dict(x) for x in ld], tracks, None, v, ml, v)[0]
    assert a == b
    assert a.get('present', False) == c.get('present', False)
    if a.get('present', False):
      assert c['dRel'] <= a['dRel'] + 1e-9, (k, a['dRel'], c['dRel'])
      assert {kk: vv for kk, vv in c.items() if kk != 'dRel'} == {kk: vv for kk, vv in a.items() if kk != 'dRel'}


def test_accord_pull_away_together_not_bounded():
  """Ego and lead pulling away together: the lead departs (vRel > 0.3), then ego accelerates harder so vRel falls back below 0.3
  with vEgo between 1 and 3 m/s. The departure latch keeps the Accord bound off; published range equals the old code."""
  def run(xr):
    tracks, gap, v, v_lead, out = _tracks(), 3.0, 0.0, 0.0, []
    for _ in range(40):  # standstill, radar 1.3 m long
      ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M), _ModelLead(0.0, prob=0.0)]
      xr.apply([_lead(gap + RADAR_ERR, v_rel=0.0), {'present': False}], tracks, None, 0.0, ml, 0.0)
    for k in range(120):
      v_lead = min(v_lead + 1.5 * DT_MDL, 3.0)
      if k >= 6:
        v = min(v + 2.0 * DT_MDL, 3.0)
      gap += (v_lead - v) * DT_MDL
      ml = [_ModelLead(gap + STOP_BOUND_CAMERA_OFFSET_M, v=v_lead), _ModelLead(0.0, prob=0.0)]
      p = xr.apply([_lead(gap + RADAR_ERR, v_rel=v_lead - v), {'present': False}], tracks, None, v, ml, v)[0]
      out.append((v, v_lead - v, p['dRel']))
    return out
  old, acc = run(_old_path()), run(XcpRangeAuthority(accord_stop=True))
  assert any(1.0 <= v < 3.0 and abs(vr) < 0.3 for v, vr, _ in acc)  # the together-band the reviewer named is exercised
  depart = next(i for i, (_, vr, _) in enumerate(acc) if vr > radar_mod.ACCORD_STOP_DEPART_VREL)
  assert depart * DT_MDL <= 0.25
  assert [d for *_, d in acc[depart:]] == pytest.approx([d for *_, d in old[depart:]])


def _r2_reference(xr, index, lead, model_leads):
  """Verbatim copy of the rule R2 _stop_bound body from before ACCORD_STOP_*."""
  if not radar_mod.LEAD_STAB_STOP_BOUND or model_leads is None or index != 0:
    return lead
  m = model_leads[index]
  hist = xr.vis_hist[index]
  vx = float(m.x[0])
  if not (xr._v_ego < radar_mod.LEAD_STAB_STOP_V_EGO and float(m.prob) >= radar_mod.LEAD_STAB_STOP_PROB
          and len(hist) >= radar_mod.LEAD_STAB_STOP_MIN_FRAMES
          and abs(-float(m.y[0]) - float(lead['yRel'])) < radar_mod.LEAD_STAB_STOP_DY_M and math.isfinite(vx)):
    return lead
  xs = [x for _, x in hist]
  if not all(math.isfinite(x) for x in xs) or max(xs) - min(xs) >= radar_mod.LEAD_STAB_STOP_STABLE_M:
    return lead
  bound = vx - STOP_BOUND_CAMERA_OFFSET_M
  if float(lead['dRel']) - bound > LEAD_STAB_STOP_MARGIN_M:
    lead = dict(lead)
    lead['dRel'] = bound
    xr.stop_bound[index] = True
  return lead
