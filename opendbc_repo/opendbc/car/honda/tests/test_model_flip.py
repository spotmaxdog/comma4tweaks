"""The open road's held gas while the plan source flips between the model and the cruise plan (bosch_longitudinal.MODEL_FLIP_S), through
the real BoschLongitudinal. `installed` is the same car without it. Simulated only; the flips are those of route 00000045 seg 41."""
import copy
import random

import pytest

from opendbc.car.honda import bosch_longitudinal as bl
from opendbc.car.honda.bosch_dwl import MODE_HOLD, MPH
from opendbc.car.honda.bosch_lead_hold import FollowLead
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, frame

FLIP_S = bl.MODEL_FLIP_S  # before installed() changes it
SPEEDS = [30.0, 45.0, 60.0, 74.0, 80.0]


def drive(lon, s, source="cruise", under=0.0, accel=None, off=-1.0, vs=74.0, clear=True, lead=None, pitch=0.0, a=0.0, **kw):
  """s seconds at `off` mph from the set speed; the plan is `under` below the cruise plan's own ask, or accel. (accel, gas, force, braking)"""
  cc, cs = frame(v=(vs + off) * MPH, **kw)
  cs.out.aEgo = a
  cc.hudControl.setSpeed = vs * MPH / lon.set_speed_factor
  lon.set_plan_source(source)
  lon.set_road_clear(clear)
  lon.set_follow_lead(lead)
  lon.observe_orientation([0.0, pitch, 0.0])
  plan = lon.dwl.cruise_request(cs.out.vEgo, vs * MPH) - under if accel is None else accel
  return [lon.update(cc, cs, plan) for _ in range(max(1, round(s / DT)))]


def held(vs=74.0, off=-1.0):
  lon = accord(source="cruise")
  lon.set_factors(0.47, 0.1)
  lon.gas_alpha_store.maybe_save = lambda *_: None  # its writer thread cannot be copied
  drive(lon, 2.0, vs=vs, off=0.0)  # there first: the way up is the plan's
  drive(lon, 20.0, vs=vs, off=off)
  assert lon.dwl_mode == MODE_HOLD and lon.dwl.gas is not None
  return lon


def installed(monkeypatch):
  monkeypatch.setattr(bl, "MODEL_FLIP_S", -1.0)
  monkeypatch.setattr(bl, "HOLD_OVER_MAX", 0.0)


def flips(lon, vs, seed=3, frames=200, under=0.005):
  rng, out, run = random.Random(seed), [], 0
  for _ in range(frames):  # 0.06 s a plan: nearly the planner's 0.05
    source = rng.choice([("cruise", 0.0), ("e2e", under)])
    run = run + 1 if source[0] == "e2e" else 0
    if run * 3 * DT >= FLIP_S:  # longer is no flip: the model's plan takes over, with the gas for what it asks
      source, run = ("cruise", 0.0), 0
    out += drive(lon, 3 * DT, *source, vs=vs)
  return [f[1] for f in out]


@pytest.mark.parametrize("vs", SPEEDS)
def test_the_gas_stands_still_through_the_flips(vs):
  gas = flips(held(vs), vs)
  assert max(gas) - min(gas) < 20.0


@pytest.mark.parametrize("vs", SPEEDS)
def test_nor_does_a_model_a_little_under_the_cruise_plan_fade_it(vs):
  gas = flips(held(vs), vs, under=0.04)
  assert all(b >= a for a, b in zip(gas, gas[1:]))  # 1 mph short: the hold only ever presses a little more


def test_that_the_flips_moved_it_before(monkeypatch):
  installed(monkeypatch)
  gas = flips(held(), 74.0)
  assert max(gas) - min(gas) > 40.0


@pytest.mark.parametrize("vs", SPEEDS)
@pytest.mark.parametrize("under", [0.06, 0.1, 0.3, 1.0, 3.0])
def test_a_real_slowdown_of_the_model_passes_on_its_first_frame(vs, under, monkeypatch):
  new = held(vs)
  drive(new, 0.06, "e2e", 0.005, vs=vs)
  assert new.dwl.gas is not None
  old = copy.deepcopy(new)
  got = drive(new, 1.0, "e2e", under, vs=vs)
  assert new.dwl.gas is None
  installed(monkeypatch)
  stock = drive(old, 1.0, "e2e", under, vs=vs)
  assert [f[3] for f in got] == [f[3] for f in stock] and all(f[1] <= g[1] + 1e-6 for f, g in zip(got, stock))


def test_a_model_plan_just_under_the_cruise_plan_takes_over_after_a_moment():
  same, under = held(), held()
  drive(same, 5.0, "e2e", 0.015)
  assert same.dwl.gas is not None          # no less than the cruise plan asks: any length of it
  drive(under, 0.4, "e2e", 0.04)
  assert under.dwl.gas is not None
  drive(under, 0.2, "e2e", 0.04)
  assert under.dwl.gas is None


@pytest.mark.parametrize("change", [dict(clear=False), dict(lead=FollowLead(60.0, 33.0, 0.0, 99.0, 0.0)), dict(gas=True), dict(brake=True),
                                    dict(state="stopping"), dict(state="off"), dict(source="lead0"), dict(source=None), dict(vs=70.0)])
def test_a_lead_a_stop_the_driver_or_a_new_set_speed_ends_it_at_once(change):
  lon = held()
  drive(lon, 0.06, "e2e", 0.005)
  assert lon.dwl.gas is not None
  drive(lon, DT, **{"source": "e2e", "under": 0.005, **change})
  assert lon.dwl.gas is None


def test_nothing_is_held_that_was_not_held_before():
  lon = accord(source="e2e")
  drive(lon, 5.0, "e2e", 0.005)
  assert lon.dwl.gas is None


@pytest.mark.parametrize("vs", SPEEDS)
@pytest.mark.parametrize("pitch", [-0.04, -0.02, 0.0, 0.03])
def test_never_more_gas_than_either_plan_got_before_and_the_same_brakes(vs, pitch, monkeypatch):
  """Every model frame against copies of the car: without the ride-through, and on a steady cruise plan at its own ask."""
  rng, lon, off, rode = random.Random(int(vs) + round(1000 * pitch)), held(vs), -1.0, 0
  for _ in range(250):
    off = min(max(off + rng.uniform(-0.1, 0.1), -4.0), 4.0)
    source, under = rng.choice([("cruise", 0.0), ("e2e", rng.uniform(0.0, 0.08)), ("e2e", 0.0)])
    kw = dict(vs=vs, off=off, pitch=pitch)
    if source == "e2e":
      model, cruise = copy.deepcopy(lon), copy.deepcopy(lon)
      with monkeypatch.context() as m:
        installed(m)
        stock = drive(model, DT, source, under, **kw)[0]
      cruise.cruise_source_s = 1.0
      steady = drive(cruise, DT, "cruise", **kw)[0]
    out = drive(lon, DT, source, under, **kw)[0]
    if source == "e2e":
      rode += lon.dwl.gas is not None
      assert out[3] == stock[3] and out[1] <= max(stock[1], steady[1]) + 1e-6
    drive(lon, 2 * DT, source, under, **kw)
  assert rode > 20


@pytest.mark.parametrize("vs", SPEEDS)
@pytest.mark.parametrize("ceiling", [0.02, 0.05, 0.07])
def test_under_a_ceiling_the_flips_send_what_the_cruise_plan_does(vs, ceiling):
  """A speed limit or a curve just below the set speed: the cruise plan itself asks a little less than usual."""
  flip = held(vs)
  drive(flip, 0.1, under=ceiling, vs=vs)
  steady = copy.deepcopy(flip)
  for _ in range(50):
    assert drive(flip, 0.06, "e2e", ceiling + 0.005, vs=vs)[-1][1] <= drive(steady, 0.06, under=ceiling, vs=vs)[-1][1] + 1e-6
    assert flip.dwl.gas is not None
    drive(flip, 0.04, under=ceiling, vs=vs)
    drive(steady, 0.04, under=ceiling, vs=vs)


def after_a_hold(accel, seconds=3.0, off=-1.0, **kw):
  """The gas before the model's plan `accel` ends a hold at 45 mph, and in each frame after, the car doing what is asked."""
  lon = held(45.0, off=off)
  before = lon.gas
  return before, [f[1] for f in drive(lon, seconds, "e2e", accel=accel, a=accel, off=off, vs=45.0, **kw)], lon


@pytest.mark.parametrize("accel", [0.0, -0.02, -0.05, -0.1])
def test_a_mild_slowdown_that_ends_the_hold_does_not_raise_the_gas(accel):
  before, gas, lon = after_a_hold(accel)
  assert lon.dwl.gas is None and max(gas) <= before + 10.0


@pytest.mark.parametrize("seconds", [1.0, 5.0, 15.0])
@pytest.mark.parametrize("vs", [30.0, 45.0, 60.0])
def test_nor_do_the_flips_that_come_back_after_it(vs, seconds):
  """The hold forgets the episode after EDGE_MEMORY_S, so the flips do not bring it back: the plan's own gas must fit too."""
  lon = held(vs, off=0.0)
  before = lon.gas
  drive(lon, seconds, "e2e", accel=-0.04, a=-0.04, off=0.0, vs=vs)
  assert lon.dwl.gas is None
  rng, gas = random.Random(5), []
  for _ in range(100):
    gas += [f[1] for f in drive(lon, 3 * DT, *rng.choice([("cruise", 0.0), ("e2e", 0.005)]), off=0.0, vs=vs)]
  assert max(gas) < before + 20.0


@pytest.mark.parametrize("event", [dict(clear=False), dict(source="cruise"), dict(source=None)])
def test_nor_does_a_camera_lead_or_another_source(event):
  before, _, lon = after_a_hold(-0.02)
  gas = [f[1] for f in drive(lon, 2.0, **{"source": "e2e", "accel": -0.02, "a": -0.02, "vs": 45.0, **event})]
  assert max(gas) <= before + 10.0


def test_nor_does_a_deeper_dip():
  before, _, lon = after_a_hold(-0.02)
  assert min(f[1] for f in drive(lon, 1.0, "e2e", accel=-0.15, a=-0.15, vs=45.0)) < before - 20.0
  assert not lon.bosch_braking
  assert max(f[1] for f in drive(lon, 2.0, "e2e", accel=-0.02, a=-0.02, vs=45.0)) <= before + 10.0


@pytest.mark.parametrize("vs", [60.0, 75.0, 80.0])
@pytest.mark.parametrize("off", [-2.0, -3.0])
@pytest.mark.parametrize("pitch", [0.03, 0.04])
def test_a_mild_plan_on_a_long_climb_keeps_the_gas_the_hill_needs(vs, off, pitch):
  """The held cruise plan asks up to +0.44 there. Taken for a lookup that is too high, that cut the gas, and the car sagged into a push."""
  lon = held(vs)
  drive(lon, 20.0, off=off, pitch=pitch, vs=vs)
  before = lon.dwl.gas
  assert before is not None and lon.dwl.cruise_request((vs + off) * MPH, vs * MPH) > 0.1
  gas = [f[1] for f in drive(lon, 5.0, "e2e", accel=-0.01, a=-0.01, off=off, pitch=pitch, vs=vs)]
  assert lon.dwl.gas is None
  assert before - 15.0 < min(gas) and max(gas) <= before


def test_the_gas_rises_for_a_car_that_falls_behind_and_for_a_speed_up():
  before, _, lon = after_a_hold(-0.02)
  climb = [f[1] for f in drive(lon, 1.0, "e2e", accel=-0.02, a=-0.02, vs=45.0, pitch=0.04)]
  assert climb[-1] > before + 40.0         # the lookup has the grade in it
  assert drive(lon, 2.0, "e2e", accel=-0.02, a=-0.3, vs=45.0, pitch=0.04)[-1][1] > climb[-1] + 50.0
  assert lon.hold_over == 0.0
  _, _, lon = after_a_hold(-0.02)
  drive(lon, DT, "e2e", accel=0.15, vs=45.0)
  assert lon.hold_over == 0.0              # getting up to speed is not held back


@pytest.mark.parametrize("accel", [-0.1, -0.02, 0.0, 0.08])
@pytest.mark.parametrize("a", [-0.3, 0.0, 0.3])
def test_it_only_ever_lowers_the_gas(accel, a):
  _, _, lon = after_a_hold(-0.02, off=0.0)  # at the set speed: 1 mph short the held gas is nearly the lookup's
  assert lon.hold_over > 30.0
  plain = copy.deepcopy(lon)
  plain.hold_over = 0.0
  for _ in range(100):
    # what each learns of its own hand-over differs by up to 0.17 units of gas in 2 s: not what is asked here
    plain.bosch_gas_factor, plain.bosch_wind_factor = lon.bosch_gas_factor, lon.bosch_wind_factor
    out, stock = drive(lon, DT, "e2e", accel=accel, a=a, vs=45.0)[0], drive(plain, DT, "e2e", accel=accel, a=a, vs=45.0)[0]
    assert out[1] <= stock[1] + 1e-6 and out[3] == stock[3]


def test_a_held_gas_over_the_lookup_adds_nothing_to_it():
  lon = held(74.0)
  assert lon.hold_over > 0.0
  drive(lon, 1.0, pitch=-0.03)  # the lookup is under it on a descent
  assert lon.dwl.gas is not None and lon.hold_over == 0.0


@pytest.mark.parametrize("change", [dict(brake=True), dict(gas=True), dict(accel=-1.0)])
def test_the_driver_and_a_brake_clear_it(change):
  _, _, lon = after_a_hold(-0.02)
  drive(lon, 2 * DT, **{"source": "e2e", "accel": -0.02, "vs": 45.0, **change})
  assert lon.hold_over == 0.0


def test_switching_drive_with_load_off_clears_it():
  _, _, lon = after_a_hold(-0.02)
  lon.set_dwl(False)
  assert lon.hold_over == 0.0
