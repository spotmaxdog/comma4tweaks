"""The two held gases of Drive with Load together, through the real BoschLongitudinal: the open road's (bosch_dwl.HighwayThrottle) and
the one behind a lead (bosch_lead_hold.LeadHold), with the plan source flipping between them. No road evidence."""
import itertools
import math
import random

import pytest

from opendbc.car.honda.bosch_dwl import GLIDE_GAS_RAMP, MODE_HOLD, MODE_RECOVER, MPH
from opendbc.car.honda.bosch_lead_hold import HOLD_GAS_MAX, HOLD_STILL, LEAD_GAS_LESS, FollowLead, LeadHold
from opendbc.car.honda.bosch_longitudinal import get_honda_bosch_wind_brake_mps2
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, frame

VS = 70 * MPH
SOURCES = ("lead0", "lead1", "e2e", "cruise_shaped", "cruise")
STEP = GLIDE_GAS_RAMP * DT + 1e-6


def lead(gap=60.0, closing=0.0, a=0.0, v=VS):
  return FollowLead(gap, v - closing, closing, gap / closing if closing > 0.0 else math.inf, a)


def car(factor=0.556, wind=0.1, dwl=True):
  lon = accord(source="cruise", dwl=dwl)
  lon.set_factors(factor, wind)
  lon.gas_alpha = 0.042
  return lon


def without_holds(lon):
  """The same car with nothing held: LOAD / GLIDE / RECOVER and the lead's coast band, as before either hold."""
  lon.dwl.throttle.update = lambda *args, **kwargs: None
  lon.lead_hold.update = lambda *args, **kwargs: None
  return lon


def drive(lon, accel=0.0, source="cruise", who=None, s=DT, v=VS, a_ego=0.0, pitch=0.0, v_set=VS, **kw):
  """s seconds of one plan; every frame's (accel, gas, force, braking). A cruise plan has no lead."""
  cc, cs = frame(v=v, **kw)
  cc.hudControl.setSpeed, cs.out.aEgo = v_set, a_ego
  lon.set_plan_source(source)
  lon.set_follow_lead(who if source != "cruise" else None)
  lon.observe_orientation([0.0, pitch, 0.0])
  return [lon.update(cc, cs, accel) for _ in range(max(1, round(s / DT)))]


def held(which, **kw):
  """A car whose gas is held on the open road or behind a lead."""
  lon = car(**kw)
  if which == "open road":
    drive(lon, s=4.0)
    assert lon.dwl_mode == MODE_HOLD and lon.dwl.gas is not None
  else:
    drive(lon, 0.05, "lead0", lead(), s=4.0)
    assert lon.dwl_mode == MODE_HOLD and lon.lead_hold.holding and lon.dwl.gas is None
  return lon


HOLDS = ("open road", "lead")


def sent(out):
  """GAS_COMMAND as create_acc_commands packs it; 0 where it cuts the gas."""
  _, gas, force, braking = out
  return 0.0 if braking or force <= -0.2 else gas


# ---- the gas

@pytest.mark.parametrize("seed", range(6))
@pytest.mark.parametrize("pitch", [0.0, 0.02, -0.01])
def test_the_gas_never_steps_while_the_plan_source_flips(seed, pitch):
  """Another source every 1 to 2 s: no step over the ramp, and always a number. The plan itself moves slowly (the planner takes the
  lowest of its candidates, so they are equal where the source flips)."""
  rng = random.Random(seed)
  lon, last, seen, v, source = car(factor=rng.choice([0.3, 0.556, 0.9])), None, set(), VS - rng.choice([0.0, 0.8]), "cruise"
  plan = 0.0
  drive(lon, s=3.0, v=v, pitch=pitch)
  for _ in range(60):
    source = rng.choice([other for other in SOURCES if other != source])
    who = lead(rng.uniform(50.0, 90.0)) if source != "e2e" or rng.random() < 0.6 else None  # the model's plan also without a lead
    goal = rng.uniform(-0.02, 0.08)
    for _ in range(int(rng.uniform(1.0, 2.0) / DT)):
      plan += min(max(goal - plan, -0.2 * DT), 0.2 * DT)
      out = drive(lon, plan, source, who, v=v, pitch=pitch)[0]
      assert not out[3] and out[1] is not None and math.isfinite(out[1]) and math.isfinite(out[0])
      assert last is None or abs(sent(out) - last) <= STEP
      last = sent(out)
    seen.add((source, lon.dwl.gas is not None, lon.lead_hold.holding))
  assert ("cruise", True, False) in seen and any(holding for _, _, holding in seen)


def test_the_two_holds_want_nearly_the_same_gas():
  """One table (behind a lead LEAD_GAS_LESS lower), so a lead that comes or goes on a flat road hardly moves the foot."""
  lon = held("open road")
  open_road = lon.gas
  drive(lon, 0.0, "lead0", lead(), s=2.0)
  assert lon.lead_hold.holding and abs(lon.gas - open_road) < LEAD_GAS_LESS + HOLD_STILL
  gas = [sent(out) for out in drive(lon, 0.0, s=2.0)]  # back within 3 s: the open road's hold goes on, the wait included
  assert lon.dwl.gas is not None and max(gas) - min(gas) < LEAD_GAS_LESS + HOLD_STILL


@pytest.mark.parametrize("which", HOLDS)
def test_leaving_a_hold_ramps_to_whatever_drives_next(which):
  for source, accel, factor in itertools.product(("e2e", "cruise_stop", None), (0.0, 0.3), (0.3, 0.9)):
    lon = held(which, factor=factor)
    gas = [lon.gas] + [out[1] for out in drive(lon, accel, source, s=3.0)]
    assert lon.dwl.gas is None and max(abs(b - a) for a, b in zip(gas, gas[1:])) <= STEP
    assert not lon.hold_release                      # it got there


@pytest.mark.parametrize("which", HOLDS)
def test_a_plan_that_slows_the_car_is_not_ramped_down_to(which):
  # on a climb: the force of a plan of -0.4 is still over 0 there, and a ramp would keep pushing for most of a second
  lon = held(which)
  drive(lon, 0.2, "cruise" if which == "open road" else "lead0", lead(v=VS - 1.8), s=40.0, v=VS - 1.8, pitch=0.05)
  gas = lon.gas
  assert lon.dwl_mode == MODE_HOLD and gas > 260.0
  drive(lon, -0.4, "e2e", s=2 * DT, v=VS - 1.8, pitch=0.05)
  assert not lon.bosch_braking and lon.gas < gas - 4.0 * STEP  # two frames of ramp would be 2


# ---- the brake

@pytest.mark.parametrize("source", [*SOURCES, "cruise_stop", None])
@pytest.mark.parametrize("which", HOLDS)
def test_a_brake_request_from_any_source_wins_on_the_same_frame(which, source):
  for accel, hill in itertools.product((-0.6, -1.5, -3.5), (0.0, -0.03)):
    lon, plain = held(which), without_holds(car())
    drive(plain, 0.0 if which == "open road" else 0.05, "cruise" if which == "open road" else "lead0", lead(), s=4.0)
    plain.set_factors(lon.bosch_gas_factor, lon.bosch_wind_factor)
    for one in (lon, plain):
      one.gas_alpha = 0.042
      one.hill_pitch = hill
    a, b = (drive(one, accel, source, lead(closing=2.0), pitch=hill)[0] for one in (lon, plain))
    assert a[3] and b[3] and sent(a) == 0.0
    assert a[0] == pytest.approx(b[0], abs=1e-9)     # and as hard as without the hold
    assert lon.dwl_mode != MODE_HOLD


def test_no_brake_is_later_or_softer_than_without_the_holds():
  """The same random plans, leads, sources and hills with both holds and with none, learners running."""
  rng = random.Random(3)
  for wind in (0.1, 0.6, 1.5):
    joint, plain = car(0.4, wind), without_holds(car(0.4, wind))
    plan, was, brakes, holds, v = 0.0, False, 0, set(), VS
    for _ in range(120):
      source, pitch = rng.choice(SOURCES), rng.choice([0.0, 0.0, 0.02, -0.03])
      ask = rng.choice([0.0, 0.05, 0.1, -0.04, -0.2, -0.4, -0.8, -2.0])
      who = lead(rng.uniform(35.0, 90.0), rng.choice([0.0, 0.0, 0.5, 2.0]), rng.choice([0.0, 0.0, -0.8])) if rng.random() < 0.8 else None
      off = rng.choice([0.0, 0.0, -1.5, 1.0])
      for _ in range(int(rng.uniform(0.5, 4.0) / DT)):
        plan += min(max(ask - plan, -2.5 * DT), DT)
        v += min(max(VS + off - v, -DT), DT)
        a_ego = plan + rng.gauss(0.0, 0.15)
        a, b = (drive(one, plan, source, who, v=v, a_ego=a_ego, pitch=pitch)[0] for one in (joint, plain))
        assert joint.bosch_wind_factor <= plain.bosch_wind_factor + 1e-3
        assert a[3] or not b[3] or was               # an onset without the holds: the car with them brakes by then
        if b[3] and not was:
          brakes += 1
        was = b[3]
        if a[3]:
          assert sent(a) == 0.0
          # the Accord's paddle rolloff (ShallowBrakeRamp) can leave the two controllers one ramp step apart: 0.6 m/s^2/s * 0.02 s
          assert not b[3] or a[0] <= b[0] + 0.6 * 2 * DT + 1e-6
        holds.add((joint.dwl.gas is not None, joint.lead_hold.holding))
    assert brakes > 10 and {(True, False), (False, True), (False, False)} <= holds


# ---- ACCEL_COMMAND

def test_accel_command_belongs_to_the_held_gas_in_both_holds_and_in_the_wait_between():
  lon, checked = car(), set()
  drive(lon, s=3.0)
  for i in range(60):
    source = ("lead0", "cruise", "e2e", "cruise", "cruise_shaped", "cruise")[i % 6]
    for _ in range(round(1.2 / DT)):
      out = drive(lon, 0.05, source, lead(), v=VS - 0.5, pitch=0.01)[0]
      if lon.dwl.gas is None and lon.dwl_mode != MODE_HOLD:
        continue
      accel, gas, _, braking = out
      force = max((gas / HOLD_GAS_MAX * 2.2 - 0.2) / lon.bosch_gas_factor - lon.gas_alpha, 0.0)
      road = 9.81 * math.sin(lon.hill_pitch) + lon.bosch_wind_factor * get_honda_bosch_wind_brake_mps2(VS - 0.5)
      assert not braking and accel == pytest.approx(force - road, abs=1e-3)
      checked.add((source, lon.dwl_active))
  assert {("lead0", False), ("cruise", False), ("cruise", True), ("e2e", False), ("cruise_shaped", False)} <= checked


# ---- the learners

def test_the_gas_factor_never_learns_behind_a_lead():
  """Below the open road's band it does (a low factor would starve the push), and that is remembered for 3 s: not for a lead's frames."""
  lon = held("open road")
  under = VS - 5.5 * MPH
  drive(lon, 0.5, s=2.0, v=under)
  assert lon.dwl.throttle.fell_out and lon.dwl_mode == MODE_RECOVER
  before = lon.bosch_gas_factor
  drive(lon, 0.5, s=0.1, v=under, a_ego=-0.2)
  assert lon.bosch_gas_factor > before
  drive(lon, 0.05, "lead0", lead(v=under), s=0.6, v=under)  # the hold behind the lead settles
  before = lon.bosch_gas_factor, lon.gas_alpha
  drive(lon, 0.05, "lead0", lead(v=under), s=1.0, v=under, a_ego=-0.2)
  assert lon.lead_hold.holding and lon.dwl.throttle.fell_out
  assert (lon.bosch_gas_factor, lon.gas_alpha) == before


@pytest.mark.parametrize("which", HOLDS)
def test_either_hold_only_ever_lowers_the_wind_factor(which):
  lon = held(which, wind=1.0)
  for a_ego in (-0.3, 0.3):
    before = lon.bosch_wind_factor
    drive(lon, 0.05, "cruise" if which == "open road" else "lead0", lead(), s=2.0, a_ego=a_ego)
    assert 0.9 < lon.bosch_wind_factor / before < 1.0


# ---- off, and bad numbers

def test_drive_with_load_off_ignores_everything_it_is_told():
  rng, told, plain = random.Random(1), car(dwl=False), car(dwl=False)
  for lon in (told, plain):
    for hold in (lon.dwl.throttle, lon.lead_hold):
      hold.update = None                             # calling it would raise
  for _ in range(60):
    accel, v, pitch = rng.uniform(-1.5, 0.6), rng.uniform(5.0, 38.0), rng.uniform(-0.03, 0.03)
    a = drive(told, accel, rng.choice(SOURCES), lead(), s=0.6, v=v, pitch=pitch)
    assert a == drive(plain, accel, None, s=0.6, v=v, pitch=pitch)
  assert not told.hold_release


@pytest.mark.parametrize("which", HOLDS)
def test_one_bad_plan_does_not_stick(which):
  lon = held(which)
  source = "cruise" if which == "open road" else "lead0"
  drive(lon, math.nan, source, lead())
  assert all(math.isfinite(out[1]) for out in drive(lon, 0.05, source, lead(), s=2.0))
  assert lon.dwl_mode == MODE_HOLD


def test_the_lead_hold_drops_a_bad_gas():
  hold, gas = LeadHold(DT), math.nan
  for _ in range(100):
    gas = hold.update(0.05, VS, VS, 0.0, lead(), gas)
  assert hold.holding and 80.0 < gas < 140.0
