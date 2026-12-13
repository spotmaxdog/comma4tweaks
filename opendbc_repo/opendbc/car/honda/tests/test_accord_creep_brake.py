"""Accord Bosch-A low-speed stop: hybrid creep feedforward (bosch_longitudinal) and the crawl-hold low-speed brake
(bosch_low_speed_brake hold_to_crawl). Incident shape: route 7 ev1, plan -0.17..-0.20 at 0.42-0.47 m/s, aEgo ~0."""
import random
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.honda.bosch_longitudinal import (BOSCH_A_BRAKE_MIN_HOLD_S, CREEP_FF_BP, CREEP_FF_V, BoschLongitudinal,
                                                  qualified)
from opendbc.car.honda import bosch_low_speed_brake as lsb
from opendbc.car.honda.bosch_low_speed_brake import LowSpeedBrakeAssist, NEG_LIMIT, V_HOLD_MIN, V_MAX, V_RESET
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags

DT = 2 * DT_CTRL


def car(identity=CAR.HONDA_ACCORD, hybrid=True):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  if hybrid:
    cp.flags |= HondaFlags.HYBRID.value
  return BoschLongitudinal(cp, CarControllerParams(cp))


def inputs(speed, measured=0.0, state="pid", active=True, gas=False, brake=False):
  cc = structs.CarControl(longActive=active)
  cc.actuators.longControlState = state
  return cc, SimpleNamespace(out=SimpleNamespace(vEgo=speed, aEgo=measured, gasPressed=gas, brakePressed=brake))


def stock_lsb_update(a, target, sent, a_ego, v_ego, active, stopping):
  """LowSpeedBrakeAssist.update before hold_to_crawl, verbatim."""
  if not active:
    a.reset()
    return sent
  if v_ego < lsb.V_RESET:
    a.i = 0.0
    out = sent
  elif target < 1e-3 and v_ego < lsb.V_MAX:
    a.i = float(np.clip(a.i + lsb.K_I * (target - a_ego) * a.dt, lsb.NEG_LIMIT, 0.0))
    out = min(sent, sent + a.i)
  else:
    a.i = min(0.0, a.i + lsb.RELEASE_RATE * a.dt)
    out = min(sent, sent + a.i)
  if stopping and a.last is not None:
    out = min(sent, max(out, a.last - lsb.STOP_DEEPEN_RATE * a.dt))
  a.last = out
  a.extra = out - sent
  return out


# --- LowSpeedBrakeAssist ---------------------------------------------------------------------------------------------

def test_default_assist_is_bit_identical_to_stock():
  rng = random.Random(7)
  new, ref = LowSpeedBrakeAssist(DT), LowSpeedBrakeAssist(DT)
  for _ in range(20000):
    target = rng.uniform(-2.0, 1.0)
    sent = target - rng.uniform(0.0, 0.3)
    a_ego = rng.uniform(-2.0, 1.0)
    v_ego = rng.choice((0.0, 0.02, 0.1, 0.25, 0.29, 0.31, 1.0, 2.9, 3.1, 10.0))
    active = rng.random() > 0.02
    stopping = rng.random() > 0.7
    assert new.update(target, sent, a_ego, v_ego, active, stopping) == stock_lsb_update(
      ref, target, sent, a_ego, v_ego, active, stopping)
    assert (new.i, new.last, new.extra) == (ref.i, ref.last, ref.extra)


def build(assist, v_ego=0.45, target=-0.19, frames=100, stopping=False):
  out = target
  for _ in range(frames):
    out = assist.update(target=target, sent=target, a_ego=0.0, v_ego=v_ego, active=True, stopping=stopping)
  return out


def test_hold_to_crawl_keeps_the_extra_brake_below_v_reset():
  # ev1 648.55 / ev2 745.07: the extra dropped to 0 in one frame as v crossed 0.3; with hold_to_crawl it stays and
  # keeps integrating while the car still creeps
  hold, civic = LowSpeedBrakeAssist(DT, hold_to_crawl=True), LowSpeedBrakeAssist(DT)
  build(hold), build(civic)
  assert hold.i == pytest.approx(civic.i) and hold.i < -0.05
  before = hold.i
  out_hold = build(hold, v_ego=V_RESET - 0.05, frames=10)
  out_civic = build(civic, v_ego=V_RESET - 0.05, frames=1)
  assert civic.i == 0.0 and out_civic == -0.19
  assert hold.i < before and out_hold == pytest.approx(-0.19 + hold.i)
  for _ in range(2000):
    build(hold, v_ego=0.1, frames=1)
  assert hold.i == pytest.approx(NEG_LIMIT)


def test_hold_to_crawl_resets_at_standstill():
  hold = LowSpeedBrakeAssist(DT, hold_to_crawl=True)
  build(hold, v_ego=0.2)
  assert hold.i < 0.0
  out = hold.update(target=-0.19, sent=-0.19, a_ego=0.0, v_ego=V_HOLD_MIN - 0.01, active=True, stopping=True)
  assert hold.i == 0.0 and out == -0.19


@pytest.mark.parametrize("v_ego", (0.1, 0.45, 2.0))
def test_hold_to_crawl_pull_away_drops_the_extra_on_the_same_frame(v_ego):
  hold, civic = LowSpeedBrakeAssist(DT, hold_to_crawl=True), LowSpeedBrakeAssist(DT)
  build(hold, v_ego=max(v_ego, 0.45)), build(civic, v_ego=max(v_ego, 0.45))
  out = hold.update(target=0.13, sent=0.13, a_ego=0.0, v_ego=v_ego, active=True, stopping=False)
  assert out == 0.13 and hold.i == 0.0 and hold.extra == 0.0
  if v_ego >= V_RESET:
    # the Civic path still ramps out at RELEASE_RATE (unchanged)
    assert civic.update(target=0.13, sent=0.13, a_ego=0.0, v_ego=v_ego, active=True, stopping=False) < 0.13


def test_hold_to_crawl_above_v_max_is_stock():
  rng = random.Random(3)
  hold, ref = LowSpeedBrakeAssist(DT, hold_to_crawl=True), LowSpeedBrakeAssist(DT)
  hold.i = ref.i = -0.4
  for _ in range(500):
    target, a_ego, v_ego = rng.uniform(-2.0, 1.0), rng.uniform(-2.0, 1.0), rng.uniform(V_MAX, 30.0)
    stopping = rng.random() > 0.8
    assert hold.update(target, target, a_ego, v_ego, True, stopping) == stock_lsb_update(
      ref, target, target, a_ego, v_ego, True, stopping)


# --- BoschLongitudinal -----------------------------------------------------------------------------------------------

def test_only_the_bosch_a_accord_gets_the_crawl_hold_and_only_the_hybrid_the_feedforward():
  for identity in CAR:
    for hybrid in (False, True):
      cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
      if hybrid:
        cp.flags |= HondaFlags.HYBRID.value
      if not qualified(cp):
        continue
      c = BoschLongitudinal(cp, CarControllerParams(cp))
      is_accord = identity == CAR.HONDA_ACCORD and c.low_speed_brake is not None
      assert c.creep_ff_enabled == (is_accord and hybrid), identity
      if c.low_speed_brake is not None:
        assert c.low_speed_brake.hold_to_crawl == (identity == CAR.HONDA_ACCORD), identity
  assert car(CAR.HONDA_ACCORD).creep_ff_enabled
  assert not car(CAR.HONDA_ACCORD, hybrid=False).creep_ff_enabled


def test_incident_crawl_gets_the_creep_feedforward_and_a_brake_request():
  # ev1 646.5-648.0: plan -0.19 at 0.45 m/s, aEgo ~0, the plain force -0.19 sat just above the -0.20 brake-on line
  hybrid, plain = car(), car(hybrid=False)
  cc, cs = inputs(0.45)
  h = hybrid.update(cc, cs, -0.19)
  p = plain.update(cc, cs, -0.19)
  ff = float(np.interp(0.45, CREEP_FF_BP, CREEP_FF_V))
  assert ff == 0.5
  assert h[0] == pytest.approx(p[0] - ff)
  assert h[2] == pytest.approx(p[2] - ff)        # in the force the brake edge sees
  assert h[3] and not p[3]                       # ... so the brake is requested
  # stopping state too (the ECU does not cancel creep there: +0.46 vs +0.54 in pid)
  cc, cs = inputs(0.25, state="stopping")
  assert hybrid.update(cc, cs, -0.3)[0] <= -0.3 - 0.5 + 1e-9


def test_incident_crawl_sequence_never_brakes_less_and_keeps_braking_below_v_reset():
  hybrid, civic = car(), car(CAR.HONDA_CIVIC_BOSCH, hybrid=False)
  v = 0.47
  for k in range(200):
    cc, cs = inputs(v, measured=0.0, state="stopping" if k > 150 else "pid")
    h = hybrid.update(cc, cs, -0.19)
    c = civic.update(cc, cs, -0.19)
    assert h[0] <= -0.19 - float(np.interp(v, CREEP_FF_BP, CREEP_FF_V)) + 1e-9
    assert h[3]
    v = max(0.0, v - 0.002)
  assert 0.05 < v < V_RESET
  assert hybrid.low_speed_brake.extra < 0.0      # the crawl hold: still adding brake under 0.3 m/s
  assert civic.low_speed_brake.extra == 0.0      # the Civic path as before
  assert c[0] == -0.19


def test_mild_or_positive_plan_gets_no_feedforward():
  for target in (-0.1, -0.05, 0.0, 0.13):
    hybrid, plain = car(), car(hybrid=False)
    cc, cs = inputs(0.45)
    assert hybrid.update(cc, cs, target) == plain.update(cc, cs, target)
    assert hybrid.creep_ff == 0.0
  for cc_cs in (inputs(0.45, gas=True), inputs(0.45, brake=True), inputs(0.45, active=False), inputs(0.0),
                inputs(2.0)):
    hybrid, plain = car(), car(hybrid=False)
    assert hybrid.update(*cc_cs, -0.5) == plain.update(*cc_cs, -0.5)


def test_pull_away_after_a_creep_only_brake_request_is_not_held():
  # the feedforward alone started the request (plain force -0.19 > -0.20); the plan then pulls away (+0.13, the
  # sim1 654.75 launch): no BOSCH_A_BRAKE_MIN_HOLD_S hold, gas on that same frame
  hybrid, plain = car(), car(hybrid=False)
  cc, cs = inputs(0.45)
  for _ in range(3):
    assert hybrid.update(cc, cs, -0.19)[3]
    assert not plain.update(cc, cs, -0.19)[3]
  h = hybrid.update(cc, cs, 0.13)
  p = plain.update(cc, cs, 0.13)
  assert not h[3] and h[0] == p[0] == 0.13 and h[2] == p[2]
  assert 0.0 < h[1] <= p[1]


def test_pull_away_after_a_creep_only_brake_request_gets_stock_gas_within_0p1s():
  # rule 3: the same incident shape (0.45 m/s, plan -0.19 for 3 frames, then +0.13). A release ramp from
  # BOSCH_A_RELEASE_GAS_START took ~1.0 s to reach the gas the non-hybrid Accord had at 0.1 s; no ramp, so the hybrid
  # gas must match it from 0.1 s after the plan goes >= 0 (and never be behind it after that)
  hybrid, plain = car(), car(hybrid=False)
  cc, cs = inputs(0.45)
  for _ in range(3):
    hybrid.update(cc, cs, -0.19), plain.update(cc, cs, -0.19)
  for k in range(int(1.5 / DT)):
    h, p = hybrid.update(cc, cs, 0.13), plain.update(cc, cs, 0.13)
    assert not h[3] and not p[3]
    if k * DT >= 0.1 - 1e-9:
      assert h[1] == pytest.approx(p[1]), k


def test_pull_away_after_a_plain_brake_request_keeps_the_stock_hold():
  # a request the plan itself asked for keeps its hold exactly as without the feedforward
  hybrid, plain = car(), car(hybrid=False)
  cc, cs = inputs(0.45)
  hybrid.update(cc, cs, -0.5), plain.update(cc, cs, -0.5)
  h = hybrid.update(cc, cs, 0.13)
  p = plain.update(cc, cs, 0.13)
  assert h[3] and p[3]
  steps = int(BOSCH_A_BRAKE_MIN_HOLD_S / DT) + 5
  for _ in range(steps):
    h, p = hybrid.update(cc, cs, 0.13), plain.update(cc, cs, 0.13)
    assert h == p


def test_creep_then_plain_brake_hold_is_never_shorter_than_without_feedforward():
  hybrid, plain = car(), car(hybrid=False)
  cc, cs = inputs(0.45)
  for _ in range(5):
    hybrid.update(cc, cs, -0.19), plain.update(cc, cs, -0.19)
  hybrid.update(cc, cs, -0.5), plain.update(cc, cs, -0.5)   # now the plain force requests the brake too
  for _ in range(int(BOSCH_A_BRAKE_MIN_HOLD_S / DT) + 5):
    h, p = hybrid.update(cc, cs, 0.13), plain.update(cc, cs, 0.13)
    assert h[3] >= p[3]


def test_feedforward_does_not_feed_the_gas_learner():
  hybrid, plain = car(), car(hybrid=False)
  rng = random.Random(11)
  for _ in range(3000):
    v = rng.uniform(0.0, 2.5)
    cc, cs = inputs(v, measured=rng.uniform(-1.0, 0.6))
    target = rng.uniform(-0.6, 0.4)
    hybrid.update(cc, cs, target), plain.update(cc, cs, target)
    # equal up to the rounding of adding and taking the feedforward back out
    for name in ("bosch_gas_factor", "bosch_wind_factor", "bosch_wind_factor_before_brake",
                 "bosch_gas_factor_before_gasmax", "bosch_wind_factor_before_gasmax"):
      assert getattr(hybrid, name) == pytest.approx(getattr(plain, name), rel=1e-9, abs=1e-12), name
  assert hybrid.bosch_gas_factor != 1.0


@pytest.mark.parametrize("identity", (CAR.HONDA_CIVIC_BOSCH, CAR.HONDA_CRV_5G, CAR.HONDA_CRV_HYBRID, CAR.HONDA_INSIGHT,
                                      CAR.ACURA_RDX_3G))
def test_other_cars_ignore_the_hybrid_flag(identity):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  if not qualified(cp):
    pytest.skip("not an admitted classic Bosch profile")
  a, b = car(identity, hybrid=False), car(identity, hybrid=True)
  rng = random.Random(5)
  v = 0.5
  for k in range(1500):
    v = max(0.0, v + rng.uniform(-0.02, 0.02))
    cc, cs = inputs(v, measured=rng.uniform(-1.0, 0.6), state="stopping" if k % 300 > 250 else "pid")
    target = rng.uniform(-0.8, 0.4)
    assert a.update(cc, cs, target) == b.update(cc, cs, target)
