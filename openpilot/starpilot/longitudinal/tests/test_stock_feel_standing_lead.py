"""Static tests for the standing-lead need (honda_bosch_a_long.standing_lead): a radar lead first seen already stopped lifts the
depth and build-rate tables once stopping behind it needs more than they allow. Simulation only, not road evidence."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.longitudinal import honda_bosch_a_long as hbl

DT = 0.05


def standing(d, v_ego, v_lead=0.0, a=0.0, radar=True, prob=0.99, present=True):
  return SimpleNamespace(present=present, dRel=d, vRel=v_lead - v_ego, vLead=v_lead, aLeadK=a, radar=radar, modelProb=prob)


def test_need_is_the_decel_to_stop_four_metres_behind():
  assert hbl.lead_stop_need((standing(80.0, 20.0),), 20.0) == pytest.approx(400.0 / (2 * 76.0))
  # a braking lead's 20 s limit does not skip it
  assert hbl.lead_stop_need((standing(80.0, 20.0),), 20.0, hbl.STOCK_FEEL_LEAD_STOP_MAX_T) == pytest.approx(400.0 / (2 * 76.0))


@pytest.mark.parametrize("kw", [
  dict(radar=False), dict(prob=0.9), dict(prob=0.0), dict(v_lead=1.5), dict(v_lead=8.0), dict(present=False),
])
def test_other_leads_are_left_to_the_tables(kw):
  assert hbl.lead_stop_need((standing(80.0, 20.0, **kw),), 20.0) == 0.0


def test_the_last_metres_keep_the_tables():
  assert hbl.lead_stop_need((standing(6.0, 5.0),), 5.0) == 0.0
  assert hbl.lead_stop_need((standing(12.0, 4.0),), 4.0) == 0.0


def test_small_and_bad_distances_stay_finite():
  for d in (4.5, 4.0, 1.0, 0.0, -2.0):
    need = hbl.lead_stop_need((standing(d, 6.0),), 6.0)
    assert np.isfinite(need) and need == pytest.approx(36.0)
    # the cap is limited to -3.5 and never deepens the planner's own target
    assert hbl.stock_feel_target((standing(d, 6.0),), -1.0, -1.2, DT, v_ego=6.0) == -1.2


def test_never_less_than_the_braking_lead_rule():
  rng = np.random.default_rng(2)
  for _ in range(500):
    v_ego, d, v_lead, a = rng.uniform(5.1, 30), rng.uniform(1, 150), rng.uniform(0, 1.49), rng.uniform(-3, -1)
    known, unseen = standing(d, v_ego, v_lead, a), standing(d, v_ego, v_lead, a, prob=0.0)
    assert hbl.lead_stop_need((known,), v_ego) >= hbl.lead_stop_need((unseen,), v_ego)


def test_it_only_lets_the_planner_through_and_never_adds_brake():
  rng = np.random.default_rng(3)
  for _ in range(500):
    v_ego, d, prev, target = rng.uniform(1, 30), rng.uniform(1, 150), rng.uniform(-3, 0.5), rng.uniform(-3.5, 1)
    seen, unseen = standing(d, v_ego), standing(d, v_ego, prob=0.0)
    new, old = (hbl.stock_feel_target((x,), prev, target, DT, v_ego=v_ego) for x in (seen, unseen))
    assert target - 1e-9 <= new <= old + 1e-9


def test_the_emergency_latch_waits_for_a_real_need():
  # an ordinary approach (10 m/s, first seen at 40 m, need 1.4) stays with the tables; 20 m/s at 80 m (need 2.6) does not
  assert not hbl.stock_feel_emergency((standing(40.0, 10.0),), 10.0, False)
  assert hbl.stock_feel_emergency((standing(80.0, 20.0),), 20.0, False)
  assert not hbl.stock_feel_emergency((standing(80.0, 20.0, prob=0.5),), 20.0, False)


def test_leads_without_the_new_fields_still_work():
  bare = SimpleNamespace(present=True, dRel=80.0, vRel=-20.0, aLeadK=0.0)
  assert hbl.lead_stop_need((bare,), 20.0) == 0.0
