"""Static tests for the standing-lead need (honda_bosch_a_long.standing_lead): a radar lead first seen already stopped lifts the
depth and build-rate tables once stopping behind it needs more than they allow, if the camera's own lead there stands too.
Simulation only, not road evidence."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.starpilot.longitudinal import bosch_a_upstream, honda_bosch_a_long as hbl
from openpilot.starpilot.longitudinal.tests.test_bosch_a_engage_init import starpilot
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID
from openpilot.starpilot.longitudinal.tests.test_bosch_a_toggles import BOSCH_A, RecordingSolver, submaster
from openpilot.starpilot.longitudinal.upstream import mpc

DT = 0.05


def standing(d, v_ego, v_lead=0.0, a=0.0, radar=True, prob=0.99, present=True):
  return SimpleNamespace(present=present, dRel=d, vRel=v_lead - v_ego, vLead=v_lead, aLeadK=a, radar=radar, modelProb=prob)


def camera(*leads):
  """modelV2 whose leads are (distance as the radar measures it, speed[, probability])"""
  return SimpleNamespace(leadsV3=[SimpleNamespace(prob=one[2] if len(one) > 2 else 0.99, x=[one[0] + 1.52], v=[one[1]], a=[0.0]) for one in leads])


def need(d, v_ego, max_t=0.0, seen=None, **kw):
  """lead_stop_need with the camera seeing the same standing car, unless told otherwise"""
  return hbl.lead_stop_need((standing(d, v_ego, **kw),), v_ego, max_t, camera((d, 0.5)) if seen is None else seen)


def test_need_is_the_decel_to_stop_four_metres_behind():
  assert need(80.0, 20.0) == pytest.approx(400.0 / (2 * 76.0))
  # a braking lead's 20 s limit does not skip it
  assert need(80.0, 20.0, hbl.STOCK_FEEL_LEAD_STOP_MAX_T) == pytest.approx(400.0 / (2 * 76.0))


@pytest.mark.parametrize("kw", [
  dict(radar=False), dict(prob=0.9), dict(prob=0.0), dict(v_lead=1.5), dict(v_lead=8.0), dict(present=False),
])
def test_other_leads_are_left_to_the_tables(kw):
  assert need(80.0, 20.0, **kw) == 0.0


@pytest.mark.parametrize("seen", [
  None, SimpleNamespace(), camera(),        # no fresh model frame, or nothing usable in it
  camera((60.0, 6.0)), camera((60.0, 0.0)),  # seg 155 t28.4: the matched camera lead is 19 m farther on, moving (or not)
  camera((45.0, 6.0)), camera((41.0, 3.0)),  # at the radar's distance, but moving
  camera((41.0, 0.0, 0.85)),                 # standing there, but the camera is not sure
  camera((41.0, float('nan'))), camera((float('nan'), 0.0)),
])
def test_a_standing_radar_return_the_camera_does_not_confirm_lifts_nothing(seen):
  ghost = (standing(41.0, 14.0),)
  assert hbl.lead_stop_need(ghost, 14.0, model_v2=seen) == 0.0
  assert not hbl.stock_feel_emergency(ghost, 14.0, False, seen)
  # the same as a return the camera never matched
  unseen = (standing(41.0, 14.0, prob=0.0),)
  assert hbl.stock_feel_target(ghost, -0.5, -3.5, DT, v_ego=14.0, model_v2=seen) == hbl.stock_feel_target(unseen, -0.5, -3.5, DT, v_ego=14.0)


@pytest.mark.parametrize("seen", [camera((41.0, 0.0)), camera((49.0, 2.0)), camera((34.0, 1.0)), camera((75.0, 12.0), (42.0, 0.5))])
def test_either_camera_lead_standing_near_that_distance_confirms_it(seen):
  real = (standing(41.0, 14.0),)
  assert hbl.lead_stop_need(real, 14.0, model_v2=seen) == pytest.approx(196.0 / (2 * 37.0))
  assert hbl.stock_feel_emergency(real, 14.0, False, seen)


def test_the_last_metres_keep_the_tables():
  assert need(6.0, 5.0) == 0.0
  assert need(12.0, 4.0) == 0.0


def test_small_and_bad_distances_stay_finite():
  for d in (4.5, 4.0, 1.0, 0.0, -2.0):
    n = need(d, 6.0)
    assert np.isfinite(n) and n == pytest.approx(36.0)
    # the cap is limited to -3.5 and never deepens the planner's own target
    assert hbl.stock_feel_target((standing(d, 6.0),), -1.0, -1.2, DT, v_ego=6.0, model_v2=camera((d, 0.0))) == -1.2


def test_never_less_than_the_braking_lead_rule():
  rng = np.random.default_rng(2)
  for _ in range(500):
    v_ego, d, v_lead, a = rng.uniform(5.1, 30), rng.uniform(1, 150), rng.uniform(0, 1.49), rng.uniform(-3, -1)
    assert need(d, v_ego, v_lead=v_lead, a=a) >= need(d, v_ego, v_lead=v_lead, a=a, prob=0.0)


def test_it_only_lets_the_planner_through_and_never_adds_brake():
  rng = np.random.default_rng(3)
  for _ in range(500):
    v_ego, d, prev, target = rng.uniform(1, 30), rng.uniform(1, 150), rng.uniform(-3, 0.5), rng.uniform(-3.5, 1)
    new, old = (hbl.stock_feel_target((standing(d, v_ego),), prev, target, DT, v_ego=v_ego, model_v2=m) for m in (camera((d, 0.0)), None))
    assert target - 1e-9 <= new <= old + 1e-9


def test_the_emergency_latch_waits_for_a_real_need():
  # an ordinary approach (10 m/s, first seen at 40 m, need 1.4) stays with the tables; 20 m/s at 80 m (need 2.6) does not
  assert not hbl.stock_feel_emergency((standing(40.0, 10.0),), 10.0, False, camera((40.0, 0.0)))
  assert hbl.stock_feel_emergency((standing(80.0, 20.0),), 20.0, False, camera((80.0, 0.0)))
  assert not hbl.stock_feel_emergency((standing(80.0, 20.0, prob=0.5),), 20.0, False, camera((80.0, 0.0)))


def test_leads_without_the_new_fields_still_work():
  bare = SimpleNamespace(present=True, dRel=80.0, vRel=-20.0, aLeadK=0.0)
  assert hbl.lead_stop_need((bare,), 20.0, model_v2=camera((80.0, 0.0))) == 0.0


def upstream():
  with patch.object(mpc, 'AcadosOcpSolverCython', RecordingSolver):
    return bosch_a_upstream.LongitudinalPlanner(ACCORD_HYBRID)


def standing_sm(frame):
  """submaster's frame with leadOne standing 80 m ahead at 20 m/s, for the radar and the camera"""
  sm = submaster(frame)
  sm['carState'].vEgo = 20.0
  one, two, seen = sm['radarState'].leadOne, sm['radarState'].leadTwo, sm['modelV2'].leadsV3[0]
  one.dRel, one.vRel, one.vLead, one.vLeadK, one.aLeadK, one.modelProb, two.present = 80.0, -20.0, 0.0, 0.0, 0.0, 0.99, False
  seen.prob, seen.x, seen.v, seen.a = 0.99, [81.52] * 6, [0.0] * 6, [0.0] * 6
  return sm


@pytest.mark.parametrize("name", ["upstream", "starpilot"])
def test_both_planners_hand_over_the_fresh_model_and_never_an_old_one(name):
  fresh = [True]

  def qualified(sm, now_ns, history=None):  # long_mpc.qualified_model_leads: None for a missing or stale frame
    return sm['modelV2'] if fresh[0] else None

  with patch.object(long_mpc, 'qualified_model_leads', qualified), patch.object(longitudinal_planner, 'qualified_model_leads', qualified):
    p = upstream() if name == "upstream" else starpilot(BOSCH_A)
    p.update(standing_sm(0))
    sm = standing_sm(1)
    p.update(sm)
    assert p.bosch_a_long.camera_model is sm['modelV2'] and p.bosch_a_long.emergency  # need 2.6 behind a lead both see standing
    fresh[0] = False
    p.bosch_a_long.reset()
    p.update(standing_sm(2))
    assert p.bosch_a_long.camera_model is None and not p.bosch_a_long.emergency
