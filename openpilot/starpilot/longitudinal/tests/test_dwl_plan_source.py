"""drive_with_load_caller.plan_source: which label a plan gets, so Drive with Load / the lead band see the right plan."""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.car.honda import drive_with_load_caller as caller

NOW = 10_000_000_000


def sm_with(source, has_lead=False, should_stop=False, stamp=NOW - 1_000_000):
  plan = SimpleNamespace(longitudinalPlanSource=source, hasLead=has_lead, shouldStop=should_stop)
  return _Sm(plan, stamp)


class _Sm:
  def __init__(self, plan, stamp):
    s = caller.SERVICE
    self.plan, self.valid, self.recv_frame, self.logMonoTime = plan, {s: True}, {s: 5}, {s: stamp}
    self.ignore_alive, self.ignore_valid, self.ignore_average_freq = [], [], []

  def __getitem__(self, key):
    return self.plan


@pytest.mark.parametrize("source,has_lead,should_stop,expected", [
  ("cruise", False, False, "cruise"),           # the only label Drive with Load's cruise band accepts
  ("cruise", True, False, "cruise_shaped"),     # lead-shaped cruise plan: the lead-following coast band
  ("cruise", False, True, "cruise_stop"),       # a stop candidate tagged cruise: stock path
  ("cruise", True, True, "cruise_stop"),        # stopping behind a lead: still stock, never the band
  ("lead0", True, False, "lead0"),
  ("lead1", True, False, "lead1"),
  ("e2e", False, False, "e2e"),
])
def test_plan_source_labels(source, has_lead, should_stop, expected):
  assert caller.plan_source(sm_with(source, has_lead, should_stop), NOW) == expected


def test_a_stale_plan_is_unknown():
  assert caller.plan_source(sm_with("cruise", stamp=NOW - 400_000_000), NOW) is None


def test_only_lead_and_cruise_shaped_reach_the_lead_band():
  from opendbc.car.honda.bosch_longitudinal import LEAD_FOLLOW_SOURCES
  assert {"lead0", "lead1", "cruise_shaped"} <= LEAD_FOLLOW_SOURCES
  assert not {"cruise", "cruise_stop", "e2e", None} & LEAD_FOLLOW_SOURCES


def lead(d=20.0, v_rel=-4.0, a=-2.0, present=True, radar=True):
  return SimpleNamespace(present=present, radar=radar, dRel=d, vRel=v_rel, aLeadK=a)


class _RadarSm(_Sm):
  def __init__(self, one, two, stamp=NOW - 1_000_000, valid=True, seen=5):
    super().__init__(SimpleNamespace(leadOne=one, leadTwo=two), stamp)
    s = caller.LEAD_SERVICE
    self.valid, self.recv_frame, self.logMonoTime = {s: valid}, {s: seen}, {s: stamp}


GONE = lead(present=False)


def test_the_closing_radar_leads_become_one_lead_brake():
  out = caller.lead_brake(_RadarSm(lead(), lead(d=30.0, v_rel=-10.0, a=-0.5)), NOW)
  assert (out.closing, out.ttc, out.a_lead) == (10.0, 3.0, -2.0)


@pytest.mark.parametrize("sm", [
  _RadarSm(GONE, GONE), _RadarSm(lead(v_rel=0.5), GONE), _RadarSm(lead(radar=False), GONE), _RadarSm(lead(a=float("nan")), GONE),
  _RadarSm(lead(), GONE, stamp=NOW - 400_000_000), _RadarSm(lead(), GONE, valid=False), _RadarSm(lead(), GONE, seen=0),
  _RadarSm(lead(), GONE, stamp=NOW + 1), sm_with("lead0"),
])
def test_no_closing_radar_lead_or_unknown_is_none(sm):
  assert caller.lead_brake(sm, NOW) is None


def test_update_hands_both_to_the_controller_and_never_gates_card():
  class Both(_Sm):
    def __init__(self):
      s = caller.SERVICES
      self.valid, self.recv_frame, self.logMonoTime = dict.fromkeys(s, True), dict.fromkeys(s, 5), dict.fromkeys(s, NOW - 1_000_000)
      self.ignore_alive, self.ignore_valid, self.ignore_average_freq = [], [], []

    def __getitem__(self, key):
      if key == caller.SERVICE:
        return SimpleNamespace(longitudinalPlanSource="lead0", hasLead=True, shouldStop=False)
      return SimpleNamespace(leadOne=lead(), leadTwo=GONE)
  got = {}
  owner = SimpleNamespace(set_plan_source=lambda s: got.update(source=s), set_lead_brake=lambda x: got.update(lead=x))
  card = SimpleNamespace(CI=SimpleNamespace(CC=SimpleNamespace(bosch_longitudinal=owner)), sm=Both())
  caller.update(card, NOW)
  assert got["source"] == "lead0" and got["lead"].ttc == 5.0
  for ignored in (card.sm.ignore_alive, card.sm.ignore_valid, card.sm.ignore_average_freq):
    assert sorted(ignored) == ["longitudinalPlan", "radarState"]
