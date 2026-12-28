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


def test_the_followed_lead_is_the_worst_of_both():
  one, two = lead(d=40.0, v_rel=-1.0, a=0.1), lead(d=30.0, v_rel=0.5, a=-0.7, radar=False)
  one.vLead, two.vLead = 29.0, 30.5
  out = caller.follow_lead(_RadarSm(one, two), NOW)
  assert (out.d_rel, out.v_lead, out.closing, out.ttc, out.a_lead) == (30.0, 29.0, 1.0, 40.0, -0.7)
  one.vRel = 1.0  # pulling away: no time to contact
  out = caller.follow_lead(_RadarSm(one, GONE), NOW)
  assert (out.d_rel, out.closing, out.ttc, out.a_lead) == (40.0, -1.0, float("inf"), 0.1)


def test_no_followed_lead_when_it_is_missing_camera_only_stale_or_not_a_number():
  def sm(one=None, two=GONE, **kw):
    one = lead() if one is None else one
    one.vLead = getattr(one, "vLead", 29.0)
    return _RadarSm(one, two, **kw)
  assert caller.follow_lead(sm(), NOW) is not None
  nan = float("nan")
  for bad in (sm(GONE), sm(lead(radar=False)), sm(lead(a=nan)), sm(lead(d=nan)), sm(lead(v_rel=nan)), sm(two=lead(a=nan)),
              sm(stamp=NOW - 400_000_000), sm(valid=False), sm(seen=0), sm(stamp=NOW + 1), sm_with("lead0")):
    assert caller.follow_lead(bad, NOW) is None
  one = lead()
  one.vLead = nan
  assert caller.follow_lead(_RadarSm(one, GONE), NOW) is None


def test_update_hands_both_to_the_controller_and_never_gates_card():
  class Both(_Sm):
    def __init__(self):
      s = caller.SERVICES
      self.valid, self.recv_frame, self.logMonoTime = dict.fromkeys(s, True), dict.fromkeys(s, 5), dict.fromkeys(s, NOW - 1_000_000)
      self.ignore_alive, self.ignore_valid, self.ignore_average_freq = [], [], []

    def __getitem__(self, key):
      if key == caller.SERVICE:
        return SimpleNamespace(longitudinalPlanSource="lead0", hasLead=True, shouldStop=False)
      one = lead()
      one.vLead = 25.0
      return SimpleNamespace(leadOne=one, leadTwo=GONE)
  got = {}
  owner = SimpleNamespace(set_plan_source=lambda s: got.update(source=s), set_lead_brake=lambda x: got.update(lead=x),
                          set_follow_lead=lambda x: got.update(follow=x))
  card = SimpleNamespace(CI=SimpleNamespace(CC=SimpleNamespace(bosch_longitudinal=owner)), sm=Both())
  caller.update(card, NOW)
  assert got["source"] == "lead0" and got["lead"].ttc == 5.0 and got["follow"].v_lead == 25.0
  for ignored in (card.sm.ignore_alive, card.sm.ignore_valid, card.sm.ignore_average_freq):
    assert sorted(ignored) == ["longitudinalPlan", "radarState"]


class _BothSm:
  def __init__(self, one=None, two=None, should_stop=False, plan_stamp=NOW - 1_000_000, radar_stamp=NOW - 1_000_000,
               model_stamp=NOW - 1_000_000, probs=(0.02, 0.01, 0.14)):
    self.data = {caller.SERVICE: SimpleNamespace(longitudinalPlanSource="e2e", hasLead=False, shouldStop=should_stop),
                 caller.LEAD_SERVICE: SimpleNamespace(leadOne=one or far(present=False), leadTwo=two or far(present=False)),
                 caller.MODEL_SERVICE: SimpleNamespace(leadsV3=[SimpleNamespace(prob=p) for p in probs])}
    self.logMonoTime = {caller.SERVICE: plan_stamp, caller.LEAD_SERVICE: radar_stamp, caller.MODEL_SERVICE: model_stamp}
    self.valid, self.recv_frame = dict.fromkeys(self.data, True), dict.fromkeys(self.data, 5)
    self.ignore_alive, self.ignore_valid, self.ignore_average_freq = [], [], []

  def __getitem__(self, key):
    return self.data[key]


def far(d=120.0, v_rel=0.0, v_ego=16.0, **kw):
  one = lead(d=d, v_rel=v_rel, **kw)
  one.vLead = v_ego + v_rel
  return one


def test_road_clear():
  assert caller.road_clear(_BothSm(), NOW)
  assert caller.road_clear(_BothSm(far(radar=False), far()), NOW)


@pytest.mark.parametrize("sm", [
  _BothSm(far(d=60.0)), _BothSm(far(), far(d=60.0, radar=False)), _BothSm(far(v_rel=-11.0)), _BothSm(should_stop=True),
  _BothSm(far(d=float("nan"))), _BothSm(far(d=70.0, v_ego=30.0)), _BothSm(far(d=140.0, v_rel=-6.0, v_ego=30.0)), _BothSm(far(v_ego=float("nan"))),
  _BothSm(plan_stamp=NOW - 400_000_000), _BothSm(radar_stamp=NOW - 400_000_000),
])
def test_road_not_clear_or_unknown(sm):
  assert not caller.road_clear(sm, NOW)


@pytest.mark.parametrize("sm,clear", [(_BothSm(), True), (_BothSm(far(d=60.0)), False)])
def test_update_hands_the_clear_road_to_the_controller(sm, clear):
  got = []
  card = SimpleNamespace(CI=SimpleNamespace(CC=SimpleNamespace(bosch_longitudinal=SimpleNamespace(set_road_clear=got.append))), sm=sm)
  caller.update(card, NOW)
  assert got == [clear]


def test_road_empty_is_no_lead_at_all():
  assert caller.road_empty(_BothSm(), NOW)
  for sm in (_BothSm(far()), _BothSm(None, far(radar=False)), _BothSm(should_stop=True), _BothSm(plan_stamp=NOW - 400_000_000),
             _BothSm(radar_stamp=NOW - 400_000_000)):
    assert not caller.road_empty(sm, NOW)


@pytest.mark.parametrize("probs", [(0.15, 0.0, 0.0), (0.0, 0.0, 0.3), (0.9,), (), (float("nan"), 0.0, 0.0), (0.0, float("nan"), 0.0),
                                   (0.0, 0.0, float("inf")), (float("-inf"), 0.0, 0.0), (None, 0.0, 0.0)])
def test_a_road_with_a_car_the_camera_only_suspects_is_not_empty(probs):
  sm = _BothSm(probs=probs)
  assert not caller.road_empty(sm, NOW)
  assert caller.road_clear(sm, NOW)  # the light-brake coast does not ask the camera


def test_a_road_is_not_empty_without_a_camera_message():
  for stamp in (NOW - 400_000_000, NOW + 1, 0):
    assert not caller.road_empty(_BothSm(model_stamp=stamp), NOW)
  for name, value in (("valid", False), ("recv_frame", 0)):
    sm = _BothSm()
    getattr(sm, name)[caller.MODEL_SERVICE] = value
    assert not caller.road_empty(sm, NOW)
  sm = _BothSm()
  for known in (sm.data, sm.valid, sm.recv_frame, sm.logMonoTime):  # not subscribed at all
    del known[caller.MODEL_SERVICE]
  assert not caller.road_empty(sm, NOW)


@pytest.mark.parametrize("sm,empty", [(_BothSm(), True), (_BothSm(far()), False)])
def test_update_hands_the_empty_road_to_the_controller(sm, empty):
  got = []
  card = SimpleNamespace(CI=SimpleNamespace(CC=SimpleNamespace(bosch_longitudinal=SimpleNamespace(set_road_empty=got.append))), sm=sm)
  caller.update(card, NOW)
  assert got == [empty]
