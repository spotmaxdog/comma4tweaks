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
