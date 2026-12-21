"""card hook for Drive with Load: hands the planner's plan source to the Honda controller before each apply.

Drive with Load (opendbc/car/honda/bosch_dwl.py) only reshapes a plan the cruise candidate made. A lead, the e2e model
(experimental mode), a stop or an unknown source take the stock gas/brake path unchanged: guessing the source from the
plan's value let gentle lead and e2e slowdowns on descents get less braking than stock (review of commit d1395f2).
The source comes from longitudinalPlan, subscribed by card only while the Drive with Load flag file exists; a missing,
invalid or stale message (older than STALE_NS) is an unknown source, which is stock.
"""
import time

SERVICE = "longitudinalPlan"
STALE_NS = 300_000_000  # 0.3 s: the planner runs at 20 Hz


def subscribe(CP, subscribed_services: list[str]) -> bool:
  """Add longitudinalPlan to card's services when Drive with Load is on; returns whether it is on. Only the Bosch-A
  Accord ever qualifies: any other car returns False before the flag file is read and its services stay as they were."""
  from openpilot.starpilot.car.honda.longitudinal import read_drive_with_load
  from openpilot.starpilot.longitudinal.cruise_deadband import accord_bosch_a
  if not accord_bosch_a(CP):
    return False
  on = read_drive_with_load()[0]
  if on and SERVICE not in subscribed_services:
    subscribed_services.append(SERVICE)
  return on


def plan_source(sm, now_ns: int | None = None) -> str | None:
  """The planner's current plan source ('cruise', 'lead0', 'e2e', ...), or None when it cannot be trusted. A plan
  labelled cruise counts only with no lead at all and no stop: the planner tags its force-stop / stop-line candidate as
  cruise ("cruise_stop": stock path), and lead shapers (inside_gap_cap, far follow, the Bosch-A step/release/stop-gap) lower the
  target after the source was picked, so a cruise label with a lead present can be a lead-shaped slowdown ("cruise_shaped": the
  lead-following coast band, not Drive with Load's cruise band)."""
  try:
    # optional input: never part of card's alive/valid/frequency checks (card's SubMaster can be rebuilt without them)
    for ignored in (sm.ignore_alive, sm.ignore_valid, sm.ignore_average_freq):
      if SERVICE not in ignored:
        ignored.append(SERVICE)
    if not sm.valid[SERVICE] or sm.recv_frame[SERVICE] == 0:
      return None
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    stamp = sm.logMonoTime[SERVICE]
    if not 0 < stamp <= now_ns or now_ns - stamp > STALE_NS:
      return None
    plan = sm[SERVICE]
    source = str(plan.longitudinalPlanSource)
    if source == "cruise" and plan.shouldStop:
      return "cruise_stop"    # stop candidate tagged cruise: stock path (never the lead band, never Drive with Load)
    if source == "cruise" and plan.hasLead:
      return "cruise_shaped"  # lead-shaped cruise plan: the lead-following coast band (bosch_longitudinal.LEAD_FOLLOW_SOURCES)
    return source
  except (KeyError, AttributeError, TypeError):
    return None


def update(card, now_ns: int | None = None) -> None:
  """now_ns: card's own clock for this frame (replay-aware), the clock longitudinalPlan's logMonoTime is compared with."""
  controller = getattr(card.CI, "CC", None)
  owner = getattr(controller, "bosch_longitudinal", None)
  if owner is not None and hasattr(owner, "set_plan_source"):
    owner.set_plan_source(plan_source(card.sm, now_ns))
