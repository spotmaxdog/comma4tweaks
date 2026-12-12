"""card hook for Drive with Load: hands the planner's plan source to the Honda controller before each apply.

Drive with Load (opendbc/car/honda/bosch_coast.py) only reshapes a plan the cruise candidate made. A lead, the e2e model
(experimental mode), a stop or an unknown source take the stock gas/brake path unchanged: guessing the source from the
plan's value let gentle lead and e2e slowdowns on descents get less braking than stock (review of commit d1395f2).
The source comes from longitudinalPlan, subscribed by card only while the Drive with Load flag file exists; a missing,
invalid or stale message (older than STALE_NS) is an unknown source, which is stock.
"""
import time

SERVICE = "longitudinalPlan"
STALE_NS = 300_000_000  # 0.3 s: the planner runs at 20 Hz


def subscribe(subscribed_services: list[str]) -> bool:
  """Add longitudinalPlan to card's services when Drive with Load is on; returns whether it is on."""
  from openpilot.starpilot.car.honda.longitudinal import read_drive_with_load
  on = read_drive_with_load()[0]
  if on and SERVICE not in subscribed_services:
    subscribed_services.append(SERVICE)
  return on


def plan_source(sm, now_ns: int | None = None) -> str | None:
  """The planner's current plan source ('cruise', 'lead0', 'e2e', ...), or None when it cannot be trusted."""
  try:
    # optional input: never part of card's alive/valid/frequency checks (card's SubMaster can be rebuilt without them)
    for ignored in (sm.ignore_alive, sm.ignore_valid, sm.ignore_average_freq):
      if SERVICE not in ignored:
        ignored.append(SERVICE)
    if not sm.valid[SERVICE] or sm.recv_frame[SERVICE] == 0:
      return None
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    if now_ns - sm.logMonoTime[SERVICE] > STALE_NS:
      return None
    return str(sm[SERVICE].longitudinalPlanSource)
  except (KeyError, AttributeError, TypeError):
    return None


def update(card) -> None:
  controller = getattr(card.CI, "CC", None)
  owner = getattr(controller, "bosch_longitudinal", None)
  if owner is not None and hasattr(owner, "set_plan_source"):
    owner.set_plan_source(plan_source(card.sm))
