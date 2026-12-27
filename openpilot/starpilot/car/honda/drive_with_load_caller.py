"""card hook for Drive with Load: hands the planner's plan source, the closing radar lead and the lead being followed to the Honda
controller before each apply.

Drive with Load (opendbc/car/honda/bosch_dwl.py) only reshapes a plan the cruise candidate made. A lead, the e2e model
(experimental mode), a stop or an unknown source take the stock gas/brake path unchanged: guessing the source from the
plan's value let gentle lead and e2e slowdowns on descents get less braking than stock (review of commit d1395f2).
The source comes from longitudinalPlan, subscribed by card only while the Drive with Load flag file exists; a missing,
invalid or stale message (older than STALE_NS) is an unknown source, which is stock.

The lead comes from radarState (longitudinalPlan carries no lead distance or speed). The controller softens how a brake starts;
lead_brake() is how it knows that a radar lead is closing, how soon, and how hard it brakes. Unknown (missing, invalid, stale,
no closing radar lead) is None: the start of the brake is then as without it. follow_lead() is the lead the steady throttle
(bosch_lead_hold.py) follows; unknown is None there too, and then no gas is held.
"""
import math
import os
import time

SERVICE = "longitudinalPlan"
LEAD_SERVICE = "radarState"
STATE_SERVICE = "selfdriveState"  # the Traffic personality
SERVICES = (SERVICE, LEAD_SERVICE)
STALE_NS = 300_000_000  # 0.3 s: the planner runs at 20 Hz


def subscribe(CP, subscribed_services: list[str]) -> bool:
  """Add longitudinalPlan and radarState to card's services when Drive with Load is on; returns whether it is on. Only the Bosch-A
  Accord ever qualifies: any other car returns False before the flag file is read and its services stay as they were."""
  from openpilot.starpilot.car.honda.longitudinal import read_drive_with_load
  from openpilot.starpilot.longitudinal.cruise_deadband import accord_bosch_a
  if not accord_bosch_a(CP):
    return False
  on = read_drive_with_load()[0]
  if on:
    subscribed_services.extend(name for name in (*SERVICES, STATE_SERVICE) if name not in subscribed_services)
  return on


def _fresh(sm, service: str, now_ns: int | None) -> bool:
  """service has a valid message from the last STALE_NS. Optional input: it is taken out of card's alive/valid/frequency
  checks here (card's SubMaster can be rebuilt without the ignore lists)."""
  for ignored in (sm.ignore_alive, sm.ignore_valid, sm.ignore_average_freq):
    if service not in ignored:
      ignored.append(service)
  if not sm.valid[service] or sm.recv_frame[service] == 0:
    return False
  now_ns = time.monotonic_ns() if now_ns is None else now_ns
  stamp = sm.logMonoTime[service]
  return 0 < stamp <= now_ns and now_ns - stamp <= STALE_NS


def plan_source(sm, now_ns: int | None = None) -> str | None:
  """The planner's current plan source ('cruise', 'lead0', 'e2e', ...), or None when it cannot be trusted. A plan
  labelled cruise counts only with no lead at all and no stop: the planner tags its force-stop / stop-line candidate as
  cruise ("cruise_stop": stock path), and lead shapers (inside_gap_cap, far follow, the Bosch-A step/release/stop-gap) lower the
  target after the source was picked, so a cruise label with a lead present can be a lead-shaped slowdown ("cruise_shaped": the
  lead-following coast band, not Drive with Load's cruise band)."""
  try:
    if not _fresh(sm, SERVICE, now_ns):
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


def lead_brake(sm, now_ns: int | None = None):
  """The closing radar leads as one brake_onset.LeadBrake (fastest closing, shortest time to contact, hardest braking), or
  None. Camera-only leads do not count: their accel is a model guess."""
  from opendbc.car.honda.brake_onset import LeadBrake
  try:
    if not _fresh(sm, LEAD_SERVICE, now_ns):
      return None
    radar_state = sm[LEAD_SERVICE]
    closing, ttc, a_lead = 0.0, math.inf, 0.0
    for lead in (radar_state.leadOne, radar_state.leadTwo):
      if not (lead.present and lead.radar):
        continue
      d_rel, v_rel, a = float(lead.dRel), float(lead.vRel), float(lead.aLeadK)
      if not (math.isfinite(d_rel) and math.isfinite(v_rel) and math.isfinite(a)) or v_rel >= 0.0:
        continue
      closing, ttc, a_lead = max(closing, -v_rel), min(ttc, max(d_rel, 0.0) / -v_rel), min(a_lead, a)
    return LeadBrake(closing, ttc, a_lead) if closing > 0.0 else None
  except (KeyError, AttributeError, TypeError, ValueError):
    return None


def follow_lead(sm, now_ns: int | None = None):
  """The radar lead being followed as one bosch_lead_hold.FollowLead: leadOne's speed, and the nearest distance, fastest closing,
  shortest time to contact and hardest braking of both leads (a second, camera-only one can only end a hold). None without a radar
  leadOne, or when any number is unknown."""
  from opendbc.car.honda.bosch_lead_hold import FollowLead
  try:
    if not _fresh(sm, LEAD_SERVICE, now_ns):
      return None
    one, two = sm[LEAD_SERVICE].leadOne, sm[LEAD_SERVICE].leadTwo
    if not (one.present and one.radar):
      return None
    v_lead = float(one.vLead)
    d_rel, closing, ttc, a_lead = math.inf, -math.inf, math.inf, math.inf
    for lead in (one, two):
      if not lead.present:
        continue
      d, v_rel, a = float(lead.dRel), float(lead.vRel), float(lead.aLeadK)
      if not (math.isfinite(d) and math.isfinite(v_rel) and math.isfinite(a) and math.isfinite(v_lead)):
        return None
      d_rel, closing, a_lead = min(d_rel, d), max(closing, -v_rel), min(a_lead, a)
      if v_rel < 0.0:
        ttc = min(ttc, max(d, 0.0) / -v_rel)
    return FollowLead(d_rel, v_lead, closing, ttc, a_lead)
  except (KeyError, AttributeError, TypeError, ValueError):
    return None


def road_clear(sm, now_ns: int | None = None) -> bool:
  """No lead near, radar or camera, and no stop planned. False when that is not known: the brake is then as without it."""
  from opendbc.car.honda.bosch_mild_brake import lead_is_clear
  try:
    if not (_fresh(sm, SERVICE, now_ns) and _fresh(sm, LEAD_SERVICE, now_ns)) or sm[SERVICE].shouldStop:
      return False
    radar_state = sm[LEAD_SERVICE]
    return all(not lead.present or lead_is_clear(float(lead.dRel), float(lead.vRel), max(float(lead.vLead) - float(lead.vRel), 0.0))
               for lead in (radar_state.leadOne, radar_state.leadTwo))
  except (KeyError, AttributeError, TypeError, ValueError):
    return False


def traffic(sm, now_ns: int | None = None) -> bool:
  """The Traffic personality is on (starpilot/longitudinal/traffic_personality.py). Missing, invalid or stale is off: the steady throttle
  runs as without it. Card's own checks of selfdriveState are left alone, so not _fresh()."""
  from openpilot.starpilot.longitudinal.traffic_personality import active
  return active(sm, time.monotonic_ns() if now_ns is None else now_ns)


_hill_fd: int | None = None


def hill_preview(now_ns: int | None = None):
  """The grade ahead from hill_previewd, or None: off, too old or broken. The file is made once a drive and never replaced."""
  global _hill_fd
  from opendbc.car.honda import hill_preview as hp
  try:
    if _hill_fd is None:
      _hill_fd = os.open(hp.PATH, os.O_RDONLY)
    return hp.decode(os.pread(_hill_fd, hp.SIZE + 1, 0), time.monotonic_ns() if now_ns is None else now_ns)
  except OSError:
    return None


def update(card, now_ns: int | None = None) -> None:
  """now_ns: card's own clock for this frame (replay-aware), the clock the messages' logMonoTime is compared with."""
  controller = getattr(getattr(card, "CI", None), "CC", None)
  owner = getattr(controller, "bosch_longitudinal", None)
  if owner is not None and hasattr(owner, "set_plan_source"):
    owner.set_plan_source(plan_source(card.sm, now_ns))
  if owner is not None and hasattr(owner, "set_lead_brake"):
    owner.set_lead_brake(lead_brake(card.sm, now_ns))
  if owner is not None and hasattr(owner, "set_follow_lead"):
    owner.set_follow_lead(follow_lead(card.sm, now_ns))
  if owner is not None and hasattr(owner, "set_traffic"):
    owner.set_traffic(traffic(card.sm, now_ns))
  if owner is not None and hasattr(owner, "set_road_clear"):
    owner.set_road_clear(road_clear(card.sm, now_ns))
  if owner is not None and hasattr(owner, "set_hill_preview"):
    owner.set_hill_preview(hill_preview(now_ns))
