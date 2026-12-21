"""Driver attentiveness score drawn under the driver monitoring indicator. Pure helpers (no raylib import).

The score is the active policy's awareness percent from driverMonitoringState: 100 means fully attentive and it falls toward 0
as the driver is inattentive; at 0 the terminal alert fires. The two policies fall at different rates, so the colour steps use
that policy's alert thresholds (stock timing: vision 5 s / 8 s / 13 s, wheel touch 5 s / 15 s / 25 s). With Testing Mode
(DmSilentMode) on the percent barely moves, which is itself the honest reading of that mode."""
import math

VISION_YELLOW_AT = 61      # awareness at or below this: alert 1 level (1 - 5/13)
VISION_RED_AT = 38         # alert 2 level (1 - 8/13)
WHEELTOUCH_YELLOW_AT = 80  # 1 - 5/25
WHEELTOUCH_RED_AT = 40     # 1 - 15/25

WHITE = (255, 255, 255, 235)
YELLOW = (255, 210, 60, 245)
RED = (255, 70, 60, 255)
GREY = (110, 110, 110, 200)


def attention_score(monitor, vision_active: bool):
  """The 0-100 percent of the policy that is active now, or None when the observation is unreadable."""
  try:
    state = monitor.visionPolicyState if vision_active else monitor.wheeltouchPolicyState
    value = float(state.awarenessPercent)
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None
  if not math.isfinite(value) or not 0. <= value <= 100.:
    return None
  return int(value)


def score_text(score) -> str:
  return '--' if score is None else str(int(score))


def score_color(score, vision_active: bool):
  if score is None:
    return GREY
  yellow_at, red_at = (VISION_YELLOW_AT, VISION_RED_AT) if vision_active else (WHEELTOUCH_YELLOW_AT, WHEELTOUCH_RED_AT)
  if score <= red_at:
    return RED
  if score <= yellow_at:
    return YELLOW
  return WHITE


def score_origin(bounds, text_width: float, text_height: float, gap: float = 2.):
  """Top-left of the text, centred under the indicator's square."""
  return bounds.x + bounds.width / 2 - text_width / 2, bounds.y + bounds.height + gap
