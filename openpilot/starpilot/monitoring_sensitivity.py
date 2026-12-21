"""Driver monitoring sensitivity for this fork (owner 2026-12-21: one third as sensitive as stock).

Sensitivity here is how long a distraction is tolerated before each alert. Every timeout of the stock schedule is multiplied
by TIMEOUT_SCALE, which keeps the alert ladder (the awareness fractions where alert 1 and alert 2 fire) and the lockout
rules exactly as stock: vision 5 / 8 / 13 s become 15 / 24 / 39 s, wheel touch 5 / 15 / 25 s become 15 / 45 / 75 s.
Pose, blink, phone and sleep thresholds are untouched, so what counts as distracted is stock; only the grace is longer.
Testing Mode (DmSilentMode, 24 h timing) is left as it is: scaling it would only overflow it.

Upstream owns selfdrive/monitoring/policy.py and its sync overwrites edits there; the only line this needs in that file is the
call to apply() at the end of monitoring_settings_for. test_monitoring_sensitivity.py fails if that hook goes missing."""

TIMEOUT_SCALE = 3.0
TIMEOUT_ATTRS = (
  '_VISION_POLICY_ALERT_1_TIMEOUT', '_VISION_POLICY_ALERT_2_TIMEOUT', '_VISION_POLICY_ALERT_3_TIMEOUT',
  '_WHEELTOUCH_POLICY_ALERT_1_TIMEOUT', '_WHEELTOUCH_POLICY_ALERT_2_TIMEOUT', '_WHEELTOUCH_POLICY_ALERT_3_TIMEOUT',
)
TESTING_MODE_MIN_TIMEOUT_S = 80000.  # the 24 h timing of Testing Mode: already off the scale


def apply(settings, scale: float = TIMEOUT_SCALE):
  """Scale the alert timeouts in place and return the settings. A settings object already in Testing Mode is left alone."""
  if scale == 1.0 or settings._VISION_POLICY_ALERT_3_TIMEOUT >= TESTING_MODE_MIN_TIMEOUT_S:
    return settings
  for name in TIMEOUT_ATTRS:
    setattr(settings, name, getattr(settings, name) * scale)
  return settings
