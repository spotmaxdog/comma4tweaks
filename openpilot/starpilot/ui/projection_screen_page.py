"""The car screen's own switches: they live in its layout document, not in the comma's settings."""
import json

from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.system.starport.projection_layout import (DOCUMENT_KEY, LEAD_INFO_CHOICES, MAX_BYTES, ProjectionLayoutSource, comma_display,
                                                                   decode_layout_for_viewport, default_layout_for_viewport, validate_layout_for_viewport)
from openpilot.starpilot.ui.appearance_preferences import onroad_appearance
from openpilot.starpilot.ui.feature_settings_state import FeatureRow, FeatureSettingsState

SWITCHES = (('leadIndicator', 'Lead Indicator'), ('leadInfo', 'Lead Info'), ('blindSpotBorder', 'Red blind-spot border'),
            ('signalBorder', 'Turn signal border'), ('blindSpotCamera', 'Blind-spot camera'), ('wheelPedalFeedback', 'Wheel brake and acceleration colors'),
            ('showMaxSpeed', 'Set speed'), ('mapNorthUp', 'Map points north'),
            ('clock24Hour', '24-hour clock'))
WIDGETS = (('nav_map', 'Map'), ('nav_card', 'Turn-by-turn'), ('nav_home', 'Home button'), ('nav_work', 'Work button'), ('bookmark', 'Bookmark button'),
           ('now_playing', 'Now playing'), ('stopped_timer', 'Stopped timer'), ('clock', 'Clock'), ('weather', 'Weather'),
           ('engine_info', 'Engine'),
           ('driving_mode_descriptions', 'Driving mode'), ('driver_monitor', 'Driver monitoring'), ('steering_wheel', 'Steering wheel'), ('network_signal', 'Connections'))
WIDGET = 'widget:'


def _read(params, viewport, source):
  raw, readable = read_saved(source, DOCUMENT_KEY, MAX_BYTES)
  if not readable:
    return raw, None
  if raw is None:
    return raw, default_layout_for_viewport(viewport, comma_display(onroad_appearance(params)))
  try:
    return raw, decode_layout_for_viewport(raw, viewport)
  except (ValueError, TypeError, UnicodeError, OverflowError, RecursionError):
    return raw, None  # never written over from here


def _viewport(value) -> tuple[int, int]:
  if type(value) is not list or len(value) != 2 or any(type(side) is not int for side in value):
    raise ValueError('Unknown car screen')
  return value[0], value[1]


def snapshot(params, viewport, source=None) -> FeatureSettingsState:
  raw, document = _read(params, _viewport(viewport), source or ProjectionLayoutSource())
  if document is None:
    rows = (FeatureRow('', 'The saved layout cannot be read', '', reason='Repair it in The Galaxy, Android Auto layout'),)
  else:
    rows = tuple(FeatureRow(key, label, document[key] if key == 'leadInfo' else 'On' if document[key] else 'Off', source=raw,
                            choices=LEAD_INFO_CHOICES if key == 'leadInfo' else ('Off', 'On'),
                            available=key != 'leadInfo' or document['leadIndicator'], reason='Turn on Lead Indicator first'
                            if key == 'leadInfo' and not document['leadIndicator'] else '') for key, label in SWITCHES)
    rows += tuple(FeatureRow(WIDGET + key, label, 'On' if document['widgets'][key]['enabled'] else 'Off', source=raw, choices=('Off', 'On'), available=True)
                  for key, label in WIDGETS if key in document['widgets'])
  return FeatureSettingsState(page='screen', title='This screen', rows=rows)


def apply(params, viewport, request, authorized, source=None) -> bool:
  source, viewport = source or ProjectionLayoutSource(), _viewport(viewport)
  raw, document = _read(params, viewport, source)
  if document is None or raw != request.expected:
    return False
  if request.key.startswith(WIDGET):
    document['widgets'][request.key.removeprefix(WIDGET)]['enabled'] = request.value == 'On'
  else:
    document[request.key] = request.value if request.key == 'leadInfo' else request.value == 'On'
  try:
    encoded = json.dumps(validate_layout_for_viewport(document, viewport), separators=(',', ':'), allow_nan=False).encode()
  except (ValueError, KeyError, TypeError):
    return False
  source.prepare()
  result = commit_exact(source, key=DOCUMENT_KEY, max_bytes=MAX_BYTES, raw=encoded, expected=raw, authorized=authorized, temp_prefix='.projection-layout-')
  return bool(result.committed and result.verified)
