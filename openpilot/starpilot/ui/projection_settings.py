"""The comma's own settings pages for the Android Auto screen: same rows, same owners, same locks."""
import time

from openpilot.cereal import log
from openpilot.starpilot.ui.feature_settings_state import (FEATURE_CONFIRM_ACTIONS, FeaturePage, FeatureSettingsState, boolean_value, is_heading,
                                                           is_long_confirm_action, row_change, row_request, value_reason, value_text)
from openpilot.starpilot.ui.lane_change_feature import KEYS as LANE_CHANGE_KEYS, confirm_question as lane_change_question
from openpilot.starpilot.ui import projection_screen_page as screen_page
from openpilot.starpilot.ui.runtime_snapshot import display_message
from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS, confirmation_question as vehicle_question

STANDING_MPS = 0.1
# (page, name, what it is) on the car screen.
ROOT = (('screen', 'This screen', 'What this car screen shows'), ('features', 'Driving controls', 'Steering, speed, following and modes'),
        ('appearance', 'Visuals', 'The comma screen, and the camera view of both'), ('sounds', 'Sounds and alerts', ''),
        ('display', 'Comma display', 'Brightness and screen timing'))
ON_COMMA = 'Change this on the comma'
# Car setup can write to the car's own computers, and the AOL choice is saved in the background of the comma's own page.
COMMA_PAGES = (FeaturePage.VEHICLE, FeaturePage.VEHICLE_PEDAL, FeaturePage.VEHICLE_RADAR)
COMMA_KEYS = ('AlwaysOnLateral',)
PAGES = {str(page) for page in FeaturePage} - {str(page) for page in COMMA_PAGES}


def standing(ui, now_ns: int) -> bool:
  """Ignition off, or stopped by the car's own fresh speed; unknown counts as moving.
  Openpilot off is not enough: it also goes off while driving, too hot or by Force Offroad."""
  if not ui.started:
    return bool(ui.sm.alive['pandaStates'] and ui.panda_type != log.PandaState.PandaType.unknown and not ui.ignition)
  car = display_message(ui.sm, 'carState', now_ns, after_frame=ui.started_frame)
  return car is not None and car.canValid and abs(car.vEgo) < STANDING_MPS


def _state(session, ui, page: str, viewport) -> FeatureSettingsState | None:
  if page == 'screen':
    return screen_page.snapshot(ui.params, viewport)
  if page == 'appearance':
    return session.appearance_owner.snapshot(session.profile)
  if page == 'sounds':
    return session.sounds_owner.snapshot()
  if page == 'display':
    return session.display_owner.snapshot(session.profile)
  if page == 'features':
    page = str(FeaturePage.HUB)
  if page not in PAGES:
    return None
  return session.feature_owner.snapshot(page, parked=session.configuration_allowed(), system_long=session._feature_authority('long_plan'),
                                        lateral_context=session._feature_authority('lane'), metric=bool(ui.is_metric), configure_while_driving=True)


def _on_comma(page: str, row) -> bool:
  return bool(row.key in COMMA_KEYS or row.actions or row.page in COMMA_PAGES or row.key in FEATURE_CONFIRM_ACTIONS or is_long_confirm_action(row.key) or
              page in ('appearance', 'display', 'sounds') and row.page or row.action_label)


def _row(page: str, row) -> dict:
  if is_heading(row.key):
    return {'key': row.key, 'label': row.label, 'kind': 'heading', 'text': '', 'reason': ''}
  level = bool(row.step and row.choices == ('Auto',) and row.value != 'Auto')  # a fixed level; its way back to Auto is a row of its own
  kind = ('number' if level else 'page' if row.page else 'switch' if boolean_value(row) is not None else 'choice' if row.repair_value or row.choices else
          'number' if row.step else 'text')
  available, reason = bool(row.available), value_reason(row)
  if row.key or row.page:
    if _on_comma(page, row):
      available, reason = False, ON_COMMA
  else:
    kind = 'text'
  return {'key': row.key, 'label': row.label, 'kind': kind, 'text': value_text(row), 'value': row.value, 'reason': reason,
          'available': available, 'page': str(row.page), 'on': boolean_value(row) is True,
          'choices': [choice for choice in row.choices if choice not in row.disabled_choices]}


def _page(session, ui, page: str, viewport) -> dict:
  if page == 'root':
    return {'page': page, 'title': 'Settings', 'rows': [{'key': '', 'label': label, 'kind': 'page', 'text': '', 'reason': reason, 'available': True,
                                                         'page': name} for name, label, reason in ROOT]}
  state = _state(session, ui, page, viewport)
  if state is None:
    return {'error': ON_COMMA}
  return {'page': page, 'title': state.title, 'rows': [_row(page, row) for row in state.rows]}


def _change(session, ui, request: dict) -> dict:
  page, key, viewport = str(request.get('page')), request.get('key'), request.get('viewport')
  if not standing(ui, time.monotonic_ns()):
    return {'error': 'Stop the car to change settings'}
  state = _state(session, ui, page, viewport)
  row = next((row for row in state.rows if row.key and row.key == key), None) if state is not None else None
  if row is None or _on_comma(page, row) or row.page:
    return {'error': ON_COMMA}
  if not row.available:
    return {'error': value_reason(row) or 'Not available right now'}
  if row.value != request.get('seen'):
    return {**_page(session, ui, page, viewport), 'notice': 'This had changed. Look again.'}
  choice, direction = request.get('choice'), request.get('direction', 1)
  if choice is not None:
    change = row_request(row, choice) if choice in row.choices and choice not in row.disabled_choices and not row.repair_value else None
  elif row.value == 'Auto' and row.step and (middle := next((value for value in row.choices if value.rstrip('%') == '50'), None)):
    change = row_request(row, middle)  # not the lowest one: a dark screen or no sound
  else:
    change = row_change(row, direction) if type(direction) is int and direction in (-1, 1) else None
  if change is None:
    return {'error': 'Already at the limit'}
  if change.key in VEHICLE_BOOL_KEYS or change.key in LANE_CHANGE_KEYS:
    if request.get('confirmed') is not True:
      return {'question': vehicle_question(change) if change.key in VEHICLE_BOOL_KEYS else lane_change_question(change)}
    from dataclasses import replace
    change = replace(change, confirmation=True)
  def save_screen(change):
    return screen_page.apply(ui.params, viewport, change, lambda: session._projection_settings)
  apply = {'screen': save_screen, 'appearance': session.appearance_request, 'sounds': session.sounds_request, 'display': session.display_request}.get(page, session.feature_request)
  saved = apply(change)
  return {**_page(session, ui, page, viewport), 'notice': 'Saved' if saved else 'Not saved. Look again.'}


def answer(session, ui, request: dict) -> dict:
  """One request of the car screen. Reading works at any time; a change needs the car to stand still."""
  if ui.replay_clock is not None:
    return {'error': ON_COMMA}
  session._projection_settings = True  # the owners' authority for this one call
  try:
    if request.get('op') == 'change':
      return _change(session, ui, request)
    return _page(session, ui, str(request.get('page')), request.get('viewport'))
  except (OSError, ValueError, TypeError, RuntimeError, KeyError):
    return {'error': 'This page could not be read'}
  finally:
    session._projection_settings = False
