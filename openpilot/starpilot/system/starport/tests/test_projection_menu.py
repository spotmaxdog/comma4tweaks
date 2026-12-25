"""The car screen's menu with the real navigation owner, the real settings owners and the real sockets between them."""
import json
import time
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.starpilot.navigation.owner import NavigationOwner, destination
from openpilot.starpilot.system.starport.projection_layout import (CAR_EXIT, default_layout_for_viewport, layout_metadata_for_viewport, placement_size)
from openpilot.starpilot.system.starport.projection_menu import ProjectionMenu, button_place
from openpilot.starpilot.system.starport.projection_places import TYPING_PAUSE_S, ProjectionPlaces
from openpilot.starpilot.system.starport.projection_settings_link import ANSWER_WAIT_S, SettingsClient, SettingsServer
from openpilot.starpilot.ui import projection_settings
from openpilot.starpilot.ui.appearance_owner import AppearanceOwner
from openpilot.starpilot.ui.display_owner import DisplayOwner
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert
from openpilot.starpilot.ui.presentation import Profile
from openpilot.starpilot.ui.sounds_owner import SoundsOwner

VIEWPORT = (1920, 1080)
LAYOUT = default_layout_for_viewport(VIEWPORT)
SUGGEST = 'openpilot.starpilot.navigation.google_places.autocomplete'
DETAILS = 'openpilot.starpilot.navigation.google_places.place_details'


class Graphics:
  def __getattr__(self, name):
    return (lambda *values: values) if name in ('Rectangle', 'Color', 'Vector2') else (lambda *_: None)


class Fonts:
  def __init__(self): self.drawn = []
  def measure(self, text, role, size): return NS(width=len(text) * size * .5, height=size)
  def draw(self, text, role, size, x, y, color=None): self.drawn.append(text)


class Session:
  """The parts of StarShellSession the settings pages use, with its real owners."""
  profile = Profile.COMPACT

  def __init__(self, params, cp=None):
    self.parked = True
    self._projection_settings = False
    allowed = lambda *_: self._projection_settings  # noqa: E731
    self.feature_owner = FeatureSettingsOwner(params, allowed, on_device=True, vehicle_fingerprint=lambda: None, vehicle_params=lambda: cp)
    self.appearance_owner = AppearanceOwner(params, allowed, vehicle_params=lambda: cp)
    self.sounds_owner, self.display_owner = SoundsOwner(params, allowed), DisplayOwner(params, allowed)
    self.feature_request, self.appearance_request = self.feature_owner.apply, self.appearance_owner.apply
    self.sounds_request, self.display_request = self.sounds_owner.apply, self.display_owner.apply

  def configuration_allowed(self): return self.parked
  def _feature_authority(self, group): return False


@pytest.fixture
def screen(tmp_path):
  Params().remove('GapMeter')
  (tmp_path / 'nav').mkdir()
  owner = NavigationOwner(tmp_path / 'nav', runtime_source=dict, transient_root=tmp_path / 'boot')
  home = dict(destination({'name': 'My home', 'latitude': 36.1, 'longitude': -115.1}), label='home')
  recent = destination({'name': 'Hardware store', 'latitude': 36.3, 'longitude': -115.3})
  owner.path.write_text(json.dumps({'version': 1, 'revision': 'initial', 'enabled': True, 'token': 'pk.synthetic', 'destination': None, 'favorites': [home],
                                    'recents': [recent], 'routeProvider': 'google', 'googleKey': 'A' * 39}))
  server, link = SettingsServer(tmp_path / 'server', tmp_path / 'client'), SettingsClient(tmp_path / 'server', tmp_path / 'client')
  menu = ProjectionMenu(Graphics(), Fonts(), NS(BOLD='b', MEDIUM='m'), VIEWPORT, ProjectionPlaces(owner), link)
  ui = NS(started=False, started_frame=0, sm=NS(alive={'pandaStates': True}), panda_type=log.PandaState.PandaType.redPanda, ignition=False, is_metric=False, replay_clock=None, params=Params())
  result = Screen(menu, owner, server, Session(Params()), ui)
  with patch.object(owner, 'snapshot', return_value={}):
    yield result
  menu.close()
  server.close()


class Screen:
  def __init__(self, menu, owner, server, session, ui):
    self.menu, self.owner, self.server, self.session, self.ui = menu, owner, server, session, ui
    self.standing, self.alert, self.warning = True, None, False

  def frame(self):
    self.server.poll(lambda request: projection_settings.answer(self.session, self.ui, request))
    self.menu.fonts.drawn.clear()
    self.menu.update(self.owner.read_routing(), self.standing, self.alert, self.warning)
    self.menu.draw(LAYOUT)
    return self.menu.fonts.drawn

  def wait(self, done):
    end = time.monotonic() + 5.0
    while not done():
      assert time.monotonic() < end
      time.sleep(0.01)
      self.frame()

  def tap(self, *wanted):
    self.frame()
    x, y, width, height, _ = next(region for region in self.menu._regions if region[4][:len(wanted)] == wanted)
    if wanted[0] == 'place':
      width = 100
    self.menu._past.clear()  # as if the driver had looked first
    assert self.menu.touch('down', x + width / 2, y + height / 2)
    self.menu.touch('up', x + width / 2, y + height / 2)
    return self.frame()

  def settings(self, *pages):
    self.tap('open')
    self.tap('tab', 'settings')
    self.wait(lambda: self.menu.page is not None)
    for page in pages:
      self.tap('setting', ('', page))
      self.wait(lambda: self.menu.page is not None and not self.menu.link.waiting)


def test_typing_an_address_finds_places_and_starts_the_route(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  rows = [{'id': 'place-1', 'name': 'Coffee House', 'description': '1 Main St'}]
  with patch(SUGGEST, return_value=rows) as suggest, \
       patch(DETAILS, return_value={'address': '1 Main St', 'latitude': 36.5, 'longitude': -115.5}):
    for letter in 'coffee':
      screen.tap('key', letter)
    assert suggest.call_count == 0, 'nothing is looked up while the fingers still type'
    screen.wait(lambda: screen.menu.places.results)
    assert suggest.call_count == 1 and suggest.call_args.args[2] == 'coffee'
    assert 'Coffee House' in screen.frame()
    screen.tap('place', 'place-1')
    screen.wait(lambda: not screen.menu.open)
  assert screen.owner.read_routing()['destination']['name'] == 'Coffee House'


def test_the_search_key_gives_results_that_stay_in_the_recent_places(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  for letter in 'library':
    screen.tap('key', letter)
  found = [{'name': 'City Library', 'address': '5 Oak St', 'latitude': 36.6, 'longitude': -115.6}]
  with patch('openpilot.starpilot.navigation.google_places.text_search', return_value=found):
    screen.tap('key', 'search')
    screen.wait(lambda: screen.menu.places.results)
    screen.tap('place')
    screen.wait(lambda: not screen.menu.open)
  assert [row['name'] for row in screen.owner.read()['recents']] == ['City Library', 'Hardware store']


def test_moving_offers_places_and_the_keyboard_but_no_settings(screen):
  screen.settings('appearance')
  screen.standing = False
  drawn = screen.frame()
  assert screen.menu.tab == 'places' and 'My home' in drawn and 'Hardware store' in drawn
  assert not any(region[4] == ('tab', 'settings') or region[4][0] == 'setting' for region in screen.menu._regions)
  screen.tap('place')
  screen.wait(lambda: not screen.menu.open)
  assert screen.owner.read_routing()['destination']['name'] == 'My home'
  screen.tap('open')
  screen.tap('end')
  screen.wait(lambda: not screen.menu.open)
  assert screen.owner.read_routing()['destination'] is None


@pytest.mark.parametrize('standing,alert,closes', [
  (True, OnroadAlert(AlertSize.SMALL, 'Press Resume to Exit Standstill'), False),
  (True, OnroadAlert(AlertSize.FULL, 'TAKE CONTROL IMMEDIATELY'), True),
  (True, OnroadAlert(AlertSize.SMALL, 'Brake!', critical=True), True),
  (False, OnroadAlert(AlertSize.SMALL, 'Steer Assist Unavailable'), True)])
def test_an_alert_closes_the_menu_unless_it_is_a_small_one_at_a_stop(screen, standing, alert, closes):
  screen.standing = standing
  screen.tap('open')
  screen.alert = alert
  drawn = screen.frame()
  assert screen.menu.open is not closes
  assert (alert.text1 in drawn) is not closes
  assert not closes or not screen.menu._regions  # the button leaves the picture too


def test_a_failed_lookup_says_so_and_a_late_one_is_dropped(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  places = screen.menu.places
  with patch.object(screen.owner, 'search_places', side_effect=OSError):
    places.search('coffee')
    screen.wait(lambda: not places.busy)
  assert 'connection' in places.message
  with patch.object(screen.owner, 'search_places', side_effect=lambda *_, **__: time.sleep(0.2) or [{'id': 'old', 'name': 'Old'}]):
    places.search('coffee')
    time.sleep(0.05)
    places.typed('co')
    time.sleep(0.4)
  assert places.results == [] and not places.busy


def test_navigation_not_set_up_is_explained(screen):
  document = json.loads(screen.owner.path.read_text())
  screen.owner.path.write_text(json.dumps({**document, 'enabled': False}))
  assert 'Set up navigation in The Galaxy first' in screen.tap('open')


def test_a_switch_changes_the_commas_own_setting(screen):
  screen.settings('appearance')
  row = next(row for row in screen.menu.page['rows'] if row['key'] == 'GapMeter')
  assert row['on'] and row['available']
  screen.menu._setting(('GapMeter', ''), 1)
  screen.wait(lambda: not screen.menu.link.waiting)
  assert screen.menu.notice == 'Saved' and not Params().get_bool('GapMeter')
  assert not next(row for row in screen.menu.page['rows'] if row['key'] == 'GapMeter')['on']
  assert not screen.session._projection_settings, 'the authority ends with the answer'


def test_a_change_on_an_outdated_value_is_refused(screen):
  screen.settings('appearance')
  Params().put_bool('GapMeter', False)
  screen.menu._setting(('GapMeter', ''), 1)
  screen.wait(lambda: not screen.menu.link.waiting)
  assert 'changed' in screen.menu.notice and not Params().get_bool('GapMeter')


def test_the_comma_itself_refuses_a_change_while_moving(screen):
  screen.settings('appearance')
  screen.ui.started, screen.ui.sm = True, None
  with patch.object(projection_settings, 'display_message', return_value=NS(canValid=True, vEgo=3.0)):
    screen.menu._setting(('GapMeter', ''), 1)
    screen.wait(lambda: not screen.menu.link.waiting)
  assert 'Stop the car' in screen.menu.notice and Params().get('GapMeter') is not False
  with patch.object(projection_settings, 'display_message', return_value=None):
    assert not projection_settings.standing(screen.ui, 0), 'an unknown speed counts as moving'


@pytest.mark.parametrize('page', ['root', 'features', 'appearance', 'sounds', 'display', *sorted(projection_settings.PAGES)])
def test_every_page_can_be_read_and_drawn(screen, page):
  answer = projection_settings.answer(screen.session, screen.ui, {'op': 'page', 'page': page})
  assert 'error' not in answer and (answer['rows'] or page not in ('root', 'features', 'appearance', 'sounds', 'display'))
  screen.tap('open')
  screen.menu.tab, screen.menu.page = 'settings', json.loads(json.dumps(answer))
  assert screen.frame()
  for row in answer['rows']:
    if row['kind'] == 'page' and row['available']:
      assert row['page'] in projection_settings.PAGES or page == 'root'


@pytest.mark.parametrize('page', ['vehicle', 'vehicle/radar', '../x', '', 'None'])
def test_car_setup_pages_stay_on_the_comma(screen, page):
  assert 'error' in projection_settings.answer(screen.session, screen.ui, {'op': 'page', 'page': page})


@pytest.mark.parametrize('request_', [{'op': 'change'}, {'op': 'change', 'page': 'appearance', 'key': None}, {'op': 'change', 'page': [], 'key': 3},
                                      {'op': 'change', 'page': 'features', 'key': 'AlwaysOnLateral', 'seen': 'On'},
                                      {'op': 'change', 'page': 'appearance', 'key': 'GapMeter', 'seen': 'On', 'direction': 5},
                                      {'op': 'change', 'page': 'appearance', 'key': 'GapMeter', 'seen': 'On', 'choice': 'x'}])
def test_odd_requests_change_nothing(screen, request_):
  assert 'error' in projection_settings.answer(screen.session, screen.ui, request_)


def test_no_answer_is_reported(screen):
  link = screen.menu.link
  now = [0.0]
  link.clock = lambda: now[0]
  assert link.ask({'op': 'page', 'page': 'root'}) and link.answer() is None
  now[0] = ANSWER_WAIT_S + 0.1
  assert 'did not answer' in link.answer()['error'] and not link.waiting


def test_a_drag_scrolls_and_does_not_choose(screen):
  document = json.loads(screen.owner.path.read_text())
  document['recents'] = [destination({'name': f'Place {i}', 'latitude': 30.0 + i, 'longitude': -100.0}) for i in range(10)]
  screen.owner.path.write_text(json.dumps(document))
  screen.tap('open')
  menu = screen.menu
  x, y, *_ = next(region for region in menu._regions if region[4][0] == 'place')
  menu.touch('down', x + 50, y + 400)
  menu.touch('move', x + 50, y + 130)
  menu.touch('up', x + 50, y + 130)
  assert menu.scroll == 2 and menu.open and not menu.places.busy
  menu.touch('down', x + 50, y + 100)
  menu.touch('up', x + 90, y + 100)
  assert not menu.places.busy, 'a slide is not a tap'


@pytest.mark.parametrize('viewport', [(1920, 1080), (1860, 1116), (2880, 1080)])
@pytest.mark.parametrize('corner', [None, (30, 30), 'right'])
def test_the_button_covers_no_other_widget(viewport, corner):
  layout = default_layout_for_viewport(viewport)
  if corner is not None:
    layout['widgets'][CAR_EXIT].update(x=viewport[0] - 126 if corner == 'right' else corner[0], y=30 if corner != 'right' else viewport[1] - 126)
  x, y = button_place(layout, *viewport)
  assert 30 <= x <= viewport[0] - 126 and 30 <= y <= viewport[1] - 126
  known = layout_metadata_for_viewport(viewport)['widgets']
  for key, placed in layout['widgets'].items():
    if placed['enabled'] and not key.startswith('pip_'):
      width, height = placement_size(key, known[key], placed, layout)
      assert not (x < placed['x'] + width and placed['x'] < x + 96 and y < placed['y'] + height and placed['y'] < y + 96), key


def test_this_screens_own_switches_are_saved_in_its_layout(screen, tmp_path, monkeypatch):
  source = projection_settings.screen_page.ProjectionLayoutSource(tmp_path / 'layouts/document.json')
  monkeypatch.setattr(projection_settings.screen_page, 'ProjectionLayoutSource', lambda: source)
  screen.settings('screen')
  for key in ('leadIndicator', 'widget:nav_map', 'widget:clock'):
    before = next(row for row in screen.menu.page['rows'] if row['key'] == key)['on']
    screen.menu._setting((key, ''), 1)
    screen.wait(lambda: not screen.menu.link.waiting)
    assert screen.menu.notice == 'Saved'
    assert next(row for row in screen.menu.page['rows'] if row['key'] == key)['on'] is not before
  saved = json.loads(source.path.read_text())
  assert saved['canvas'] == {'width': 1920, 'height': 1080} and type(saved['leadIndicator']) is bool
  source.path.write_text('{broken')
  assert 'cannot be read' in projection_settings.answer(screen.session, screen.ui, {'op': 'page', 'page': 'screen', 'viewport': [1920, 1080]})['rows'][0]['label']
  assert source.path.read_text() == '{broken'
  for viewport in (None, [1], ['a', 'b'], [10, 10]):
    assert 'error' in projection_settings.answer(screen.session, screen.ui, {'op': 'page', 'page': 'screen', 'viewport': viewport}) or viewport == [10, 10]


@pytest.mark.parametrize('ignition,alive,panda', [(True, True, 'redPanda'), (False, False, 'redPanda'), (False, True, 'unknown')])
def test_openpilot_off_is_not_parked(screen, ignition, alive, panda):
  assert projection_settings.standing(screen.ui, 0)
  screen.ui.ignition, screen.ui.sm.alive['pandaStates'] = ignition, alive
  screen.ui.panda_type = getattr(log.PandaState.PandaType, panda)
  assert not projection_settings.standing(screen.ui, 0)
  request = {'op': 'change', 'page': 'appearance', 'key': 'GapMeter', 'seen': 'On', 'direction': 1}
  assert 'Stop the car' in projection_settings.answer(screen.session, screen.ui, request)['error']


def test_a_level_on_auto_starts_in_the_middle_and_goes_both_ways(screen):
  def row():
    return next(row for row in screen.menu.page['rows'] if row['key'] == key)
  screen.settings('sounds')
  key = next(row['key'] for row in screen.menu.page['rows'] if row['value'] == 'Auto' and row['available'])
  for direction, value in ((1, 50.), (-1, 45.), (1, 50.)):
    screen.menu._setting((key, ''), direction)
    screen.wait(lambda: not screen.menu.link.waiting)
    assert row()['kind'] == 'number' and float(row()['value'].rstrip('%')) == value


def slow_choice(screen, name):
  row = {'id': name, 'name': name, 'latitude': 36.5, 'longitude': -115.5}
  screen.menu.places.results = [*screen.menu.places.results, row]
  screen.menu._choose_place(name)


def test_a_choice_that_was_cancelled_or_replaced_is_never_saved(screen):
  real = screen.owner.read
  with patch.object(screen.owner, 'read', side_effect=lambda: time.sleep(0.15) or real()):
    screen.tap('open')
    screen.tap('tab', 'typing')
    slow_choice(screen, 'A')
    time.sleep(0.05)
    screen.menu.close_menu()
    screen.tap('open')
    time.sleep(0.4)
    screen.frame()
    assert screen.menu.open and real()['destination'] is None
    screen.tap('tab', 'typing')
    slow_choice(screen, 'A')
    time.sleep(0.05)
    screen.tap('key', 'b')
    slow_choice(screen, 'B')
    screen.wait(lambda: not screen.menu.open)
    assert real()['destination']['name'] == 'B'


def test_a_shown_place_can_be_chosen_while_the_next_lookup_runs(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  with patch.object(screen.owner, 'search_places', side_effect=lambda *_, **__: time.sleep(0.2) or []):
    screen.menu.places._start('suggest', 'coffee')
    slow_choice(screen, 'A')
    screen.wait(lambda: not screen.menu.open)
  assert screen.owner.read()['destination']['name'] == 'A'


def test_the_panel_over_the_road_leaves_the_rest_alone_and_closes_by_itself(screen):
  now = [100.]
  screen.menu.places.clock = lambda: now[0]
  screen.standing = False
  screen.tap('open')
  assert not screen.menu.touch('down', 200, 150) and not screen.menu.touch('up', 200, 150), 'the speed-limit card stands there'
  assert screen.menu.touch('down', 200, 900) and screen.menu.touch('up', 200, 900)
  now[0] += 15
  screen.frame()
  assert screen.menu.open
  now[0] += 15
  screen.frame()
  assert not screen.menu.open


def test_an_address_can_be_typed_while_moving(screen):
  now = [100.]
  screen.menu.places.clock = lambda: now[0]
  screen.standing = False
  screen.tap('open')
  screen.tap('tab', 'typing')
  rows = [{'id': 'place-1', 'name': 'Coffee House', 'description': '1 Main St'}, {'id': 'place-2', 'name': 'Coffee Lane'}]
  with patch(SUGGEST, return_value=rows), patch(DETAILS, return_value={'address': '1 Main St', 'latitude': 36.5, 'longitude': -115.5}):
    for letter in 'coffee':
      screen.tap('key', letter)
    assert min(region[1] for region in screen.menu._regions) >= 327, 'the speed and the speed limit stay in view'
    screen.alert = OnroadAlert(AlertSize.SMALL, 'Steer Assist Unavailable')
    assert not screen.frame() and not screen.menu._regions, 'an alert is never covered'
    screen.alert = None
    screen.frame()
    assert screen.menu.text == 'coffee' and screen.menu.open
    now[0] += 1
    screen.wait(lambda: screen.menu.places.results)
    assert {'Coffee House', '1 Main St', 'Coffee Lane'} <= set(screen.frame())
    boxes = [region for region in screen.menu._regions if region[4][0] in ('place', 'key', 'tab')]
    assert all(b[1] >= a[1] + a[3] or a[1] >= b[1] + b[3] or b[0] >= a[0] + a[2] or a[0] >= b[0] + b[2]
               for n, a in enumerate(boxes) for b in boxes[n + 1:]) and all(box[1] + box[3] <= VIEWPORT[1] - 30 for box in boxes)
    screen.tap('place')
    screen.wait(lambda: not screen.menu.open)
  assert screen.owner.read_routing()['destination']['name'] == 'Coffee House'
  screen.tap('open')
  screen.tap('tab', 'typing')
  now[0] += 61
  screen.frame()
  assert not screen.menu.open, 'a forgotten keyboard goes away'


@pytest.mark.parametrize('search_first', [False, True])
def test_the_rows_on_screen_stay_valid_through_the_next_mapbox_lookup(screen, search_first):
  saved = json.loads(screen.owner.path.read_text())
  screen.owner.path.write_text(json.dumps({**saved, 'routeProvider': 'mapbox'}))
  slow = [False]
  def reply(_session, url, params, *_, **__):
    if '/retrieve/' in url:
      return {'features': [{'type': 'Feature', 'geometry': {'type': 'Point', 'coordinates': [-115.5, 36.5]},
                            'properties': {'mapbox_id': 'one', 'name': 'Coffee House', 'full_address': '1 Main St'}}]}
    if slow[0]:
      time.sleep(0.3)
    return {'suggestions': [{'mapbox_id': 'two' if slow[0] else 'one', 'name': 'Coffee House', 'full_address': '1 Main St', 'feature_type': 'poi'}]}
  with patch('openpilot.starpilot.navigation.owner.response_json', side_effect=reply):
    places = screen.menu.places
    screen.tap('open')
    screen.tap('tab', 'typing')
    screen.menu.text = 'coffee'
    places.search('coffee') if search_first else places._start('suggest', 'coffee')
    screen.wait(lambda: places.results)
    slow[0] = True
    places._start('suggest', 'coffee h') if search_first else places.search('coffee')
    time.sleep(0.1)
    screen.frame()
    screen.tap('place')
    screen.wait(lambda: not screen.menu.open or places.message)
  assert places.message == '' and screen.owner.read_routing()['destination']['name'] == 'Coffee House'


@pytest.mark.parametrize('viewport', [(1920, 1080), (1860, 1116), (2880, 1080)])
def test_a_tap_aimed_at_the_picture_before_an_alert_does_nothing(screen, viewport):
  now = [100.]
  menu = screen.menu
  menu.places.clock, menu.width, menu.height = lambda: now[0], *viewport
  layout = default_layout_for_viewport(viewport)
  def frame(alert=None):
    menu.update(screen.owner.read_routing(), False, alert)
    menu.draw(layout)
  menu.show()
  menu._go('typing')
  frame()
  now[0] += 1
  frame()
  x, y, *_ = next(region for region in menu._regions if region[4] == ('key', 'delete'))
  frame(OnroadAlert(AlertSize.SMALL, 'Steer Assist Unavailable'))
  for kind in ('down', 'up'):
    assert menu.touch(kind, x + 40, y + 30), 'Exit stands under Delete and must not get this'
  now[0] += 1
  assert not menu.touch('down', x + 40, y + 30), 'the exit symbol works again once it was seen'


def test_a_place_that_took_the_row_under_the_finger_is_not_chosen(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  a, b, c = ({'id': name, 'name': name, 'latitude': 36.5, 'longitude': -115.5} for name in 'ABC')
  screen.menu.places.results = [a, b]
  screen.frame()
  screen.menu._past.clear()
  x, y, *_ = next(region for region in screen.menu._regions if region[4] == ('place', 'A'))
  screen.menu.places.results = [c, a]
  screen.frame()
  screen.menu.touch('down', x + 40, y + 30)
  screen.menu.touch('up', x + 40, y + 30)
  assert not screen.menu.places.busy
  key = next(region for region in screen.menu._regions if region[4] == ('key', 'q'))
  screen.menu.touch('down', key[0] + 20, key[1] + 20)
  screen.menu.touch('up', key[0] + 20, key[1] + 20)
  assert screen.menu.text == 'q', 'keys that did not move keep working'


def test_quick_taps_keep_the_moving_keyboard_open(screen):
  now = [100.]
  screen.menu.places.clock = lambda: now[0]
  screen.standing = False
  screen.tap('open')
  screen.tap('tab', 'typing')
  for _ in range(100):
    now[0] += 1
    screen.tap('key', 'clear')
    assert screen.menu.open


def test_the_blind_spot_camera_and_radar_alerts_are_not_covered_while_moving(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  screen.tap('key', 'q')
  screen.warning = True
  assert screen.frame(), 'standing still the menu stays'
  screen.standing = False
  assert not screen.frame() and screen.menu.open
  screen.warning = False
  assert screen.frame() and screen.menu.text == 'q'


def test_a_critical_alert_at_a_stop_hides_the_keyboard_and_keeps_the_text(screen):
  screen.tap('open')
  screen.tap('tab', 'typing')
  screen.tap('key', 'q')
  screen.alert = OnroadAlert(AlertSize.SMALL, 'Brake!', critical=True)
  assert not screen.frame() and not screen.menu._regions
  screen.alert = None
  assert screen.frame() and screen.menu.text == 'q'


def test_a_lost_finger_up_does_not_keep_the_menu_open(screen):
  now = [100.]
  screen.menu.places.clock = lambda: now[0]
  screen.standing = False
  screen.tap('open')
  x, y, *_ = next(region for region in screen.menu._regions if region[4][0] == 'tab')
  screen.menu.touch('down', x + 20, y + 20)
  now[0] += 100
  screen.frame()
  assert not screen.menu.open
