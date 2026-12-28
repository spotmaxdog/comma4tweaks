"""The head-up display says what openpilot is doing and how far the car ahead is."""
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.system.starport import hud_status as hs
from openpilot.starpilot.system.starport import nav_status as ns
from openpilot.starpilot.system.starport import fuel
from openpilot.starpilot.system.starport.tests.test_nav_status import Feed, Session, start, tick
from openpilot.starpilot.system.starport.wire import parse_fields

BASE = dict(speed=30.0, standstill=False, lead=None, enabled=True, long_active=True, lat_active=True, a_target=0.0,
            should_stop=False, source='cruise', force_stop=False)
NB = '\u00a0'


def hud(head='', mpg='', rpm='', lock=NB):
  """The fixed places on the car's 13 characters: the state, the mpg, the engine speed and the gear sign, the numbers right-justified."""
  return NB.join((head.ljust(4, NB), mpg.rjust(2, NB), rpm.rjust(4, NB) + lock))


def run(status, start_s, seconds, **changes):
  out = None
  for i in range(int(seconds / .25) + 1):
    out = status.update(start_s + i * .25, **{**BASE, **changes})
  return out


@pytest.mark.parametrize('changes,text,distance', [
  ({}, hud(), 0.0),
  ({'lead': 45.0}, hud('1.5s'), 45.0),
  ({'lead': 120.0}, hud(), 120.0),
  ({'lead': 24.0}, hud('0.8s'), 24.0),
  ({'lead': 15.0}, hud('0.5s'), 15.0),
  ({'lead': 6.0, 'speed': 4.0}, hud('1.5s'), 6.0),
  ({'lead': 2.0, 'speed': 0.8}, hud(), 2.0),
  ({'lead': 45.0, 'a_target': -1.0, 'source': 'lead0'}, hs.SLOW_LEAD, 45.0),
  ({'a_target': -1.0, 'source': 'e2e'}, hs.SLOWING, 0.0),
  ({'a_target': -1.0, 'source': 'e2e', 'should_stop': True}, hs.STOPPING, 0.0),
  ({'a_target': -1.0, 'source': 'e2e', 'model_end': 0.2}, hs.STOPPING, 0.0),
  ({'a_target': -1.0, 'source': 'e2e', 'model_end': 8.0}, hs.SLOWING, 0.0),
  ({'a_target': 0.0, 'source': 'e2e', 'model_end': 0.2}, hud(), 0.0),
  ({'a_target': -1.0, 'force_stop': True}, hs.STOPPING, 0.0),
  ({'standstill': True, 'speed': 0.0, 'should_stop': True, 'lead': 5.0}, hud(hs.STOPPED), 5.0),
  ({'enabled': False, 'long_active': False, 'lat_active': False, 'lead': 45.0}, hud(hs.OFF), 45.0),
  ({'long_active': False}, hud(hs.STEERING_ONLY), 0.0),
  ({'long_active': False, 'gas': True}, hs.GAS, 0.0),
  ({'long_active': False, 'lat_active': False}, hs.PAUSED, 0.0),
  ({'a_target': -1.0, 'source': 'e2e', 'model_end': 0.2, 'model_stop': 70.0}, hs.STOPPING, 70.0),
  ({'a_target': -1.0, 'source': 'e2e', 'model_end': 0.2, 'model_stop': 70.0, 'lead': 45.0}, hs.STOPPING, 45.0),
])
def test_text_and_distance(changes, text, distance):
  out = run(hs.DriveStatus(), 100.0, 3.0, **changes)
  assert (out['road'], out['distance'], out['state']) == (text, distance, 'guiding')
  assert len(out['road']) <= hs.WIDTH  # one line on the car's display
  assert ns.maneuver_event(out['type'], out['modifier']) == (ns.EVENT_STRAIGHT, ns.SIDE_UNSPECIFIED)


def test_a_lead_that_blinks_does_not_blink_the_display_and_a_gone_one_goes():
  status = hs.DriveStatus()
  run(status, 100.0, 3.0, lead=45.0)
  out = status.update(103.25, **BASE)
  assert (out['road'], out['distance']) == (hud('1.5s'), 45.0)
  out = run(status, 103.5, 2.0)
  assert (out['road'], out['distance']) == (hud(), 0.0)


def test_openpilot_letting_go_shows_at_once():
  status = hs.DriveStatus()
  run(status, 100.0, 3.0, lead=45.0)
  assert status.update(103.25, **{**BASE, 'enabled': False, 'long_active': False, 'lat_active': False})['road'] == hud(hs.OFF)


@pytest.mark.parametrize('meters,metric,expected', [
  (36.6, False, (120000, ns.UNIT_FEET)), (45.1, False, (150000, ns.UNIT_FEET)), (43.0, True, (45000, ns.UNIT_METERS)),
  (None, False, (0, ns.UNIT_FEET)), (1.4, False, (10000, ns.UNIT_FEET)), (1.4, True, (5000, ns.UNIT_METERS)),
])
def test_lead_distance_steps(meters, metric, expected):
  assert hs.lead_display(meters, metric) == expected


class Bus(dict):
  def __init__(self, now_ns):
    super().__init__(carState=NS(vEgo=30.0, vEgoCluster=29.3, standstill=False, gasPressed=False, gearShifter='drive'), carControl=NS(longActive=True, latActive=True),
                     selfdriveState=NS(enabled=True), radarState=NS(leadOne=NS(present=True, dRel=45.0)),
                     longitudinalPlan=NS(aTarget=0.0, shouldStop=False, longitudinalPlanSource='lead0'),
                     starpilotLongitudinalPlan=NS(forceStopBraking=False, forceStopHolding=False),
                     modelV2=NS(velocity=NS(x=[30.0, 30.0]), position=NS(x=[0.0, 300.0])))
    self.seen, self.logMonoTime = dict.fromkeys(self, True), dict.fromkeys(self, now_ns)
  def update(self, _): pass


def test_reader_uses_fresh_messages_only(monkeypatch):
  now = [10_000_000_000]
  monkeypatch.setattr(hs.time, 'monotonic_ns', lambda: now[0])
  bus = Bus(now[0])
  read = hs.DriveReader(bus, NS(get_bool=lambda _: False))
  read.fuel = lambda _: None
  snap = read()
  assert (snap['road'], snap['display']) == (hud('1.5s'), (150000, ns.UNIT_FEET))
  bus.logMonoTime['longitudinalPlan'] = 1  # the plan is gone: nothing about slowing, the rest stays
  bus['longitudinalPlan'].aTarget = -3.0
  assert read()['road'] == hud('1.5s')
  bus['carControl'].longActive = False  # steering only: the engine speed fits after LKAS
  bus['carState'].deprecated = NS(engineRpm=2384.0)
  assert read()['road'] == hud('LKAS', '', '2380')
  bus['carControl'].longActive = True
  del bus['carState'].deprecated
  for name in ('carState', 'carControl', 'selfdriveState', 'radarState'):
    bus.logMonoTime[name] = now[0] - 1_100_000_000
    assert read() is None
    bus.logMonoTime[name] = now[0]


def test_it_reaches_the_car_in_the_turn_messages():
  session, feed, now = Session(), Feed(), [100.0]
  stream = ns.NavStatus.create(session, lambda *a, **k: None, feed=feed, clock=lambda: now[0])
  start(stream, session, now)
  snap = run(hs.DriveStatus(), 100.0, 1.0, lead=36.6)
  feed.value = {**snap, 'metric': False, 'display': hs.lead_display(36.6, False)}
  tick(stream, now)
  sent = {kind: parse_fields(body) for _, kind, body in session.sent}
  assert sent[ns.NAV_TURN] == {1: [hud('1.2s').encode()], 2: [ns.SIDE_UNSPECIFIED], 3: [ns.EVENT_STRAIGHT]}
  assert (sent[ns.NAV_DISTANCE][3], sent[ns.NAV_DISTANCE][4]) == ([120000], [ns.UNIT_FEET])


def test_the_car_gets_driving_information_not_the_route(monkeypatch):
  made = []
  monkeypatch.setattr(ns, 'NavFeed', lambda read=None: made.append(read) or Feed())
  ns.NavStatus.create(Session(), lambda *a, **k: None)
  assert isinstance(made[0], hs.DriveReader)


def test_symbols_run_once_in_park_only(tmp_path):
  from openpilot.starpilot.system.starport import hud_symbols as sy
  flag = tmp_path / 'flag'
  test = sy.SymbolTest(str(flag))
  assert test.update(0.0, True) is None  # off without the file
  flag.touch()
  assert test.update(1.0, False) is None
  assert test.update(2.0, True)['road'] == sy.SYMBOLS[0][0]
  assert test.update(6.0, True)['road'] == sy.SYMBOLS[1][0]
  assert test.update(6.5, False) is None  # out of park: over at once
  shown = [test.update(10.0 + i * .25, True) for i in range(int(len(sy.SYMBOLS) * sy.EACH_S * 4))]
  roads = [x['road'] for x in shown]
  assert [name for name, *_ in sy.SYMBOLS] == [road for i, road in enumerate(roads) if not i or road != roads[i - 1]]
  assert {x['symbol'] for x in shown} == {(event, side) for _, event, side in sy.SYMBOLS}
  assert all(len(x['road']) <= 15 for x in shown) and flag.exists()
  assert test.update(10.0 + len(sy.SYMBOLS) * sy.EACH_S, True) is None
  assert not flag.exists()
  flag.touch()
  assert test.update(500.0, True) is None  # once


def test_a_symbol_reaches_the_car_and_driving_never_shows_one(tmp_path, monkeypatch):
  from openpilot.starpilot.system.starport import hud_symbols as sy
  flag, now = tmp_path / 'flag', [10_000_000_000]
  flag.touch()
  monkeypatch.setattr(hs.time, 'monotonic_ns', lambda: now[0])
  bus = Bus(now[0])
  read = hs.DriveReader(bus, NS(get_bool=lambda _: False))
  read.fuel = lambda _: None
  read.symbols = sy.SymbolTest(str(flag))
  assert 'symbol' not in read()
  bus['carState'].gearShifter = 'park'
  assert 'symbol' not in read()  # still rolling
  bus['carState'].vEgo = 0.0
  snap = read()
  assert snap['symbol'] == (ns.EVENT_STRAIGHT, ns.SIDE_UNSPECIFIED)
  session, feed, clock = Session(), Feed(), [100.0]
  stream = ns.NavStatus.create(session, lambda *a, **k: None, feed=feed, clock=lambda: clock[0])
  start(stream, session, clock)
  feed.value = {**snap, 'symbol': (ns.EVENT_MERGE, ns.SIDE_LEFT)}
  tick(stream, clock)
  turn = parse_fields(next(body for _, kind, body in session.sent if kind == ns.NAV_TURN))
  assert (turn[2], turn[3]) == ([ns.SIDE_LEFT], [ns.EVENT_MERGE])


def test_the_seconds_change_at_most_once_a_second_and_do_not_flicker():
  status, seen = hs.DriveStatus(), []
  run(status, 100.0, 3.0, lead=36.0)
  for i in range(40):  # 1.17 to 1.23 s
    seen.append(status.update(103.25 + i * .25, **{**BASE, 'lead': 36.0 + (-1) ** i})['road'])
  assert set(seen) == {hud('1.2s')}
  seen = [status.update(120.0 + i * .25, **{**BASE, 'lead': 36.0 + i})['road'] for i in range(40)]
  changes = [i for i in range(1, 40) if seen[i] != seen[i - 1]]
  assert len(changes) >= 5 and min(b - a for a, b in zip(changes, changes[1:])) >= 4


@pytest.mark.parametrize('changes,text', [
  ({'lead': 36.0}, hud('1.2s', '42')), ({}, hud('', '42')), ({'lead': 15.0}, hud('0.5s', '42')),
  ({'a_target': -1.0, 'source': 'e2e'}, hs.SLOWING), ({'enabled': False, 'long_active': False, 'lat_active': False}, hud('Off', '42')),
  ({'long_active': False}, hud('LKAS', '42')), ({'long_active': False, 'gas': True}, hs.GAS), ({'long_active': False, 'lat_active': False}, hs.PAUSED),
])
def test_economy_goes_after_the_car_ahead_and_fits(changes, text):
  out = run(hs.DriveStatus(), 100.0, 3.0, economy='42', **changes)['road']
  assert out == text and len(out) <= hs.WIDTH


@pytest.mark.parametrize('changes,rpm,text', [
  ({'lead': 36.0}, 2384.0, hud('1.2s', '42', '2380', '*')), ({'long_active': False}, 2384.0, hud('LKAS', '42', '2380', '*')),
  ({'enabled': False, 'long_active': False, 'lat_active': False}, 2384.0, hud('Off', '42', '2380', '*')),
  ({'long_active': False}, 750.0, hud('LKAS', '42', '750', '*')), ({'long_active': False}, 0.0, hud('LKAS', '42', '0', '*')),
  ({'long_active': False}, None, hud('LKAS', '42')), ({'long_active': False}, float('nan'), hud('LKAS', '42')),
  ({}, 2384.0, hud('', '42', '2380')), ({'lead': 15.0}, 2384.0, hud('0.5s', '42', '2380', '*')),
  ({'standstill': True, 'speed': 0.0, 'should_stop': True, 'lead': 5.0}, 750.0, hud('Stop', '42', '750', '*')),
  ({'long_active': False, 'gas': True}, 2384.0, hs.GAS), ({'long_active': False, 'lat_active': False}, 2384.0, hs.PAUSED),
  ({'long_active': False}, 12000.0, hud('LKAS', '42', '9990', '*')),
])
def test_engine_rpm_where_it_fits(changes, rpm, text):
  out = run(hs.DriveStatus(), 100.0, 3.0, economy='42', rpm=rpm, locked=text.endswith('*'), **changes)['road']
  assert out == text and len(out) <= hs.WIDTH
  out = run(hs.DriveStatus(), 100.0, 3.0, economy='', rpm=rpm, locked=True, **changes)['road']
  assert len(out) <= hs.WIDTH and ('2380' in out) == ('2380' in text)
  assert out.endswith('*') == (text not in (hs.GAS, hs.PAUSED))


def drive(economy, start_s, seconds, per_s, speed=30.0, raw=0):
  for i in range(int(seconds) + 1):
    economy.add(start_s + i, (raw + round(i * per_s)) % 65536, speed)
  return economy.text(start_s + int(seconds), speed)


def test_economy_is_the_newest_reading_not_an_average():
  assert drive(fuel.FuelEconomy(), 100.0, 8, 0) == '⚡'
  assert drive(fuel.FuelEconomy(), 100.0, 8, 17) == '42'  # 30 m/s, 1.7 mL/s
  assert drive(fuel.FuelEconomy(), 100.0, 8, 17, raw=65500) == '42'  # the counter goes over
  assert drive(fuel.FuelEconomy(), 100.0, 8, 1) == '99'
  assert drive(fuel.FuelEconomy(), 100.0, 8, 17, speed=1.0) == ''
  assert drive(fuel.FuelEconomy(), 100.0, 8, 17, speed=float('nan')) == ''
  economy = fuel.FuelEconomy()
  assert economy.text(100.0, 30.0) == ''
  economy.add(100.0, 0, 30.0)  # one reading is not enough for a rate
  assert economy.text(100.0, 30.0) == ''
  economy.add(101.0, 17, 30.0)
  assert economy.text(101.0, 30.0) == '42'
  assert economy.text(103.0, 30.0) == '42'  # held between readings
  assert economy.text(103.6, 30.0) == ''    # too old
  economy.add(102.0, 51, 30.0)              # twice the fuel in a second: half the mpg
  assert economy.text(102.0, 30.0) == '21'
  economy.add(102.5, 51, 30.0)              # no fuel in the interval: the engine is off
  assert economy.text(102.5, 30.0) == '⚡'
  economy.add(103.5, 68, 30.0)              # and on again
  assert economy.text(103.5, 30.0) == '42'


def test_economy_starts_anew_after_a_gap_or_a_jump():
  economy = fuel.FuelEconomy()
  drive(economy, 100.0, 8, 17)
  assert economy.text(109.0, 30.0) == '42'
  assert economy.text(111.0, 30.0) == ''
  economy.add(120.0, 500, 30.0)  # the first reading after the gap: no rate yet
  assert economy.text(120.0, 30.0) == ''
  economy.add(121.0, 517, 30.0)
  assert economy.text(121.0, 30.0) == '42'
  economy.add(122.0, 30000, 30.0)  # impossible jump: nothing until a sane interval
  assert economy.text(122.0, 30.0) == ''
  economy.add(123.0, 30017, 30.0)
  assert economy.text(123.0, 30.0) == '42'


def test_the_counter_is_looked_for_once_a_second():
  asked = []
  frames = [NS(address=804, src=129, dat=bytes(8)), NS(address=804, src=1, dat=bytes.fromhex('8a35212600004033'))]
  reader = fuel.FuelReader(lambda: asked.append(1) or [NS(logMonoTime=5_000_000_000, can=frames), NS(logMonoTime=5_010_000_000, can=[])])
  assert reader(100.0) == (5.0, 0x2126)
  assert [reader(100.0 + i * .25) for i in range(1, 4)] == [None] * 3 and len(asked) == 1
  assert reader(101.0) is not None


def test_a_failing_can_socket_leaves_the_rest_of_the_line(monkeypatch):
  monkeypatch.setattr(hs.time, 'monotonic_ns', lambda: 10_000_000_000)
  read = hs.DriveReader(Bus(10_000_000_000), NS(get_bool=lambda _: False))
  read.fuel = lambda _: 1 / 0
  assert read()['road'] == hud('1.5s')


def test_the_locked_gear_is_the_last_character():
  status = hs.DriveStatus()
  out = run(status, 100.0, 3.0, lead=36.0, economy='42', locked=True)['road']
  assert out == hud('1.2s', '42', lock='*')
  assert run(hs.DriveStatus(), 100.0, 3.0, economy='42', locked=True)['road'] == hud('', '42', lock='*')
  assert run(hs.DriveStatus(), 100.0, 3.0, locked=True)['road'] == hud(lock='*')
  assert run(hs.DriveStatus(), 100.0, 3.0, economy='42', locked=True, long_active=False)['road'] == hud('LKAS', '42', lock='*')
  assert run(hs.DriveStatus(), 100.0, 3.0, economy='42', locked=True, enabled=False, long_active=False, lat_active=False)['road'] == hud('Off', '42', lock='*')
  assert run(hs.DriveStatus(), 100.0, 3.0, economy='⚡', locked=False, long_active=False)['road'] == hud('LKAS', '⚡')
  assert run(hs.DriveStatus(), 100.0, 3.0, locked=True, a_target=-1.0, source='e2e')['road'] == hs.SLOWING
  one = {**BASE, 'lead': 36.0, 'economy': '42'}
  assert status.update(103.25, **one)['road'].endswith('*')  # one odd sample changes nothing
  assert status.update(103.5, **one, locked=True)['road'].endswith('*')
  assert run(status, 103.75, 0.5, lead=36.0, economy='42')['road'] == hud('1.2s', '42')  # same length, so the mpg stays put


def test_the_mpg_rpm_and_gear_keep_their_places():
  lines = [run(hs.DriveStatus(), 100.0, 3.0, economy='42', rpm=2384.0, locked=True, **changes)['road']
           for changes in ({'lead': 36.0}, {'lead': 15.0}, {}, {'long_active': False},
                           {'enabled': False, 'long_active': False, 'lat_active': False},
                           {'standstill': True, 'speed': 0.0, 'should_stop': True, 'lead': 5.0})]
  assert all(len(line) == hs.WIDTH for line in lines), lines
  assert [line[5:7] for line in lines] == ['42'] * len(lines)    # mpg right-justified in its two places
  assert [line[8:12] for line in lines] == ['2380'] * len(lines)  # engine speed right-justified in its four
  assert [line[12] for line in lines] == ['*'] * len(lines)       # the gear sign last
  short = run(hs.DriveStatus(), 100.0, 3.0, economy='5', rpm=750.0, locked=True, long_active=False)['road']
  assert (short[5:7], short[8:12], short[12]) == (NB + '5', NB + '750', '*')
  assert run(hs.DriveStatus(), 100.0, 3.0, economy='⚡', rpm=0.0, long_active=False)['road'][5:13] == NB + '⚡' + NB + NB * 3 + '0' + NB
  assert all(' ' not in run(hs.DriveStatus(), 100.0, 3.0, economy='42', rpm=2384.0, locked=True, **c)['road']
             for c in ({'lead': 36.0}, {}, {'long_active': False}, {'standstill': True, 'speed': 0.0, 'should_stop': True, 'lead': 5.0}))


@pytest.mark.parametrize('rpm,speed,locked', [(2384.0, 30.0, True), (0.0, 30.0, False), (3300.0, 30.0, False), (1500.0, 30.0, False),
                                              (320.0, 4.0, False), (float('nan'), 30.0, False)])
def test_direct_drive_from_engine_and_road_speed(rpm, speed, locked):
  assert hs.direct_drive(NS(vEgo=speed, deprecated=NS(engineRpm=rpm))) is locked
  assert hs.direct_drive(NS(vEgo=speed)) is False


def test_every_text_fits_the_windshield_display():
  texts = [hs.OFF, hs.GAS, hs.STEERING_ONLY, hs.PAUSED, hs.STOPPED, hs.STOPPING, hs.SLOW_LEAD, hs.SLOWING, '0.5s']
  texts += [run(hs.DriveStatus(), 100.0, 3.0, locked=True, economy=economy, **lead)['road']
            for economy in ('', '⚡', '99') for lead in ({}, {'lead': 36.0}, {'lead': 85.0}, {'lead': 6.0, 'speed': 4.0})]
  texts += [run(hs.DriveStatus(), 100.0, 3.0, locked=True, economy=economy, rpm=9990.0, **mode)['road']
            for economy in ('', '⚡', '99') for mode in ({'lead': 36.0}, {'long_active': False},
                                                         {'enabled': False, 'long_active': False, 'lat_active': False})]
  assert all(len(text) <= hs.WIDTH for text in texts), texts
  assert all(text.endswith('*') for text in texts[10:])


def test_traffic_on_and_off_show_for_a_moment():
  note = hs.TrafficNote()
  assert note.update(0.0, False, "Car 1.2s") == "Car 1.2s"
  assert note.update(1.0, True, "Car 1.2s") == "Traffic on"
  assert note.update(1.1, True, hs.OFF) == hs.OFF
  assert note.update(1.0 + hs.READ_S, True, "Car 1.2s") == "Car 1.2s"
  off = note.update(5.0, False, "Car 1.2s")
  assert off == "Traffic off" and len(off) <= hs.WIDTH
