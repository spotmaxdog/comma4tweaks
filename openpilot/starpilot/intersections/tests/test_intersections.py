"""Intersection logging: what counts as a stop or a turn, and that one bad or unfinished route does not spoil the pass."""
import gzip
import json
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.intersections import harvest
from openpilot.starpilot.intersections.events import analyse

LAT, LON = 38.0, -84.4
M_LAT = 1 / 111320.0
M_LON = 1 / (111320.0 * math.cos(math.radians(LAT)))


def drive(legs, lead=None, sign=0.0):
  """legs: (seconds, speed at end, heading at end, wheel deg). 10 Hz samples and 0.7 Hz fixes on a matching path."""
  samples, fixes = [], []
  t, v, h, x, y, next_fix = 0.0, legs[0][1], legs[0][2], 0.0, 0.0, 0.0
  for seconds, v1, h1, steer in legs:
    n = int(seconds * 10)
    v0, h0 = v, h
    for i in range(n):
      v, h = v0 + (v1 - v0) * (i + 1) / n, h0 + (h1 - h0) * (i + 1) / n
      x, y, t = x + v * 0.1 * math.sin(math.radians(h)), y + v * 0.1 * math.cos(math.radians(h)), t + 0.1
      samples.append({'t': t, 'v': v, 'steer': steer, 'lblink': False, 'rblink': steer < 0, 'brake': v1 < v0, 'gas': False,
                      'steer_pressed': False, 'lat_active': False, 'long_active': False, 'lead': lead, 'sign': sign, 'sign_h': 0})
      if t >= next_fix:
        fixes.append((t, LAT + y * M_LAT, LON + x * M_LON, h % 360, 1.5))
        next_fix = t + 1.5
  return samples, fixes


STOP = [(20, 15, 90, 0), (10, 0, 90, 0), (4, 0, 90, 0), (10, 15, 90, 0), (10, 15, 90, 0)]
RIGHT_TURN = [(20, 15, 0, 0), (8, 5, 0, 0), (6, 5, 90, -220), (8, 15, 90, 0), (10, 15, 90, 0)]


def kinds(record):
  return [e['kind'] for e in record['events']]


def test_a_stop_is_recorded_where_it_happened():
  record = analyse(*drive(STOP, sign=0.6))
  assert kinds(record) == ['slow']
  e = record['events'][0]
  assert e['min_v'] < 0.3 and 3.5 <= e['stopped_s'] <= 5.0 and e['lead_m'] is None and e['sign_conf'] == 0.6
  # 20 s to 15 m/s then 10 s down to zero: 300 + 75 m east of the start
  assert (e['lon'] - LON) / M_LON == pytest.approx(375, abs=12) and e['heading_in'] == pytest.approx(90, abs=2)
  assert e['trace'][0][0] <= -140 and e['trace'][-1][0] >= 50 and e['driver_brake_at_m'] == pytest.approx(75, abs=8)


def test_the_lead_distance_is_kept_so_a_queue_stop_can_be_told_apart():
  assert analyse(*drive(STOP, lead=6.0))['events'][0]['lead_m'] == 6.0


def test_creeping_in_a_queue_is_one_event_not_many():
  legs = [(20, 15, 0, 0), (10, 0, 0, 0), (3, 2, 0, 0), (3, 0, 0, 0), (3, 2, 0, 0), (3, 0, 0, 0)]
  assert kinds(analyse(*drive(legs))) == ['slow']


def test_never_having_been_at_road_speed_records_nothing():
  assert analyse(*drive([(5, 3, 0, 0), (5, 0, 0, 0), (5, 3, 0, 0)]))['events'] == []


def test_a_right_turn_records_direction_speed_and_steering():
  record = analyse(*drive(RIGHT_TURN))
  assert kinds(record) == ['turn']
  e = record['events'][0]
  assert 75 <= e['turn_deg'] <= 100 and e['peak_steer'] == -220 and e['rblink'] and e['driver_steered']
  assert any(row[4] == -220 for row in e['trace'])


def test_a_road_curve_without_wheel_angle_is_not_a_turn():
  legs = [(20, 10, 0, 0), (10, 10, 90, -20), (20, 10, 90, 0)]
  assert analyse(*drive(legs))['events'] == []


def test_a_turn_steered_by_openpilot_is_not_evidence_of_how_to_steer():
  samples, fixes = drive(RIGHT_TURN)
  for s in samples:
    s['lat_active'] = True
  assert analyse(samples, fixes)['events'][0]['driver_steered'] is False


def test_the_track_records_passes_that_did_not_stop():
  record = analyse(*drive([(40, 15, 90, 0)]))
  assert record['events'] == [] and len(record['track']) >= 30


def test_bad_gps_leaves_positions_empty():
  samples, fixes = drive(STOP)
  record = analyse(samples, [(t, a, b, h, 80.0) for t, a, b, h, _ in fixes])
  assert record['track'] == [] and record['events'][0]['lat'] is None


class Msg:
  def __init__(self, which, t, body):
    self._which, self.logMonoTime = which, int(t * 1e9)
    setattr(self, which, body)

  def which(self):
    return self._which


def reader(path):
  samples, fixes = drive(STOP)
  if 'ffffffff' in path:
    raise ValueError('damaged')
  for s in samples:
    yield Msg('carState', s['t'], NS(vEgo=s['v'], steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=False,
                                     brakePressed=s['brake'], gasPressed=False, steeringPressed=False))
  for t, lat, lon, h, acc in fixes:
    yield Msg('gpsLocationExternal', t, NS(hasFix=True, latitude=lat, longitude=lon, bearingDeg=h, horizontalAccuracy=acc,
                                           unixTimestampMillis=1_700_000_000_000))


def make(root, name, lock=False):
  (root / name).mkdir(parents=True)
  (root / name / 'qlog.zst').write_bytes(b'x')
  if lock:
    (root / name / 'rlog.lock').write_bytes(b'')


def test_one_pass_writes_each_finished_route_once(tmp_path):
  logs, out = tmp_path / 'logs', tmp_path / 'out'
  make(logs, '00000001--aaaaaaaaaa--0')
  make(logs, '00000002--bbbbbbbbbb--0', lock=True)   # still recording
  make(logs, '00000003--ffffffffff--0')              # damaged
  (logs / 'boot').mkdir()
  assert harvest.harvest(str(logs), str(out), reader) == 2
  good = json.load(gzip.open(out / '00000001--aaaaaaaaaa.json.gz', 'rt'))
  assert good['events'][0]['kind'] == 'slow' and good['start_unix'] > 1.6e9
  assert 'damaged' in json.load(gzip.open(out / '00000003--ffffffffff.json.gz', 'rt'))['error']
  assert not (out / '00000002--bbbbbbbbbb.json.gz').exists()
  assert harvest.harvest(str(logs), str(out), reader) == 0
