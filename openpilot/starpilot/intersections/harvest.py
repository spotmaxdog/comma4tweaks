"""One parked pass: read the qlogs of routes not yet processed and write one gzip JSON file per route. Then exit.

Only the standard library is imported at module level: the manager imports every process module at startup, so an import
error up here would take the manager down with it. Data stays on the device (/data/intersections), outside the repo, so
software updates do not remove it."""
import glob
import gzip
import json
import os
import re
import sys
import time

LOG_ROOT = '/data/media/0/realdata'
OUT_ROOT = '/data/intersections'
SEGMENT = re.compile(r'^(?P<route>[0-9a-f]{8}--[0-9a-f]{10})--(?P<seg>\d+)$')
VERSION = 2
SIGN_HOLD_S = 2.0       # qlog keeps about one detector message in 1.2 s
MAX_ATTEMPTS = 3
LOCK_WAIT_TRIES, LOCK_WAIT_S = 12, 5.0


def routes(log_root):
  found = {}
  for name in os.listdir(log_root):
    m = SEGMENT.match(name)
    if m:
      found.setdefault(m['route'], []).append((int(m['seg']), os.path.join(log_root, name)))
  return {route: [path for _, path in sorted(segments)] for route, segments in sorted(found.items())}


def read_segment(path, reader, t0, state, out):
  """Append one qlog's samples, fixes and detections to out. Returns the route's time origin."""
  for m in reader(path):
    which = m.which()
    t = m.logMonoTime * 1e-9
    t0 = t if t0 is None else t0
    t -= t0
    if which == 'carState':
      c = m.carState
      fresh = t - state['sign_t'] <= SIGN_HOLD_S
      out['samples'].append({'t': t, 'v': float(c.vEgo), 'steer': float(c.steeringAngleDeg), 'lblink': bool(c.leftBlinker),
                             'rblink': bool(c.rightBlinker), 'brake': bool(c.brakePressed), 'gas': bool(c.gasPressed),
                             'steer_pressed': bool(c.steeringPressed), 'reverse': str(c.gearShifter) == 'reverse',
                             'lat_active': state['lat_active'], 'long_active': state['long_active'], 'lead': state['lead'],
                             'sign': state['sign'] if fresh else 0.0})
    elif which == 'carControl':
      state['lat_active'], state['long_active'] = bool(m.carControl.latActive), bool(m.carControl.longActive)
    elif which == 'radarState':
      lead = m.radarState.leadOne
      state['lead'] = float(lead.dRel) if lead.present else None
    elif which == 'slcVisionObservation':
      signs = m.slcVisionObservation.vision.stopSigns
      status = str(signs.status)
      out['detector'][status] = out['detector'].get(status, 0) + 1  # tells "no sign" from "no detector" later
      found = list(signs.detections)
      out['detections'] += [(t, float(d.confidence), int(d.x1Pixels), int(d.y1Pixels), int(d.x2Pixels), int(d.y2Pixels))
                            for d in found]
      state['sign'], state['sign_t'] = max((float(d.confidence) for d in found), default=0.0), t
    elif which == 'gpsLocationExternal':
      g = m.gpsLocationExternal
      if g.hasFix:
        out['fixes'].append((t, float(g.latitude), float(g.longitude), float(g.bearingDeg), float(g.horizontalAccuracy)))
        out['unix'] = out['unix'] if out['unix'] is not None else g.unixTimestampMillis / 1000.0 - t
  return t0


def read_route(segments, reader):
  """All of a route's qlogs. A segment that cannot be read is listed and skipped; its gap splits the analysis."""
  out = {'samples': [], 'fixes': [], 'detections': [], 'detector': {}, 'unix': None, 'bad_segments': []}
  state = {'lat_active': False, 'long_active': False, 'lead': None, 'sign': 0.0, 'sign_t': -1e9}
  t0 = None
  for segment in segments:
    path = os.path.join(segment, 'qlog.zst')
    if not os.path.exists(path):
      continue
    try:
      t0 = read_segment(path, reader, t0, state, out)
    except Exception as e:
      out['bad_segments'].append([os.path.basename(segment), repr(e)[:200]])
  return out


def recording(segments):
  return any(glob.glob(os.path.join(s, '*.lock')) for s in segments)


def previous(out):
  """(done, failed attempts) for an existing output: an older version, or a failure with tries left, is redone."""
  try:
    with gzip.open(out, 'rt') as fh:
      old = json.load(fh)
    attempts = int(old.get('attempts', 0))
    done = old.get('version') == VERSION and ('error' not in old or attempts >= MAX_ATTEMPTS)
    return done, attempts
  except (OSError, ValueError, EOFError):
    return False, 0  # missing or damaged


def write(out, record):
  with open(out + '.tmp', 'wb') as raw:
    with gzip.GzipFile(fileobj=raw, mode='wb') as fh:
      fh.write(json.dumps(record, separators=(',', ':')).encode())
    raw.flush()
    os.fsync(raw.fileno())  # the comma can lose power right after parking
  os.replace(out + '.tmp', out)


def harvest(log_root=LOG_ROOT, out_root=OUT_ROOT, reader=None, sleep=time.sleep):
  """Process every finished route without a current output file. Returns the number written."""
  from openpilot.starpilot.intersections.events import DETECTION_COLUMNS, TRACE_COLUMNS, analyse
  if reader is None:
    from openpilot.tools.lib.logreader import LogReader as reader
  os.makedirs(out_root, exist_ok=True)
  written = 0
  found = routes(log_root)
  for route, segments in found.items():
    out = os.path.join(out_root, route + '.json.gz')
    done, attempts = previous(out)
    if done:
      continue
    # this pass starts as the car turns off, while the logger may still be closing the newest route: give it a moment
    for _ in range(LOCK_WAIT_TRIES if route == max(found) else 0):
      if not recording(segments):
        break
      sleep(LOCK_WAIT_S)
    if recording(segments):
      continue
    record = {'version': VERSION, 'route': route, 'trace_columns': TRACE_COLUMNS, 'detection_columns': DETECTION_COLUMNS}
    try:
      data = read_route(segments, reader)
      record.update(start_unix=data['unix'], detector=data['detector'], bad_segments=data['bad_segments'])
      record.update(analyse(data['samples'], data['fixes'], data['detections']))
      if data['bad_segments'] and not data['samples']:
        raise ValueError('no segment could be read: ' + data['bad_segments'][0][1])
    except Exception as e:  # one bad route must not stop the others
      record.update(error=repr(e)[:300], attempts=attempts + 1, events=[], track=[], detections=[])
    write(out, record)
    written += 1
    print(route, len(record['events']), 'events', record.get('error', ''), file=sys.stderr)
  return written


def main():
  try:
    os.nice(19)
  except OSError:
    pass
  harvest()


if __name__ == '__main__':
  main()
