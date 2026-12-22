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

LOG_ROOT = '/data/media/0/realdata'
OUT_ROOT = '/data/intersections'
SEGMENT = re.compile(r'^(?P<route>[0-9a-f]{8}--[0-9a-f]{10})--(?P<seg>\d+)$')
VERSION = 1


def routes(log_root):
  found = {}
  for name in os.listdir(log_root):
    m = SEGMENT.match(name)
    if m:
      found.setdefault(m['route'], []).append((int(m['seg']), os.path.join(log_root, name)))
  return {route: [path for _, path in sorted(segments)] for route, segments in sorted(found.items())}


def read_route(segments, reader):
  """(samples, gps fixes, unix start) from the route's qlogs. reader(path) yields messages."""
  samples, fixes = [], []
  state = {'lat_active': False, 'long_active': False, 'lead': None, 'sign': 0.0, 'sign_h': 0, 'sign_t': 0.0}
  t0 = unix = None
  for segment in segments:
    path = os.path.join(segment, 'qlog.zst')
    if not os.path.exists(path):
      continue
    for m in reader(path):
      which = m.which()
      t = m.logMonoTime * 1e-9
      t0 = t if t0 is None else t0
      t -= t0
      if which == 'carState':
        c = m.carState
        fresh = t - state['sign_t'] <= 1.0
        samples.append({'t': t, 'v': float(c.vEgo), 'steer': float(c.steeringAngleDeg), 'lblink': bool(c.leftBlinker),
                        'rblink': bool(c.rightBlinker), 'brake': bool(c.brakePressed), 'gas': bool(c.gasPressed),
                        'steer_pressed': bool(c.steeringPressed), 'lat_active': state['lat_active'],
                        'long_active': state['long_active'], 'lead': state['lead'],
                        'sign': state['sign'] if fresh else 0.0, 'sign_h': state['sign_h'] if fresh else 0})
      elif which == 'carControl':
        state['lat_active'], state['long_active'] = bool(m.carControl.latActive), bool(m.carControl.longActive)
      elif which == 'radarState':
        lead = m.radarState.leadOne
        state['lead'] = float(lead.dRel) if lead.present else None
      elif which == 'slcVisionObservation':
        found = list(m.slcVisionObservation.vision.stopSigns.detections)
        best = max(found, key=lambda d: d.confidence, default=None)
        state['sign'] = 0.0 if best is None else float(best.confidence)
        state['sign_h'] = 0 if best is None else int(best.y2Pixels - best.y1Pixels)
        state['sign_t'] = t
      elif which == 'gpsLocationExternal':
        g = m.gpsLocationExternal
        if g.hasFix:
          fixes.append((t, float(g.latitude), float(g.longitude), float(g.bearingDeg), float(g.horizontalAccuracy)))
          unix = unix if unix is not None else g.unixTimestampMillis / 1000.0 - t
  return samples, fixes, unix


def harvest(log_root=LOG_ROOT, out_root=OUT_ROOT, reader=None):
  """Process every finished route that has no output file yet. Returns the number written."""
  from openpilot.starpilot.intersections.events import TRACE_COLUMNS, analyse
  if reader is None:
    from openpilot.tools.lib.logreader import LogReader as reader
  os.makedirs(out_root, exist_ok=True)
  written = 0
  for route, segments in routes(log_root).items():
    out = os.path.join(out_root, route + '.json.gz')
    if os.path.exists(out) or any(glob.glob(os.path.join(s, '*.lock')) for s in segments):
      continue  # done already, or still being recorded
    try:
      samples, fixes, unix = read_route(segments, reader)
      record = {'version': VERSION, 'route': route, 'start_unix': unix, 'trace_columns': TRACE_COLUMNS}
      record.update(analyse(samples, fixes))
    except Exception as e:  # a damaged log must not stop the other routes; it is recorded so it is not retried forever
      record = {'version': VERSION, 'route': route, 'error': repr(e)[:300], 'events': [], 'track': []}
    with gzip.open(out + '.tmp', 'wt') as fh:
      json.dump(record, fh, separators=(',', ':'))
    os.replace(out + '.tmp', out)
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
