"""Turn a route's samples into intersection events. Pure: standard library only, no log or message types.

A sample is a dict: t (s), v (m/s), steer (wheel deg), lblink, rblink, brake, gas, steer_pressed, lat_active, long_active,
lead (m or None), sign (stop-sign detector confidence 0..1), sign_h (box height px), lat, lon, hdg (deg, None without GPS).
Two kinds of event:
  slow - the car came down from road speed to under SLOW_V (a stop, or a rolling stop). Whether it is a sign, a light or
         traffic is NOT decided here; the lead distance, dwell and repeat visits decide that later.
  turn - the heading changed by a turn's worth over a short distance with the wheel well off centre.
Every route also keeps a 1 Hz track, so a later pass THROUGH a place without stopping can be counted against it."""
import math

SLOW_V = 2.5          # m/s: under this is a stop or rolling stop
ARM_V = 6.0           # m/s: must have been this fast since the last slow event (stop-and-go queues count once)
STOPPED_V = 0.3
BEFORE_M = 150.0
AFTER_M = 60.0
TURN_HALF_M = 25.0    # heading compared this far either side
TURN_MIN_DEG = 55.0
TURN_MIN_STEER = 60.0  # wheel degrees: a road curve or ramp changes heading without this
TURN_MAX_V = 12.0
TURN_APART_M = 60.0
TRACE_STEP_M = 0.5
MAX_FIX_GAP_S = 10.0
MAX_HACC_M = 15.0


def wrap(deg):
  return (deg + 180.0) % 360.0 - 180.0


def add_distance(samples):
  s, last = 0.0, None
  for x in samples:
    if last is not None:
      s += max(x['v'], 0.0) * min(max(x['t'] - last, 0.0), 1.0)
    x['s'], last = s, x['t']
  return samples


def add_positions(samples, fixes):
  """fixes: (t, lat, lon, heading_deg, horizontal_accuracy_m). Between two good fixes, position follows the distance driven."""
  good = [f for f in sorted(fixes) if f[4] <= MAX_HACC_M]
  i = 0
  marks = []  # (t, s) of each fix
  j = 0
  for f in good:
    while j + 1 < len(samples) and samples[j + 1]['t'] <= f[0]:
      j += 1
    marks.append(samples[j]['s'] if samples else 0.0)
  for x in samples:
    while i + 1 < len(good) and good[i + 1][0] <= x['t']:
      i += 1
    x['lat'] = x['lon'] = x['hdg'] = None
    if i + 1 >= len(good) or x['t'] < good[i][0]:
      continue
    a, b = good[i], good[i + 1]
    if b[0] - a[0] > MAX_FIX_GAP_S:
      continue
    ds = marks[i + 1] - marks[i]
    k = (x['s'] - marks[i]) / ds if ds > 0.5 else (x['t'] - a[0]) / max(b[0] - a[0], 1e-6)
    k = min(max(k, 0.0), 1.0)
    x['lat'] = a[1] + (b[1] - a[1]) * k
    x['lon'] = a[2] + (b[2] - a[2]) * k
    x['hdg'] = (a[3] + wrap(b[3] - a[3]) * k) % 360.0
  return samples


def heading_near(samples, index, offset_m):
  """Heading offset_m before (negative) or after the sample, taken only while moving (GPS bearing is noise at a crawl)."""
  target = samples[index]['s'] + offset_m
  step = -1 if offset_m < 0 else 1
  k = index
  best = None
  while 0 <= k < len(samples):
    x = samples[k]
    if x['hdg'] is not None and x['v'] > 2.0:
      best = x['hdg']
      if (x['s'] - target) * step >= 0:
        break
    k += step
  return best


def trace(samples, index):
  s0 = samples[index]['s']
  out, last = [], None
  for x in samples:
    rel = x['s'] - s0
    if rel < -BEFORE_M or rel > AFTER_M or (last is not None and x['s'] - last < TRACE_STEP_M):
      continue
    last = x['s']
    out.append([round(rel, 1), None if x['lat'] is None else round(x['lat'], 6), None if x['lon'] is None else round(x['lon'], 6),
                round(x['v'], 2), round(x['steer'], 1), int(x['brake']), int(x['gas']), int(x['lblink']), int(x['rblink']),
                int(x['lat_active']), int(x['long_active']), None if x['lead'] is None else round(x['lead'], 1)])
  return out


TRACE_COLUMNS = ['s', 'lat', 'lon', 'v', 'steer', 'brake', 'gas', 'lblink', 'rblink', 'latActive', 'longActive', 'lead']


def _common(samples, index, lo_m, hi_m):
  s0 = samples[index]['s']
  window = [x for x in samples if lo_m <= x['s'] - s0 <= hi_m]
  before = heading_near(samples, index, -TURN_HALF_M)
  after = heading_near(samples, index, TURN_HALF_M)
  signs = [x for x in window if x['sign'] > 0.0 and x['s'] <= s0]
  best = max(signs, key=lambda x: x['sign'], default=None)
  x = samples[index]
  return {
    't': round(x['t'], 1), 'lat': x['lat'], 'lon': x['lon'],
    'heading_in': before, 'heading_out': after,
    'turn_deg': None if before is None or after is None else round(wrap(after - before), 0),
    'lblink': any(y['lblink'] for y in window), 'rblink': any(y['rblink'] for y in window),
    'sign_conf': 0.0 if best is None else round(best['sign'], 2),
    'sign_first_m': None if not signs else round(s0 - signs[0]['s'], 1),
  }


def slow_events(samples):
  events, armed, i = [], False, 0
  while i < len(samples):
    x = samples[i]
    if x['v'] >= ARM_V:
      armed = True
    if not (armed and x['v'] < SLOW_V):
      i += 1
      continue
    j = i
    while j < len(samples) and samples[j]['v'] < SLOW_V:
      j += 1
    stretch = samples[i:j]
    stopped = [k for k in range(i, j) if samples[k]['v'] < STOPPED_V]
    at = stopped[0] if stopped else min(range(i, j), key=lambda k: samples[k]['v'])
    leads = [y['lead'] for y in stretch if y['lead'] is not None]
    approach = [y for y in samples if -BEFORE_M <= y['s'] - samples[at]['s'] <= 0.0]
    braking = [y for y in approach if y['brake']]
    event = _common(samples, at, -BEFORE_M, AFTER_M)
    event.update(kind='slow', min_v=round(min(y['v'] for y in stretch), 2),
                 stopped_s=round(sum(b['t'] - a['t'] for a, b in zip(stretch, stretch[1:]) if a['v'] < STOPPED_V), 1),
                 lead_m=round(min(leads), 1) if leads else None,
                 driver_brake_at_m=round(samples[at]['s'] - braking[0]['s'], 1) if braking else None,
                 long_active=sum(y['long_active'] for y in approach) > len(approach) / 2 if approach else False,
                 trace=trace(samples, at))
    events.append(event)
    armed, i = False, j
  return events


def turn_events(samples):
  found = []  # (strength, index)
  for i, x in enumerate(samples):
    if abs(x['steer']) < TURN_MIN_STEER or x['v'] > TURN_MAX_V or x['lat'] is None:
      continue
    before, after = heading_near(samples, i, -TURN_HALF_M), heading_near(samples, i, TURN_HALF_M)
    if before is None or after is None or abs(wrap(after - before)) < TURN_MIN_DEG:
      continue
    found.append((abs(x['steer']), i))
  chosen = []
  for _, i in sorted(found, reverse=True):
    if all(abs(samples[i]['s'] - samples[k]['s']) >= TURN_APART_M for k in chosen):
      chosen.append(i)
  events = []
  for i in sorted(chosen):
    near = [y for y in samples if abs(y['s'] - samples[i]['s']) <= TURN_HALF_M]
    event = _common(samples, i, -BEFORE_M, AFTER_M)
    event.update(kind='turn', peak_steer=round(samples[i]['steer'], 1), min_v=round(min(y['v'] for y in near), 2),
                 # only a turn the driver steered is evidence of how to steer it
                 driver_steered=sum((not y['lat_active']) or y['steer_pressed'] for y in near) > len(near) * 0.8,
                 trace=trace(samples, i))
    events.append(event)
  return events


def track(samples):
  out, last = [], -math.inf
  for x in samples:
    if x['t'] - last >= 1.0 and x['lat'] is not None:
      last = x['t']
      out.append([round(x['t'], 1), round(x['lat'], 6), round(x['lon'], 6), round(x['hdg'], 0), round(x['v'], 1)])
  return out


def analyse(samples, fixes):
  add_positions(add_distance(samples), fixes)
  return {'events': sorted(slow_events(samples) + turn_events(samples), key=lambda e: e['t']), 'track': track(samples)}
