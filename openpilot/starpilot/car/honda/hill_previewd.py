"""Writes the grade of the road ahead (hill_map.py) for the cruise gas to read (opendbc hill_preview.py). Runs onroad, at low priority,
only while the flag file and a map exist. Deleting the flag file turns it off from the next drive."""
import math
import os

from opendbc.car.honda.hill_preview import PATH, POINTS, encode
from openpilot.starpilot.car.honda.hill_map import HillMap, HillTracker

FLAG = "/data/honda_hill_preview"
MAP_FOLDER = "/data/hill_map"
GRAVITY = 9.81
MODEL_MAX_AGE_NS = 500_000_000


def wanted(flag: str = FLAG, folder: str = MAP_FOLDER) -> bool:
  return os.path.isfile(flag) and os.path.isdir(folder)


class Output:
  def __init__(self, path: str = PATH):
    self.fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
    self.clear()

  def write(self, stamp_ns: int, hill, known: int):
    os.pwrite(self.fd, encode(stamp_ns, hill, known), 0)

  def clear(self):
    os.ftruncate(self.fd, 0)


def step(sm, tracker: HillTracker, output: Output) -> bool:
  """One GPS fix. Whether a preview was written; otherwise the last one just gets old."""
  gps = sm["gpsLocationExternal"]
  stamp = sm.logMonoTime["gpsLocationExternal"]
  orientation = sm["carControl"].orientationNED
  pitch = float(orientation[1]) if len(orientation) == 3 else math.nan
  v = float(sm["carState"].vEgo)
  if not (gps.hasFix and sm.valid["gpsLocationExternal"] and abs(stamp - sm.logMonoTime["carControl"]) < MODEL_MAX_AGE_NS):
    tracker.reset()
    return False
  tracker.fix(stamp * 1e-9, gps.latitude, gps.longitude, v, gps.horizontalAccuracy, pitch)
  if abs(stamp - sm.logMonoTime["modelV2"]) > MODEL_MAX_AGE_NS:
    return False
  position = sm["modelV2"].position
  grade = tracker.ahead(gps.latitude, gps.longitude, math.radians(gps.bearingDeg), v, list(position.x), list(position.y), POINTS)
  if grade is None:
    return False
  output.write(stamp, GRAVITY * grade / (1.0 + grade ** 2) ** 0.5, tracker.known)
  return True


def main():
  from openpilot.cereal import messaging
  from openpilot.common.swaglog import cloudlog
  os.nice(10)
  output = Output()
  tracker = HillTracker(HillMap(MAP_FOLDER))
  sm = messaging.SubMaster(["gpsLocationExternal", "modelV2", "carState", "carControl"], poll="gpsLocationExternal")
  fixes = written = 0
  reasons: dict[str, int] = {}
  while True:
    sm.update(1000)
    if not sm.updated["gpsLocationExternal"]:
      continue
    try:
      done = step(sm, tracker, output)
    except Exception:
      cloudlog.exception("hill_previewd")
      tracker.reset()
      done = False
    fixes, written = fixes + 1, written + done
    if not done:
      reasons[tracker.reason] = reasons.get(tracker.reason, 0) + 1
    if fixes >= 600:
      cloudlog.event("hill_previewd", fixes=fixes, written=written, reasons=reasons)
      fixes, written, reasons = 0, 0, {}


if __name__ == "__main__":
  main()
