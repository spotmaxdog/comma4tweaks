"""The set speed in the speed the car is controlled on.

The Accord's wheel speeds (vEgo, wheelSpeedFactor 1.0) read about 2.5 % over the true speed, while its dash is within half a
mph of it, so holding vEgo at the set speed drove 2 mph under it: on route 00000038--ffd311547d vEgo 85.3 was GPS 83.2 and dash
83.0 (ratio to GPS 1.025-1.029 over 34-85 mph). The selected speed alone is corrected, not vEgo: following distances, steering
and everything learned per speed stay as they are. Ceilings (curves, speed limits, navigation) are not raised.

One fixed figure, because the planner and the car controller (Drive with Load's speed band) must agree on it to 0.05 m/s and
run in different processes. Other tires would need another figure.
"""
from opendbc.car.honda.values import CAR, HondaFlags

ACCORD_HYBRID_SET_SPEED_FACTOR = 1.025
# A ceiling this close under the set speed is the same number, rounded differently (kph steps against mph limits): it must not
# bind, or a 70 limit with 70 set would hold the uncorrected 70
SAME_SPEED_TOL = 0.25  # m/s, about half a mph


def set_speed_factor(CP) -> float:
  """vEgo over true speed: measured on the hybrid Accord on the classic Bosch-A harness, 1.0 for anything else."""
  from opendbc.car.honda.bosch_longitudinal import bosch_a_harness  # it imports this module
  try:
    measured = (CP.brand == "honda" and CP.carFingerprint == CAR.HONDA_ACCORD and CP.openpilotLongitudinalControl and
                bosch_a_harness(CP) and CP.flags & HondaFlags.HYBRID and not CP.flags & HondaFlags.BOSCH_ALT_RADAR)
  except Exception:  # a CP that cannot be read is not this car
    return 1.0
  return ACCORD_HYBRID_SET_SPEED_FACTOR if measured else 1.0
