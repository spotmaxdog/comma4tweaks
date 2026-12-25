"""Stopped, for displays and notices. carState.standstill is an exact zero, which the Accord's wheel sensors leave two or three
times a second while the car stands (0.085 m/s at most in the owner's logs). Never for control or for a safety gate."""

STOPPED_SPEED = 0.1  # m/s


def looks_stopped(car) -> bool:
  return bool(car.standstill or abs(getattr(car, 'vEgo', 1.)) < STOPPED_SPEED)
