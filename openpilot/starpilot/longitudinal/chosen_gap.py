"""The distance behind the car ahead that the driver chose with the distance button, for the car controller (bosch_lead_hold.py).

The numbers are the planner's: its own following time (upstream mpc.get_T_FOLLOW, Traffic's LOW_FOLLOW_S) up to 35 mph, the owner's
time on the road from 65 mph (bosch_a_upstream HIGHWAY_FOLLOW_S). They are written down again because card must not load the planner
and its solver; tests/test_chosen_gap.py holds both together."""
import math

import numpy as np

STOP_M = 6.0                       # m, mpc.STOP_DISTANCE
SPEED = (35.0 * 0.44704, 65.0 * 0.44704)  # m/s, HIGHWAY_FOLLOW_V
OWN_S = {0: 1.25, 1: 1.45, 2: 1.75}  # s without STOP_M: aggressive, standard, relaxed
ROAD_S = {0: 0.9, 1: 1.2, 2: 1.5}    # s with it
TRAFFIC_LOW_S = 0.75               # s without STOP_M


def gap_m(personality: int, traffic: bool, v_ego: float) -> float | None:
  """None: not known, nothing is closed up to."""
  if personality not in ROAD_S or not math.isfinite(v_ego):
    return None
  low = TRAFFIC_LOW_S if traffic else OWN_S[personality]
  road = min(OWN_S[personality], ROAD_S[personality] - STOP_M / max(v_ego, SPEED[0]))
  return STOP_M + v_ego * float(np.interp(v_ego, SPEED, (low, road)))
