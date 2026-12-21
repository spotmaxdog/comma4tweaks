"""Follow-distance constants shared by the MPC and StarPilot lead logic, without loading casadi."""

COMFORT_BRAKE = 2.5
STOP_DISTANCE = 6.0  # the standstill gap BAKED INTO the compiled acados solver (c_generated_code); not changeable on the car
# Owner 2026-12-21: stop about 5 m behind a stopped lead (traffic spacing); the car had been stopping at 7.6-8.3 m.
# STOP_GAP_TARGET_M is the ONE number for it, in the radar-reported dRel the planner sees. The Accord's dRel reads the lead
# about +1.3 m long at 2.5-4 m true gap (RCA range-calibration, bosch_a_radar.BOSCH_A_RANGE_OFFSET_ACCORD_M is still the Civic
# value), so a reported 5.0 m is about 3.7 m (12 ft) of true bumper gap. If that offset is corrected later, move this number
# by the same amount. The solver cannot be rebuilt on the car, so the target is reached by shifting a stopped lead's
# obstacle STOPPED_LEAD_SHIFT_M farther away in the MPC update (upstream/mpc.py and long_mpc.py), not by editing STOP_DISTANCE.
STOP_GAP_TARGET_M = 5.0
# Closed-loop sim of the real solver (ideal plant, 0.3 s delay + 0.3 s lag, stopped lead, 3-10 m/s approach, no shift): the MPC
# settles 5.4-5.8 m (mean 5.6) behind the lead, above the 6.0 STOP_DISTANCE because the cost is soft and the stop is asymptotic.
MPC_SETTLE_GAP_M = 5.6
STOPPED_LEAD_SHIFT_M = MPC_SETTLE_GAP_M - STOP_GAP_TARGET_M  # 0.6 m, full at a stopped lead, fading out by 5 m/s
