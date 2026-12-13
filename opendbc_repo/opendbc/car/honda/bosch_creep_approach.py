"""When the Accord hybrid creep braking (feedforward + rolling stop floor) may apply.

The creep feedforward (bosch_longitudinal.CREEP_FF_*) and the rolling stop floor (starpilot extension
STOP_CREEP_FLOOR) fix the route 00000007--9df3627544 crawls (10:46-10:50, 12:25: 0.42-0.47 m/s at -0.5 commanded,
the creep cancelling ~0.5 m/s^2). Gated only on the controller's output and state, they also fired on that route's
launch at 832.2 s: the plan went back to shouldStop at aTarget -0.02..-0.04 while the lead pulled away, the two added
-1.1..-1.3 at 0.06-0.12 m/s, stopped the car again, and v > 0.5 came 0.68 s late in closed-loop replay
(/data/backups/p12_integ/out/abl_r7launch_*.txt). Each one alone broke the pull-away rule.

Both crawls came from an approach at speed (9 and 7 m/s) and the launch started from a standstill, so an
approach/launch split (armed above ARM_V, disarmed at DISARM_V) would avoid the late launch. The owner chose the other
side of that trade: the gate stays armed whenever long control is engaged (see update()), so the creep braking never
misses a crawl, at the cost of the late launch. This module is the one place to narrow it later.
"""

ARM_V = 1.0      # m/s: above this, a later slowdown toward a stop counts as an approach
DISARM_V = 0.05  # m/s: at or below this the car is stopped; the next creep-off is a launch, not an approach


class CreepApproachGate:
  def __init__(self):
    self.armed = False

  def reset(self):
    self.armed = False

  def update(self, v_ego: float, long_active: bool) -> bool:
    """Call every control frame. Returns whether creep braking may apply this frame."""
    # Owner decision 2026-12-13: "I would rather have a delayed launch than a false positive." Armed whenever long
    # control is engaged, including a creep-off from a standstill: an inching restart that has to stop again at a short
    # gap (launch to < ARM_V, lead stops) is where the creep is most dangerous, and a standstill disarm would miss it.
    # Accepted cost: the route 7 832.2 s launch replays 0.68 s later (v > 0.5 at 834.55 vs 833.87).
    # ARM_V / DISARM_V stay as the documented approach/launch split if this is ever narrowed.
    self.armed = bool(long_active)
    return self.armed
