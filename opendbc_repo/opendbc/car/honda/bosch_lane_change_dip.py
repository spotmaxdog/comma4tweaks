"""The end of a lane change on an empty road, hybrid Accord: coast through a short, mild slow-down request of the driving model.

Route 00000045 (2026-12-27), twice right after the car ahead was left behind: the model's plan dipped to -0.45 (58 mph) and -0.51 (75 mph) and
was back within about a second, but the brake came on for 0.7 and 1.5 s. Nothing was on the radar or the camera. In 13.6 h of the owner's
logs with 26 engaged lane changes above 24 m/s these are the only two such brakes: the evidence is thin, so the limits are tight. A third
request there, on a 1.5 % descent, went on for 20 s with a car ahead at its end: it is not held (the glide would not slow the car).

The model can also see a real reason to slow before the radar does, so this is a delay with a bound, never a veto: one dip per lane
change, at most HOLD_S, and any sign of more (a plan under DIP_PLAN, any lead at all, a camera that only suspects one, a stop, a bend,
another plan source, a set speed under the car's, a pedal) gives the brake back on the same tick. It only leaves out a request that has
not begun; one that is on stays.
The coast itself is bosch_mild_brake.MildCoast's: the glide's gas, never above the lookup's. Below MIN_SPEED every such dip in the logs
was the start of a real slow-down. SIMULATED ONLY."""
import math

from opendbc.car.honda.bosch_mild_brake import coast_instead, glide_accel

MIN_SPEED = 24.0       # m/s
CHANGE_S = 2.0         # s since the driver's signal ended with the change still running: 21 of the 26 logged changes then have 0..1.3 s to go,
                       # three (signal only tapped) 2.1..2.9 s
AFTER_S = 1.0          # s after such a change in which a dip may still begin (the first brake came on 0.1 s after the change had ended)
EMPTY_S = 0.5          # s without any lead, not even a suspected one (the one left behind was gone for 0.9 s when the first dip crossed the brake edge, and
                       # suspected until 0.6 s before)
HOLD_S = 1.2           # s, the longest the brake is held back; the second dip needs all of it
DIP_PLAN = -0.55       # m/s^2, a plan this hard brakes at once
MAX_LATERAL = 1.5      # m/s^2, from the steering angle; the logged changes stay under 1.25
SET_SPEED_MARGIN = 1.0 # m/s


class LaneChangeDip:
  def __init__(self, dt: float):
    self.dt = dt
    self.used = False  # this lane change had its dip; not in reset(): a pedal or a second tap of the signal gives it no other
    self.reset()

  def reset(self):
    self.change_s = 0.0
    self.after_s = 0.0
    self.empty_s = 0.0
    self.held_s: float | None = None  # None: not holding

  def update(self, driving: bool, changing: bool, signal: bool, empty: bool, model: bool, wanted: bool, braking: bool, plan: float, v_ego: float,
             v_set: float, lateral: float, hill: float) -> bool:
    """True: leave the brake request out this tick. changing: a lane change runs (CarControl's blinker). signal: the driver's own blinker.
    empty: no lead of any kind, not even suspected, and no stop. model: the plan is the driving model's. wanted: the stock edge asks for the brake.
    braking: it has it already."""
    if not driving:
      self.reset()
      return False
    if changing:
      self.change_s = 0.0 if signal or self.after_s > 0.0 else self.change_s + self.dt
      self.after_s = 0.0
    else:
      self.after_s += self.dt
    recent = self.change_s >= CHANGE_S and self.after_s <= AFTER_S
    self.empty_s = self.empty_s + self.dt if empty else 0.0
    if self.after_s > AFTER_S:
      self.used = False
    # written so that any number that is not finite is a no. A coast that would not slow the car (a descent) is no answer to a request to slow
    fits = bool(empty and model and v_ego >= MIN_SPEED and plan > DIP_PLAN and abs(lateral) < MAX_LATERAL and v_ego <= v_set + SET_SPEED_MARGIN and
                math.isfinite(v_set) and glide_accel(v_ego, hill) < 0.0)
    if self.held_s is not None:
      self.held_s += self.dt
      if not (fits and wanted) or self.held_s >= HOLD_S:  # not wanted any more: the dip is over, a next one brakes
        self.held_s = None
    elif (fits and wanted and not braking and not self.used and recent and self.empty_s >= EMPTY_S and
          not coast_instead(plan, v_ego, hill, False)):
      self.held_s, self.used = 0.0, True
    return self.held_s is not None
