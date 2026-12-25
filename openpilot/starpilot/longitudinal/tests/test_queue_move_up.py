"""Queued behind a car at a stop sign, then moving up: closed loop of the stop policy and the OP planner's candidate (Accord)."""
from dataclasses import replace

import pytest

from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, StopFrame, vehicle_tune
from openpilot.starpilot.longitudinal.upstream import force_stop_port as port

DT, OFFSET = .05, -9
ACCORD, OTHER = vehicle_tune('HONDA_ACCORD'), vehicle_tune('OTHER')


class Car:
  """Drives itself forward at 1 m/s^2 unless the stop asks for less; the car ahead leaves when told."""
  def __init__(self, tune=ACCORD, sign_in_view=False):
    self.owner, self.tune, self.sign_in_view = EnhancedStop(), tune, sign_in_view
    self.tick, self.x, self.v, self.a, self.lead_x, self.lead_v, self.lead_seen = 0, 0., 0., 0., 5., 0., True
    for i in range(30):
      moving = i < 10
      self.step(go=False, v=8. if moving else 0., sign=moving, lead=(20. if moving else 5., 0.), still=True)
    assert self.owner.queue_line == pytest.approx(9.5)

  def step(self, go=True, res=False, gas=False, v=None, sign=None, lead=None, still=False):
    self.tick += 1
    if not still:
      self.lead_x += self.lead_v * DT
    speed = self.v if v is None else v
    d, lv = lead or (self.lead_x - self.x, self.lead_v)
    frame = replace(StopFrame(100_000_000_000 + self.tick * 50_000_000, speed, 15., False, False, False, speed == 0., True, gas,
                              False, self.lead_seen, d, lv, False, 0., False, 0.),
                    resume_requested=res, sign=self.sign_in_view if sign is None else sign)
    self.plan = self.owner.step(frame, self.tune, OFFSET)
    if still:
      return self.plan
    room = self.plan.tracked_distance_m + OFFSET * .3048 - self.tune.handoff_m
    asked = None if gas else port.candidate(self.plan, room, speed=self.v, prev_accel=self.a, dt=DT)
    want = 1. if go and self.v < 5. else 0.
    if self.plan.manual_hold or self.plan.should_stop and not gas:
      want = -.5 if self.v > 0. else 0.
    self.a = want if asked is None else min(want, asked)
    self.v = max(0., self.v + self.a * DT)
    self.x += self.v * DT
    return self.plan

  def run(self, seconds, **kw):
    for _ in range(round(seconds / DT)):
      self.step(**kw)
    return self


@pytest.mark.parametrize("press", ["none", "res", "gas"])
@pytest.mark.parametrize("lead_seen", [True, False])
@pytest.mark.parametrize("sign_in_view", [True, False])
def test_the_car_moves_up_and_stops_at_the_line(press, lead_seen, sign_in_view):
  car = Car(sign_in_view=sign_in_view)
  car.lead_v = 6.
  car.run(3., go=False)                     # it drives off, we still stand
  car.lead_seen = lead_seen
  assert car.v == 0. and not car.plan.manual_hold
  if press == "res":
    car.step(res=True)
  elif press == "gas":
    car.run(1., gas=True)
  car.run(12.)
  assert 6.5 < car.x < 9.5 and car.v == 0. and car.plan.manual_hold   # the line is 9.5 m ahead of where it queued
  at = car.x
  car.run(20.)
  assert car.x == at                        # never leaves the sign by itself
  car.step(res=True)                        # at the line the driver's press means go
  assert car.owner.queue_line is None
  car.run(3.)
  assert car.x > at + 3. and not car.plan.forcing


def test_a_driver_who_drives_through_is_not_braked():
  car = Car()
  car.lead_v = 6.
  car.run(2., go=False)
  car.v = 4.
  while car.x < 8.:
    car.step(gas=True)
    car.v = 4.
  car.run(2.)
  assert car.owner.queue_line is None and car.v > 3.


def test_a_press_after_moving_up_means_go():
  car = Car()
  car.lead_v = 6.
  car.run(2., go=False)
  while car.x < 3.:
    car.step()
  car.step(res=True)
  assert car.owner.queue_line is None
  car.run(3.)
  assert car.x > 9.5


def test_the_next_place_in_the_queue_moves_the_line():
  car = Car()
  car.run(1., go=False, lead=(4., 0.))
  assert car.owner.queue_line == pytest.approx(8.5) and car.owner._queue_waiting


def test_no_sign_no_line_and_other_cars_forget_it_as_before():
  other = Car(OTHER)
  other.step(go=False, res=True)
  assert other.owner.queue_line is None
  owner = EnhancedStop()
  for i in range(30):
    owner.step(replace(StopFrame(100_000_000_000 + i * 50_000_000, 0., 5., False, False, False, True, True, False, False, True, 5., 0.,
                                 False, 0., False, 0.)), ACCORD, OFFSET)
  assert owner.queue_line is None
