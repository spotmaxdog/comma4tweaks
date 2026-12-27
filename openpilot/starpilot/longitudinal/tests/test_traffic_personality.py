"""The Traffic personality's button and signal (traffic_personality.py)."""
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.starpilot.controllers.tests.test_wheel_actions import DRIVE, NOW, Publisher, candidate, services, state
from openpilot.starpilot.controllers.wheel_actions import WheelPublisher
from openpilot.starpilot.longitudinal import traffic_personality as tp
from openpilot.starpilot.longitudinal.tests.test_bosch_a_start_speed_floor import ACCORD_HYBRID, OTHER_CARS

AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2
FRAME = 10_000_000  # ns


class Car:
  """card's wheel publisher and selfdrived's side of the button, one shared clock"""
  def __init__(self, path, personality=RELAXED):
    self.params = Params(str(path))
    self.params.put('LongitudinalPersonality', personality, block=True)
    self.params.put('LongDistanceButtonControl', tp.LONG_PRESS, block=True)
    self.cp = candidate(False)[1]
    self.now = NOW
    self.card, self.out = WheelPublisher(), Publisher()
    self.restart()
    self.step()

  def restart(self):
    self.button = tp.TrafficButton(self.cp, self.params, self.params.get('LongitudinalPersonality', return_default=True))

  def step(self, *pressed, car_late=False):
    self.now += FRAME
    commands = self.card.observe(self.params, self.cp, state(*pressed), now_ns=self.now, drive_id=DRIVE)
    self.card.publish(commands, self.cp, self.out, now_ns=self.now, drive_id=DRIVE, source_car_ns=self.now, source_control_ns=self.now)
    for _, raw in self.out.events:
      self.button.offer(messaging.log_from_bytes(raw))
    self.out.events.clear()
    return self.selfdrived(self.now - FRAME if car_late else self.now)

  def selfdrived(self, car_ns):
    return self.button.update(services(self.cp, self.now), state(), car_ns, True, self.now)

  def press(self, frames=5):
    changed = [self.step(True)]
    changed += [self.step() for _ in range(frames - 1)]
    return changed + [self.step(False), self.step()]

  @property
  def now_on(self):
    return self.button.personality, self.button.traffic


def signal(on, personality=AGGRESSIVE):
  msg = messaging.new_message('selfdriveState', valid=True)
  msg.selfdriveState.personality = personality
  tp.mark(msg.selfdriveState, on)
  return msg.as_reader().selfdriveState


def sub(state_, stamp=NOW, valid=True):
  sm = type('Sub', (dict,), {})({'selfdriveState': state_})
  sm.logMonoTime, sm.valid = {'selfdriveState': stamp}, {'selfdriveState': valid}
  return sm


def test_one_step_per_press_in_the_order_of_the_button(tmp_path):
  car = Car(tmp_path)
  seen = []
  for _ in range(5):
    assert car.press().count(True) == 1
    seen.append(car.now_on)
  assert seen == [(STANDARD, False), (AGGRESSIVE, False), (AGGRESSIVE, True), (RELAXED, False), (STANDARD, False)]


def test_the_setting_never_says_traffic(tmp_path):
  car = Car(tmp_path, AGGRESSIVE)
  car.press()
  assert car.now_on == (AGGRESSIVE, True)
  assert car.params.get('LongitudinalPersonality') == AGGRESSIVE


def test_a_long_press_turns_traffic_on_and_off_and_takes_no_step(tmp_path):
  car = Car(tmp_path, STANDARD)
  assert car.press(60).count(True) == 1
  assert car.now_on == (AGGRESSIVE, True)
  for _ in range(400):
    car.step()
  assert car.press(60).count(True) == 1
  assert car.now_on == (AGGRESSIVE, False)


def test_a_press_held_on_is_one_long_press(tmp_path):
  car = Car(tmp_path)
  assert car.press(300).count(True) == 1  # 3 s: the very long press sends Traffic mode a second time
  assert car.now_on == (AGGRESSIVE, True)


def test_a_second_long_press_soon_after_counts(tmp_path):
  car = Car(tmp_path)
  assert car.press(60).count(True) == 1 and car.now_on == (AGGRESSIVE, True)
  for _ in range(50):
    car.step()
  assert car.press(60).count(True) == 1 and car.now_on == (AGGRESSIVE, False)


def test_a_press_waits_for_the_message_it_names(tmp_path):
  car = Car(tmp_path)
  car.step(True)
  assert not car.step(False, car_late=True)
  assert car.selfdrived(car.now)
  assert car.now_on == (STANDARD, False)


def test_a_restart_is_aggressive(tmp_path):
  car = Car(tmp_path, AGGRESSIVE)
  car.press()
  car.restart()
  assert car.now_on == (AGGRESSIVE, False)


def test_safe_mode_blocks_the_button(tmp_path):
  car = Car(tmp_path)
  car.params.put_bool('SafeMode', True, block=True)
  assert not any(car.press())
  assert car.now_on == (RELAXED, False)


def test_a_change_in_the_settings_ends_traffic(tmp_path):
  car = Car(tmp_path, STANDARD)
  car.press()
  car.press()
  assert car.now_on == (AGGRESSIVE, True)
  assert not car.button.saved(STANDARD, car.now)  # the button's own write is not on disk yet
  later = car.now + int(tp.SAVE_S * 1e9)
  assert not car.button.saved(AGGRESSIVE, later) and car.button.traffic
  assert car.button.saved(RELAXED, later)
  assert car.now_on == (RELAXED, False)


def test_safe_mode_ends_traffic(tmp_path):
  car = Car(tmp_path, AGGRESSIVE)
  car.press()
  assert car.now_on == (AGGRESSIVE, True)
  car.params.put_bool('SafeMode', True, block=True)
  assert not car.button.saved(AGGRESSIVE, car.now)
  assert car.now_on == (AGGRESSIVE, False)


def test_a_slow_write_is_not_someone_elses_choice(tmp_path):
  car = Car(tmp_path, RELAXED)
  for _ in range(3):
    car.press()
  assert car.now_on == (AGGRESSIVE, True)
  for value in (RELAXED, STANDARD):  # what is on disk while the writes wait
    assert not car.button.saved(value, car.now + int(5e9))
  assert car.now_on == (AGGRESSIVE, True)
  assert not car.button.saved(AGGRESSIVE, car.now + int(6e9))
  assert car.button.saved(RELAXED, car.now + int(7e9))  # after it landed: a real change
  assert car.now_on == (RELAXED, False)


def test_the_signal():
  assert str(messaging.new_message('selfdriveState').selfdriveState.deprecated.alertSound) == 'none'
  for on in (None, False, True):
    sm = sub(signal(on))
    assert tp.active(sm, NOW) is tp.shown(sm) is (on is True)
    assert tp.owned(sm) is (on is not None)


def test_a_missing_stale_or_wrong_signal_is_aggressive():
  on = signal(True)
  assert tp.active(sub(on), NOW + tp.STALE_NS)
  assert not tp.active(sub(on), NOW + tp.STALE_NS + 1)
  assert not tp.active(sub(on, valid=False), NOW)
  assert not tp.active(sub(on, stamp=0), 0)
  assert not tp.active(sub(signal(True, STANDARD)), NOW)
  assert not tp.active({}, NOW)
  assert not tp.active(sub(NS(personality=AGGRESSIVE)), NOW)
  assert not tp.owned({}) and not tp.shown({})


@pytest.mark.parametrize('raw,want', [(b'0', True), (b'1', False), (None, False)])
def test_this_car_and_the_upstream_planner_only(tmp_path, monkeypatch, raw, want):
  monkeypatch.setattr(tp, 'read_selection', lambda _: NS(starpilot=raw != b'0'))
  assert tp.supported(ACCORD_HYBRID, None) is want
  assert not any(tp.supported(cp, None) for cp in OTHER_CARS)


def test_selfdrived_publishes_nothing_new_without_the_button():
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  assert SelfdriveD.traffic_button is None
  assert signal(None).to_dict() == {**messaging.new_message('selfdriveState').selfdriveState.to_dict(), 'personality': 'aggressive'}
  assert int(log.LongitudinalPersonality.aggressive) == tp.AGGRESSIVE


def test_selfdrived_takes_the_press_from_the_real_socket(tmp_path, monkeypatch):
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.selfdrived import selfdrived as module
  with OpenpilotPrefix():
    car = Car(tmp_path, STANDARD)
    monkeypatch.setattr(module.time, 'monotonic_ns', lambda: NOW)
    daemon = object.__new__(module.SelfdriveD)
    daemon.traffic_button, daemon.sm = car.button, services(car.cp)
    daemon.aol_car_state_log_ns, daemon.conditional_car_state_valid = NOW, True
    daemon.personality = daemon._personality_param = STANDARD
    daemon.cruise_event_sock = messaging.sub_sock('slcCruiseEvent')
    card = messaging.PubMaster(['slcCruiseEvent'])
    time.sleep(0.05)
    daemon.update_traffic_button(state())  # a new socket starts at its first read
    publisher = WheelPublisher(car.params)
    seen = []
    for _ in range(3):
      publisher.publish((('DistanceButtonControl', tp.SHORT_PRESS),), car.cp, card, now_ns=NOW, drive_id=DRIVE, source_car_ns=NOW, source_control_ns=NOW)
      time.sleep(0.02)
      daemon.update_traffic_button(state())
      daemon.update_traffic_button(state())
      seen.append((daemon.personality, daemon._personality_param, daemon.traffic_button.traffic))
    assert seen == [(AGGRESSIVE, AGGRESSIVE, False), (AGGRESSIVE, AGGRESSIVE, True), (RELAXED, RELAXED, False)]
