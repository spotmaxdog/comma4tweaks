from types import SimpleNamespace as NS

from openpilot.starpilot.system.starport import power


def close(a, b, tol=0.01):
  return a is not None and abs(a - b) <= tol


def test_the_reader_takes_torque_and_counter_off_bus_1_only():
  asked = []
  frames = [
    NS(address=0x130, src=129, dat=bytes.fromhex('0000')),             # echoed request: not the car
    NS(address=0x130, src=1, dat=bytes.fromhex('04b0000000000000')),   # 1200 Nm
    NS(address=804, src=1, dat=bytes.fromhex('8a35212600004033')),     # 0x2126 counts
    NS(address=0x130, src=1, dat=bytes.fromhex('fb2e000000000000')),   # -1234 Nm, newer
  ]
  reader = power.PowerReader(lambda: asked.append(1) or [NS(logMonoTime=5_000_000_000, can=frames), NS(logMonoTime=5_010_000_000, can=[])])
  assert reader(100.0) == ((5.0, -1234), (5.0, 0x2126))
  assert [reader(100.0 + i * .02) for i in range(1, 5)] == [(None, None)] * 4 and len(asked) == 1
  assert reader(100.11) is not None and len(asked) == 2


def test_wheel_power_is_torque_times_speed():
  split = power.PowerSplit()
  split.add(torque=(10.0, 1000.0))
  engine, electric = split.values(10.0, 20.0)
  assert engine is None and electric is None  # no fuel reading yet: no split
  split.add(fuel=(10.0, 0))
  split.add(fuel=(11.0, 10))  # 1 mL/s = 3.6 L/h
  split.add(torque=(10.9, 1000.0))
  engine, electric = split.values(11.0, 20.0)
  assert close(engine, 3.6 * power.ENGINE_KW_PER_LPH) and close(engine, 10.44)
  assert close(electric, 60.0 - 10.44)  # 1000 Nm x 3 N/Nm x 20 m/s = 60 kW at the wheels


def test_engine_power_follows_the_fuel_rate_over_a_second():
  split = power.PowerSplit()
  split.add(fuel=(100.0, 1000))
  for i in range(1, 31):  # 10 counts a second for 3 s
    split.add(fuel=(100.0 + i * 0.1, 1000 + i))
    engine, _ = split.values(100.0 + i * 0.1, 0.0)
  assert close(engine, 10.44, 0.01)
  for i in range(31, 46):  # then 20 counts a second: the window catches up after about a second
    split.add(fuel=(100.0 + i * 0.1, 1000 + 30 + (i - 30) * 2))
    engine, _ = split.values(100.0 + i * 0.1, 0.0)
  assert close(engine, 20.88, 0.05)


def test_engine_off_is_zero_and_the_battery_takes_the_wheels():
  split = power.PowerSplit()
  split.add(torque=(10.0, 400.0), fuel=(10.0, 500))
  for i in range(1, 25):  # counter stands still: the car is on the battery
    split.add(torque=(10.0 + i * 0.1, 400.0), fuel=(10.0 + i * 0.1, 500))
  engine, electric = split.values(12.4, 25.0)
  assert engine == 0.0 and close(electric, 400.0 * 3.0 * 25.0 / 1000.0)


def test_regen_and_charging_are_negative_battery_power():
  split = power.PowerSplit()
  split.add(torque=(10.9, -800.0), fuel=(10.0, 0))
  split.add(fuel=(11.0, 10))
  engine, electric = split.values(11.0, 20.0)
  assert close(engine, 10.44) and close(electric, -48.0 - 10.44)


def test_a_gap_or_a_jump_drops_the_old_rate():
  split = power.PowerSplit()
  split.add(fuel=(10.0, 0))
  split.add(fuel=(11.0, 10))
  assert split.values(11.0, 0.0)[0] is not None
  split.add(fuel=(20.0, 400))  # long gap
  assert split.values(20.0, 0.0)[0] is None
  split.add(fuel=(21.0, 410))
  assert close(split.values(21.0, 0.0)[0], 10.44)
  split.add(fuel=(21.1, 30000))  # impossible jump
  assert split.values(21.1, 0.0)[0] is None
  split.add(fuel=(21.2, 30001))
  assert split.values(21.2, 0.0)[0] is None  # not a full interval yet


def test_wheel_power_is_smoothed_and_goes_stale():
  split = power.PowerSplit()
  split.add(torque=(11.0, 1000.0), fuel=(10.0, 0))
  split.add(fuel=(11.0, 0))  # engine known: 0 kW
  split.values(11.0, 0.0)  # start the filter at zero
  _, electric = split.values(11.1, 20.0)  # 0.1 s step towards 60 kW
  assert close(electric, 60.0 * (1.0 - 2.718281828 ** -0.5), 0.05)
  _, electric = split.values(11.4, 20.0)  # next 0.3 s step, from where the last one left it
  first = 60.0 * (1.0 - 2.718281828 ** -0.5)
  assert close(electric, first + (1.0 - 2.718281828 ** -1.5) * (60.0 - first), 0.05)
  assert split.values(11.7, 20.0) == (0.0, None)  # torque 0.7 s old: no wheel power
  assert split.values(11.05, float('nan')) == (0.0, None)
