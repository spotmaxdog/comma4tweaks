"""How a brake starts behind a closing radar lead, through the real BoschLongitudinal (Accord, Drive with Load on): the onset
relief fades out, and behind a hard-braking lead the coast band's threshold and the first-touch ramp are skipped. No road evidence."""
import pytest

from opendbc.car.honda.bosch_dwl import HARD_LEAD_ACCEL, LEAD_BRAKE_FORCE, OVERSPEED_GLIDE_FORCE, hard_lead
from opendbc.car.honda.brake_onset import LEAD_FADE_IN_S, LEAD_FADE_OUT_S, LeadBrake, LeadReliefFade
from opendbc.car.honda.tests.test_bosch_lead_follow import DT, accord, run

HARD = LeadBrake(closing=1.0, ttc=18.0, a_lead=-2.0)      # seg 232 t32.8: barely closing yet, the lead braking hard
NEAR = LeadBrake(closing=5.0, ttc=3.0, a_lead=-0.2)
GENTLE = LeadBrake(closing=2.0, ttc=12.0, a_lead=-0.5)


def deepening(lon, lead, rate=2.0, end=-2.5):
  """a request that deepens at rate m/s^3; (request, sent) per frame"""
  out, a = [], 0.0
  while a > end:
    a -= rate * DT
    lon.set_lead_brake(lead)
    out.append((a, run(lon, [a])[0][0]))
  return out


def test_the_relief_is_gone_behind_an_urgent_lead_and_stays_for_a_gentle_one():
  soft = {name: max(sent - a for a, sent in deepening(accord(source="e2e"), lead) if a < -0.9)
          for name, lead in (("none", None), ("gentle", GENTLE), ("near", NEAR), ("hard", HARD))}
  assert soft["none"] > 0.2
  assert soft["near"] < 1e-6 and soft["hard"] < 1e-6
  gentle = [sent - a for a, sent in deepening(accord(source="e2e"), GENTLE, end=-0.55)]
  stock = [sent - a for a, sent in deepening(accord(source="e2e"), None, end=-0.55)]
  assert gentle == stock  # a gentle request behind a gentle lead is today's
  assert soft["gentle"] < soft["none"]  # and past about -1.0 the relief goes there too


def test_the_brake_is_never_softer_with_a_lead_than_without():
  for lead in (GENTLE, NEAR, HARD):
    for (a, sent), (_, base) in zip(deepening(accord(source="e2e"), lead), deepening(accord(source="e2e"), None), strict=True):
      assert a - 1e-9 <= sent <= base + 1e-9


def test_the_relief_fades_and_never_steps():
  fade = LeadReliefFade(DT)
  keeps = [fade.update(NEAR, -1.5) for _ in range(40)]
  assert keeps[0] == pytest.approx(1.0 - DT / LEAD_FADE_OUT_S) and keeps[-1] == 0.0
  back = [fade.update(None, -1.5) for _ in range(80)]
  assert back[0] == pytest.approx(DT / LEAD_FADE_IN_S) and back[-1] == 1.0
  # the lead turns urgent in the middle of a steep build: the sent command stays within the plan's own step plus the fade's
  lon = accord(source="e2e")
  sent, a = [], 0.0
  for i in range(60):
    a -= 2.0 * DT
    lon.set_lead_brake(None if i < 25 else HARD)
    sent.append(run(lon, [a])[0][0])
  assert min(y - x for x, y in zip(sent, sent[1:])) > -(2.0 + 0.3 / LEAD_FADE_OUT_S) * DT - 1e-9


def test_unknown_lead_is_byte_identical_to_no_call():
  plain, told = accord(), accord()
  accels = [0.0] * 20 + [-0.02 * i for i in range(90)] + [-1.8 + 0.03 * i for i in range(80)]
  told.set_lead_brake(None)
  assert run(plain, accels) == run(told, accels)


def test_a_hard_lead_brakes_at_the_stock_threshold():
  # 18 m/s: road load ~0.09, so -0.35 is force ~-0.26, between the stock threshold and the band's
  assert LEAD_BRAKE_FORCE < -0.26 < OVERSPEED_GLIDE_FORCE
  lon = accord()
  assert not run(lon, [-0.35] * 30)[-1][3]
  lon.set_lead_brake(HARD)
  assert run(lon, [-0.35] * 2)[-1][3]
  lon = accord()
  lon.set_lead_brake(HARD)
  assert not run(lon, [-0.2] * 30)[-1][3]  # still no brake above the stock threshold


def test_a_hard_lead_gets_the_brake_in_full_at_once():
  lon = accord()
  run(lon, [0.0] * 20)
  lon.set_lead_brake(HARD)
  run(lon, [0.0] * 30)
  first = next(f for f in run(lon, [-0.5] * 10) if f[3])
  assert first[0] == pytest.approx(-0.5)
  lon = accord()
  run(lon, [0.0] * 20)
  lon.set_lead_brake(NEAR)  # close but not braking hard: the ramp stays
  assert next(f for f in run(lon, [-0.5] * 10) if f[3])[0] > -0.1


def test_hard_lead_hysteresis():
  assert not hard_lead(None, True)
  assert hard_lead(LeadBrake(0.6, 9.0, HARD_LEAD_ACCEL), False)
  assert not hard_lead(LeadBrake(0.6, 9.0, -1.4), False)
  assert hard_lead(LeadBrake(0.3, 9.0, -1.1), True)
  assert not hard_lead(LeadBrake(0.3, 9.0, -2.0), False)
  assert not hard_lead(LeadBrake(0.6, 9.0, -0.9), True) and not hard_lead(LeadBrake(0.1, 9.0, -3.0), True)


def test_a_hard_lead_never_brings_the_band_to_a_cruise_or_model_plan():
  for source in ("cruise", "e2e", None):
    lon = accord(source=source)
    lon.set_lead_brake(HARD)
    run(lon, [-0.1] * 40)
    assert not lon.lead_follow_active
