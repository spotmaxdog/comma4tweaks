"""How a brake starts behind a closing radar lead, through the real BoschLongitudinal (Accord, Drive with Load on): the onset
relief fades out. No road evidence."""
import pytest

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
