"""The MPC's stop distance behind a stopped lead: closed loop on the REAL compiled solver (upstream LongitudinalMpc, the live planner's)
with an ideal plant (0.3 s delay, 0.3 s lag). Needs the built acados solver. Static, not road evidence."""
from types import SimpleNamespace
import unittest

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.longitudinal import bosch_a_stop_gap as sg
from openpilot.starpilot.longitudinal import follow_distance as fd
from openpilot.starpilot.longitudinal.upstream import mpc as M

NOLEAD = SimpleNamespace(present=False, dRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=0.3, modelProb=0.0, status=False, radar=False)


def lead(d, v):
  return SimpleNamespace(present=True, dRel=d, vLead=v, aLeadK=0.0, aLeadTau=0.3, modelProb=1.0, status=True, radar=True)


def approach(v0, shift, delay=0.3, tau=0.3, tmax=40.0):
  mpc = M.LongitudinalMpc()
  mpc.stopped_lead_shift_m = shift
  v = a = x = t = 0.0
  v = v0
  d0 = v0 * 6 + 40
  buf = [0.0] * int(delay / DT_MDL)
  gaps, accels, below = [], [], None
  while t < tmax:
    d = d0 - x
    mpc.set_cur_state(v, a)
    mpc.update(SimpleNamespace(leadOne=lead(d, 0.0), leadTwo=NOLEAD))
    buf.append(max(-3.5, min(2.0, float(np.interp(0.5, M.T_IDXS, mpc.a_solution)))))
    a += (buf.pop(0) - a) * DT_MDL / tau
    v = max(0.0, v + a * DT_MDL)
    x += v * DT_MDL
    t += DT_MDL
    gaps.append(d0 - x)
    accels.append(a)
    if below is None and v <= 0.3:
      below = d0 - x
  return gaps[-1], min(gaps), min(accels), below


class TestStopGapTarget(unittest.TestCase):
  def test_the_unshifted_solver_settles_near_its_baked_six_metres(self):
    for v0 in (3.0, 6.0, 10.0):
      final, _, _, _ = approach(v0, None)
      self.assertTrue(5.2 < final < 6.2, (v0, final))

  def test_the_shift_puts_the_stop_about_five_metres_behind_a_stopped_lead(self):
    for v0 in (3.0, 6.0, 10.0, 15.0):
      final, lowest, peak_decel, v_gate = approach(v0, fd.STOPPED_LEAD_SHIFT_M)
      self.assertTrue(4.6 < final < 5.5, (v0, final))
      self.assertGreater(lowest, 4.6, v0)  # never inside the 4.5 m no-gas zone by design
      self.assertGreater(peak_decel, -2.0, v0)  # braking distance from speed: within the 2.5 m/s^2 comfort brake with margin
      self.assertLess(v_gate, sg.HOLD_D_M, v0)  # under 0.3 m/s inside the hold zone: 5.7 m at worst (15 m/s), so the hold never latches the car short of it

  def test_a_moving_lead_is_not_shifted(self):
    # the shift fades out with the lead's speed: a 5 m/s lead's obstacle is untouched
    a = M.LongitudinalMpc()
    b = M.LongitudinalMpc()
    b.stopped_lead_shift_m = fd.STOPPED_LEAD_SHIFT_M
    for m in (a, b):
      m.set_cur_state(8.0, 0.0)
      m.update(SimpleNamespace(leadOne=lead(30.0, 5.0), leadTwo=NOLEAD))
    np.testing.assert_allclose(a.params[:, 2], b.params[:, 2])
    b.update(SimpleNamespace(leadOne=lead(30.0, 0.0), leadTwo=NOLEAD))
    a.update(SimpleNamespace(leadOne=lead(30.0, 0.0), leadTwo=NOLEAD))
    np.testing.assert_allclose(b.params[:, 2] - a.params[:, 2], fd.STOPPED_LEAD_SHIFT_M)


if __name__ == "__main__":
  unittest.main()
