"""Stop hunting behind a stopped lead (route 00000026--c244d75759, 206-245 s) and the 5 m stop. Static/replay tests, not road evidence.

Fixture testdata/route26_stopped_lead_hold.csv is the logged radarState leadOne (dRel, vLead, track) and carState at 20 Hz. The car sat
36 s behind a stopped car; the radar vLead of that car had sd 0.42 m/s (198 of 3600 samples >= 0.6) and the old code released the hold
on a single raw frame 7 times, each time dropping shouldStop, leaving stopping, sending gas 35 and restarting the brake ramp.
"""
import csv
from pathlib import Path
from types import SimpleNamespace
import unittest

from opendbc.car import structs
from opendbc.car.honda.bosch_resume_window import StandstillResumeWindow
from opendbc.car.honda.values import CAR, HondaFlags
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.starpilot.longitudinal import bosch_a_stop_gap as sg
from openpilot.starpilot.longitudinal import follow_distance as fd
from openpilot.starpilot.longitudinal.extension import LongitudinalContext

FIXTURE = Path(__file__).parent / 'testdata' / 'route26_stopped_lead_hold.csv'
BOSCH_A = SimpleNamespace(brand="honda", carFingerprint="HONDA_CIVIC_BOSCH", openpilotLongitudinalControl=True, radarUnavailable=False)
STOPPED_AT = 5.0  # the logged car sat at 7.7 m; the same noise at the new stop gap (STOP_GAP_TARGET_M)
NOISE_END = 243.6  # the lead starts to drive off at 243.7


def rows():
  """The logged frames with the car held at rest from 207 s on: the logged vEgo blips to 0.08 m/s are the old releases' own gas 35-359, and a
  held car does not move (open-loop replay, so the replay must not feed the old code's motion back in)."""
  with open(FIXTURE) as f:
    out = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
  for r in out:
    if 207.0 <= r['t'] <= 245.0:
      r['vEgo'], r['standstill'] = 0.0, 1.0
  return out


def lead(d, v, trk=23):
  return SimpleNamespace(present=True, radar=True, dRel=d, vLead=v, radarTrackId=trk, modelProb=0.99)


def honda_cp():
  cp = structs.CarParams()
  cp.brand, cp.carFingerprint, cp.openpilotLongitudinalControl, cp.radarUnavailable = "honda", CAR.HONDA_ACCORD, True, False
  cp.flags = HondaFlags.BOSCH.value | HondaFlags.HYBRID.value
  cp.stopAccel = -2.0
  cp.longitudinalTuning.kiBP, cp.longitudinalTuning.kiV = [0.0], [0.0]
  return cp


def drive_gap(gap, r, d_offset, target=0.44):
  """One plan frame; the planner's own target is +0.44 (it wants to creep closer, as logged at 7.7 m)."""
  return gap.step(lead_one=lead(r['dRel'] - d_offset, r['vLead'], int(r['track'])), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0),
                  target=target, should_stop=False, v_ego=r['vEgo'], standstill=bool(r['standstill']), reset_state=False)


class TestHoldDoesNotHunt(unittest.TestCase):
  def test_route26_noise_never_releases_the_hold(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    outs = [(r['t'], drive_gap(gap, r, 7.7 - STOPPED_AT)) for r in rows() if r['t'] >= 206.5]
    # held from the first frame under 0.3 m/s until the lead really drives off
    flips = [t for (t, (_, stop)), (_, (_, prev)) in zip(outs[1:], outs) if stop != prev and t <= NOISE_END]
    self.assertEqual(flips, [], f'shouldStop flipped at {flips}')
    for t, (target, stop) in outs:
      if t <= NOISE_END:
        self.assertTrue(stop, t)
        self.assertLessEqual(target, sg.NO_GAS_ACCEL)

  def test_route26_real_departure_still_releases(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    outs = [(r['t'], drive_gap(gap, r, 7.7 - STOPPED_AT)) for r in rows() if r['t'] >= 206.5]
    released = [t for t, (_, stop) in outs if t > NOISE_END and not stop]
    self.assertTrue(released)
    # the lead's vLead first reads >= 0.6 at 243.94; the old raw rule released at 243.71 on the gap noise, the low-passed one within 0.5 s
    self.assertLessEqual(released[0], 244.5)
    self.assertGreaterEqual(released[0], 243.9)

  def test_one_noisy_frame_does_not_release(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    for _ in range(40):
      gap.step(lead_one=lead(STOPPED_AT, 0.0), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
               should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
    self.assertTrue(gap.holding)
    # one frame at vLead 0.82 with the range 0.3 m out (the 231.1 s noise)
    out = gap.step(lead_one=lead(STOPPED_AT + 0.3, 0.82), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
                   should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
    self.assertEqual(out, (sg.NO_GAS_ACCEL, True))
    self.assertTrue(gap.holding)

  def test_a_sustained_departure_releases(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    for _ in range(40):
      gap.step(lead_one=lead(STOPPED_AT, 0.0), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
               should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
    stops = []
    for i in range(1, 41):  # lead at 1.0 m/s
      _, stop = gap.step(lead_one=lead(STOPPED_AT + 0.05 * i, 1.0), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
                         should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
      stops.append(stop)
    self.assertTrue(stops[0])
    self.assertFalse(stops[-1])
    self.assertLess(stops.index(False) * DT_MDL, 1.0)  # released inside a second of the lead's departure

  def test_a_new_radar_track_restarts_the_confirmation(self):
    gap = sg.BoschAStopGap(BOSCH_A)
    for _ in range(40):
      gap.step(lead_one=lead(STOPPED_AT, 0.0, 7), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
               should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
    # the radar re-acquires the stopped car on a new track 0.6 m farther out, reading 0.9 m/s for a few frames
    for _ in range(6):
      out = gap.step(lead_one=lead(STOPPED_AT + 0.6, 0.9, 8), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
                     should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
      self.assertEqual(out, (sg.NO_GAS_ACCEL, True))


class TestBrakeNeverReleasesWhileStopped(unittest.TestCase):
  """The real controller chain on the logged radar: stop gap -> LongControl (Accord extension) with the 8 s resume window."""

  def run_chain(self):
    cp = honda_cp()
    gap, controller, window = sg.BoschAStopGap(cp), LongControl(cp), StandstillResumeWindow(DT_CTRL)
    trace = []
    for r in rows():
      if r['t'] < 206.5:
        continue
      target, stop = drive_gap(gap, r, 7.7 - STOPPED_AT)
      for _ in range(round(DT_MDL / DT_CTRL)):  # 100 Hz control between 20 Hz plan frames
        window.update(long_active=True, stopping=controller.long_control_state == LongCtrlState.stopping, standstill=bool(r['standstill']),
                      v_ego=r['vEgo'], gas_pressed=False, resume_pressed=False)
        cs = SimpleNamespace(vEgo=r['vEgo'], aEgo=0.0, brakePressed=False, gasPressed=False, standstill=bool(r['standstill']), canValid=True,
                             canTimeout=False, cruiseState=SimpleNamespace(standstill=False))
        out = controller.update(True, cs, target, stop, (-3.5, 2.0), context=LongitudinalContext(resume_required=bool(window.holding)))
        trace.append((r['t'], controller.long_control_state, float(out), window.holding))
    return trace

  def test_stopping_state_and_brake_hold_to_the_departure(self):
    trace = [x for x in self.run_chain() if 207.0 <= x[0] <= NOISE_END]
    self.assertTrue(all(state == LongCtrlState.stopping for _, state, _, _ in trace), 'longcontrol left stopping (gas 35 / brake release)')
    outs = [out for _, _, out, _ in trace]
    # once the ramp is running the request only ever deepens: no release, no -2.0 and back
    self.assertTrue(all(b <= a + 1e-6 for a, b in zip(outs, outs[1:])))
    self.assertAlmostEqual(outs[-1], -2.0, places=2)

  def test_the_8s_resume_window_completes_in_the_hold(self):
    # the old chain left stopping every 1-6 s, which restarts the window: it first reached 8 s at 240.6 s (a 33 s stop), so the
    # auto-launch (gas 35 on every release) stayed armed. Stopped from 207 s, the window must close by 216 s.
    trace = self.run_chain()
    self.assertTrue(any(holding for t, _, _, holding in trace if 216.0 <= t <= 222.0))
    self.assertTrue(all(holding for t, _, _, holding in trace if 217.0 <= t <= NOISE_END))


class TestStopGapGeometry(unittest.TestCase):
  def test_one_target_drives_the_constants(self):
    self.assertEqual(fd.STOP_GAP_TARGET_M, 5.0)
    self.assertEqual(sg.HOLD_D_M, fd.STOP_GAP_TARGET_M + sg.HOLD_MARGIN_M)
    self.assertEqual(sg.CRAWL_D_M, fd.STOP_GAP_TARGET_M)
    self.assertAlmostEqual(fd.STOPPED_LEAD_SHIFT_M, fd.MPC_SETTLE_GAP_M - fd.STOP_GAP_TARGET_M)
    self.assertEqual(fd.STOP_DISTANCE, 6.0)  # baked into the compiled solver: only a rebuild can change it

  def test_the_hold_zone_sits_outside_the_stop_point_and_inside_the_old_one(self):
    # a car that reaches 0.3 m/s past HOLD_D_M is not latched (the planner still closes to the target); the old 8 m latched it at 7.7 m
    gap = sg.BoschAStopGap(BOSCH_A)
    out = gap.step(lead_one=lead(7.7, 0.0), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
                   should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
    self.assertEqual(out, (0.44, False))
    out = gap.step(lead_one=lead(sg.HOLD_D_M - 0.1, 0.0), lead_two=SimpleNamespace(present=False, radar=False, dRel=0.0, vLead=0.0), target=0.44,
                   should_stop=False, v_ego=0.0, standstill=True, reset_state=False)
    self.assertEqual(out, (sg.NO_GAS_ACCEL, True))
    # the last 0.5 m of the stop (no gas while closing) stays inside the hold zone and outside the no-gas-at-any-speed zone
    self.assertLess(sg.CRAWL_CLOSE_D_M, fd.STOP_GAP_TARGET_M)
    self.assertLess(fd.STOP_GAP_TARGET_M, sg.HOLD_D_M)


if __name__ == "__main__":
  unittest.main()
