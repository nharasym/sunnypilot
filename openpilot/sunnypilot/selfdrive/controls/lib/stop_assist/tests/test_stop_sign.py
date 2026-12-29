"""
HL-FEAT(stop-sign): "Stop Sign: Full Stop" (stop_sign.py): the two-way agreement, the committed final, the hold until the
accelerator, the stop after a car ahead left, telemetry, alert text, settings. Fake params only; no pytest fixtures
(the on-device unittest shim imports this module too).
"""
import os
import unittest
from types import SimpleNamespace as NS

import numpy as np

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import Reason, State, StopSign, sign_planned_stop
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import (
  DT_NS, T_IDXS, FakeEvents, Sim, plan_cruise, quiet_faults,
)

HERE = os.path.dirname(os.path.abspath(__file__))
OPENPILOT = os.path.abspath(os.path.join(HERE, *[os.pardir] * 6))
EVENT = int(custom.OnroadEventSP.EventName.stopSign)
ROLL_V = 1.8


class Params:
  def __init__(self, on=True, queue=False, turn=False):
    self.d = {"ToyotaStopSignStop": on, "ToyotaStopSignStopQueue": queue, "ToyotaStopSignStopTurn": turn,
              "ToyotaStopSignStopLine": False, "ToyotaStopSignStopLineFt": 1}   # HL-FEAT(sign-line)
    self.reads = 0

  def get(self, key, block=False, return_default=False):
    self.reads += 1
    return self.d[key]

  def get_bool(self, key, block=False):
    self.reads += 1
    return bool(self.d[key])


def plan_roll(v0: float, d: float, v_roll: float = ROLL_V):
  """What the model plans at a stop sign: slow to a roll of v_roll at d metres, then drive on."""
  a = (v0 * v0 - v_roll * v_roll) / (2.0 * max(d, 0.05))
  t1 = (v0 - v_roll) / a
  t = T_IDXS
  v = np.where(t < t1, v0 - a * t, v_roll + 0.5 * (t - t1))
  x = np.where(t < t1, v0 * t - 0.5 * a * t * t, d + v_roll * (t - t1) + 0.25 * (t - t1) ** 2)
  return x.astype(np.float32), v.astype(np.float32)


class Cam:
  """Puts carStateSP into the Sim's sm: the camera side, with its own message time."""

  def __init__(self, ss):
    self.ss = ss
    self.cam = True
    self.cs_age_ns = 10_000_000
    self.missing = False

  def __getattr__(self, name):
    return getattr(self.ss, name)

  def update(self, sm, cands):
    if not self.missing:
      sm['carStateSP'] = NS(stopSignCam=np.bool_(self.cam))
      sm.logMonoTime['carStateSP'] = sm.logMonoTime['modelV2'] - self.cs_age_ns
    return self.ss.update(sm, cands)


class SignSim(Sim):
  """A stop sign at stop_at: the model plans a roll through it and never a stop; at low speed it asks to go."""

  def model(self):
    d = (self.stop_at - (self.x - self.v * self.eof_age_s)) if self.stop_at is not None else -1.0
    if d > 0.5 and self.v > ROLL_V + 0.3:
      x, v = plan_roll(self.v, d)
      a_model = -self.model_scale * (self.v ** 2 - ROLL_V ** 2) / (2.0 * d)
    else:
      x, v = plan_cruise(max(self.v, 0.0))
      v = v + 0.5 * T_IDXS.astype(np.float32)   # it wants to drive on: the first point is the slowest
      a_model = 0.5
    if self.plan_override is not None:
      x, v = self.plan_override
    return x, v, a_model, False


def make(on=True, queue=False, turn=False, **kw):
  ev = FakeEvents()
  p = Params(on, queue, turn)
  ss = StopSign(NS(openpilotLongitudinalControl=True), ev, p)
  cam = Cam(ss)
  return SignSim(cam, **kw), cam, ss, ev, p


def filled(ss):
  m = custom.LongitudinalPlanSP.new_message()
  ss.fill(m.stopSign)
  return m.stopSign


class TestPlanCue(unittest.TestCase):
  def test_cue(self):
    x, v = plan_roll(8.0, 30.0)
    self.assertAlmostEqual(sign_planned_stop(x, v), 30.0, delta=1.5)
    self.assertIsNone(sign_planned_stop(*plan_roll(8.0, 30.0, v_roll=2.3)))      # the roll is too fast
    self.assertIsNone(sign_planned_stop(*plan_roll(15.0, 70.0)))                 # beyond 60 m
    self.assertIsNone(sign_planned_stop(*plan_cruise(1.0)))                      # the slowest point is the first
    v2 = v.copy()
    v2[5] = np.nan
    self.assertIsNone(sign_planned_stop(x, v2))
    self.assertIsNone(sign_planned_stop([], []))

  def test_enums_match_capnp(self):
    S = custom.LongitudinalPlanSP.StopSign
    for cls, enum in ((State, S.State), (Reason, S.Reason)):
      names = {k for k in dir(cls) if k.isupper()}
      got = {n: int(getattr(cls, n)) for n in names}
      want = {k: v for k, v in enum.schema.enumerants.items()}
      self.assertEqual(sorted(got.values()), sorted(want.values()))
      for n, i in got.items():
        self.assertEqual(want[n[0].lower() + n.title().replace('_', '')[1:]], i, n)


class TestAgreement(unittest.TestCase):
  def _armed(self, sim, frames=200):
    return any(r['state'] in (State.APPROACH, State.FINAL, State.HOLD) for r in sim.run(frames))

  def test_both_agree_arms_after_half_a_second(self):
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=45.0)
    recs = sim.run(40)
    first = next(i for i, r in enumerate(recs) if r['state'] == State.APPROACH)
    self.assertGreaterEqual(first, 10)   # 0.5 s of confirm after the arming frame
    self.assertLessEqual(first, 12)
    self.assertFalse(any(r['entries'] for r in recs[:first]))

  def test_camera_alone_or_plan_alone_never_arms(self):
    sim, cam, *_ = make(v0=8.0, stop_at=45.0)
    cam.cam = False
    self.assertFalse(self._armed(sim))
    sim, cam, *_ = make(v0=8.0, stop_at=None)   # the awkward junction: the camera says sign, the plan keeps speed
    self.assertFalse(self._armed(sim))
    self.assertFalse(any(r['entries'] for r in sim.records))

  def test_stale_or_missing_carstatesp_is_no_sign(self):
    sim, cam, *_ = make(v0=8.0, stop_at=45.0)
    cam.cs_age_ns = 600_000_000
    self.assertFalse(self._armed(sim))
    sim, cam, *_ = make(v0=8.0, stop_at=45.0)
    cam.missing = True
    self.assertFalse(self._armed(sim))

  def test_one_failing_frame_restarts_the_clock(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=60.0)
    for k in range(60):               # the camera drops one frame in every 9: never 0.5 s unbroken
      cam.cam = k % 9 != 8
      r = sim.step()
      self.assertFalse(r['entries'])
    cam.cam = True
    self.assertTrue(self._armed(sim, 20))

  def test_gates(self):
    for kw, setup in (({'v0': 2.5, 'stop_at': 20.0}, None),                      # below 3 m/s
                      ({'v0': 8.0, 'stop_at': 45.0}, lambda s: setattr(s, 'gas', True)),
                      ({'v0': 8.0, 'stop_at': 45.0}, lambda s: setattr(s, 'long_active', False)),
                      ({'v0': 8.0, 'stop_at': 45.0}, lambda s: setattr(s, 'lead', (20.0, 0.0))),   # a car ahead owns the stop
                      ({'v0': 12.0, 'stop_at': 30.0}, None)):                    # too late: needs more than 2.0
      sim, cam, ss, *_ = make(**kw)
      if setup:
        setup(sim)
      self.assertFalse(any(r['entries'] for r in sim.run(60)), kw)

  def test_off_reads_nothing_and_returns_nothing(self):
    ss = StopSign(NS(openpilotLongitudinalControl=True), FakeEvents(), Params(False))

    class Boom(dict):
      def __getitem__(self, k):
        raise AssertionError("read " + k)
    for _ in range(100):
      self.assertEqual(ss.update(Boom(), []), [])
    self.assertEqual(ss.state, State.OFF)
    self.assertFalse(filled(ss).enabled)

  def test_inert_without_openpilot_longitudinal(self):
    ss = StopSign(NS(openpilotLongitudinalControl=False), FakeEvents(), Params(True))
    self.assertEqual(ss.update(None, []), [])


class TestEpisode(unittest.TestCase):
  def test_full_stop_then_hold_until_gas(self):
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=45.0)
    r = sim.run_until(lambda r: r['state'] == State.HOLD)
    self.assertLess(r['v'], 0.05)
    self.assertAlmostEqual(sim.x, 45.0 - C.SIGN_OFFSET_M, delta=1.5)   # about 1 m before the plan's slowest point
    self.assertLess(sim.x, 45.0)
    peak = min(e[0] for rec in sim.records for e in rec['entries'])
    self.assertGreater(peak, -C.A_CAP - 1e-6)
    self.assertNotIn(EVENT, ev.events)   # a stop raises no alert: the icon and the hold caption are its display
    self.assertEqual(str(filled(ss).state), 'hold')
    # the model asks to go the whole time (a_model 0.5, shouldStop False): held for 60 s anyway
    x0 = sim.x
    for rec in sim.run(1200):
      self.assertEqual(rec['entries'], [(0.0, rec['entries'][0][1], True)])
      self.assertTrue(rec['out_stop'])
    self.assertEqual(sim.x, x0)
    self.assertGreater(filled(ss).holdS, 59.0)
    # the accelerator releases, and this sign is not taken again
    sim.gas = True
    r = sim.step()
    self.assertEqual((r['state'], r['reason'], r['entries']), (State.RELEASED, Reason.GAS, []))
    sim.gas = False
    sim.stop_at = sim.x + 6.0
    self.assertFalse(any(rec['entries'] for rec in sim.run(100)))

  def test_gas_during_the_approach_cancels_without_retry(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH and r['entries'])
    sim.gas = True
    sim.step()
    sim.gas = False
    recs = sim.run(60)
    self.assertFalse(any(r['entries'] for r in recs))
    self.assertEqual(recs[0]['state'], State.RELEASED)

  def test_brake_ends_at_once(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.HOLD)
    sim.brake = True
    r = sim.step()
    self.assertEqual((r['entries'], r['reason']), ([], Reason.BRAKE))

  def test_camera_lost_early_eases_out_but_not_inside_the_freeze(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=55.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH and r['entries'])
    cam.cam = False
    recs = sim.run(45)
    self.assertEqual(recs[38]['state'], State.APPROACH)          # 2 s of grace
    r = sim.run_until(lambda r: r['state'] in (State.IDLE, State.RAMP_OUT), 20)
    self.assertEqual(r['reason'], Reason.CAMERA_LOST)
    # lost in the final metres: the stop is finished
    sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.FINAL)
    cam.cam = False
    r = sim.run_until(lambda r: r['state'] not in (State.FINAL,), 400)
    self.assertEqual(r['state'], State.HOLD)

  def test_plan_lost_in_the_approach_eases_out(self):
    sim, cam, ss, *_ = make(v0=9.0, stop_at=58.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH and r['entries'])
    sim.stop_at = None                     # the model no longer slows and asks to go
    r = sim.run_until(lambda r: r['state'] == State.IDLE, 100)
    self.assertIn(r['reason'], (Reason.GREEN, Reason.STOP_LOST))

  def test_final_is_committed_when_the_plan_goes(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.FINAL)
    sim.stop_at = None
    r = sim.run_until(lambda r: r['state'] != State.FINAL, 400)
    self.assertEqual(r['state'], State.HOLD)

  def test_final_survives_a_short_gap_a_model_switch_and_no_model_candidate(self):
    for upset in ("gap", "switch", "no_e2e"):
      sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
      sim.run_until(lambda r: r['state'] == State.FINAL)
      sim.run(3)
      if upset == "gap":
        r = sim.step(DT_NS * 10)             # 0.5 s without a model frame
      elif upset == "switch":
        sim.big = True
        r = sim.step()
      else:
        sim.with_e2e = False
        r = sim.step()
      self.assertEqual(r['state'], State.FINAL, upset)
      self.assertTrue(r['entries'] and r['entries'][0][0] < 0.0, upset)
      r = sim.run_until(lambda r: r['state'] != State.FINAL, 400)
      self.assertEqual(r['state'], State.HOLD, upset)
      self.assertLess(sim.x, 45.0 + 0.5, upset)

  def test_final_ends_on_a_long_gap_and_eases_out_on_switch_off(self):
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.FINAL)
    r = sim.step(DT_NS * 60)                 # 3 s
    self.assertEqual((r['state'], r['reason'], r['entries']), (State.IDLE, Reason.MODEL_GAP, []))
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.FINAL)
    p.d["ToyotaStopSignStop"] = False
    r = sim.run_until(lambda r: r['state'] != State.FINAL, 80)
    self.assertEqual(r['reason'], Reason.SETTING_OFF)
    self.assertIn(r['state'], (State.RAMP_OUT, State.OFF))

  def test_pedals_end_final_and_hold_even_without_the_model_candidate(self):
    for state in (State.FINAL, State.HOLD):
      for pedal, want in (("gas", (State.RELEASED, Reason.GAS)), ("brake", (State.IDLE, Reason.BRAKE)),
                          ("long_active", (State.IDLE, Reason.DISENGAGED))):
        sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
        sim.run_until(lambda r, state=state: r['state'] == state)
        sim.with_e2e = False
        setattr(sim, pedal, pedal != "long_active")
        r = sim.step(DT_NS * 10)             # and a model gap in the same frame
        self.assertEqual((r['state'], r['reason'], r['entries']), (*want, []), (state, pedal))

  def test_hold_survives_model_gap_no_model_candidate_and_switch_off(self):
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.HOLD)
    r = sim.step(DT_NS * 20)                # a 1 s model gap
    self.assertEqual((r['state'], r['out_stop']), (State.HOLD, True))
    sim.with_e2e = False
    self.assertTrue(all(rec['out_stop'] for rec in sim.run(10)))
    sim.with_e2e = True
    sim.big = True                           # a big/small model switch
    self.assertTrue(all(rec['out_stop'] for rec in sim.run(10)))
    p.d["ToyotaStopSignStop"] = False
    recs = sim.run(200)                      # read every 3 s
    self.assertFalse(filled(ss).enabled)
    self.assertTrue(all(rec['out_stop'] and rec['state'] == State.HOLD for rec in recs))
    sim.gas = True
    self.assertEqual(sim.step()['state'], State.OFF)

  def test_switch_off_in_the_approach_eases_out(self):
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=55.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH and r['entries'])
    p.d["ToyotaStopSignStop"] = False
    r = sim.run_until(lambda r: r['state'] in (State.OFF, State.RAMP_OUT), 80)
    self.assertEqual(r['reason'], Reason.SETTING_OFF)

  def test_fault_keeps_a_hold(self):
    sim, cam, ss, ev, p = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.HOLD)
    with quiet_faults() as log:
      ss._hold = lambda f: 1 / 0
      r = sim.step()
      self.assertEqual(log.exceptions, 1)
    self.assertEqual((r['state'], r['out_stop']), (State.FAULTED, True))
    self.assertIn(EVENT, ev.events)       # the fault notice is the one alert
    self.assertEqual(str(filled(ss).state), 'faulted')
    sim.gas = True
    self.assertEqual(sim.step()['entries'], [])

  def test_entry_only_lowers_the_planner_output(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
    sim.run_until(lambda r: r['state'] == State.HOLD)
    for r in sim.records:
      self.assertLessEqual(r['out_a'], r['stock_min'] + 1e-9)


class TestQueue(unittest.TestCase):
  def _standing(self, queue=True, d_lead=4.0, cam=True):
    sim, c, ss, ev, p = make(queue=queue, v0=0.0, stop_at=None)
    sim.checker = NS(check=lambda rec: None)   # the creep has its own slew (SIGN_Q_JERK), not Stop Assist's braking jerk
    c.cam = cam
    sim.lead = (d_lead, 0.0)
    sim.mpc_accel = -0.5        # the follow planner holds the car behind the lead
    sim.model_stop_override = True
    sim.run(40)
    self.assertEqual(sim.x, 0.0)
    sim.lead = (d_lead + 12.0, 4.0)   # it drives off; the stock planner launches
    sim.mpc_accel, sim.model_stop_override = 1.2, False
    return sim, c, ss, ev

  def test_creeps_to_where_the_lead_front_stood_and_holds(self):
    sim, c, ss, ev = self._standing()
    r = sim.run_until(lambda r: r['state'] == State.HOLD, 600)
    target = 4.0 + C.SIGN_Q_LEAD_LEN - C.SIGN_OFFSET_M
    self.assertAlmostEqual(sim.x, target, delta=0.8)
    self.assertLess(max(rec['v'] for rec in sim.records), C.SIGN_Q_V_MAX + 0.3)
    self.assertTrue(filled(ss).queue)
    self.assertTrue(all(rec['out_stop'] for rec in sim.run(200)))
    sim.gas = True
    self.assertEqual(sim.step()['state'], State.RELEASED)

  def test_needs_its_switch_the_camera_and_a_standing_lead(self):
    for kw in ({'queue': False}, {'cam': False}, {'d_lead': 14.0}):
      sim, c, ss, ev = self._standing(**kw)
      self.assertFalse(any(rec['entries'] for rec in sim.run(200)), kw)

  def test_lead_moving_up_one_place_ends_it(self):
    sim, c, ss, ev = self._standing()
    sim.run_until(lambda r: r['state'] == State.QUEUE, 50)
    sim.lead = (3.0, -sim.v)          # it stands again close ahead
    r = sim.run_until(lambda r: r['state'] != State.QUEUE, 40)
    self.assertEqual((r['state'], r['reason']), (State.IDLE, Reason.LEAD))

  def test_gas_in_the_creep_releases(self):
    sim, c, ss, ev = self._standing()
    sim.run_until(lambda r: r['state'] == State.QUEUE and r['entries'], 50)
    sim.gas = True
    self.assertEqual(sim.step()['state'], State.RELEASED)


class TestWiring(unittest.TestCase):
  def _read(self, rel):
    with open(os.path.join(OPENPILOT, rel)) as f:
      return f.read()

  def test_alert_text(self):
    from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, stop_sign_alert
    self.assertEqual(len(EVENTS_SP[EVENT]), 1)   # ET.WARNING only: it can never block or end engagement
    a = stop_sign_alert(None, None, {}, False, 0, None)   # reads nothing: it cannot raise
    self.assertEqual((a.alert_text_1, a.alert_text_2), ("Stop Sign Stop Off", "Turned off for this drive"))

  def test_params_planner_and_settings(self):
    keys = self._read("common/params_keys.h")
    for k in ("ToyotaStopSignStop", "ToyotaStopSignStopQueue"):
      self.assertIn('{"%s", {PERSISTENT | BACKUP, BOOL, "0"}}' % k, keys)
      self.assertIn("key: %s\n" % k, self._read("sunnypilot/sunnylink/settings_ui_src/pages/vehicle.yaml"))
      self.assertIn('"key": "%s"' % k, self._read("sunnypilot/sunnylink/settings_ui.json"))
    stock = self._read("selfdrive/controls/lib/longitudinal_planner.py")
    a, b = stock.index("candidates += self.stop_sign.update(sm, candidates)"), stock.index("min(candidates, key=")
    self.assertLess(stock.index("candidates += self.stop_assist.update(sm, candidates)"), a)
    self.assertLess(a, b)
    sp = self._read("sunnypilot/selfdrive/controls/lib/longitudinal_planner.py")
    self.assertIn("self.stop_sign = StopSign(CP, self.events_sp)", sp)
    self.assertIn("self.stop_sign.fill(longitudinalPlanSP.stopSign)", sp)
    self.assertIn("'carStateSP'", self._read("selfdrive/controls/plannerd.py"))

  def test_fill_never_raises_and_casts(self):
    sim, cam, ss, *_ = make(v0=8.0, stop_at=45.0)
    sim.run(30)
    m = filled(ss)
    self.assertTrue(m.camera and m.enabled)
    self.assertGreater(m.planStopM, 0.0)
    with quiet_faults():
      ss.fill(None)
    self.assertEqual(ss.state, State.FAULTED)


if __name__ == "__main__":
  unittest.main()
