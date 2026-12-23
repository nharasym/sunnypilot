"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the REAL stock LongitudinalPlanner and sunnypilot LongitudinalPlannerSP with only the acados
# solver replaced (the loader, the fake SubMaster/PubMaster and the frame builder are Stop Assist's:
# stop_assist/tests/test_planner_integration.py; the real solver runs in test_pass_real_planner.py). update() and
# publish() run in every state of the feature with real capnp messages:
#  - switch off, switch on with no signal, and a right signal (shadow) are bit-identical to a planner whose three
#    hook calls do nothing,
#  - a pass on a left signal raises the planner's output with the Toyota shape and never touches a stop flag,
#  - an exception inside the feature leaves the planner's outputs as they are today.
# Every planner gets fake params for every feature that reads one, inside OpenpilotPrefix. unittest.TestCase, setUp only.
import math
import random
import unittest

from unittest.mock import patch

from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import PassAccel
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import State
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import FakeParams, MPH, quiet_faults
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import plan_cruise
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_planner_integration import FakePM, make_frame, new_planner

Source = log.LongitudinalPlan.LongitudinalPlanSource
DT = 0.05
DT_NS = 50_000_000
V = 65.0 * MPH
QUIET_PROBS = (0.05, 0.05)   # brake, gas press probability: nothing coming


class NoPass:
  """The three hook calls and the fill, doing nothing: the planner as it was before this feature."""

  def update(self, *args):
    pass

  def lift_lead(self, a):
    return a

  def lift_model(self, a):
    return a

  def fill(self, pa, planner=None):
    pass


def planner(on: bool, boost: bool = False):
  p = new_planner(lights=False, boost=boost)
  p.pass_accel.params = FakeParams(on)   # before the first update: never the real params
  return p


def reference(boost: bool = False):
  p = new_planner(lights=False, boost=boost)
  p.pass_accel = NoPass()
  return p


def frame(t_ns, v=V, *, left=False, right=False, lead=None, room_mph=10.0, a_model=0.05, personality='relaxed',
          lc_state='off', lc_dir='none', gas=False, brake=False, engaged=True, bs_left=False, probs=QUIET_PROBS):
  """One planner frame at highway speed. lead: (dRel, vLead, aLeadK, yRel) of a radar lead, or None."""
  sm = make_frame(t_ns, v, plan_cruise(v), a_model, False, gas=gas, brake=brake, engaged=engaged,
                  v_cruise_kph=(v + room_mph * MPH) * 3.6, boost_probs=probs)
  for s in sm.logMonoTime:
    sm.logMonoTime[s] = int(t_ns)
  cs = sm['carState']
  cs.leftBlinker, cs.rightBlinker, cs.leftBlindspot = bool(left), bool(right), bool(bs_left)
  sm['selfdriveState'].personality = personality
  md = sm['modelV2']
  md.meta.laneChangeState = lc_state
  md.meta.laneChangeDirection = lc_dir
  if lead is not None:
    one = sm['radarState'].leadOne
    one.present, one.radar = True, True
    one.dRel, one.vLead, one.aLeadK, one.yRel = float(lead[0]), float(lead[1]), float(lead[2]), float(lead[3])
    one.vRel = float(lead[1]) - float(v)
  return sm


def steady_lead(v=V, t_follow=1.75):
  return ((t_follow + 0.02) * v + 6.0, v, 0.0, 0.0)


def highway_frames(seed: int, n: int, sides=('left', 'right')):
  """Scripted highway driving with signals of `sides`, a lead that comes and goes, pedals and disengagements."""
  rng = random.Random(seed)
  t, v = 10 ** 9, V
  blinker, blinker_left = None, 0
  gap_s = 1.9
  lc = 0
  for _ in range(n):
    t += DT_NS
    if blinker_left > 0:
      blinker_left -= 1
    elif blinker is not None:
      blinker, blinker_left = None, rng.randint(5, 60)
    elif sides and rng.random() < 0.5:
      blinker, blinker_left = rng.choice(sides), rng.randint(10, 140)
      lc = rng.randint(20, 200) if rng.random() < 0.5 else 0
    else:
      blinker_left = rng.randint(5, 40)
    if lc > 0:
      lc -= 1
    gap_s = min(max(gap_s + rng.uniform(-0.01, 0.01), 1.2), 2.4)
    lead = (gap_s * v + 6.0, v + rng.uniform(-1.0, 0.5), rng.uniform(-0.3, 0.3), rng.uniform(-0.5, 0.5)) if rng.random() < 0.95 else None
    changing = blinker is not None and 0 < lc < 15
    yield frame(t, v, left=blinker == 'left', right=blinker == 'right', lead=lead, room_mph=rng.choice([1.0, 3.0, 10.0]),
                a_model=rng.uniform(-0.3, 0.6), personality=rng.choice(['aggressive', 'standard', 'relaxed']),
                lc_state='laneChangeStarting' if changing else 'off', lc_dir=blinker if changing else 'none',
                gas=rng.random() < 0.005, brake=rng.random() < 0.005, engaged=rng.random() < 0.995,
                bs_left=rng.random() < 0.02, probs=(rng.choice([0.05, 0.05, 0.4]), rng.choice([0.05, 0.9])))
    v = min(max(V - 5.0, v + rng.uniform(-0.05, 0.05)), V + 3.0)


def outputs(p, pm):
  with log.Event.from_bytes(pm.sent['longitudinalPlan']) as ev:
    plan = ev.longitudinalPlan.to_dict()
  for wall_clock in ('processingDelay', 'solverExecutionTime'):
    plan.pop(wall_clock)
  return float(p.output_a_target), bool(p.output_should_stop), int(p.mpc.source), float(p.a_cruise), plan


def pass_sp(pm) -> dict:
  with log.Event.from_bytes(pm.sent['longitudinalPlanSP']) as ev:
    return ev.longitudinalPlanSP.passAccel.to_dict()


def step(p, pm, sm):
  p.update(sm)
  p.publish(sm, pm)


class TestIdentity(unittest.TestCase):
  def test_switch_off_is_bit_identical_to_no_hooks(self):
    with OpenpilotPrefix():
      self._switch_off()

  def _switch_off(self):
    for boost, accel in ((False, -0.1), (True, 1.0)):
      off, ref = planner(False, boost), reference(boost)
      pm_off, pm_ref = FakePM(), FakePM()
      edges = 0
      with patch.object(type(off.mpc), 'MPC_ACCEL', accel):
        for sm in highway_frames(1222, 1500):
          step(off, pm_off, sm)
          step(ref, pm_ref, sm)
          self.assertEqual(outputs(off, pm_off), outputs(ref, pm_ref))
          d = pass_sp(pm_off)
          self.assertEqual((d['state'], d['enabled'], d['passCount'], d['aPass'], d['leadLift'], d['modelLift']),
                           ('off', False, 0, 0.0, False, False))
          edges += d['startBlock'] != 0
      self.assertGreater(edges, 100)   # signals did come: each was refused for the switch
      self.assertFalse(off.pass_accel._faulted)

  def test_switch_on_with_no_signal_is_bit_identical(self):
    with OpenpilotPrefix():
      self._no_signal()

  def _no_signal(self):
    on, ref = planner(True, True), reference(True)
    pm_on, pm_ref = FakePM(), FakePM()
    with patch.object(type(on.mpc), 'MPC_ACCEL', -0.1):
      for sm in highway_frames(7, 1000, sides=()):
        step(on, pm_on, sm)
        step(ref, pm_ref, sm)
        self.assertEqual(outputs(on, pm_on), outputs(ref, pm_ref))
    d = pass_sp(pm_on)
    self.assertEqual((d['state'], d['enabled'], d['passCount']), ('off', True, 0))
    self.assertFalse(on.pass_accel._faulted)

  def test_right_signals_run_in_shadow_and_change_nothing(self):
    with OpenpilotPrefix():
      self._shadow()

  def _shadow(self):
    on, ref = planner(True), reference()
    pm_on, pm_ref = FakePM(), FakePM()
    states, would = set(), 0
    with patch.object(type(on.mpc), 'MPC_ACCEL', -0.1):
      for sm in highway_frames(99, 3000, sides=('right',)):
        step(on, pm_on, sm)
        step(ref, pm_ref, sm)
        self.assertEqual(outputs(on, pm_on), outputs(ref, pm_ref))
        d = pass_sp(pm_on)
        states.add(d['state'])
        would += d['leadLift'] or d['modelLift']
        if d['state'] != 'off':
          self.assertTrue(d['shadow'])
    self.assertGreater(on.pass_accel._pass_count, 3)
    self.assertGreater(would, 50)           # it would have lifted: logged, not applied
    self.assertLessEqual({'off', 'follow', 'ending'}, states)
    self.assertFalse(on.pass_accel._faulted)


class TestPassThroughThePlanner(unittest.TestCase):
  def run_pass(self, p, pm, frames=140, signal_at=40, **kw):
    """2 s with no signal, then the left signal. Returns one record per frame."""
    recs = []
    t = 10 ** 9
    for k in range(frames):
      t += DT_NS
      sm = frame(t, left=k >= signal_at, lead=steady_lead(), **kw)
      step(p, pm, sm)
      recs.append({'out': outputs(p, pm), 'pa': pass_sp(pm) if not isinstance(p.pass_accel, NoPass) else None})
    return recs

  def test_a_left_signal_raises_the_output_with_the_toyota_shape(self):
    with OpenpilotPrefix():
      self._shape()

  def _shape(self):
    on, ref = planner(True), reference()
    pm_on, pm_ref = FakePM(), FakePM()
    with patch.object(type(on.mpc), 'MPC_ACCEL', 0.0):   # a solver holding its gap behind the lead
      recs = self.run_pass(on, pm_on)
      base = self.run_pass(ref, pm_ref)
    for k in range(40):
      self.assertEqual(recs[k]['out'], base[k]['out'])   # nothing before the signal
    self.assertEqual(base[60]['out'][0], 0.0)
    # the edge frame: active at once, starting from the planner's previous output (0.0)
    self.assertEqual(recs[40]['pa']['state'], 'follow')
    self.assertEqual(recs[40]['out'][0], 0.0)
    prev = 0.0
    for k in range(41, 40 + 80):
      a, stop, _, a_cruise, _ = recs[k]['out']
      pa = recs[k]['pa']
      self.assertEqual(pa['state'], 'follow', k)
      self.assertFalse(stop)
      self.assertTrue(pa['leadLift'], k)
      self.assertEqual(pa['modelLift'], pa['aPass'] > 0.05 + 1e-6, k)   # once the pass request is above the model's own 0.05
      want = min(pa['aPass'], 0.05 + 0.3, a_cruise)   # the lead lift, the model lift (model + 0.3), the set-speed request
      self.assertAlmostEqual(a, want, places=5)
      rate = (pa['aPass'] - prev) / DT
      self.assertTrue(abs(rate - 0.3) < 1e-3 or pa['aPass'] >= 0.5 - 1e-6, (k, rate))   # 0.3 m/s2 per second up to 0.5
      prev = pa['aPass']
      self.assertGreaterEqual(a, base[k]['out'][0])
      self.assertLessEqual(a, 0.5)
    self.assertAlmostEqual(recs[100]['out'][0], 0.35, places=5)   # 3 s after the signal: held by the model's limit
    self.assertEqual(recs[100]['out'][2], int(Source.e2e))
    self.assertTrue(recs[100]['pa']['modelLiftWon'])
    self.assertFalse(recs[100]['pa']['leadLiftWon'])
    self.assertTrue(recs[45]['pa']['leadLiftWon'] and recs[45]['pa']['modelLiftWon'])   # both at the pass request early on
    # 4 s in follow with no lane change: ramps out at 1 m/s2 per second, then the planner is as before
    self.assertEqual(recs[120]['pa']['state'], 'ending')
    self.assertEqual(recs[120]['pa']['endReason'], 'followCap')
    last = recs[-1]
    self.assertEqual((last['pa']['state'], last['pa']['endReason'], last['pa']['passCount']), ('off', 'followCap', 1))
    self.assertEqual(last['out'][0], base[-1]['out'][0])
    for k in range(120, 139):
      self.assertLessEqual(recs[k + 1]['out'][0], recs[k]['out'][0] + 1e-9)
      self.assertGreaterEqual(recs[k + 1]['out'][0], recs[k]['out'][0] - 1.0 * DT - 1e-6)
    self.assertFalse(on.pass_accel._faulted)

  def test_the_set_speed_request_still_limits_it(self):
    with OpenpilotPrefix():
      self._set_speed_limits()

  def _set_speed_limits(self):
    on = planner(True)
    pm = FakePM()
    with patch.object(type(on.mpc), 'MPC_ACCEL', 0.0):
      recs = self.run_pass(on, pm, room_mph=2.5)
    top = C.TOP_GAIN * 2.5 * MPH
    lifted = 0
    for r in recs[41:120]:
      a, _, _, a_cruise, _ = r['out']
      self.assertLessEqual(a, a_cruise + 1e-9)
      self.assertLessEqual(a, top + 1e-6)
      self.assertLessEqual(r['pa']['aPass'], top + 1e-6)
      lifted += r['pa']['leadLift']
    self.assertGreater(lifted, 60)
    self.assertAlmostEqual(recs[110]['pa']['top'], top, places=5)

  def test_no_stop_flag_changes_and_no_lift_while_the_solver_brakes(self):
    with OpenpilotPrefix():
      self._solver_brakes()

  def _solver_brakes(self):
    on, ref = planner(True), reference()
    pm_on, pm_ref = FakePM(), FakePM()
    with patch.object(type(on.mpc), 'MPC_ACCEL', -0.8):   # below the -0.3 guard: the pass never starts
      recs = self.run_pass(on, pm_on)
      base = self.run_pass(ref, pm_ref)
    for r, b in zip(recs, base, strict=True):
      self.assertEqual(r['out'], b['out'])
    self.assertEqual(recs[-1]['pa']['passCount'], 0)
    self.assertNotEqual(recs[41]['pa']['startBlock'], 0)

  def test_mild_solver_braking_is_cancelled(self):
    with OpenpilotPrefix():
      self._mild_braking()

  def _mild_braking(self):
    on, ref = planner(True), reference()
    pm_on, pm_ref = FakePM(), FakePM()
    with patch.object(type(on.mpc), 'MPC_ACCEL', -0.2):
      recs = self.run_pass(on, pm_on)
      base = self.run_pass(ref, pm_ref)
    self.assertAlmostEqual(base[100]['out'][0], -0.2, places=6)
    self.assertAlmostEqual(recs[40]['out'][0], -0.2, places=6)       # starts from the previous output
    self.assertAlmostEqual(recs[44]['out'][0], -0.2 + 4 * 0.5 * DT, places=5)   # 0.5 m/s2 per second below zero
    self.assertGreater(recs[100]['out'][0], 0.3)
    for r, b in zip(recs[40:], base[40:], strict=True):
      self.assertGreaterEqual(r['out'][0], b['out'][0] - 1e-9)       # never lower than without the feature
      self.assertEqual(r['out'][1], b['out'][1])                      # the stop flag is the planner's own

  def test_every_state_is_published(self):
    with OpenpilotPrefix():
      self._every_state()

  def _every_state(self):
    on = planner(True)
    pm = FakePM()
    seen = set()
    t = 10 ** 9
    with patch.object(type(on.mpc), 'MPC_ACCEL', 0.0), quiet_faults() as faults:
      for k in range(160):
        t += DT_NS
        lead = steady_lead() if k < 70 else None            # the lead goes: follow -> clear -> (2 s) ending -> off
        step(on, pm, frame(t, left=40 <= k, lead=lead))
        seen.add(pass_sp(pm)['state'])
      on.pass_accel._step = None                             # calling None raises inside update()
      t += DT_NS
      step(on, pm, frame(t, lead=steady_lead()))
      seen.add(pass_sp(pm)['state'])
      self.assertEqual(faults.exceptions, 1)
    self.assertEqual(seen, {'off', 'follow', 'clear', 'ending', 'fault'})


class TestRandomDriving(unittest.TestCase):
  def test_lifts_stay_inside_their_bound_on_random_driving(self):
    with OpenpilotPrefix():
      self._random()

  def _random(self):
    on = planner(True, boost=True)
    pm = FakePM()
    seen = {}
    real_lead, real_model = on.pass_accel.lift_lead, on.pass_accel.lift_model
    real_assist = on.stop_assist.update

    def lift_lead(a):
      seen['mpc'] = a
      return real_lead(a)

    def lift_model(a):
      seen['e2e'] = a
      return real_model(a)

    def assist(sm, candidates):
      seen['candidates'] = list(candidates)
      return real_assist(sm, candidates)
    on.pass_accel.lift_lead = lift_lead
    on.pass_accel.lift_model = lift_model
    on.stop_assist.update = assist
    lead_lifts = model_lifts = 0
    states = set()
    with patch.object(type(on.mpc), 'MPC_ACCEL', -0.1):
      for sm in highway_frames(20261222, 6000, sides=('left',)):
        step(on, pm, sm)
        (a_mpc, _, stop_mpc), (a_cruise, _, _), (a_e2e, src_e2e, _) = seen['candidates']
        d = pass_sp(pm)
        states.add(d['state'])
        self.assertEqual(int(src_e2e), int(Source.e2e))
        self.assertFalse(stop_mpc)
        self.assertEqual(float(a_cruise), float(on.a_cruise))
        own = seen['mpc']
        if a_mpc is not own:
          lead_lifts += 1
          self.assertTrue(own < a_mpc <= 0.5, (own, a_mpc))
          self.assertIn(d['state'], ('follow', 'ending'))
          self.assertTrue(d['leadLift'])
        else:
          self.assertFalse(d['leadLift'])
        own = seen['e2e']
        if a_e2e is not own:
          model_lifts += 1
          self.assertTrue(own < a_e2e <= max(own, 0.5), (own, a_e2e))
          self.assertNotEqual(d['state'], 'off')
          self.assertTrue(d['modelLift'])
          self.assertLessEqual(a_e2e, d['modelRequestRaw'] + 0.3 + 1e-5)
        else:
          self.assertFalse(d['modelLift'])
        self.assertTrue(math.isfinite(float(on.output_a_target)))
        self.assertLessEqual(float(on.output_a_target), min(a_mpc, a_cruise, a_e2e) + 1e-12)
    self.assertGreater(on.pass_accel._pass_count, 5)
    self.assertGreater(lead_lifts, 100)
    self.assertGreater(model_lifts, 100)
    self.assertLessEqual({'off', 'follow', 'ending'}, states)
    self.assertFalse(on.pass_accel._faulted)


class TestFaultsInThePlanner(unittest.TestCase):
  def test_a_raising_feature_leaves_the_outputs_stock(self):
    with OpenpilotPrefix():
      self._raising()

  def _raising(self):
    broken, ref = planner(True), reference()

    def boom(*args, **kwargs):
      raise RuntimeError("injected")
    broken.pass_accel._read_frame = boom   # the first signal edge reads the frame
    pm_b, pm_r = FakePM(), FakePM()
    with quiet_faults() as faults, patch.object(type(broken.mpc), 'MPC_ACCEL', -0.1):
      for sm in highway_frames(5, 600, sides=('left',)):
        step(broken, pm_b, sm)
        step(ref, pm_r, sm)
        self.assertEqual(outputs(broken, pm_b), outputs(ref, pm_r))
      self.assertEqual(faults.exceptions, 1)
    self.assertEqual(broken.pass_accel.state, State.FAULT)
    d = pass_sp(pm_b)
    self.assertEqual((d['state'], d['endReason'], d['leadLift'], d['modelLift'], d['aPass']), ('fault', 'fault', False, False, 0.0))

  def test_a_fault_in_the_middle_of_a_lifting_pass(self):
    with OpenpilotPrefix():
      self._mid_pass()

  def _mid_pass(self):
    on = planner(True)
    pm = FakePM()
    t = 10 ** 9
    with quiet_faults() as faults, patch.object(type(on.mpc), 'MPC_ACCEL', 0.0):
      for k in range(80):
        t += DT_NS
        step(on, pm, frame(t, left=k >= 40, lead=steady_lead()))
      self.assertGreater(float(on.output_a_target), 0.3)

      def boom(*args, **kwargs):
        raise ZeroDivisionError("injected")
      on.pass_accel._run = boom
      for _ in range(40):
        t += DT_NS
        step(on, pm, frame(t, left=True, lead=steady_lead()))
        self.assertLessEqual(float(on.output_a_target), 0.3)   # no lift from the first faulted frame on
        self.assertEqual(pass_sp(pm)['state'], 'fault')
      self.assertEqual(float(on.output_a_target), 0.0)          # the solver's own request again
      self.assertEqual(faults.exceptions, 1)

  def test_a_broken_fill_still_publishes_both_plans(self):
    with OpenpilotPrefix():
      self._broken_fill()

  def _broken_fill(self):
    on = planner(True)
    pm = FakePM()
    t = 10 ** 9
    for _ in range(5):
      t += DT_NS
      step(on, pm, frame(t, lead=steady_lead()))
    on.pass_accel._pass_count = -1   # capnp refuses a negative UInt32 inside fill()
    with quiet_faults() as faults:
      t += DT_NS
      pm.sent.clear()
      step(on, pm, frame(t, lead=steady_lead()))
      self.assertEqual(faults.exceptions, 1)
    self.assertEqual(set(pm.sent), {'longitudinalPlan', 'longitudinalPlanSP'})
    self.assertEqual(pass_sp(pm)['state'], 'fault')
    self.assertEqual(pm.plan_sp()['state'], 0)   # Stop Assist's struct is filled after ours, as before
    for _ in range(5):
      t += DT_NS
      step(on, pm, frame(t, lead=steady_lead()))
    self.assertEqual(pass_sp(pm)['state'], 'fault')

  def test_not_openpilot_longitudinal_is_inert(self):
    with OpenpilotPrefix():
      self._inert()

  def _inert(self):
    on = planner(True)
    self.assertFalse(on.pass_accel._inert)
    stock_long = PassAccel(type('CP', (), {'openpilotLongitudinalControl': False})(), params=FakeParams(True))
    on.pass_accel = stock_long
    pm = FakePM()
    t = 10 ** 9
    with patch.object(type(on.mpc), 'MPC_ACCEL', 0.0):
      for k in range(100):
        t += DT_NS
        step(on, pm, frame(t, left=k >= 40, lead=steady_lead()))
        self.assertEqual(float(on.output_a_target), 0.0)
    d = pass_sp(pm)
    self.assertEqual((d['state'], d['passCount'], d['enabled']), ('off', 0, False))
    self.assertEqual(stock_long.params.reads, 0)
