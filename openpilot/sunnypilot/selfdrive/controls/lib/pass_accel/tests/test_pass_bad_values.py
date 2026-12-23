"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): bad values and failures (design v4 section 7). A non-finite value on any input ends the pass or
# blocks its start and both lifts hand back their input object; the post-condition of both lifts holds whatever
# update() decided; an exception anywhere turns the feature off for the life of the process and the planner's requests
# come back untouched. unittest.TestCase, setUp only, fake params only.
import math
import unittest

from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import PassAccel
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import pass_accel as module
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import Block, End, State, checked_lift
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import FakeParams, NO_LEAD, T_IDXS, Rig, lead, quiet_faults

NAN, INF = math.nan, math.inf


class TestCheckedLift(unittest.TestCase):
  def test_a_higher_finite_value_inside_the_bound_is_taken(self):
    self.assertEqual(checked_lift(0.0, 0.3), 0.3)
    self.assertEqual(checked_lift(-0.3, 0.5), 0.5)
    self.assertEqual(checked_lift(np.float64(0.1), np.float64(0.2)), 0.2)

  def test_the_input_object_comes_back_when_not_higher(self):
    own = np.float64(0.4)
    self.assertIs(checked_lift(own, 0.4), own)
    self.assertIs(checked_lift(own, 0.1), own)
    self.assertIs(checked_lift(own, -5.0), own)

  def test_never_above_0_5_or_the_input(self):
    own = np.float64(0.2)
    self.assertIs(checked_lift(own, 0.5000001), own)
    self.assertIs(checked_lift(own, 2.0), own)
    self.assertEqual(checked_lift(own, 0.5), 0.5)
    high = np.float64(0.9)
    self.assertIs(checked_lift(high, 1.0), high)   # an input above 0.5 is never raised

  def test_nan_in_the_new_value(self):
    own = np.float64(0.2)
    self.assertIs(checked_lift(own, NAN), own)
    self.assertIs(checked_lift(own, np.float64(NAN)), own)

  def test_nan_in_the_input(self):
    own = np.float64(NAN)
    self.assertIs(checked_lift(own, 0.3), own)
    self.assertIs(checked_lift(own, NAN), own)

  def test_infinities_in_either_position(self):
    own = np.float64(0.2)
    self.assertIs(checked_lift(own, INF), own)
    self.assertIs(checked_lift(own, -INF), own)
    for bad in (np.float64(INF), np.float64(-INF)):
      self.assertIs(checked_lift(bad, 0.3), bad)

  def test_none_and_junk_do_not_raise(self):
    own = np.float64(0.2)
    self.assertIs(checked_lift(own, None), own)
    self.assertIs(checked_lift(own, "0.4x"), own)
    self.assertIs(checked_lift(own, [0.4, 0.4]), own)
    self.assertIsNone(checked_lift(None, 0.3))
    junk = object()
    self.assertIs(checked_lift(junk, 0.3), junk)

  def test_the_result_is_always_the_input_or_inside_the_bound(self):
    values = (-INF, -3.0, -0.3, -0.0, 0.0, 0.2, 0.5, 0.5000001, 0.9, 3.0, INF, NAN)
    for own in values:
      for new in values:
        out = checked_lift(own, new)
        if out is own:
          continue
        self.assertTrue(math.isfinite(out) and math.isfinite(own), (own, new))
        self.assertTrue(own < out <= max(own, C.A_TOP), (own, new, out))
        self.assertEqual(out, new)


class TestPostCondition(unittest.TestCase):
  """Whatever update() left as its decision, the lifts hand back the input or a value inside the bound."""

  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)

  def test_a_decision_above_the_cap_is_not_applied(self):
    own = np.float64(0.0)
    for bad in (0.51, 1.0, 3.0, INF, NAN, -INF, -1.0, None):
      self.rig.pa._lead_out = bad
      self.rig.pa._model_out = bad
      self.assertIs(self.rig.pa.lift_lead(own), own)
      self.assertIs(self.rig.pa.lift_model(own), own)
    self.assertFalse(self.rig.pa._faulted)

  def test_a_decision_is_not_applied_to_a_bad_input(self):
    for bad in (np.float64(NAN), np.float64(INF), np.float64(-INF)):
      self.rig.pa._lead_out = 0.4
      self.rig.pa._model_out = 0.4
      self.assertIs(self.rig.pa.lift_lead(bad), bad)
      self.assertIs(self.rig.pa.lift_model(bad), bad)

  def test_a_good_decision_is_applied(self):
    self.rig.pa._lead_out = 0.4
    self.rig.pa._model_out = 0.3
    self.assertEqual(self.rig.pa.lift_lead(np.float64(0.0)), 0.4)
    self.assertEqual(self.rig.pa.lift_model(np.float64(0.0)), 0.3)

  def test_every_lifted_value_of_a_pass_is_inside_the_bound(self):
    rig = Rig()
    rig.prev_out = -0.25
    rig.a_mpc = -0.25
    rig.signal()
    lifted = 0
    for k in range(120):
      rig.a_mpc = -0.25 + 0.01 * (k % 30)
      rec = rig.step()
      for out, own in ((rec['mpc'], rec['in_mpc']), (rec['e2e'], rec['in_e2e'])):
        if out is not own:
          lifted += 1
          self.assertTrue(math.isfinite(out))
          self.assertGreater(out, own)
          self.assertLessEqual(out, max(own, 0.5))
    self.assertGreater(lifted, 50)


class TestNonFiniteInAPass(unittest.TestCase):
  """Each input in turn goes NaN (and inf) on one cycle of an active, lifting pass."""

  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)
    rec = self.rig.step()
    assert rec['lead_lift'] and rec['model_lift']

  def ended(self, reason=End.NON_FINITE):
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.OFF)
    self.assertEqual(rec['end'], reason)
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertEqual(self.rig.pa.a_pass, 0.0)
    self.assertFalse(self.rig.pa._faulted)
    return rec

  def test_speed(self):
    self.rig.v = NAN
    self.rig.v_state = 29.0
    self.rig.v_target = 33.0
    self.ended()

  def test_speed_inf(self):
    self.rig.v_state = 29.0
    self.rig.v_target = 33.0
    self.rig.plan = (29.0 * T_IDXS, np.full(len(T_IDXS), 29.0))
    self.rig.v = INF
    self.ended()

  def test_set_speed(self):
    self.rig.v_target = self.rig.set_speed()
    self.rig.v_cruise_kph = NAN
    self.ended()

  def test_planner_target(self):
    self.rig.v_target = NAN
    self.ended()

  def test_planner_target_inf(self):
    self.rig.v_target = INF
    self.ended()

  def test_previous_output(self):
    self.rig.prev_out = NAN
    self.ended()

  def test_solver_request(self):
    self.rig.a_mpc = NAN
    self.ended()

  def test_solver_request_inf(self):
    self.rig.a_mpc = -INF
    self.ended()

  def test_model_request_after_boost(self):
    self.rig.a_e2e = NAN
    self.ended()

  def test_model_request_after_boost_inf(self):
    self.rig.a_e2e = INF
    self.ended()

  def test_model_action(self):
    self.rig.a_model = NAN
    self.ended()

  def test_curve_offset(self):
    self.rig.curve_offset = NAN
    self.rig.a_e2e = 0.05
    self.ended()

  def test_planner_speed_state(self):
    self.rig.v_state = NAN
    self.ended()

  def test_model_curvature(self):
    self.rig.curvature = NAN
    self.ended()

  def test_brake_press_probability(self):
    self.rig.brake_probs = [0.05, NAN, 0.05, 0.05, 0.05, 0.05]
    self.ended()

  def test_lead_distance(self):
    self.rig.l1 = lead(NAN, self.rig.v)
    self.ended()

  def test_lead_speed(self):
    self.rig.l1 = lead(60.0, INF)
    self.ended()

  def test_lead_acceleration(self):
    self.rig.l1 = lead(60.0, self.rig.v, a_lead=NAN)
    self.ended()

  def test_lead_lateral_position(self):
    self.rig.l1 = lead(60.0, self.rig.v, y_rel=NAN)
    self.ended()

  def test_second_lead(self):
    self.rig.l2 = lead(NAN, self.rig.v)
    self.ended()

  def test_an_absent_lead_with_junk_values_is_not_read(self):
    self.rig.l2 = lead(NAN, NAN, a_lead=NAN, y_rel=NAN, present=False)
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertTrue(rec['lead_lift'])

  def test_solver_plan_start_speed(self):
    def edit(mpc):
      mpc.v_solution[0] = NAN
    self.rig.mpc_edit = edit
    self.ended()

  def test_solver_plan_accelerations(self):
    def edit(mpc):
      mpc.a_solution[2] = NAN
    self.rig.mpc_edit = edit
    self.ended(End.PLAN_UNSOUND)

  def test_solver_plan_speeds(self):
    def edit(mpc):
      mpc.v_solution[9] = INF
    self.rig.mpc_edit = edit
    self.ended(End.PLAN_UNSOUND)

  def test_solver_plan_of_the_wrong_length(self):
    def edit(mpc):
      mpc.a_solution = np.zeros(5)
    self.rig.mpc_edit = edit
    self.ended(End.PLAN_UNSOUND)

  def test_unknown_personality(self):
    self.rig.personality = 7
    self.ended()

  def test_a_pass_does_not_restart_on_the_same_signal_afterwards(self):
    self.rig.a_mpc = NAN
    self.ended()
    self.rig.a_mpc = 0.0
    for _ in range(100):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.OFF)
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])


class TestNonFiniteInClearAndEnding(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)

  def test_in_clear(self):
    self.rig.l1 = NO_LEAD
    self.rig.until(lambda r: r['state'] == State.CLEAR, 10)
    self.rig.a_e2e = NAN
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.NON_FINITE))
    self.assertIs(rec['e2e'], rec['in_e2e'])

  def test_in_ending(self):
    self.rig.left = False
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.rig.a_mpc = NAN
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.NON_FINITE))
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])


class TestNonFiniteAtTheSignal(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.quiet()

  def blocked(self, bit=Block.NON_FINITE):
    self.rig.left = True
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.OFF)
    self.assertTrue(rec['block'] & bit, rec['block'])
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertFalse(self.rig.pa._faulted)
    for _ in range(40):   # and nothing starts later on the same signal, with the value good again
      self.rig.__dict__.update(self.good)
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.OFF)
      self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_speed(self):
    self.good = {'v': self.rig.v}
    self.rig.v_state = self.rig.v
    self.rig.v_target = self.rig.set_speed()
    self.rig.v = NAN
    self.blocked()

  def test_planner_target(self):
    self.good = {'v_target': None}
    self.rig.v_target = NAN
    self.blocked()

  def test_previous_output(self):
    self.good = {'prev_out': 0.0}
    self.rig.prev_out = NAN
    self.blocked()

  def test_solver_request(self):
    self.good = {'a_mpc': 0.0}
    self.rig.a_mpc = NAN
    self.blocked()

  def test_model_request(self):
    self.good = {'a_e2e': None}
    self.rig.a_e2e = INF
    self.blocked()

  def test_lead_values(self):
    self.good = {'l1': self.rig.l1}
    self.rig.l1 = lead(NAN, self.rig.v)
    self.blocked()

  def test_lead_acceleration(self):
    self.good = {'l1': self.rig.l1}
    self.rig.l1 = lead(70.0, self.rig.v, a_lead=NAN)
    self.blocked()

  def test_solver_plan(self):
    self.good = {'mpc_edit': None}

    def edit(mpc):
      mpc.a_solution[1] = NAN
    self.rig.mpc_edit = edit
    self.blocked(Block.PLAN_UNSOUND)

  def test_personality(self):
    self.good = {'personality': 2}
    self.rig.personality = 9
    self.blocked()


class Boom:
  """Raises on any item or attribute read."""

  def __getitem__(self, key):
    raise RuntimeError("boom")

  def __getattr__(self, name):
    raise RuntimeError("boom")


class TestFault(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()

  def assert_off_for_good(self):
    pa = self.rig.pa
    self.assertTrue(pa._faulted)
    self.assertEqual(pa.state, State.FAULT)
    self.assertEqual(pa.end_reason, End.FAULT)
    self.assertEqual(pa.a_pass, 0.0)
    self.rig.sm_override = None
    self.rig.mpc_edit = None
    self.rig.left = False
    self.rig.run(40)
    self.rig.left = True
    for _ in range(100):   # a new signal with everything healthy again: still nothing
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FAULT)
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])

  def test_update_raising_with_no_pass(self):
    self.rig.run(5)
    self.rig.sm_override = Boom()
    with quiet_faults() as log:
      rec = self.rig.step()
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])
      self.assertEqual(log.exceptions, 1)
      self.assert_off_for_good()
      self.assertEqual(log.exceptions, 1)   # logged once, not every cycle

  def test_update_raising_in_a_lifting_pass(self):
    self.rig.signal()
    self.rig.run(40)
    self.assertTrue(self.rig.step()['lead_lift'])
    self.rig.sm_override = Boom()
    with quiet_faults() as log:
      rec = self.rig.step()
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])
      self.assert_off_for_good()
      self.assertEqual(log.exceptions, 1)

  def test_a_missing_message_field_in_a_pass(self):
    self.rig.signal()
    self.rig.run(10)
    sm = self.rig.sm()
    del sm['radarState']
    self.rig.sm_override = sm
    with quiet_faults():
      rec = self.rig.step()
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assert_off_for_good()

  def test_a_solver_object_that_raises(self):
    self.rig.signal()
    self.rig.run(10)
    self.rig.mpc = Boom()
    self.rig.mpc_edit = None
    with quiet_faults():
      sm = self.rig.sm()
      self.rig.t += self.rig.dt_ns
      sm.logMonoTime['modelV2'] = self.rig.t
      a = np.float64(0.0)
      self.rig.pa.update(sm, self.rig.set_speed(), 0.0, False, False, a, 0.05, 0.0, self.rig.mpc, self.rig.v)
      self.assertIs(self.rig.pa.lift_lead(a), a)
      self.assertIs(self.rig.pa.lift_model(a), a)
    self.assertTrue(self.rig.pa._faulted)
    self.assertEqual(self.rig.pa.state, State.FAULT)

  def test_params_raising(self):
    class BadParams:
      def get_bool(self, key, block=False):
        raise OSError("params")
    self.rig.pa.params = BadParams()
    with quiet_faults() as log:
      self.rig.run(int(3.0 / 0.05) + 2)   # the next settings read
      self.assertEqual(log.exceptions, 1)
    self.assertTrue(self.rig.pa._faulted)

  def test_an_unknown_param_key_faults_instead_of_crashing(self):
    params = FakeParams()
    del params.d["PassAccel"]
    self.rig.pa.params = params
    with quiet_faults():
      rec = self.rig.run(int(3.0 / 0.05) + 2)
    self.assertEqual(rec['state'], State.FAULT)
    self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_a_logger_that_raises_does_not_escape(self):
    class BadLog:
      def exception(self, *args, **kwargs):
        raise RuntimeError("log")
    self.rig.run(5)
    self.rig.sm_override = Boom()
    with patch.object(module, 'cloudlog', BadLog()):
      rec = self.rig.step()
    self.assertEqual(rec['state'], State.FAULT)
    self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_arguments_of_the_wrong_type(self):
    self.rig.signal()
    self.rig.run(10)
    self.rig.a_e2e = "fast"
    with quiet_faults():
      rec = self.rig.step()
    self.assertEqual(rec['state'], State.FAULT)
    self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_lifts_with_junk_arguments_return_them(self):
    self.rig.signal()
    self.rig.run(40)
    self.rig.pa._lead_out = 0.4
    self.rig.pa._model_out = 0.4
    junk = object()
    self.assertIs(self.rig.pa.lift_lead(junk), junk)
    self.assertIs(self.rig.pa.lift_model(None), None)

  def test_a_constructor_with_a_bad_car_params_is_inert(self):
    pa = PassAccel(Boom(), params=FakeParams(True))
    self.assertTrue(pa._inert)
    self.assertEqual(pa.state, State.OFF)
    a = np.float64(0.1)
    self.assertIs(pa.lift_lead(a), a)
    self.assertIs(pa.lift_model(a), a)

  def test_lift_before_any_update(self):
    pa = PassAccel(Boom(), params=FakeParams(True))
    a = np.float64(-0.2)
    self.assertIs(pa.lift_lead(a), a)
    self.assertIs(pa.lift_model(a), a)
    self.assertFalse(pa._faulted)


class NoTruth:
  """A value whose truth test raises (and whose comparison does too)."""

  def __bool__(self):
    raise RuntimeError("no truth value")

  def __eq__(self, other):
    raise RuntimeError("no comparison")

  __hash__ = None


def _boom(*args, **kwargs):
  raise RuntimeError("injected")


class TestHandlersCannotRaise(unittest.TestCase):
  """The except handlers of the four entry points are protected themselves (review of af62abc0cb, containment 1b)."""

  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)
    rec = self.rig.step()
    assert rec['lead_lift'] and rec['model_lift']
    self.pa = self.rig.pa

  def frame(self):
    sm = self.rig.sm()
    self.rig.t += self.rig.dt_ns
    for s in sm.logMonoTime:
      sm.logMonoTime[s] = self.rig.t
    return sm

  def all_four(self):
    """update, both lifts and fill, with a decision waiting for each lift: nothing raises, the inputs come back."""
    pa = self.pa
    a, b = np.float64(0.0), np.float64(0.05)
    self.assertIsNone(pa.update(self.frame(), self.rig.set_speed(), 0.0, False, False, a, b, 0.0, self.rig.mpc, self.rig.v))
    pa._lead_out = 0.4    # as if a decision had survived
    pa._model_out = 0.3
    self.assertIs(pa.lift_lead(a), a)
    self.assertIs(pa.lift_model(b), b)
    msg = custom.LongitudinalPlanSP.new_message()
    self.assertIsNone(pa.fill(msg, NS(a_cruise=1.0)))
    return msg

  def test_a_fault_latch_whose_truth_test_raises(self):
    with quiet_faults() as faults:
      self.pa._faulted = NoTruth()
      with self.assertRaises(RuntimeError):
        bool(self.pa._faulted)
      msg = self.all_four()
      self.assertEqual(msg.passAccel.state.raw, State.FAULT)
      self.assertIs(self.pa._faulted, True)        # any value that is not False reads as faulted, and is latched
      self.assertEqual(self.pa.state, State.FAULT)
      self.assertEqual(faults.exceptions, 1)
      for _ in range(40):
        rec = self.rig.step()
        self.assertIs(rec['mpc'], rec['in_mpc'])
        self.assertIs(rec['e2e'], rec['in_e2e'])
      self.assertEqual(faults.exceptions, 1)

  def test_each_entry_point_alone_with_that_latch(self):
    a = np.float64(0.0)
    for call in ('update', 'lift_lead', 'lift_model', 'fill', 'state'):
      rig = Rig()
      rig.signal()
      rig.run(40)
      pa = rig.pa
      with quiet_faults():
        pa._faulted = NoTruth()
        pa._lead_out = pa._model_out = 0.4
        if call == 'update':
          sm = rig.sm()
          self.assertIsNone(pa.update(sm, rig.set_speed(), 0.0, False, False, a, a, 0.0, rig.mpc, rig.v))
        elif call == 'lift_lead':
          self.assertIs(pa.lift_lead(a), a)
        elif call == 'lift_model':
          self.assertIs(pa.lift_model(a), a)
        elif call == 'fill':
          msg = custom.LongitudinalPlanSP.new_message()
          self.assertIsNone(pa.fill(msg, NS(a_cruise=1.0)))
          self.assertEqual(msg.passAccel.state.raw, State.FAULT)
        else:
          self.assertEqual(pa.state, State.FAULT)

  def test_other_nonsense_in_the_latch_reads_as_faulted(self):
    for junk in (None, 0, 1, "", "no", [], np.bool_(False), np.bool_(True), math.nan):
      rig = Rig()
      rig.signal()
      rig.run(40)
      with quiet_faults():
        rig.pa._faulted = junk
        rig.pa._lead_out = 0.4
        a = np.float64(0.0)
        self.assertIs(rig.pa.lift_lead(a), a, repr(junk))
        self.assertEqual(rig.pa.state, State.FAULT, repr(junk))
        rec = rig.step()
        self.assertIs(rec['mpc'], rec['in_mpc'], repr(junk))
        self.assertIs(rec['e2e'], rec['in_e2e'], repr(junk))
        self.assertIs(rig.pa._faulted, True, repr(junk))

  def test_a_fault_handler_that_raises_inside_the_lifts(self):
    # the lift itself fails (its bound check is made to raise) and so does the handler: the input still comes back
    a, b = np.float64(0.0), np.float64(0.05)
    self.pa._lead_out = 0.4
    self.pa._model_out = 0.3
    with patch.object(module, 'checked_lift', _boom), patch.object(self.pa, '_fault', _boom):
      self.assertIs(self.pa.lift_lead(a), a)
      self.assertIs(self.pa.lift_model(b), b)
    self.assertIsNone(self.pa._lead_out)    # the decision was taken out before anything could fail
    self.assertIsNone(self.pa._model_out)

  def test_a_fault_handler_that_raises_inside_update(self):
    with patch.object(self.pa, '_step', _boom), patch.object(self.pa, '_fault', _boom):
      a = np.float64(0.0)
      self.pa._lead_out = self.pa._model_out = 0.4
      self.assertIsNone(self.pa.update(self.frame(), self.rig.set_speed(), 0.0, False, False, a, a, 0.0, self.rig.mpc, self.rig.v))
      self.assertIs(self.pa.lift_lead(a), a)     # update() cleared both decisions before it ran anything
      self.assertIs(self.pa.lift_model(a), a)

  def test_a_fault_handler_that_raises_inside_fill(self):
    self.pa._pass_count = -1   # capnp refuses a negative UInt32: fill()'s body fails
    msg = custom.LongitudinalPlanSP.new_message()
    with patch.object(self.pa, '_fault', _boom):
      self.assertIsNone(self.pa.fill(msg, NS(a_cruise=1.0)))
      self.assertIsNone(self.pa.fill(None, None))
    self.assertTrue(len(msg.to_bytes()) > 0)   # the message still serialises

  def test_a_fault_after_a_fault_is_logged_once(self):
    with quiet_faults() as faults:
      self.pa._pass_count = -1
      for _ in range(5):
        self.pa.fill(custom.LongitudinalPlanSP.new_message(), NS(a_cruise=1.0))
      self.assertEqual(faults.exceptions, 1)
    self.assertIs(self.pa._faulted, True)
