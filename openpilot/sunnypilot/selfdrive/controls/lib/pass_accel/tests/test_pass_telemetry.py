"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the telemetry struct LongitudinalPlanSP.passAccel (design v4 section 8.2). fill() writes a real
# capnp message in every state with numpy inputs and never raises; the fork ordinal and the Python-side numbers that
# stand for log enums are pinned on the loaded schema objects. unittest.TestCase, setUp only, fake params only.
import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import pass_accel as module
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import Block, Clear, End, Env, ModelFail, Side, State
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests import helpers
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import LEFT, NO_LEAD, RIGHT, Rig, lead, quiet_faults

Schema = custom.LongitudinalPlanSP.PassAccel
FIELDS = ("state", "shadow", "endReason", "startBlock", "side", "passCount", "timeS", "laneChangeStarted", "aPass", "top",
          "fade", "leadLift", "leadLiftWon", "modelLift", "modelLiftWon", "solverRequest", "cruiseRequest",
          "modelRequestRaw", "modelRequestBoost", "timeGap", "gEq", "gRef", "closing", "aLeadK", "planMinAccel",
          "envelopeFail", "modelFail", "mismatchS", "enabled", "clearReason")


def camel(name: str) -> str:
  head, *rest = name.lower().split('_')
  return head + ''.join(w.capitalize() for w in rest)


def members(cls) -> dict[str, int]:
  return {camel(k): v for k, v in vars(cls).items() if k.isupper()}


def filled(pa, a_cruise=1.2):
  """fill() into a real message, through bytes and back: what the log would hold."""
  msg = custom.LongitudinalPlanSP.new_message()
  pa.fill(msg, NS(a_cruise=np.float64(a_cruise)))
  with custom.LongitudinalPlanSP.from_bytes(msg.to_bytes()) as r:
    return r.passAccel.to_dict()


class TestSchema(unittest.TestCase):
  def test_field_is_ordinal_10(self):
    # a port that lands an upstream @10 must renumber ours, not silently collide
    field = custom.LongitudinalPlanSP.schema.fields['passAccel']
    self.assertEqual(field.proto.ordinal.explicit, 10)

  def test_fields_in_order(self):
    self.assertEqual(tuple(Schema.schema.fieldnames), FIELDS)
    for i, name in enumerate(FIELDS):
      self.assertEqual(Schema.schema.fields[name].proto.ordinal.explicit, i, name)

  def test_python_states_and_end_reasons_match_the_schema(self):
    self.assertEqual(members(State), dict(Schema.State.schema.enumerants))
    self.assertEqual(members(End), dict(Schema.EndReason.schema.enumerants))

  def test_state_numbers(self):
    self.assertEqual((State.OFF, State.FOLLOW, State.CLEAR, State.ENDING, State.FAULT), (0, 1, 2, 3, 4))

  def test_bit_masks_are_distinct_single_bits(self):
    for cls in (Block, Env, ModelFail):
      values = [v for k, v in vars(cls).items() if k.isupper()]
      self.assertEqual(len(values), len(set(values)), cls.__name__)
      for v in values:
        self.assertEqual(bin(v).count("1"), 1, (cls.__name__, v))
        self.assertLess(v, 1 << 32)
    self.assertEqual(sorted(v for k, v in vars(Clear).items() if k.isupper()), list(range(10)))


class TestLogEnums(unittest.TestCase):
  """The plain ints the feature compares against, evaluated on the loaded log schema."""

  def test_side_is_the_lane_change_direction(self):
    self.assertEqual(Side.NONE, int(log.LaneChangeDirection.none))
    self.assertEqual(Side.LEFT, int(log.LaneChangeDirection.left))
    self.assertEqual(Side.RIGHT, int(log.LaneChangeDirection.right))
    self.assertEqual((helpers.LEFT, helpers.RIGHT), (Side.LEFT, Side.RIGHT))

  def test_lane_change_states(self):
    self.assertEqual(module.LC_STARTING, int(log.LaneChangeState.laneChangeStarting))
    self.assertEqual(module.LC_FINISHING, int(log.LaneChangeState.laneChangeFinishing))
    self.assertEqual((helpers.LC_OFF, helpers.LC_PRE, helpers.LC_STARTING, helpers.LC_FINISHING),
                     (int(log.LaneChangeState.off), int(log.LaneChangeState.preLaneChange),
                      int(log.LaneChangeState.laneChangeStarting), int(log.LaneChangeState.laneChangeFinishing)))

  def test_solver_sources(self):
    src = log.LongitudinalPlan.LongitudinalPlanSource
    self.assertEqual(module.SOURCE_LEAD1, int(src.lead1))
    self.assertIs(type(module.SOURCE_LEAD1), int)
    self.assertEqual((helpers.LEAD0, helpers.LEAD1), (int(src.lead0), int(src.lead1)))

  def test_personalities(self):
    p = log.LongitudinalPersonality
    self.assertEqual(set(C.T_FOLLOW), {int(v) for v in p.schema.enumerants.values()})
    self.assertEqual((C.T_FOLLOW[int(p.aggressive)], C.T_FOLLOW[int(p.standard)], C.T_FOLLOW[int(p.relaxed)]), (1.25, 1.45, 1.75))
    self.assertEqual((helpers.AGGRESSIVE, helpers.STANDARD, helpers.RELAXED), (int(p.aggressive), int(p.standard), int(p.relaxed)))

  def test_raw_reads_real_enum_values(self):
    md = log.ModelDataV2.new_message()
    md.meta.laneChangeState = 'laneChangeStarting'
    md.meta.laneChangeDirection = 'left'
    self.assertEqual(module._raw(md.meta.laneChangeState), module.LC_STARTING)
    self.assertEqual(module._raw(md.meta.laneChangeDirection), Side.LEFT)
    ss = log.SelfdriveState.new_message()
    ss.personality = 'relaxed'
    self.assertEqual(C.T_FOLLOW[module._raw(ss.personality)], 1.75)
    self.assertEqual(module._raw(log.LongitudinalPlan.LongitudinalPlanSource.lead1), module.SOURCE_LEAD1)

  def test_the_messages_have_the_fields_the_feature_reads(self):
    rs = log.RadarState.new_message()
    for name in ("dRel", "yRel", "vLead", "aLeadK", "present", "radar"):
      self.assertTrue(hasattr(rs.leadOne, name), name)
      self.assertTrue(hasattr(rs.leadTwo, name), name)
    for name in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"):
      self.assertIs(getattr(rs.radarErrors, name), False)
    self.assertEqual(set(rs.radarErrors.schema.fieldnames), {"canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"})
    cs = log.Event.new_message().init('carState')
    for name in ("vEgo", "standstill", "gasPressed", "brakePressed", "leftBlinker", "rightBlinker", "leftBlindspot",
                 "rightBlindspot", "vCruise"):
      self.assertTrue(hasattr(cs, name), name)
    md = log.ModelDataV2.new_message()
    for name in ("desiredAcceleration", "shouldStop", "desiredCurvature"):
      self.assertTrue(hasattr(md.action, name), name)
    self.assertEqual(len(md.meta.disengagePredictions.brakePressProbs), 0)
    self.assertTrue(hasattr(log.Event.new_message().init('carControl'), "longActive"))
    self.assertTrue(hasattr(log.ControlsState.new_message(), "forceDecel"))
    self.assertTrue(hasattr(log.SelfdriveState.new_message(), "personality"))

  def test_the_services_exist(self):
    from openpilot.cereal.services import SERVICE_LIST
    for s in C.SERVICES + ("controlsState", "selfdriveState"):
      self.assertIn(s, SERVICE_LIST)


class TestFill(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()

  def test_before_any_update(self):
    d = filled(self.rig.pa)
    self.assertEqual(d['state'], 'off')
    self.assertEqual((d['aPass'], d['passCount'], d['leadLift'], d['modelLift'], d['enabled']), (0.0, 0, False, False, False))

  def test_off_frames_carry_the_two_unlifted_requests(self):
    self.rig.a_mpc = -0.4
    self.rig.a_e2e = 0.22
    self.rig.run(3)
    d = filled(self.rig.pa)
    self.assertEqual(d['state'], 'off')
    self.assertTrue(d['enabled'])
    self.assertAlmostEqual(d['solverRequest'], -0.4, places=6)
    self.assertAlmostEqual(d['modelRequestBoost'], 0.22, places=6)
    self.assertAlmostEqual(d['cruiseRequest'], 1.2, places=6)

  def test_switch_off_frames_too(self):
    rig = Rig(on=False)
    rig.a_mpc = 0.3
    rig.run(3)
    d = filled(rig.pa)
    self.assertFalse(d['enabled'])
    self.assertAlmostEqual(d['solverRequest'], 0.3, places=6)

  def test_every_state_serialises(self):
    seen = set()
    rig = self.rig
    rig.quiet()
    seen.add(filled(rig.pa)['state'])
    rig.left = True
    for _ in range(30):
      rig.step()
      d = filled(rig.pa)
      seen.add(d['state'])
      self.assertEqual(d['state'], 'follow')
      self.assertEqual((d['side'], d['shadow'], d['passCount'], d['startBlock']), (1, False, 1, 0))
    rig.l1 = NO_LEAD
    rig.until(lambda r: r['state'] == State.CLEAR, 10)
    d = filled(rig.pa)
    seen.add(d['state'])
    self.assertEqual((d['state'], d['clearReason']), ('clear', Clear.NO_LEAD))
    rig.left = False
    rig.step()
    d = filled(rig.pa)
    seen.add(d['state'])
    self.assertEqual((d['state'], d['endReason']), ('ending', 'signalOff'))
    rig.until(lambda r: r['state'] == State.OFF, 20)
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['endReason'], d['aPass']), ('off', 'signalOff', 0.0))
    rig.sm_override = object()
    with quiet_faults():
      rig.step()
    d = filled(rig.pa)
    seen.add(d['state'])
    self.assertEqual((d['state'], d['endReason']), ('fault', 'fault'))
    self.assertEqual(seen, {'off', 'follow', 'clear', 'ending', 'fault'})

  def test_values_of_a_lifting_frame(self):
    rig = self.rig
    rig.a_mpc = -0.1
    rig.signal()
    rig.run(40)
    rec = rig.step()
    d = filled(rig.pa)
    self.assertAlmostEqual(d['aPass'], rec['a_pass'], places=6)
    self.assertAlmostEqual(d['top'], 0.5, places=6)
    self.assertAlmostEqual(d['fade'], 1.0, places=6)
    self.assertEqual((d['leadLift'], d['modelLift']), (True, True))
    self.assertAlmostEqual(d['solverRequest'], -0.1, places=6)
    self.assertAlmostEqual(d['modelRequestRaw'], 0.05, places=6)
    self.assertAlmostEqual(d['modelRequestBoost'], 0.05, places=6)
    self.assertAlmostEqual(d['timeGap'], float(rig.l1.dRel) / rig.v, places=4)
    self.assertAlmostEqual(d['gEq'], d['timeGap'], places=6)
    self.assertAlmostEqual(d['gRef'], 1.75 + 6.0 / rig.v, places=4)
    self.assertEqual((d['closing'], d['aLeadK'], d['planMinAccel'], d['envelopeFail'], d['modelFail'], d['mismatchS']), (0.0,) * 6)
    self.assertAlmostEqual(d['timeS'], (rig.t - rig.pa._t0) / 1e9, places=4)
    self.assertFalse(d['laneChangeStarted'])

  def test_won_means_lowest_of_the_three_stock_candidates(self):
    rig = self.rig
    rig.signal()
    rig.run(40)
    rig.step()   # lead lift 0.5, model lift 0.35
    d = filled(rig.pa, a_cruise=1.2)
    self.assertEqual((d['leadLiftWon'], d['modelLiftWon']), (False, True))
    d = filled(rig.pa, a_cruise=0.2)
    self.assertEqual((d['leadLiftWon'], d['modelLiftWon']), (False, False))
    rig.a_model = 0.3   # model lift 0.5 too: both are the lowest
    rig.step()
    d = filled(rig.pa, a_cruise=1.2)
    self.assertEqual((d['leadLift'], d['modelLift'], d['leadLiftWon'], d['modelLiftWon']), (True, True, True, True))
    rig.a_model = 0.9   # the model asks more by itself: no model lift, the lead lift is the lowest
    rig.step()
    d = filled(rig.pa, a_cruise=1.2)
    self.assertEqual((d['leadLift'], d['modelLift'], d['leadLiftWon'], d['modelLiftWon']), (True, False, True, False))

  def test_shadow_flags_say_would_have(self):
    rig = self.rig
    rig.signal(RIGHT)
    rig.run(40)
    rec = rig.step()
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['shadow'], d['side']), ('follow', True, 2))
    self.assertEqual((d['leadLift'], d['modelLift']), (True, True))
    self.assertAlmostEqual(d['aPass'], 0.5, places=6)

  def test_start_block_stays_until_the_next_edge(self):
    rig = self.rig
    rig.quiet()
    rig.bs_left = True
    rig.left = True
    rig.step()
    for _ in range(30):
      rig.step()
      d = filled(rig.pa)
      self.assertEqual((d['state'], d['startBlock'], d['side'], d['passCount']), ('off', Block.BLIND_SPOT, LEFT, 0))
    rig.left = rig.bs_left = False
    rig.quiet()
    rig.left = True
    rig.step()
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['startBlock'], d['passCount']), ('follow', 0, 1))

  def test_a_left_signal_during_a_right_shadow_pass_is_what_the_fields_describe(self):
    # the shadow pass is alive through its latch, the right signal has been off for 1.6 s: the left signal starts
    rig = self.rig
    rig.signal(RIGHT)
    rig.run(2)
    rig.lc_state, rig.lc_dir = helpers.LC_STARTING, RIGHT
    rig.run(20)
    rig.right = False
    rig.run(31)
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['shadow'], d['side'], d['passCount'], d['laneChangeStarted']), ('follow', True, RIGHT, 1, True))
    rig.left = True
    rig.step()
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['shadow'], d['side'], d['passCount'], d['startBlock']), ('follow', False, LEFT, 2, 0))
    self.assertEqual((d['endReason'], d['laneChangeStarted'], d['timeS'], d['clearReason']), ('none', False, 0.0, 0))

  def test_a_refused_left_signal_during_a_right_shadow_pass_is_what_the_fields_describe(self):
    # the same, 1.0 s after the right signal: the shadow pass ends, and the left edge is recorded with its block
    rig = self.rig
    rig.signal(RIGHT)
    rig.run(2)
    rig.lc_state, rig.lc_dir = helpers.LC_STARTING, RIGHT
    rig.run(20)
    rig.right = False
    rig.run(19)
    rig.left = True
    rig.step()
    for _ in range(5):
      d = filled(rig.pa)
      self.assertEqual((d['state'], d['endReason'], d['side'], d['startBlock'], d['passCount']), ('off', 'oppositeBlinker', LEFT, Block.BLINKER, 1))
      self.assertEqual((d['aPass'], d['leadLift'], d['modelLift'], d['laneChangeStarted']), (0.0, False, False, False))
      rig.step()

  def test_a_hold_on_a_car_failing_a_hard_line_shows_in_the_envelope_mask(self):
    rig = self.rig
    rig.signal()
    rig.run(30)
    rig.l1 = lead(float(rig.l1.dRel), rig.v, a_lead=-2.0, y_rel=1.2)   # differs sideways only, and is braking
    rig.step()
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['leadLift']), ('follow', False))
    self.assertEqual(d['envelopeFail'], Env.A_LEAD | Env.MISMATCH | Env.DANGER)
    self.assertAlmostEqual(d['mismatchS'], 0.05, places=6)

  def test_envelope_and_model_masks(self):
    rig = self.rig
    rig.signal()
    rig.run(20)
    rig.model_stop = True
    rig.l1 = lead(float(rig.l1.dRel), rig.v, a_lead=-0.8)
    rig.step()
    d = filled(rig.pa)
    self.assertEqual((d['state'], d['endReason']), ('off', 'envALead'))
    self.assertEqual(d['envelopeFail'], Env.A_LEAD)
    self.assertEqual(d['modelFail'], ModelFail.SHOULD_STOP)
    self.assertAlmostEqual(d['aLeadK'], -0.8, places=6)

  def test_lane_change_latch(self):
    rig = self.rig
    rig.signal()
    rig.lc_state, rig.lc_dir = helpers.LC_STARTING, LEFT
    rig.step()
    self.assertTrue(filled(rig.pa)['laneChangeStarted'])


class TestFillNeverRaises(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)

  def test_numpy_values_everywhere(self):
    pa = self.rig.pa
    pa._a_pass = np.float32(0.4)
    pa._fade = np.float64(0.5)
    pa._tm_gap = np.float32(1.9)
    pa._tm_env_fail = np.int64(3)
    pa._pass_count = np.int32(2)
    pa._latch = np.bool_(True)
    pa._tm_lead_val = np.float64(0.4)
    d = filled(pa, a_cruise=np.float32(0.9))
    self.assertEqual((d['envelopeFail'], d['passCount'], d['laneChangeStarted'], d['leadLift']), (3, 2, True, True))
    self.assertFalse(pa._faulted)

  def test_no_planner_object(self):
    msg = custom.LongitudinalPlanSP.new_message()
    self.rig.pa.fill(msg)
    self.assertTrue(math.isnan(msg.passAccel.cruiseRequest))
    self.assertFalse(msg.passAccel.leadLiftWon)
    self.assertFalse(self.rig.pa._faulted)

  def test_a_planner_without_the_attribute(self):
    msg = custom.LongitudinalPlanSP.new_message()
    self.rig.pa.fill(msg, NS())
    self.assertTrue(math.isnan(msg.passAccel.cruiseRequest))
    self.assertFalse(self.rig.pa._faulted)

  def test_a_value_capnp_refuses_faults_and_writes_fault(self):
    pa = self.rig.pa
    pa._pass_count = -1   # UInt32
    msg = custom.LongitudinalPlanSP.new_message()
    with quiet_faults() as faults:
      pa.fill(msg, NS(a_cruise=1.0))
      self.assertEqual(faults.exceptions, 1)
    self.assertEqual(msg.passAccel.state.raw, State.FAULT)
    self.assertTrue(pa._faulted)
    a = np.float64(0.0)
    self.rig.pa._lead_out = 0.4
    self.assertIs(pa.lift_lead(a), a)
    rec = self.rig.step()
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertEqual(filled(pa)['state'], 'fault')

  def test_a_planner_attribute_that_cannot_be_a_number(self):
    msg = custom.LongitudinalPlanSP.new_message()
    with quiet_faults():
      self.rig.pa.fill(msg, NS(a_cruise="x"))
    self.assertEqual(msg.passAccel.state.raw, State.FAULT)
    self.assertTrue(self.rig.pa._faulted)

  def test_a_struct_that_raises_on_every_write(self):
    class Bad:
      def __setattr__(self, name, value):
        raise RuntimeError("no")
    with quiet_faults() as faults:
      self.rig.pa.fill(NS(passAccel=Bad()), NS(a_cruise=1.0))
      self.assertEqual(faults.exceptions, 1)
    self.assertTrue(self.rig.pa._faulted)

  def test_a_schema_without_the_field_faults_and_does_not_raise(self):
    # a tree whose custom.capnp is older than its planner code: LongitudinalPlanSP has no passAccel. fill() is handed
    # the whole LongitudinalPlanSP and reads the field inside its own try
    class OldPlanSP:
      __slots__ = ('stopAssist',)
    old = OldPlanSP()
    with self.assertRaises(AttributeError):
      old.passAccel  # noqa: B018
    with quiet_faults() as faults:
      self.rig.pa.fill(old, NS(a_cruise=1.0))
      self.assertEqual(faults.exceptions, 1)
    self.assertTrue(self.rig.pa._faulted)
    self.assertEqual(self.rig.pa.state, State.FAULT)
    rec = self.rig.step()
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])

  def test_a_plan_object_that_raises_on_any_read(self):
    class Boom:
      def __getattr__(self, name):
        raise RuntimeError("boom")
    with quiet_faults():
      self.rig.pa.fill(Boom(), NS(a_cruise=1.0))
      self.rig.pa.fill(None, None)
      self.rig.pa.fill(object())
    self.assertTrue(self.rig.pa._faulted)

  def test_the_real_message_is_what_the_planner_hands_over(self):
    # the sunnypilot planner calls fill(longitudinalPlanSP, self): the struct of a new longitudinalPlanSP event
    event = messaging.new_message('longitudinalPlanSP')
    self.rig.pa.fill(event.longitudinalPlanSP, NS(a_cruise=0.7))
    self.assertFalse(self.rig.pa._faulted)
    self.assertEqual(event.longitudinalPlanSP.passAccel.state.raw, State.FOLLOW)
    self.assertAlmostEqual(event.longitudinalPlanSP.passAccel.cruiseRequest, 0.7, places=6)

  def test_non_finite_floats_serialise(self):
    pa = self.rig.pa
    pa._tm_plan_min = math.nan
    pa._tm_g_eq = math.inf
    d = filled(pa)
    self.assertTrue(math.isnan(d['planMinAccel']))
    self.assertFalse(pa._faulted)
