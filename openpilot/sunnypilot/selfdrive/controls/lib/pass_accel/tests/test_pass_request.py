"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the pass request (design v4 section 4: start value, both rates, the three tops, the fade, the
# ceiling), the lead lift (section 5) and the model lift with each of its conditions (section 6).
# unittest.TestCase, setUp only, fake params only.
import math
import unittest

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import (
  Env, Lead, ModelFail, State, envelope, fade_factor, follow_ceiling, g_reference, guard_mask, lead_envelope,
  model_fail_mask, next_request, pass_top, plan_min_accel,
)
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import MPH, NO_LEAD, T_IDXS, Rig, lead


class TestTop(unittest.TestCase):
  def test_the_three_tops_of_the_design(self):
    self.assertAlmostEqual(pass_top(30.0 + 2.0 * MPH, 30.0), 0.27, places=2)   # 2 mph of room
    self.assertAlmostEqual(pass_top(30.0 + 3.0 * MPH, 30.0), 0.40, places=2)   # 3 mph
    self.assertEqual(pass_top(30.0 + 3.8 * MPH, 30.0), 0.5)                    # 3.7 mph or more
    self.assertEqual(pass_top(30.0 + 20.0 * MPH, 30.0), 0.5)

  def test_never_below_zero(self):
    self.assertEqual(pass_top(30.0, 30.0), 0.0)
    self.assertEqual(pass_top(25.0, 30.0), 0.0)

  def test_gain_is_toyotas_0_3_per_m_s(self):
    self.assertAlmostEqual(pass_top(31.0, 30.0), 0.3, places=9)
    self.assertEqual((C.TOP_GAIN, C.A_TOP), (0.3, 0.5))


class TestRequestStep(unittest.TestCase):
  def test_rises_0_5_per_second_below_zero(self):
    self.assertAlmostEqual(next_request(-0.2, 0.05, 0.5, clear=False), -0.175, places=9)

  def test_rises_0_3_per_second_at_or_above_zero(self):
    self.assertAlmostEqual(next_request(0.0, 0.05, 0.5, clear=False), 0.015, places=9)
    self.assertAlmostEqual(next_request(0.2, 0.05, 0.5, clear=False), 0.215, places=9)

  def test_rises_0_5_per_second_in_clear_throughout(self):
    self.assertAlmostEqual(next_request(0.2, 0.05, 0.5, clear=True), 0.225, places=9)
    self.assertAlmostEqual(next_request(-0.2, 0.05, 0.5, clear=True), -0.175, places=9)

  def test_stops_at_the_ceiling(self):
    self.assertEqual(next_request(0.49, 0.05, 0.5, clear=False), 0.5)

  def test_drops_to_the_ceiling_at_once(self):
    self.assertEqual(next_request(0.5, 0.05, 0.1, clear=False), 0.1)
    self.assertEqual(next_request(0.5, 0.05, -0.2, clear=True), -0.2)

  def test_frozen_may_only_drop(self):
    self.assertEqual(next_request(0.3, 0.05, 0.5, clear=False, rise=False), 0.3)
    self.assertEqual(next_request(0.3, 0.05, 0.2, clear=False, rise=False), 0.2)

  def test_rates_are_the_designs(self):
    self.assertEqual((C.RISE_NEG, C.RISE_POS, C.RISE_CLEAR, C.END_RAMP, C.END_MAX_S, C.A_START_MIN), (0.5, 0.3, 0.5, 1.0, 0.8, -0.3))


class TestCeilingAndFade(unittest.TestCase):
  def test_full_fade_is_the_top(self):
    self.assertEqual(follow_ceiling(0.5, 0.1, 1.0), 0.5)

  def test_faded_out_equals_the_solvers_own_request(self):
    # never 0.0 held against a negative solver request
    self.assertEqual(follow_ceiling(0.5, -0.2, 0.0), -0.2)
    self.assertEqual(follow_ceiling(0.5, 0.1, 0.0), 0.1)

  def test_half_fade_is_halfway(self):
    self.assertAlmostEqual(follow_ceiling(0.5, -0.1, 0.5), 0.2, places=9)

  def test_top_at_or_below_the_solver_is_the_top(self):
    self.assertEqual(follow_ceiling(0.3, 0.8, 0.0), 0.3)
    self.assertEqual(follow_ceiling(0.3, 0.3, 0.2), 0.3)

  def test_budget_factor(self):
    g_ref = 2.0
    self.assertEqual(fade_factor(2.0, g_ref, 0.0), 1.0)
    self.assertAlmostEqual(fade_factor(g_ref - 0.35 + 0.15, g_ref, 0.0), 1.0, places=9)
    self.assertAlmostEqual(fade_factor(g_ref - 0.35 + 0.075, g_ref, 0.0), 0.5, places=6)
    self.assertEqual(fade_factor(g_ref - 0.35, g_ref, 0.0), 0.0)
    self.assertEqual(fade_factor(g_ref - 0.40, g_ref, 0.0), 0.0)

  def test_closing_factor(self):
    self.assertEqual(fade_factor(2.0, 2.0, 1.5), 1.0)
    self.assertAlmostEqual(fade_factor(2.0, 2.0, 1.75), 0.5, places=9)
    self.assertEqual(fade_factor(2.0, 2.0, 2.0), 0.0)
    self.assertEqual(fade_factor(2.0, 2.0, 2.5), 0.0)

  def test_the_lower_factor_counts(self):
    self.assertAlmostEqual(fade_factor(2.0 - 0.35 + 0.075, 2.0, 1.9), 0.2, places=6)
    self.assertAlmostEqual(fade_factor(2.0 - 0.35 + 0.03, 2.0, 1.75), 0.2, places=6)

  def test_numbers_are_the_designs(self):
    self.assertEqual((C.BUDGET, C.FADE_W, C.BUDGET_PAST, C.ENV_CLOSING_MAX, C.CLOSING_FADE_W, C.GEQ_CLOSING_DIV),
                     (0.35, 0.15, 0.07, 2.0, 0.5, 3.5))
    self.assertEqual((C.ENV_GAP_MIN, C.ENV_A_LEAD_MIN, C.G_REF_START_MIN, C.SOLVER_MIN, C.PLAN_MIN, C.PLAN_MIN_T),
                     (1.25, -0.5, 1.40, -0.3, -0.6, 2.0))


class TestEnvelope(unittest.TestCase):
  def test_one_lead(self):
    gap, closing, g_eq, fail = lead_envelope(Lead(60.0, 28.0, 0.0, 0.0, True), 30.0)
    self.assertAlmostEqual(gap, 2.0)
    self.assertAlmostEqual(closing, 2.0)
    self.assertAlmostEqual(g_eq, 2.0 - 2.0 / 3.5)
    self.assertEqual(fail, 0)

  def test_a_faster_lead_has_no_closing_speed(self):
    gap, closing, g_eq, fail = lead_envelope(Lead(60.0, 33.0, 0.0, 0.0, True), 30.0)
    self.assertEqual((closing, g_eq, fail), (0.0, gap, 0))

  def test_each_hard_line(self):
    self.assertEqual(lead_envelope(Lead(37.4, 30.0, 0.0, 0.0, True), 30.0)[3], Env.GAP)
    self.assertEqual(lead_envelope(Lead(37.6, 30.0, 0.0, 0.0, True), 30.0)[3], 0)
    self.assertEqual(lead_envelope(Lead(60.0, 30.0, -0.5, 0.0, True), 30.0)[3], Env.A_LEAD)
    self.assertEqual(lead_envelope(Lead(60.0, 30.0, -0.49, 0.0, True), 30.0)[3], 0)
    self.assertEqual(lead_envelope(Lead(90.0, 27.9, 0.0, 0.0, True), 30.0)[3], Env.CLOSING)

  def test_non_finite_values_fail_every_line_they_touch(self):
    self.assertTrue(lead_envelope(Lead(math.nan, 30.0, 0.0, 0.0, True), 30.0)[3] & Env.GAP)
    self.assertTrue(lead_envelope(Lead(60.0, 30.0, math.nan, 0.0, True), 30.0)[3] & Env.A_LEAD)

  def test_the_worse_of_two_leads_counts(self):
    l1 = Lead(60.0, 30.0, 0.0, 0.0, True)
    l2 = Lead(50.0, 29.0, -0.2, 0.0, True)
    gap, closing, g_eq, a_lead, fail = envelope(l1, l2, 30.0)
    self.assertAlmostEqual(gap, 50.0 / 30.0)
    self.assertAlmostEqual(closing, 1.0)
    self.assertAlmostEqual(g_eq, 50.0 / 30.0 - 1.0 / 3.5)
    self.assertAlmostEqual(a_lead, -0.2)
    self.assertEqual(fail, 0)

  def test_a_line_failing_only_on_lead_two_is_marked(self):
    l1 = Lead(60.0, 30.0, 0.0, 0.0, True)
    self.assertEqual(envelope(l1, Lead(60.0, 30.0, -0.8, 0.0, True), 30.0)[4], Env.A_LEAD | Env.LEAD_TWO)
    self.assertEqual(envelope(l1, None, 30.0)[4], 0)

  def test_reference(self):
    self.assertAlmostEqual(g_reference(2.5, 1.75, 30.0), 1.95)   # the planner's steady gap T + 6 / v0
    self.assertAlmostEqual(g_reference(1.6, 1.75, 30.0), 1.6)    # or the gap at the signal when that is lower


class TestSolverGuards(unittest.TestCase):
  def setUp(self):
    self.t = np.asarray(C.MPC_T_IDXS)

  def test_grid_is_the_solvers(self):
    self.assertEqual(len(C.MPC_T_IDXS), 13)
    self.assertEqual((C.MPC_T_IDXS[0], C.MPC_T_IDXS[-1]), (0.0, 10.0))
    self.assertAlmostEqual(C.MPC_T_IDXS[5], 10.0 * (5 / 12) ** 2)
    self.assertLess(C.MPC_T_IDXS[5], 2.0)
    self.assertGreater(C.MPC_T_IDXS[6], 2.0)

  def test_lowest_value_over_the_first_2_s(self):
    a = np.zeros(13)
    a[3] = -0.4
    self.assertEqual(plan_min_accel(a), -0.4)

  def test_values_after_2_s_do_not_count(self):
    a = np.zeros(13)
    a[7:] = -2.0
    self.assertEqual(plan_min_accel(a), 0.0)

  def test_the_plan_value_at_2_s_itself_counts(self):
    a = np.zeros(13)
    a[6] = -1.0   # the grid point at 2.5 s: the plan passes -0.345 at 2.0 s on its way there
    t5, t6 = C.MPC_T_IDXS[5], C.MPC_T_IDXS[6]
    self.assertAlmostEqual(plan_min_accel(a), -1.0 * (2.0 - t5) / (t6 - t5), places=9)

  def test_a_bad_plan_is_nan(self):
    a = np.zeros(13)
    a[11] = math.nan
    self.assertTrue(math.isnan(plan_min_accel(a)))
    a[11] = math.inf
    self.assertTrue(math.isnan(plan_min_accel(a)))
    self.assertTrue(math.isnan(plan_min_accel(np.zeros(12))))
    self.assertTrue(math.isnan(plan_min_accel([])))

  def test_guards(self):
    self.assertEqual(guard_mask(-0.3, -0.6, 30.0, 30.0), 0)
    self.assertEqual(guard_mask(-0.31, 0.0, 30.0, 30.0), Env.SOLVER_REQUEST)
    self.assertEqual(guard_mask(0.0, -0.61, 30.0, 30.0), Env.PLAN_BRAKING)
    self.assertEqual(guard_mask(0.0, 0.0, 28.9, 30.0), Env.PLAN_UNSOUND)
    self.assertEqual(guard_mask(0.0, 0.0, 31.0, 30.0), 0)
    self.assertEqual(guard_mask(0.0, math.nan, 30.0, 30.0), Env.PLAN_UNSOUND)
    self.assertEqual(guard_mask(math.nan, 0.0, math.nan, 30.0), Env.SOLVER_REQUEST | Env.PLAN_UNSOUND)


class TestRequestInThePass(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()

  def test_start_value_is_the_previous_output(self):
    self.rig.prev_out = 0.2
    rec = self.rig.signal()
    self.assertAlmostEqual(rec['a_pass'], 0.2, places=9)
    self.assertTrue(rec['lead_lift'])            # applied on the edge cycle: the solver asks 0.0
    self.assertAlmostEqual(rec['mpc'], 0.2, places=9)

  def test_start_value_is_limited_to_minus_0_3(self):
    self.rig.prev_out = -0.3
    self.rig.a_mpc = -0.3
    rec = self.rig.signal()
    self.assertEqual(rec['a_pass'], -0.3)
    self.assertFalse(rec['lead_lift'])           # not higher than the solver's request

  def test_start_value_is_limited_to_the_top_at_once(self):
    self.rig.set_room_mph(3.0)
    self.rig.prev_out = 0.9
    rec = self.rig.signal()
    self.assertAlmostEqual(rec['a_pass'], 0.3 * 3.0 * MPH, places=4)

  def test_cancels_mild_braking_at_0_5_then_rises_at_0_3(self):
    self.rig.prev_out = -0.2
    self.rig.a_mpc = -0.25
    rec = self.rig.signal()
    self.assertEqual(rec['a_pass'], -0.2)
    prev = rec['a_pass']
    for _ in range(30):
      rec = self.rig.step()
      rate = (rec['a_pass'] - prev) / 0.05
      self.assertAlmostEqual(rate, 0.5 if prev < 0.0 else 0.3, places=6)
      prev = rec['a_pass']
    self.assertGreater(prev, 0.2)

  def test_reaches_the_0_5_top_in_about_1_7_s_from_zero(self):
    self.rig.signal()
    rec = self.rig.until(lambda r: r['a_pass'] >= 0.5 - 1e-9, 60)
    self.assertAlmostEqual((rec['t'] - self.rig.pa._t0) / 1e9, 0.5 / 0.3, delta=0.06)
    for _ in range(20):
      self.assertLessEqual(self.rig.step()['a_pass'], 0.5)

  def test_top_follows_the_room(self):
    self.rig.set_room_mph(2.5)
    self.rig.signal()
    self.rig.run(40)
    self.assertAlmostEqual(self.rig.pa.a_pass, 0.3 * 2.5 * MPH, places=4)
    self.rig.set_room_mph(1.0)   # the request drops to the new top at once
    self.assertAlmostEqual(self.rig.step()['a_pass'], 0.3 * 1.0 * MPH, places=4)

  def test_the_fade_scales_the_lift_through_the_ceiling(self):
    self.rig.signal()
    self.rig.run(40)
    v = self.rig.v
    g_ref = 1.75 + 6.0 / v
    self.rig.a_mpc = -0.1
    g = g_ref
    while g > g_ref - 0.2:
      g -= 0.1
      self.rig.l1 = lead(g * v, v)
      self.rig.step()
    self.rig.l1 = lead((g_ref - 0.35 + 0.075) * v, v)
    rec = self.rig.step()
    self.assertAlmostEqual(rec['fade'], 0.5, places=3)
    self.assertAlmostEqual(rec['a_pass'], -0.1 + 0.5 * (0.5 - -0.1), places=3)
    self.assertTrue(rec['lead_lift'])
    self.rig.l1 = lead((g_ref - 0.36) * v, v)
    rec = self.rig.step()
    self.assertEqual(rec['fade'], 0.0)
    self.assertAlmostEqual(rec['a_pass'], -0.1, places=9)   # the solver's own request, not 0.0
    self.assertFalse(rec['lead_lift'])
    self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_the_request_rises_again_slowly_when_the_fade_returns(self):
    self.rig.signal()
    self.rig.run(40)
    v = self.rig.v
    g_ref = 1.75 + 6.0 / v
    steady = self.rig.l1
    g = g_ref
    while g > g_ref - 0.3:
      g -= 0.1
      self.rig.l1 = lead(g * v, v)
      self.rig.step()
    self.rig.l1 = lead((g_ref - 0.36) * v, v)
    self.assertAlmostEqual(self.rig.step()['a_pass'], 0.0, places=9)
    self.rig.l1 = lead((g_ref - 0.26) * v, v)
    self.rig.step()
    self.rig.l1 = lead((g_ref - 0.13) * v, v)
    self.rig.step()
    self.rig.l1 = steady
    rec = self.rig.step()
    self.assertLess(rec['a_pass'], 0.05)   # 0.3 per second, no step back to 0.5

  def test_clear_rises_at_0_5_per_second(self):
    self.rig.set_room_mph(10.0)
    self.rig.signal()
    self.rig.run(5)
    self.rig.l1 = NO_LEAD
    rec = self.rig.until(lambda r: r['state'] == State.CLEAR, 10)
    prev = rec['a_pass']
    rec = self.rig.step()
    self.assertAlmostEqual((rec['a_pass'] - prev) / 0.05, 0.5, places=6)

  def test_request_is_zero_when_no_pass_runs(self):
    self.rig.run(50)
    self.assertEqual(self.rig.pa.a_pass, 0.0)


class TestLeadLift(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)

  def test_replaces_the_solver_request_when_higher(self):
    rec = self.rig.step()
    self.assertTrue(rec['lead_lift'])
    self.assertEqual(rec['mpc'], 0.5)
    self.assertIs(type(rec['mpc']), float)

  def test_unchanged_object_when_the_solver_asks_more(self):
    self.rig.a_mpc = 0.8
    rec = self.rig.step()
    self.assertFalse(rec['lead_lift'])
    self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_unchanged_when_equal(self):
    self.rig.a_mpc = 0.5
    rec = self.rig.step()
    self.assertIs(rec['mpc'], rec['in_mpc'])

  def test_cancels_mild_braking_down_to_minus_0_3(self):
    self.rig.a_mpc = -0.3
    rec = self.rig.step()
    self.assertTrue(rec['lead_lift'])
    self.assertEqual(rec['mpc'], 0.5)

  def test_never_above_the_0_5_cap(self):
    for _ in range(40):
      rec = self.rig.step()
      self.assertLessEqual(rec['mpc'], 0.5)

  def test_a_decision_is_applied_once(self):
    self.rig.step()
    again = np.float64(0.0)
    self.assertIs(self.rig.pa.lift_lead(again), again)   # a second call in the same cycle has nothing to apply
    self.assertIs(self.rig.pa.lift_model(again), again)


class TestModelLift(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)   # request 0.5; the model asks 0.05

  def lifted(self) -> dict:
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    return rec

  def test_limited_to_the_model_plus_0_3(self):
    rec = self.lifted()
    self.assertTrue(rec['model_lift'])
    self.assertAlmostEqual(rec['e2e'], 0.05 + 0.3, places=6)

  def test_a_model_holding_at_zero_gives_at_most_0_3(self):
    self.rig.a_model = 0.0
    self.assertAlmostEqual(self.lifted()['e2e'], 0.3, places=6)

  def test_the_pass_request_when_that_is_lower(self):
    self.rig.a_model = 0.3
    self.assertAlmostEqual(self.lifted()['e2e'], 0.5, places=6)

  def test_never_adds_to_acceleration_boost(self):
    # the lift is applied after the boost: a boosted request above the lifted value comes back unchanged
    self.rig.a_model = 0.1
    self.rig.a_e2e = 0.45   # 0.1 + a 0.35 boost; the lift would give min(0.5, 0.1 + 0.3) = 0.4
    rec = self.lifted()
    self.assertFalse(rec['model_lift'])
    self.assertIs(rec['e2e'], rec['in_e2e'])
    self.rig.a_e2e = 0.3
    rec = self.lifted()
    self.assertAlmostEqual(rec['e2e'], 0.4, places=6)   # not 0.3 + anything

  def test_raw_includes_the_curve_offset(self):
    self.rig.a_model = 0.0
    self.rig.curve_offset = 0.0
    self.assertAlmostEqual(model_fail_mask(-0.1 + -0.2, False, False, True, 0.05, -0.2, 0.0, 30.0), ModelFail.RAW | ModelFail.CURVE_OFFSET)

  def test_model_braking_more_than_0_2(self):
    self.rig.a_model = -0.21
    rec = self.lifted()
    self.assertFalse(rec['model_lift'])
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.RAW)
    self.rig.a_model = -0.19
    rec = self.lifted()
    self.assertTrue(rec['model_lift'])
    self.assertAlmostEqual(rec['e2e'], 0.11, places=5)

  def test_model_should_stop(self):
    self.rig.model_stop = True
    self.assertFalse(self.lifted()['model_lift'])
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.SHOULD_STOP)

  def test_model_plans_a_stop(self):
    v = self.rig.v
    a = v * v / (2.0 * 90.0)
    t_stop = v / a
    self.rig.plan = (np.where(T_IDXS < t_stop, v * T_IDXS - 0.5 * a * T_IDXS ** 2, 90.0), np.where(T_IDXS < t_stop, v - a * T_IDXS, 0.0))
    rec = self.lifted()
    self.assertFalse(rec['model_lift'])
    self.assertTrue(self.rig.pa._tm_model_fail & ModelFail.PLANNED_STOP)

  def test_plan_slowing_more_than_1_m_s_closes_the_gate_through_the_filter(self):
    v = self.rig.v
    speeds = np.linspace(v, v - 6.0, len(T_IDXS))   # average about 3 m/s below the current speed... along the path
    xs = np.concatenate(([0.0], np.cumsum(0.5 * (speeds[1:] + speeds[:-1]) * np.diff(T_IDXS))))
    self.rig.plan = (xs, speeds)
    rec = self.lifted()
    self.assertTrue(rec['model_lift'])   # the 0.3 s filter has not crossed -1 m/s on the first frame
    rec = self.rig.until(lambda r: not r['model_lift'], 12)
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.PLAN_AHEAD)
    self.rig.plan = None
    rec = self.rig.until(lambda r: r['model_lift'], 12)
    self.assertEqual(self.rig.pa._tm_model_fail, 0)

  def test_an_empty_plan_leaves_the_gate_open(self):
    self.rig.plan = ([], [])
    rec = self.lifted()
    self.assertTrue(rec['model_lift'])

  def test_a_bad_plan_closes_the_gate_and_is_no_hard_end(self):
    v = self.rig.v
    speeds = np.full(len(T_IDXS), v)
    speeds[7] = math.nan
    self.rig.plan = (v * T_IDXS, speeds)
    rec = self.lifted()
    self.assertFalse(rec['model_lift'])
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.PLAN_AHEAD)
    self.assertFalse(self.rig.pa._faulted)

  def test_brake_press_probability(self):
    self.rig.brake_probs = [0.0, 0.3, 0.0, 0.0, 0.0, 0.0]
    self.assertFalse(self.lifted()['model_lift'])
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.BRAKE_PROB)
    self.rig.brake_probs = [0.9, 0.29, 0.9, 0.9, 0.9, 0.9]   # index 1 only
    self.assertTrue(self.lifted()['model_lift'])

  def test_a_short_probability_list_closes_the_gate_and_does_not_raise(self):
    for probs in ([], [0.0]):
      self.rig.brake_probs = probs
      rec = self.lifted()
      self.assertFalse(rec['model_lift'])
      self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.BRAKE_PROB)
    self.assertFalse(self.rig.pa._faulted)

  def test_curve_offset_active(self):
    self.rig.curve_offset = -0.05
    self.rig.a_model = 0.1
    self.assertFalse(self.lifted()['model_lift'])
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.CURVE_OFFSET)

  def test_lateral_acceleration(self):
    self.rig.curvature = 1.5 / self.rig.v ** 2 * 1.01
    self.assertFalse(self.lifted()['model_lift'])
    self.assertEqual(self.rig.pa._tm_model_fail, ModelFail.LAT_ACCEL)
    self.rig.curvature = -1.5 / self.rig.v ** 2 * 0.98
    self.assertTrue(self.lifted()['model_lift'])

  def test_the_lead_lift_does_not_need_the_model_conditions(self):
    self.rig.model_stop = True
    rec = self.lifted()
    self.assertTrue(rec['lead_lift'])
    self.assertFalse(rec['model_lift'])

  def test_acts_in_clear(self):
    self.rig.l1 = NO_LEAD
    rec = self.rig.until(lambda r: r['state'] == State.CLEAR, 10)
    self.assertFalse(rec['lead_lift'])
    self.assertTrue(rec['model_lift'])
    self.assertAlmostEqual(rec['e2e'], 0.35, places=6)

  def test_each_condition_is_false_for_a_missing_or_non_finite_value(self):
    ok = {'raw': 0.0, 'model_stop': False, 'stop_planned': False, 'plan_ok': True, 'brake_prob': 0.05, 'curve_offset': 0.0, 'curvature': 0.0, 'v_ego': 30.0}
    self.assertEqual(model_fail_mask(**ok), 0)
    self.assertEqual(model_fail_mask(**(ok | {'raw': math.nan})), ModelFail.RAW)
    self.assertEqual(model_fail_mask(**(ok | {'model_stop': None})), ModelFail.SHOULD_STOP)
    self.assertEqual(model_fail_mask(**(ok | {'stop_planned': None})), ModelFail.PLANNED_STOP)
    self.assertEqual(model_fail_mask(**(ok | {'plan_ok': None})), ModelFail.PLAN_AHEAD)
    self.assertEqual(model_fail_mask(**(ok | {'brake_prob': None})), ModelFail.BRAKE_PROB)
    self.assertEqual(model_fail_mask(**(ok | {'brake_prob': math.nan})), ModelFail.BRAKE_PROB)
    self.assertEqual(model_fail_mask(**(ok | {'curve_offset': math.nan})), ModelFail.CURVE_OFFSET)
    self.assertEqual(model_fail_mask(**(ok | {'curvature': math.nan})), ModelFail.LAT_ACCEL)
    self.assertEqual(model_fail_mask(**(ok | {'v_ego': math.inf})), ModelFail.LAT_ACCEL)
    self.assertEqual((C.MODEL_PLUS, C.MODEL_RAW_MIN, C.MODEL_BRAKE_PROB, C.MODEL_LAT_ACCEL, C.MODEL_PLAN_SLOW, C.MODEL_PLAN_RC),
                     (0.3, -0.2, 0.3, 1.5, -1.0, 0.3))
