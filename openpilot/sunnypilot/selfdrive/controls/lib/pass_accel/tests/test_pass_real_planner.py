"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the real planner with the REAL acados solver, closed loop (sim_harness.py), with the feature's
# real code in its real place. This module needs the compiled solver: it runs on the comma and in the Mac gate's built
# tree, and fails at import on a plain Mac checkout (on purpose: no skips). It holds
#  - the numbers pass_accel/constants.py copies from long_mpc (it may not import long_mpc itself), pinned,
#  - the pass/fail cases of design v4 section 9: the shape; a lead braking at 3 m/s2 to a stop loses at most 1.5 m
#    against the feature off; a signal held 10 s behind a steady lead brakes no harder than -0.4 m/s2 afterwards;
#    the same two while catching the lead,
#  - a lead replaced by a slower, closer car; the set speed is never exceeded; Aggressive, Standard and Relaxed,
#  - switch off and a right signal (shadow) are bit-identical to a planner without the feature: the car's motion, the
#    planner's outputs, both published messages (longitudinalPlanSP without passAccel, longitudinalPlan with its
#    source) and the solver's carried state (x0, a_prev), frame by frame.
# A run is cached per scenario for the life of the process (the on-device gate has one time budget for everything): see
# sim(). unittest.TestCase, setUp only; every planner is built inside OpenpilotPrefix with fake params (sim_harness.run).
import unittest
from dataclasses import astuple, replace

import numpy as np

import openpilot.selfdrive.controls.lib.longitudinal_planner as LP
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import pass_accel as module
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import Block, State
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.sim_harness import MPH, PUBLISHED, Scenario, at, margin, run

_RUNS: dict = {}
IDENTITY_KEYS = ('cmd', 'v', 'x', 'a', 'a_cruise', 'should_stop', 'fcw', 'd')
PASS = {'sig_off': 99.0, 'lc_started': 1.5, 'lead_gone': 2.5, 'lc_done': 4.0}   # a clean left pass


def sim(**kw) -> dict:
  """The run of a scenario, simulated once. The key is the whole Scenario without `record`: a default that is spelled out
  is the same scenario, and a recorded run is the same run with 'published' filled in, so it also answers a call
  without `record` (a recorded call after an unrecorded one simulates again and replaces it)."""
  sc = Scenario(**kw)
  key = astuple(replace(sc, record=False))
  r = _RUNS.get(key)
  if r is None or (sc.record and not r['published']):
    r = _RUNS[key] = run(sc)
  return r


class TestPinnedToTheSolver(unittest.TestCase):
  def test_time_grid(self):
    self.assertEqual(len(long_mpc.T_IDXS), len(C.MPC_T_IDXS))
    for ours, theirs in zip(C.MPC_T_IDXS, long_mpc.T_IDXS, strict=True):
      self.assertAlmostEqual(ours, float(theirs), places=12)

  def test_following_gaps(self):
    p = log.LongitudinalPersonality
    for personality in (p.aggressive, p.standard, p.relaxed):
      self.assertEqual(C.T_FOLLOW[int(personality)], long_mpc.get_T_FOLLOW(personality))
    self.assertEqual(len(C.T_FOLLOW), len(p.schema.enumerants))

  def test_stop_distance(self):
    self.assertEqual(C.G_REF_STOP_M, long_mpc.STOP_DISTANCE)

  def test_solver_sources(self):
    self.assertEqual(len(long_mpc.MPC_SOURCES), 2)
    self.assertEqual(int(long_mpc.MPC_SOURCES[1]), module.SOURCE_LEAD1)
    self.assertIs(long_mpc.LongitudinalPlanSource, log.LongitudinalPlan.LongitudinalPlanSource)
    self.assertIs(LP.LongitudinalPlanSource, log.LongitudinalPlan.LongitudinalPlanSource)

  def test_frame_time_and_set_speed_cap(self):
    self.assertEqual(DT_MDL, 0.05)
    self.assertEqual(V_CRUISE_MAX, 145)
    self.assertEqual(module.PARAMS_EVERY_FRAMES, 60)

  def test_the_planner_has_what_the_feature_is_handed(self):
    r = sim(dur=1.0, warm=3.0)
    self.assertFalse(r['faulted'])
    self.assertEqual(r['pass_count'], 1)   # so update() read a real solver object without a fault


class TestShape(unittest.TestCase):
  def setUp(self):
    self.on = sim(**PASS)
    self.off = sim(on=False, **PASS)

  def test_nothing_before_the_signal(self):
    m = self.on['t'] < -1e-9
    for k in IDENTITY_KEYS:
      self.assertTrue(np.array_equal(self.on[k][m], self.off[k][m]), k)
    self.assertTrue(np.all(self.on['state'][m] == State.OFF))

  def test_rising_by_0_2_s(self):
    t, gain = self.on['t'], self.on['cmd'] - self.off['cmd']
    first = t[(t >= 0.0) & (gain >= 0.03)][0]
    self.assertLessEqual(first, 0.2)
    self.assertGreaterEqual(at(self.on, 0.2, 'cmd') - at(self.off, 0.2, 'cmd'), 0.03)
    self.assertEqual(at(self.on, 0.0, 'state'), State.FOLLOW)   # active on the signal's own frame

  def test_slope_is_toyotas(self):
    slope = at(self.on, 1.0, 'cmd') - at(self.on, 0.0, 'cmd')
    self.assertGreaterEqual(slope, 0.25)
    self.assertLessEqual(slope, 0.5)
    self.assertAlmostEqual(slope, 0.3, delta=0.03)
    self.assertLess(abs(at(self.off, 1.0, 'cmd')), 0.05)   # without the feature the planner holds its gap

  def test_top_is_0_5(self):
    m = (self.on['t'] >= 0.0) & (self.on['t'] <= 2.5)
    self.assertLessEqual(self.on['a_pass'].max(), 0.5 + 1e-6)
    self.assertLessEqual(self.on['cmd'][m].max(), 0.5 + 1e-6)
    self.assertGreaterEqual(self.on['cmd'][m].max(), 0.45)

  def test_never_below_the_planner_without_it_while_following(self):
    m = (self.on['t'] >= 0.0) & (self.on['t'] <= 2.0)
    self.assertTrue(np.all(self.on['cmd'][m] >= self.off['cmd'][m] - 1e-6))

  def test_the_car_gains_speed_early(self):
    self.assertGreaterEqual((at(self.on, 3.0, 'v') - at(self.off, 3.0, 'v')) / MPH, 1.0)
    self.assertGreaterEqual((at(self.on, 5.0, 'v') - at(self.off, 5.0, 'v')) / MPH, 1.5)

  def test_one_pass_that_ends_softly(self):
    self.assertEqual(self.on['pass_count'], 1)
    self.assertFalse(self.on['faulted'])
    self.assertEqual(len(self.on['ends']), 1)
    t_end, before, why = self.on['ends'][0]
    self.assertEqual((before, why), ('ending', 'clearCap'))
    self.assertLess(t_end, 6.0)
    states = set(self.on['state'].astype(int))
    self.assertEqual(states, {State.OFF, State.FOLLOW, State.CLEAR, State.ENDING})

  def test_no_step_in_the_command(self):
    # the largest change of the planner's output between two frames, from the signal to the end of the pass
    m = (self.on['t'] >= 0.0) & (self.on['t'] <= self.on['ends'][0][0] + 0.5)
    self.assertLess(np.abs(np.diff(self.on['cmd'][m])).max(), 0.12)

  def test_tops_with_little_room(self):
    for room, top in ((2.0, 0.27), (3.0, 0.40)):
      r = sim(room_mph=room, **PASS)
      self.assertEqual(r['pass_count'], 1)
      self.assertAlmostEqual(C.TOP_GAIN * room * MPH, top, places=2)
      self.assertLessEqual(r['a_pass'].max(), C.TOP_GAIN * room * MPH + 1e-6)
      self.assertGreaterEqual(r['a_pass'].max(), 0.6 * top)
      self.assertLessEqual(r['v'].max(), r['v_set'] + 0.01)

  def test_no_start_with_less_than_2_mph_of_room(self):
    r = sim(room_mph=1.5, dur=4.0, **PASS)
    self.assertEqual(r['pass_count'], 0)
    self.assertEqual(int(at(r, 0.0, 'start_block')), Block.ROOM)
    self.assertFalse(r['lead_lift'].any() or r['model_lift'].any())

  def test_no_start_with_a_car_in_the_blind_spot(self):
    r = sim(blind_spot=(-1.0, 1.0), dur=4.0, **PASS)
    off = sim(on=False, dur=4.0, **PASS)
    self.assertEqual(r['pass_count'], 0)
    self.assertEqual(int(at(r, 0.0, 'start_block')), Block.BLIND_SPOT)
    self.assertTrue(np.array_equal(r['cmd'], off['cmd']))   # and nothing later on the same signal


class TestIdentity(unittest.TestCase):
  def same(self, a: dict, b: dict) -> None:
    """Frame by frame: the columns, both published messages, the plan's source and the solver's carried state."""
    for k in IDENTITY_KEYS:
      self.assertTrue(np.array_equal(a[k], b[k]), k)
    self.assertEqual(len(a['published']), len(a['t']))
    self.assertEqual(len(b['published']), len(a['published']))
    for i, (x, y) in enumerate(zip(a['published'], b['published'], strict=True)):
      for name, p, q in zip(PUBLISHED, x, y, strict=True):
        self.assertEqual(p, q, (i, name))

  def test_switch_off_is_bit_identical_to_a_planner_without_the_feature(self):
    off = sim(on=False, record=True, **PASS)
    ref = sim(hooks=False, record=True, **PASS)
    self.same(off, ref)
    self.assertEqual(off['pass_count'], 0)
    self.assertFalse(off['faulted'])

  def test_switch_off_with_a_braking_lead(self):
    kw = {'personality': 'aggressive', 'v0_mph': 55.0, 'lead_segs': ((1.5, 100.0, -3.0),), 'sig_off': 99.0, 'dur': 15.0, 'record': True}
    off = sim(on=False, **kw)
    ref = sim(hooks=False, **kw)
    self.same(off, ref)

  def test_a_right_signal_changes_nothing_and_is_logged(self):
    right = sim(side='right', record=True, **PASS)
    ref = sim(hooks=False, record=True, **PASS)
    self.same(right, ref)
    self.assertEqual(right['pass_count'], 1)
    active = right['state'] != State.OFF
    self.assertTrue(active.any())
    self.assertTrue(np.all(right['shadow'][active] == 1.0))
    self.assertGreater(right['lead_lift'].sum(), 10)   # what it would have done

  def test_every_compared_item_is_real_and_moves_in_a_left_pass(self):
    # the comparison is not an empty one: the other longitudinalPlanSP fields are there without passAccel, the plan's
    # source changes within the run, and a left pass changes every compared item but the two valid flags
    on = sim(record=True, **PASS)
    ref = sim(hooks=False, record=True, **PASS)
    first = ref['published'][0]
    self.assertEqual(len(first), len(PUBLISHED))
    self.assertNotIn('passAccel', first[0])
    for name in ('stopAssist', 'stopSign', 'smartCruiseControl', 'speedLimit', 'aTarget'):
      self.assertIn(name, first[0])
    self.assertIn('longitudinalPlanSource', first[2])
    self.assertNotIn('solverExecutionTime', first[2])
    self.assertEqual((len(first[5]), len(first[6])), (3 * 8, 13 * 8))
    self.assertEqual({p[4] for p in ref['published']}, {'lead0', 'e2e'})
    differ = {name for x, y in zip(on['published'], ref['published'], strict=True) for name, p, q in zip(PUBLISHED, x, y, strict=True) if p != q}
    self.assertEqual(differ, set(PUBLISHED) - {'longitudinalPlanSP valid', 'longitudinalPlan valid'})
    before = int(np.sum(on['t'] < -1e-9))
    self.assertEqual(on['published'][:before], ref['published'][:before])   # and nothing before the signal


class TestLeadBrakesToAStop(unittest.TestCase):
  """v4 section 9: the lead brakes at 3 m/s2 to a stop during or after the pass; the distance left is within 1.5 m of
  the feature off."""
  LIMIT_M = 1.5

  def loss(self, **kw) -> float:
    on, off = sim(**kw), sim(on=False, **kw)
    self.assertFalse(on['faulted'])
    self.assertEqual(on['pass_count'], 1)
    self.assertGreater(margin(off), 0.0)   # the planner itself stops in time
    self.assertGreater(margin(on), 0.0)
    return margin(off) - margin(on)

  def test_relaxed_70_while_the_request_is_at_its_top(self):
    self.assertLessEqual(self.loss(personality='relaxed', v0_mph=70.0, lead_segs=((2.5, 100.0, -3.0),), sig_off=99.0, dur=17.0), self.LIMIT_M)

  def test_relaxed_55_late_in_a_lane_change(self):
    self.assertLessEqual(self.loss(personality='relaxed', v0_mph=55.0, lead_segs=((4.0, 100.0, -3.0),), sig_off=99.0,
                                   lc_started=1.5, lc_done=99.0, dur=18.0), self.LIMIT_M)

  def test_standard_70_after_the_pass_has_ended(self):
    self.assertLessEqual(self.loss(personality='standard', v0_mph=70.0, lead_segs=((6.0, 100.0, -3.0),), sig_off=99.0, dur=20.0), self.LIMIT_M)

  def test_standard_55_early(self):
    self.assertLessEqual(self.loss(personality='standard', v0_mph=55.0, lead_segs=((1.0, 100.0, -3.0),), sig_off=99.0, dur=15.0), self.LIMIT_M)

  def test_aggressive_55(self):
    self.assertLessEqual(self.loss(personality='aggressive', v0_mph=55.0, lead_segs=((1.5, 100.0, -3.0),), sig_off=99.0, dur=15.0), self.LIMIT_M)

  def test_aggressive_70(self):
    self.assertLessEqual(self.loss(personality='aggressive', v0_mph=70.0, lead_segs=((3.5, 100.0, -3.0),), sig_off=99.0, dur=18.0), self.LIMIT_M)

  def test_the_lead_lift_is_gone_within_a_second_of_the_braking(self):
    for onset, kw in ((2.5, {'personality': 'relaxed', 'v0_mph': 70.0, 'dur': 17.0}), (1.0, {'personality': 'standard', 'v0_mph': 55.0, 'dur': 15.0}),
                      (1.5, {'personality': 'aggressive', 'v0_mph': 55.0, 'dur': 15.0})):
      on = sim(lead_segs=((onset, 100.0, -3.0),), sig_off=99.0, **kw)
      t = on['t']
      self.assertGreater(on['lead_lift'][(t >= 0.2) & (t < onset)].min(), 0.0, kw)   # lifting until the lead brakes
      self.assertLess(t[on['lead_lift'] > 0].max(), onset + 1.0, kw)
      # from then on the planner's output is never above the solver's own request (the model's entry cannot win)
      later = t >= onset + 1.0
      self.assertTrue(np.all(on['cmd'][later] <= np.maximum(on['solver'][later], LP.ACCEL_MIN) + 1e-5), kw)

  def test_a_hard_end_when_the_lead_brakes_early_in_the_pass(self):
    on = sim(personality='standard', v0_mph=55.0, lead_segs=((1.0, 100.0, -3.0),), sig_off=99.0, dur=15.0)
    t_end, before, why = on['ends'][0]
    self.assertEqual(before, 'follow')
    self.assertIn(why, ('envALead', 'solverRequest', 'planBraking'))
    self.assertLess(t_end, 2.0)
    self.assertEqual(at(on, t_end, 'a_pass'), 0.0)
    after = on['t'] >= t_end
    self.assertFalse(on['lead_lift'][after].any() or on['model_lift'][after].any())   # and no restart on the same signal

  def test_while_catching_the_lead(self):
    # gap 2.5 s, closing 1.25 m/s at the signal (a car that came into the lane 1 s before), braking 1.5 s later
    v = 55.0 * MPH
    self.assertLessEqual(self.loss(personality='relaxed', v0_mph=55.0, swap=(-1.0, 2.5 * v + 1.25, 1.25),
                                   swap_segs=((1.5, 100.0, -3.0),), sig_off=99.0, dur=16.0), self.LIMIT_M)


class TestSignalHeld(unittest.TestCase):
  """v4 section 9: the signal held 10 s behind a steady lead; braking afterwards no stronger than -0.4 m/s2."""
  LIMIT = -0.4

  def held(self, **kw) -> dict:
    r = sim(sig_off=10.0, dur=20.0, **kw)
    self.assertFalse(r['faulted'])
    self.assertEqual(r['pass_count'], 1)   # one pass per signal, however long it is held
    m = r['t'] >= 0.0
    self.assertGreaterEqual(r['cmd'][m].min(), self.LIMIT)
    self.assertLessEqual(r['v'].max(), r['v_set'] + 0.01)
    self.assertGreater((r['v'][m].max() - at(r, 0.0, 'v')) / MPH, 0.5)   # it did act
    self.assertLess((r['v'][m].max() - at(r, 0.0, 'v')) / MPH, 3.0)
    return r

  def test_relaxed_55_ends_at_the_4_s_cap(self):
    r = self.held(personality='relaxed', v0_mph=55.0)
    t_end, before, why = r['ends'][0]
    self.assertEqual((before, why), ('ending', 'followCap'))
    self.assertAlmostEqual(t_end, 4.0, delta=0.9)

  def test_standard_70_with_a_lane_change_that_never_finishes(self):
    r = self.held(personality='standard', v0_mph=70.0, lc_started=1.5, lc_done=99.0)
    t_end, _, why = r['ends'][0]
    self.assertEqual(why, 'clearCap')        # 5 s in follow with the latch, then 2 s in clear
    self.assertAlmostEqual(t_end, 7.0, delta=0.9)

  def test_aggressive_70(self):
    r = self.held(personality='aggressive', v0_mph=70.0)
    gap = r['d'] / r['v']
    self.assertGreater(gap[r['t'] >= 0.0].min(), 1.25 - 0.05)   # the raw-gap line of the envelope held

  def test_while_catching_the_lead(self):
    v = 55.0 * MPH
    r = self.held(personality='relaxed', v0_mph=55.0, swap=(-1.0, 2.5 * v + 1.25, 1.25))
    self.assertEqual(len(r['ends']), 1)


class TestOtherCars(unittest.TestCase):
  def test_a_lead_replaced_by_a_slower_closer_car_loses_the_lift_at_once(self):
    kw = {'swap': (1.5, 30.0, 4.0), 'sig_off': 99.0, 'dur': 12.0}
    on, off = sim(**kw), sim(on=False, **kw)
    t = on['t']
    self.assertGreater(on['lead_lift'][(t >= 1.0) & (t < 1.5 - 1e-9)].min(), 0.0)   # lifting up to the swap
    self.assertEqual(on['lead_lift'][t >= 1.5 - 1e-9].max(), 0.0)                   # and never again from its first frame
    self.assertFalse(on['faulted'])
    self.assertGreater(margin(on), 0.0)
    self.assertLessEqual(margin(off) - margin(on), 1.5)
    # the planner brakes for the new car as early as without the feature
    first_on = t[(t >= 1.5) & (on['cmd'] <= -0.3)][0]
    first_off = t[(t >= 1.5) & (off['cmd'] <= -0.3)][0]
    self.assertLessEqual(first_on, first_off + 0.1 + 1e-9)

  def test_a_lead_stepping_sideways_ends_the_lead_lift(self):
    r = sim(lead_y=(1.5, 2.6), sig_off=99.0, dur=8.0)
    t = r['t']
    self.assertGreater(r['lead_lift'][(t >= 1.0) & (t < 1.5 - 1e-9)].min(), 0.0)
    self.assertEqual(r['lead_lift'][t >= 1.5 + C.HOLD_S + 0.05].max(), 0.0)
    self.assertIn(State.CLEAR, set(r['state'][t >= 1.5].astype(int)))
    self.assertFalse(r['faulted'])

  def test_the_set_speed_is_never_exceeded(self):
    for kw in (dict(room_mph=2.0, **PASS), dict(room_mph=3.0, **PASS), dict(**PASS), {'room_mph': 2.0, 'sig_off': 99.0, 'dur': 12.0},
               {'personality': 'aggressive', 'room_mph': 2.5, 'sig_off': 99.0, 'lead_gone': 1.0, 'dur': 14.0}):
      r = sim(**kw)
      self.assertEqual(r['pass_count'], 1)
      self.assertLessEqual(r['v'].max(), r['v_set'] + 0.01, kw)
      lifted = (r['lead_lift'] > 0) | (r['model_lift'] > 0)
      self.assertTrue(np.all(r['v'][lifted] < r['v_set'] - C.TARGET_END_ROOM + 0.02), kw)   # no lift within 0.5 mph of it

  def test_each_personality_runs_one_clean_pass(self):
    for personality, t_follow in (('aggressive', 1.25), ('standard', 1.45), ('relaxed', 1.75)):
      r = sim(personality=personality, **PASS)
      self.assertEqual(r['t_follow'], t_follow)
      self.assertEqual(r['pass_count'], 1, personality)
      self.assertFalse(r['faulted'])
      self.assertEqual(at(r, 0.0, 'state'), State.FOLLOW, personality)
      self.assertGreater(at(r, 1.0, 'cmd'), 0.25, personality)
      self.assertAlmostEqual(at(r, 0.0, 'time_gap'), t_follow + 6.0 / (65.0 * MPH), delta=0.05)
