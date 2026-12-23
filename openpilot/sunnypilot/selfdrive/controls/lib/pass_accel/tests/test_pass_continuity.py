"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): follow -> clear, design v4 section 3.2. `follow` means the car ahead at the signal is still the
# car ahead; the lead lift is off for good on any of the rules here. The continuity test uses no radar track id, so a
# track-id flip on the same car cannot end follow; a sideways step does; one- to five-frame radar blips keep the lift;
# a nearer newcomer suspends it at once; leadTwo on the same car does not fire. unittest.TestCase, setUp only.
import unittest

from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import Clear, End, Env, Lead, State, continuity
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import (
  AGGRESSIVE, DT_NS, LC_OFF, LC_STARTING, LEAD0, LEAD1, LEFT, NO_LEAD, Rig, lead,
)


class _Base(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    rec = self.rig.signal()
    assert rec['state'] == State.FOLLOW
    self.rig.run(40)  # the request is at its 0.5 top: the lead lift shows on every frame
    assert self.rig.step()['lead_lift']
    self.d = float(self.rig.l1.dRel)
    self.v = self.rig.v

  def latch(self):
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, LEFT
    self.rig.step()

  def frames_to_clear(self, limit=20) -> tuple[int, dict]:
    for k in range(1, limit + 1):
      rec = self.rig.step()
      if rec['state'] != State.FOLLOW:
        return k, rec
    raise AssertionError("still in follow")


class TestContinuityFunction(unittest.TestCase):
  def setUp(self):
    self.ref = (0, 50.0, 28.0, 0.2, 29.0)  # radar time ns, dRel, vLead, yRel, vEgo: closing at 1 m/s

  def at(self, dt_s, d, v, y=0.2):
    return continuity(self.ref, Lead(d, v, 0.0, y, True), int(dt_s * 1e9))

  def test_the_same_sample_matches(self):
    self.assertEqual(self.at(0.0, 50.0, 28.0), (True, False))

  def test_range_is_dead_reckoned_with_the_closing_speed(self):
    self.assertEqual(self.at(2.0, 48.0, 28.0), (True, False))    # 50 - 1 m/s x 2 s
    self.assertEqual(self.at(2.0, 42.1, 28.0), (True, False))    # tolerance 4 m + 1 m/s x 2 s = 6 m
    self.assertEqual(self.at(2.0, 41.9, 28.0), (False, True))    # nearer than that: toward danger
    self.assertEqual(self.at(2.0, 54.1, 28.0), (False, False))   # farther: a mismatch, not a danger

  def test_range_tolerance_at_once_is_4_m(self):
    self.assertEqual(self.at(0.0, 46.1, 28.0), (True, False))
    self.assertEqual(self.at(0.0, 45.9, 28.0), (False, True))
    self.assertEqual(self.at(0.0, 54.1, 28.0), (False, False))

  def test_speed_tolerance_grows_1_per_second(self):
    self.assertEqual(self.at(0.0, 50.0, 25.6), (True, False))
    self.assertEqual(self.at(0.0, 50.0, 25.4), (False, True))    # slower by more than 2.5 m/s: toward danger
    self.assertEqual(self.at(0.0, 50.0, 30.6), (False, False))   # faster: a mismatch, not a danger
    self.assertEqual(self.at(1.0, 49.0, 24.6), (True, False))    # 2.5 + 1 x 1 s

  def test_lateral_step_of_more_than_1_m(self):
    self.assertEqual(self.at(0.0, 50.0, 28.0, y=1.1), (True, False))
    self.assertEqual(self.at(0.0, 50.0, 28.0, y=1.3), (False, False))
    self.assertEqual(self.at(0.0, 50.0, 28.0, y=-0.9), (False, False))

  def test_radar_time_going_backwards_counts_as_no_time(self):
    self.assertEqual(self.at(-1.0, 50.0, 28.0), (True, False))
    self.assertEqual(self.at(-1.0, 45.0, 28.0), (False, True))


class TestSameCar(_Base):
  def test_a_steady_lead_never_ends_follow_before_the_cap(self):
    _, rec = self.frames_to_clear(200)
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.FOLLOW_CAP))

  def test_track_id_flips_on_the_same_car_do_not_end_follow(self):
    # radarTrackId is not read at all: the same car under a new id is the same range, speed and lateral position
    for k in range(30):
      self.rig.l1 = lead(self.d + 0.3 * (k % 2), self.v + 0.2 * (k % 3), y_rel=0.1 * (k % 2))
      self.rig.l1.radarTrackId = 1000 + k
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW)
      self.assertTrue(rec['lead_lift'])

  def test_a_lead_drifting_away_is_followed_by_the_dead_reckoning(self):
    d, v_lead = self.d, self.v + 1.5
    for _ in range(30):
      d += (v_lead - self.v) * 0.05
      self.rig.l1 = lead(d, v_lead)
      self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_the_reference_moves_with_each_accepted_sample(self):
    # 0.9 m sideways per frame: each step is inside the 1.0 m tolerance of the sample before it
    for k in range(1, 3):
      self.rig.l1 = lead(self.d, self.v, y_rel=0.9 * k)
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW)
      self.assertTrue(rec['lead_lift'])


class TestBlips(_Base):
  def blip(self, frames: int) -> None:
    keep = self.rig.l1
    a0 = self.rig.pa.a_pass
    self.rig.l1 = NO_LEAD
    for _ in range(frames):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW)
      self.assertTrue(rec['lead_lift'])            # the lift keeps its last value
      self.assertEqual(rec['a_pass'], a0)          # the request is frozen
      self.assertTrue(self.rig.pa._tm_env_fail & Env.MISMATCH)
    self.rig.l1 = keep
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertTrue(rec['lead_lift'])
    self.assertEqual(self.rig.pa._tm_mismatch_s, 0.0)

  def test_one_frame_blip_keeps_the_lift(self):
    self.blip(1)

  def test_two_frame_blip_keeps_the_lift(self):
    self.blip(2)

  def test_three_frame_blip_keeps_the_lift(self):
    self.blip(3)

  def test_four_frame_blip_keeps_the_lift(self):
    self.blip(4)

  def test_five_frame_blip_keeps_the_lift(self):
    self.blip(5)

  def test_no_lead_for_0_3_s_is_clear(self):
    self.rig.l1 = NO_LEAD
    k, rec = self.frames_to_clear()
    self.assertEqual((k, rec['state'], rec['clear']), (6, State.CLEAR, Clear.NO_LEAD))
    self.assertFalse(rec['lead_lift'])

  def test_the_lead_lift_is_off_for_good_after_clear(self):
    self.rig.l1 = NO_LEAD
    self.frames_to_clear()
    self.rig.l1 = lead(self.d, self.v)  # the same car is reported again
    for _ in range(30):
      rec = self.rig.step()
      self.assertIn(rec['state'], (State.CLEAR, State.ENDING))
      self.assertFalse(rec['lead_lift'])

  def test_the_request_is_frozen_below_its_top_during_a_hold(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(10)
    a0 = self.rig.pa.a_pass
    self.assertLess(a0, 0.4)
    self.rig.l1 = NO_LEAD
    for _ in range(5):
      self.assertEqual(self.rig.step()['a_pass'], a0)


class TestNewcomer(_Base):
  def test_a_nearer_car_suspends_the_lift_at_once(self):
    self.rig.l1 = lead(self.d - 15.0, self.v - 1.0)
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)     # the hold runs
    self.assertFalse(rec['lead_lift'])               # but the lift is gone on the first sample
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertTrue(self.rig.pa._tm_env_fail & Env.DANGER)

  def test_a_nearer_car_is_clear_after_0_3_s_not_a_hard_end(self):
    # the envelope's hard ends act only on accepted samples: inside the hold the new car's short gap, braking and
    # closing speed suspend the lead lift but end nothing
    self.rig.l1 = lead(1.0 * self.v, self.v - 3.0, a_lead=-1.0)
    k, rec = self.frames_to_clear()
    self.assertEqual((k, rec['state'], rec['clear']), (6, State.CLEAR, Clear.CONTINUITY))
    self.assertTrue(all(not r['lead_lift'] for r in self.rig.recs[-6:]))

  def test_a_much_slower_car_at_the_same_range_suspends_at_once(self):
    self.rig.l1 = lead(self.d, self.v - 2.6)
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertFalse(rec['lead_lift'])

  def test_a_farther_car_keeps_the_lift_through_the_hold(self):
    self.rig.l1 = lead(self.d + 20.0, self.v + 1.0)
    for _ in range(5):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW)
      self.assertTrue(rec['lead_lift'])
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.CONTINUITY))

  def test_a_sideways_step_ends_follow(self):
    self.rig.l1 = lead(self.d, self.v, y_rel=1.3)
    k, rec = self.frames_to_clear()
    self.assertEqual((k, rec['state'], rec['clear']), (6, State.CLEAR, Clear.CONTINUITY))

  def test_a_solver_guard_failing_inside_a_hold_suspends_the_lift_without_ending(self):
    self.rig.l1 = NO_LEAD
    self.rig.plan_accel = -0.7
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertFalse(rec['lead_lift'])

  def test_the_newcomer_returns_to_the_old_car_within_the_hold(self):
    keep = self.rig.l1
    self.rig.l1 = lead(self.d - 15.0, self.v - 1.0)
    self.rig.run(3)
    self.rig.l1 = keep
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertTrue(rec['lead_lift'])


class TestHoldOnADifferentCar(_Base):
  """Inside the 0.3 s hold the three hard lines of the envelope (raw gap, aLeadK, closing speed) are read on whatever
  lead is present: a car that fails one counts as a mismatch toward danger. The lead lift is suspended from the first
  mismatching frame; it is no hard end, and the hold runs out to clear."""

  def suspended(self, bits: int, frames: int = 5) -> None:
    for k in range(1, frames + 1):
      rec = self.rig.step()
      self.assertEqual((rec['state'], rec['end']), (State.FOLLOW, End.NONE), k)   # the hold runs: no hard end
      self.assertFalse(rec['lead_lift'], k)
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertEqual(self.rig.pa._tm_env_fail, bits | Env.MISMATCH | Env.DANGER, k)
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear'], rec['end']), (State.CLEAR, Clear.CONTINUITY, End.NONE))
    self.assertFalse(rec['lead_lift'])

  def test_a_car_inside_the_range_and_speed_tolerances_but_braking_and_closing(self):
    # 3.5 m nearer, 2.4 m/s slower, braking at 2 m/s2, 1.2 m to the side: only the sideways step is a mismatch, and
    # neither the range nor the speed is "toward danger" by the continuity test itself
    self.rig.l1 = lead(self.d - 3.5, self.v - 2.4, a_lead=-2.0, y_rel=1.2)
    match, danger = continuity(self.rig.pa._ref, Lead(self.d - 3.5, self.v - 2.4, -2.0, 1.2, True), self.rig.t + DT_NS)
    self.assertEqual((match, danger), (False, False))
    self.suspended(Env.A_LEAD | Env.CLOSING)

  def test_closing_speed_alone(self):
    self.rig.l1 = lead(self.d, self.v - 2.2, y_rel=1.2)
    self.suspended(Env.CLOSING)

  def test_lead_braking_alone(self):
    self.rig.l1 = lead(self.d, self.v, a_lead=-0.5, y_rel=1.2)   # at the line: aLeadK must be above -0.5
    self.suspended(Env.A_LEAD)

  def test_raw_gap_alone(self):
    # a pass that began at a 1.42 s gap; the lead comes 3 m nearer (accepted), then a car 3 m nearer again and 1.2 m
    # to the side: 1.21 s of raw gap, inside the range tolerance
    self.rig = Rig()
    self.rig.l1 = lead(1.42 * self.rig.v, self.rig.v)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.rig.run(40)
    d = 1.42 * self.rig.v
    self.rig.l1 = lead(d - 3.0, self.rig.v)
    self.assertTrue(self.rig.step()['lead_lift'])
    self.rig.l1 = lead(d - 6.0, self.rig.v, y_rel=1.2)
    self.assertLess((d - 6.0) / self.rig.v, 1.25)
    self.suspended(Env.GAP)

  def test_lead_two_alone(self):
    # leadOne differs sideways only; the second lead is braking
    self.rig.l1 = lead(self.d, self.v, y_rel=1.2)
    self.rig.l2 = lead(self.d + 8.0, self.v, a_lead=-1.0)
    self.suspended(Env.A_LEAD)

  def test_lead_two_with_lead_one_gone(self):
    self.rig.l1 = NO_LEAD
    self.rig.l2 = lead(self.d, self.v - 2.2)
    for k in range(1, 6):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW, k)
      self.assertFalse(rec['lead_lift'], k)
      self.assertEqual(self.rig.pa._tm_env_fail, Env.CLOSING | Env.MISMATCH | Env.DANGER)
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.NO_LEAD))

  def test_a_car_that_only_differs_sideways_keeps_the_lift_through_the_hold(self):
    a0 = self.rig.pa.a_pass
    self.rig.l1 = lead(self.d, self.v, y_rel=1.2)
    for k in range(1, 6):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW, k)
      self.assertTrue(rec['lead_lift'], k)
      self.assertEqual(rec['a_pass'], a0)
      self.assertEqual(self.rig.pa._tm_env_fail, Env.MISMATCH)
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.CONTINUITY))

  def test_just_inside_each_line_keeps_the_lift(self):
    self.rig.l1 = lead(self.d - 3.5, self.v - 1.9, a_lead=-0.4, y_rel=1.2)
    for k in range(1, 6):
      rec = self.rig.step()
      self.assertTrue(rec['lead_lift'], k)
      self.assertEqual(self.rig.pa._tm_env_fail, Env.MISMATCH)

  def test_the_lift_returns_when_the_old_car_is_reported_again_within_the_hold(self):
    keep = self.rig.l1
    self.rig.l1 = lead(self.d, self.v, a_lead=-2.0, y_rel=1.2)
    for _ in range(3):
      self.assertFalse(self.rig.step()['lead_lift'])
    self.rig.l1 = keep
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertTrue(rec['lead_lift'])

  def test_the_frozen_request_is_not_changed_by_the_suspension(self):
    a0 = self.rig.pa.a_pass
    self.rig.l1 = lead(self.d, self.v, a_lead=-2.0, y_rel=1.2)
    for _ in range(5):
      self.assertEqual(self.rig.step()['a_pass'], a0)

  def test_an_ending_that_begins_on_such_a_frame_has_no_lead_lift(self):
    # the signal goes off on the frame the other car appears: entered from follow, but no lead lift on any frame
    self.rig.l1 = lead(self.d - 3.5, self.v - 2.4, a_lead=-2.0, y_rel=1.2)
    self.rig.left = False
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.SIGNAL_OFF))
    self.assertFalse(rec['lead_lift'])
    while rec['state'] == State.ENDING:
      rec = self.rig.step()
      self.assertFalse(rec['lead_lift'])

  def test_an_ending_that_begins_on_a_sideways_only_frame_keeps_it_for_that_frame(self):
    self.rig.l1 = lead(self.d, self.v, y_rel=1.2)
    self.rig.left = False
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertTrue(rec['lead_lift'])
    self.assertFalse(self.rig.step()['lead_lift'])   # the next mismatching frame of an ending switches it off for good


class TestLeadTwo(_Base):
  def test_lead_two_on_the_same_car_does_not_fire(self):
    # radard fills leadTwo from the model's second lead entry: most of the time it is the same car
    for k in range(60):
      self.rig.l2 = lead(self.d - 1.5 + 0.5 * (k % 3), self.v)
      rec = self.rig.step()
      if rec['state'] != State.FOLLOW:
        break
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.FOLLOW_CAP))

  def test_lead_two_nearer_by_more_than_2_m_for_0_3_s(self):
    self.rig.l2 = lead(self.d - 2.5, self.v)
    k, rec = self.frames_to_clear()
    self.assertEqual((k, rec['state'], rec['clear']), (6, State.CLEAR, Clear.LEAD_TWO))
    self.assertTrue(all(r['lead_lift'] for r in self.rig.recs[-6:-1]))  # kept through the hold (the envelope covers leadTwo)

  def test_lead_two_nearer_for_five_frames_does_not_fire(self):
    self.rig.l2 = lead(self.d - 2.5, self.v)
    self.rig.run(5)
    self.rig.l2 = NO_LEAD
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)
    self.rig.l2 = lead(self.d - 2.5, self.v)
    self.rig.run(5)
    self.assertEqual(self.rig.pa.state, State.FOLLOW)

  def test_solver_on_the_second_lead_for_0_3_s(self):
    self.rig.mpc.source = LEAD1
    k, rec = self.frames_to_clear()
    self.assertEqual((k, rec['state'], rec['clear']), (6, State.CLEAR, Clear.SOLVER_LEAD_TWO))

  def test_solver_on_the_second_lead_briefly(self):
    self.rig.mpc.source = LEAD1
    self.rig.run(5)
    self.rig.mpc.source = LEAD0
    self.rig.run(5)
    self.assertEqual(self.rig.pa.state, State.FOLLOW)


class TestOtherRules(_Base):
  def test_lead_turns_vision_only_for_0_3_s(self):
    self.rig.l1 = lead(self.d, self.v, radar=False)
    k, rec = self.frames_to_clear()
    self.assertEqual((k, rec['state'], rec['clear']), (6, State.CLEAR, Clear.RADAR_LOST))

  def test_radar_flag_blip(self):
    self.rig.l1 = lead(self.d, self.v, radar=False)
    self.rig.run(5)
    self.rig.l1 = lead(self.d, self.v)
    self.rig.run(3)
    self.assertEqual(self.rig.pa.state, State.FOLLOW)

  def test_lead_off_centre_only_counts_after_the_latch(self):
    # before the lane change a lead far ahead on a bend reads as off-centre (6.8 % of steady 4 s windows)
    for k in range(1, 4):
      self.rig.l1 = lead(self.d, self.v, y_rel=0.8 * k)   # 2.4 m in steps the continuity test accepts
      self.rig.step()
    self.rig.run(20)
    self.assertEqual(self.rig.pa.state, State.FOLLOW)
    self.latch()
    k, rec = self.frames_to_clear()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.OFF_CENTRE))
    self.assertEqual(k, 5)  # the latch frame was the first of the six

  def test_lane_change_finished(self):
    self.latch()
    self.rig.run(10)
    self.assertEqual(self.rig.pa.state, State.FOLLOW)
    self.rig.lc_state, self.rig.lc_dir = LC_OFF, 0
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.LANE_CHANGE_DONE))
    self.assertFalse(rec['lead_lift'])

  def test_five_seconds_in_follow_with_the_latch(self):
    self.latch()
    _, rec = self.frames_to_clear(200)
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.FOLLOW_CAP))
    self.assertEqual(rec['t'] - self.rig.pa._t0, 5_000_000_000)


class TestBudget(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.signal()
    self.rig.run(40)
    self.v = self.rig.v
    self.g_ref = 1.75 + 6.0 / self.v

  def at_gap(self, g_eq: float) -> dict:
    self.rig.l1 = lead(g_eq * self.v, self.v)
    return self.rig.step()

  def test_budget_used_up_is_clear_not_a_hard_end(self):
    g = self.g_ref
    while g > self.g_ref - 0.40:
      g -= 0.1  # 2.9 m per frame: accepted by the continuity test
      rec = self.at_gap(g)
      self.assertEqual(rec['state'], State.FOLLOW)
    rec = self.at_gap(self.g_ref - 0.43)
    self.assertEqual((rec['state'], rec['clear'], rec['end']), (State.CLEAR, Clear.BUDGET, End.NONE))
    self.assertFalse(rec['lead_lift'])
    self.assertTrue(self.rig.pa._tm_env_fail & Env.BUDGET)

  def test_just_inside_the_budget_end_stays_in_follow_with_no_lift_left(self):
    g = self.g_ref
    while g > self.g_ref - 0.40:
      g -= 0.1
      self.at_gap(g)
    rec = self.at_gap(self.g_ref - 0.41)
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertEqual(rec['fade'], 0.0)
    self.assertFalse(rec['lead_lift'])  # faded out: the lift equals the solver's own request

  def test_a_hard_line_wins_over_the_budget_on_the_same_sample(self):
    g = self.g_ref
    while g > self.g_ref - 0.40:
      g -= 0.1
      self.at_gap(g)
    self.rig.l1 = lead((self.g_ref - 0.43) * self.v, self.v, a_lead=-0.6)
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.ENV_A_LEAD))

  def test_closing_speed_uses_the_budget(self):
    # 1 m/s of closing costs 0.29 s: from the steady gap (the rig's is 0.02 s above it) 1.4 m/s is still inside the
    # budget's end (0.42 s), 1.6 m/s is past it
    self.rig.l1 = lead(self.rig.l1.dRel, self.v - 1.4)
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)
    self.rig.l1 = lead(self.rig.l1.dRel, self.v - 1.6)
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.BUDGET))

  def test_reference_from_a_larger_gap_is_the_steady_gap(self):
    self.rig = Rig()
    self.rig.l1 = lead(2.5 * self.rig.v, self.rig.v - 1.25)   # catching the lead from 2.5 s
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.assertAlmostEqual(self.rig.pa._tm_g_ref, self.g_ref, places=4)
    self.assertAlmostEqual(self.rig.pa._g_eq0, 2.5 - 1.25 / 3.5, places=4)

  def test_reference_from_a_shorter_gap_is_the_gap_at_the_signal(self):
    self.rig = Rig()
    self.rig.l1 = lead(1.6 * self.rig.v, self.rig.v)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.assertAlmostEqual(self.rig.pa._tm_g_ref, 1.6, places=4)

  def test_the_lower_lead_sets_the_reference_at_the_signal(self):
    self.rig = Rig()
    self.rig.l2 = lead(1.5 * self.rig.v, self.rig.v)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.assertAlmostEqual(self.rig.pa._g_eq0, 1.5, places=4)

  def test_aggressive_reference(self):
    self.rig = Rig(personality=AGGRESSIVE)
    self.rig.signal()
    self.assertAlmostEqual(self.rig.pa._tm_g_ref, 1.25 + 6.0 / self.rig.v, places=4)
    self.assertEqual(C.G_REF_STOP_M, 6.0)

  def test_a_model_time_base_is_not_used_for_the_dead_reckoning(self):
    # the radar message is 0.1 s older than the model frame: the dead-reckoning runs on the radar's own time
    self.rig.radar_age_ns = 2 * DT_NS
    self.rig.step()
    self.assertEqual(self.rig.pa._ref[0], self.rig.t - 2 * DT_NS)
