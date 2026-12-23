"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the rules of design v4 sections 3.1, 3.3 and 3.4: every start condition missing one at a time,
# every hard and soft end, the lane-change-started latch, one pass per signal, blinker bounce, hazards and the opposite
# blinker, right signal = shadow, re-engage with the blinker on, the switch. unittest.TestCase, setUp only, fake
# params only (runs under the on-device shim too).
import unittest
from unittest.mock import patch

from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import PARAMS_EVERY_FRAMES, Block, Clear, End, Side, State
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import (
  AGGRESSIVE, DT_NS, KPH, LC_FINISHING, LC_OFF, LC_PRE, LC_STARTING, LEFT, MPH, NO_LEAD, RIGHT, Rig, lead,
)


def passing(frames: int = 10, **kw) -> Rig:
  """A rig with a pass running for `frames` frames after the left signal."""
  rig = Rig(**kw)
  rec = rig.signal()
  assert rec['state'] == State.FOLLOW and rec['block'] == 0, rec
  rig.run(frames)
  assert rig.pa.state == State.FOLLOW
  return rig


def latch(rig: Rig, side: int = LEFT) -> None:
  """The lane change starts toward `side` (the lane-change-started latch sets) and stays in progress."""
  rig.lc_state, rig.lc_dir = LC_STARTING, side
  rig.step()
  assert rig.pa._latch


def to_clear(rig: Rig) -> dict:
  """The lead leaves the path: follow -> clear after the 0.3 s hold."""
  rig.l1 = NO_LEAD
  rec = rig.until(lambda r: r['state'] != State.FOLLOW, 10)
  assert rec['state'] == State.CLEAR, rec
  return rec


class TestStart(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()

  def blocked(self, bits: int, side: int = LEFT) -> None:
    rec = self.rig.signal(side)
    self.assertEqual(rec['state'], State.OFF)
    self.assertEqual(rec['block'], bits, bin(rec['block']))
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])
    self.assertEqual(self.rig.pa._pass_count, 0)
    for _ in range(100):  # and nothing starts later on the same signal
      self.assertEqual(self.rig.step()['state'], State.OFF)

  def test_starts_when_every_condition_holds(self):
    rec = self.rig.signal()
    self.assertEqual((rec['state'], rec['block'], self.rig.pa.shadow, self.rig.pa._pass_count), (State.FOLLOW, 0, False, 1))
    self.assertFalse(self.rig.pa._faulted)

  def test_switch_off(self):
    self.rig = Rig(on=False)
    self.blocked(Block.SETTING)

  def test_not_openpilot_longitudinal_is_inert_and_reads_no_setting(self):
    self.rig = Rig(op_long=False)
    self.blocked(Block.SETTING)
    self.assertEqual(self.rig.params.reads, 0)

  def test_below_50_mph(self):
    self.rig = Rig(v_mph=49.5)
    self.blocked(Block.SPEED)

  def test_at_50_mph_starts(self):
    self.rig = Rig(v_mph=50.1)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_long_not_active(self):
    self.rig.long_active = False
    self.blocked(Block.LONG_INACTIVE)

  def test_gas(self):
    self.rig.gas = True
    self.blocked(Block.PEDAL)

  def test_brake(self):
    self.rig.brake = True
    self.blocked(Block.PEDAL)

  def test_standstill(self):
    self.rig.standstill = True
    self.blocked(Block.PEDAL)

  def test_force_decel(self):
    self.rig.force_decel = True
    self.blocked(Block.FORCE_DECEL)

  def test_planner_in_reset_state(self):
    self.rig.reset_state = True
    self.blocked(Block.RESET)

  def test_fcw_of_this_cycle(self):
    self.rig.quiet()
    self.rig.left = self.rig.fcw = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.FCW))

  def test_no_lead(self):
    self.rig.l1 = NO_LEAD
    self.blocked(Block.NO_RADAR_LEAD)

  def test_vision_only_lead(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, radar=False)
    self.blocked(Block.NO_RADAR_LEAD)

  def test_lead_off_centre(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, y_rel=1.6)
    self.blocked(Block.LEAD_Y)

  def test_lead_at_the_centre_limit_starts(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, y_rel=-1.5)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_less_than_2_mph_of_room(self):
    self.rig.set_room_mph(1.9)
    self.blocked(Block.ROOM)

  def test_2_mph_of_room_starts(self):
    self.rig.set_room_mph(2.1)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_target_is_not_the_set_speed(self):
    # e.g. Speed Limit Assist or Smart Cruise Control holds a lower target that still leaves room
    self.rig.v_target = self.rig.set_speed() - 0.5
    self.blocked(Block.TARGET_NOT_SET)

  def test_set_speed_above_the_145_kph_cap_counts_as_the_set_speed(self):
    self.rig.v_cruise_kph = 160.0
    self.assertAlmostEqual(self.rig.set_speed(), 145.0 * KPH, places=4)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_blind_spot_on_the_signalled_side(self):
    self.rig.bs_left = True
    self.blocked(Block.BLIND_SPOT)

  def test_blind_spot_on_the_other_side_does_not_block(self):
    self.rig.bs_right = True
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_previous_output_braking(self):
    self.rig.prev_out = -0.31
    self.blocked(Block.PREV_OUTPUT)

  def test_solver_request_braking(self):
    self.rig.a_mpc = -0.31
    self.blocked(Block.SOLVER_REQUEST)

  def test_planned_braking_within_2_s(self):
    self.rig.plan_accel = -0.61
    self.blocked(Block.PLAN_BRAKING)

  def test_plan_start_speed_off_the_planner_state(self):
    self.rig.mpc_edit = lambda mpc: mpc.v_solution.__setitem__(slice(None), mpc.v_solution - 1.1)
    self.blocked(Block.PLAN_UNSOUND)

  def test_a_failed_solver_plan_is_not_a_harmless_zero(self):
    # long_mpc.reset() zeroes the solution after a solver failure: the request then reads 0.0
    def zero(mpc):
      mpc.a_solution[:] = 0.0
      mpc.v_solution[:] = 0.0
    self.rig.mpc_edit = zero
    self.blocked(Block.PLAN_UNSOUND)

  def test_raw_gap_below_the_floor(self):
    self.rig.l1 = lead(1.2 * self.rig.v, self.rig.v)
    self.blocked(Block.ENV_GAP | Block.G_REF)  # a gap under 1.25 s is also a reference under 1.40 s

  def test_lead_braking(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, a_lead=-0.5)
    self.blocked(Block.ENV_A_LEAD)

  def test_lead_barely_not_braking_starts(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, a_lead=-0.45)
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_closing_too_fast(self):
    self.rig.l1 = lead(2.6 * self.rig.v, self.rig.v - 2.1)
    self.blocked(Block.ENV_CLOSING)

  def test_reference_gap_below_1_40_s(self):
    # the stated case: Aggressive at 70 mph follows at 1.44 s, so a small closing speed refuses the start
    self.rig = Rig(v_mph=70.0, personality=AGGRESSIVE)
    v = self.rig.v
    self.rig.l1 = lead(1.25 * v + 6.0, v - 0.2)
    self.blocked(Block.G_REF)

  def test_lead_two_counts_in_the_envelope(self):
    self.rig.l2 = lead(1.2 * self.rig.v, self.rig.v)
    self.blocked(Block.ENV_GAP | Block.G_REF)

  def test_a_message_not_alive(self):
    self.rig.health['radarState'][0] = False
    self.blocked(Block.STALE)

  def test_a_message_not_valid(self):
    self.rig.health['carState'][1] = False
    self.blocked(Block.STALE)

  def test_a_message_not_at_frequency(self):
    self.rig.health['modelV2'][2] = False
    self.blocked(Block.STALE)

  def test_car_control_not_alive(self):
    self.rig.health['carControl'][0] = False
    self.blocked(Block.STALE)

  def test_a_message_older_than_half_a_second(self):
    self.rig.age_ns['carControl'] = 510_000_000
    self.blocked(Block.STALE)

  def test_radar_errors(self):
    for name in ('canError', 'radarFault', 'wrongConfig', 'radarUnavailableTemporary'):
      self.rig = Rig()
      setattr(self.rig.radar_errors, name, True)
      self.blocked(Block.STALE)

  def test_a_model_frame_gap_on_the_edge_cycle_is_no_edge(self):
    self.rig.quiet()
    self.rig.left = True
    self.rig.dt_ns = 250_000_000
    rec = self.rig.step()
    self.rig.dt_ns = DT_NS
    self.assertEqual(rec['state'], State.OFF)
    for _ in range(100):
      self.assertEqual(self.rig.step()['state'], State.OFF)

  def test_a_model_frame_gap_is_no_edge_at_all(self):
    # the gap cycle is also a stale frame, so "no start" alone does not show that the edge was dropped: an edge that
    # was checked would be recorded with its block bits. Nothing is recorded here
    self.rig.quiet()
    self.rig.left = True
    self.rig.dt_ns = 250_000_000
    rec = self.rig.step()
    self.rig.dt_ns = DT_NS
    self.assertEqual((rec['state'], rec['block']), (State.OFF, 0))
    self.assertEqual(self.rig.pa._edge_side, Side.NONE)
    self.assertEqual(self.rig.pa._pass_count, 0)
    for _ in range(100):   # the blinker was already on when the history began again: no signal
      rec = self.rig.step()
      self.assertEqual((rec['state'], rec['block']), (State.OFF, 0))

  def test_a_model_frame_gap_restarts_the_quiet_time(self):
    # no blinker for a long time, a gap, and a left signal half a second later: every other start condition holds on
    # that (healthy) cycle, and the only block is the quiet time, which began again at the gap
    self.rig.quiet()
    self.rig.dt_ns = 250_000_000
    self.rig.step()
    self.rig.dt_ns = DT_NS
    self.rig.run(9)
    self.rig.left = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.BLINKER))
    self.assertEqual(self.rig.pa._edge_side, Side.LEFT)

  def test_the_quiet_time_after_a_model_frame_gap_is_the_usual_1_5_s(self):
    self.rig.quiet()
    self.rig.dt_ns = 250_000_000
    self.rig.step()
    self.rig.dt_ns = DT_NS
    self.rig.run(28)
    self.rig.left = True   # the 29th frame after the gap: 1.45 s
    self.assertEqual(self.rig.step()['block'], Block.BLINKER)
    self.rig = Rig()
    self.rig.quiet()
    self.rig.dt_ns = 250_000_000
    self.rig.step()
    self.rig.dt_ns = DT_NS
    self.rig.run(29)
    self.rig.left = True   # the 30th: 1.5 s
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.FOLLOW, 0))

  def test_both_blinkers_never_start(self):
    self.rig.quiet()
    self.rig.left = self.rig.right = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.BLINKER))

  def test_right_signal_starts_in_shadow(self):
    rec = self.rig.signal(RIGHT)
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertTrue(self.rig.pa.shadow)

  def test_right_blind_spot_blocks_a_right_signal(self):
    self.rig.bs_right = True
    self.blocked(Block.BLIND_SPOT, RIGHT)


class TestOnePassPerSignal(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()

  def test_a_blocked_signal_never_starts_later(self):
    self.rig.gas = True
    self.assertEqual(self.rig.signal()['block'], Block.PEDAL)
    self.rig.gas = False
    for _ in range(200):
      self.assertEqual(self.rig.step()['state'], State.OFF)
    self.assertEqual(self.rig.pa._start_block, Block.PEDAL)  # latched until the next edge

  def test_the_next_signal_starts(self):
    self.rig.gas = True
    self.rig.signal()
    self.rig.gas = False
    self.rig.left = False
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)

  def test_an_ended_pass_does_not_restart_on_the_same_signal(self):
    self.rig = passing()
    self.rig.brake = True
    self.assertEqual(self.rig.step()['end'], End.BRAKE)
    self.rig.brake = False
    for _ in range(200):
      self.assertEqual(self.rig.step()['state'], State.OFF)
    self.assertEqual(self.rig.pa._pass_count, 1)

  def test_blinker_bounce_is_not_a_new_signal(self):
    self.rig = passing()
    self.rig.brake = True
    self.rig.step()
    self.rig.brake = False
    self.rig.left = False
    self.rig.run(5)  # off for 0.25 s
    self.rig.left = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.BLINKER))

  def test_quiet_time_is_the_last_blinker_of_either_side(self):
    self.rig.quiet()
    self.rig.right = True
    self.rig.run(3)
    self.rig.right = False
    self.rig.run(20)  # 1.0 s after the right blinker
    self.rig.left = True
    self.assertEqual(self.rig.step()['block'], Block.BLINKER)
    self.rig.left = False
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)  # 1.5 s later it counts

  def test_exactly_the_quiet_time(self):
    self.rig.quiet()
    self.rig.left = True
    self.rig.step()   # blocked or not: the last blinker frame is this one
    self.rig.left = False
    self.rig.brake = True
    self.rig.run(29)  # 29 quiet frames after the last blinker frame: the edge comes 1.5 s after it
    self.rig.brake = False
    self.rig.left = True
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_one_frame_short_of_the_quiet_time(self):
    self.rig.quiet()
    self.rig.left = True
    self.rig.step()
    self.rig.left = False
    self.rig.brake = True
    self.rig.run(28)
    self.rig.brake = False
    self.rig.left = True
    self.assertEqual(self.rig.step()['block'], Block.BLINKER)

  def test_blinker_already_on_at_the_first_frame_is_no_signal(self):
    self.rig.left = True
    for _ in range(100):
      self.assertEqual(self.rig.step()['state'], State.OFF)

  def test_reengage_with_the_blinker_on_is_no_signal(self):
    # the driver signals with the system disengaged, then engages: the planner leaves reset_state with the blinker on
    self.rig.reset_state, self.rig.long_active = True, False
    rec = self.rig.signal()
    self.assertEqual(rec['state'], State.OFF)
    self.rig.reset_state, self.rig.long_active = False, True
    for _ in range(100):
      self.assertEqual(self.rig.step()['state'], State.OFF)

  def test_reset_during_a_pass_keeps_the_blinker_history(self):
    self.rig = passing()
    self.rig.reset_state = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['a_pass']), (State.OFF, End.RESET, 0.0))
    self.rig.reset_state = False
    for _ in range(100):
      self.assertEqual(self.rig.step()['state'], State.OFF)

  def test_history_is_tracked_with_the_switch_off(self):
    # the blinker comes on with the switch off; the switch is then turned on: that blinker is no new signal
    self.rig = Rig(on=False)
    self.rig.signal()
    self.rig.params.d["PassAccel"] = True
    for _ in range(2 * PARAMS_EVERY_FRAMES):
      self.assertEqual(self.rig.step()['state'], State.OFF)
    self.assertTrue(self.rig.pa._setting_on)
    self.rig.left = False
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)


class TestHardEnds(unittest.TestCase):
  def setUp(self):
    self.rig = passing()

  def ended(self, reason: int) -> None:
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, reason))
    self.assertEqual(rec['a_pass'], 0.0)
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])  # lifts off on that very cycle: the inputs come back
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertFalse(self.rig.pa._faulted)

  def test_the_pass_was_lifting(self):
    rec = self.rig.step()
    self.assertTrue(rec['lead_lift'] and rec['model_lift'])

  def test_brake(self):
    self.rig.brake = True
    self.ended(End.BRAKE)

  def test_gas(self):
    self.rig.gas = True
    self.ended(End.GAS)

  def test_long_no_longer_active(self):
    self.rig.long_active = False
    self.ended(End.LONG_INACTIVE)

  def test_force_decel(self):
    self.rig.force_decel = True
    self.ended(End.FORCE_DECEL)

  def test_planner_reset(self):
    self.rig.reset_state = True
    self.ended(End.RESET)

  def test_fcw(self):
    self.rig.fcw = True
    self.ended(End.FCW)

  def test_cruise_speed_unset(self):
    self.rig.v_cruise_kph = 255.0
    self.ended(End.CRUISE_UNSET)

  def test_hazards(self):
    self.rig.right = True
    self.ended(End.BOTH_BLINKERS)

  def test_opposite_blinker(self):
    self.rig.left, self.rig.right = False, True
    self.ended(End.OPPOSITE_BLINKER)

  def test_speed_3_mph_below_the_start_speed(self):
    self.rig = passing(v_mph=51.0)
    self.rig.v = 47.5 * MPH
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v)
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)
    self.rig.v = 46.9 * MPH
    self.ended(End.SPEED)

  def test_lead_braking(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, a_lead=-0.55)
    self.ended(End.ENV_A_LEAD)

  def test_closing_speed(self):
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v - 2.2)
    self.ended(End.ENV_CLOSING)

  def test_raw_gap(self):
    # Aggressive: the reference is 1.46 s, so the raw-gap floor (1.25 s) comes before the budget's end (1.04 s)
    self.rig = passing(personality=AGGRESSIVE)
    v, d = self.rig.v, float(self.rig.l1.dRel)
    self.rig.l1 = lead(d - 3.5, v)
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)
    self.rig.l1 = lead(1.24 * v, v)
    self.ended(End.ENV_GAP)

  def test_lead_two_inside_the_gap_floor(self):
    self.rig.l2 = lead(1.2 * self.rig.v, self.rig.v)
    self.ended(End.ENV_GAP)

  def test_solver_request(self):
    self.rig.a_mpc = -0.31
    self.ended(End.SOLVER_REQUEST)

  def test_planned_braking(self):
    self.rig.plan_accel = -0.61
    self.ended(End.PLAN_BRAKING)

  def test_planned_braking_at_the_limit_keeps_the_pass(self):
    self.rig.plan_accel = -0.59
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_plan_unsound(self):
    self.rig.mpc_edit = lambda mpc: mpc.v_solution.__setitem__(slice(None), 0.0)
    self.ended(End.PLAN_UNSOUND)

  def test_blind_spot_before_the_lane_change(self):
    self.rig.bs_left = True
    self.ended(End.BLIND_SPOT)

  def test_blind_spot_on_the_other_side_is_ignored(self):
    self.rig.bs_right = True
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_stale_message(self):
    self.rig.age_ns['carState'] = 600_000_000
    self.ended(End.STALE)

  def test_a_frozen_radar_message_ends_at_the_half_second_line_and_not_later(self):
    # the same radarState again and again (its sender has stopped): the lead in it still passes every lead rule, so
    # the age line is what ends the pass. 0.50 s old is still accepted, 0.55 s is not
    for k in range(1, 11):
      self.rig.radar_age_ns = k * DT_NS
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.FOLLOW, k)
      self.assertTrue(rec['lead_lift'], k)
    self.assertEqual(self.rig.radar_age_ns, 500_000_000)
    self.rig.radar_age_ns = 11 * DT_NS
    self.ended(End.STALE)

  def test_a_frozen_radar_message_blocks_a_start_from_the_same_line(self):
    self.rig = Rig()
    self.rig.radar_age_ns = 500_000_000
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.rig = Rig()
    self.rig.radar_age_ns = 550_000_000
    rec = self.rig.signal()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.STALE))

  def test_message_not_valid(self):
    self.rig.health['radarState'][1] = False
    self.ended(End.STALE)

  def test_message_not_at_frequency(self):
    self.rig.health['carControl'][2] = False
    self.ended(End.STALE)

  def test_model_frame_gap(self):
    self.rig.dt_ns = 210_000_000
    self.ended(End.MODEL_GAP)

  def test_model_time_standing_still(self):
    self.rig.dt_ns = 0
    self.ended(End.MODEL_GAP)

  def test_a_200_ms_frame_is_no_gap(self):
    self.rig.dt_ns = 200_000_000
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_radar_errors(self):
    self.rig.radar_errors.radarFault = True
    self.ended(End.RADAR_ERROR)

  def test_switch_turned_off_is_seen_within_3_s(self):
    self.rig = Rig()
    self.rig.run(PARAMS_EVERY_FRAMES - 32)  # the signal comes right after a settings read
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, LEFT  # a long lane change keeps the pass alive meanwhile
    self.rig.params.d["PassAccel"] = False
    n = 0
    while self.rig.step()['state'] != State.OFF:
      n += 1
      self.assertLess(n, PARAMS_EVERY_FRAMES)
    self.assertEqual(self.rig.pa.end_reason, End.SETTING_OFF)
    self.assertFalse(self.rig.recs[-1]['lead_lift'] or self.rig.recs[-1]['model_lift'])

  def test_hard_ends_act_in_clear(self):
    to_clear(self.rig)
    self.rig.brake = True
    self.ended(End.BRAKE)

  def test_hard_ends_act_in_ending(self):
    self.rig.left = False
    self.assertEqual(self.rig.step()['state'], State.ENDING)
    self.rig.fcw = True
    self.ended(End.FCW)

  def test_envelope_lines_are_no_hard_end_in_clear(self):
    to_clear(self.rig)
    self.rig.l1 = lead(1.0 * self.rig.v, self.rig.v - 3.0, a_lead=-1.0)  # a new car: the solver's own request limits now
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.CLEAR)
    self.assertFalse(rec['lead_lift'])


class TestLatch(unittest.TestCase):
  def setUp(self):
    self.rig = passing()

  def test_blind_spot_after_the_lane_change_started_does_not_end(self):
    latch(self.rig)
    self.rig.bs_left = True
    for _ in range(20):
      self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_finishing_counts_as_started_too(self):
    self.rig.lc_state, self.rig.lc_dir = LC_FINISHING, LEFT
    self.rig.step()
    self.assertTrue(self.rig.pa._latch)

  def test_pre_lane_change_does_not_set_it(self):
    self.rig.lc_state, self.rig.lc_dir = LC_PRE, LEFT
    self.rig.step()
    self.assertFalse(self.rig.pa._latch)
    self.rig.bs_left = True
    self.assertEqual(self.rig.step()['end'], End.BLIND_SPOT)

  def test_a_lane_change_the_other_way_does_not_set_it(self):
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, RIGHT
    self.rig.step()
    self.assertFalse(self.rig.pa._latch)

  def test_a_lane_change_already_in_progress_at_the_signal_does_not_set_it(self):
    # the previous lane change to the same side is still in progress when this signal comes: it is not this pass's
    # lane change, so the blind-spot hard end stays armed
    self.rig = Rig()
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, LEFT
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.assertFalse(self.rig.pa._latch)
    for _ in range(10):
      self.assertEqual(self.rig.step()['state'], State.FOLLOW)
      self.assertFalse(self.rig.pa._latch)
    self.rig.bs_left = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.BLIND_SPOT))
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])

  def test_one_finishing_at_the_signal_does_not_set_it_either(self):
    self.rig = Rig()
    self.rig.lc_state, self.rig.lc_dir = LC_FINISHING, LEFT
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.rig.run(5)
    self.assertFalse(self.rig.pa._latch)
    self.rig.left = False   # and with no latch, the signal going off is the usual soft end
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.SIGNAL_OFF))

  def test_one_that_begins_on_the_first_frame_of_the_pass_does_not_set_it(self):
    self.rig = Rig()
    self.rig.quiet()
    self.rig.left = True
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, LEFT
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)
    self.rig.run(3)
    self.assertFalse(self.rig.pa._latch)

  def test_after_one_frame_with_no_lane_change_in_progress_it_sets(self):
    # the lane change in progress at the signal is over for one frame; the next one is this pass's
    self.rig = Rig()
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, LEFT
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.rig.run(4)
    self.rig.lc_state = LC_PRE
    self.rig.step()
    self.assertFalse(self.rig.pa._latch)
    self.rig.lc_state = LC_STARTING
    self.rig.step()
    self.assertTrue(self.rig.pa._latch)
    self.rig.bs_left = True
    for _ in range(10):
      self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_the_frame_with_no_lane_change_may_be_the_first_one(self):
    # the usual order: the signal with the lane change not started (setUp's pass), then it starts on any later frame
    self.rig = Rig()
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.assertFalse(self.rig.pa._latch)
    self.rig.lc_state, self.rig.lc_dir = LC_STARTING, LEFT
    self.rig.step()
    self.assertTrue(self.rig.pa._latch)

  def test_the_frame_with_no_lane_change_is_forgotten_between_passes(self):
    # this pass saw frames with no lane change in progress; the next pass starts inside a lane change and must see its own
    latch(self.rig)
    self.rig.brake = True
    self.rig.step()
    self.rig.brake = False
    self.rig.left = False
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)   # the lane change is still in progress at this signal
    self.rig.run(3)
    self.assertFalse(self.rig.pa._latch)
    self.rig.bs_left = True
    self.assertEqual(self.rig.step()['end'], End.BLIND_SPOT)

  def test_a_finished_lane_change_with_the_blinker_still_on_does_not_rearm_the_blind_spot_end(self):
    # desire_helper goes laneChangeStarting -> preLaneChange when the blinker stays on: a car in the next lane over
    # then shows in the blind spot. The latch is never cleared within the pass.
    latch(self.rig)
    self.rig.lc_state = LC_PRE
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.LANE_CHANGE_DONE))
    self.rig.bs_left = True
    for _ in range(10):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.CLEAR)
    self.assertTrue(self.rig.pa._latch)

  def test_signal_off_before_the_lane_change_is_a_soft_end(self):
    self.rig.left = False
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.SIGNAL_OFF))

  def test_signal_off_after_the_lane_change_started_keeps_the_pass(self):
    latch(self.rig)
    self.rig.left = False
    for _ in range(20):
      self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_the_latch_is_cleared_between_passes(self):
    latch(self.rig)
    self.rig.brake = True
    self.rig.step()
    self.rig.brake = False
    self.rig.left = False
    self.rig.lc_state, self.rig.lc_dir = LC_OFF, 0
    self.assertEqual(self.rig.signal()['state'], State.FOLLOW)
    self.assertFalse(self.rig.pa._latch)
    self.rig.bs_left = True
    self.assertEqual(self.rig.step()['end'], End.BLIND_SPOT)

  def test_without_lateral_control_the_pass_ends_at_the_4_s_cap(self):
    # laneChangeState stays off: the latch never sets (stated, not a defect)
    rec = self.rig.until(lambda r: r['state'] != State.FOLLOW)
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.FOLLOW_CAP))
    self.assertEqual(rec['t'] - self.rig.pa._t0, 4_000_000_000)


class TestSoftEnds(unittest.TestCase):
  def setUp(self):
    self.rig = passing()

  def soft(self, reason: int) -> dict:
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, reason))
    return rec

  def test_target_reached(self):
    self.rig.v = self.rig.set_speed() - 0.4 * MPH
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v)
    self.soft(End.TARGET)

  def test_set_speed_lowered_below_the_current_speed(self):
    # the top is 0 then: the request drops to it at once (in ending as in follow) and the pass is over on that frame
    self.rig.set_room_mph(-5.0)
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.TARGET))
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])

  def test_half_a_mph_and_more_below_the_target_keeps_the_pass(self):
    self.rig.set_room_mph(0.6)
    self.assertEqual(self.rig.step()['state'], State.FOLLOW)

  def test_target_no_longer_the_set_speed(self):
    self.rig.v_target = self.rig.set_speed() - 1.0
    self.soft(End.TARGET_NOT_SET)

  def test_4_s_in_follow_without_the_latch(self):
    rec = self.rig.until(lambda r: r['state'] != State.FOLLOW)
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.FOLLOW_CAP))

  def test_with_the_latch_follow_runs_to_5_s_then_clear(self):
    latch(self.rig)
    rec = self.rig.until(lambda r: r['state'] != State.FOLLOW)
    self.assertEqual((rec['state'], rec['clear']), (State.CLEAR, Clear.FOLLOW_CAP))
    self.assertEqual(rec['t'] - self.rig.pa._t0, 5_000_000_000)

  def test_2_s_in_clear(self):
    t_clear = to_clear(self.rig)['t']
    rec = self.rig.until(lambda r: r['state'] != State.CLEAR)
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.CLEAR_CAP))
    self.assertEqual(rec['t'] - t_clear, 2_000_000_000)

  def test_model_conditions_failing_for_1_s_in_clear(self):
    to_clear(self.rig)
    self.rig.a_model = -0.5
    t0 = self.rig.t
    rec = self.rig.until(lambda r: r['state'] != State.CLEAR)
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.MODEL_CONDITIONS))
    self.assertEqual(rec['t'] - t0, 1_000_000_000)

  def test_model_conditions_failing_briefly_keep_clear(self):
    to_clear(self.rig)
    self.rig.a_model = -0.5
    self.rig.run(15)
    self.rig.a_model = 0.05
    self.rig.run(10)
    self.assertEqual(self.rig.pa.state, State.CLEAR)

  def test_model_conditions_do_not_end_follow(self):
    self.rig.a_model = -0.5
    self.rig.run(40)
    self.assertEqual(self.rig.pa.state, State.FOLLOW)

  def test_10_s_since_the_signal(self):
    # the caps (4 or 5 s of follow, 2 s of clear) end every pass before 10 s: lift them to reach the rule itself
    with patch.object(C, "FOLLOW_CAP_S", 60.0):
      rec = self.rig.until(lambda r: r['state'] != State.FOLLOW)
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.TIMEOUT))
    self.assertEqual(rec['t'] - self.rig.pa._t0, 10_000_000_000)


class TestEnding(unittest.TestCase):
  def setUp(self):
    self.rig = passing(frames=40)  # the request is at 0.5 by now

  def test_ramps_down_at_1_per_second_and_only_down(self):
    a0 = self.rig.pa.a_pass
    self.assertAlmostEqual(a0, 0.5, places=6)
    self.rig.left = False
    recs = [self.rig.step() for _ in range(8)]
    for k, rec in enumerate(recs):
      self.assertEqual(rec['state'], State.ENDING)
      self.assertAlmostEqual(rec['a_pass'], a0 - 0.05 * (k + 1), places=6)

  def test_over_when_at_or_below_both_unlifted_requests(self):
    self.rig.a_mpc, self.rig.a_model = 0.2, 0.3
    self.rig.left = False
    rec = self.rig.until(lambda r: r['state'] != State.ENDING, 40)
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.SIGNAL_OFF))  # the soft reason is kept
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])
    lifted = [r for r in self.rig.recs if r['state'] == State.ENDING]
    self.assertEqual(len(lifted), 6)  # 0.45 ... 0.20: over on the cycle the request reaches the lower request
    self.assertTrue(all(r['lead_lift'] for r in lifted[:5]))

  def test_over_after_0_8_s_at_the_latest(self):
    self.rig.a_mpc, self.rig.a_model = -0.25, -0.15
    self.rig.left = False
    t0 = self.rig.t
    rec = self.rig.until(lambda r: r['state'] != State.ENDING, 40)
    self.assertEqual(rec['state'], State.OFF)
    self.assertLessEqual(rec['t'] - t0, 850_000_000)
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])

  def test_lead_lift_continues_only_when_entered_from_follow(self):
    self.rig.left = False
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertTrue(rec['lead_lift'])
    # from clear: no lead lift, only the model's
    self.rig = passing(frames=40)
    to_clear(self.rig)
    self.rig.l1 = lead(60.0, self.rig.v)
    self.rig.left = False
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertFalse(rec['lead_lift'])
    self.assertTrue(rec['model_lift'])

  def test_no_lead_lift_on_any_frame_of_an_ending_entered_from_clear(self):
    self.rig = passing(frames=40)
    keep = self.rig.l1
    to_clear(self.rig)
    self.rig.l1 = keep          # the same car is reported again, inside every lead rule
    self.rig.a_mpc = -0.2       # the solver asks less than the request on every frame: a lead lift would show
    self.rig.run(5)
    self.rig.left = False
    n = 0
    while True:
      rec = self.rig.step()
      if rec['state'] != State.ENDING:
        break
      n += 1
      self.assertGreater(rec['a_pass'], -0.2)
      self.assertFalse(rec['lead_lift'], n)
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIsNone(self.rig.pa._tm_lead_val, n)
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.SIGNAL_OFF))
    self.assertGreaterEqual(n, 10)   # the ending ran its ramp: every one of its frames was looked at

  def test_a_failing_envelope_line_switches_the_lead_lift_off_at_once_and_for_good(self):
    self.rig.left = False
    self.rig.step()
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v, a_lead=-0.6)
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertFalse(rec['lead_lift'])
    self.rig.l1 = lead(self.rig.l1.dRel, self.rig.v)
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertFalse(rec['lead_lift'])

  def test_a_failing_solver_guard_switches_the_lead_lift_off(self):
    self.rig.left = False
    self.rig.step()
    self.rig.plan_accel = -0.7
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertFalse(rec['lead_lift'])

  def test_the_model_lift_stays_subject_to_its_conditions(self):
    self.rig.left = False
    self.assertTrue(self.rig.step()['model_lift'])
    self.rig.model_stop = True
    self.assertFalse(self.rig.step()['model_lift'])

  def test_no_new_pass_from_ending(self):
    self.rig.left = False
    self.rig.step()
    self.rig.left = True
    rec = self.rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertEqual(self.rig.pa._pass_count, 1)


class TestEndingCeiling(unittest.TestCase):
  """In an ending entered from follow the request is also held under the follow ceiling of each frame, so cancelling
  the signal never gives a higher lead lift than holding it would on that frame. Each case runs two rigs with the
  same inputs: one holds the signal, the other cancels it."""

  def pair(self, move, cancel_at: int = 1, frames: int = 10, roomy: bool = False) -> tuple[list, list]:
    out = []
    for cancel in (False, True):
      rig = Rig()
      rig.a_mpc, rig.a_model = 0.0, 0.5
      if roomy:
        rig.l1 = lead(2.6 * rig.v, rig.v)   # so only the closing factor of the fade acts
      assert rig.signal()['state'] == State.FOLLOW
      rig.run(40)
      assert abs(rig.pa.a_pass - 0.5) < 1e-9 and rig.pa._fade == 1.0   # at the top, nothing faded
      recs = []
      for k in range(1, frames + 1):
        move(rig, k)
        if cancel and k == cancel_at:
          rig.left = False
        recs.append(rig.step())
      out.append(recs)
    return out[0], out[1]

  def never_above(self, held: list, cancelled: list) -> None:
    for k, (h, c) in enumerate(zip(held, cancelled, strict=True), 1):
      self.assertLessEqual(float(c['mpc']), float(h['mpc']) + 1e-12, k)

  @staticmethod
  def slower(by: float, start: int = 1):
    """From frame `start` the lead is `by` m/s slower, and the range closes at that speed."""
    def move(rig, k):
      if k >= start:
        rig.l1 = lead(float(rig.l1.dRel) - by * 0.05, rig.v - by)
    return move

  def test_cancelled_as_the_fade_goes_partly_out(self):
    # the lead is 1.9 m/s slower from the frame the signal is cancelled on: closing factor 0.2, ceiling 0.1
    held, cancelled = self.pair(self.slower(1.9), roomy=True)
    self.assertEqual(held[0]['state'], State.FOLLOW)
    self.assertAlmostEqual(held[0]['fade'], 0.2, places=4)
    self.assertAlmostEqual(float(held[0]['mpc']), 0.1, places=4)
    self.assertEqual((cancelled[0]['state'], cancelled[0]['end']), (State.ENDING, End.SIGNAL_OFF))
    self.assertTrue(cancelled[0]['lead_lift'])
    self.assertAlmostEqual(float(cancelled[0]['mpc']), 0.1, places=4)   # not the ramp's 0.45
    self.assertAlmostEqual(float(cancelled[1]['mpc']), 0.05, places=4)  # and the ramp goes on from the ceiling
    self.never_above(held, cancelled)

  def test_cancelled_as_the_fade_goes_fully_out(self):
    # 1.4 m/s of closing from the steady gap uses 0.40 s of the 0.35 s budget (inside its 0.07 s end zone): fade 0
    held, cancelled = self.pair(self.slower(1.4), frames=8)
    self.assertEqual((held[0]['state'], held[0]['fade']), (State.FOLLOW, 0.0))
    self.assertFalse(any(r['lead_lift'] for r in held))       # holding the signal gives no lead lift at all
    self.assertFalse(any(r['lead_lift'] for r in cancelled))  # so cancelling it gives none either
    self.assertEqual((cancelled[0]['state'], cancelled[0]['end']), (State.OFF, End.SIGNAL_OFF))  # at the solver's request at once
    self.never_above(held, cancelled)

  def test_the_fade_goes_partly_out_during_the_ending(self):
    held, cancelled = self.pair(self.slower(1.9, start=3), roomy=True)
    self.assertEqual([round(float(r['mpc']), 4) for r in cancelled[:4]], [0.45, 0.4, 0.1, 0.05])
    self.assertEqual([round(float(r['mpc']), 4) for r in held[:4]], [0.5, 0.5, 0.1, 0.1])
    self.assertEqual([r['state'] for r in cancelled[:4]], [State.ENDING] * 4)
    self.never_above(held, cancelled)

  def test_the_fade_goes_fully_out_during_the_ending(self):
    held, cancelled = self.pair(self.slower(1.4, start=3), frames=8)
    self.assertEqual([r['lead_lift'] for r in cancelled[:3]], [True, True, False])
    self.assertEqual(held[2]['fade'], 0.0)
    self.assertEqual(cancelled[2]['state'], State.OFF)
    self.never_above(held, cancelled)

  def test_cancelled_while_the_fade_is_already_partly_out(self):
    held, cancelled = self.pair(self.slower(1.9), cancel_at=4, roomy=True)
    self.assertAlmostEqual(float(cancelled[2]['mpc']), 0.1, places=4)
    self.assertAlmostEqual(float(cancelled[3]['mpc']), 0.05, places=4)   # one ramp step below the ceiling it was at
    self.assertEqual(cancelled[3]['state'], State.ENDING)
    self.never_above(held, cancelled)

  def test_a_falling_solver_request_lowers_the_ceiling_in_the_ending(self):
    # ceiling = solver + fade x (top - solver): with fade 0.2 a solver request of -0.2 gives -0.06
    def move(rig, k):
      TestEndingCeiling.slower(1.9)(rig, k)
      if k >= 2:
        rig.a_mpc = -0.2
    held, cancelled = self.pair(move, roomy=True)
    self.assertAlmostEqual(float(cancelled[1]['mpc']), -0.06, places=4)
    self.assertEqual(cancelled[1]['state'], State.ENDING)
    self.never_above(held, cancelled)

  def test_an_ending_from_clear_is_held_under_the_top(self):
    # clear at the 0.5 top; the set speed comes down to 1 m/s above the speed (top 0.3) on the frame the signal goes off
    rig = passing(frames=40)
    rig.a_model = 0.1
    to_clear(rig)
    rig.run(5)
    self.assertAlmostEqual(rig.pa.a_pass, 0.5, places=6)
    rig.v_cruise_kph = (rig.v + 1.0) / KPH
    rig.left = False
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.SIGNAL_OFF))
    self.assertAlmostEqual(rec['a_pass'], 0.3, places=4)   # not the ramp's 0.45
    self.assertAlmostEqual(float(rec['e2e']), 0.3, places=4)
    self.assertFalse(rec['lead_lift'])
    self.assertAlmostEqual(rig.step()['a_pass'], 0.25, places=4)

  def test_an_ending_whose_lead_lift_is_off_is_held_under_the_top(self):
    # entered from follow, then a lead line fails: the lead lift is off for good, the model's entry runs under the top
    rig = passing(frames=40)
    rig.a_model = 0.1
    rig.left = False
    self.assertEqual(rig.step()['state'], State.ENDING)
    rig.l1 = lead(rig.l1.dRel, rig.v, a_lead=-0.6)
    rig.v_cruise_kph = (rig.v + 1.0) / KPH
    rec = rig.step()
    self.assertEqual(rec['state'], State.ENDING)
    self.assertFalse(rec['lead_lift'])
    self.assertAlmostEqual(rec['a_pass'], 0.3, places=4)   # the ramp alone would give 0.40
    self.assertAlmostEqual(float(rec['e2e']), 0.3, places=4)

  def test_with_nothing_faded_the_ending_is_the_plain_ramp(self):
    held, cancelled = self.pair(lambda rig, k: None)
    self.assertEqual([round(float(r['mpc']), 4) for r in cancelled[:4]], [0.45, 0.4, 0.35, 0.3])
    self.never_above(held, cancelled)


def shadow_right_pass(off_frames: int) -> Rig:
  """A right-signal (shadow) pass kept alive through its latch: the lane change to the right is in progress, the right
  signal went off, and `off_frames` frames have passed since its last frame on. The pass request is at its top."""
  rig = Rig()
  rec = rig.signal(RIGHT)
  assert rec['state'] == State.FOLLOW and rig.pa.shadow
  rig.run(2)
  rig.lc_state, rig.lc_dir = LC_STARTING, RIGHT
  rig.run(38)
  assert rig.pa._latch and abs(rig.pa.a_pass - 0.5) < 1e-9
  rig.right = False
  rig.run(off_frames - 1)
  assert rig.pa.state == State.FOLLOW and rig.pa.shadow and rig.pa._latch and rig.pa._pass_count == 1
  return rig


class TestOtherSideEdge(unittest.TestCase):
  """An edge of the other side while a pass is active: that pass ends on the cycle, and the edge is then checked as
  a start under the full start check, the quiet rule included. A right-signal shadow pass cannot swallow a left signal."""

  def test_a_left_signal_1_6_s_after_the_right_one_starts_a_real_pass_on_that_cycle(self):
    rig = shadow_right_pass(32)
    rig.prev_out = 0.2    # the planner's previous output: the new pass's start value (the old pass was at 0.5)
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block'], rec['end']), (State.FOLLOW, 0, End.NONE))
    self.assertFalse(rig.pa.shadow)
    self.assertEqual((rig.pa._side, rig.pa._edge_side, rig.pa._pass_count), (Side.LEFT, Side.LEFT, 2))
    # the lift of that cycle is the new pass's: its start value, not the 0.5 the shadow pass had reached
    self.assertTrue(rec['lead_lift'])
    self.assertAlmostEqual(float(rec['mpc']), 0.2, places=6)
    self.assertAlmostEqual(rec['a_pass'], 0.2, places=6)
    rec = rig.run(10)
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertTrue(rec['lead_lift'] and rec['model_lift'])
    self.assertAlmostEqual(rec['a_pass'], 0.2 + 0.3 * 0.5, places=6)

  def test_nothing_of_the_ended_pass_is_left_in_the_new_one(self):
    rig = shadow_right_pass(32)
    rig.left = True
    rig.step()
    pa = rig.pa
    self.assertFalse(pa._latch)                     # the right lane change is not this pass's
    self.assertFalse(pa._lc_idle)
    self.assertEqual(pa._t0, rig.t)
    self.assertEqual(pa._tm_time_s, 0.0)
    self.assertEqual(pa.a_pass, 0.0)                # start value: the planner's previous output
    self.assertEqual(pa._fade, 1.0)
    self.assertEqual(pa._ref[0], rig.t)             # the lead reference is this frame's
    self.assertEqual((pa._t_clear, pa._t_end0, pa._t_model_ok, pa._t_match), (0, 0, rig.t, rig.t))
    self.assertEqual((pa._ending_from, pa._lead_dead, pa._clear_reason), (State.OFF, False, Clear.NONE))
    self.assertEqual(set(pa._t_false.values()), {rig.t})   # the four 0.3 s holds count from this frame
    # the blind-spot hard end is armed although a lane change (the old one, to the right) is in progress
    rig.bs_left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.BLIND_SPOT))

  def test_the_new_pass_runs_frame_for_frame_as_one_with_no_pass_before_it(self):
    # the same inputs with and without the right signal before: from the left edge on, both give the same frames
    runs = []
    for right_signal in (True, False):
      rig = Rig()
      rig.quiet()
      rig.right = right_signal
      rig.step()
      rig.run(2)
      rig.lc_state, rig.lc_dir = LC_STARTING, RIGHT
      rig.run(38)
      rig.right = False
      rig.run(31)
      self.assertEqual(rig.pa._pass_count, 1 if right_signal else 0)
      rig.lc_state, rig.lc_dir = LC_OFF, 0
      rig.left = True
      recs = [rig.step()]
      recs += [rig.step() for _ in range(20)]
      rig.lc_state, rig.lc_dir = LC_STARTING, LEFT
      recs += [rig.step() for _ in range(40)]
      rig.l1 = NO_LEAD
      recs += [rig.step() for _ in range(60)]
      runs.append((recs, rig.pa))
    (after_right, pa_a), (alone, pa_b) = runs
    keys = ('state', 'end', 'a_pass', 'mpc', 'e2e', 'lead_lift', 'model_lift', 'block', 'clear', 'fade', 't')
    for k, (a, b) in enumerate(zip(after_right, alone, strict=True)):
      self.assertEqual([a[x] for x in keys], [b[x] for x in keys], k)
    self.assertEqual({r['state'] for r in alone}, {State.FOLLOW, State.CLEAR, State.ENDING, State.OFF})
    self.assertTrue(any(r['lead_lift'] for r in alone) and any(r['model_lift'] for r in alone))
    self.assertEqual((pa_a._pass_count, pa_b._pass_count), (2, 1))

  def test_a_left_signal_1_0_s_after_the_right_one_is_refused_by_the_quiet_rule(self):
    rig = shadow_right_pass(20)
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['block']), (State.OFF, End.OPPOSITE_BLINKER, Block.BLINKER))
    self.assertEqual((rig.pa._edge_side, rig.pa._pass_count), (Side.LEFT, 1))
    self.assertEqual(rec['a_pass'], 0.0)
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])
    for _ in range(100):   # one pass per signal: nothing starts later on this left signal
      rec = rig.step()
      self.assertEqual(rec['state'], State.OFF)
      self.assertFalse(rec['lead_lift'] or rec['model_lift'])

  def test_one_frame_short_of_the_quiet_time_is_refused_and_exactly_at_it_starts(self):
    rig = shadow_right_pass(29)
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['block']), (State.OFF, End.OPPOSITE_BLINKER, Block.BLINKER))
    rig = shadow_right_pass(30)
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block'], rig.pa.shadow), (State.FOLLOW, 0, False))

  def test_the_left_edge_is_refused_with_its_own_block_bits(self):
    rig = shadow_right_pass(32)
    rig.bs_left = True
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['block']), (State.OFF, End.OPPOSITE_BLINKER, Block.BLIND_SPOT))
    self.assertEqual(rig.pa._edge_side, Side.LEFT)
    rig = shadow_right_pass(32)
    rig.set_room_mph(1.0)
    rig.l1 = lead(rig.l1.dRel, rig.v, radar=False)
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.ROOM | Block.NO_RADAR_LEAD))
    self.assertEqual(rec['end'], End.OPPOSITE_BLINKER)

  def test_the_ended_pass_keeps_the_usual_order_of_hard_ends(self):
    rig = shadow_right_pass(32)
    rig.brake = True
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['block']), (State.OFF, End.BRAKE, Block.PEDAL))

  def test_it_acts_in_clear_and_in_ending_too(self):
    rig = shadow_right_pass(32)
    rig.l1 = NO_LEAD
    rig.until(lambda r: r['state'] == State.CLEAR, 10)
    rig.l1 = lead(60.0, rig.v)
    rig.left = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block'], rig.pa.shadow, rig.pa._pass_count), (State.FOLLOW, 0, False, 2))
    # a real left pass in its ending, then a right edge with the left signal long off
    rig = passing()
    latch(rig)
    rig.left = False
    rig.run(31)
    rig.lc_state, rig.lc_dir = LC_OFF, 0
    rig.l1 = NO_LEAD
    rig.v = rig.set_speed() - 0.4 * MPH   # the target is reached: a soft end
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.TARGET))
    rig.v = rig.set_speed() - 10.0 * MPH
    rig.l1 = lead(60.0, rig.v)
    rig.right = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block'], rig.pa.shadow, rig.pa._pass_count), (State.FOLLOW, 0, True, 2))
    self.assertIs(rec['mpc'], rec['in_mpc'])
    self.assertIs(rec['e2e'], rec['in_e2e'])

  def test_a_right_signal_during_a_left_pass_ends_it_and_starts_in_shadow_only(self):
    rig = passing(frames=40)
    latch(rig)
    rig.left = False
    rig.run(31)
    self.assertEqual(rig.pa.state, State.FOLLOW)
    self.assertTrue(rig.recs[-1]['lead_lift'] and rig.recs[-1]['model_lift'])   # the left pass was lifting
    rig.right = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block']), (State.FOLLOW, 0))
    self.assertTrue(rig.pa.shadow)
    self.assertEqual((rig.pa._side, rig.pa._pass_count), (Side.RIGHT, 2))
    self.assertIs(rec['mpc'], rec['in_mpc'])   # no lift on the cycle of the switch-over
    self.assertIs(rec['e2e'], rec['in_e2e'])
    n = 0
    while rig.pa.state != State.OFF:   # nor on any frame of the shadow pass
      rec = rig.step()
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])
      n += 1
      self.assertLess(n, 400)
    self.assertGreater(n, 20)

  def test_a_right_signal_too_soon_after_the_left_one_ends_the_pass_and_starts_nothing(self):
    rig = passing()
    rig.left, rig.right = False, True   # straight from left to right
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['block']), (State.OFF, End.OPPOSITE_BLINKER, Block.BLINKER))
    self.assertEqual((rig.pa._edge_side, rig.pa._pass_count), (Side.RIGHT, 1))
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])

  def test_hazards_during_a_pass_end_it_and_start_nothing(self):
    rig = passing()
    rig.right = True
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end'], rec['block']), (State.OFF, End.BOTH_BLINKERS, Block.BLINKER))
    self.assertEqual(rig.pa._pass_count, 1)

  def test_an_edge_of_the_passs_own_side_is_still_not_checked(self):
    rig = passing()
    latch(rig)
    rig.left = False
    rig.run(35)
    rig.left = True   # the same side again, long after: the pass goes on, nothing is recorded
    rec = rig.step()
    self.assertEqual((rec['state'], rec['block'], rig.pa._pass_count), (State.FOLLOW, 0, 1))


class TestSwitch(unittest.TestCase):
  def test_off_returns_the_very_same_objects(self):
    rig = Rig(on=False)
    rig.left = True
    for k in range(200):
      if k == 100:
        rig.left = False
      rec = rig.step()
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertEqual(rig.pa.state, State.OFF)
    self.assertFalse(rig.pa._faulted)

  def test_off_reads_only_the_blinkers_and_the_model_time(self):
    rig = Rig(on=False)
    rig.run(3)
    sm = rig.sm()
    rig.sm_override = {'carState': sm['carState']}  # anything else raises KeyError
    rig.sm_override = type('SM', (dict,), {})(rig.sm_override)
    rig.sm_override.logMonoTime = {'modelV2': rig.t + 3 * DT_NS}
    rig.step(advance=False)
    self.assertFalse(rig.pa._faulted)

  def test_on_with_no_pass_returns_the_very_same_objects(self):
    rig = Rig(on=True)
    for _ in range(300):
      rec = rig.step()
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertTrue(rig.pa._setting_on)
    self.assertEqual(rig.pa.state, State.OFF)

  def test_the_setting_is_read_every_3_s(self):
    rig = Rig(on=True)
    rig.run(1)
    self.assertEqual(rig.params.reads, 1)
    rig.run(PARAMS_EVERY_FRAMES - 1)
    self.assertEqual(rig.params.reads, 1)
    rig.run(1)
    self.assertEqual(rig.params.reads, 2)
    self.assertEqual(PARAMS_EVERY_FRAMES, 60)

  def test_switched_on_while_driving(self):
    rig = Rig(on=False)
    rig.run(10)
    rig.params.d["PassAccel"] = True
    rig.run(PARAMS_EVERY_FRAMES)
    self.assertEqual(rig.signal()['state'], State.FOLLOW)

  def test_shadow_returns_the_very_same_objects_through_a_whole_pass(self):
    rig = Rig()
    rec = rig.signal(RIGHT)
    self.assertEqual(rec['state'], State.FOLLOW)
    states = set()
    would = False
    for k in range(200):
      if k == 30:
        rig.l1 = NO_LEAD
      rec = rig.step()
      states.add(rec['state'])
      would |= rig.pa._tm_lead_val is not None or rig.pa._tm_model_val is not None
      self.assertIs(rec['mpc'], rec['in_mpc'])
      self.assertIs(rec['e2e'], rec['in_e2e'])
    self.assertEqual(states, {State.FOLLOW, State.CLEAR, State.ENDING, State.OFF})
    self.assertTrue(would)  # the lifts were computed (and logged), only not applied

  def test_a_left_pass_runs_the_same_states_as_the_shadow_one(self):
    seen = {}
    for side in (LEFT, RIGHT):
      rig = Rig()
      rig.signal(side)
      trace = []
      for k in range(200):
        if k == 30:
          rig.l1 = NO_LEAD
        rec = rig.step()
        trace.append((rec['state'], rec['end'], round(rec['a_pass'], 9)))
      seen[side] = trace
    self.assertEqual(seen[LEFT], seen[RIGHT])

  def test_personality_change_mid_pass_recomputes_the_reference(self):
    rig = passing()
    v0 = rig.pa._v0
    self.assertAlmostEqual(rig.pa._tm_g_ref, 1.75 + 6.0 / v0, places=5)
    rig.personality = AGGRESSIVE
    rec = rig.step()
    self.assertEqual(rec['state'], State.FOLLOW)
    self.assertAlmostEqual(rig.pa._tm_g_ref, 1.25 + 6.0 / v0, places=5)
    rig.v = v0 + 1.0   # the speed at the signal stays the one in the reference
    rig.l1 = lead(rig.l1.dRel, rig.v)
    rig.step()
    self.assertAlmostEqual(rig.pa._tm_g_ref, 1.25 + 6.0 / v0, places=5)

  def test_unknown_personality_ends_the_pass(self):
    rig = passing()
    rig.personality = 7
    rec = rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.NON_FINITE))
