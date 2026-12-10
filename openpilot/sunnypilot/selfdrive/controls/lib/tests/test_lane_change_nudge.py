"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-SYNC(#39549) 2026-12-09: comma 8201ea4179 "lane change: don't count a wheel pressed through engage". A steering press is the
# lane-change nudge only if it began after lateral control engaged; a wheel already held when lateral comes back is ignored until it is
# released and pressed again. On this car lateral control comes back at every 20 mph crossing with a blinker on (blinker pause at the
# owner's 20 mph minimum = the lane-change minimum), so a wheel still held through the re-engage started a lane change about 3 times per
# engaged hour (44 of 458 starts in 13.5 h of logs, Oct-Dec 2026, 27 of them at turn exits toward the turn side; the driver fought half).
# These tests drive the REAL DesireHelper frame by frame with a fake CarState. The sunnypilot controllers inside it read params at
# construction and every 50 frames: the owner's modes (nudge, no BSM delay, lane turn off) are pinned on the INSTANCES, never by patching
# a module (the on-device gate runs every module in one process and stops no patcher), so nothing is written and the result does not
# depend on the device's settings. Runs under the on-device gate shim (unittest.TestCase with setUp).
import os
import re
import unittest
from types import SimpleNamespace

from openpilot.cereal import log
import openpilot.selfdrive.controls.lib.desire_helper as desire_helper_module
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN, DesireHelper
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode

State = log.LaneChangeState
Desire = log.Desire
ROOT = os.path.abspath(os.path.join(os.path.dirname(desire_helper_module.__file__), *[".."] * 4))
DESIRE_HELPER = desire_helper_module.__file__
RUNNERS = (os.path.join(ROOT, "openpilot", "selfdrive", "modeld", "modeld.py"), os.path.join(ROOT, "openpilot", "sunnypilot", "modeld_v2", "modeld.py"))
V = 12.0  # m/s, 27 mph: above the 20 mph lane-change minimum
HELD_LEFT = {"blinker": "left", "pressed": True, "torque": 200.0}
LATCH_LINE = "self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)"


def cs(blinker="", pressed=False, torque=0.0, v=V):
  """A fake CarState: blinker 'left' / 'right' / ''; the wheel pressed (Toyota: |driver torque| > 100) with torque + = left."""
  return SimpleNamespace(vEgo=v, leftBlinker=blinker == "left", rightBlinker=blinker == "right", steeringPressed=pressed,
                         steeringTorque=torque, leftBlindspot=False, rightBlindspot=False, brakePressed=False)


def pinned_desire_helper():
  dh = DesireHelper()
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE  # the owner's mode: the wheel nudge is the only start trigger
  dh.alc.lane_change_bsm_delay = False
  dh.alc.read_params = lambda: None
  dh.lane_turn_controller.enabled = False
  dh.lane_turn_controller.read_params = lambda: None
  return dh


class TestLaneChangeNudge(unittest.TestCase):
  def setUp(self):
    self.dh = pinned_desire_helper()

  def step(self, carstate, lateral_active=True, n=1):
    for _ in range(n):
      self.dh.update(carstate, lateral_active, 0.0)  # lane_change_prob 0: the model has not started moving over
    return self.dh.lane_change_state

  def test_a_wheel_held_through_the_engage_is_not_a_nudge(self):
    self.assertLess(LANE_CHANGE_SPEED_MIN, V)
    held = cs(**HELD_LEFT)  # a left turn: blinker on, the wheel held into the turn, lateral paused below 20 mph
    self.assertEqual(self.step(held, lateral_active=False, n=20), State.off)
    seen = set()
    for _ in range(40):  # 2 s after the 20 mph crossing brings lateral back, the wheel still held into the turn
      seen.add(self.step(held))
      self.assertEqual(self.dh.desire, Desire.none)
    self.assertEqual(seen, {State.preLaneChange})  # the blinker edge is honoured as upstream does; the held wheel is not the nudge

  def test_let_go_and_press_again_starts(self):
    held = cs(**HELD_LEFT)
    self.step(held, lateral_active=False, n=20)
    self.assertEqual(self.step(held, n=10), State.preLaneChange)
    self.assertEqual(self.step(cs("left"), n=2), State.preLaneChange)  # hands relax on the wheel: no press
    self.assertEqual(self.step(held), State.laneChangeStarting)  # a fresh press toward the blinker: the nudge
    self.assertEqual(self.dh.desire, Desire.laneChangeLeft)

  def test_a_press_that_begins_as_lateral_comes_back_counts(self):
    self.step(cs("left"), lateral_active=False, n=20)  # blinker on through the pause, hands relaxed
    self.assertEqual(self.step(cs(**HELD_LEFT)), State.preLaneChange)  # the rise frame: the blinker edge
    self.assertEqual(self.step(cs(**HELD_LEFT)), State.laneChangeStarting)  # pressed since the rise, not before: a nudge
    self.assertEqual(self.dh.desire, Desire.laneChangeLeft)

  def test_the_block_survives_another_pause(self):
    held = cs(**HELD_LEFT)
    self.step(held, lateral_active=False, n=20)
    self.assertEqual(self.step(held, n=10), State.preLaneChange)
    self.assertEqual(self.step(held, lateral_active=False, n=10), State.off)  # back under 20 mph: paused again
    self.assertEqual({self.step(held) for _ in range(20)}, {State.preLaneChange})  # and back up, still held: still no nudge

  def test_the_usual_nudge_is_unchanged(self):
    for side, torque in (("left", 200.0), ("right", -200.0)):
      with self.subTest(side=side):
        self.dh = pinned_desire_helper()
        self.assertEqual(self.step(cs(), n=20), State.off)  # engaged, hands relaxed
        self.assertEqual(self.step(cs(side), n=5), State.preLaneChange)  # blinker on while engaged: waiting for the nudge
        self.assertEqual(self.step(cs(side, pressed=True, torque=-torque), n=5), State.preLaneChange)  # pushing the wrong way: nothing
        self.assertEqual(self.step(cs(side, pressed=True, torque=torque)), State.laneChangeStarting)  # toward the blinker: the nudge
        self.assertEqual(self.dh.desire, Desire.laneChangeLeft if side == "left" else Desire.laneChangeRight)
        self.assertEqual(self.step(cs(), n=12), State.off)  # blinker off: over once the 0.5 s start window has run, as before

  def test_a_press_from_before_a_pause_must_be_renewed(self):
    pressed = cs(pressed=True, torque=200.0)  # no blinker: a press that began while engaged counts, and asks for nothing
    self.assertEqual(self.step(cs(), n=20), State.off)
    self.assertEqual(self.step(pressed, n=10), State.off)
    self.assertTrue(self.dh.steering_pressed)
    self.assertEqual(self.step(pressed, lateral_active=False, n=10), State.off)  # under 20 mph: paused, the wheel still held
    self.assertFalse(self.dh.steering_pressed)  # the pause ends the press's standing; it is not renewed by holding on
    self.assertEqual({self.step(cs(**HELD_LEFT)) for _ in range(20)}, {State.preLaneChange})  # back up with the blinker on: no nudge

  def test_a_release_ends_the_press(self):
    self.assertEqual(self.step(cs(), n=20), State.off)
    self.assertEqual(self.step(cs(pressed=True, torque=200.0), n=10), State.off)  # a press while engaged, no blinker
    self.assertEqual(self.step(cs(), n=2), State.off)  # released
    self.assertFalse(self.dh.steering_pressed)
    hands_resting = cs("left", pressed=False, torque=40.0)  # blinker on, a little same-side torque under the press threshold
    self.assertEqual({self.step(hands_resting) for _ in range(20)}, {State.preLaneChange})  # the earlier press is spent: no nudge

  def test_source_contract(self):
    with open(DESIRE_HELPER) as f:
      src = f.read()
    self.assertEqual(src.count("HL-SYNC(#39549)"), 2)
    self.assertEqual(src.count(LATCH_LINE), 1)
    self.assertEqual(src.count("self.prev_steering_pressed = carstate.steeringPressed"), 1)
    self.assertIn("torque_applied = self.steering_pressed and", src)
    self.assertNotIn("torque_applied = carstate.steeringPressed", src)  # the level-triggered nudge is gone
    self.assertEqual(src.count("carstate.steeringPressed"), 2)  # read only into the latch and its previous-frame memory
    for runner in RUNNERS:  # both runners feed the helper lateral control's own active flag (read as text, never imported)
      with open(runner) as f:
        self.assertRegex(f.read(), re.compile(r"^\s*DH\.update\(sm\['carState'\], sm\['carControl'\]\.latActive, lane_change_prob", re.M))


if __name__ == "__main__":
  unittest.main()
