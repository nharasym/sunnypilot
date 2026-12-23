"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): passing acceleration while a caution level is in force (PassAccel.update's hold_off): no pass
# starts, and a pass in progress ends softly (its request ramps down, it never steps off). The passing module's own rig
# steps it; rig.hold_off is what the planner hands over. unittest.TestCase, setUp only, fake params only.
import unittest

from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import Block, End, State
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import DT_S, Rig


class TestNoStart(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()

  def test_a_signal_starts_a_pass_without_a_level(self):
    self.rig.hold_off = False
    rec = self.rig.signal()
    self.assertEqual((rec['state'], rec['block']), (State.FOLLOW, 0))

  def test_nothing_starts_while_held_off(self):
    self.rig.hold_off = True
    rec = self.rig.signal()
    self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.WEATHER_CAUTION))
    self.assertFalse(rec['lead_lift'] or rec['model_lift'])
    for _ in range(200):
      rec = self.rig.step()
      self.assertEqual(rec['state'], State.OFF)
      self.assertFalse(rec['lead_lift'] or rec['model_lift'])
    self.assertEqual(self.rig.pa._pass_count, 0)

  def test_the_level_ending_on_the_same_signal_starts_nothing(self):
    # one pass per signal: the edge was refused, so nothing starts until the next one
    self.rig.hold_off = True
    self.rig.signal()
    self.rig.hold_off = False
    for _ in range(100):
      self.assertEqual(self.rig.step()['state'], State.OFF)

  def test_the_next_signal_after_the_level_has_ended_starts_a_pass(self):
    self.rig.hold_off = True
    self.assertEqual(self.rig.signal()['state'], State.OFF)
    again = Rig()
    again.hold_off = True
    for _ in range(40):
      again.step()
    again.hold_off = False
    for _ in range(40):
      again.step()
    rec = again.signal()
    self.assertEqual((rec['state'], rec['block']), (State.FOLLOW, 0))
    self.assertEqual(again.pa._pass_count, 1)

  def test_anything_but_false_holds_off(self):
    for value in (1, "yes", None, 0, object()):
      rig = Rig()
      rig.hold_off = value
      rec = rig.signal()
      self.assertEqual((rec['state'], rec['block']), (State.OFF, Block.WEATHER_CAUTION), repr(value))

  def test_the_bit_joins_the_other_failed_conditions(self):
    self.rig.hold_off = True
    self.rig.fcw = True
    rec = self.rig.signal()
    self.assertEqual(rec['block'], Block.WEATHER_CAUTION | Block.FCW)


class TestSoftEnd(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    rec = self.rig.signal()
    assert rec['state'] == State.FOLLOW, rec
    self.rig.run(30)
    assert self.rig.pa.state == State.FOLLOW and self.rig.pa.a_pass > 0.2, self.rig.pa.a_pass

  def test_a_running_pass_goes_to_ending_with_the_reason(self):
    self.rig.hold_off = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.WEATHER_CAUTION))

  def test_the_request_ramps_down_and_never_steps(self):
    prev = self.rig.pa.a_pass
    self.rig.hold_off = True
    frames = 0
    while True:
      rec = self.rig.step()
      frames += 1
      if rec['state'] == State.OFF:
        break
      self.assertEqual(rec['state'], State.ENDING)
      self.assertLess(rec['a_pass'], prev)
      self.assertLessEqual(prev - rec['a_pass'], C.END_RAMP * DT_S + 1e-9)
      prev = rec['a_pass']
      self.assertLess(frames, 400)
    self.assertEqual(rec['end'], End.WEATHER_CAUTION)
    self.assertGreater(frames, 3)

  def test_it_does_not_come_back_when_the_level_ends(self):
    self.rig.hold_off = True
    self.rig.until(lambda r: r['state'] == State.OFF, 400)
    self.rig.hold_off = False
    for _ in range(100):
      self.assertEqual(self.rig.step()['state'], State.OFF)
    self.assertEqual(self.rig.pa._pass_count, 1)

  def test_it_is_named_first_among_the_soft_ends(self):
    self.rig.hold_off = True
    self.rig.left = False   # the signal goes off on the same frame
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.ENDING, End.WEATHER_CAUTION))

  def test_a_hard_end_still_wins(self):
    self.rig.hold_off = True
    self.rig.brake = True
    rec = self.rig.step()
    self.assertEqual((rec['state'], rec['end']), (State.OFF, End.BRAKE))


if __name__ == "__main__":
  unittest.main()
