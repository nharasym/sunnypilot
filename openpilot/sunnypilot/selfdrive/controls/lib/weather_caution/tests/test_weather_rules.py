"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the planner's rules: the slip latch (start, restart, expiry, speed line, hand-driven), which
# lights count (the speed as the light comes on, wheel spin while pulling away, the recorded lights), the forced level,
# level and reason, the gap lock, the limit and its ramps, the boost fade, the switch, the announcement, a car without
# openpilot longitudinal control, and what a fault does. unittest.TestCase, setUp only, fake params only (runs under
# the on-device shim too).
import math
import unittest
from unittest.mock import patch

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.sunnypilot.car.toyota import slip_pause
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import Level, Reason
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import (
  AGGRESSIVE, DT_NS, DT_S, MPH, RELAXED, STANDARD, BrokenParams, FakeParams, Rig, car_params,
)

SECOND = 1_000_000_000


class TestNumbers(unittest.TestCase):
  def test_the_numbers(self):
    self.assertAlmostEqual(W.SLIP_MIN_SPEED, 25.0 * MPH, places=3)
    self.assertEqual(W.SLIP_HOLD_S, 600.0)
    self.assertEqual((W.LIMIT_WET, W.LIMIT_ICY), (1.2, 0.8))
    self.assertEqual((W.RAMP, W.RAMP_SLIP_DOWN), (0.5, 1.0))
    self.assertEqual((W.BOOST_FADE_OUT_S, W.BOOST_FADE_IN_S), (0.5, 2.0))
    self.assertEqual(ACCEL_MAX, 2.0)

  def test_pulling_away_is_slip_pauses_own_launch(self):
    self.assertAlmostEqual(W.LAUNCH_SLOW_SPEED, slip_pause.SLOW_MPH * MPH, places=3)
    self.assertAlmostEqual(W.LAUNCH_MAX_SPEED, slip_pause.CEILING_MPH * MPH, places=3)
    self.assertEqual(W.LAUNCH_WINDOW_S, slip_pause.SLOW_WINDOW_S)
    self.assertEqual((slip_pause.SLOW_MPH, slip_pause.SLOW_WINDOW_S, slip_pause.CEILING_MPH), (10.0, 10.0, 35.0))
    self.assertLess(W.LAUNCH_SLOW_SPEED, W.SLIP_MIN_SPEED)
    self.assertLess(W.SLIP_MIN_SPEED, W.LAUNCH_MAX_SPEED)

  def test_the_announcement_numbers(self):
    self.assertEqual((W.ANNOUNCE_S, W.ANNOUNCE_SEEN_S, W.ANNOUNCE_QUIET_S), (5.0, 3.0, 1.5))
    self.assertEqual((W.ANNOUNCE_FRAMES, W.ANNOUNCE_SEEN_FRAMES, W.ANNOUNCE_QUIET_FRAMES), (100, 60, 30))
    # the wait covers Slip Pause's steering pause, which outlasts the light by HOLD_S
    self.assertGreater(W.ANNOUNCE_QUIET_S, slip_pause.HOLD_S)

  def test_every_level_has_a_limit_and_none_can_brake(self):
    self.assertEqual(W.LIMITS, {Level.NORMAL: 2.0, Level.WET: 1.2, Level.ICY: 0.8, Level.SLIP: 0.8})
    self.assertEqual(W.LIMIT_FLOOR, 0.8)
    self.assertTrue(all(0.0 < v <= ACCEL_MAX for v in W.LIMITS.values()))

  def test_a_stricter_level_is_a_higher_number(self):
    self.assertEqual((Level.NORMAL, Level.WET, Level.ICY, Level.SLIP), (0, 1, 2, 3))


class TestPureRules(unittest.TestCase):
  def test_slip_starts(self):
    line = W.SLIP_MIN_SPEED
    for lamp, v, want in ((True, line, True), (True, line + 10.0, True), (True, line - 0.01, False), (True, 0.0, False),
                          (False, 30.0, False), (True, math.nan, False), (True, math.inf, False), (True, -30.0, False),
                          (0, 30.0, False), (1, 30.0, True), (4, 30.0, True), (7, 30.0, True)):   # the 3-bit value as received
      self.assertEqual(W.slip_starts(lamp, v), want, (lamp, v))

  def test_slip_starts_ignores_wheel_spin_while_pulling_away(self):
    line, top, window = W.SLIP_MIN_SPEED, W.LAUNCH_MAX_SPEED, W.LAUNCH_WINDOW_S
    for v, since_slow, want in ((line, 0.0, False), (line + 1.0, 5.0, False), (top - 0.01, window, False),   # pulling away
                                (top - 0.01, window + 0.01, True), (top, 0.0, True), (top + 5.0, 3.0, True),  # not any more
                                (line, math.inf, True), (line, -1.0, True), (line, math.nan, True),          # never slow
                                (line - 0.01, math.inf, False), (line - 0.01, 3.0, False)):
      self.assertEqual(W.slip_starts(True, v, since_slow), want, (v, since_slow))
      self.assertFalse(W.slip_starts(0, v, since_slow))

  def test_since(self):
    self.assertEqual(W.since(5 * SECOND, None), math.inf)
    self.assertEqual(W.since(5 * SECOND, 3 * SECOND), 2.0)
    self.assertEqual(W.since(3 * SECOND, 5 * SECOND), -2.0)

  def test_hold_left(self):
    t0 = 500 * SECOND
    self.assertEqual(W.hold_left(t0, None), 0.0)
    self.assertEqual(W.hold_left(t0, t0), 600.0)
    self.assertEqual(W.hold_left(t0 + 1 * SECOND, t0), 599.0)
    self.assertAlmostEqual(W.hold_left(t0 + 600 * SECOND - DT_NS, t0), DT_S)
    self.assertEqual(W.hold_left(t0 + 600 * SECOND, t0), 0.0)
    self.assertEqual(W.hold_left(t0 + 5000 * SECOND, t0), 0.0)

  def test_a_clock_that_went_back_ends_the_hold(self):
    self.assertEqual(W.hold_left(499 * SECOND, 500 * SECOND), 0.0)

  def test_forced_level(self):
    for value, want in ((None, 0), (0, 0), (1, 1), (2, 2), (3, 3), (4, 0), (-1, 0), ("2", 2), (b"3", 3), ("x", 0), (b"", 0),
                        (2.0, 2), (True, 1), ([], 0)):
      self.assertEqual(W.forced_level(value), want, repr(value))

  def test_resolve(self):
    self.assertEqual(W.resolve(False, 0), (Level.NORMAL, Reason.NONE))
    self.assertEqual(W.resolve(True, 0), (Level.SLIP, Reason.SLIP))
    self.assertEqual(W.resolve(False, Level.WET), (Level.WET, Reason.FORCED))
    self.assertEqual(W.resolve(False, Level.ICY), (Level.ICY, Reason.FORCED))
    self.assertEqual(W.resolve(False, Level.SLIP), (Level.SLIP, Reason.FORCED))
    for forced in (Level.WET, Level.ICY, Level.SLIP):
      self.assertEqual(W.resolve(True, forced), (Level.SLIP, Reason.SLIP))
    self.assertEqual(W.resolve(False, 9), (Level.NORMAL, Reason.NONE))

  def test_next_limit_moves_at_the_ramp(self):
    self.assertAlmostEqual(W.next_limit(2.0, 0.8, DT_S, False, False, 0.0), 2.0 - 0.5 * DT_S)
    self.assertAlmostEqual(W.next_limit(2.0, 0.8, DT_S, True, False, 0.0), 2.0 - 1.0 * DT_S)
    self.assertAlmostEqual(W.next_limit(0.8, 2.0, DT_S, False, False, 0.0), 0.8 + 0.5 * DT_S)
    self.assertAlmostEqual(W.next_limit(0.8, 2.0, DT_S, True, False, 0.0), 0.8 + 0.5 * DT_S)   # up is never faster
    self.assertEqual(W.next_limit(0.81, 0.8, DT_S, False, False, 0.0), 0.8)
    self.assertEqual(W.next_limit(1.99, 2.0, DT_S, False, False, 0.0), 2.0)
    self.assertAlmostEqual(W.next_limit(0.8, 1.2, DT_S, False, False, 0.0), 0.825)

  def test_next_limit_follows_the_car_while_the_driver_drives(self):
    self.assertEqual(W.next_limit(0.8, 0.8, DT_S, True, True, 1.7), 1.7)
    self.assertEqual(W.next_limit(0.8, 0.8, DT_S, True, True, 5.0), 2.0)
    self.assertEqual(W.next_limit(1.7, 0.8, DT_S, True, True, -1.0), 0.8)
    self.assertEqual(W.next_limit(1.0, 2.0, DT_S, False, True, 0.3), 2.0)
    self.assertEqual(W.next_limit(1.5, 0.8, DT_S, False, True, math.nan), 1.5)

  def test_next_limit_stays_inside_its_range(self):
    for limit in (-5.0, 0.0, 0.8, 1.3, 2.0, 9.0, math.nan, math.inf, -math.inf):
      for target in (-1.0, 0.8, 1.2, 2.0, 7.0):
        for reset in (False, True):
          for a in (-4.0, 0.0, 1.0, 3.0, math.nan, math.inf):
            new = W.next_limit(limit, target, DT_S, False, reset, a)
            self.assertTrue(0.8 <= new <= 2.0, (limit, target, reset, a, new))

  def test_next_fade(self):
    self.assertAlmostEqual(W.next_fade(1.0, True, DT_S), 0.9)
    self.assertAlmostEqual(W.next_fade(0.0, False, DT_S), 0.025)
    self.assertEqual(W.next_fade(0.05, True, DT_S), 0.0)
    self.assertEqual(W.next_fade(0.99, False, DT_S), 1.0)
    self.assertEqual(W.next_fade(math.nan, True, DT_S), 0.0)
    self.assertEqual(W.next_fade(math.nan, False, DT_S), 1.0)


class TestSlipLatch(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.step()

  def test_nothing_without_a_light(self):
    for _ in range(200):
      out = self.rig.step()
      self.assertEqual((out['level'], out['reason'], out['locked'], out['left']), (Level.NORMAL, Reason.NONE, False, 0.0))
      self.assertEqual(out['personality'], AGGRESSIVE)

  def test_a_light_above_the_line_starts_the_level_on_that_frame(self):
    out = self.rig.slip(v=W.SLIP_MIN_SPEED)
    self.assertEqual((out['level'], out['reason'], out['locked'], out['blocked']), (Level.SLIP, Reason.SLIP, True, True))
    self.assertEqual(out['left'], 600.0)
    self.assertEqual(out['personality'], RELAXED)
    self.assertEqual(self.rig.wc._slip_count, 1)

  def test_a_light_below_the_line_starts_nothing(self):
    for v in (0.0, 3.0, W.SLIP_MIN_SPEED - 0.05):
      out = self.rig.slip(v=v)
      self.assertEqual((out['level'], out['locked'], out['left']), (Level.NORMAL, False, 0.0), v)
    self.assertEqual(self.rig.wc._slip_count, 0)

  def test_it_lasts_ten_minutes_from_the_last_light(self):
    t0 = self.rig.slip()['t']
    while True:
      out = self.rig.step()
      if out['level'] != Level.SLIP:
        break
    self.assertEqual(out['t'] - t0, 600 * SECOND)
    self.assertEqual((out['level'], out['reason'], out['locked'], out['left']), (Level.NORMAL, Reason.NONE, False, 0.0))
    self.assertEqual(out['personality'], AGGRESSIVE)

  def test_a_new_light_starts_the_time_again(self):
    self.rig.slip()
    out = self.rig.seconds(400.0)
    self.assertAlmostEqual(out['left'], 200.0, places=2)
    out = self.rig.slip()
    self.assertEqual(out['left'], 600.0)
    out = self.rig.seconds(599.0)
    self.assertEqual(out['level'], Level.SLIP)
    self.assertEqual(self.rig.wc._slip_count, 2)

  def test_a_light_held_on_counts_once_and_times_from_its_last_frame(self):
    self.rig.run(40, lamp=True)
    out = self.rig.step(lamp=False)
    self.assertAlmostEqual(out['left'], 600.0 - DT_S)
    self.assertEqual(self.rig.wc._slip_count, 1)

  def test_a_light_below_the_line_does_not_extend_a_running_hold(self):
    self.rig.slip()
    self.rig.seconds(300.0)
    out = self.rig.slip(v=5.0)
    self.assertAlmostEqual(out['left'], 300.0 - DT_S, places=2)
    self.assertEqual(self.rig.wc._slip_count, 1)

  def test_hand_driven_counts_too(self):
    out = self.rig.step(lamp=True, reset=True)
    self.assertEqual((out['level'], out['locked']), (Level.SLIP, True))

  def test_a_clock_jump_back_ends_it(self):
    self.rig.slip()
    self.rig.seconds(5.0)
    self.rig.t -= 60 * SECOND
    out = self.rig.step()
    self.assertEqual((out['level'], out['locked']), (Level.NORMAL, False))
    self.assertEqual(self.rig.step()['level'], Level.NORMAL)

  def test_a_clock_jump_forward_ends_it(self):
    self.rig.slip()
    self.rig.t += 601 * SECOND
    self.assertEqual(self.rig.step()['level'], Level.NORMAL)

  def test_a_new_object_remembers_nothing(self):
    self.rig.slip()
    again = Rig()
    self.assertEqual(again.step()['level'], Level.NORMAL)

  def test_an_expired_light_is_forgotten_for_good(self):
    # a clock that goes back to before the expiry must not bring the level back
    t0 = self.rig.slip()['t']
    self.rig.t = t0 + 601 * SECOND
    self.assertEqual(self.rig.step()['level'], Level.NORMAL)
    self.rig.t = t0 + 100 * SECOND
    for _ in range(5):
      self.assertEqual(self.rig.step()['level'], Level.NORMAL)


# The slip lights on record, as (mph as the light came on, mph as it went out, seconds lit, seconds since the car was at
# 10 mph or less as the light came on; None: not within the minute before). The first 23 are wheel spin while pulling
# away, the next two a spin while already rolling, the last four standing water at speed.
RECORDED_PULLING_AWAY = (
  (12.2, 18.9, 0.89, 0.6), (13.3, 21.0, 1.20, 0.7), (22.6, 29.0, 1.13, 2.3), (5.1, 10.1, 1.01, 0.0), (13.0, 17.0, 1.16, 0.9),
  (16.5, 21.4, 1.00, 2.1), (20.1, 25.0, 0.90, 1.0), (11.8, 15.7, 0.93, 0.3), (11.5, 17.2, 1.01, 0.4), (16.8, 24.3, 1.01, 1.5),
  (20.7, 27.9, 0.90, 1.4), (21.6, 26.4, 0.90, 6.6), (11.9, 18.0, 1.19, 0.7), (18.3, 20.7, 0.95, 2.5), (21.9, 28.5, 1.12, 3.1),
  (9.9, 14.1, 1.12, 0.0), (16.7, 24.9, 1.18, 0.8), (17.2, 25.3, 0.92, 0.7), (10.1, 14.5, 0.97, 0.2), (21.0, 25.0, 0.90, 2.7),
  (16.6, 26.1, 1.11, 0.7), (20.0, 22.7, 0.90, 2.1), (20.0, 26.7, 1.25, 2.5),
)
RECORDED_AT_SPEED = (
  (37.6, 41.6, 1.08, None), (29.4, 35.4, 0.99, 57.0),
  (58.0, 58.0, 0.90, None), (61.0, 61.0, 1.06, None), (62.0, 62.0, 0.95, None), (64.0, 64.0, 1.00, None),
)


class TestLightComesOn(unittest.TestCase):
  """The speed is taken as the light comes on and holds while it stays lit; wheel spin while pulling away starts
  nothing."""

  def setUp(self):
    self.rig = Rig()
    self.rig.step()

  def light(self, on_mph: float, off_mph: float, lit_s: float) -> dict:
    """One light, the speed going evenly from on_mph to off_mph; the output of its last lit frame."""
    n = max(2, int(round(lit_s / DT_S)))
    out = {}
    for k in range(n):
      out = self.rig.step(lamp=4, v=(on_mph + (off_mph - on_mph) * k / (n - 1)) * MPH)
    self.rig.lamp = 0
    return out

  def after_standing(self, frames: int, mph: float = 20.0) -> None:
    """One frame standing still, then `frames` frames rolling: the next frame is (frames + 1) * 0.05 s after it."""
    self.rig.step(v=0.0)
    if frames:
      self.rig.run(frames, v=mph * MPH)

  def test_on_below_the_line_and_still_lit_above_it_starts_nothing(self):
    self.rig.v = 20.0 * MPH
    out = self.light(22.6, 29.0, 1.13)
    self.assertEqual((out['level'], out['locked'], out['left']), (Level.NORMAL, False, 0.0))
    self.assertEqual(self.rig.seconds(2.0, v=31.0 * MPH)['level'], Level.NORMAL)
    self.assertEqual(self.rig.wc._slip_count, 0)

  def test_on_above_the_line_counts_for_as_long_as_it_is_lit(self):
    out = self.light(29.4, 35.4, 0.99)
    self.assertEqual((out['level'], out['reason'], out['left']), (Level.SLIP, Reason.SLIP, 600.0))
    self.assertEqual(self.rig.wc._slip_count, 1)

  def test_the_speed_is_not_read_again_while_the_light_stays_lit(self):
    # on at 60 mph, braked to walking pace with the light still lit: the same counted light
    out = self.light(60.0, 5.0, 3.0)
    self.assertEqual((out['level'], out['left']), (Level.SLIP, 600.0))
    self.assertEqual(self.rig.wc._slip_count, 1)

  def test_pulling_away_is_ignored_below_35_mph(self):
    self.after_standing(100)
    out = self.light(27.0, 31.0, 1.0)
    self.assertEqual((out['level'], out['locked']), (Level.NORMAL, False))
    self.assertEqual(self.rig.wc._slip_count, 0)

  def test_pulling_away_ends_at_35_mph(self):
    self.after_standing(100)
    self.assertEqual(self.light(34.9, 37.0, 1.0)['level'], Level.NORMAL)
    self.rig.step()
    self.assertEqual(self.light(35.1, 37.0, 1.0)['level'], Level.SLIP)

  def test_pulling_away_ends_ten_seconds_after_the_slow_moment(self):
    self.after_standing(199)   # the light comes on 10.00 s after the standing frame
    self.assertEqual(self.light(27.0, 31.0, 1.0)['level'], Level.NORMAL)
    again = Rig()
    again.step()
    again.step(v=0.0)
    again.run(200, v=20.0 * MPH)   # 10.05 s
    self.assertEqual(again.step(lamp=4, v=27.0 * MPH)['level'], Level.SLIP)

  def test_the_slow_line_is_10_mph(self):
    self.rig.step(v=10.5 * MPH)   # slow, but not that slow
    self.rig.run(20, v=20.0 * MPH)
    self.assertEqual(self.light(27.0, 31.0, 1.0)['level'], Level.SLIP)

  def test_a_second_light_in_the_same_launch_is_ignored_too(self):
    self.after_standing(40, mph=12.0)
    self.assertEqual(self.light(16.7, 24.9, 1.18)['level'], Level.NORMAL)
    self.rig.run(10, v=25.5 * MPH)
    self.assertEqual(self.light(26.0, 30.0, 0.9)['level'], Level.NORMAL)
    self.assertEqual(self.rig.wc._slip_count, 0)

  def test_a_light_that_came_on_while_parked_never_counts(self):
    self.rig.step(lamp=4, v=0.0)
    for mph in (5.0, 20.0, 30.0, 50.0, 70.0):
      self.assertEqual(self.rig.seconds(15.0, v=mph * MPH)['level'], Level.NORMAL, mph)
    self.assertEqual(self.rig.wc._slip_count, 0)

  def test_a_light_that_goes_out_and_comes_on_again_is_judged_again(self):
    self.rig.v = 20.0 * MPH
    self.assertEqual(self.light(20.0, 24.0, 1.0)['level'], Level.NORMAL)
    self.rig.step(v=25.0 * MPH)
    self.assertEqual(self.light(26.0, 30.0, 1.0)['level'], Level.SLIP)

  def test_a_light_already_lit_when_the_switch_comes_on_is_judged_then(self):
    rig = Rig(on=False)
    rig.run(10, lamp=4, v=50.0 * MPH)
    rig.params.d[W.PARAM] = True
    out = rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual(out['level'], Level.SLIP)

  def test_a_launch_spin_does_not_extend_a_running_hold(self):
    self.rig.slip()
    self.rig.seconds(300.0)
    self.after_standing(40, mph=12.0)
    out = self.light(22.6, 29.0, 1.13)
    self.assertEqual(out['level'], Level.SLIP)
    self.assertLess(out['left'], 300.0)
    self.assertEqual(self.rig.wc._slip_count, 1)

  def test_none_of_the_recorded_launch_spins_starts_it(self):
    self.assertEqual(len(RECORDED_PULLING_AWAY), 23)
    lit_above_the_line = 0
    for on_mph, off_mph, lit_s, since_slow in RECORDED_PULLING_AWAY:
      rig = Rig()
      rig.step()
      rig.step(v=5.0 * MPH)
      frames = int(round(since_slow / DT_S)) - 1
      if frames > 0:
        rig.run(frames, v=on_mph * MPH)
      self.rig = rig
      out = self.light(on_mph, off_mph, lit_s)
      self.assertEqual((out['level'], rig.wc._slip_count), (Level.NORMAL, 0), (on_mph, off_mph))
      self.assertEqual(rig.seconds(5.0, v=off_mph * MPH)['level'], Level.NORMAL)
      lit_above_the_line += off_mph > 25.0
    self.assertEqual(lit_above_the_line, 7)   # why the speed is taken as the light comes on

  def test_the_recorded_lights_at_speed_all_start_it(self):
    for on_mph, off_mph, lit_s, since_slow in RECORDED_AT_SPEED:
      rig = Rig()
      rig.step()
      if since_slow is not None:
        rig.step(v=5.0 * MPH)
        rig.seconds(since_slow, v=on_mph * MPH)
      self.rig = rig
      out = self.light(on_mph, off_mph, lit_s)
      self.assertEqual((out['level'], out['left'], rig.wc._slip_count), (Level.SLIP, 600.0, 1), (on_mph, off_mph))


class TestGap(unittest.TestCase):
  def test_relaxed_while_locked_whatever_the_setting(self):
    for setting in (AGGRESSIVE, STANDARD, RELAXED):
      rig = Rig()
      rig.personality = setting
      self.assertEqual(rig.step()['personality'], setting)
      self.assertEqual(rig.slip()['personality'], RELAXED)
      self.assertEqual(rig.seconds(599.0)['personality'], RELAXED)
      self.assertEqual(rig.seconds(2.0)['personality'], setting)

  def test_the_setting_object_itself_comes_back_when_not_locked(self):
    rig = Rig()
    rig.step()
    token = object()
    self.assertIs(rig.wc.personality(token), token)


class TestLimit(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.request = 2.0
    self.rig.step()

  def test_no_limit_without_a_level(self):
    for request in (2.0, 1.3, 0.0, -3.5):
      out = self.rig.step(request=request)
      self.assertEqual((out['a'], out['limit']), (request, 2.0))
      self.assertFalse(self.rig.wc._limiting)

  def test_slip_comes_down_at_one_and_never_steps(self):
    prev = self.rig.slip()['a']
    self.assertAlmostEqual(prev, 2.0 - 1.0 * DT_S)
    for _ in range(40):
      out = self.rig.step()
      self.assertLessEqual(prev - out['a'], 1.0 * DT_S + 1e-9)
      self.assertGreaterEqual(out['a'], 0.8)
      prev = out['a']
    self.assertEqual(prev, 0.8)
    self.assertTrue(self.rig.wc._limiting)

  def test_it_takes_1_2_s_to_reach_the_slip_limit(self):
    self.rig.slip()
    self.assertGreater(self.rig.seconds(1.1)['limit'], 0.8)
    self.assertEqual(self.rig.seconds(0.1)['limit'], 0.8)

  def test_a_request_under_the_limit_is_untouched(self):
    self.rig.slip()
    self.rig.seconds(5.0)
    for request in (0.8, 0.5, 0.0, -1.0, -3.5):
      out = self.rig.step(request=request)
      self.assertEqual(out['a'], request)
      self.assertFalse(self.rig.wc._limiting)

  def test_the_limit_never_asks_for_braking(self):
    self.rig.slip()
    for i in range(400):
      request = -3.5 + (i % 23) * 0.25
      out = self.rig.step(request=request)
      self.assertEqual(out['a'], min(request, out['limit']))
      self.assertGreaterEqual(out['limit'], 0.8)

  def test_release_goes_up_at_half_and_never_steps(self):
    self.rig.slip()
    out = self.rig.seconds(600.0 - DT_S)
    self.assertEqual((out['level'], out['a']), (Level.SLIP, 0.8))
    prev = out['a']
    for i in range(60):
      out = self.rig.step()
      self.assertEqual(out['level'], Level.NORMAL)
      self.assertLessEqual(out['a'] - prev, 0.5 * DT_S + 1e-9)
      prev = out['a']
      if i == 46:
        self.assertLess(prev, 2.0)
    self.assertEqual(prev, 2.0)

  def test_a_request_that_is_not_a_number_passes_through(self):
    self.rig.slip()
    self.rig.seconds(3.0)
    self.assertTrue(math.isnan(self.rig.step(request=math.nan)['a']))
    self.assertEqual(self.rig.step(request=1.5)['a'], 0.8)
    self.assertFalse(self.rig.wc.faulted)

  def test_the_request_object_itself_comes_back_when_not_limited(self):
    self.rig.slip()
    self.rig.seconds(3.0)
    token = 0.25
    self.assertIs(self.rig.wc.limit(token, False), token)

  def test_while_the_driver_drives_the_limit_follows_the_car(self):
    self.rig.slip()
    self.rig.seconds(3.0)
    out = self.rig.step(reset=True, request=1.9)
    self.assertEqual((out['a'], out['limit']), (1.9, 1.9))
    out = self.rig.step(reset=True, request=0.2)
    self.assertEqual((out['a'], out['limit']), (0.2, 0.8))

  def test_handing_back_comes_down_from_where_the_car_is(self):
    self.rig.slip()
    self.rig.seconds(3.0)
    prev = self.rig.step(reset=True, request=1.9)['a']
    self.rig.reset, self.rig.request = False, 2.0
    for _ in range(30):
      out = self.rig.step()
      self.assertLessEqual(prev - out['a'], 1.0 * DT_S + 1e-9)
      self.assertLessEqual(out['a'], prev)
      prev = out['a']
    self.assertEqual(prev, 0.8)

  def test_forced_wet_and_icy_come_down_at_half(self):
    for forced, limit in ((Level.WET, 1.2), (Level.ICY, 0.8)):
      rig = Rig(forced=forced)
      rig.request = 2.0
      prev = rig.step()['a']
      self.assertAlmostEqual(prev, 2.0 - 0.5 * DT_S)
      for _ in range(60):
        out = rig.step()
        self.assertLessEqual(prev - out['a'], 0.5 * DT_S + 1e-9)
        prev = out['a']
      self.assertEqual(prev, limit)


class TestBoostFade(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.model, self.rig.boost = 0.3, 0.4
    self.rig.step()

  def test_all_of_the_boost_without_a_level(self):
    out = self.rig.step()
    self.assertEqual((out['e2e'], out['fade']), (0.7, 1.0))

  def test_fades_out_in_half_a_second(self):
    out = self.rig.slip()
    self.assertAlmostEqual(out['e2e'], 0.3 + 0.4 * 0.9)
    prev = out['e2e']
    for _ in range(9):
      out = self.rig.step()
      self.assertLess(out['e2e'], prev)
      prev = out['e2e']
    self.assertAlmostEqual(prev, 0.3)
    self.assertEqual(self.rig.step()['fade'], 0.0)

  def test_fades_out_at_the_wet_and_icy_levels_too(self):
    for forced in (Level.WET, Level.ICY):
      rig = Rig(forced=forced)
      rig.model, rig.boost = 0.3, 0.4
      out = rig.seconds(1.0)
      self.assertEqual(out['fade'], 0.0, forced)
      self.assertAlmostEqual(out['e2e'], 0.3)

  def test_comes_back_in_two_seconds(self):
    self.rig.slip()
    self.rig.seconds(600.0 - DT_S)
    prev = 0.3
    for _ in range(40):
      out = self.rig.step()
      self.assertGreater(out['e2e'], prev)
      self.assertLessEqual(out['e2e'] - prev, 0.4 * DT_S / 2.0 + 1e-9)
      prev = out['e2e']
    self.assertAlmostEqual(prev, 0.7)

  def test_only_ever_between_the_models_request_and_the_boosted_one(self):
    self.rig.slip()
    for i in range(30):
      model, boost = -1.0 + 0.1 * i, 0.05 * (i % 9)
      out = self.rig.step(model=model, boost=boost)
      self.assertGreaterEqual(out['e2e'], model - 1e-12)
      self.assertLessEqual(out['e2e'], model + boost + 1e-12)

  def test_a_boost_that_lowered_the_request_is_left_alone(self):
    self.rig.slip()
    self.rig.seconds(1.0)
    self.assertEqual(self.rig.wc.fade_boost(0.5, 0.2), 0.2)
    self.assertEqual(self.rig.wc.fade_boost(0.5, 0.5), 0.5)

  def test_values_that_are_not_numbers_pass_through(self):
    self.rig.slip()
    self.rig.seconds(1.0)
    self.assertTrue(math.isnan(self.rig.wc.fade_boost(0.5, math.nan)))
    self.assertEqual(self.rig.wc.fade_boost(math.nan, 0.9), 0.9)
    self.assertEqual(self.rig.wc.fade_boost(None, 0.9), 0.9)
    self.assertFalse(self.rig.wc.faulted)

  def test_the_boosted_object_itself_comes_back_at_full_share(self):
    token = 0.61
    self.assertIs(self.rig.wc.fade_boost(0.3, token), token)


class TestForcedLevel(unittest.TestCase):
  def test_each_forced_level(self):
    for forced, limit in ((Level.WET, 1.2), (Level.ICY, 0.8), (Level.SLIP, 0.8)):
      rig = Rig(forced=forced)
      rig.request = 2.0
      out = rig.seconds(5.0)
      self.assertEqual((out['level'], out['reason'], out['locked'], out['personality']), (forced, Reason.FORCED, True, RELAXED))
      self.assertEqual((out['a'], out['left']), (limit, 0.0))

  def test_a_slip_over_a_forced_level(self):
    rig = Rig(forced=Level.WET)
    rig.step()
    out = rig.slip()
    self.assertEqual((out['level'], out['reason']), (Level.SLIP, Reason.SLIP))
    out = rig.seconds(600.0)
    self.assertEqual((out['level'], out['reason']), (Level.WET, Reason.FORCED))

  def test_ignored_with_the_switch_off(self):
    rig = Rig(on=False, forced=Level.ICY)
    out = rig.seconds(5.0)
    self.assertEqual((out['level'], out['locked']), (Level.NORMAL, False))

  def test_read_with_the_settings_every_three_seconds(self):
    rig = Rig()
    rig.step()
    rig.params.d[W.FORCE_PARAM] = Level.ICY
    out = rig.run(W.PARAMS_EVERY_FRAMES - 1)
    self.assertEqual(out['level'], Level.NORMAL)
    self.assertEqual(rig.step()['level'], Level.ICY)
    rig.params.d[W.FORCE_PARAM] = None
    rig.run(W.PARAMS_EVERY_FRAMES - 1)
    self.assertEqual(rig.step()['level'], Level.NORMAL)

  def test_a_value_that_is_no_level_is_no_level(self):
    for value in (0, 4, -2, "wet", b"", 99):
      self.assertEqual(Rig(forced=value).seconds(1.0)['level'], Level.NORMAL, repr(value))


class TestSwitch(unittest.TestCase):
  def test_off_does_nothing(self):
    rig = Rig(on=False)
    rig.request, rig.model, rig.boost = 2.0, 0.3, 0.4
    for _ in range(100):
      out = rig.step(lamp=True)
      self.assertEqual((out['level'], out['locked'], out['blocked'], out['personality']), (Level.NORMAL, False, False, AGGRESSIVE))
      self.assertEqual((out['a'], out['limit'], out['e2e'], out['fade']), (2.0, 2.0, 0.7, 1.0))
    self.assertEqual(rig.wc._slip_count, 0)

  def test_reads_the_settings_once_every_three_seconds(self):
    rig = Rig()
    rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual(rig.params.reads, 2)
    rig.step()
    self.assertEqual(rig.params.reads, 4)

  def test_with_the_switch_off_the_forced_value_is_not_read(self):
    rig = Rig(on=False)
    rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual(rig.params.reads, 1)

  def test_switched_off_while_limited_releases_through_the_ramps(self):
    rig = Rig()
    rig.request, rig.model, rig.boost = 2.0, 0.3, 0.4
    rig.step()
    rig.slip()
    out = rig.run(W.PARAMS_EVERY_FRAMES - 2)
    self.assertEqual((out['a'], out['e2e']), (0.8, 0.3))
    rig.params.d[W.PARAM] = False
    prev_a, prev_e2e = 0.8, 0.3
    out = rig.step()
    self.assertEqual((out['level'], out['locked'], out['personality'], out['left']), (Level.NORMAL, False, AGGRESSIVE, 0.0))
    for _ in range(60):
      self.assertLessEqual(out['a'] - prev_a, 0.5 * DT_S + 1e-9)
      self.assertLessEqual(out['e2e'] - prev_e2e, 0.4 * DT_S / 2.0 + 1e-9)
      prev_a, prev_e2e = out['a'], out['e2e']
      out = rig.step()
    self.assertEqual((out['a'], out['e2e']), (2.0, 0.7))

  def test_switched_on_again_the_old_slip_is_forgotten(self):
    rig = Rig()
    rig.step()
    rig.slip()
    rig.params.d[W.PARAM] = False
    rig.run(W.PARAMS_EVERY_FRAMES)
    rig.params.d[W.PARAM] = True
    out = rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual(out['level'], Level.NORMAL)

  def test_a_car_without_openpilot_longitudinal_reads_nothing_and_does_nothing(self):
    rig = Rig(op_long=False, forced=Level.ICY)
    rig.request = 2.0
    for _ in range(100):
      out = rig.step(lamp=True)
      self.assertEqual((out['level'], out['locked'], out['a'], out['personality']), (Level.NORMAL, False, 2.0, AGGRESSIVE))
    self.assertEqual(rig.params.reads, 0)

  def test_car_params_that_cannot_be_read_mean_inert(self):
    self.assertTrue(W.WeatherCaution(object(), None, FakeParams())._inert)
    self.assertTrue(W.WeatherCaution(None, None, FakeParams())._inert)

  def test_params_are_made_on_the_first_settings_read_only(self):
    made = []

    class Made(FakeParams):
      def __init__(self):
        super().__init__(True)
        made.append(self)

    with patch.object(W, "Params", Made):
      rig = Rig()
      rig.wc = W.WeatherCaution(car_params())
      self.assertEqual(made, [])
      rig.step()
      self.assertEqual(len(made), 1)
      rig.run(W.PARAMS_EVERY_FRAMES)
      self.assertEqual(len(made), 1)


class TestAnnounce(unittest.TestCase):
  """One announcement per level that starts or gets stricter: 5 s of its event in one go, while openpilot controls the
  speed and the slip light has been off for 1.5 s."""

  def setUp(self):
    self.rig = Rig()
    self.rig.step()
    self.slip_event = [W.EventNameSP.weatherCautionSlip]

  def events(self, frames: int, **kw) -> list:
    out = [self.rig.step(**kw)['events']]
    out += [self.rig.step()['events'] for _ in range(frames - 1)]
    return out

  def raised(self, frames: int, **kw) -> int:
    return sum(1 for e in self.events(frames, **kw) if e)

  def test_a_slip_is_announced_for_five_seconds_once_the_light_has_been_off_a_while(self):
    self.assertEqual(self.rig.step()['events'], [])
    self.assertEqual(self.rig.slip()['events'], [])
    got = self.events(W.ANNOUNCE_QUIET_FRAMES + W.ANNOUNCE_FRAMES + 60)
    quiet = W.ANNOUNCE_QUIET_FRAMES - 1
    self.assertEqual(got[:quiet], [[]] * quiet)
    self.assertEqual(got[quiet:quiet + W.ANNOUNCE_FRAMES], [self.slip_event] * W.ANNOUNCE_FRAMES)
    self.assertEqual([e for e in got[quiet + W.ANNOUNCE_FRAMES:] if e], [])

  def test_a_light_that_stays_lit_holds_it_back(self):
    # the steering pause's alert is up for the light and a second more
    self.assertEqual(self.raised(20, lamp=4), 0)
    got = self.events(W.ANNOUNCE_QUIET_FRAMES + W.ANNOUNCE_FRAMES + 20, lamp=0)
    self.assertEqual([bool(e) for e in got].index(True), W.ANNOUNCE_QUIET_FRAMES - 1)
    self.assertEqual(sum(1 for e in got if e), W.ANNOUNCE_FRAMES)

  def test_a_forced_level_is_announced_from_the_first_engaged_frame(self):
    for forced, event in ((Level.WET, W.EventNameSP.weatherCautionWet), (Level.ICY, W.EventNameSP.weatherCautionIcy),
                          (Level.SLIP, W.EventNameSP.weatherCautionSlip)):
      self.rig = Rig(forced=forced)
      got = self.events(W.ANNOUNCE_FRAMES + 100)
      self.assertEqual(got[:W.ANNOUNCE_FRAMES], [[event]] * W.ANNOUNCE_FRAMES)
      self.assertEqual([e for e in got[W.ANNOUNCE_FRAMES:] if e], [])

  def test_a_new_light_after_it_was_made_is_not_announced_again(self):
    self.rig.slip()
    self.assertEqual(self.raised(200), W.ANNOUNCE_FRAMES)
    self.rig.seconds(60.0)
    self.rig.slip()
    self.assertEqual(self.raised(300), 0)

  def test_announced_again_after_the_level_was_normal(self):
    self.rig.slip()
    self.rig.seconds(601.0)
    self.assertEqual(self.rig.step()['level'], Level.NORMAL)
    self.rig.slip()
    self.assertEqual(self.raised(200), W.ANNOUNCE_FRAMES)

  def test_a_slip_while_hand_driven_waits_for_the_engagement(self):
    self.rig.engaged = False
    self.rig.slip()
    self.assertEqual(self.raised(200), 0)
    got = self.events(W.ANNOUNCE_FRAMES + 20, engaged=True)
    self.assertEqual(got[:W.ANNOUNCE_FRAMES], [self.slip_event] * W.ANNOUNCE_FRAMES)
    self.assertEqual(got[W.ANNOUNCE_FRAMES:], [[]] * 20)

  def test_a_slip_that_cancelled_cruise_is_announced_at_the_next_engagement(self):
    # the light lit for 2.5 s; Slip Pause cancels cruise 2 s in; the driver engages again a few seconds later
    self.assertEqual(self.raised(40, lamp=4), 0)
    self.assertEqual(self.raised(10, engaged=False), 0)
    self.assertEqual(self.raised(80, lamp=0), 0)
    got = self.events(W.ANNOUNCE_FRAMES + 20, engaged=True)
    self.assertEqual(got[:W.ANNOUNCE_FRAMES], [self.slip_event] * W.ANNOUNCE_FRAMES)
    self.assertEqual(got[W.ANNOUNCE_FRAMES:], [[]] * 20)

  def test_a_level_that_ended_before_the_engagement_is_never_announced(self):
    self.rig.engaged = False
    self.rig.slip()
    self.rig.seconds(601.0)
    self.assertEqual(self.raised(200, engaged=True), 0)

  def test_cut_short_early_it_is_made_again_in_full(self):
    self.rig = Rig(forced=Level.SLIP)
    self.assertEqual(self.raised(W.ANNOUNCE_SEEN_FRAMES - 1), W.ANNOUNCE_SEEN_FRAMES - 1)
    self.assertEqual(self.raised(20, engaged=False), 0)
    got = self.events(W.ANNOUNCE_FRAMES + 20, engaged=True)
    self.assertEqual(sum(1 for e in got if e), W.ANNOUNCE_FRAMES)
    self.assertEqual(got[W.ANNOUNCE_FRAMES:], [[]] * 20)

  def test_cut_short_after_three_seconds_it_counts_as_made(self):
    self.rig = Rig(forced=Level.SLIP)
    self.assertEqual(self.raised(W.ANNOUNCE_SEEN_FRAMES), W.ANNOUNCE_SEEN_FRAMES)
    self.assertEqual(self.raised(20, engaged=False), 0)
    self.assertEqual(self.raised(300, engaged=True), 0)

  def test_a_new_light_early_in_it_starts_it_again_after_the_light(self):
    self.rig.slip()
    self.assertEqual(self.raised(W.ANNOUNCE_QUIET_FRAMES - 1 + 20), 20)
    self.assertEqual(self.rig.slip()['events'], [])
    got = self.events(W.ANNOUNCE_QUIET_FRAMES + W.ANNOUNCE_FRAMES + 20)
    self.assertEqual([bool(e) for e in got].index(True), W.ANNOUNCE_QUIET_FRAMES - 1)
    self.assertEqual(sum(1 for e in got if e), W.ANNOUNCE_FRAMES)

  def test_a_new_light_late_in_it_ends_it(self):
    self.rig.slip()
    self.assertEqual(self.raised(W.ANNOUNCE_QUIET_FRAMES - 1 + W.ANNOUNCE_SEEN_FRAMES), W.ANNOUNCE_SEEN_FRAMES)
    self.rig.slip()
    self.assertEqual(self.raised(300), 0)

  def test_a_stricter_level_is_announced_and_easing_back_is_not(self):
    self.rig = Rig(forced=Level.WET)
    self.assertEqual(self.raised(150), W.ANNOUNCE_FRAMES)
    self.rig.slip()
    got = self.events(200)
    self.assertEqual([e for e in got if e], [self.slip_event] * W.ANNOUNCE_FRAMES)
    self.rig.seconds(595.0)
    seen = [self.rig.step() for _ in range(200)]
    self.assertEqual(seen[-1]['level'], Level.WET)
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_after_easing_back_the_stricter_level_is_announced_again(self):
    self.rig = Rig(forced=Level.WET)
    self.rig.run(150)
    self.rig.slip()
    self.rig.seconds(601.0)
    self.rig.slip()
    self.assertEqual([e for e in self.events(200) if e], [self.slip_event] * W.ANNOUNCE_FRAMES)

  def test_a_slip_during_the_wet_announcement_takes_its_place(self):
    self.rig = Rig(forced=Level.WET)
    self.assertEqual(self.raised(20), 20)
    self.rig.slip()
    self.assertEqual([e for e in self.events(200) if e], [self.slip_event] * W.ANNOUNCE_FRAMES)
    # and back at the wet level nothing more is said
    self.rig.seconds(595.0)
    seen = [self.rig.step() for _ in range(200)]
    self.assertEqual(seen[-1]['level'], Level.WET)
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_the_event_stops_on_the_frame_the_level_ends(self):
    self.rig.engaged = False
    self.rig.slip()
    self.rig.seconds(598.0)
    seen = [self.rig.step(engaged=True) for _ in range(120)]
    self.assertEqual(seen[-1]['level'], Level.NORMAL)
    with_event = [r for r in seen if r['events']]
    self.assertTrue(0 < len(with_event) < W.ANNOUNCE_SEEN_FRAMES)
    self.assertTrue(all(r['level'] == Level.SLIP for r in with_event))
    # and the next level is announced in full
    self.rig.slip()
    self.assertEqual(self.raised(200), W.ANNOUNCE_FRAMES)

  def test_nothing_with_the_switch_off(self):
    self.rig = Rig(on=False)
    self.assertEqual(self.raised(100, lamp=4), 0)
    self.assertEqual(self.raised(200, lamp=0), 0)

  def test_switched_off_mid_announcement_it_stops(self):
    self.rig = Rig(forced=Level.SLIP)
    self.assertEqual(self.raised(10), 10)
    self.rig.params.d[W.PARAM] = False
    got = self.events(W.PARAMS_EVERY_FRAMES + 5)
    self.assertEqual(got[-5:], [[]] * 5)

  def test_switched_off_and_on_again_a_level_is_announced_again(self):
    self.rig = Rig(forced=Level.SLIP)
    self.assertEqual(self.raised(150), W.ANNOUNCE_FRAMES)
    self.rig.params.d[W.PARAM] = False
    self.assertEqual(self.rig.run(W.PARAMS_EVERY_FRAMES)['level'], Level.NORMAL)
    self.rig.params.d[W.PARAM] = True
    self.assertEqual(self.raised(W.PARAMS_EVERY_FRAMES + 150), W.ANNOUNCE_FRAMES)

  def test_the_event_is_not_added_twice_in_a_frame(self):
    self.rig = Rig(forced=Level.SLIP)
    self.rig.step()
    self.rig.events.clear()
    self.rig.events.add(W.EventNameSP.weatherCautionSlip)
    self.rig.wc.update(self.rig.sm())
    self.assertEqual(self.rig.events.names, self.slip_event)

  def test_without_an_events_object_nothing_is_announced_and_nothing_breaks(self):
    self.rig.wc = W.WeatherCaution(car_params(), None, FakeParams())
    self.rig.step()
    out = self.rig.slip()
    self.assertEqual((out['level'], out['events']), (Level.SLIP, []))
    self.assertEqual(self.raised(200), 0)
    self.assertFalse(self.rig.wc.faulted)

  def test_every_level_but_normal_has_an_event(self):
    self.assertEqual(set(W.ANNOUNCE), {Level.WET, Level.ICY, Level.SLIP})
    self.assertEqual(len(set(W.ANNOUNCE.values())), 3)


class TestFault(unittest.TestCase):
  def test_unreadable_params_latch_it_off_and_report_once(self):
    rig = Rig(params=BrokenParams())
    rig.request = 2.0
    with patch.object(W, "cloudlog") as cloudlog:
      for _ in range(200):
        out = rig.step(lamp=True)
        self.assertEqual((out['level'], out['locked'], out['blocked'], out['a'], out['personality']),
                         (Level.NORMAL, False, False, 2.0, AGGRESSIVE))
      self.assertEqual(cloudlog.exception.call_count, 1)
    self.assertTrue(rig.wc.faulted)

  def test_a_fault_while_limited_releases_through_the_ramps(self):
    rig = Rig()
    rig.request, rig.model, rig.boost = 2.0, 0.3, 0.4
    rig.step()
    rig.slip()
    out = rig.seconds(3.0)
    self.assertEqual((out['a'], out['e2e']), (0.8, 0.3))
    prev_a, prev_e2e = 0.8, 0.3
    # from the fault on: no level, no lock, and both come back without a step
    with patch.object(W, "cloudlog"), patch.object(W, "hold_left", side_effect=RuntimeError("boom")):
      for _ in range(80):
        out = rig.step()
        self.assertEqual((out['level'], out['locked'], out['blocked'], out['personality']), (Level.NORMAL, False, False, AGGRESSIVE))
        self.assertLessEqual(out['a'] - prev_a, 0.5 * DT_S + 1e-9)
        self.assertLessEqual(out['e2e'] - prev_e2e, 0.4 * DT_S / 2.0 + 1e-9)
        prev_a, prev_e2e = out['a'], out['e2e']
    self.assertEqual((prev_a, prev_e2e), (2.0, 0.7))
    self.assertTrue(rig.wc.faulted)

  def test_a_settings_read_that_starts_failing_mid_drive_is_a_fault(self):
    rig = Rig()
    rig.step()
    rig.slip()
    rig.wc.params = BrokenParams()
    with patch.object(W, "cloudlog") as cloudlog:
      out = rig.run(W.PARAMS_EVERY_FRAMES)
      self.assertEqual(cloudlog.exception.call_count, 1)
    self.assertEqual((out['level'], out['locked']), (Level.NORMAL, False))
    self.assertTrue(rig.wc.faulted)

  def test_a_faulted_object_stays_off_after_the_cause_is_gone(self):
    rig = Rig()
    rig.step()
    with patch.object(W, "cloudlog"), patch.object(W, "hold_left", side_effect=RuntimeError("boom")):
      rig.step()
    for _ in range(50):
      self.assertEqual(rig.step(lamp=True)['level'], Level.NORMAL)
    self.assertTrue(rig.wc.faulted)

  def test_a_fault_in_the_limit_with_no_limit_in_force_returns_the_request(self):
    rig = Rig()
    rig.step()
    with patch.object(W, "cloudlog"), patch.object(W, "next_limit", side_effect=RuntimeError("boom")):
      self.assertEqual(rig.wc.limit(1.5, False), 1.5)
      self.assertEqual(rig.wc.limit(2.0, False), 2.0)
    self.assertTrue(rig.wc.faulted)

  def limited(self) -> Rig:
    rig = Rig()
    rig.request = 2.0
    rig.step()
    rig.slip()
    self.assertEqual(rig.seconds(3.0)['a'], 0.8)
    return rig

  def test_a_fault_in_the_limit_while_limited_leaves_through_the_ramp(self):
    rig = self.limited()
    with patch.object(W, "cloudlog"), patch.object(W, "next_limit", side_effect=RuntimeError("boom")):
      out = rig.step()   # the frame of the fault: one step of the ramp, not the whole request
    self.assertTrue(rig.wc.faulted)
    self.assertAlmostEqual(out['a'], 0.8 + W.RAMP * DT_S)
    prev = out['a']
    for _ in range(60):
      out = rig.step()
      self.assertGreaterEqual(out['a'], prev)
      self.assertLessEqual(out['a'] - prev, W.RAMP * DT_S + 1e-9)
      prev = out['a']
    self.assertEqual(prev, 2.0)

  def test_a_limit_that_keeps_failing_still_releases(self):
    rig = self.limited()
    prev = 0.8
    with patch.object(W, "cloudlog"), patch.object(W, "next_limit", side_effect=RuntimeError("boom")):
      for _ in range(60):
        out = rig.step()
        self.assertGreater(out['a'], prev - 1e-12)
        self.assertLessEqual(out['a'] - prev, W.RAMP * DT_S + 1e-9)
        prev = out['a']
    self.assertEqual(prev, 2.0)
    self.assertEqual(rig.wc.accel_limit, 2.0)

  def test_no_call_raises_on_garbage(self):
    rig = Rig()
    wc = rig.wc
    with patch.object(W, "cloudlog"):
      wc.update(None)
      wc.update({})
      self.assertEqual(wc.personality(STANDARD), STANDARD)
      self.assertEqual(wc.fade_boost("a", "b"), "b")
      self.assertEqual(wc.limit("x", None), "x")
      self.assertIsNone(wc.limit(None, False))
      wc.fill(None)
      wc.fill(object())
    self.assertTrue(wc.faulted)

  def test_a_fault_latch_holding_garbage_reads_as_faulted(self):
    rig = Rig(forced=Level.ICY)
    rig.request = 2.0
    rig.seconds(4.0)
    rig.wc._faulted = None
    with patch.object(W, "cloudlog") as cloudlog:
      out = rig.step()
      self.assertEqual(cloudlog.exception.call_count, 1)
    self.assertEqual((out['level'], out['locked'], out['blocked'], out['personality']), (Level.NORMAL, False, False, AGGRESSIVE))
    self.assertIs(rig.wc._faulted, True)


if __name__ == "__main__":
  unittest.main()
