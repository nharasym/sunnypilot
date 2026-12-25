"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the planner's rules: the slip latch (start, restart, expiry, speed line, hand-driven), which
# lights count (the speed as the light comes on, wheel spin while pulling away, the recorded lights), the forced level,
# level and reason, which level is stricter, what the quiet level (wet) and the loud ones do, the gap lock, the limit and
# its ramps, the boost fade, the switch, the announcement, the road weather as a source of the level behind its own
# switch, a car without openpilot longitudinal control, and what a fault does. unittest.TestCase, setUp only, fake params
# only (runs under the on-device shim too).
import math
import unittest
from unittest.mock import patch

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.sunnypilot.car.toyota import slip_pause
from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import levels as L
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import Level, Reason
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import (
  AGGRESSIVE, DT_NS, DT_S, MPH, RELAXED, STANDARD, BrokenParams, FakeParams, NoRoadKeyParams, Rig, car_params,
)

SECOND = 1_000_000_000


class TestNumbers(unittest.TestCase):
  def test_the_numbers(self):
    self.assertAlmostEqual(W.SLIP_MIN_SPEED, 25.0 * MPH, places=3)
    self.assertEqual(W.SLIP_HOLD_S, 600.0)
    self.assertEqual((W.LIMIT_WET, W.LIMIT_HEAVY, W.LIMIT_ICY), (1.2, 1.0, 0.8))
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
    self.assertEqual(W.LIMITS, {Level.NORMAL: 2.0, Level.WET: 1.2, Level.HEAVY_WATER: 1.0, Level.ICY: 0.8, Level.SLIP: 0.8})
    self.assertEqual(W.LIMIT_FLOOR, 0.8)
    self.assertTrue(all(0.0 < v <= ACCEL_MAX for v in W.LIMITS.values()))

  def test_the_levels_numbers_are_the_logs(self):
    self.assertEqual((Level.NORMAL, Level.WET, Level.ICY, Level.SLIP, Level.HEAVY_WATER), (0, 1, 2, 3, 4))


class TestLevelOrder(unittest.TestCase):
  """Which level is stricter is a table of its own: heavy water has the highest number and is not the strictest."""

  def test_the_order_from_mildest_to_strictest(self):
    self.assertEqual(L.ORDER, (Level.NORMAL, Level.WET, Level.HEAVY_WATER, Level.ICY, Level.SLIP))
    self.assertEqual([L.rank(level) for level in L.ORDER], [0, 1, 2, 3, 4])
    self.assertEqual(set(L.ORDER), set(W.LIMITS))

  def test_stricter(self):
    for i, a in enumerate(L.ORDER):
      for j, b in enumerate(L.ORDER):
        self.assertEqual(L.stricter(a, b), i > j, (a, b))
    self.assertTrue(L.stricter(Level.SLIP, Level.HEAVY_WATER))    # 3 against 4: the numbers would say the opposite
    self.assertTrue(L.stricter(Level.ICY, Level.HEAVY_WATER))     # 2 against 4

  def test_strictest_and_milder(self):
    self.assertEqual(L.strictest(), Level.NORMAL)
    self.assertEqual(L.strictest(Level.WET, Level.HEAVY_WATER, Level.NORMAL), Level.HEAVY_WATER)
    self.assertEqual(L.strictest(Level.HEAVY_WATER, Level.ICY), Level.ICY)
    self.assertEqual(L.strictest(Level.HEAVY_WATER, Level.SLIP, Level.ICY), Level.SLIP)
    self.assertEqual(L.milder(Level.HEAVY_WATER, Level.SLIP), Level.HEAVY_WATER)
    self.assertEqual(L.milder(Level.ICY, Level.HEAVY_WATER), Level.HEAVY_WATER)
    self.assertEqual(L.milder(Level.WET, Level.NORMAL), Level.NORMAL)

  def test_a_value_that_is_no_level_counts_as_normal(self):
    for value in (None, 5, -1, 99, "wet", 2.5, [], {}):
      self.assertEqual(L.rank(value), 0, repr(value))
      self.assertFalse(L.stricter(value, Level.NORMAL))
      self.assertEqual(L.strictest(value, Level.WET), Level.WET)
      self.assertEqual(L.milder(value, Level.ICY), Level.NORMAL)

  def test_a_stricter_level_never_has_a_higher_limit(self):
    limits = [W.LIMITS[level] for level in L.ORDER]
    self.assertEqual(limits, sorted(limits, reverse=True))
    self.assertEqual(limits, [2.0, 1.2, 1.0, 0.8, 0.8])

  def test_the_loud_levels(self):
    self.assertEqual(L.LOUD, {Level.HEAVY_WATER, Level.ICY, Level.SLIP})
    self.assertEqual(set(W.ANNOUNCE), set(L.LOUD))
    # every loud level is stricter than every quiet one
    for loud in L.LOUD:
      for quiet in set(L.ORDER) - L.LOUD:
        self.assertTrue(L.stricter(loud, quiet), (loud, quiet))

  def test_what_can_be_forced_and_what_the_road_can_start(self):
    self.assertEqual(set(W.FORCEABLE), set(L.ORDER) - {Level.NORMAL})
    self.assertEqual(set(W.ROAD_LEVELS), set(RI.LEVELS.values()) - {Level.NORMAL})
    self.assertNotIn(Level.SLIP, W.ROAD_LEVELS)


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
    for value, want in ((None, 0), (0, 0), (1, 1), (2, 2), (3, 3), (4, 4), (5, 0), (-1, 0), ("2", 2), (b"3", 3), ("4", 4),
                        ("x", 0), (b"", 0), (2.0, 2), (True, 1), ([], 0)):
      self.assertEqual(W.forced_level(value), want, repr(value))

  def test_resolve(self):
    self.assertEqual(W.resolve(False, 0), (Level.NORMAL, Reason.NONE))
    self.assertEqual(W.resolve(True, 0), (Level.SLIP, Reason.SLIP))
    self.assertEqual(W.resolve(False, Level.WET), (Level.WET, Reason.FORCED))
    self.assertEqual(W.resolve(False, Level.ICY), (Level.ICY, Reason.FORCED))
    self.assertEqual(W.resolve(False, Level.SLIP), (Level.SLIP, Reason.FORCED))
    self.assertEqual(W.resolve(False, Level.HEAVY_WATER), (Level.HEAVY_WATER, Reason.FORCED))
    for forced in (Level.WET, Level.ICY, Level.SLIP, Level.HEAVY_WATER):
      self.assertEqual(W.resolve(True, forced), (Level.SLIP, Reason.SLIP))
    self.assertEqual(W.resolve(False, 9), (Level.NORMAL, Reason.NONE))

  def test_resolve_with_the_road_weather(self):
    for road in (Level.WET, Level.HEAVY_WATER, Level.ICY):
      self.assertEqual(W.resolve(False, 0, road), (road, Reason.ROAD_WEATHER))
      self.assertEqual(W.resolve(True, 0, road), (Level.SLIP, Reason.SLIP))
      self.assertEqual(W.resolve(True, Level.ICY, road), (Level.SLIP, Reason.SLIP))
    self.assertEqual(W.resolve(False, 0, Level.NORMAL), (Level.NORMAL, Reason.NONE))
    # the strictest of the two wins; at the same level the road weather is the reason
    self.assertEqual(W.resolve(False, Level.WET, Level.ICY), (Level.ICY, Reason.ROAD_WEATHER))
    self.assertEqual(W.resolve(False, Level.ICY, Level.WET), (Level.ICY, Reason.FORCED))
    self.assertEqual(W.resolve(False, Level.ICY, Level.HEAVY_WATER), (Level.ICY, Reason.FORCED))   # 2 beats 4
    self.assertEqual(W.resolve(False, Level.HEAVY_WATER, Level.ICY), (Level.ICY, Reason.ROAD_WEATHER))
    self.assertEqual(W.resolve(False, Level.SLIP, Level.HEAVY_WATER), (Level.SLIP, Reason.FORCED))  # 3 beats 4
    self.assertEqual(W.resolve(False, Level.WET, Level.WET), (Level.WET, Reason.ROAD_WEATHER))
    self.assertEqual(W.resolve(False, Level.NORMAL, Level.NORMAL), (Level.NORMAL, Reason.NONE))

  def test_resolve_takes_no_level_from_the_road_that_the_road_cannot_start(self):
    for road in (Level.SLIP, 5, -1, 99, None, "icy"):
      self.assertEqual(W.resolve(False, 0, road), (Level.NORMAL, Reason.NONE), repr(road))
      self.assertEqual(W.resolve(False, Level.WET, road), (Level.WET, Reason.FORCED), repr(road))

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

  def test_forced_wet_heavy_and_icy_come_down_at_half(self):
    for forced, limit in ((Level.WET, 1.2), (Level.HEAVY_WATER, 1.0), (Level.ICY, 0.8)):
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

  def test_fades_out_at_the_heavy_and_icy_levels_too(self):
    for forced in (Level.HEAVY_WATER, Level.ICY):
      rig = Rig(forced=forced)
      rig.model, rig.boost = 0.3, 0.4
      out = rig.seconds(1.0)
      self.assertEqual(out['fade'], 0.0, forced)
      self.assertAlmostEqual(out['e2e'], 0.3)

  def test_the_wet_level_leaves_the_boost_alone(self):
    rig = Rig(forced=Level.WET)
    rig.model, rig.boost = 0.3, 0.4
    for _ in range(100):
      out = rig.step()
      self.assertEqual((out['level'], out['fade'], out['e2e']), (Level.WET, 1.0, 0.7))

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
  def test_each_forced_loud_level(self):
    for forced, limit in ((Level.HEAVY_WATER, 1.0), (Level.ICY, 0.8), (Level.SLIP, 0.8)):
      rig = Rig(forced=forced)
      rig.request = 2.0
      out = rig.seconds(5.0)
      self.assertEqual((out['level'], out['reason'], out['locked'], out['personality']), (forced, Reason.FORCED, True, RELAXED))
      self.assertEqual((out['a'], out['left'], out['blocked']), (limit, 0.0, True))

  def test_forced_wet_only_limits(self):
    for setting in (AGGRESSIVE, STANDARD, RELAXED):
      rig = Rig(forced=Level.WET)
      rig.request, rig.personality = 2.0, setting
      out = rig.seconds(5.0)
      self.assertEqual((out['level'], out['reason'], out['a']), (Level.WET, Reason.FORCED, 1.2))
      self.assertEqual((out['locked'], out['blocked'], out['personality'], out['fade']), (False, False, setting, 1.0))
      self.assertTrue(rig.wc.cautious)
      self.assertFalse(rig.wc.loud)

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
    for value in (0, 5, -2, "wet", b"", 99):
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
    self.assertEqual(rig.params.reads, 3)   # the switch, the forced value, the road weather switch
    rig.step()
    self.assertEqual(rig.params.reads, 6)

  def test_with_the_switch_off_the_forced_value_and_the_road_switch_are_not_read(self):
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

  def test_a_forced_loud_level_is_announced_from_the_first_engaged_frame(self):
    for forced, event in ((Level.HEAVY_WATER, W.EventNameSP.weatherCautionHeavyWater), (Level.ICY, W.EventNameSP.weatherCautionIcy),
                          (Level.SLIP, W.EventNameSP.weatherCautionSlip)):
      self.rig = Rig(forced=forced)
      got = self.events(W.ANNOUNCE_FRAMES + 100)
      self.assertEqual(got[:W.ANNOUNCE_FRAMES], [[event]] * W.ANNOUNCE_FRAMES)
      self.assertEqual([e for e in got[W.ANNOUNCE_FRAMES:] if e], [])

  def test_the_wet_level_is_never_announced(self):
    self.rig = Rig(forced=Level.WET)
    self.assertEqual(self.raised(400), 0)
    self.assertEqual(self.raised(100, engaged=False), 0)
    self.assertEqual(self.raised(400, engaged=True), 0)
    self.assertEqual(self.rig.step()['level'], Level.WET)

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
    self.rig = Rig(forced=Level.HEAVY_WATER)
    self.assertEqual(self.raised(150), W.ANNOUNCE_FRAMES)
    self.rig.slip()
    got = self.events(200)
    self.assertEqual([e for e in got if e], [self.slip_event] * W.ANNOUNCE_FRAMES)
    self.rig.seconds(595.0)
    seen = [self.rig.step() for _ in range(200)]
    self.assertEqual(seen[-1]['level'], Level.HEAVY_WATER)   # the higher number, and the milder level
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_a_slip_over_the_wet_level_is_announced_and_back_at_wet_nothing_is(self):
    self.rig = Rig(forced=Level.WET)
    self.assertEqual(self.raised(150), 0)
    self.rig.slip()
    self.assertEqual([e for e in self.events(200) if e], [self.slip_event] * W.ANNOUNCE_FRAMES)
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

  def test_a_slip_during_the_heavy_rain_announcement_takes_its_place(self):
    self.rig = Rig(forced=Level.HEAVY_WATER)
    self.assertEqual(self.raised(20), 20)
    self.rig.slip()
    self.assertEqual([e for e in self.events(200) if e], [self.slip_event] * W.ANNOUNCE_FRAMES)
    # and back at the heavy rain level nothing more is said
    self.rig.seconds(595.0)
    seen = [self.rig.step() for _ in range(200)]
    self.assertEqual(seen[-1]['level'], Level.HEAVY_WATER)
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

  def test_a_slip_late_in_the_heavy_rain_announcement_is_still_announced(self):
    # heavy rain has the higher number and is the milder level: what was announced must not count as "slip said"
    self.rig = Rig(forced=Level.HEAVY_WATER)
    self.assertEqual(self.raised(W.ANNOUNCE_SEEN_FRAMES), W.ANNOUNCE_SEEN_FRAMES)
    self.rig.slip()
    self.assertEqual([e for e in self.events(200) if e], [self.slip_event] * W.ANNOUNCE_FRAMES)

  def test_a_slip_late_in_the_icy_announcement_is_still_announced(self):
    self.rig = Rig(forced=Level.ICY)
    self.assertEqual(self.raised(W.ANNOUNCE_SEEN_FRAMES), W.ANNOUNCE_SEEN_FRAMES)
    self.rig.slip()
    self.assertEqual([e for e in self.events(200) if e], [self.slip_event] * W.ANNOUNCE_FRAMES)

  def test_every_loud_level_has_its_own_event_and_the_wet_level_none(self):
    self.assertEqual(set(W.ANNOUNCE), {Level.HEAVY_WATER, Level.ICY, Level.SLIP})
    self.assertEqual(len(set(W.ANNOUNCE.values())), 3)
    self.assertNotIn(W.EventNameSP.weatherCautionWet, W.ANNOUNCE.values())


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


HEAVY_EVENT = [W.EventNameSP.weatherCautionHeavyWater]
ICY_EVENT = [W.EventNameSP.weatherCautionIcy]


def events_in(rig, frames: int, **kw) -> list:
  """The non-empty event lists of the next `frames` frames."""
  out = [rig.step(**kw)['events']]
  out += [rig.step()['events'] for _ in range(frames - 1)]
  return [e for e in out if e]


class TestRoadSwitch(unittest.TestCase):
  """The looked-up road state acts only with its own switch on, and Weather Caution's too."""

  def test_off_by_default_and_the_message_is_ignored(self):
    rig = Rig()
    rig.request, rig.model, rig.boost = 2.0, 0.3, 0.4
    for level in (R.LEVEL_WET, R.LEVEL_HEAVY_WATER, R.LEVEL_ICY):
      rig.answer(level)
      for _ in range(100):
        out = rig.step()
        self.assertEqual((out['level'], out['reason'], out['locked'], out['blocked']), (Level.NORMAL, Reason.NONE, False, False))
        self.assertEqual((out['a'], out['limit'], out['e2e'], out['fade'], out['events']), (2.0, 2.0, 0.7, 1.0, []))
        self.assertEqual((out['road'], out['road_state']), (Level.NORMAL, RI.OFF))

  def test_off_the_message_is_never_read(self):
    rig = Rig()
    rig.answer(R.LEVEL_ICY)
    with patch.object(W.road_input, "read", side_effect=AssertionError("read with the switch off")) as read:
      rig.run(200)
      self.assertEqual(read.call_count, 0)
    self.assertFalse(rig.wc.faulted)
    self.assertIs(rig.wc._road_faulted, False)

  def test_on_it_acts_on_the_first_frame_with_a_verdict(self):
    rig = Rig(road=True)
    rig.step()
    rig.answer(R.LEVEL_HEAVY_WATER)
    out = rig.step()
    self.assertEqual((out['level'], out['reason'], out['locked'], out['road_state']),
                     (Level.HEAVY_WATER, Reason.ROAD_WEATHER, True, RI.FRESH))

  def test_it_needs_weather_caution_on_too(self):
    rig = Rig(on=False, road=True)
    rig.answer(R.LEVEL_ICY)
    for _ in range(100):
      out = rig.step()
      self.assertEqual((out['level'], out['locked'], out['road'], out['road_state']), (Level.NORMAL, False, Level.NORMAL, RI.OFF))
    self.assertEqual(rig.params.reads, 2)   # the first switch, twice; the second one is not even read

  def test_a_car_without_openpilot_longitudinal_does_nothing(self):
    rig = Rig(op_long=False, road=True)
    rig.answer(R.LEVEL_ICY)
    for _ in range(100):
      out = rig.step()
      self.assertEqual((out['level'], out['locked'], out['road']), (Level.NORMAL, False, Level.NORMAL))
    self.assertEqual(rig.params.reads, 0)

  def test_switched_on_while_driving_it_starts_within_three_seconds(self):
    rig = Rig()
    rig.answer(R.LEVEL_ICY)
    rig.step()
    rig.params.d[W.ROAD_PARAM] = True
    self.assertEqual(rig.run(W.PARAMS_EVERY_FRAMES - 1)['level'], Level.NORMAL)
    out = rig.step()
    self.assertEqual((out['level'], out['reason']), (Level.ICY, Reason.ROAD_WEATHER))

  def test_switched_off_while_a_level_is_in_force_it_ends_through_the_ramps(self):
    rig = Rig(road=True)
    rig.request, rig.model, rig.boost = 2.0, 0.3, 0.4
    rig.answer(R.LEVEL_ICY)
    out = rig.run(W.PARAMS_EVERY_FRAMES)   # the next frame reads the settings again
    self.assertEqual((out['level'], out['a'], out['e2e']), (Level.ICY, 0.8, 0.3))
    rig.params.d[W.ROAD_PARAM] = False
    prev_a, prev_e2e = 0.8, 0.3
    out = rig.step()
    self.assertEqual((out['level'], out['reason'], out['locked'], out['blocked'], out['personality']),
                     (Level.NORMAL, Reason.NONE, False, False, AGGRESSIVE))
    self.assertEqual((out['road'], out['road_state']), (Level.NORMAL, RI.OFF))
    for _ in range(60):
      self.assertLessEqual(out['a'] - prev_a, 0.5 * DT_S + 1e-9)
      self.assertLessEqual(out['e2e'] - prev_e2e, 0.4 * DT_S / 2.0 + 1e-9)
      prev_a, prev_e2e = out['a'], out['e2e']
      out = rig.step()
    self.assertEqual((out['a'], out['e2e']), (2.0, 0.7))

  def test_switched_off_the_slip_level_carries_on(self):
    rig = Rig(road=True)
    rig.answer(R.LEVEL_WET)
    rig.step()
    rig.slip()
    rig.params.d[W.ROAD_PARAM] = False
    out = rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual((out['level'], out['reason'], out['road']), (Level.SLIP, Reason.SLIP, Level.NORMAL))

  def test_switched_off_and_on_again_nothing_is_remembered(self):
    rig = Rig(road=True)
    rig.answer(R.LEVEL_ICY)
    rig.step()
    rig.silence()
    self.assertEqual(rig.run(40)['level'], Level.ICY)   # held
    rig.params.d[W.ROAD_PARAM] = False
    self.assertEqual(rig.run(W.PARAMS_EVERY_FRAMES)['level'], Level.NORMAL)
    rig.params.d[W.ROAD_PARAM] = True
    out = rig.run(W.PARAMS_EVERY_FRAMES + 5)
    self.assertEqual((out['level'], out['road_state']), (Level.NORMAL, RI.NO_VERDICT))

  def test_weather_caution_off_and_on_again_nothing_is_remembered(self):
    rig = Rig(road=True)
    rig.answer(R.LEVEL_ICY)
    rig.step()
    rig.silence()
    self.assertEqual(rig.run(40)['level'], Level.ICY)   # held
    rig.params.d[W.PARAM] = False
    out = rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual((out['level'], out['road'], out['road_state'], out['hold']), (Level.NORMAL, Level.NORMAL, RI.OFF, 0.0))
    rig.params.d[W.PARAM] = True
    out = rig.run(W.PARAMS_EVERY_FRAMES + 5)
    self.assertEqual((out['level'], out['road'], out['road_state']), (Level.NORMAL, Level.NORMAL, RI.NO_VERDICT))

  def test_on_without_any_message_nothing_happens(self):
    rig = Rig(road=True)
    for _ in range(200):
      out = rig.step()
      self.assertEqual((out['level'], out['road'], out['road_state']), (Level.NORMAL, Level.NORMAL, RI.NO_MESSAGE))
    self.assertFalse(rig.wc.faulted)
    self.assertIs(rig.wc._road_faulted, False)

  def test_a_dry_or_unknown_road_does_nothing(self):
    rig = Rig(road=True)
    rig.request = 2.0
    rig.answer(R.LEVEL_NORMAL)
    out = rig.run(100)
    self.assertEqual((out['level'], out['a'], out['locked'], out['road_state']), (Level.NORMAL, 2.0, False, RI.FRESH))
    rig.answer(R.LEVEL_NONE)
    out = rig.run(100)
    self.assertEqual((out['level'], out['a'], out['road_state']), (Level.NORMAL, 2.0, RI.NO_VERDICT))


class TestRoadLevels(unittest.TestCase):
  def setUp(self):
    self.rig = Rig(road=True)
    self.rig.request, self.rig.model, self.rig.boost = 2.0, 0.3, 0.4
    self.rig.personality = STANDARD
    self.rig.step()

  def test_wet_is_the_quiet_level(self):
    self.rig.answer(R.LEVEL_WET)
    seen = [self.rig.step() for _ in range(400)]
    for out in seen:
      self.assertEqual((out['level'], out['reason'], out['road']), (Level.WET, Reason.ROAD_WEATHER, Level.WET))
      self.assertEqual((out['locked'], out['blocked'], out['personality'], out['fade'], out['e2e']), (False, False, STANDARD, 1.0, 0.7))
      self.assertEqual(out['events'], [])
    self.assertEqual(seen[-1]['a'], 1.2)
    self.assertTrue(self.rig.wc._limiting)

  def test_wet_comes_down_at_half_and_never_steps(self):
    self.rig.answer(R.LEVEL_WET)
    prev = 2.0
    for _ in range(40):
      out = self.rig.step()
      self.assertLessEqual(prev - out['a'], 0.5 * DT_S + 1e-9)
      self.assertGreaterEqual(out['a'], 1.2)
      prev = out['a']
    self.assertEqual(prev, 1.2)

  def test_heavy_rain_is_loud(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    seen = [self.rig.step() for _ in range(300)]
    for out in seen:
      self.assertEqual((out['level'], out['reason']), (Level.HEAVY_WATER, Reason.ROAD_WEATHER))
      self.assertEqual((out['locked'], out['blocked'], out['personality']), (True, True, RELAXED))
    self.assertEqual((seen[-1]['a'], seen[-1]['fade'], seen[-1]['e2e']), (1.0, 0.0, 0.3))
    self.assertEqual([out['events'] for out in seen if out['events']], [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    self.assertEqual([out['events'] for out in seen[:W.ANNOUNCE_FRAMES]], [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_icy_is_loud(self):
    self.rig.answer(R.LEVEL_ICY)
    seen = [self.rig.step() for _ in range(300)]
    self.assertEqual((seen[-1]['level'], seen[-1]['reason'], seen[-1]['a'], seen[-1]['fade']), (Level.ICY, Reason.ROAD_WEATHER, 0.8, 0.0))
    self.assertEqual((seen[-1]['locked'], seen[-1]['blocked'], seen[-1]['personality']), (True, True, RELAXED))
    self.assertEqual([out['events'] for out in seen if out['events']], [ICY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_the_limit_moves_at_the_ramp_between_levels(self):
    self.rig.answer(R.LEVEL_WET)
    self.assertEqual(self.rig.seconds(3.0)['a'], 1.2)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    prev = 1.2
    for _ in range(20):
      out = self.rig.step()
      self.assertLessEqual(prev - out['a'], 0.5 * DT_S + 1e-9)
      prev = out['a']
    self.assertEqual(prev, 1.0)
    self.rig.answer(R.LEVEL_ICY)
    for _ in range(20):
      out = self.rig.step()
      self.assertLessEqual(prev - out['a'], 0.5 * DT_S + 1e-9)
      prev = out['a']
    self.assertEqual(prev, 0.8)

  def test_wet_to_heavy_rain_is_announced_and_heavy_rain_to_icy_again(self):
    self.rig.answer(R.LEVEL_WET)
    self.assertEqual(events_in(self.rig, 200), [])
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 200), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 200), [ICY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_easing_takes_two_answers_and_is_silent(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(10.0)
    self.rig.answer(R.LEVEL_WET)
    seen = [self.rig.step() for _ in range(2400)]
    self.assertEqual({out['level'] for out in seen}, {Level.ICY})
    self.rig.answer(R.LEVEL_WET)
    seen = [self.rig.step() for _ in range(200)]
    self.assertEqual({out['level'] for out in seen}, {Level.WET})
    self.assertEqual([out['events'] for out in seen if out['events']], [])
    self.assertEqual((seen[0]['locked'], seen[0]['blocked'], seen[0]['personality']), (False, False, STANDARD))
    self.assertEqual((seen[-1]['a'], seen[-1]['fade'], seen[-1]['e2e']), (1.2, 1.0, 0.7))
    # up from 0.8 to 1.2 at the ramp, the boost back over two seconds
    prev_a, prev_e2e = 0.8, 0.3
    for out in seen:
      self.assertLessEqual(out['a'] - prev_a, 0.5 * DT_S + 1e-9)
      self.assertLessEqual(out['e2e'] - prev_e2e, 0.4 * DT_S / 2.0 + 1e-9)
      prev_a, prev_e2e = out['a'], out['e2e']

  def test_the_road_weather_never_starts_the_slip_time(self):
    self.rig.answer(R.LEVEL_ICY)
    out = self.rig.seconds(5.0)
    self.assertEqual((out['left'], self.rig.wc._slip_count), (0.0, 0))


class TestRoadHold(unittest.TestCase):
  def setUp(self):
    self.rig = Rig(road=True)
    self.rig.request = 2.0
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(5.0)

  def test_no_verdict_holds_the_level_ten_minutes_then_releases_at_the_ramp(self):
    self.rig.silence()
    out = self.rig.seconds(600.0)
    self.assertEqual((out['level'], out['locked'], out['a'], out['road_state']), (Level.ICY, True, 0.8, RI.FROZEN))
    self.assertAlmostEqual(out['hold'], DT_S, places=6)
    prev = 0.8
    seen = [self.rig.step() for _ in range(60)]
    for out in seen:
      self.assertEqual((out['level'], out['locked'], out['road_state']), (Level.NORMAL, False, RI.NO_VERDICT))
      self.assertLessEqual(out['a'] - prev, 0.5 * DT_S + 1e-9)
      prev = out['a']
    self.assertEqual(prev, 2.0)
    self.assertEqual([out['events'] for out in seen if out['events']], [])

  def test_a_message_that_stops_coming_holds_it_the_same_way(self):
    self.rig.weather_behind = 5.1    # the program died: its last message only gets older
    out = self.rig.seconds(600.0)
    self.assertEqual((out['level'], out['road_state']), (Level.ICY, RI.FROZEN))
    self.assertEqual(self.rig.seconds(1.0)['level'], Level.NORMAL)
    self.assertEqual(self.rig.step()['road_state'], RI.NO_MESSAGE)

  def test_a_stale_last_message_saying_something_stricter_cannot_raise_it(self):
    rig = Rig(road=True)
    rig.answer(R.LEVEL_WET)
    rig.seconds(2.0)
    rig.answer(R.LEVEL_ICY)
    rig.weather_behind = 6.0
    self.assertEqual(rig.seconds(30.0)['level'], Level.WET)

  def test_an_invalid_message_freezes_too(self):
    self.rig.answer(R.LEVEL_NORMAL)
    self.rig.weather_valid = False
    out = self.rig.seconds(30.0)
    self.assertEqual((out['level'], out['road_state']), (Level.ICY, RI.FROZEN))

  def test_another_rules_version_freezes_too(self):
    self.rig.answer(R.LEVEL_NORMAL, version=R.RULES_VERSION + 1)
    out = self.rig.seconds(30.0)
    self.assertEqual((out['level'], out['road_state']), (Level.ICY, RI.FROZEN))

  def test_a_verdict_back_during_the_hold_carries_on(self):
    self.rig.silence()
    self.rig.seconds(300.0)
    self.rig.answer(R.LEVEL_ICY)
    out = self.rig.step()
    self.assertEqual((out['level'], out['road_state'], out['hold']), (Level.ICY, RI.FRESH, 0.0))

  def test_nothing_is_announced_when_the_hold_ends_or_the_verdict_returns(self):
    self.rig.seconds(10.0)   # the icy announcement has been made
    self.rig.silence()
    self.assertEqual(events_in(self.rig, 6000), [])
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 300), [])


class TestRoadAndSlip(unittest.TestCase):
  def setUp(self):
    self.rig = Rig(road=True)
    self.rig.request = 2.0
    self.rig.step()

  def test_a_slip_on_a_dry_road(self):
    self.rig.answer(R.LEVEL_NORMAL)
    self.rig.step()
    out = self.rig.slip()
    self.assertEqual((out['level'], out['reason'], out['road']), (Level.SLIP, Reason.SLIP, Level.NORMAL))
    self.assertEqual(self.rig.seconds(600.0)['level'], Level.NORMAL)

  def test_a_slip_over_each_road_level_and_back_without_a_word(self):
    for theirs, ours, event in ((R.LEVEL_WET, Level.WET, None), (R.LEVEL_HEAVY_WATER, Level.HEAVY_WATER, HEAVY_EVENT),
                                (R.LEVEL_ICY, Level.ICY, ICY_EVENT)):
      rig = Rig(road=True)
      rig.answer(theirs)
      self.assertEqual(events_in(rig, 200), [] if event is None else [event] * W.ANNOUNCE_FRAMES)
      out = rig.slip()
      self.assertEqual((out['level'], out['reason'], out['road']), (Level.SLIP, Reason.SLIP, ours))
      self.assertEqual(events_in(rig, 200), [[W.EventNameSP.weatherCautionSlip]] * W.ANNOUNCE_FRAMES)
      rig.seconds(590.0 - 200 * DT_S)
      seen = [rig.step() for _ in range(400)]
      self.assertEqual((seen[-1]['level'], seen[-1]['reason'], seen[-1]['left']), (ours, Reason.ROAD_WEATHER, 0.0))
      self.assertEqual([r['events'] for r in seen if r['events']], [], ours)

  def test_an_icy_road_and_a_slip_have_the_same_limit_and_their_own_words(self):
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(self.rig.seconds(5.0)['a'], 0.8)
    out = self.rig.slip()
    self.assertEqual((out['level'], out['a'], out['locked']), (Level.SLIP, 0.8, True))

  def test_the_road_eases_under_a_slip_and_the_slip_still_runs_its_time(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.step()
    self.rig.slip()
    self.rig.answer(R.LEVEL_NORMAL)
    self.rig.seconds(1.0)
    self.rig.answer(R.LEVEL_NORMAL)
    out = self.rig.seconds(1.0)
    self.assertEqual((out['level'], out['reason'], out['road']), (Level.SLIP, Reason.SLIP, Level.NORMAL))
    self.assertEqual(self.rig.seconds(600.0)['level'], Level.NORMAL)

  def test_the_strictest_of_the_road_and_the_forced_value(self):
    rig = Rig(road=True, forced=Level.ICY)
    rig.answer(R.LEVEL_HEAVY_WATER)
    out = rig.step()
    self.assertEqual((out['level'], out['reason'], out['road']), (Level.ICY, Reason.FORCED, Level.HEAVY_WATER))
    rig = Rig(road=True, forced=Level.WET)
    rig.answer(R.LEVEL_HEAVY_WATER)
    out = rig.step()
    self.assertEqual((out['level'], out['reason']), (Level.HEAVY_WATER, Reason.ROAD_WEATHER))


class TestRoadAnnounce(unittest.TestCase):
  """No second chime for the same weather: a loud road weather level that is back within 15 minutes of its last frame is
  not announced again unless it is stricter. The slip level and the forced one keep their own rule."""

  def setUp(self):
    self.rig = Rig(road=True)
    self.rig.step()

  def away(self, seconds: float) -> None:
    """Two dry answers end the level; then `seconds` on a dry road."""
    self.rig.answer(R.LEVEL_NORMAL)
    self.rig.step()
    self.rig.answer(R.LEVEL_NORMAL)
    self.assertEqual(self.rig.step()['level'], Level.NORMAL)
    self.rig.seconds(seconds - 2 * DT_S)

  def test_the_number(self):
    self.assertEqual(W.REANNOUNCE_S, 900.0)

  def test_back_within_fifteen_minutes_it_is_not_announced_again(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 200), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    self.away(899.0)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    seen = [self.rig.step() for _ in range(400)]
    self.assertEqual((seen[0]['level'], seen[0]['locked']), (Level.HEAVY_WATER, True))   # in force all the same
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_back_after_fifteen_minutes_it_is(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 200), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    self.away(900.0)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_the_fifteen_minutes_run_from_its_last_frame_not_from_the_announcement(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.rig.seconds(1200.0)       # in force for twenty minutes
    self.away(600.0)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [])

  def test_back_stricter_it_is_announced(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.rig.seconds(10.0)
    self.away(60.0)
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 400), [ICY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_back_milder_it_is_not(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(10.0)
    self.away(60.0)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [])
    # and icy after that is not said again either: it was in force less than fifteen minutes ago
    self.rig.answer(R.LEVEL_ICY)
    seen = [self.rig.step() for _ in range(400)]
    self.assertEqual(seen[0]['level'], Level.ICY)
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def ease_to(self, theirs: int) -> None:
    """Two answers in a row saying `theirs`: the level eases to it."""
    self.rig.answer(theirs)
    self.rig.step()
    self.rig.answer(theirs)
    self.rig.step()

  def test_icy_that_eases_to_heavy_rain_and_comes_back_says_icy_once(self):
    # the verdict wanders across the ice line every few minutes: one "Icy Roads", not one per crossing
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 200), [ICY_EVENT] * W.ANNOUNCE_FRAMES)
    for _ in range(3):
      self.ease_to(R.LEVEL_HEAVY_WATER)
      out = self.rig.seconds(240.0)
      self.assertEqual((out['level'], out['locked']), (Level.HEAVY_WATER, True))
      self.rig.answer(R.LEVEL_ICY)
      seen = [self.rig.step() for _ in range(400)]
      self.assertEqual(seen[0]['level'], Level.ICY)
      self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_icy_back_after_fifteen_minutes_of_heavy_rain_is_announced(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(10.0)
    self.ease_to(R.LEVEL_HEAVY_WATER)
    self.assertEqual(self.rig.seconds(900.0)['level'], Level.HEAVY_WATER)
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 400), [ICY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_heavy_rain_under_an_icy_spell_is_not_said_when_the_ice_goes(self):
    # icy covers heavy rain: easing to it is silent, and so is heavy rain coming back after a dry gap
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(10.0)
    self.ease_to(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 200), [])
    self.away(60.0)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [])

  def test_a_road_level_the_car_fell_back_to_after_a_slip_counts_as_said(self):
    # the slip came first and was announced; heavy rain started under it and takes over without a word. Leaving and
    # coming back within fifteen minutes it stays silent: the icon and the locked bars are there all the same
    self.rig.answer(R.LEVEL_NORMAL)
    self.rig.step()
    self.rig.slip()
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(len(events_in(self.rig, 200)), W.ANNOUNCE_FRAMES)       # "Slippery Roads"
    out = self.rig.seconds(600.0)
    self.assertEqual((out['level'], out['reason']), (Level.HEAVY_WATER, Reason.ROAD_WEATHER))
    self.away(60.0)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    seen = [self.rig.step() for _ in range(400)]
    self.assertEqual((seen[0]['level'], seen[0]['locked']), (Level.HEAVY_WATER, True))
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_through_the_wet_level_and_back(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.rig.seconds(10.0)
    self.rig.answer(R.LEVEL_WET)
    self.rig.step()
    self.rig.answer(R.LEVEL_WET)
    self.assertEqual(self.rig.seconds(120.0)['level'], Level.WET)
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    seen = [self.rig.step() for _ in range(400)]
    self.assertEqual(seen[0]['level'], Level.HEAVY_WATER)
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_a_level_never_announced_is_announced_when_it_returns(self):
    self.rig.engaged = False
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [])
    self.away(60.0)
    self.rig.engaged = True
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_a_level_that_started_hand_driven_is_announced_at_the_engagement(self):
    self.rig.engaged = False
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 400), [])
    self.assertEqual(events_in(self.rig, 400, engaged=True), [ICY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_held_then_ended_then_back_is_not_announced_again(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(10.0)
    self.rig.silence()
    self.assertEqual(self.rig.seconds(601.0)['level'], Level.NORMAL)
    self.rig.answer(R.LEVEL_ICY)
    seen = [self.rig.step() for _ in range(400)]
    self.assertEqual(seen[0]['level'], Level.ICY)
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_the_slip_level_keeps_its_own_rule(self):
    self.rig.answer(R.LEVEL_NORMAL)
    slip_event = [W.EventNameSP.weatherCautionSlip]
    self.rig.slip()
    self.assertEqual(events_in(self.rig, 200), [slip_event] * W.ANNOUNCE_FRAMES)
    self.rig.seconds(601.0)
    self.rig.slip()           # one minute after the level ended: announced again, as before
    self.assertEqual(events_in(self.rig, 200), [slip_event] * W.ANNOUNCE_FRAMES)

  def test_a_slip_soon_after_an_icy_road_was_announced_is_announced(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(10.0)
    self.rig.slip()
    self.assertEqual(events_in(self.rig, 200), [[W.EventNameSP.weatherCautionSlip]] * W.ANNOUNCE_FRAMES)

  def test_the_forced_value_keeps_its_own_rule(self):
    rig = Rig(forced=Level.HEAVY_WATER)
    self.assertEqual(events_in(rig, 150), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    rig.params.d[W.FORCE_PARAM] = None
    self.assertEqual(rig.run(W.PARAMS_EVERY_FRAMES)['level'], Level.NORMAL)
    rig.params.d[W.FORCE_PARAM] = Level.HEAVY_WATER
    self.assertEqual(events_in(rig, W.PARAMS_EVERY_FRAMES + 150), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_the_forced_value_soon_after_the_same_road_level_is_announced(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 200), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    self.away(60.0)
    self.rig.params.d[W.FORCE_PARAM] = Level.HEAVY_WATER
    seen = events_in(self.rig, W.PARAMS_EVERY_FRAMES + 150)
    self.assertEqual(seen, [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    self.assertEqual(self.rig.wc.reason, Reason.FORCED)

  def test_a_road_level_soon_after_the_same_forced_level_is_announced(self):
    rig = Rig(road=True, forced=Level.HEAVY_WATER)
    rig.answer(R.LEVEL_NORMAL)
    self.assertEqual(events_in(rig, 150), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)
    rig.params.d[W.FORCE_PARAM] = None
    self.assertEqual(rig.run(W.PARAMS_EVERY_FRAMES)['level'], Level.NORMAL)
    rig.answer(R.LEVEL_HEAVY_WATER)
    seen = [rig.step() for _ in range(200)]
    self.assertEqual(seen[0]['reason'], Reason.ROAD_WEATHER)
    self.assertEqual([r['events'] for r in seen if r['events']], [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_an_icy_road_soon_after_a_slip_level_ended_is_announced(self):
    self.rig.answer(R.LEVEL_NORMAL)
    self.rig.step()
    self.rig.slip()
    self.assertEqual(len(events_in(self.rig, 200)), W.ANNOUNCE_FRAMES)
    self.assertEqual(self.rig.seconds(600.0)['level'], Level.NORMAL)
    self.rig.seconds(60.0)
    self.rig.answer(R.LEVEL_ICY)
    self.assertEqual(events_in(self.rig, 200), [ICY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_switching_the_road_weather_off_forgets_what_was_announced(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.rig.seconds(10.0)
    self.rig.params.d[W.PARAM] = False
    self.rig.run(W.PARAMS_EVERY_FRAMES)
    self.rig.params.d[W.PARAM] = True
    self.assertEqual(events_in(self.rig, W.PARAMS_EVERY_FRAMES + 150), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)

  def test_a_clock_that_went_back_does_not_silence_it(self):
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.rig.seconds(10.0)
    self.away(60.0)
    self.rig.t -= 3600 * SECOND
    self.rig.answer(R.LEVEL_HEAVY_WATER)
    self.assertEqual(events_in(self.rig, 400), [HEAVY_EVENT] * W.ANNOUNCE_FRAMES)


class TestRoadFault(unittest.TestCase):
  """An error in the road weather part ends that part for the rest of the drive; the slip level carries on."""

  def setUp(self):
    self.rig = Rig(road=True)
    self.rig.request, self.rig.model, self.rig.boost = 2.0, 0.3, 0.4
    self.rig.answer(R.LEVEL_ICY)
    out = self.rig.seconds(5.0)
    self.assertEqual((out['level'], out['a'], out['e2e']), (Level.ICY, 0.8, 0.3))

  def broken(self, frames: int = 1) -> list:
    with patch.object(W, "cloudlog") as cloudlog, patch.object(W.road_input.RoadInput, "step", side_effect=RuntimeError("boom")):
      seen = [self.rig.step() for _ in range(frames)]
      self.assertEqual(cloudlog.exception.call_count, 1)
    return seen

  def test_the_level_ends_through_the_ramps_and_only_that_part_is_off(self):
    prev_a, prev_e2e = 0.8, 0.3
    for out in self.broken(80):
      self.assertEqual((out['level'], out['reason'], out['locked'], out['blocked'], out['road']),
                       (Level.NORMAL, Reason.NONE, False, False, Level.NORMAL))
      self.assertLessEqual(out['a'] - prev_a, 0.5 * DT_S + 1e-9)
      self.assertLessEqual(out['e2e'] - prev_e2e, 0.4 * DT_S / 2.0 + 1e-9)
      prev_a, prev_e2e = out['a'], out['e2e']
    self.assertEqual((prev_a, prev_e2e), (2.0, 0.7))
    self.assertFalse(self.rig.wc.faulted)
    self.assertIs(self.rig.wc._road_faulted, True)

  def test_it_stays_off_after_the_cause_is_gone(self):
    self.broken()
    self.rig.answer(R.LEVEL_ICY)
    for _ in range(200):
      out = self.rig.step()
      self.assertEqual((out['level'], out['road']), (Level.NORMAL, Level.NORMAL))

  def test_the_slip_level_still_works(self):
    self.broken()
    out = self.rig.slip()
    self.assertEqual((out['level'], out['reason'], out['locked']), (Level.SLIP, Reason.SLIP, True))
    self.assertEqual(self.rig.seconds(5.0)['a'], 0.8)
    self.assertFalse(self.rig.wc.faulted)

  def test_the_forced_value_still_works(self):
    self.broken()
    self.rig.params.d[W.FORCE_PARAM] = Level.HEAVY_WATER
    out = self.rig.run(W.PARAMS_EVERY_FRAMES)
    self.assertEqual((out['level'], out['reason']), (Level.HEAVY_WATER, Reason.FORCED))

  def test_a_failing_read_is_the_same_fault(self):
    with patch.object(W, "cloudlog") as cloudlog, patch.object(W.road_input, "read", side_effect=RuntimeError("boom")):
      out = self.rig.run(20)
      self.assertEqual(cloudlog.exception.call_count, 1)
    self.assertEqual((out['level'], out['road']), (Level.NORMAL, Level.NORMAL))
    self.assertFalse(self.rig.wc.faulted)
    self.assertIs(self.rig.wc._road_faulted, True)

  def test_a_switch_that_cannot_be_read_ends_the_road_part_and_nothing_else(self):
    # a params library that does not know the key: the slip level must not go down with it
    rig = Rig(params=NoRoadKeyParams(road=True))
    rig.request = 2.0
    rig.answer(R.LEVEL_ICY)
    with patch.object(W, "cloudlog") as cloudlog:
      for _ in range(2 * W.PARAMS_EVERY_FRAMES + 5):
        out = rig.step()
        self.assertEqual((out['level'], out['road'], out['locked'], out['a']), (Level.NORMAL, Level.NORMAL, False, 2.0))
      self.assertEqual(cloudlog.exception.call_count, 1)
      out = rig.slip()
    self.assertEqual((out['level'], out['reason'], out['locked']), (Level.SLIP, Reason.SLIP, True))
    self.assertEqual(rig.seconds(5.0)['a'], 0.8)
    self.assertFalse(rig.wc.faulted)
    self.assertIs(rig.wc._road_faulted, True)
    self.assertFalse(rig.wc._road_on)

  def test_a_read_that_keeps_failing_is_reported_once(self):
    rig = Rig(params=NoRoadKeyParams(road=True))
    with patch.object(W, "cloudlog") as cloudlog:
      rig.run(5 * W.PARAMS_EVERY_FRAMES)
      self.assertEqual(rig.params.reads, 15)     # the switch, the forced value and the failing read, five times
      self.assertEqual(cloudlog.exception.call_count, 1)
    self.assertFalse(rig.wc.faulted)

  def test_the_forced_value_still_works_when_the_switch_cannot_be_read(self):
    rig = Rig(params=NoRoadKeyParams(forced=Level.ICY))
    with patch.object(W, "cloudlog"):
      out = rig.seconds(5.0)
    self.assertEqual((out['level'], out['reason'], out['locked']), (Level.ICY, Reason.FORCED, True))

  def test_a_fault_latch_holding_garbage_reads_as_faulted(self):
    self.rig.wc._road_faulted = None
    out = self.rig.step()
    self.assertEqual((out['level'], out['road']), (Level.NORMAL, Level.ICY))   # the part is not stepped: its level is not used

  def test_a_fault_of_the_whole_feature_clears_the_road_part_too(self):
    with patch.object(W, "cloudlog"), patch.object(W, "hold_left", side_effect=RuntimeError("boom")):
      out = self.rig.step()
    self.assertEqual((out['level'], out['road'], out['road_state']), (Level.NORMAL, Level.NORMAL, RI.OFF))
    self.assertTrue(self.rig.wc.faulted)


if __name__ == "__main__":
  unittest.main()
