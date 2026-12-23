"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the planner's rules: the slip latch (start, restart, expiry, speed line, hand-driven), the
# forced level, level and reason, the gap lock, the limit and its ramps, the boost fade, the switch, a car without
# openpilot longitudinal control, and what a fault does. unittest.TestCase, setUp only, fake params only (runs under
# the on-device shim too).
import math
import unittest
from unittest.mock import patch

from opendbc.car.interfaces import ACCEL_MAX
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
  """One announcement per level that starts or gets stricter, while openpilot controls the speed."""

  def setUp(self):
    self.rig = Rig()
    self.rig.step()

  def frames_with(self, n: int, **kw) -> list:
    out = [self.rig.step(**kw)['events']]
    out += [self.rig.step()['events'] for _ in range(n - 1)]
    return out

  def test_a_slip_is_announced_for_half_a_second(self):
    self.assertEqual(self.rig.step()['events'], [])
    first = self.rig.slip()['events']
    self.assertEqual(first, [W.EventNameSP.weatherCautionSlip])
    rest = self.frames_with(30)
    self.assertEqual(rest[:W.ANNOUNCE_FRAMES - 1], [[W.EventNameSP.weatherCautionSlip]] * (W.ANNOUNCE_FRAMES - 1))
    self.assertEqual(rest[W.ANNOUNCE_FRAMES - 1:], [[]] * (31 - W.ANNOUNCE_FRAMES))
    self.assertEqual(W.ANNOUNCE_FRAMES, 10)

  def test_a_new_light_during_the_level_is_not_announced_again(self):
    self.rig.slip()
    self.rig.seconds(60.0)
    self.assertEqual(self.rig.slip()['events'], [])
    self.assertEqual([e for e in self.frames_with(40) if e], [])

  def test_announced_again_after_the_level_was_normal(self):
    self.rig.slip()
    self.rig.seconds(601.0)
    self.assertEqual(self.rig.step()['level'], Level.NORMAL)
    self.assertEqual(self.rig.slip()['events'], [W.EventNameSP.weatherCautionSlip])

  def test_a_slip_while_hand_driven_waits_for_the_engagement(self):
    self.rig.engaged = False
    self.assertEqual(self.rig.slip()['events'], [])
    self.assertEqual([e for e in self.frames_with(200) if e], [])
    got = self.frames_with(15, engaged=True)
    self.assertEqual(got[:10], [[W.EventNameSP.weatherCautionSlip]] * 10)
    self.assertEqual(got[10:], [[]] * 5)

  def test_a_level_that_ended_before_the_engagement_is_never_announced(self):
    self.rig.engaged = False
    self.rig.slip()
    self.rig.seconds(601.0)
    self.assertEqual([e for e in self.frames_with(40, engaged=True) if e], [])

  def test_disengaging_during_the_half_second_keeps_it_short(self):
    self.rig.slip()
    got = self.frames_with(15, engaged=False)
    self.assertEqual(sum(1 for e in got if e), W.ANNOUNCE_FRAMES - 1)
    self.assertEqual([e for e in self.frames_with(100, engaged=True) if e], [])   # and once only

  def test_each_forced_level_has_its_event(self):
    for forced, event in ((Level.WET, W.EventNameSP.weatherCautionWet), (Level.ICY, W.EventNameSP.weatherCautionIcy),
                          (Level.SLIP, W.EventNameSP.weatherCautionSlip)):
      rig = Rig(forced=forced)
      self.assertEqual(rig.step()['events'], [event])

  def test_a_stricter_level_is_announced_and_easing_back_is_not(self):
    rig = Rig(forced=Level.WET)
    self.assertEqual(rig.step()['events'], [W.EventNameSP.weatherCautionWet])
    rig.seconds(5.0)
    self.assertEqual(rig.slip()['events'], [W.EventNameSP.weatherCautionSlip])
    rig.seconds(599.0)
    seen = [rig.step() for _ in range(60)]
    self.assertEqual(seen[-1]['level'], Level.WET)
    self.assertEqual([r['events'] for r in seen if r['events']], [])

  def test_after_easing_back_the_stricter_level_is_announced_again(self):
    rig = Rig(forced=Level.WET)
    rig.step()
    rig.slip()
    rig.seconds(601.0)
    self.assertEqual(rig.slip()['events'], [W.EventNameSP.weatherCautionSlip])

  def test_nothing_with_the_switch_off(self):
    rig = Rig(on=False)
    self.assertEqual([r for r in (rig.step(lamp=1)['events'] for _ in range(50)) if r], [])

  def test_switched_off_mid_announcement_it_stops(self):
    self.rig.slip()
    self.rig.params.d[W.PARAM] = False
    got = self.frames_with(W.PARAMS_EVERY_FRAMES + 5)
    self.assertEqual(got[-5:], [[]] * 5)

  def test_the_event_is_not_added_twice_in_a_frame(self):
    self.rig.slip()
    self.rig.events.clear()
    self.rig.events.add(W.EventNameSP.weatherCautionSlip)
    self.rig.wc.update(self.rig.sm())
    self.assertEqual(self.rig.events.names, [W.EventNameSP.weatherCautionSlip])

  def test_without_an_events_object_nothing_is_announced_and_nothing_breaks(self):
    wc = W.WeatherCaution(car_params(), None, FakeParams())
    rig = Rig()
    rig.wc = wc
    rig.step()
    out = rig.slip()
    self.assertEqual((out['level'], out['events']), (Level.SLIP, []))
    self.assertFalse(wc.faulted)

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
    with patch.object(W, "cloudlog"), patch.object(W, "slip_starts", side_effect=RuntimeError("boom")):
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
    with patch.object(W, "cloudlog"), patch.object(W, "slip_starts", side_effect=RuntimeError("boom")):
      rig.step()
    for _ in range(50):
      self.assertEqual(rig.step(lamp=True)['level'], Level.NORMAL)
    self.assertTrue(rig.wc.faulted)

  def test_a_fault_in_the_limit_returns_the_request(self):
    rig = Rig()
    rig.step()
    with patch.object(W, "cloudlog"), patch.object(W, "next_limit", side_effect=RuntimeError("boom")):
      self.assertEqual(rig.wc.limit(1.5, False), 1.5)
    self.assertTrue(rig.wc.faulted)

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
