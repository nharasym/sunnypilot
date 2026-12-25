"""HL-FEAT(road-weather): the pure rules. Plain unittest; no clock, no file, no network. Every position here is made up."""
import ast
import math
import os
import unittest

from openpilot.sunnypilot.road_weather import rules as R

HERE = R.Position(10.0, 20.0)


def north(metres: float) -> R.Position:
  return R.Position(10.0 + metres / 111195.0, 20.0)


def period(t=1000.0, condition=R.DRY, **kw) -> R.Period:
  return R.Period(t=t, condition=condition, **kw)


class TestPosition(unittest.TestCase):
  def test_a_good_position(self):
    self.assertTrue(R.good_position(True, True, True, 4.0, 10.0, 20.0, 0.1))

  def test_no_fix_stale_or_not_fused_is_not_good(self):
    self.assertFalse(R.good_position(False, True, True, 4.0, 10.0, 20.0, 0.1))
    self.assertFalse(R.good_position(True, False, True, 4.0, 10.0, 20.0, 0.1))
    self.assertFalse(R.good_position(True, True, False, 4.0, 10.0, 20.0, 0.1))
    self.assertFalse(R.good_position(True, True, True, 4.0, 10.0, 20.0, R.POSITION_FRESH_S + 0.1))

  def test_an_unstated_or_loose_accuracy_is_not_good(self):
    self.assertFalse(R.good_position(True, True, True, 0.0, 10.0, 20.0, 0.1))     # 0 = the receiver did not say
    self.assertTrue(R.good_position(True, True, True, R.ACCURACY_MAX_M, 10.0, 20.0, 0.1))
    self.assertFalse(R.good_position(True, True, True, R.ACCURACY_MAX_M + 0.1, 10.0, 20.0, 0.1))
    self.assertFalse(R.good_position(True, True, True, math.nan, 10.0, 20.0, 0.1))

  def test_the_empty_message_position_is_not_good(self):
    self.assertFalse(R.good_position(True, True, True, 4.0, 0.0, 0.0, 0.1))
    self.assertFalse(R.good_position(True, True, True, 4.0, 91.0, 20.0, 0.1))
    self.assertFalse(R.good_position(True, True, True, 4.0, math.nan, 20.0, 0.1))

  def test_distance(self):
    self.assertAlmostEqual(R.distance_m(HERE, north(1000.0)), 1000.0, delta=1.0)
    self.assertEqual(R.distance_m(HERE, HERE), 0.0)


class TestCold(unittest.TestCase):
  def test_cold_at_three_until_five(self):
    self.assertTrue(R.cold(False, 3.0, True))
    self.assertFalse(R.cold(False, 3.5, True))
    self.assertTrue(R.cold(True, 4.5, True))
    self.assertFalse(R.cold(True, 5.0, True))

  def test_a_temperature_that_is_not_valid_is_not_cold(self):
    self.assertFalse(R.cold(True, 0.0, False))      # an unset reading is 0.0: it must not hold the fast rate
    self.assertFalse(R.cold(True, math.nan, True))


class TestDue(unittest.TestCase):
  def test_never_asked_is_due(self):
    self.assertTrue(R.due(5.0, None, R.RESULT_NONE, 0, None, False))

  def test_slow_rate_after_an_answer(self):
    self.assertFalse(R.due(299.0, 0.0, R.RESULT_ANSWER, 0, 2000.0, False))
    self.assertTrue(R.due(300.0, 0.0, R.RESULT_ANSWER, 0, 2000.0, False))

  def test_fast_rate_after_an_answer(self):
    self.assertFalse(R.due(119.0, 0.0, R.RESULT_ANSWER, 0, 2000.0, True))
    self.assertTrue(R.due(120.0, 0.0, R.RESULT_ANSWER, 0, 2000.0, True))

  def test_far_enough_is_due_before_the_time_but_never_under_the_minimum_gap(self):
    self.assertTrue(R.due(150.0, 0.0, R.RESULT_ANSWER, 0, R.FAR_M, False))
    self.assertFalse(R.due(150.0, 0.0, R.RESULT_ANSWER, 0, R.FAR_M - 1.0, False))
    self.assertFalse(R.due(R.MIN_GAP_S - 1.0, 0.0, R.RESULT_ANSWER, 0, 3 * R.FAR_M, True))

  def test_a_parked_car_is_never_due(self):
    self.assertFalse(R.due(100000.0, 0.0, R.RESULT_ANSWER, 0, R.MOVED_M - 1.0, True))
    self.assertTrue(R.due(100000.0, 0.0, R.RESULT_ANSWER, 0, R.MOVED_M, True))

  def test_after_no_road_both_the_time_and_the_distance(self):
    self.assertFalse(R.due(R.NO_ROAD_WAIT_S, 0.0, R.RESULT_NO_ROAD, 0, R.NO_ROAD_MOVE_M - 1.0, True))
    self.assertFalse(R.due(R.NO_ROAD_WAIT_S - 1.0, 0.0, R.RESULT_NO_ROAD, 0, 5 * R.NO_ROAD_MOVE_M, True))
    self.assertTrue(R.due(R.NO_ROAD_WAIT_S, 0.0, R.RESULT_NO_ROAD, 0, R.NO_ROAD_MOVE_M, False))

  def test_failures_back_off(self):
    waits = [R.backoff_s(n) for n in (1, 2, 3, 4, 5, 6, 50)]
    self.assertEqual(waits, [30.0, 60.0, 120.0, 240.0, 300.0, 300.0, 300.0])
    self.assertFalse(R.due(29.0, 0.0, R.RESULT_FAILED, 1, None, False))
    self.assertTrue(R.due(30.0, 0.0, R.RESULT_FAILED, 1, None, False))
    self.assertFalse(R.due(119.0, 0.0, R.RESULT_FAILED, 3, 9000.0, True))

  def test_a_failure_that_was_sent_is_not_repeated_from_the_same_spot(self):
    # it may have been charged: a parked car does not pay for it again every five minutes
    self.assertFalse(R.due(1e6, 0.0, R.RESULT_FAILED, 1, None, False, 0.0))
    self.assertFalse(R.due(1e6, 0.0, R.RESULT_FAILED, 5, 9000.0, True, R.MOVED_M - 1.0))
    self.assertTrue(R.due(1e6, 0.0, R.RESULT_FAILED, 5, None, False, R.MOVED_M))
    self.assertFalse(R.due(29.0, 0.0, R.RESULT_FAILED, 1, None, False, 5000.0))      # the back-off still holds
    self.assertTrue(R.due(30.0, 0.0, R.RESULT_FAILED, 1, None, False, None))         # one that never left: free to retry

  def test_a_restart_in_the_same_boot_keeps_the_spacing(self):
    self.assertFalse(R.due(R.MIN_GAP_S - 1.0, 0.0, R.RESULT_NONE, 0, None, False))
    self.assertTrue(R.due(R.MIN_GAP_S, 0.0, R.RESULT_NONE, 0, None, False))

  def test_a_saved_time_from_ahead_of_the_clock_is_not_due(self):
    self.assertFalse(R.due(10.0, 500.0, R.RESULT_NONE, 0, None, False))

  def test_requests_in_the_hour(self):
    self.assertEqual(R.requests_in_hour([0.0, 100.0, 101.0, 3500.0, 3700.0], 3700.0), 3)     # an hour old or more: out
    self.assertEqual(R.requests_in_hour([5000.0], 3700.0), 0)      # from ahead of the clock: not counted


class TestAnswer(unittest.TestCase):
  def setUp(self):
    self.periods = (period(1000.0, R.DRY), period(1900.0, R.MOIST), period(2800.0, R.WET))

  def test_the_period_follows_the_services_own_clock(self):
    a = R.Answer(self.periods, server_t=1600.0)
    self.assertEqual(R.period_in_use(a, 0.0), (0, 600.0))
    self.assertEqual(R.period_in_use(a, 299.0), (0, 899.0))
    self.assertEqual(R.period_in_use(a, 300.0), (1, 0.0))
    self.assertEqual(R.period_in_use(a, 1200.0), (2, 0.0))

  def test_without_a_stated_time_the_first_period_starts_now(self):
    a = R.Answer(self.periods)
    self.assertEqual(R.period_in_use(a, 0.0), (0, 0.0))
    self.assertEqual(R.period_in_use(a, 900.0), (1, 0.0))

  def test_a_stated_time_far_from_the_first_period_is_not_believed(self):
    for odd in (1000.0 - R.TIME_SANE_BEFORE_S - 1.0, 1000.0 + R.TIME_SANE_AFTER_S + 1.0, math.inf):
      self.assertEqual(R.period_in_use(R.Answer(self.periods, server_t=odd), 0.0), (0, 0.0))

  def test_period_times_that_do_not_rise_fall_back_to_the_first(self):
    a = R.Answer((period(1000.0), period(900.0, R.ICE), period(2800.0)), server_t=1000.0)
    self.assertEqual(R.period_in_use(a, 5000.0)[0], 0)

  def test_no_periods(self):
    self.assertEqual(R.period_in_use(R.Answer(()), 10.0), (0, 0.0))

  def test_usable_for_twenty_minutes_and_ten_kilometres(self):
    self.assertTrue(R.usable(R.USABLE_S, R.USABLE_M))
    self.assertFalse(R.usable(R.USABLE_S + 1.0, 0.0))
    self.assertFalse(R.usable(0.0, R.USABLE_M + 1.0))
    self.assertFalse(R.usable(-1.0, 0.0))
    self.assertFalse(R.usable(math.nan, 0.0))

  def test_number(self):
    self.assertEqual(R.number(3), 3.0)
    self.assertEqual(R.number(2.5, 0, 100), 2.5)
    for bad in (None, "3", True, math.inf, math.nan, -1):
      self.assertTrue(math.isnan(R.number(bad, 0, 100)))


class TestVerdict(unittest.TestCase):
  def test_no_period_or_an_unknown_state_is_no_verdict(self):
    self.assertEqual(R.verdict(None), (R.LEVEL_NONE, R.REASON_NONE))
    self.assertEqual(R.verdict(period(condition=R.UNKNOWN, chance_ice=99.0)), (R.LEVEL_NONE, R.REASON_NONE))

  def test_dry_is_normal(self):
    self.assertEqual(R.verdict(period(condition=R.DRY)), (R.LEVEL_NORMAL, R.REASON_DRY))

  def test_the_rules_have_version_2_and_these_lines(self):
    self.assertEqual(R.RULES_VERSION, 2)
    self.assertEqual((R.WATER_FILM_MM, R.WATER_FILM_OUT_MM), (0.7, 0.5))
    self.assertEqual((R.HYDROPLANE_PCT, R.HYDROPLANE_OUT_PCT), (20.0, 16.0))
    self.assertEqual(R.ICE_CHANCE_PCT, 50.0)
    self.assertLess(R.WATER_FILM_OUT_MM, R.WATER_FILM_MM)
    self.assertLess(R.HYDROPLANE_OUT_PCT, R.HYDROPLANE_PCT)

  def test_a_damp_road_is_normal(self):
    self.assertEqual(R.verdict(period(condition=R.MOIST)), (R.LEVEL_NORMAL, R.REASON_MOIST))
    self.assertEqual(R.verdict(period(condition=R.MOIST, water_film_mm=0.04, risk_hydroplane=7.0)), (R.LEVEL_NORMAL, R.REASON_MOIST))
    self.assertEqual(R.verdict(period(condition=R.MOIST, water_film_mm=5.0)), (R.LEVEL_NORMAL, R.REASON_MOIST))   # the film counts on a wet road only
    for previous in (R.LEVEL_NONE, R.LEVEL_NORMAL, R.LEVEL_WET, R.LEVEL_HEAVY_WATER, R.LEVEL_ICY):
      self.assertEqual(R.verdict(period(condition=R.MOIST), previous), (R.LEVEL_NORMAL, R.REASON_MOIST))

  def test_a_wet_road_is_wet(self):
    self.assertEqual(R.verdict(period(condition=R.WET)), (R.LEVEL_WET, R.REASON_WET))
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.69, risk_hydroplane=19.9)), (R.LEVEL_WET, R.REASON_WET))
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.5, risk_hydroplane=16.0)), (R.LEVEL_WET, R.REASON_WET))

  def test_deep_water_or_a_hydroplane_risk_is_the_stricter_tier(self):
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=R.WATER_FILM_MM)), (R.LEVEL_HEAVY_WATER, R.REASON_WATER_FILM))
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=2.0, risk_hydroplane=60.0)), (R.LEVEL_HEAVY_WATER, R.REASON_WATER_FILM))
    self.assertEqual(R.verdict(period(condition=R.WET, risk_hydroplane=R.HYDROPLANE_PCT)), (R.LEVEL_HEAVY_WATER, R.REASON_HYDROPLANE))
    # the hydroplane figure counts whatever the stated road state
    self.assertEqual(R.verdict(period(condition=R.MOIST, risk_hydroplane=R.HYDROPLANE_PCT)), (R.LEVEL_HEAVY_WATER, R.REASON_HYDROPLANE))
    self.assertEqual(R.verdict(period(condition=R.DRY, risk_hydroplane=R.HYDROPLANE_PCT)), (R.LEVEL_HEAVY_WATER, R.REASON_HYDROPLANE))

  def test_heavy_water_starts_at_the_in_lines_whatever_came_before_but_heavy_water(self):
    wet_road = period(condition=R.WET, water_film_mm=0.6, risk_hydroplane=18.0)   # between the out lines and the in lines
    for previous in (R.LEVEL_NONE, R.LEVEL_NORMAL, R.LEVEL_WET, R.LEVEL_ICY, 99):
      self.assertEqual(R.verdict(wet_road, previous), (R.LEVEL_WET, R.REASON_WET), previous)
    self.assertEqual(R.verdict(wet_road), (R.LEVEL_WET, R.REASON_WET))

  def test_heavy_water_lasts_down_to_the_out_lines(self):
    heavy = R.LEVEL_HEAVY_WATER
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.6, risk_hydroplane=10.0), heavy), (heavy, R.REASON_WATER_FILM))
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=R.WATER_FILM_OUT_MM), heavy), (heavy, R.REASON_WATER_FILM))
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.49, risk_hydroplane=15.9), heavy), (R.LEVEL_WET, R.REASON_WET))
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.1, risk_hydroplane=R.HYDROPLANE_OUT_PCT), heavy),
                     (heavy, R.REASON_HYDROPLANE))
    self.assertEqual(R.verdict(period(condition=R.MOIST, risk_hydroplane=17.0), heavy), (heavy, R.REASON_HYDROPLANE))
    self.assertEqual(R.verdict(period(condition=R.MOIST, risk_hydroplane=15.0), heavy), (R.LEVEL_NORMAL, R.REASON_MOIST))
    self.assertEqual(R.verdict(period(condition=R.DRY), heavy), (R.LEVEL_NORMAL, R.REASON_DRY))

  def test_a_road_near_the_line_does_not_go_back_and_forth(self):
    # the film wanders between 0.55 and 0.75 mm: one change up, none back
    level, changes = R.LEVEL_NONE, 0
    for film in (0.55, 0.62, 0.68, 0.72, 0.66, 0.58, 0.75, 0.55, 0.69, 0.71, 0.52):
      new, _ = R.verdict(period(condition=R.WET, water_film_mm=film), level)
      changes += new != level
      level = new
    self.assertEqual((level, changes), (R.LEVEL_HEAVY_WATER, 2))   # none -> wet -> heavy water, and it stays
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.45), level), (R.LEVEL_WET, R.REASON_WET))

  def test_the_out_lines_never_soften_the_icy_rules(self):
    for previous in (R.LEVEL_NONE, R.LEVEL_HEAVY_WATER):
      self.assertEqual(R.verdict(period(condition=R.SLUSH, water_film_mm=0.9), previous), (R.LEVEL_ICY, R.REASON_SLUSH))
      self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=0.9, chance_ice=50.0), previous), (R.LEVEL_ICY, R.REASON_ICE_CHANCE))
      self.assertEqual(R.verdict(None, previous), (R.LEVEL_NONE, R.REASON_NONE))
      self.assertEqual(R.verdict(period(condition=R.UNKNOWN, water_film_mm=0.9), previous), (R.LEVEL_NONE, R.REASON_NONE))

  def test_slush_snow_and_ice_are_icy(self):
    self.assertEqual(R.verdict(period(condition=R.SLUSH)), (R.LEVEL_ICY, R.REASON_SLUSH))
    self.assertEqual(R.verdict(period(condition=R.SNOW)), (R.LEVEL_ICY, R.REASON_SNOW))
    self.assertEqual(R.verdict(period(condition=R.ICE)), (R.LEVEL_ICY, R.REASON_ICE))

  def test_a_high_chance_of_ice_is_icy_whatever_the_stated_state(self):
    self.assertEqual(R.verdict(period(condition=R.DRY, chance_ice=R.ICE_CHANCE_PCT)), (R.LEVEL_ICY, R.REASON_ICE_CHANCE))
    self.assertEqual(R.verdict(period(condition=R.WET, chance_ice=R.ICE_CHANCE_PCT - 1.0)), (R.LEVEL_WET, R.REASON_WET))

  def test_icy_outranks_heavy_water(self):
    self.assertEqual(R.verdict(period(condition=R.WET, water_film_mm=3.0, chance_ice=80.0))[0], R.LEVEL_ICY)


class TestAllowance(unittest.TestCase):
  def test_the_notice_and_stop_numbers(self):
    self.assertEqual((R.NOTICE_AT, R.ALLOWANCE - R.RESERVE, R.ALLOWANCE, R.LOOKUP_COST), (12000, 14500, 15000, 10))

  def test_left_is_the_lower_of_the_own_count_and_the_services_figure(self):
    self.assertEqual(R.left(R.Usage(used=1000)), 14000)
    self.assertEqual(R.left(R.Usage(used=1000, remaining=13500)), 13500)
    self.assertEqual(R.left(R.Usage(used=1000, remaining=15000)), 14000)      # the service's figure lags: never raises ours
    self.assertEqual(R.left(R.Usage(used=99999)), 0)
    self.assertEqual(R.used_up(R.Usage(used=1000, remaining=13500)), 1500)

  def test_the_notice_starts_at_twelve_thousand_used(self):
    self.assertFalse(R.notice(R.Usage(used=11990), 0.0))
    self.assertTrue(R.notice(R.Usage(used=12000), 0.0))
    self.assertTrue(R.notice(R.Usage(used=500, remaining=3000), 0.0))     # by the service's figure
    self.assertTrue(R.notice(R.Usage(used=0, refused=True), 0.0))

  def test_lookups_carry_on_until_the_reserve(self):
    self.assertFalse(R.paused(R.Usage(used=12000)))
    self.assertFalse(R.paused(R.Usage(used=14490)))
    self.assertTrue(R.paused(R.Usage(used=14500)))
    self.assertTrue(R.paused(R.Usage(used=0, remaining=R.RESERVE)))
    self.assertTrue(R.paused(R.Usage(used=0, refused=True)))

  def test_no_notice_once_the_clock_is_past_the_stored_renewal(self):
    u = R.Usage(used=14000, reset=5000)
    self.assertTrue(R.notice(u, 4999.0))
    self.assertFalse(R.notice(u, 5001.0))
    self.assertTrue(R.notice(R.Usage(used=14000), 9e9))       # no renewal time known: the count stands

  def test_begin_counts_a_lookup_before_it_is_sent(self):
    self.assertEqual(R.begin(R.Usage(used=40)).used, 50)

  def test_settle_uses_the_stated_cost(self):
    u = R.settle(R.begin(R.Usage(used=40, reset=5000)), True, 10, 5000, 15000, 14950, False, True)
    self.assertEqual((u.used, u.reset, u.limit, u.remaining, u.refused), (50, 5000, 15000, 14950, False))
    self.assertEqual(R.settle(R.begin(R.Usage(used=40)), True, 5, None, None, None, False, True).used, 45)

  def test_a_request_without_a_stated_cost_counts_in_full_when_it_was_sent_and_not_at_all_when_it_was_not(self):
    self.assertEqual(R.settle(R.begin(R.Usage(used=40)), True, None, None, None, None, False, False).used, 50)
    self.assertEqual(R.settle(R.begin(R.Usage(used=40)), False, None, None, None, None, False, False).used, 40)
    self.assertEqual(R.settle(R.begin(R.Usage(used=40)), True, -3, None, None, None, False, False).used, 50)

  def test_a_later_renewal_time_starts_the_count_again(self):
    u = R.settle(R.begin(R.Usage(used=14400, reset=5000, remaining=600, refused=True)), True, 10, 5000 + 30 * 86400, 15000, None, False, True,
                 server_t=5100.0)
    self.assertEqual((u.used, u.reset, u.remaining, u.refused), (10, 5000 + 30 * 86400, -1, False))

  def test_the_answer_that_starts_a_period_does_not_set_the_services_figure(self):
    # its "remaining" may still be the old period's: taken, it would stop the lookups for the whole new period
    old = R.Usage(used=14500, reset=5000, remaining=490)
    u = R.settle(R.begin(old), True, 10, 5000 + 30 * 86400, 15000, 490, False, True, server_t=5100.0)
    self.assertEqual((u.used, u.remaining, R.left(u), R.paused(u)), (10, -1, 14990, False))
    u = R.settle(R.begin(u), True, 10, 5000 + 30 * 86400, 15000, 14980, False, True, server_t=5400.0)     # the next one does
    self.assertEqual((u.used, u.remaining), (20, 14980))

  def test_a_renewal_time_is_believed_only_near_the_services_clock(self):
    start = R.Usage(used=14400, reset=5000)
    for reset, server_t in ((5000 + 400 * 86400, 5100.0),                    # far ahead: one wrong figure
                            (5000 + 30 * 86400, None),                       # no clock to check it against
                            (5000 + 30 * 86400, float("nan")),
                            (5000 + 30 * 86400, 5000.0 + 32 * 86400)):       # more than a day behind the service's clock
      u = R.settle(R.begin(start), True, 10, reset, None, None, False, True, server_t=server_t)
      self.assertEqual((u.used, u.reset), (14410, 5000), (reset, server_t))
    ahead = 5100 + R.RENEWAL_AHEAD_S
    self.assertEqual(R.settle(R.begin(start), True, 10, ahead, None, None, False, True, server_t=5100.0).reset, ahead)
    self.assertEqual(R.settle(R.begin(start), True, 10, ahead + 1, None, None, False, True, server_t=5100.0).reset, 5000)

  def test_the_same_renewal_time_does_not(self):
    u = R.settle(R.begin(R.Usage(used=14400, reset=5000)), True, 10, 5000 + R.RENEWAL_STEP_S, None, None, False, True, server_t=4000.0)
    self.assertEqual((u.used, u.reset), (14410, 5000 + R.RENEWAL_STEP_S))      # believed and stored, but a step this small is no new period
    u = R.settle(R.begin(R.Usage(used=14400, reset=5000)), True, 10, 5001 + R.RENEWAL_STEP_S, None, None, False, True, server_t=4000.0)
    self.assertEqual(u.used, 10)                                              # one second more is

  def test_the_first_renewal_time_ever_seen_keeps_the_count(self):
    u = R.settle(R.begin(R.Usage(used=600)), True, 10, 5000, None, None, False, True, server_t=4000.0)      # a count seeded by hand
    self.assertEqual((u.used, u.reset), (610, 5000))

  def test_an_earlier_or_missing_renewal_time_is_ignored(self):
    self.assertEqual(R.settle(R.begin(R.Usage(used=40, reset=5000)), True, 10, 4000, None, None, False, True, server_t=3900.0).reset, 5000)
    self.assertEqual(R.settle(R.begin(R.Usage(used=40, reset=5000)), True, 10, None, None, None, False, True, server_t=3900.0).reset, 5000)
    self.assertEqual(R.settle(R.begin(R.Usage(used=40, reset=5000)), True, 10, 0, None, None, False, True, server_t=3900.0).reset, 5000)

  def test_a_refusal_is_remembered_until_an_answer(self):
    u = R.settle(R.begin(R.Usage(used=40)), True, 0, None, None, None, True, False)
    self.assertTrue(u.refused)
    self.assertEqual(u.used, 40)
    self.assertTrue(R.settle(R.begin(u), True, None, None, None, None, False, False).refused)     # a failure says nothing
    self.assertFalse(R.settle(R.begin(u), True, 10, None, None, None, False, True).refused)

  def test_odd_limits_and_remainders_are_ignored(self):
    u = R.settle(R.begin(R.Usage()), True, 10, None, 7, 999999, False, True)
    self.assertEqual((u.limit, u.remaining), (R.ALLOWANCE, -1))

  def test_a_probe_after_a_refusal_always_and_after_the_count_only_past_the_renewal(self):
    self.assertTrue(R.probe_allowed(R.Usage(refused=True), 0.0))
    stopped = R.Usage(used=14500, reset=5000)
    self.assertFalse(R.probe_allowed(stopped, 5000.0 + R.PROBE_AFTER_S))
    self.assertTrue(R.probe_allowed(stopped, 5001.0 + R.PROBE_AFTER_S))
    self.assertFalse(R.probe_allowed(R.Usage(used=14500), 9e9))     # no renewal time known

  def test_a_probe_when_only_the_services_figure_says_stop(self):
    # that figure is as old as the last answer and nothing else can refresh it; the program's own count has room
    low = R.Usage(used=100, reset=5000, remaining=400)
    self.assertTrue(R.paused(low))
    self.assertTrue(R.probe_allowed(low, 0.0))
    self.assertFalse(R.probe_allowed(R.Usage(used=14500, reset=5000, remaining=400), 0.0))      # the own count is out too
    self.assertTrue(R.probe_allowed(R.Usage(used=14490, reset=5000, remaining=400), 0.0))

  def test_only_a_few_such_probes_in_a_period(self):
    # the figure may be true (the key used elsewhere): each of these requests is paid from the reserve
    u = R.Usage(used=3000, reset=5000, remaining=500)
    for n in range(R.FIGURE_PROBES):
      self.assertTrue(R.probe_allowed(u, 0.0), n)
      u = R.settle(R.begin(u), True, 10, 5000, 15000, 490 - 10 * n, False, True, server_t=4000.0, figure_probe=True)
    self.assertEqual((u.probes, R.paused(u)), (R.FIGURE_PROBES, True))
    self.assertFalse(R.probe_allowed(u, 0.0))
    self.assertTrue(R.probe_allowed(u, 5001.0 + R.PROBE_AFTER_S))      # past the renewal by the clock: the usual probe
    fresh = R.settle(R.begin(u), True, 10, 5000 + 30 * 86400, 15000, None, False, True, server_t=5100.0, figure_probe=True)
    self.assertEqual((fresh.probes, fresh.used), (0, 10))               # a new period starts the few again

  def test_a_probe_that_was_not_sent_is_not_one_of_the_few(self):
    u = R.Usage(used=3000, reset=5000, remaining=500)
    self.assertEqual(R.settle(R.begin(u), False, None, None, None, None, False, False, figure_probe=True).probes, 0)
    self.assertEqual(R.settle(R.begin(u), True, None, None, None, None, False, False, figure_probe=True).probes, 1)
    self.assertEqual(R.settle(R.begin(u), True, 10, None, None, None, False, True).probes, 0)      # an ordinary request


class TestBlock(unittest.TestCase):
  def block(self, **kw):
    args = {"has_key": True, "count_file_ok": True, "only_copy": True, "denied": False, "refused_this_drive": False,
            "u": R.Usage(), "wall": 0.0, "probe_spent": False, "in_flight": False, "recent_requests": 0, "position_ok": True,
            "is_due": True}
    args.update(kw)
    return R.block(**args)

  def test_nothing_in_the_way(self):
    self.assertEqual(self.block(), R.BLOCK_NONE)

  def test_each_reason(self):
    self.assertEqual(self.block(has_key=False), R.BLOCK_NO_KEY)
    self.assertEqual(self.block(only_copy=False), R.BLOCK_SECOND_COPY)
    self.assertEqual(self.block(count_file_ok=False), R.BLOCK_COUNT_FILE)
    self.assertEqual(self.block(denied=True), R.BLOCK_DENIED)
    self.assertEqual(self.block(refused_this_drive=True), R.BLOCK_REFUSED)
    self.assertEqual(self.block(in_flight=True), R.BLOCK_IN_FLIGHT)
    self.assertEqual(self.block(u=R.Usage(used=14500)), R.BLOCK_BUDGET)
    self.assertEqual(self.block(recent_requests=R.HOUR_LIMIT), R.BLOCK_HOUR_LIMIT)
    self.assertEqual(self.block(position_ok=False), R.BLOCK_NO_POSITION)
    self.assertEqual(self.block(is_due=False), R.BLOCK_NOT_DUE)

  def test_twelve_thousand_used_still_asks(self):
    self.assertEqual(self.block(u=R.Usage(used=12000)), R.BLOCK_NONE)
    self.assertEqual(self.block(u=R.Usage(used=14490)), R.BLOCK_NONE)

  def test_stopped_by_the_count_one_probe_once_the_clock_is_past_the_renewal(self):
    stopped = R.Usage(used=14500, reset=5000)
    self.assertEqual(self.block(u=stopped, wall=5000.0), R.BLOCK_BUDGET)
    self.assertEqual(self.block(u=stopped, wall=5002.0 + R.PROBE_AFTER_S), R.BLOCK_NONE)
    self.assertEqual(self.block(u=stopped, wall=5002.0 + R.PROBE_AFTER_S, probe_spent=True), R.BLOCK_BUDGET)

  def test_after_a_saved_refusal_one_probe_per_drive(self):
    self.assertEqual(self.block(u=R.Usage(refused=True)), R.BLOCK_NONE)
    self.assertEqual(self.block(u=R.Usage(refused=True), probe_spent=True), R.BLOCK_REFUSED)

  def test_a_missing_key_comes_before_everything(self):
    self.assertEqual(self.block(has_key=False, count_file_ok=False, in_flight=True, position_ok=False), R.BLOCK_NO_KEY)


class TestPure(unittest.TestCase):
  def test_the_rules_import_nothing_of_ours(self):
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rules.py")
    with open(path) as f:
      tree = ast.parse(f.read())
    names = [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
    names += [n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
    self.assertEqual(sorted(names), ["dataclasses", "math"])


if __name__ == "__main__":
  unittest.main()
