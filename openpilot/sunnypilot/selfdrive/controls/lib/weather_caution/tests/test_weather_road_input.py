"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the road weather as a source of the caution level (weather_caution/road_input.py), by itself:
#  - read(): what one frame makes of the newest roadWeatherSP. Each condition for believing a verdict is taken away in
#    turn and gives "no verdict"; so do a planner without the service and a message that cannot be read
#  - RoadInput: up at once (only from an answer young enough), down after two different answers, frozen without a
#    verdict and normal when the hold is used up; a message that cannot be trusted never starts or raises a level
# Pure: no params, no clock, no sockets. unittest.TestCase, setUp only.
import ast
import math
import os
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import custom
from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import levels as L
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.levels import Level
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import FakeSM, road_fields

SECOND = 1_000_000_000
T = 1000 * SECOND
FRAME = SECOND // 20


def sm_with(fields=None, behind: float = 0.0, valid: bool = True, received: int = 1) -> FakeSM:
  """A planner's messages at model time T with this roadWeatherSP, stamped `behind` seconds before T."""
  sm = FakeSM()
  sm.logMonoTime['modelV2'] = T
  if fields is not None:
    sm[RI.SERVICE] = fields
    sm.recv_frame[RI.SERVICE] = received
    sm.valid[RI.SERVICE] = valid
    sm.logMonoTime[RI.SERVICE] = T - int(round(behind * 1e9))
  return sm


def verdict(level: int, answers: int, age: float = 5.0, restored: bool = False) -> RI.Reading:
  return RI.Reading(live=True, level=level, age_s=age, answers=answers, restored=restored)


def quiet(answers: int | None = None) -> RI.Reading:
  """A live message with no verdict in it."""
  return RI.Reading(live=True, answers=answers)


class TestNumbers(unittest.TestCase):
  def test_the_numbers(self):
    self.assertEqual((RI.MESSAGE_FRESH_S, RI.MESSAGE_AHEAD_S), (5.0, 1.0))
    self.assertEqual((RI.RAISE_MAX_AGE_S, RI.EASE_ANSWERS, RI.HOLD_S), (600.0, 2, 600.0))
    self.assertEqual(RI.SERVICE, "roadWeatherSP")

  def test_the_longest_a_level_outlives_its_last_answer(self):
    # the program stops calling an answer usable after 20 minutes or 10 km; then the hold: 30 minutes at the most
    self.assertEqual((R.USABLE_S, R.USABLE_M), (1200.0, 10000.0))
    self.assertEqual(R.USABLE_S + RI.HOLD_S, 1800.0)
    self.assertLess(RI.RAISE_MAX_AGE_S, R.USABLE_S)   # an answer can keep a level for longer than it can start one

  def test_the_programs_levels_as_caution_levels(self):
    self.assertEqual(RI.LEVELS, {R.LEVEL_NORMAL: Level.NORMAL, R.LEVEL_WET: Level.WET, R.LEVEL_HEAVY_WATER: Level.HEAVY_WATER,
                                 R.LEVEL_ICY: Level.ICY})
    self.assertNotIn(R.LEVEL_NONE, RI.LEVELS)
    self.assertNotIn(Level.SLIP, RI.LEVELS.values())

  def test_the_translation_follows_both_lists_in_the_schema(self):
    theirs = dict(custom.RoadWeatherSP.ShadowLevel.schema.enumerants)
    ours = dict(custom.LongitudinalPlanSP.WeatherCaution.Level.schema.enumerants)
    self.assertEqual(theirs, {"none": R.LEVEL_NONE, "normal": R.LEVEL_NORMAL, "wet": R.LEVEL_WET, "heavyWater": R.LEVEL_HEAVY_WATER,
                              "icy": R.LEVEL_ICY})
    for name in ("normal", "wet", "heavyWater", "icy"):
      self.assertEqual(RI.LEVELS[theirs[name]], ours[name], name)
    # the two lists number heavy water and icy the other way round: the table is what keeps them apart
    self.assertEqual((theirs["heavyWater"], theirs["icy"]), (3, 4))
    self.assertEqual((ours["heavyWater"], ours["icy"]), (4, 2))

  def test_the_rules_version_is_the_lookup_programs(self):
    self.assertEqual(R.RULES_VERSION, 2)

  def test_the_module_is_pure(self):
    src = open(os.path.abspath(RI.__file__)).read()
    imports = [ast.unparse(n) for n in ast.walk(ast.parse(src)) if isinstance(n, (ast.Import, ast.ImportFrom))]
    self.assertEqual(imports, ["import dataclasses", "import math", "from openpilot.sunnypilot.road_weather import rules",
                               "from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.levels import Level, stricter, strictest"])
    for word in ("Params", "time.", "open(", "cloudlog"):
      self.assertNotIn(word, src)


class TestRead(unittest.TestCase):
  def test_a_good_message_is_believed(self):
    r = RI.read(sm_with(road_fields(R.LEVEL_ICY, age=42.0, answers=7)), T)
    self.assertEqual(r, RI.Reading(live=True, level=Level.ICY, age_s=42.0, answers=7, restored=False))

  def test_each_level_the_program_knows(self):
    for theirs, ours in ((R.LEVEL_NORMAL, Level.NORMAL), (R.LEVEL_WET, Level.WET), (R.LEVEL_HEAVY_WATER, Level.HEAVY_WATER),
                         (R.LEVEL_ICY, Level.ICY)):
      self.assertEqual(RI.read(sm_with(road_fields(theirs)), T).level, ours)

  def test_a_real_message_through_bytes(self):
    msg = custom.RoadWeatherSP.new_message(usable=True, shadowLevel="heavyWater", rulesVersion=R.RULES_VERSION, ageS=12.5,
                                           answers=3, answerRestored=True)
    with custom.RoadWeatherSP.from_bytes(msg.to_bytes()) as reader:
      r = RI.read(sm_with(reader), T)
      self.assertEqual(r, RI.Reading(live=True, level=Level.HEAVY_WATER, age_s=12.5, answers=3, restored=True))

  def test_a_message_never_filled_in_is_no_verdict(self):
    # all defaults: not usable, version 0, level "none"
    with custom.RoadWeatherSP.from_bytes(custom.RoadWeatherSP.new_message().to_bytes()) as reader:
      r = RI.read(sm_with(reader), T)
      self.assertEqual((r.live, r.level, r.answers), (True, None, 0))

  def test_never_received(self):
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), received=0), T), RI.NOTHING)

  def test_older_than_five_seconds(self):
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), behind=5.0), T).level, Level.ICY)
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), behind=5.1), T), RI.NOTHING)
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), behind=3600.0), T), RI.NOTHING)

  def test_stamped_ahead_of_the_model_frame(self):
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), behind=-0.04), T).level, Level.ICY)   # sent between two frames
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), behind=-1.0), T).level, Level.ICY)
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY), behind=-1.1), T), RI.NOTHING)       # the clock went back

  def test_not_marked_valid(self):
    r = RI.read(sm_with(road_fields(R.LEVEL_ICY, answers=4), valid=False), T)
    self.assertEqual((r.live, r.level, r.answers), (True, None, 4))

  def test_not_usable(self):
    r = RI.read(sm_with(road_fields(R.LEVEL_ICY, usable=False, answers=4)), T)
    self.assertEqual((r.live, r.level, r.answers), (True, None, 4))

  def test_another_rules_version(self):
    for version in (0, 1, R.RULES_VERSION + 1, 255):
      r = RI.read(sm_with(road_fields(R.LEVEL_ICY, version=version)), T)
      self.assertEqual((r.live, r.level), (True, None), version)

  def test_the_level_none(self):
    r = RI.read(sm_with(road_fields(R.LEVEL_NONE)), T)
    self.assertEqual((r.live, r.level), (True, None))

  def test_a_level_number_this_build_does_not_know(self):
    for raw in (5, 6, 99, -1, 65535):
      r = RI.read(sm_with(road_fields(raw)), T)
      self.assertEqual((r.live, r.level), (True, None), raw)

  def test_a_planner_without_the_service(self):
    sm = FakeSM()
    sm.logMonoTime['modelV2'] = T
    self.assertEqual(RI.read(sm, T), RI.NOTHING)
    for sm in (None, {}, object(), NS(recv_frame={}), NS(recv_frame={RI.SERVICE: 1}, logMonoTime={})):
      self.assertEqual(RI.read(sm, T), RI.NOTHING)

  def test_a_message_whose_fields_cannot_be_read(self):
    self.assertEqual(RI.read(sm_with(object()), T), RI.NOTHING)
    self.assertEqual(RI.read(sm_with(NS(answers="x", answerRestored=False)), T), RI.NOTHING)
    # the count is there and the verdict is not: live, with no verdict
    r = RI.read(sm_with(NS(answers=3, answerRestored=False)), T)
    self.assertEqual(r, RI.Reading(live=True, answers=3))
    r = RI.read(sm_with(NS(answers=3, answerRestored=False, usable=True, rulesVersion=R.RULES_VERSION, shadowLevel=None, ageS=1.0)), T)
    self.assertEqual(r, RI.Reading(live=True, answers=3))
    no_valid = sm_with(road_fields(R.LEVEL_ICY, answers=3))
    no_valid.valid = {}
    self.assertEqual(RI.read(no_valid, T), RI.Reading(live=True, answers=3))

  def test_an_age_that_is_no_age_cannot_start_a_level(self):
    for age in (math.nan, math.inf, -1.0, -math.inf):
      r = RI.read(sm_with(road_fields(R.LEVEL_ICY, age=age)), T)
      self.assertEqual((r.level, r.age_s), (Level.ICY, math.inf), age)
      self.assertEqual(RI.RoadInput().step(r, T), Level.NORMAL)

  def test_a_time_that_is_no_time(self):
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY)), None), RI.NOTHING)
    self.assertEqual(RI.read(sm_with(road_fields(R.LEVEL_ICY)), "now"), RI.NOTHING)


class Bench:
  """One RoadInput stepped frame by frame; t moves on by one model frame per step."""

  def __init__(self):
    self.inp = RI.RoadInput()
    self.t = T

  def step(self, reading: RI.Reading) -> int:
    level = self.inp.step(reading, self.t)
    self.t += FRAME
    return level

  def run(self, reading: RI.Reading, seconds: float) -> int:
    level = self.inp.level
    for _ in range(int(round(seconds * 20))):
      level = self.step(reading)
    return level


class TestUp(unittest.TestCase):
  def setUp(self):
    self.b = Bench()

  def test_a_new_object_is_normal_and_off(self):
    self.assertEqual((self.b.inp.level, self.b.inp.state, self.b.inp.hold_left), (Level.NORMAL, RI.OFF, 0.0))

  def test_up_at_once(self):
    self.assertEqual(self.b.step(verdict(Level.WET, 1)), Level.WET)
    self.assertEqual(self.b.inp.state, RI.FRESH)
    self.assertEqual(self.b.step(verdict(Level.HEAVY_WATER, 2)), Level.HEAVY_WATER)
    self.assertEqual(self.b.step(verdict(Level.ICY, 3)), Level.ICY)

  def test_up_by_any_number_of_steps(self):
    self.assertEqual(self.b.step(verdict(Level.ICY, 1)), Level.ICY)
    other = Bench()
    other.step(verdict(Level.WET, 1))
    self.assertEqual(other.step(verdict(Level.ICY, 1)), Level.ICY)   # the same answer, its next period

  def test_normal_verdicts_keep_it_normal(self):
    self.assertEqual(self.b.run(verdict(Level.NORMAL, 1), 60.0), Level.NORMAL)
    self.assertEqual(self.b.inp.state, RI.FRESH)

  def test_the_same_verdict_stays(self):
    self.b.step(verdict(Level.HEAVY_WATER, 1))
    for answers in (1, 2, 3, 4):
      self.assertEqual(self.b.run(verdict(Level.HEAVY_WATER, answers), 30.0), Level.HEAVY_WATER)

  def test_up_only_from_an_answer_at_most_ten_minutes_old(self):
    self.assertEqual(self.b.step(verdict(Level.ICY, 1, age=600.1)), Level.NORMAL)
    self.assertEqual(self.b.step(verdict(Level.ICY, 1, age=1199.0)), Level.NORMAL)
    self.assertEqual(self.b.step(verdict(Level.ICY, 1, age=math.inf)), Level.NORMAL)
    self.assertEqual(self.b.step(verdict(Level.ICY, 1, age=-1.0)), Level.NORMAL)
    self.assertEqual(self.b.step(verdict(Level.ICY, 1, age=600.0)), Level.ICY)

  def test_an_old_answer_cannot_raise_a_level_in_force_either(self):
    self.b.step(verdict(Level.WET, 1))
    self.assertEqual(self.b.run(verdict(Level.ICY, 1, age=700.0), 30.0), Level.WET)
    self.assertEqual(self.b.step(verdict(Level.ICY, 2, age=3.0)), Level.ICY)

  def test_an_old_answer_keeps_a_level_it_cannot_start(self):
    self.b.step(verdict(Level.ICY, 1, age=590.0))
    self.assertEqual(self.b.run(verdict(Level.ICY, 1, age=1100.0), 30.0), Level.ICY)


class TestDown(unittest.TestCase):
  def setUp(self):
    self.b = Bench()
    self.b.step(verdict(Level.ICY, 1))

  def test_one_milder_answer_repeated_for_ten_minutes_does_not_ease(self):
    self.assertEqual(self.b.run(verdict(Level.NORMAL, 2), 600.0), Level.ICY)

  def test_a_period_change_inside_one_answer_does_not_ease(self):
    self.assertEqual(self.b.run(verdict(Level.WET, 1), 60.0), Level.ICY)      # the answer that said icy now says wet
    self.assertEqual(self.b.run(verdict(Level.NORMAL, 1), 60.0), Level.ICY)   # and then normal
    self.assertEqual(self.b.run(verdict(Level.WET, 1), 60.0), Level.ICY)

  def test_two_different_answers_do(self):
    self.assertEqual(self.b.run(verdict(Level.NORMAL, 2), 120.0), Level.ICY)
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 3)), Level.NORMAL)

  def test_the_answer_that_set_the_level_counts_when_it_turns_milder(self):
    self.assertEqual(self.b.run(verdict(Level.WET, 1), 120.0), Level.ICY)
    self.assertEqual(self.b.step(verdict(Level.WET, 2)), Level.WET)

  def test_it_lands_on_the_stricter_of_the_two(self):
    self.b.run(verdict(Level.NORMAL, 2), 10.0)
    self.assertEqual(self.b.step(verdict(Level.HEAVY_WATER, 3)), Level.HEAVY_WATER)
    other = Bench()
    other.step(verdict(Level.ICY, 1))
    other.run(verdict(Level.WET, 2), 10.0)
    self.assertEqual(other.step(verdict(Level.NORMAL, 3)), Level.WET)

  def test_the_strictest_thing_either_answer_said_counts(self):
    self.b.run(verdict(Level.HEAVY_WATER, 2), 10.0)
    self.b.run(verdict(Level.NORMAL, 2), 10.0)      # the same answer, a later period
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 3)), Level.HEAVY_WATER)

  def test_step_by_step_down_takes_an_answer_per_step(self):
    self.b.run(verdict(Level.WET, 2), 10.0)
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 3)), Level.WET)        # the stricter of wet and normal
    self.assertEqual(self.b.run(verdict(Level.NORMAL, 3), 300.0), Level.WET)  # the same answer again: one answer
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 4)), Level.NORMAL)

  def test_a_stricter_or_equal_answer_in_between_starts_the_count_again(self):
    self.b.run(verdict(Level.WET, 2), 10.0)
    self.assertEqual(self.b.run(verdict(Level.ICY, 3), 10.0), Level.ICY)      # equal: the count starts again
    self.assertEqual(self.b.run(verdict(Level.WET, 4), 10.0), Level.ICY)
    self.assertEqual(self.b.step(verdict(Level.WET, 5)), Level.WET)
    other = Bench()
    other.step(verdict(Level.HEAVY_WATER, 1))
    other.run(verdict(Level.WET, 2), 10.0)
    self.assertEqual(other.run(verdict(Level.ICY, 3), 10.0), Level.ICY)       # stricter: up, and the count starts again
    self.assertEqual(other.run(verdict(Level.WET, 4), 10.0), Level.ICY)
    self.assertEqual(other.step(verdict(Level.WET, 5)), Level.WET)

  def test_a_stricter_answer_too_old_to_raise_still_starts_the_count_again(self):
    b = Bench()
    b.step(verdict(Level.WET, 1))
    b.run(verdict(Level.NORMAL, 2), 10.0)
    self.assertEqual(b.run(verdict(Level.ICY, 2, age=700.0), 1.0), Level.WET)
    self.assertEqual(b.run(verdict(Level.NORMAL, 3), 10.0), Level.WET)        # one milder answer since
    self.assertEqual(b.step(verdict(Level.NORMAL, 4)), Level.NORMAL)

  def test_the_count_going_back_is_another_answer(self):
    # the program restarted and asked again: its count starts from 0
    self.b.run(verdict(Level.NORMAL, 7), 10.0)
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 1)), Level.NORMAL)

  def test_the_old_answer_taken_up_after_a_restart_is_not_another_answer(self):
    self.b.run(verdict(Level.NORMAL, 7), 10.0)
    self.assertEqual(self.b.run(verdict(Level.NORMAL, 0, restored=True), 60.0), Level.ICY)
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 1)), Level.NORMAL)     # the first one asked for after it is

  def test_a_count_seen_only_in_a_message_without_a_verdict_still_tells_answers_apart(self):
    self.b.run(verdict(Level.NORMAL, 1), 10.0)
    self.b.run(quiet(0), 10.0)                      # the program restarted with nothing to take up
    self.assertEqual(self.b.step(verdict(Level.NORMAL, 1)), Level.NORMAL)   # count 1 again, and another answer

  def test_the_count_carries_through_a_gap_without_a_verdict(self):
    self.b.run(verdict(Level.WET, 2), 10.0)
    self.assertEqual(self.b.run(quiet(2), 60.0), Level.ICY)
    self.assertEqual(self.b.step(verdict(Level.WET, 3)), Level.WET)

  def test_easing_is_never_upwards(self):
    b = Bench()
    b.step(verdict(Level.WET, 1))
    for answers in range(2, 30):
      self.assertEqual(b.step(verdict(Level.NORMAL if answers % 2 else Level.WET, answers)), Level.WET)


class TestFrozen(unittest.TestCase):
  def setUp(self):
    self.b = Bench()
    self.b.step(verdict(Level.HEAVY_WATER, 1))

  def test_no_verdict_from_normal_stays_normal_for_ever(self):
    b = Bench()
    self.assertEqual(b.run(RI.NOTHING, 1800.0), Level.NORMAL)
    self.assertEqual((b.inp.state, b.inp.hold_left), (RI.NO_MESSAGE, 0.0))
    self.assertEqual(b.run(quiet(0), 1800.0), Level.NORMAL)
    self.assertEqual((b.inp.state, b.inp.hold_left), (RI.NO_VERDICT, 0.0))

  def test_held_for_ten_minutes_then_normal(self):
    t0 = self.b.t
    seen = []
    while self.b.inp.level != Level.NORMAL:
      self.b.step(RI.NOTHING)
      seen.append((self.b.inp.level, self.b.inp.state))
      self.assertLess(len(seen), 13000)
    self.assertEqual(self.b.t - FRAME - t0, 600 * SECOND)       # normal on the frame 600 s after the first one without
    self.assertEqual(set(seen[:-1]), {(Level.HEAVY_WATER, RI.FROZEN)})
    self.assertEqual(seen[-1], (Level.NORMAL, RI.NO_MESSAGE))
    self.assertEqual(self.b.inp.hold_left, 0.0)
    self.assertEqual(self.b.run(RI.NOTHING, 60.0), Level.NORMAL)

  def test_the_hold_counts_down(self):
    self.b.step(quiet(1))
    self.assertEqual((self.b.inp.state, self.b.inp.hold_left), (RI.FROZEN, 600.0))
    self.b.run(quiet(1), 100.0)
    self.assertAlmostEqual(self.b.inp.hold_left, 500.0, places=6)

  def test_a_live_message_without_a_verdict_freezes_like_none_at_all(self):
    self.assertEqual(self.b.run(quiet(1), 300.0), Level.HEAVY_WATER)
    self.assertEqual(self.b.run(RI.NOTHING, 299.0), Level.HEAVY_WATER)
    self.assertEqual(self.b.run(quiet(1), 2.0), Level.NORMAL)
    self.assertEqual(self.b.inp.state, RI.NO_VERDICT)

  def test_a_verdict_back_at_599_s_carries_on(self):
    self.b.run(RI.NOTHING, 599.0)
    self.assertEqual(self.b.step(verdict(Level.HEAVY_WATER, 1)), Level.HEAVY_WATER)
    self.assertEqual((self.b.inp.state, self.b.inp.hold_left), (RI.FRESH, 0.0))
    # and a new gap gets the whole hold again
    self.assertEqual(self.b.run(RI.NOTHING, 599.0), Level.HEAVY_WATER)
    self.assertEqual(self.b.run(RI.NOTHING, 2.0), Level.NORMAL)

  def test_frozen_means_no_way_up_without_a_verdict(self):
    for reading in (RI.NOTHING, quiet(1), quiet(99), RI.Reading(live=True, level=None, age_s=1.0, answers=5)):
      b = Bench()
      b.step(verdict(Level.WET, 1))
      self.assertEqual(b.run(reading, 599.0), Level.WET)

  def test_a_clock_that_went_back_ends_the_hold(self):
    self.b.run(RI.NOTHING, 10.0)
    self.b.t -= 60 * SECOND
    self.assertEqual(self.b.step(RI.NOTHING), Level.NORMAL)
    self.assertEqual(self.b.run(RI.NOTHING, 5.0), Level.NORMAL)

  def test_a_clock_that_jumped_ahead_ends_the_hold(self):
    self.b.step(RI.NOTHING)
    self.b.t += 601 * SECOND
    self.assertEqual(self.b.step(RI.NOTHING), Level.NORMAL)

  def test_after_the_hold_a_fresh_answer_starts_the_level_again(self):
    self.b.run(RI.NOTHING, 601.0)
    self.assertEqual(self.b.step(verdict(Level.ICY, 2)), Level.ICY)

  def test_after_the_hold_an_old_answer_does_not(self):
    self.b.run(RI.NOTHING, 601.0)
    self.assertEqual(self.b.run(verdict(Level.HEAVY_WATER, 1, age=900.0), 30.0), Level.NORMAL)


class TestFailClosed(unittest.TestCase):
  """A message that cannot be trusted can end a level, after the hold, but never start one or make one stricter."""

  def test_nothing_but_a_young_verdict_ever_raises_the_level(self):
    readings = [RI.NOTHING, quiet(None), quiet(3), verdict(Level.NORMAL, 1), verdict(Level.WET, 2), verdict(Level.HEAVY_WATER, 3),
                verdict(Level.ICY, 4), verdict(Level.ICY, 5, age=601.0), verdict(Level.HEAVY_WATER, 6, age=math.inf),
                verdict(Level.WET, 0, restored=True), RI.Reading(live=False, level=None, answers=9)]
    b = Bench()
    seed = 12345
    for _ in range(4000):
      seed = (seed * 1103515245 + 12345) % (1 << 31)
      r = readings[seed % len(readings)]
      before = b.inp.level
      after = b.step(r)
      if L.stricter(after, before):
        self.assertIsNotNone(r.level)
        self.assertEqual(after, r.level)
        self.assertLessEqual(r.age_s, RI.RAISE_MAX_AGE_S)
      self.assertIn(after, (Level.NORMAL, Level.WET, Level.HEAVY_WATER, Level.ICY))

  def test_reset_forgets_everything(self):
    b = Bench()
    b.step(verdict(Level.ICY, 1))
    b.run(verdict(Level.WET, 2), 5.0)
    b.run(RI.NOTHING, 5.0)
    b.inp.reset()
    self.assertEqual((b.inp.level, b.inp.state, b.inp.hold_left), (Level.NORMAL, RI.OFF, 0.0))
    self.assertEqual(b.step(RI.NOTHING), Level.NORMAL)
    # the count of milder answers started again too: one more wet answer is the first, not the second
    b.step(verdict(Level.ICY, 3))
    self.assertEqual(b.run(verdict(Level.WET, 3), 5.0), Level.ICY)


if __name__ == "__main__":
  unittest.main()
