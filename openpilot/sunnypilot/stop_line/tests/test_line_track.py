"""HL-FEAT(line-model): bands followed along the road, the model asked now and then, and where the car would stop."""
import unittest
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.stop_line import finder as F
from openpilot.sunnypilot.stop_line import line_model as M
from openpilot.sunnypilot.stop_line import line_track as T
from openpilot.sunnypilot.stop_line.tests import scenes as S


class Drive:
  """a car rolling toward bands at fixed road positions; `says` gives the model's score for a road position"""
  def __init__(self, lines, says, v=8.0, slant=0.0, far=40.0):
    self.lines, self.says, self.v, self.slant, self.far = lines, says, v, slant, far
    self.t, self.s, self.k = T.LineTracker(), 0.0, 0
    self.looks = []

  def frame(self, v=None, see=True, looking=True):
    v = self.v if v is None else v
    self.k += 1
    self.s += v * 0.05
    self.t.advance(self.k * 0.05, v, looking)
    if see:
      ahead = sorted(at for at in self.lines if 6.3 <= at - self.s <= self.far)
      tracks = self.t.read([(at - self.s + v * T.PICTURE_AGE_S, 5.0, self.slant) for at in ahead])   # the picture is a little old
      i = self.t.to_look(tracks)
      if i is not None:
        self.looks.append((ahead[i], round(ahead[i] - self.s, 2)))
        self.t.looked(tracks[i], self.says(ahead[i]))
    return self.t.result()

  def until(self, s, **kw):
    r = self.t.result()
    while self.s < s:
      r = self.frame(**kw)
    return r




YES, NO = M.CUT + 2.0, -3.0


class TestTheLine(unittest.TestCase):
  def test_a_line_the_model_accepts_is_the_line_and_the_distance_counts_down(self):
    d = Drive([30.0], lambda at: YES)
    r = d.until(12.0)
    self.assertEqual(r["lineState"], T.LINE)
    self.assertAlmostEqual(r["lineDistance"], 30.0 - d.s, delta=0.05)
    self.assertAlmostEqual(r["wouldStopIn"], 30.0 - d.s - T.BUMPER_M - T.GAP_M, delta=0.05)
    self.assertAlmostEqual(r["lineScore"], YES)

  def test_one_the_model_rejects_is_not(self):
    self.assertEqual(Drive([30.0], lambda at: NO).until(20.0), T.NOTHING)

  def test_a_score_between_the_two_limits_or_no_look_yet_is_unsure(self):
    self.assertEqual(Drive([30.0], lambda at: 1.0).until(15.0)["lineState"], T.UNSURE)
    d = Drive([60.0], lambda at: YES, far=45.0)
    r = d.until(20.0)                                # held from 45 m on, no look before 28 m
    self.assertEqual((r["lineState"], d.looks), (T.UNSURE, []))

  def test_the_mean_of_the_looks_decides(self):
    says = iter([-4.0] + [YES] * 50)
    d = Drive([30.0], lambda at: next(says))
    states = []
    while d.s < 22.0:
      states.append(d.frame()["lineState"])
    self.assertIn(T.NONE, states)
    self.assertEqual(states[-1], T.LINE)

  def test_one_bad_look_at_the_end_does_not_undo_the_good_ones(self):
    d = Drive([30.0], lambda at: YES if len(d.looks) < 7 else -1.0)
    d.until(18.0)
    self.assertGreaterEqual(len(d.looks), 7)
    self.assertEqual(d.t.result()["lineState"], T.LINE)

  def test_a_held_line_survives_a_wiper(self):
    d = Drive([30.0], lambda at: YES)
    d.until(12.0)
    d.lines = []
    self.assertEqual(d.until(17.0)["lineState"], T.LINE)
    d.lines = [30.0]
    self.assertEqual(d.frame()["lineState"], T.LINE)          # the first reading after it: held all along

  def test_a_speed_below_zero_does_not_run_the_road_backwards(self):
    d = Drive([30.0], lambda at: YES)
    d.until(12.0)
    before = d.t.s
    d.t.advance(d.k * 0.05 + 0.05, -3.0)
    self.assertEqual(d.t.s, before)

  def test_the_nearest_accepted_one_wins_and_a_kerb_before_it_does_not(self):
    d = Drive([24.0, 28.0, 31.5], lambda at: NO if at == 24.0 else YES)
    r = d.until(14.0)
    self.assertAlmostEqual(r["lineDistance"], 28.0 - d.s, delta=0.05)

  def test_a_nearer_line_that_shows_up_later_replaces_it_and_a_farther_one_never_does(self):
    d = Drive([30.0], lambda at: YES)
    d.until(12.0)
    d.lines = [30.0, 34.0]
    self.assertAlmostEqual(d.until(15.0)["lineDistance"], 30.0 - d.s, delta=0.05)
    d.lines = [26.0, 30.0, 34.0]
    self.assertAlmostEqual(d.until(18.5)["lineDistance"], 26.0 - d.s, delta=0.05)

  def test_a_slanted_line_is_met_by_one_corner_first_whichever_way_it_leans(self):
    for slant in (-0.45, 0.45):
      d = Drive([30.0], lambda at: YES, slant=slant)
      r = d.until(12.0)
      self.assertAlmostEqual(r["lineSlant"], slant)
      self.assertAlmostEqual(r["wouldStopIn"], 30.0 - d.s - 0.45 * T.HALF_CAR_M - T.BUMPER_M - T.GAP_M, delta=0.05)


class TestNearAndAfterTheLine(unittest.TestCase):
  def test_once_too_near_to_see_it_is_carried_on_to_the_stop_and_stays_while_standing(self):
    d = Drive([30.0], lambda at: YES)
    d.until(23.8)
    r = d.until(27.5, v=2.0, see=False)              # 6.3 m to go and on: nothing is read any more
    self.assertEqual(r["lineState"], T.LINE)
    self.assertAlmostEqual(r["lineDistance"], 30.0 - d.s, delta=0.05)
    for _ in range(200):
      r = d.frame(v=0.0, see=False)
    self.assertAlmostEqual(r["wouldStopIn"], 30.0 - d.s - 2.3, delta=0.05)

  def test_rolling_past_the_stop_point_gives_a_negative_distance(self):
    d = Drive([30.0], lambda at: YES)
    r = d.until(28.0)
    self.assertEqual(r["lineState"], T.LINE)
    self.assertAlmostEqual(r["wouldStopIn"], 30.0 - d.s - 2.3, delta=0.05)
    self.assertLess(r["wouldStopIn"], 0.0)

  def test_after_the_line_the_junction_is_not_taken_for_the_next_one(self):
    d = Drive([30.0, 45.0, 70.0], lambda at: YES)
    d.until(28.4)
    r = d.frame()
    self.assertEqual(r["lineState"], T.DONE)
    self.assertAlmostEqual(r["lineDistance"], 30.0 - d.s, delta=0.05)          # still the line that was passed ...
    self.assertAlmostEqual(d.until(33.0)["wouldStopIn"], 30.0 - d.s - 2.3, delta=0.05)   # ... however far the front went over it
    self.assertEqual(d.until(28.5 + T.DONE_M - 1.0)["lineState"], T.DONE)
    r = d.until(28.5 + T.DONE_M + 4.0)
    self.assertEqual(r["lineState"], T.LINE)
    self.assertAlmostEqual(r["lineDistance"], 70.0 - d.s, delta=0.05)

  def test_a_rejected_band_that_is_passed_starts_no_such_pause(self):
    d = Drive([20.0, 34.0], lambda at: NO if at == 20.0 else YES)
    d.until(22.0)
    self.assertEqual(d.frame()["lineState"], T.LINE)


  def test_a_minute_at_a_red_light_loses_nothing_though_the_reason_to_look_ends(self):
    d = Drive([30.0, 45.0], lambda at: YES)
    d.until(27.5, looking=True)
    for _ in range(1200):
      r = d.frame(v=0.0, see=False, looking=False)
    self.assertEqual(r["lineState"], T.LINE)
    self.assertAlmostEqual(r["lineDistance"], 30.0 - d.s, delta=0.05)
    d.until(28.6, v=2.0, see=False, looking=False)          # green: over the line without looking
    self.assertEqual(d.t.result()["lineState"], T.DONE)
    self.assertEqual(d.until(33.0)["lineState"], T.DONE)    # and the far side of the junction is still not the next line

  def test_what_was_read_is_forgotten_after_driving_on_without_looking(self):
    d = Drive([30.0], lambda at: YES)
    d.until(8.0)
    self.assertEqual(d.until(8.0 + T.FORGET_M - 1.0, see=False, looking=False)["lineState"], T.LINE)
    d.until(8.0 + T.FORGET_M + 1.0, see=False, looking=False)
    self.assertEqual((d.t.tracks, d.t.result()), ([], T.NOTHING))


class TestTheNumbers(unittest.TestCase):
  def test_pinned(self):
    self.assertEqual((T.HOLD_N, T.HOLD_OF, T.SAME_M, T.SAME_REL, T.LOOK_EVERY_M, T.LOOK_MAX_M, T.UNSURE_MIN), (6, 10, 0.5, 0.04, 1.5, 28.0, 0.0))
    self.assertEqual((T.PICTURE_AGE_S, T.ONE_LINE_M, T.OUT_OF_SIGHT_M, T.FORGET_M, T.DONE_M, T.GONE_M, T.DT_MAX), (0.057, 0.8, 0.5, 15.0, 25.0, -3.0, 0.5))
    self.assertEqual((T.BUMPER_M, T.HALF_CAR_M, T.GAP_M), (2.0, 0.93, 0.3))

  def test_a_line_leaned_30_cm_a_metre_10_m_ahead_leaves_7_42_m(self):
    d = Drive([30.0], lambda at: YES, slant=0.3)
    r = d.until(20.0)
    self.assertAlmostEqual(r["wouldStopIn"], 30.0 - d.s - 2.0 - 0.3 - 0.279, delta=0.03)


class TestTheLooks(unittest.TestCase):
  def test_the_first_when_held_then_every_metre_and_a_half_nearer_and_none_beyond_28_m(self):
    d = Drive([50.0], lambda at: YES, v=10.0, far=45.0)
    d.until(44.0)
    dist = [x for _, x in d.looks]
    self.assertLessEqual(dist[0], T.LOOK_MAX_M)
    self.assertGreaterEqual(dist[0], T.LOOK_MAX_M - 0.6)
    self.assertTrue(all(a - b >= T.LOOK_EVERY_M - 1e-6 for a, b in pairwise(dist)))
    self.assertLessEqual(len(dist), 15)

  def test_one_look_a_frame_the_nearest_due_first(self):
    d = Drive([24.0, 27.0], lambda at: YES)
    while len(d.looks) < 2:
      n = len(d.looks)
      d.frame()
      self.assertLessEqual(len(d.looks), n + 1)
    self.assertEqual([at for at, _ in d.looks], [24.0, 27.0])

  def test_a_band_read_in_fewer_than_six_of_ten_frames_is_never_looked_at(self):
    d = Drive([30.0], lambda at: YES, v=2.0)
    for k in range(200):
      d.lines = [30.0] if k % 2 == 0 else []
      d.frame()
    self.assertEqual((d.looks, d.t.result()["lineState"]), ([], T.NONE))


class TestReadings(unittest.TestCase):
  def test_noise_in_the_distance_stays_one_line(self):
    rng = np.random.default_rng(1)
    t, s = T.LineTracker(), 0.0
    for k in range(60):
      s += 0.4
      t.advance(k * 0.05, 8.0)
      if 36.0 - s > 6.3:
        t.read([(36.0 - s + float(rng.normal(0, 0.012 * (36.0 - s))), 5.0, 0.0)])
    self.assertEqual(sum(x.held for x in t.tracks), 1)

  def test_one_reading_that_is_off_moves_the_line_little(self):
    d = Drive([30.0], lambda at: YES)
    d.until(14.0)
    d.lines = [30.45]
    r = d.frame()
    self.assertAlmostEqual(r["lineDistance"], 30.0 - d.s, delta=0.05)

  def test_a_band_a_metre_and_a_half_on_is_another_one(self):
    d = Drive([20.0, 21.5], lambda at: YES)
    d.until(8.0)
    self.assertEqual(len(d.t.tracks), 2)

  def test_far_away_a_reading_may_be_off_by_more(self):
    d = Drive([40.0], lambda at: YES)
    d.until(8.0)                                     # 32 m to go: 4 % is 1.3 m
    d.lines = [41.0]
    d.frame()
    self.assertEqual(len(d.t.tracks), 1)

  def test_two_lines_three_metres_apart_stay_two(self):
    d = Drive([30.0, 33.0], lambda at: YES)
    d.until(18.0)
    self.assertEqual(len(d.t.tracks), 2)

  def test_the_age_of_the_picture_is_taken_out(self):
    t = T.LineTracker()
    for k in range(8):
      t.advance(k * 0.05, 10.0)
      t.read([(20.0 - k * 0.5 + 10.0 * T.PICTURE_AGE_S, 5.0, 0.0)])
    self.assertAlmostEqual(t.tracks[0].at, 20.0, delta=1e-6)

  def test_one_line_read_in_two_places_ends_as_the_one_read_last(self):
    for first, second in ((30.0, 30.7), (30.7, 30.0)):
      d = Drive([first], lambda at: YES)
      d.until(18.0)                                  # near enough that 0.7 m apart is not taken for the same place
      d.lines = [second]
      r = d.until(22.0)
      self.assertEqual(sum(t.held for t in d.t.tracks), 1)
      self.assertAlmostEqual(r["lineDistance"], second - d.s, delta=0.12)
      self.assertEqual(r["lineLooks"], sum(at == second for at, _ in d.looks))   # the looks at the other place do not count

  def test_a_strip_that_was_rejected_does_not_drag_down_the_line_just_beyond_it(self):
    d = Drive([30.0], lambda at: -4.0 if at == 30.0 else 5.0)
    d.until(14.0)
    d.lines = [30.7]
    r = d.until(20.0)
    self.assertEqual(r["lineState"], T.LINE)
    self.assertAlmostEqual(r["lineScore"], 5.0)

  def test_a_line_too_near_to_be_read_is_not_swallowed_by_one_just_beyond_it(self):
    d = Drive([30.0, 30.7], lambda at: YES)
    r = d.until(24.3)                                # the nearer one left the picture at 23.7, the other is still read
    self.assertAlmostEqual(r["lineDistance"], 30.0 - d.s, delta=0.05)

  def test_two_bands_in_the_same_picture_stay_two_however_near(self):
    d = Drive([30.0, 30.7], lambda at: YES)
    d.until(18.0)
    self.assertEqual(sum(t.held for t in d.t.tracks), 2)

  def test_a_weak_band_makes_no_track(self):
    t = T.LineTracker()
    t.advance(0.0, 8.0)
    self.assertEqual((t.read([(12.0, 2.5, 0.0)]), t.tracks), ([None], []))

  def test_a_long_pause_forgets_the_road(self):
    d = Drive([30.0], lambda at: YES)
    d.until(12.0)
    d.t.advance(d.k * 0.05 + 2.0, 8.0)
    self.assertEqual((d.t.tracks, d.t.result()), ([], T.NOTHING))

  def test_the_list_does_not_grow(self):
    t, rng = T.LineTracker(), np.random.default_rng(5)
    for k in range(3000):
      t.advance(k * 0.05, 10.0)
      t.read(sorted((float(x), 4.0, 0.0) for x in rng.uniform(6.3, 45.0, 8)))
      self.assertLess(len(t.tracks), 120)


class Fixed:
  def __init__(self, score):
    self.value, self.calls = score, 0

  def score(self, *_):
    self.calls += 1
    if isinstance(self.value, Exception):
      raise self.value
    return self.value


FOUND = np.array([[12.0, 40.0, 5.0, 0.05, 0.15]])
CAL = (S.ROLL, S.PITCH, S.YAW, S.HEIGHT)


def feed(watch, n=8):
  got = {}
  for k in range(n):
    watch.advance(k * 0.05, 1.0)
    got.update(watch.read(FOUND - [[k * 0.05, 0, 0, 0, 0]], None, S.COMMA_FOUR, *CAL))
  return got


class TestWhatTheModelIsShown(unittest.TestCase):
  def test_the_band_that_is_due_with_this_frames_geometry(self):
    shown = []

    class Model:
      def score(self, y, cam, hom, distance):
        shown.append((y, cam, hom, distance))
        return 7.0 + len(shown)

    w = T.LineWatch(model=Model())
    got = []
    for k in range(8):                               # a weak band in front, a strong one behind it, and one that shows up late
      rows = [[9.0, 20.0, 2.4, 0.05, 0.0], [14.0, 40.0, 5.0, 0.05, 0.15]] + ([[25.0, 40.0, 5.0, 0.05, 0.0]] if k > 1 else [])
      w.advance(k * 0.05, 0.0)
      got.append(w.read(np.array(rows), "picture", S.COMMA_FOUR, 0.01, 0.06, -0.02, 1.31))
    self.assertEqual([g for g in got if g], [{1: 8.0}, {2: 9.0}])
    self.assertEqual([(y, d) for y, _, _, d in shown], [("picture", 14.0), ("picture", 25.0)])
    for _, cam, hom, _ in shown:
      self.assertIs(cam, S.COMMA_FOUR)
      np.testing.assert_allclose(hom, F.homography(S.COMMA_FOUR, 0.01, 0.06, -0.02, 1.31))
    self.assertEqual({round(t.at): t.score for t in w._tracker.tracks}, {14: 8.0, 25: 9.0})


class TestItNeverGetsInTheWay(unittest.TestCase):
  def test_it_works(self):
    m = Fixed(YES)
    w = T.LineWatch(model=m)
    self.assertEqual(feed(w), {0: YES})
    f = w.fields()
    self.assertEqual((f["lineState"], f["modelVersion"], m.calls), (T.LINE, M.VERSION, 1))

  def test_a_model_that_cannot_be_loaded_switches_it_off_and_says_so_once(self):
    said = []

    def load():
      raise OSError("gone")

    w = T.LineWatch(load=load, report=said.append)
    self.assertEqual(feed(w), {})
    self.assertEqual((w.fields()["lineState"], w.fields()["modelVersion"], said), (T.OFF, 0, ["stop_line: line model off OSError"]))

  def test_a_failing_or_senseless_score_switches_it_off(self):
    for bad in (RuntimeError("x"), float("nan"), float("inf")):
      said = []
      m = Fixed(bad)
      w = T.LineWatch(model=m, report=said.append)
      self.assertEqual(feed(w, 30), {})
      self.assertEqual((w.fields()["lineState"], m.calls, len(said)), (T.OFF, 1, 1))

  def test_a_speed_that_is_not_a_number_counts_as_standing(self):
    w = T.LineWatch(model=Fixed(YES))
    w.advance(0.0, float("nan"))
    w.advance(0.05, float("nan"))
    self.assertFalse(w.off)


if __name__ == "__main__":
  unittest.main()
