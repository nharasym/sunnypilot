"""HL-FEAT(stop-line): the finder on painted test roads (tests/scenes.py), and its numbers."""
import ast
import os
import unittest

import numpy as np

from openpilot.common.transformations.camera import DEVICE_CAMERAS, get_view_frame_from_road_frame
from openpilot.sunnypilot.stop_line import finder as F
from openpilot.sunnypilot.stop_line.tests import scenes as S

HERE = os.path.dirname(os.path.abspath(__file__))


class TestGeometry(unittest.TestCase):
  def test_the_comma_fours_narrow_camera_is_the_one_the_tests_use(self):
    c = DEVICE_CAMERAS[("mici", "os04c10")].narrow_road
    self.assertEqual((c.width, c.height, c.focal_length), (1344, 760, 1141.5))
    self.assertEqual(S.COMMA_FOUR, F.Camera(1141.5, 1141.5, 672.0, 380.0, 1344, 760))

  def test_the_low_resolution_video_is_the_whole_picture_stretched_differently_each_way(self):
    low = S.COMMA_FOUR.scaled(526, 330)
    self.assertAlmostEqual(low.fx, 446.748, places=3)
    self.assertAlmostEqual(low.fy, 495.651, places=3)
    self.assertEqual((low.cx, low.cy, low.width, low.height), (263.0, 165.0, 526, 330))

  def test_the_road_to_picture_matrix_is_openpilots_own(self):
    for roll, pitch, yaw, h in ((0.0, 0.058, -0.019, 1.37), (0.004, 0.02, 0.03, 1.22), (-0.01, 0.09, -0.04, 1.5)):
      cam = S.COMMA_FOUR
      k = np.array([[cam.fx, 0, cam.cx], [0, cam.fy, cam.cy], [0, 0, 1.0]])
      want = k @ get_view_frame_from_road_frame(roll, pitch, yaw, h)[:, [0, 1, 3]]
      np.testing.assert_allclose(F.homography(cam, roll, pitch, yaw, h), want, rtol=1e-9, atol=1e-9)

  def test_a_point_on_the_road_lands_where_the_pinhole_says(self):
    # level camera, 1.5 m up: a point 15 m ahead is 1.5 / 15 below the centre in focal lengths; 1 m to the LEFT is left of centre
    hom = F.homography(S.COMMA_FOUR, 0.0, 0.0, 0.0, 1.5)
    p = hom @ np.array([15.0, 1.0, 1.0])
    self.assertAlmostEqual(p[1] / p[2], 380.0 + 1141.5 * 1.5 / 15.0, places=6)
    self.assertAlmostEqual(p[0] / p[2], 672.0 - 1141.5 * 1.0 / 15.0, places=6)

  def test_looking_further_down_moves_the_road_up_the_picture(self):
    rows = []
    for pitch in (0.0, 0.058):
      p = F.homography(S.COMMA_FOUR, 0.0, pitch, 0.0, 1.37) @ np.array([20.0, 0.0, 1.0])
      rows.append(p[1] / p[2])
    self.assertLess(rows[1], rows[0])


class TestALineIsFound(unittest.TestCase):
  def check(self, cam, at, tolerance):
    found = S.locked(S.find(S.render(cam, [S.line(at)], noise=2.0), cam))
    self.assertEqual(len(found), 1, f"line {at} m")
    self.assertAlmostEqual(found[0, 0], at + 0.225, delta=tolerance, msg=f"line {at} m")   # the middle of the 0.45 m bar

  def test_at_full_resolution_from_7_to_38_m(self):
    for at, tol in ((7.0, 0.05), (9.0, 0.05), (12.0, 0.05), (15.0, 0.08), (20.0, 0.1), (25.0, 0.15), (30.0, 0.25), (38.0, 0.5)):
      self.check(S.COMMA_FOUR, at, tol)

  def test_at_the_low_resolution_of_the_logged_video_from_7_to_30_m(self):
    for at, tol in ((7.0, 0.05), (9.0, 0.05), (12.0, 0.08), (15.0, 0.12), (20.0, 0.25), (25.0, 0.4), (30.0, 0.6)):
      self.check(S.LOW_RES, at, tol)

  def test_two_lines_are_two_bands_nearest_first(self):
    found = S.locked(S.find(S.render(paints=[S.line(13.0), S.line(10.0)], noise=2.0)))
    self.assertEqual(len(found), 2)
    self.assertAlmostEqual(found[0, 0], 10.225, delta=0.05)
    self.assertAlmostEqual(found[1, 0], 13.225, delta=0.05)

  def test_a_dim_line_on_a_bright_road_scores_lower_than_a_fresh_one(self):
    fresh = S.locked(S.find(S.render(paints=[S.line(12.0)], noise=2.0)))
    worn = S.find(S.render(paints=[S.line(12.0, level=85.0)], noise=2.0))
    self.assertEqual(len(worn), 1)
    self.assertLess(worn[0, 2], 0.4 * fresh[0, 2])
    self.assertAlmostEqual(worn[0, 0], 12.225, delta=0.1)

  def test_a_camera_buffer_wider_than_the_picture_reads_the_same(self):
    plain = S.find(S.render(paints=[S.line(12.0)]))
    wide = S.find(S.render(paints=[S.line(12.0)], stride=1408))
    np.testing.assert_allclose(wide, plain)

  def test_each_band_says_how_coarse_the_reading_is_there(self):
    near = S.find(S.render(paints=[S.line(8.0)]))[0]
    far = S.find(S.render(paints=[S.line(30.0)]))[0]
    self.assertLess(near[3], 0.08)             # full resolution, near: cells of about 5 cm
    self.assertGreater(far[3], 0.45)           # one image row at 30 m


class TestWhatIsNotALine(unittest.TestCase):
  def nothing(self, paints, **kw):
    found = S.find(S.render(paints=paints, noise=kw.pop("noise", 2.0), **kw))
    self.assertEqual(len(found), 0, found)

  def test_a_lane_line_along_the_path(self):
    self.nothing([S.lane_line(0.0)])
    self.nothing([S.lane_line(-0.9), S.lane_line(0.9)])

  def test_a_turn_arrow_or_one_letter_covering_under_half_the_path(self):
    self.nothing([S.line(12.0, depth=1.5, left=0.4, right=-0.4)])

  def test_a_change_of_road_surface(self):
    self.nothing([S.step_at(12.0, 95.0)])
    self.nothing([S.step_at(12.0, 35.0)])

  def test_a_noisy_empty_road(self):
    for seed in range(5):
      self.nothing([], noise=4.0, seed=seed)

  def test_a_block_of_paint_much_deeper_than_a_line(self):
    self.assertEqual(len(S.locked(S.find(S.render(paints=[S.line(12.0, depth=4.0)], noise=2.0)))), 0)

  def test_a_line_must_cover_most_of_the_path(self):
    # from the right kerb to 0.2 m left of the camera's path: 60 % of the 2 m looked at
    self.nothing([S.line(12.0, left=0.2)])
    # to 0.5 m left of it: 75 %
    self.assertEqual(len(S.locked(S.find(S.render(paints=[S.line(12.0, left=0.5)], noise=2.0)))), 1)


class TestThePitchMatters(unittest.TestCase):
  """Why every frame gets its own pitch: the calibration does not hold the nose dive of braking."""

  def test_a_dive_of_0_4_degrees_left_out_reads_a_line_at_15_m_more_than_a_metre_too_far(self):
    img = S.render(paints=[S.line(15.0)], pitch=S.PITCH + np.radians(0.4), noise=2.0)
    wrong = S.locked(S.find(img))[0, 0]
    self.assertGreater(wrong - 15.225, 1.0)
    right = S.locked(S.find(img, pitch=S.PITCH + np.radians(0.4)))[0, 0]
    self.assertAlmostEqual(right, 15.225, delta=0.08)

  def test_the_error_grows_with_the_square_of_the_distance(self):
    errs = []
    for at in (10.0, 20.0):
      img = S.render(paints=[S.line(at)], pitch=S.PITCH + np.radians(0.2))
      errs.append(S.locked(S.find(img))[0, 0] - (at + 0.225))
    self.assertGreater(errs[1], 3.0 * errs[0])


class TestTheBandSearchIsTheOneThatWasMeasured(unittest.TestCase):
  """finder.bands() works on whole arrays; the study ran the same rule one cell at a time (scenes.reference_bands). On any
  profile with cells of 3 cm or more (profile() makes none smaller) the two must report the same bands; the one
  difference is that finder.bands() reports cells that tie exactly as one band."""

  def compare(self, x, f):
    new = F.bands(x, f)
    old = S.reference_bands(x, f)
    self.assertEqual(len(new), len(old))
    if len(old):
      np.testing.assert_allclose(new, old, rtol=1e-9, atol=1e-9)

  def test_on_the_profiles_of_painted_roads(self):
    for cam in (S.COMMA_FOUR, S.LOW_RES):
      for paints in ([S.line(9.0)], [S.line(10.0), S.line(10.9), S.line(14.0)], [S.step_at(12.0, 90.0), S.line(20.0)], []):
        img = S.render(cam, paints, noise=3.0)
        x, f = F.profile(img, F.homography(cam, S.ROLL, S.PITCH, S.YAW, S.HEIGHT), cam)
        self.assertGreater(len(x), 50)
        self.compare(x, f)

  def test_on_random_profiles(self):
    rng = np.random.default_rng(7)
    for case in range(60):
      n = int(rng.integers(5, 220))
      x = 6.3 + np.cumsum(rng.uniform(0.035, 0.9, n) if case % 2 else np.linspace(0.05, 1.2, n))
      f = 60.0 + rng.normal(0.0, 4.0, n)
      for _ in range(int(rng.integers(0, 5))):
        k = int(rng.integers(0, n))
        f[k:k + int(rng.integers(1, 8))] += rng.uniform(10.0, 90.0)
      found = F.bands(x, f)
      ref = S.reference_bands(x, f)
      if len(ref) <= F.MAX_BANDS:
        self.assertEqual(len(found), len(ref), case)
        if len(ref):
          np.testing.assert_allclose(found, ref, rtol=1e-9, atol=1e-9)
      else:
        self.assertEqual(len(found), F.MAX_BANDS)

  def test_two_cells_that_score_exactly_alike_are_one_band(self):
    x = np.linspace(6.3, 45.0, 400)
    f = np.full(400, 60.0)
    f[100:110] = 150.0                               # a flat-topped block: its cells tie
    self.assertGreater(len(S.reference_bands(x, f)), 1)   # the study's loop reported each tying cell
    found = F.bands(x, f)
    self.assertEqual(len(found), len(np.unique(np.round(found[:, 0], 6))))

  def test_too_short_a_profile_has_no_bands(self):
    for n in range(0, 5):
      self.assertEqual(F.bands(np.linspace(7.0, 8.0, n), np.full(n, 60.0)).shape, (0, 4))

  def test_no_more_than_eight_bands_the_best_scores_kept_nearest_first(self):
    x = np.linspace(6.3, 45.0, 600)
    f = 60.0 + np.random.default_rng(5).normal(0.0, 0.5, 600)   # a little texture: no two cells score exactly alike
    centres = np.arange(30, 580, 45)
    for n, c in enumerate(centres):
      f[c:c + 3] = 100.0 + 8.0 * n                 # twelve bands, each brighter than the one before
    found = F.bands(x, f)
    self.assertEqual(len(found), F.MAX_BANDS)
    self.assertTrue(np.all(np.diff(found[:, 0]) > 0))
    self.assertGreater(found[0, 0], x[centres[3]])   # the four dimmest (the nearest four) were dropped


class TestTheProfile(unittest.TestCase):
  def hom(self, cam=S.COMMA_FOUR, pitch=S.PITCH):
    return F.homography(cam, S.ROLL, pitch, S.YAW, S.HEIGHT)

  def test_it_runs_from_the_near_limit_to_the_far_limit_nearest_first(self):
    x, f = F.profile(S.render(), self.hom(), S.COMMA_FOUR)
    self.assertGreaterEqual(x[0], F.X_MIN)
    self.assertLess(x[0], F.X_MIN + 0.1)
    self.assertLessEqual(x[-1], F.X_MAX)
    self.assertGreater(x[-1], 43.0)
    self.assertTrue(np.all(np.diff(x) > 0))
    np.testing.assert_allclose(f, S.ROAD, atol=0.51)

  def test_rows_closer_together_than_5_cm_share_a_cell_at_full_resolution_only(self):
    full, _ = F.profile(S.render(), self.hom(), S.COMMA_FOUR)
    low, _ = F.profile(S.render(S.LOW_RES), self.hom(S.LOW_RES), S.LOW_RES)
    rows_full = 1141.5 * S.HEIGHT * (1 / F.X_MIN - 1 / F.X_MAX)        # image rows between the limits
    self.assertLess(len(full), rows_full - 15)                         # the rows nearer than about 9 m were merged
    self.assertGreaterEqual(np.diff(full).min(), 0.03)
    self.assertGreater(np.diff(low).min(), F.MIN_STEP)                 # every low-resolution row is its own cell
    self.assertGreater(len(low), 80)

  def test_a_camera_that_sees_no_road_gives_an_empty_profile(self):
    x, f = F.profile(S.render(), F.homography(S.COMMA_FOUR, 0.0, -0.5, 0.0, S.HEIGHT), S.COMMA_FOUR)   # looking at the sky
    self.assertEqual((len(x), len(f)), (0, 0))
    self.assertEqual(F.bands(x, f).shape, (0, 4))

  def test_a_path_that_leaves_the_picture_is_not_read(self):
    # yawed 26 degrees: the path's edge is cut off but more than half of every row is in the picture: read, and no gaps
    x, f = F.profile(S.render(), F.homography(S.COMMA_FOUR, 0.0, S.PITCH, 0.45, S.HEIGHT), S.COMMA_FOUR)
    self.assertGreater(len(x), 150)
    self.assertFalse(np.any(np.isnan(f)))
    # yawed 34 degrees: the path is outside the picture (it sees 30.5 degrees to each side): no cell is made from a guess
    x, f = F.profile(S.render(), F.homography(S.COMMA_FOUR, 0.0, S.PITCH, 0.6, S.HEIGHT), S.COMMA_FOUR)
    self.assertEqual(len(x), 0)

  def test_the_percentile_and_the_median_helpers_are_numpys(self):
    rng = np.random.default_rng(3)
    m = rng.normal(size=(300, 13))
    m[rng.random(m.shape) < 0.3] = np.nan
    m[4] = np.nan
    import warnings
    with warnings.catch_warnings():
      warnings.simplefilter("ignore")
      np.testing.assert_allclose(F._row_median(m), np.nanmedian(m, axis=1), equal_nan=True)
      np.testing.assert_allclose(F._row_percentile(m, 30.0, 1), np.nanpercentile(m, 30.0, axis=1), equal_nan=True)
    self.assertTrue(np.isnan(F._row_percentile(m[:1] * np.nan, 30.0, 1)[0]))
    self.assertTrue(np.all(np.isnan(F._row_percentile(m, 30.0, 14))))      # no row has 14 numbers


class TestThePitchOfAFrame(unittest.TestCase):
  def test_at_speed_the_motion_estimate_decides(self):
    d = F.DivePitch()
    for _ in range(5):
      pitch, source = d.update(0.058, 0.007, 8.0, -1.5, 0.05)
    self.assertAlmostEqual(pitch, 0.065, places=6)
    self.assertEqual(source, F.PITCH_POSE)

  def test_at_walking_pace_the_braking_decides(self):
    d = F.DivePitch()
    for _ in range(40):
      pitch, source = d.update(0.058, 0.02, 2.0, -1.5, 0.05)
    self.assertAlmostEqual(pitch, 0.058 + F.NOSE_DIVE * 1.5, places=5)
    self.assertEqual(source, F.PITCH_ACCEL)

  def test_between_2_5_and_4_5_m_s_they_are_blended(self):
    d = F.DivePitch()
    for _ in range(40):
      pitch, _ = d.update(0.0, 0.010, 3.5, -1.0, 0.05)
    self.assertAlmostEqual(pitch, 0.5 * 0.010 + 0.5 * F.NOSE_DIVE, places=5)

  def test_without_a_motion_estimate_the_braking_decides_at_any_speed(self):
    d = F.DivePitch()
    for pose in (None, float("nan"), 0.2):                      # missing, not a number, absurd (11 degrees)
      for _ in range(40):
        pitch, source = d.update(0.058, pose, 12.0, -2.0, 0.05)
      self.assertAlmostEqual(pitch, 0.058 + F.NOSE_DIVE * 2.0, places=5)
      self.assertEqual(source, F.PITCH_ACCEL)

  def test_an_old_motion_estimate_is_dropped_when_one_is_missing(self):
    d = F.DivePitch()
    for _ in range(3):
      d.update(0.0, 0.02, 10.0, 0.0, 0.05)
    d.update(0.0, None, 10.0, 0.0, 0.05)
    pitch, _ = d.update(0.0, 0.004, 10.0, 0.0, 0.05)
    self.assertAlmostEqual(pitch, 0.004, places=6)             # not averaged with the 0.02 from before the gap

  def test_an_average_never_spans_a_pause(self):
    for pause in (0.17, 0.9, 5.0, 0.0, -1.0, float("nan")):
      d = F.DivePitch()
      for _ in range(3):
        d.update(0.0, 0.02, 10.0, 0.0, 0.05)
      pitch, _ = d.update(0.0, 0.0, 10.0, 0.0, pause)
      self.assertEqual(pitch, 0.0, pause)                       # the 20 mrad from before the pause is gone
    d = F.DivePitch()
    for _ in range(3):
      d.update(0.0, 0.02, 10.0, 0.0, 0.05)
    pitch, _ = d.update(0.0, 0.0, 10.0, 0.0, 0.15)              # three frames at 20 a second: still one run
    self.assertAlmostEqual(pitch, 0.04 / 3, places=9)

  def test_the_motion_estimate_is_averaged_over_three_frames(self):
    d = F.DivePitch()
    out = [d.update(0.0, p, 10.0, 0.0, 0.05)[0] for p in (0.003, 0.006, 0.009, 0.012)]
    np.testing.assert_allclose(out, [0.003, 0.0045, 0.006, 0.009], atol=1e-9)

  def test_the_braking_is_smoothed_and_accelerating_lifts_the_nose_by_no_more_than_1_m_s2_worth(self):
    d = F.DivePitch()
    first, _ = d.update(0.0, None, 1.0, 0.0, 0.05)
    step, _ = d.update(0.0, None, 1.0, -2.0, 0.05)
    self.assertEqual(first, 0.0)
    self.assertAlmostEqual(step, F.NOSE_DIVE * 2.0 * 0.05 / F.ACCEL_TAU_S, places=6)
    d.reset()
    for _ in range(60):
      up, _ = d.update(0.0, None, 1.0, 3.0, 0.05)
    self.assertAlmostEqual(up, -F.NOSE_DIVE * 1.0, places=6)

  def test_no_dive_beyond_1_7_degrees_is_believed(self):
    d = F.DivePitch()
    for _ in range(60):
      pitch, _ = d.update(0.0, None, 1.0, -30.0, 0.05)
    self.assertAlmostEqual(pitch, F.NOSE_DIVE * 4.0, places=6)      # braking counted up to 4 m/s2
    self.assertLessEqual(pitch, F.DIVE_MAX)

  def test_numbers_that_are_not_numbers_count_as_standing_and_coasting(self):
    d = F.DivePitch()
    pitch, source = d.update(0.058, 0.005, float("nan"), float("inf"), float("nan"))
    self.assertEqual((pitch, source), (0.058, F.PITCH_ACCEL))

  def test_without_a_calibration_there_is_no_pitch(self):
    with self.assertRaises(ValueError):
      F.DivePitch().update(float("nan"), 0.0, 5.0, 0.0, 0.05)

  def test_the_pitch_of_travel_from_the_motion_estimate(self):
    self.assertAlmostEqual(F.pose_pitch(10.0, -0.07), 0.007, places=5)     # travelling upward in the camera's frame = looking down
    self.assertLess(F.pose_pitch(10.0, 0.07), 0.0)
    for tx, tz in ((0.29, 0.0), (-5.0, 0.0), (float("nan"), 0.0), (10.0, float("inf"))):
      self.assertIsNone(F.pose_pitch(tx, tz))


class TestTheNumbers(unittest.TestCase):
  """Every number the 2026-12-25 study was run with. A change here is a change of the sensor: raise VERSION with it."""

  def test_pinned(self):
    self.assertEqual(F.VERSION, 1)
    self.assertEqual((F.X_MIN, F.X_MAX, F.HALF_WIDTH, F.N_ACROSS, F.MIN_ACROSS, F.ACROSS_PCT, F.MIN_STEP),
                     (6.3, 45.0, 1.0, 21, 11, 30.0, 0.05))
    self.assertEqual((F.BAND_M, F.GUARD_M, F.MAX_BAND_CELLS, F.MIN_GUARD_CELLS, F.MAX_GUARD_CELLS), (0.45, 0.7, 9, 2, 24))
    self.assertEqual((F.NOISE_FLOOR, F.NOISE_REL, F.PEAK_HALF, F.SCORE_MIN, F.SCORE_LOCK, F.MAX_BANDS), (2.0, 0.06, 3, 2.0, 3.0, 8))
    self.assertEqual((F.NOSE_DIVE, F.ACCEL_TAU_S, F.POSE_FRAMES, F.POSE_GAP_S, F.POSE_V_LOW, F.POSE_V_HIGH, F.DIVE_MAX),
                     (0.0058, 0.25, 3, 0.16, 2.5, 4.5, 0.03))
    self.assertEqual((F.PITCH_CALIB, F.PITCH_POSE, F.PITCH_ACCEL), (0, 1, 2))

  def test_the_finder_needs_numpy_and_nothing_of_the_car(self):
    with open(os.path.join(HERE, "..", "finder.py")) as fh:
      tree = ast.parse(fh.read())
    names = sorted([a.name for n in tree.body if isinstance(n, ast.Import) for a in n.names]
                   + [n.module for n in tree.body if isinstance(n, ast.ImportFrom)])
    self.assertEqual(names, ["collections", "dataclasses", "numpy"])


if __name__ == "__main__":
  unittest.main()
