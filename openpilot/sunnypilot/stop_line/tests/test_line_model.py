"""HL-FEAT(line-model): the trained model runs as it was trained, on the pictures it was trained on. Painted roads only, no recorded video."""
import hashlib
import os
import shutil
import tempfile
import unittest

import numpy as np

from openpilot.sunnypilot.stop_line import finder as F
from openpilot.sunnypilot.stop_line import line_model as M
from openpilot.sunnypilot.stop_line.tests import scenes as S


def hom(cam=S.COMMA_FOUR):
  return F.homography(cam, S.ROLL, S.PITCH, S.YAW, S.HEIGHT)


def reference(model, road, view):
  """the same network one number at a time, the way its layers are written down in the training script"""
  def layer(x, w, b):
    _, h, k = x.shape
    out = np.zeros((len(w), h, k))
    for o in range(len(w)):
      for i in range(h):
        for j in range(k):
          s = b[o]
          for di in range(3):
            for dj in range(3):
              if 0 <= i + di - 1 < h and 0 <= j + dj - 1 < k:
                s = s + float((w[o, :, di, dj] * x[:, i + di - 1, j + dj - 1]).sum())
          out[o, i, j] = max(s, 0.0)
    return np.array([[[out[o, i:i + 2, j:j + 2].max() for j in range(0, k, 2)] for i in range(0, h, 2)] for o in range(len(w))])

  w = model._w
  ends = []
  for name, x in (("a", road), ("b", view)):
    x = ((x - x.mean()) / (x.std(ddof=1) + 0.03))[None]
    for k in "012":
      x = layer(x, w[name + "w" + k], w[name + "b" + k])
    ends.append(x.ravel())
  h = np.maximum(w["w1"] @ np.concatenate(ends) + w["b1"], 0.0)
  return float((w["w2"] @ h + w["b2"])[0])


class TestTheWeights(unittest.TestCase):
  def test_the_file_is_the_version_that_was_measured(self):
    """new weights = a new VERSION and a new line here"""
    with open(M.WEIGHTS, "rb") as f:
      self.assertEqual((M.VERSION, hashlib.sha256(f.read()).hexdigest()), (1, "fe0010f88d759bfe6849d0262f62ccbe28f6bc361e37bf5c0b84ff1f5bd441b9"))
    self.assertEqual(M.CUT, 2.0)
    self.assertEqual(sum(int(np.prod(s)) for _, s in M.SHAPES), 52529)

  def test_a_wrong_file_is_refused(self):
    d = tempfile.mkdtemp()
    try:
      good = np.load(M.WEIGHTS)
      bad = good.copy()
      bad[7] = np.nan
      for k, a in enumerate((good[:-1], good.astype(np.float64), bad)):
        p = os.path.join(d, f"{k}.npy")
        np.save(p, a)
        with self.assertRaises(ValueError):
          M.LineModel(p)
      with self.assertRaises(FileNotFoundError):
        M.LineModel(os.path.join(d, "none.npy"))
    finally:
      shutil.rmtree(d, ignore_errors=True)


class TestTheNetwork(unittest.TestCase):
  def test_it_is_the_network_as_it_is_written_down(self):
    model = M.LineModel()
    rng = np.random.default_rng(3)
    self.assertAlmostEqual(model.run(*(q := (rng.random((32, 40)), rng.random((48, 48))))), reference(model, *q), delta=1e-3)

  def test_an_even_picture_gives_a_number(self):
    self.assertTrue(np.isfinite(M.LineModel().run(np.zeros((32, 40)), np.zeros((48, 48)))))


class TestThePictures(unittest.TestCase):
  def test_the_line_lies_across_the_middle_of_the_road_view_at_every_distance_and_resolution(self):
    for cam in (S.COMMA_FOUR, S.LOW_RES):
      for at in (8.0, 14.0):
        v = M.road_view(S.render(cam, [S.line(at, depth=0.4)]), cam, hom(cam), at + 0.2)
        self.assertEqual(v.shape, (32, 40))
        rows = v[:, 12:28].mean(axis=1)
        self.assertIn(int(rows.argmax()), (15, 16))
        self.assertGreater(rows[15:17].max(), 1.8 * np.median(rows))

  def test_left_is_left_and_far_is_at_the_top(self):
    img = S.render(paints=[S.line(11.0, depth=0.4, left=3.0, right=1.0)])
    v = M.road_view(img, S.COMMA_FOUR, hom(), 10.0)
    i, j = np.unravel_index(int(v.argmax()), v.shape)
    self.assertLess(i, 14)
    self.assertLess(j, 16)

  def test_road_that_is_not_in_the_picture_is_black(self):
    v = M.road_view(S.render(), S.COMMA_FOUR, hom(), 6.3)
    self.assertTrue((v[-1] == 0.0).all())           # 3.15 m ahead of the camera: under the bonnet
    self.assertGreater(v[4].min(), 0.1)

  def test_the_camera_view_holds_the_band_at_two_thirds_of_its_height_in_both_resolutions(self):
    for cam in (S.COMMA_FOUR, S.LOW_RES):
      v = M.camera_view(S.render(cam, [S.line(9.5, depth=1.0)]), cam, hom(cam), 10.0)   # deeper than a line: its rows lie 0.7 m apart here
      self.assertEqual(v.shape, (48, 48))
      self.assertAlmostEqual(int(v[10:].mean(axis=1).argmax()) + 10, 0.65 * 47, delta=2.5)

  def test_near_the_edge_of_the_picture_nothing_is_read_outside_it(self):
    img = S.render(stride=1408)                     # the padding is 255
    for d in (6.3, 28.0):
      for yaw in (-0.5, 0.5):
        h = F.homography(S.COMMA_FOUR, S.ROLL, S.PITCH, yaw, S.HEIGHT)
        self.assertLess(M.road_view(img, S.COMMA_FOUR, h, d).max(), 0.6)
        self.assertLess(M.camera_view(img, S.COMMA_FOUR, h, d).max(), 0.6)


def training_views(y, hom, d, w, h):
  """the two pictures as the training script cut them out (80 x 80 cells of 0.1 m, of which the training kept rows 8 to 71)"""
  xx, yy = np.meshgrid(np.arange(3.95, -4, -.1), np.arange(3.95, -4, -.1), indexing="ij")
  p = hom @ np.stack(((xx + d).ravel(), yy.ravel(), np.ones(xx.size)))
  z = np.where(np.abs(p[2]) < 1e-6, 1e-6, p[2])
  u, v = p[0] / z, p[1] / z
  ok = (p[2] > 0) & (u > 0) & (u < w - 2) & (v > 0) & (v < h - 2) & ((xx + d).ravel() > 3.5)
  o = np.zeros(xx.size, np.float32)
  a, b = u[ok].astype(int), v[ok].astype(int)
  fu, fv = u[ok] - a, v[ok] - b
  o[ok] = y[b, a] * (1. - fu) * (1 - fv) + y[b, a + 1] * fu * (1 - fv) + y[b + 1, a] * (1 - fu) * fv + y[b + 1, a + 1] * fu * fv
  road = (o.reshape(80, 80).astype(np.uint8) / 255.).reshape(40, 2, 40, 2).mean((1, 3))[4:36]
  (u0, v0), (u1, v1) = [(q[0] / q[2], q[1] / q[2]) for q in (hom @ np.array([d, s, 1.]) for s in (2.4, -2.4))]
  wd = max(8. * w / 526, u1 - u0)
  vm, sy = (v0 + v1) / 2, (h / w) / (330 / 526)
  uu, vv = np.meshgrid(np.linspace(u0, u0 + wd, 48), np.linspace(vm - .65 * wd * sy, vm + .35 * wd * sy, 48))
  return road, y[np.clip(vv.astype(int), 0, h - 1), np.clip(uu.astype(int), 0, w - 1)] / 255.


class TestTheyAreThePicturesOfTheTraining(unittest.TestCase):
  def test_on_a_noisy_picture_at_every_distance_in_both_resolutions(self):
    rng = np.random.default_rng(9)
    for cam in (S.COMMA_FOUR, S.LOW_RES):
      y = rng.integers(0, 256, (cam.height, cam.width), dtype=np.uint8)
      for d, yaw in ((6.4, 0.0), (9.0, -0.02), (17.0, 0.03), (27.5, 0.25)):
        h = F.homography(cam, 0.01, S.PITCH, yaw, S.HEIGHT)
        road, view = training_views(y, h, d, cam.width, cam.height)
        np.testing.assert_allclose(M.road_view(y, cam, h, d), road, atol=0.0026)   # a cell in a few hundred rounds the other way (float32)
        self.assertLess(float(np.abs(M.road_view(y, cam, h, d) - road).mean()), 1e-5)
        np.testing.assert_allclose(M.camera_view(y, cam, h, d), view, atol=1e-6)


class TestWhatItSays(unittest.TestCase):
  def test_a_painted_line_is_one_and_an_empty_road_is_none(self):
    model = M.LineModel()
    for at in (8.0, 12.0, 18.0):
      line = S.render(paints=[S.line(at, depth=0.45, left=1.7, right=-1.7), S.lane_line(1.8), S.lane_line(-1.8)], noise=2.0)
      self.assertGreater(model.score(line, S.COMMA_FOUR, hom(), at + 0.2), M.CUT, at)
      self.assertLess(model.score(S.render(noise=2.0), S.COMMA_FOUR, hom(), at + 0.2), M.CUT, at)
