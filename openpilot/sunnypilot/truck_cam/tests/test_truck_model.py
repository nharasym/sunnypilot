"""HL-FEAT(truck-cam): the model runs as it was trained and looks at the right spot. Made-up pictures only, no recorded video."""
import hashlib
import os
import tempfile
import unittest

import numpy as np

from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.sunnypilot.stop_line.finder import Camera
from openpilot.sunnypilot.truck_cam import truck_model as M

CAM = Camera.from_sensor(1344, 760, 1141.5)
ANGLES, HEIGHT = (0.0, 0.0476, -0.0168), 1.37      # a real calibration of the owner's car, rounded


def box(x, left, angles=ANGLES, cam=CAM):
  return M.view_box(cam, M.rotation(*angles), HEIGHT, x, left)


def slow(model, picture):
  """the same network one number at a time"""
  w = model._w
  x = ((picture - picture.mean()) / (picture.std(ddof=1) + M.SOFT))[None].astype(np.float64)
  for k in range(4):
    n, h, c = x.shape
    pad = np.zeros((n, h + 2, c + 2))
    pad[:, 1:-1, 1:-1] = x
    y = np.zeros((M.CHANNELS[k + 1], h, c))
    for i in range(h):
      for j in range(c):
        y[:, i, j] = np.maximum((w[f"w{k}"] * pad[None, :, i:i + 3, j:j + 3]).sum(axis=(1, 2, 3)) + w[f"b{k}"], 0.0)
    x = np.array([[[p[i:i + 2, j:j + 2].max() for j in range(0, c, 2)] for i in range(0, h, 2)] for p in y])
  hidden = np.maximum(w["f1"] @ x.ravel() + w["g1"], 0.0)
  return float((w["f2"] @ hidden + w["g2"])[0])


class TestTheWeights(unittest.TestCase):
  def test_the_file_is_the_version_that_was_measured(self):
    """new weights = a new VERSION and a new line here"""
    with open(M.WEIGHTS, "rb") as f:
      self.assertEqual((M.VERSION, hashlib.sha256(f.read()).hexdigest()), (1, "98c1a1ad0315df860d4b89eb935f3d8841eacb20734153b2d6f721a12cf66373"))
    self.assertEqual(sum(int(np.prod(s)) for _, s in M.SHAPES), 27801)

  def test_a_wrong_file_is_refused(self):
    good = np.load(M.WEIGHTS)
    bad = good.copy()
    bad[7] = np.nan
    with tempfile.TemporaryDirectory() as d:
      for k, a in enumerate((good[:-1], good.astype(np.float64), bad)):
        path = os.path.join(d, f"{k}.npy")
        np.save(path, a)
        with self.assertRaises(ValueError):
          M.TruckModel(path)

  def test_it_computes_what_its_layers_say(self):
    model, rng = M.TruckModel(), np.random.default_rng(1)
    for _ in range(2):
      p = rng.random((64, 64), dtype=np.float32)
      self.assertAlmostEqual(model.run(p), slow(model, p), places=2)


  def test_left_and_right_get_the_same_answer(self):
    model, rng = M.TruckModel(), np.random.default_rng(3)
    for _ in range(5):
      p = rng.random((64, 64), dtype=np.float32)
      self.assertEqual(model.score(p), model.score(p[:, ::-1]))
      self.assertAlmostEqual(model.score(p), (model.run(p) + model.run(p[:, ::-1])) / 2, places=6)


class TestTheView(unittest.TestCase):
  def test_the_rotation_is_openpilots(self):
    for angles in (ANGLES, (0.02, -0.03, 0.05)):
      np.testing.assert_allclose(M.rotation(*angles), rot_from_euler(angles), atol=1e-6)

  def test_the_spot(self):
    straight = (0.0, 0.0, 0.0)
    u0, v0, u1, v1 = box(30.0, -3.5, straight)     # 3.5 m to the right
    scale = CAM.fx / (30.0 + M.RADAR_TO_CAMERA)
    self.assertAlmostEqual((u0 + u1) / 2, CAM.cx + 3.5 * scale, places=3)
    self.assertAlmostEqual(u1 - u0, 5.0 * scale, places=3)
    self.assertAlmostEqual(v1, CAM.cy + (HEIGHT + M.BELOW) * scale, places=3)
    self.assertAlmostEqual(v0, CAM.cy + (HEIGHT - M.TOP) * scale, places=3)

  def test_left_is_right_mirrored(self):
    roll, pitch, yaw = 0.01, 0.0476, -0.0168
    r, q = box(25.0, -3.4, (roll, pitch, yaw)), box(25.0, 3.4, (-roll, pitch, -yaw))
    np.testing.assert_allclose((CAM.width - r[2], CAM.width - r[0]), (q[0], q[2]), atol=6.0)   # corners, so roll moves them a little
    y = np.random.default_rng(2).integers(0, 255, (760, 1344), dtype=np.uint8)
    flat = box(25.0, -3.4, (0.0, pitch, yaw))
    a = M.view(y, CAM, flat)
    b = M.view(np.ascontiguousarray(y[:, ::-1]), CAM, (CAM.width - flat[2], flat[1], CAM.width - flat[0], flat[3]))
    np.testing.assert_allclose(a, b[:, ::-1], atol=1e-3)

  def test_what_is_at_the_spot_is_in_the_view(self):
    y = np.full((760, 1400), 90, dtype=np.uint8)   # rows wider than the picture, as the camera's buffer has them
    u0, v0, u1, v1 = box(30.0, -3.5)
    y[int(v0) + 1:int(v1), int((u0 + u1) / 2):int(u1)] = 200
    p = M.view(y, CAM, (u0, v0, u1, v1))
    self.assertEqual((p.shape, p.dtype), ((64, 64), np.float32))
    self.assertAlmostEqual(float(p[8:56, 4:28].mean()), 90 / 255, delta=0.01)
    self.assertAlmostEqual(float(p[8:56, 36:60].mean()), 200 / 255, delta=0.01)

  def test_partly_and_wholly_outside(self):
    y = np.full((760, 1344), 90, dtype=np.uint8)
    self.assertIsNone(M.view(y, CAM, box(3.0, -5.0)))
    self.assertIsNone(M.view(y, CAM, (float("nan"),) * 4))
    p = M.view(y, CAM, (1344 - 80.0, 200.0, 1344 + 20.0, 300.0))
    self.assertEqual(float(p[:, 56:].max()), 0.0)
    self.assertAlmostEqual(float(p[:, :48].mean()), 90 / 255, delta=0.01)
    self.assertIsNotNone(M.view(y, CAM, (100.0, -50.0, 300.0, 150.0)))
    self.assertIsNotNone(M.view(y, CAM, (100.0, 700.0, 300.0, 900.0)))


if __name__ == "__main__":
  unittest.main()
