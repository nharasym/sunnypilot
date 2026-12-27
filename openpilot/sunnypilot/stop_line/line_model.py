"""HL-FEAT(line-model): a small trained model that says whether a band the finder reports is a painted stop line.

The finder (finder.py) measures well but takes any thin bright strip across the path for a line: a kerb, a bumper, a fence. This
model looks at the road around one band and gives a score: above CUT it is a stop line. It rejects bands, it finds none, and it
does not tell a stop line from the second line of a crosswalk (the nearest line is the one to stop at: line_track.py).

numpy only, on the processor: nothing on the eGPU or on the comma's graphics chip. Two small pictures of the band go in:
- the road from above, 8 m wide and 6.4 m deep around the band, in cells of 0.2 m;
- the camera's picture around it, 4.8 m wide at the band's distance, 48 x 48.
Each goes through three convolutions (8, 16, 24 channels), then 32 numbers, then the score (a logit). line_model.npy holds the
52,529 weights in the order of SHAPES, float32.

Trained 2026-12-27 on 1255 bands of 62 drives in low-resolution video (labelled by eye: 390 stop lines, 319 other painted lines
left out of the training, 546 not lines) and 114 of them again in full resolution, which is what the comma sees. These weights saw
all of it. Copies trained the same way, judged at CUT on drives and places they had not seen, kept 382 of 390 stop lines, 35 of the
546 and nine in ten of the other painted lines; at full resolution 45 of 45 and 3 of 24 (few places: 22 and 10).
"""
import os

import numpy as np

from openpilot.sunnypilot.stop_line.finder import Camera

VERSION = 1            # in every message; raise it with any new line_model.npy
CUT = 2.0              # the mean score of a band's looks from which it is a stop line
WEIGHTS = os.path.join(os.path.dirname(__file__), "line_model.npy")

CELL_M = 0.1           # the road is sampled this finely and then averaged two by two
TOP_M = 3.15           # the farthest row of samples, from the band; the nearest is as far on this side
SIDE_M = 3.95          # the leftmost column of samples
NEAR_M = 3.5           # road nearer to the camera than this is left black
ROWS, COLS = 64, 80
VIEW_M = 2.4           # half the width of the camera view, at the band's distance
VIEW_PX = 48
VIEW_ABOVE, VIEW_BELOW = 0.65, 0.35     # of the view's height, above and below the band
LOW_W, LOW_H = 526.0, 330.0             # the low-resolution picture the shape of the view comes from
SOFT = 0.03

SHAPES = (("aw0", (8, 1, 3, 3)), ("ab0", (8,)), ("aw1", (16, 8, 3, 3)), ("ab1", (16,)), ("aw2", (24, 16, 3, 3)), ("ab2", (24,)),
          ("bw0", (8, 1, 3, 3)), ("bb0", (8,)), ("bw1", (16, 8, 3, 3)), ("bb1", (16,)), ("bw2", (24, 16, 3, 3)), ("bb2", (24,)),
          ("w1", (32, 1344)), ("b1", (32,)), ("w2", (1, 32)), ("b2", (1,)))

_AHEAD, _LEFT = np.meshgrid(TOP_M - CELL_M * np.arange(ROWS), SIDE_M - CELL_M * np.arange(COLS), indexing="ij")
_AHEAD, _LEFT = _AHEAD.ravel(), _LEFT.ravel()


def road_view(y_plane: np.ndarray, cam: Camera, hom: np.ndarray, distance: float) -> np.ndarray:
  """the road around the band from above, [32, 40] cells of 0.2 m in 0..1: far at the top, left at the left, black where the picture ends"""
  x = _AHEAD + distance
  p = hom @ np.stack((x, _LEFT, np.ones(len(x))))
  depth = np.where(np.abs(p[2]) < 1e-6, 1e-6, p[2])
  u, v = p[0] / depth, p[1] / depth
  ok = (p[2] > 0.0) & (u > 0.0) & (u < cam.width - 2) & (v > 0.0) & (v < cam.height - 2) & (x > NEAR_M)
  out = np.zeros(len(x), dtype=np.float32)
  u, v = u[ok], v[ok]
  u0, v0 = u.astype(np.intp), v.astype(np.intp)
  fu, fv = u - u0, v - v0
  at = v0 * y_plane.shape[1] + u0
  below = at + y_plane.shape[1]
  out[ok] = (y_plane.take(at) * (1.0 - fu) * (1.0 - fv) + y_plane.take(at + 1) * fu * (1.0 - fv)
             + y_plane.take(below) * (1.0 - fu) * fv + y_plane.take(below + 1) * fu * fv)
  return np.floor(out).reshape(ROWS // 2, 2, COLS // 2, 2).mean(axis=(1, 3)) / 255.0


def camera_view(y_plane: np.ndarray, cam: Camera, hom: np.ndarray, distance: float) -> np.ndarray:
  """the camera's picture around the band, [48, 48] in 0..1"""
  (u0, v0), (u1, v1) = ((p[0] / p[2], p[1] / p[2]) for p in (hom @ np.array([distance, side, 1.0]) for side in (VIEW_M, -VIEW_M)))
  wide = max(8.0 * cam.width / LOW_W, u1 - u0)
  high = wide * (cam.height / cam.width) / (LOW_H / LOW_W)
  middle = 0.5 * (v0 + v1)
  u = np.clip(np.linspace(u0, u0 + wide, VIEW_PX).astype(np.intp), 0, cam.width - 1)
  v = np.clip(np.linspace(middle - VIEW_ABOVE * high, middle + VIEW_BELOW * high, VIEW_PX).astype(np.intp), 0, cam.height - 1)
  return y_plane[v[:, None], u[None, :]].astype(np.float32) / 255.0


def _normal(x: np.ndarray) -> np.ndarray:
  x = x.astype(np.float32)
  return (x - x.mean()) / (x.std(ddof=1) + SOFT)


def _layer(x: np.ndarray, weight: np.ndarray, bias: np.ndarray) -> np.ndarray:
  """3 x 3 convolution with a border of zeros, ReLU, then the largest of each 2 x 2"""
  n, h, w = x.shape
  pad = np.zeros((n, h + 2, w + 2), dtype=np.float32)
  pad[:, 1:-1, 1:-1] = x
  spots = np.lib.stride_tricks.as_strided(pad, (n, 3, 3, h, w), pad.strides[:1] + pad.strides[1:] + pad.strides[1:], writeable=False)
  y = np.maximum(weight.reshape(len(weight), -1) @ spots.reshape(n * 9, h * w) + bias[:, None], 0.0)
  return y.reshape(len(weight), h // 2, 2, w // 2, 2).max(axis=(2, 4))


class LineModel:
  def __init__(self, path: str = WEIGHTS):
    flat = np.load(path, allow_pickle=False)
    if flat.dtype != np.float32 or flat.shape != (sum(int(np.prod(s)) for _, s in SHAPES),) or not np.isfinite(flat).all():
      raise ValueError("line_model.npy is not the expected weights")
    self._w, at = {}, 0
    for name, shape in SHAPES:
      n = int(np.prod(shape))
      self._w[name] = flat[at:at + n].reshape(shape)
      at += n

  def run(self, road: np.ndarray, view: np.ndarray) -> float:
    w = self._w
    a, b = _normal(road)[None], _normal(view)[None]
    for k in ("0", "1", "2"):
      a = _layer(a, w["aw" + k], w["ab" + k])
      b = _layer(b, w["bw" + k], w["bb" + k])
    hidden = np.maximum(w["w1"] @ np.concatenate((a.ravel(), b.ravel())) + w["b1"], 0.0)
    return float((w["w2"] @ hidden + w["b2"])[0])

  def score(self, y_plane: np.ndarray, cam: Camera, hom: np.ndarray, distance: float) -> float:
    return self.run(road_view(y_plane, cam, hom, distance), camera_view(y_plane, cam, hom, distance))
