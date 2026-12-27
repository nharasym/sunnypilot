"""HL-FEAT(stop-line): painted roads for the tests. A flat road is drawn into a camera picture through the same geometry the
finder reads it back with, so a test can say "a line 12 m ahead" and check what the finder reports. No recorded video."""
import numpy as np

from openpilot.sunnypilot.stop_line import finder

COMMA_FOUR = finder.Camera.from_sensor(1344, 760, 1141.5)        # the narrow road camera, full resolution
LOW_RES = COMMA_FOUR.scaled(526, 330)                            # the same picture as the low-resolution video
ROLL, PITCH, YAW, HEIGHT = 0.0, 0.058, -0.019, 1.37              # a calibration like the logged one
ROAD, PAINT, SKY = 60.0, 150.0, 120.0


def line(at: float, depth: float = 0.45, left: float = 10.0, right: float = -10.0, level: float = PAINT):
  """a painted bar across the road: its near edge `at` m ahead, from `right` to `left` m (left positive)."""
  return lambda x, y: np.where((x >= at) & (x < at + depth) & (y <= left) & (y >= right), level, np.nan)


def slanted(at: float, slope: float, depth: float = 0.25, left: float = 10.0, right: float = -10.0, level: float = PAINT):
  """a painted bar that crosses the car's path at an angle: its middle is `at` m ahead on the path itself and `slope` m
  farther for every m to the left."""
  return lambda x, y: np.where((np.abs(x - at - slope * y) < depth / 2) & (y <= left) & (y >= right), level, np.nan)


def slanted_step(at: float, slope: float, level: float):
  """the edge of another road surface or of a shadow, crossing the path at an angle."""
  return lambda x, y: np.where(x >= at + slope * y, level, np.nan)


def lane_line(y_at: float, width: float = 0.15):
  return lambda x, y: np.where(np.abs(y - y_at) <= width / 2, PAINT, np.nan)


def step_at(at: float, level: float):
  """the road surface changes brightness from `at` m on (new asphalt, concrete, a shadow's edge)."""
  return lambda x, y: np.where(x >= at, level, np.nan)


def render(cam=COMMA_FOUR, paints=(), roll=ROLL, pitch=PITCH, yaw=YAW, height=HEIGHT, road=ROAD, noise=0.0, seed=0, sub=4,
           stride=None) -> np.ndarray:
  """the picture (uint8, [row, column]) of a flat road with `paints` on it, taken with the camera at this pitch. Each pixel
  is the average of `sub` heights inside it, so a far line thinner than a pixel dims instead of vanishing."""
  inv = np.linalg.inv(finder.homography(cam, roll, pitch, yaw, height))
  u = np.arange(cam.width, dtype=np.float64)[None, :]
  img = np.zeros((cam.height, cam.width))
  for k in range(sub):
    v = (np.arange(cam.height, dtype=np.float64) + (k + 0.5) / sub - 0.5)[:, None]
    w = inv[2, 0] * u + inv[2, 1] * v + inv[2, 2]
    ok = np.abs(w) > 1e-12
    x = np.where(ok, (inv[0, 0] * u + inv[0, 1] * v + inv[0, 2]) / np.where(ok, w, 1.0), -1.0)
    y = np.where(ok, (inv[1, 0] * u + inv[1, 1] * v + inv[1, 2]) / np.where(ok, w, 1.0), 0.0)
    val = np.full(x.shape, road)
    for paint in paints:
      p = paint(x, y)
      val = np.where(np.isnan(p), val, p)
    img += np.where((x > 1.0) & (x < 400.0), val, SKY)
  img /= sub
  if noise:
    img = img + np.random.default_rng(seed).normal(0.0, noise, img.shape)
  out = np.clip(np.rint(img), 0, 255).astype(np.uint8)
  if stride is not None:                           # a camera buffer: rows are `stride` wide, the picture is the left part
    wide = np.full((cam.height + 8, stride), 255, dtype=np.uint8)
    wide[:cam.height, :cam.width] = out
    return wide
  return out


def find(img, cam=COMMA_FOUR, pitch=PITCH, **kw) -> np.ndarray:
  return finder.find(img, cam, kw.get("roll", ROLL), pitch, kw.get("yaw", YAW), kw.get("height", HEIGHT))


def locked(found: np.ndarray) -> np.ndarray:
  return found[found[:, 2] >= finder.SCORE_LOCK]


def reference_bands(x, f, depth=0.30):
  """the band search as it was run in the 2026-12-25 study (one cell at a time, numpy's own median), there with a depth of
  0.45 m and one profile: the oracle for finder.bands(), which does the same in whole-array steps. With one profile for
  each slant, a cell is judged on the one whose band is brightest."""
  slants = np.atleast_2d(f)
  n = len(x)
  r = np.abs(np.gradient(x))
  rows = []
  for i in range(2, n - 2):
    t = int(np.clip(round(depth / r[i]), 1, 9))
    g = max(2, int(round(0.7 / r[i])))
    a0 = i - t // 2
    a1 = a0 + t
    if a0 - 1 < 0 or a1 + 1 > n:
      continue
    k = int(np.argmax([s[a0:a1].mean() for s in slants]))
    f = slants[k]
    far = f[a1 + 1:min(n, a1 + 1 + g)]
    near = f[max(0, a0 - 1 - g):max(0, a0 - 1)]
    if len(far) < 1 or len(near) < 1:
      continue
    base = max(np.median(far), np.median(near))
    both = np.r_[far, near]
    c = f[a0:a1].mean() - base
    rows.append((i, c, c / (2.0 + 0.06 * base + 1.4826 * np.median(np.abs(both - np.median(both)))), base,
                 finder.SLANTS[k] if len(slants) == len(finder.SLANTS) else 0.0, f))
  if not rows:
    return np.zeros((0, 5))
  o = np.array([row[:5] for row in rows])
  out = []
  for j in range(len(o)):
    if o[j, 2] < 2.0 or o[j, 2] < o[max(0, j - 3):min(len(o), j + 4), 2].max():
      continue
    i = int(o[j, 0])
    t = int(np.clip(round(depth / r[i]), 1, 9))
    lo, hi = max(0, i - t), min(n, i + t + 1)
    w = np.clip(rows[j][5][lo:hi] - o[j, 3], 0, None)
    out.append(((x[lo:hi] * w).sum() / w.sum() if w.sum() > 0 else x[i], o[j, 1], o[j, 2], r[i], o[j, 4]))
  return np.array(out).reshape(-1, 5)
