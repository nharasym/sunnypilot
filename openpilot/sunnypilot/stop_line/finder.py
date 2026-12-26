"""HL-FEAT(stop-line): find painted lines that cross the car's own path in one forward-camera frame.

numpy only: no cereal, no Params, nothing from the camera stack. The same code runs on the comma (stop_lined.py) and on
recorded video on a desk, so what is measured offline is what runs in the car.

One frame, three steps:
1. Geometry. The comma keeps a calibration: the camera's pitch and yaw against the direction of travel and its height above
   the road. With this frame's pitch, every image row below the horizon is one distance ahead on a flat road.
2. Profile. For each such row from X_MIN to X_MAX it reads the brightness at N_ACROSS points across the middle of the car's
   path (HALF_WIDTH to each side) and keeps the ACROSS_PCT percentile. A line painted across the whole path lifts that value;
   a lane line, a turn arrow or one letter of a painted word does not.
3. Bands. Along the distance axis it looks for a thin bright band (BAND_M deep) that stands out from the road just before
   and just after it (GUARD_M on each side). The score is that contrast over a noise estimate.

Every band with a score of SCORE_MIN or more is reported, nearest first, by the distance to its middle. Which band is the
stop line, and whether anything acts on it, is not decided here: this is a sensor.

Evidence (the fork's study of 2026-12-25: 109 logged stop-sign approaches, 526x330 video, open loop, this code replayed
frame by frame with the pitch estimated as it is here): a band with a score of SCORE_LOCK or more was found at 69 of the 80
approaches with paint, first at a median 20 m. Against the same line read from 6.5 to 11 m, the distance was within
-0.23..+0.32 m at 9 to 12 m and -0.95..+0.92 m at 15 to 20 m (8 frames in 10). Beyond 20 m the reading leans FAR (median
+0.4 m at 20 to 25 m, +1.0 m at 25 to 30 m). Known misses: painted words and arrows before the line are reported as bands,
thin or worn lines score low, and without paint there is nothing to find. Full resolution has not been measured yet.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

VERSION = 1   # in every message; raise it with any change to a number or a rule below

# ---- the search area on the road
X_MIN = 6.3           # m ahead of the camera. Nearer, the windscreen shows the dashboard's reflection and then the bonnet
X_MAX = 45.0          # m. One image row is 1 m deep at 40 m at full resolution; nothing was ever found beyond
HALF_WIDTH = 1.0      # m to each side of the camera's own path
N_ACROSS = 21         # brightness samples across the path
MIN_ACROSS = 11       # a row with fewer samples inside the picture is not used
ACROSS_PCT = 30.0     # the percentile kept across the path: 70 % of the path must be bright to lift it
MIN_STEP = 0.05       # m. Image rows nearer together than this are averaged into one cell (full resolution, near field)

# ---- a band
BAND_M = 0.45         # m, the depth looked for (a US stop line is 12 to 24 inches)
GUARD_M = 0.7         # m of road compared on each side, one cell away from the band
MAX_BAND_CELLS = 9
MIN_GUARD_CELLS = 2
MAX_GUARD_CELLS = 24  # only reached by cells under 3 cm, which profile() never makes (its smallest is about 4 cm)
NOISE_FLOOR = 2.0     # grey levels (0..255)
NOISE_REL = 0.06      # of the road's own brightness
PEAK_HALF = 3         # a band is the best score within this many cells to each side
SCORE_MIN = 2.0       # reported from here
SCORE_LOCK = 3.0      # counted as "found" in the study
MAX_BANDS = 8

# ---- pitch of one frame
NOSE_DIVE = 0.0058    # rad of nose dive per m/s2 of braking (0.33 deg; measured on the logged approaches, 5 to 30 m/s)
ACCEL_TAU_S = 0.25    # smoothing of the car's acceleration for the dive estimate
POSE_FRAMES = 3       # the motion estimate's pitch is averaged over this many frames
POSE_GAP_S = 0.16     # a longer pause between two frames' estimates starts the average again (three frames at 20 a second)
POSE_V_LOW = 2.5      # m/s: below, the motion estimate is too noisy and the acceleration decides
POSE_V_HIGH = 4.5     # m/s: above, the motion estimate decides
DIVE_MAX = 0.03       # rad: no dive estimate beyond 1.7 deg either way is believed
PITCH_CALIB, PITCH_POSE, PITCH_ACCEL = 0, 1, 2   # which source decided (the message's enum)

_VIEW_FROM_DEVICE = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])   # view: x right, y down, z forward
_EMPTY = np.zeros((0, 4))


@dataclass(frozen=True)
class Camera:
  """a pinhole camera: focal lengths and centre in pixels, picture size. No lens distortion (under 1 % of a road distance
  for the comma four's narrow camera)."""
  fx: float
  fy: float
  cx: float
  cy: float
  width: int
  height: int

  @staticmethod
  def from_sensor(width: int, height: int, focal: float) -> "Camera":
    return Camera(float(focal), float(focal), width / 2.0, height / 2.0, int(width), int(height))

  def scaled(self, width: int, height: int) -> "Camera":
    """the same camera with its whole picture resized to width x height (the low-resolution video is 526x330 from 1344x760,
    which is not the same factor both ways)."""
    sx, sy = width / self.width, height / self.height
    return Camera(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, int(width), int(height))


def _rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
  cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
  rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
  ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
  rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
  return rz @ ry @ rx


def homography(cam: Camera, roll: float, pitch: float, yaw: float, height: float) -> np.ndarray:
  """picture <- road plane. A road point (x m ahead, y m to the left, on the road under the camera) is at the pixel
  (u, v) = (p0 / p2, p1 / p2) with p = H @ (x, y, 1). The same matrices as openpilot's get_view_frame_from_road_frame."""
  k = np.array([[cam.fx, 0.0, cam.cx], [0.0, cam.fy, cam.cy], [0.0, 0.0, 1.0]])
  device_from_road = _rotation(roll, pitch, yaw) @ np.diag([1.0, -1.0, -1.0])
  extrinsic = np.hstack((_VIEW_FROM_DEVICE @ device_from_road, [[0.0], [height], [0.0]]))
  return k @ extrinsic[:, [0, 1, 3]]


def _row_median(values: np.ndarray) -> np.ndarray:
  """median of each row, NaN entries left out; NaN for a row without numbers."""
  if values.shape[1] == 0:
    return np.full(len(values), np.nan)
  s = np.sort(values, axis=1)                       # NaN sorts last
  count = np.sum(~np.isnan(values), axis=1)
  rows = np.arange(len(s))
  lo = np.maximum(count - 1, 0) // 2
  hi = np.minimum(count // 2, values.shape[1] - 1)
  return np.where(count > 0, 0.5 * (s[rows, lo] + s[rows, hi]), np.nan)


def _row_percentile(values: np.ndarray, pct: float, min_count: int) -> np.ndarray:
  """percentile of each row (numpy's linear rule), NaN entries left out; NaN for a row with fewer than min_count numbers."""
  s = np.sort(values, axis=1)
  count = np.sum(~np.isnan(values), axis=1)
  rows = np.arange(len(s))
  last = np.maximum(count - 1, 0)
  pos = (pct / 100.0) * last
  lo = np.floor(pos).astype(np.intp)
  hi = np.minimum(lo + 1, last)
  frac = pos - lo
  out = s[rows, lo] * (1.0 - frac) + s[rows, hi] * frac
  return np.where(count >= max(min_count, 1), out, np.nan)


def profile(y_plane: np.ndarray, hom: np.ndarray, cam: Camera) -> tuple[np.ndarray, np.ndarray]:
  """(distance m, brightness) of the road cells along the car's path, nearest first. y_plane: the picture's brightness,
  indexed [row, column]; it may be wider than the picture (a camera buffer's stride)."""
  rows = np.arange(cam.height - 1, -1, -1.0)
  den = hom[1, 0] - rows * hom[2, 0]
  safe = np.abs(den) > 1e-9
  x = np.where(safe, (rows * hom[2, 2] - hom[1, 2]) / np.where(safe, den, 1.0), -1.0)
  x = x[(x >= X_MIN) & (x <= X_MAX)]
  if len(x) < 2 or np.any(np.diff(x) <= 0):
    return np.zeros(0), np.zeros(0)
  across = np.linspace(-HALF_WIDTH, HALF_WIDTH, N_ACROSS)
  pts = np.stack((np.repeat(x, N_ACROSS), np.tile(across, len(x)), np.ones(len(x) * N_ACROSS)))
  p = hom @ pts
  u = (p[0] / p[2]).reshape(len(x), N_ACROSS)
  v = (p[1] / p[2]).reshape(len(x), N_ACROSS)
  inside = (u > 1.0) & (u < cam.width - 2.0) & (v > 0.0) & (v < cam.height - 1.0)
  u0 = np.clip(np.floor(u).astype(np.intp), 0, cam.width - 2)
  v0 = np.clip(np.floor(v).astype(np.intp), 0, cam.height - 2)
  fu = np.clip(u - u0, 0.0, 1.0)
  fv = np.clip(v - v0, 0.0, 1.0)
  val = (y_plane[v0, u0] * (1.0 - fu) * (1.0 - fv) + y_plane[v0, u0 + 1] * fu * (1.0 - fv)
         + y_plane[v0 + 1, u0] * (1.0 - fu) * fv + y_plane[v0 + 1, u0 + 1] * fu * fv)
  f = _row_percentile(np.where(inside, val, np.nan), ACROSS_PCT, MIN_ACROSS)
  # rows nearer together than MIN_STEP share a cell
  key = np.floor((x - X_MIN) / MIN_STEP)
  starts = np.concatenate(([0], np.flatnonzero(np.diff(key) != 0) + 1))
  size = np.diff(np.concatenate((starts, [len(x)])))
  cell_x = np.add.reduceat(x, starts) / size
  cell_f = np.add.reduceat(f, starts) / size
  keep = ~np.isnan(cell_f)
  return cell_x[keep], cell_f[keep]


def bands(x: np.ndarray, f: np.ndarray) -> np.ndarray:
  """thin bright bands along the path: rows of (distance m to the band's middle, contrast in grey levels, score, the search
  step m at that distance), nearest first, at most MAX_BANDS (the best scores when there are more)."""
  n = len(x)
  if n < 5:
    return _EMPTY
  r = np.maximum(np.abs(np.gradient(x)), 1e-3)
  t = np.clip(np.rint(BAND_M / r), 1, MAX_BAND_CELLS).astype(np.intp)
  g = np.clip(np.rint(GUARD_M / r), MIN_GUARD_CELLS, MAX_GUARD_CELLS).astype(np.intp)
  i = np.arange(n)
  a0 = i - t // 2
  a1 = a0 + t
  ok = (a0 >= 2) & (a1 + 2 <= n)
  if not ok.any():
    return _EMPTY
  csum = np.concatenate(([0.0], np.cumsum(f)))
  mean = (csum[np.clip(a1, 0, n)] - csum[np.clip(a0, 0, n)]) / t
  k = np.arange(int(g.max()))[None, :]
  far_i = (a1 + 1)[:, None] + k                      # the road just beyond the band, one cell away
  near_i = (a0 - 1 - g)[:, None] + k                 # the road just before it
  in_guard = k < g[:, None]
  far = np.where(in_guard & (far_i < n), f[np.clip(far_i, 0, n - 1)], np.nan)
  near = np.where(in_guard & (near_i >= 0), f[np.clip(near_i, 0, n - 1)], np.nan)
  base = np.maximum(_row_median(far), _row_median(near))
  both = np.concatenate((far, near), axis=1)
  spread = _row_median(np.abs(both - _row_median(both)[:, None]))   # robust: a second painted line in the guard must not hide this one
  contrast = mean - base
  score = contrast / (NOISE_FLOOR + NOISE_REL * base + 1.4826 * spread)
  idx = np.flatnonzero(ok)
  z = np.where(np.isnan(score[idx]), -np.inf, score[idx])
  pad = np.full(PEAK_HALF, -np.inf)
  best = np.lib.stride_tricks.sliding_window_view(np.concatenate((pad, z, pad)), 2 * PEAK_HALF + 1).max(axis=1)
  out = []
  for j in np.flatnonzero((z >= SCORE_MIN) & (z >= best)):
    c = int(idx[j])
    lo, hi = max(0, c - int(t[c])), min(n, c + int(t[c]) + 1)
    w = np.clip(f[lo:hi] - base[c], 0.0, None)
    centre = float((x[lo:hi] * w).sum() / w.sum()) if w.sum() > 0 else float(x[c])
    out.append((centre, float(contrast[c]), float(z[j]), float(r[c])))
  if not out:
    return _EMPTY
  found = np.array(out)
  found = found[np.concatenate(([True], np.abs(np.diff(found[:, 0])) > 1e-9))]   # two cells that score exactly alike are one band
  if len(found) > MAX_BANDS:
    found = found[np.argsort(-found[:, 2], kind="stable")[:MAX_BANDS]]
  return found[np.argsort(found[:, 0], kind="stable")]


def find(y_plane: np.ndarray, cam: Camera, roll: float, pitch: float, yaw: float, height: float) -> np.ndarray:
  """the bands of one frame (see bands()). pitch is this frame's pitch (DivePitch), not the calibration alone."""
  x, f = profile(y_plane, homography(cam, roll, pitch, yaw, height), cam)
  return bands(x, f)


class DivePitch:
  """The camera's pitch for one frame: the calibration plus the nose dive of this moment. The calibration is a slow average
  taken while driving straight, so braking is not in it, and at 20 m half a degree of dive moves a distance by 2.6 m.

  Two estimates of the dive: the driving model's own motion estimate for this frame (the direction the camera travels in,
  against the calibrated direction), good above walking pace; and the car's braking times NOSE_DIVE, used when the car is
  slow or the motion estimate is missing. Between POSE_V_LOW and POSE_V_HIGH they are blended."""

  def __init__(self):
    self._pose: deque = deque(maxlen=POSE_FRAMES)
    self._accel: float | None = None

  def reset(self) -> None:
    self._pose.clear()
    self._accel = None

  def update(self, calib_pitch: float, pose_pitch: float | None, v_ego: float, a_ego: float, dt: float) -> tuple[float, int]:
    """(pitch rad, source). pose_pitch: this frame's pitch of travel against the calibration, or None when there is none.
    dt: s since the last call (call it for every frame of the driving model while looking, also one that is not read).
    A value that is not a finite number counts as missing. The source is PITCH_POSE or PITCH_ACCEL; with nothing to go
    by the dive is zero and the source says PITCH_ACCEL (a car that neither brakes nor accelerates)."""
    if not np.isfinite(calib_pitch):
      raise ValueError("no calibration")
    a = float(a_ego) if np.isfinite(a_ego) else 0.0
    v = float(v_ego) if np.isfinite(v_ego) else 0.0
    if self._accel is None or not (0.0 < dt < 1.0):
      self._accel = a
    else:
      self._accel += (a - self._accel) * min(1.0, dt / ACCEL_TAU_S)
    by_accel = NOSE_DIVE * float(np.clip(-self._accel, -1.0, 4.0))
    if not (0.0 < dt <= POSE_GAP_S):
      self._pose.clear()                    # the first frame, or a pause: an average must not span it
    if pose_pitch is None or not np.isfinite(pose_pitch) or abs(pose_pitch) > DIVE_MAX:
      self._pose.clear()
      weight = 0.0
    else:
      self._pose.append(float(pose_pitch))
      weight = float(np.clip((v - POSE_V_LOW) / (POSE_V_HIGH - POSE_V_LOW), 0.0, 1.0))
    by_pose = float(np.mean(self._pose)) if self._pose else 0.0
    dive = float(np.clip(weight * by_pose + (1.0 - weight) * by_accel, -DIVE_MAX, DIVE_MAX))
    return float(calib_pitch) + dive, (PITCH_POSE if weight >= 0.5 else PITCH_ACCEL)


def pose_pitch(trans_x: float, trans_z: float) -> float | None:
  """the pitch of travel against the calibrated direction, from the motion estimate's velocity (cameraOdometry.trans):
  positive = the camera looks further down than the calibration says (nose dive). None when the car is all but standing."""
  if not (np.isfinite(trans_x) and np.isfinite(trans_z)) or trans_x < 0.3:
    return None
  return float(-np.arctan2(trans_z, trans_x))
