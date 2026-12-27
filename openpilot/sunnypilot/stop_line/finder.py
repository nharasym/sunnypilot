"""HL-FEAT(stop-line): find painted lines that cross the car's own path in one forward-camera frame.

numpy only: no cereal, no Params, nothing from the camera stack. The same code runs on the comma (stop_lined.py) and on
recorded video on a desk, so what is measured offline is what runs in the car.

One frame, three steps:
1. Geometry. The comma keeps a calibration: the camera's pitch and yaw against the direction of travel and its height above
   the road. With this frame's pitch, every image row below the horizon is one distance ahead on a flat road.
2. Profile. For each such row from X_MIN to X_MAX it reads the brightness at N_ACROSS points across the middle of the car's
   path (HALF_WIDTH to each side) and keeps the ACROSS_PCT percentile. A line painted across the whole path lifts that value;
   a lane line, a turn arrow or one letter of a painted word does not. A line that crosses the path at an angle would be
   spread over several distances, so the same samples are also read along a few SLANTS.
3. Bands. Along the distance axis it looks for a thin bright band (BAND_M deep) that stands out from the road just before
   and just after it (GUARD_M on each side), at every distance on the slant that is brightest there. The score is that
   contrast over a noise estimate.

Every band with a score of SCORE_MIN or more is reported, nearest first, by the distance to its middle on the car's own path and
its slant: a front corner of the car reaches a slanted line before the middle does (0.6 m before, at the most slanted one seen).
Which band is the stop line, and whether anything acts on it, is not decided here: this is a sensor.

Evidence (109 logged stop-sign approaches, 526x330 video, open loop, this code replayed frame by frame with the pitch
estimated as it is here): a band with a score of SCORE_LOCK or more was found at 73 of the 80 approaches with paint (69
before version 2, which added the slants and a thinner band), first at a median 20 m, and at 1 of the 27 without. Against the
same line read from 6.5 to 11 m, the distance was within -0.24..+0.31 m at 9 to 12 m and -1.2..+0.9 m at 15 to 20 m (8 frames
in 10). Beyond 20 m the reading leans FAR (median +0.4 m at 20 to 25 m, +1.0 m at 25 to 30 m). At full resolution (video of
the first two drives with it, 2026-12-26): the painted lines at all 7 stop signs that had any, thin slanted crosswalk lines
at two of them, which version 1 did not find or lost from 12 m in.

What is reported and is not the line to stop at: turn arrows and painted words, the second line of a crosswalk, the lane
lines of the cross street and, while turning or parking, kerbs and once a parked truck's grille. A line at more than about
35 degrees, and worn or dim paint, can still be missed.

Version 3 added the slants beyond 0.3 and the slant in the result. At 38 traffic lights (526x330 video, first in line, going
straight) it held a line at the same 30 as version 2, read no nearer at any distance. Their angles: median 6 degrees, 4 of 30
over 17, one at 33. From the slants read 7 to 14 m out, the place where the first front corner meets the line was off by a
median 0.05 m, at worst 0.19 m (0.33 m with version 2's slants).
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

VERSION = 3   # in every message; raise it with any change to a number or a rule below

# ---- the search area on the road
X_MIN = 6.3           # m ahead of the camera. Nearer, the windscreen shows the dashboard's reflection and then the bonnet
X_MAX = 45.0          # m. One image row is 1 m deep at 40 m at full resolution; nothing was ever found beyond
HALF_WIDTH = 1.0      # m to each side of the camera's own path
N_ACROSS = 21         # brightness samples across the path
MIN_ACROSS = 11       # a row with fewer samples inside the picture is not used
ACROSS_PCT = 30.0     # the percentile kept across the path: 70 % of the path must be bright to lift it
MIN_STEP = 0.05       # m. Image rows nearer together than this are averaged into one cell (full resolution, near field)
SLANTS = (0.0, -0.6, -0.45, -0.3, -0.15, 0.15, 0.3, 0.45, 0.6)   # m farther away per m to the left: straight across first, then
                                                                 # up to 31 degrees each way

# ---- a band
BAND_M = 0.30         # m, the depth looked for: a crosswalk line is 6 to 12 inches deep, a US stop line 12 to 24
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
_EMPTY = np.zeros((0, 5))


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


def _slanted(val: np.ndarray, x: np.ndarray, across: np.ndarray, hom: np.ndarray, first_row: float) -> np.ndarray:
  """the profile along every slant but the straight one: [len(SLANTS) - 1, rows of val]. val holds the road's brightness at
  the distances x (one image row each, from first_row up the picture) and the positions `across`. Along a slant the sample
  y m to the left belongs to the distance x + slant * y; it is read from val between the two rows that distance lies
  between, so the picture is sampled only once. NaN where a sample is missing."""
  val = val.astype(np.float32)                       # single precision: four times the samples of the straight profile
  h = hom.astype(np.float32)
  want = (x[None, :, None] + np.array(SLANTS[1:])[:, None, None] * across[None, None, :]).astype(np.float32)
  at = np.float32(first_row) - (h[1, 0] * want + h[1, 2]) / (h[2, 0] * want + h[2, 2])     # rows up from first_row
  lo = np.clip(at.astype(np.int32), 0, len(x) - 2)
  frac = at - lo.astype(np.float32)
  frac[(at < 0.0) | (at > len(x) - 1.0)] = np.nan
  cell = lo * len(across) + np.arange(len(across), dtype=np.int32)
  near = val.take(cell)
  s = np.sort(near + (val.take(cell + len(across)) - near) * frac, axis=2)       # NaN sorts last
  return np.where(np.isnan(s[:, :, -1]), np.nan, s[:, :, int(ACROSS_PCT / 100.0 * (len(across) - 1))])


def profile(y_plane: np.ndarray, hom: np.ndarray, cam: Camera) -> tuple[np.ndarray, np.ndarray]:
  """(distance m, brightness) of the road cells along the car's path, nearest first; the brightness has one row for each of
  SLANTS. y_plane: the picture's brightness, indexed [row, column]; it may be wider than the picture (a camera buffer's
  stride). Distances are those on the car's own path, also for a slant."""
  rows = np.arange(cam.height - 1, -1, -1.0)
  den = hom[1, 0] - rows * hom[2, 0]
  safe = np.abs(den) > 1e-9
  x = np.where(safe, (rows * hom[2, 2] - hom[1, 2]) / np.where(safe, den, 1.0), -1.0)
  used = (x >= X_MIN) & (x <= X_MAX)
  x = x[used]
  if len(x) < 2 or np.any(np.diff(x) <= 0):
    return np.zeros(0), np.zeros((len(SLANTS), 0))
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
  at = v0 * y_plane.shape[1] + u0
  below = at + y_plane.shape[1]
  val = (y_plane.take(at) * (1.0 - fu) * (1.0 - fv) + y_plane.take(at + 1) * fu * (1.0 - fv)
         + y_plane.take(below) * (1.0 - fu) * fv + y_plane.take(below + 1) * fu * fv)
  val[~inside] = np.nan
  f = np.vstack((_row_percentile(val, ACROSS_PCT, MIN_ACROSS), _slanted(val, x, across, hom, rows[used][0])))
  # rows nearer together than MIN_STEP share a cell
  key = np.floor((x - X_MIN) / MIN_STEP)
  starts = np.concatenate(([0], np.flatnonzero(np.diff(key) != 0) + 1))
  size = np.diff(np.concatenate((starts, [len(x)])))
  cell_x = np.add.reduceat(x, starts) / size
  cell_f = np.add.reduceat(f, starts, axis=1) / size
  cell_f = np.where(np.isnan(cell_f), cell_f[0], cell_f)      # a slant that could not be read there says what the straight one says
  keep = ~np.isnan(cell_f[0])
  return cell_x[keep], cell_f[:, keep]


def bands(x: np.ndarray, f: np.ndarray) -> np.ndarray:
  """thin bright bands along the path: rows of (distance m to the band's middle, contrast in grey levels, score, the search
  step m at that distance, slant), nearest first, at most MAX_BANDS (the best scores when there are more). f: one profile, or one
  row for each slant (straight first). Each cell is judged on the slant whose band is brightest there, the road around it
  read along the same slant. The slant reported is that one of SLANTS (0 for one profile): m farther away per m to the left, so the
  band meets the road y m to the left of the path at distance + slant * y, and a negative one is nearest on the left."""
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
  f = np.atleast_2d(f)
  csum = np.concatenate((np.zeros((len(f), 1)), np.cumsum(f, axis=1)), axis=1)
  means = (csum[:, np.clip(a1, 0, n)] - csum[:, np.clip(a0, 0, n)]) / t
  slant = np.argmax(means, axis=0)                   # where two are equal the straight one: it comes first
  mean = means[slant, i]
  own = (slant * n)[:, None]                         # where the cell's slant starts in f, read as one row
  k = np.arange(int(g.max()))[None, :]
  far_i = (a1 + 1)[:, None] + k                      # the road just beyond the band, one cell away
  near_i = (a0 - 1 - g)[:, None] + k                 # the road just before it
  in_guard = k < g[:, None]
  far = np.where(in_guard & (far_i < n), f.take(own + np.clip(far_i, 0, n - 1)), np.nan)
  near = np.where(in_guard & (near_i >= 0), f.take(own + np.clip(near_i, 0, n - 1)), np.nan)
  base = np.maximum(_row_median(far), _row_median(near))
  contrast = mean - base
  score = contrast / (NOISE_FLOOR + NOISE_REL * base)
  c = np.flatnonzero(score >= SCORE_MIN)             # the spread can only lower a score: the other cells are out already
  both = np.concatenate((far[c], near[c]), axis=1)
  spread = _row_median(np.abs(both - _row_median(both)[:, None]))   # robust: a second painted line in the guard must not hide this one
  score[c] = contrast[c] / (NOISE_FLOOR + NOISE_REL * base[c] + 1.4826 * spread)
  idx = np.flatnonzero(ok)
  z = np.where(np.isnan(score[idx]), -np.inf, score[idx])
  pad = np.full(PEAK_HALF, -np.inf)
  best = np.lib.stride_tricks.sliding_window_view(np.concatenate((pad, z, pad)), 2 * PEAK_HALF + 1).max(axis=1)
  slopes = SLANTS if len(f) == len(SLANTS) else (0.0,) * len(f)
  out = []
  for j in np.flatnonzero((z >= SCORE_MIN) & (z >= best)):
    c = int(idx[j])
    lo, hi = max(0, c - int(t[c])), min(n, c + int(t[c]) + 1)
    w = np.clip(f[slant[c], lo:hi] - base[c], 0.0, None)
    centre = float((x[lo:hi] * w).sum() / w.sum()) if w.sum() > 0 else float(x[c])
    out.append((centre, float(contrast[c]), float(z[j]), float(r[c]), slopes[slant[c]]))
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
