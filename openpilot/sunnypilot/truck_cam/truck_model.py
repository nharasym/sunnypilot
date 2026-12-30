"""HL-FEAT(truck-cam): a small trained model that says whether the vehicle at a spot in the road camera's picture is a truck.

The radar knows early that something is in the next lane and where, but from behind the back of a trailer looks like the back of a car to it: it
knows a truck only by its length, close up. The camera sees the difference from far away. So the radar gives the spot, this model looks at the
picture there, 5 m wide and from just under the road to 4.6 m above it, and gives a score: above CUT, over several looks, it is a truck. Buses,
box trucks and motorhomes count as trucks. It finds nothing by itself.

numpy only, on the processor: nothing on the eGPU or on the comma's graphics chip. truck_model.npy holds the weights in the order of SHAPES,
float32.

Trained 2026-12-29 on 1229 radar tracks of vehicles in 17 drives (labelled by eye: 526 trucks, 52 buses, box trucks, motorhomes and small
trucks or pickups with a big trailer, 651 cars, vans and pickups alone), in low resolution and most of them again in full resolution, which is what
the comma sees; every other picture mirrored. These weights saw all of it. Copies trained the same way, judged on drives they had not seen: over
110 minutes with other traffic beside the car, Truck Room had the car over 20 ft or more before the truck on 44 of 49 passes (22 of 43 by radar
alone), kept all 44 moves of the radar, and moved over for 3 cars or vans. White vans are its usual mistake; flatbeds, trailers behind pickups and
buses at night its usual misses.
"""
import os

import numpy as np

from openpilot.sunnypilot.stop_line.finder import Camera

VERSION = 1            # in every message; raise it with any new truck_model.npy
CUT = 0.5              # the mean score of the last looks from which it is a truck
WEIGHTS = os.path.join(os.path.dirname(__file__), "truck_model.npy")

VIEW_PX = 64
FINE = 2               # samples per pixel each way, averaged: near vehicles are many camera pixels wide
HALF_WIDTH = 2.5       # m to each side of the radar's spot
TOP, BELOW = 4.6, 0.8  # m above and below the road
RADAR_TO_CAMERA = 1.52  # m, as in radard: the camera's distances start at the camera, the radar's at the bumper
MIN_SEEN = 0.7         # of the view's width that must lie in the picture
SOFT = 0.04

CHANNELS = (1, 12, 20, 28, 32)
HIDDEN = 24
SHAPES = tuple((n, s) for k in range(4) for n, s in ((f"w{k}", (CHANNELS[k + 1], CHANNELS[k], 3, 3)), (f"b{k}", (CHANNELS[k + 1],)))) + (
  ("f1", (HIDDEN, CHANNELS[4] * 16)), ("g1", (HIDDEN,)), ("f2", (1, HIDDEN)), ("g2", (1,)))


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
  """device from road frame (x forward, y right, z down), as orientation.rot_from_euler"""
  cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
  return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                   [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                   [-sp, sr * cp, cr * cp]])


def view_box(cam: Camera, rot: np.ndarray, height: float, x: float, left: float) -> tuple[float, float, float, float]:
  """the view's edges in the picture (left, top, right, bottom, in pixels) for the radar's spot: x m ahead of the bumper, left m to the left"""
  a = rot @ np.array([x + RADAR_TO_CAMERA, -left - HALF_WIDTH, height - TOP])
  b = rot @ np.array([x + RADAR_TO_CAMERA, -left + HALF_WIDTH, height + BELOW])
  return (cam.fx * a[1] / a[0] + cam.cx, cam.fy * a[2] / a[0] + cam.cy, cam.fx * b[1] / b[0] + cam.cx, cam.fy * b[2] / b[0] + cam.cy)


def view(y_plane: np.ndarray, cam: Camera, box: tuple[float, float, float, float]) -> np.ndarray | None:
  """the picture in the box, [64, 64] in 0..1, black where the camera's picture ends; None when too little of it is in the picture"""
  u0, v0, u1, v1 = box
  if not (u1 - u0 > 4.0 and v1 - v0 > 4.0) or min(u1, cam.width) - max(u0, 0.0) < MIN_SEEN * (u1 - u0):
    return None
  n = VIEW_PX * FINE
  u = u0 + (np.arange(n) + 0.5) * (u1 - u0) / n - 0.5
  v = v0 + (np.arange(n) + 0.5) * (v1 - v0) / n - 0.5
  inside = ((v >= 0.0) & (v <= cam.height - 1))[:, None] & ((u >= 0.0) & (u <= cam.width - 1))[None, :]
  ui, vi = np.clip(u.astype(np.intp), 0, cam.width - 2), np.clip(v.astype(np.intp), 0, cam.height - 2)
  fu, fv = np.clip(u - ui, 0.0, 1.0)[None, :], np.clip(v - vi, 0.0, 1.0)[:, None]
  part = y_plane[vi[0]:vi[-1] + 2]
  r, c = (vi - vi[0])[:, None], ui[None, :]
  fine = ((part[r, c] * (1.0 - fu) + part[r, c + 1] * fu) * (1.0 - fv) + (part[r + 1, c] * (1.0 - fu) + part[r + 1, c + 1] * fu) * fv) * inside
  return (fine.reshape(VIEW_PX, FINE, VIEW_PX, FINE).mean(axis=(1, 3)) / 255.0).astype(np.float32)


def _layer(x: np.ndarray, weight: np.ndarray, bias: np.ndarray) -> np.ndarray:
  """3 x 3 convolution with a border of zeros, ReLU, then the largest of each 2 x 2 (as in stop_line/line_model.py)"""
  n, h, w = x.shape
  pad = np.zeros((n, h + 2, w + 2), dtype=np.float32)
  pad[:, 1:-1, 1:-1] = x
  spots = np.lib.stride_tricks.as_strided(pad, (n, 3, 3, h, w), pad.strides[:1] + pad.strides[1:] + pad.strides[1:], writeable=False)
  y = np.maximum(weight.reshape(len(weight), -1) @ spots.reshape(n * 9, h * w) + bias[:, None], 0.0)
  return y.reshape(len(weight), h // 2, 2, w // 2, 2).max(axis=(2, 4))


class TruckModel:
  def __init__(self, path: str = WEIGHTS):
    flat = np.load(path, allow_pickle=False)
    if flat.dtype != np.float32 or flat.shape != (sum(int(np.prod(s)) for _, s in SHAPES),) or not np.isfinite(flat).all():
      raise ValueError("truck_model.npy is not the expected weights")
    self._w, at = {}, 0
    for name, shape in SHAPES:
      n = int(np.prod(shape))
      self._w[name] = flat[at:at + n].reshape(shape)
      at += n

  def run(self, picture: np.ndarray) -> float:
    w = self._w
    x = picture.astype(np.float32)
    x = ((x - x.mean()) / (x.std(ddof=1) + SOFT))[None]
    for k in range(4):
      x = _layer(x, w[f"w{k}"], w[f"b{k}"])
    hidden = np.maximum(w["f1"] @ x.ravel() + w["g1"], 0.0)
    return float((w["f2"] @ hidden + w["g2"])[0])

  def score(self, picture: np.ndarray) -> float:
    """The mean over the picture and its mirror image. Nearly every truck in the training drives was on our right: this way one on our left
    gets the very same answer."""
    return 0.5 * (self.run(picture) + self.run(picture[:, ::-1]))
