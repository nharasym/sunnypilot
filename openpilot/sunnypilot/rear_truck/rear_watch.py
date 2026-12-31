"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-truck): is there a truck in one of the next lanes behind us, how far back, and is it coming up on us?

No radar looks back, so there is nothing to say where to look. The model (truck_cam/truck_model.py with weights of its own) looks at fixed spots
along each next lane instead: nine distances from 42 m to 8 m behind the camera, each spot as large as a truck is there. The spots follow
the path of a real one in the dash cam's picture; that camera sits at the rear window and its picture is NOT mirrored, so our left lane is
on the right of it.

The weights have seen two days, one of them wet, and pictures with water drops painted on, on trucks as often as on everything else: a drop
on the rear window had been taken for a truck. Vans count as "not a truck"; a tall one is still the usual mistake.

A side is only looked at while the driving model sees a lane there. That is what keeps the trucks on the other side of the divider out.
"""
import math
from collections import deque

import numpy as np

LEFT, RIGHT = -1, 1             # as in modeld_v2/long_vehicle.py
VERSION = 2                     # in every message; raise it with new weights, spots or rules
CUT = 2.5                       # score of the best spot from which a look says "truck"
LOOKS, NEEDED = 3, 2            # of the last three looks, about 1.25 s apart
LOOK_MAX_AGE = 6.0              # s
# the picture row a truck's wheels stand on tells how far back it is: lane dashes on ten stretches of road gave 656 to 721, 5 cm off a line
ROW_FAR, METRES = 104.0, 680.0
MIDDLE = 309.0                  # the column our own lane runs to
HEIGHTS = 25.0 * 1.25 ** np.arange(9)       # pixels, a truck's height at the nine distances
VIEW = 0.576                    # half the piece of picture looked at, as a share of the height: as in the training
CAMERA_TO_BUMPER = 1.0          # m
COMING = 0.7                    # of where it was first seen: nearer than this, it is coming up on us. One we have just passed is first seen close by, and
                                # its size in the picture jumps about too much to go by the furthest it has been
FALLEN_BACK = 1.3               # further back than this much of it: no longer
LANE_SEEN = 0.3                 # the driving model's certainty of the next lane's far line, mean of LANE_S
LANE_S = 2.0


def rows() -> np.ndarray:
  return 119.0 + (HEIGHTS - 23.0) / 1.75


def distances() -> np.ndarray:
  """m behind our rear bumper, for each spot"""
  return METRES / (rows() - ROW_FAR) - CAMERA_TO_BUMPER


def boxes(side: int) -> list[tuple[float, float, float, float]]:
  """the spots of one side, far to near: left, top, right, bottom in the picture"""
  out = []
  for height, row in zip(HEIGHTS, rows(), strict=True):
    x = 324.0 + (row - 119.0) * 0.38 + height / 2
    if side == RIGHT:
      x = 2 * MIDDLE - x
    y, half = row - height / 2, height * VIEW
    out.append((x - half, y - half, x + half, y + half))
  return out


class Lanes:
  """is there a lane on this side: the mean of the last LANE_S of the driving model's certainty of its far line"""

  def __init__(self):
    self._seen: deque[tuple[float, float, float]] = deque()

  def reset(self) -> None:
    self._seen.clear()

  def update(self, now: float, left: float, right: float) -> None:
    self._seen.append((now, left if math.isfinite(left) else 0.0, right if math.isfinite(right) else 0.0))
    while now - self._seen[0][0] > LANE_S:
      self._seen.popleft()

  def there(self, side: int) -> bool:
    i = 1 if side == LEFT else 2
    return bool(self._seen) and sum(s[i] for s in self._seen) / len(self._seen) > LANE_SEEN


class SideWatch:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self._looks: deque[tuple[float, float, float]] = deque(maxlen=LOOKS)    # when, best score, m behind
    self._first: float | None = None
    self.score = 0.0
    self.truck = self.coming = False
    self.behind = 0.0

  @property
  def looks(self) -> int:
    return len(self._looks)

  def update(self, now: float, scores: np.ndarray | None) -> None:
    """scores: of the nine spots, far to near. None = there is no lane on this side"""
    if scores is None or not np.isfinite(scores).all():
      return self.reset()
    best = int(np.argmax(scores))
    self.score = float(scores[best])
    self._looks.append((now, self.score, float(distances()[best])))
    while now - self._looks[0][0] > LOOK_MAX_AGE:
      self._looks.popleft()
    said = [m for _, score, m in self._looks if score > CUT]
    self.truck = len(said) >= NEEDED
    if self.truck:
      self.behind = float(np.median(said))
      if self._first is None:
        self._first = self.behind
      self.coming = self.behind < (FALLEN_BACK if self.coming else COMING) * self._first
    else:
      self.coming, self.behind = False, 0.0
      if not said:
        self._first = None
