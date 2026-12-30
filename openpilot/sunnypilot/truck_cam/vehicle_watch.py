"""HL-FEAT(truck-cam): follows the vehicles in the two next lanes by radar and gathers, look by look, what the camera model says about each.

numpy and this folder only: no messaging, no Params, so it can be run over logged drives and in tests. Sides are -1 (left) and +1 (right).
Distances are metres ahead of our front bumper, to the end of the vehicle that faces us.
"""
from collections import deque

import numpy as np

from openpilot.sunnypilot.modeld_v2.long_vehicle import MIN_OTHER_SPEED, NEXT_LANE, RADAR_TO_CAMERA, X_IDXS

NEAREST, FARTHEST = 8.0, 70.0  # m: nearer it leaves the picture, farther a truck is only a few dozen camera pixels wide
PER_SIDE = 3                   # vehicles followed in each next lane, nearest first
SAME_PLACE, SAME_SPEED = 2.5, 2.5  # m, m/s: a return this near where a vehicle should be by now is that vehicle
SPEED_SHARE = 0.2              # of a new speed reading that is taken over
FORGET = 1.0                   # s without a return
LOOK_EVERY = 0.35              # s between two looks at one vehicle: pictures a frame apart say the same thing twice
LOOKS = 6                      # the last looks that count
LOOKS_MIN = 4                  # before anything is said
MARGIN = 1.5                   # a truck stays one until its score is this far under the cut


class Vehicle:
  def __init__(self, number: int, side: int, ahead: float, speed: float):
    self.number, self.side, self.ahead, self.speed = number, side, ahead, speed
    self.left = 0.0            # m, the radar's own lateral place, + = left
    self.unseen = 0.0          # s
    self.since_look = np.inf   # s
    self.scores: deque = deque(maxlen=LOOKS)
    self.truck = False

  @property
  def score(self) -> float:
    return sum(self.scores) / len(self.scores) if self.scores else 0.0


class VehicleWatch:
  def __init__(self, cut: float):
    self.cut = cut
    self.vehicles: list[Vehicle] = []
    self._made = 0

  def reset(self) -> None:
    self.vehicles = []

  def follow(self, dt: float, points: np.ndarray, v_ego: float, left_line: np.ndarray, right_line: np.ndarray) -> None:
    """points: (n, 3) of the radar's distance, lateral place (+ = left) and relative speed. The lines of our lane at X_IDXS, + = right."""
    for q in self.vehicles:
      q.ahead += (q.speed - v_ego) * dt
      q.unseen += dt
      q.since_look += dt
    x, speed = points[:, 0], v_ego + points[:, 2]
    lateral = -points[:, 1] - np.interp(x + RADAR_TO_CAMERA, X_IDXS, (left_line + right_line) / 2)
    ok = (np.abs(lateral) > NEXT_LANE[0]) & (np.abs(lateral) < NEXT_LANE[1]) & (speed > MIN_OTHER_SPEED) & (x > NEAREST) & (x < FARTHEST)
    taken = set()
    for i in np.argsort(x):
      if not ok[i]:
        continue
      side = 1 if lateral[i] > 0.0 else -1
      near = [q for q in self.vehicles if q.side == side and abs(q.ahead - x[i]) < SAME_PLACE and abs(q.speed - speed[i]) < SAME_SPEED]
      if any(q.number in taken for q in near):     # another return of a tail that has its place already: not one more vehicle
        continue
      if near:
        q = min(near, key=lambda q: abs(q.ahead - x[i]))
        q.speed += SPEED_SHARE * (float(speed[i]) - q.speed)
      else:
        self._made += 1
        q = Vehicle(self._made, side, float(x[i]), float(speed[i]))
        self.vehicles.append(q)
      taken.add(q.number)
      q.ahead, q.left, q.unseen = float(x[i]), float(points[i, 1]), 0.0
    kept = [q for q in self.vehicles if q.unseen < FORGET and q.ahead < FARTHEST + SAME_PLACE]
    self.vehicles = [q for side in (-1, 1) for q in sorted((q for q in kept if q.side == side), key=lambda q: q.ahead)[:PER_SIDE]]

  def due(self) -> Vehicle | None:
    """the vehicle to look at now: seen by the radar in this very frame, and the one whose last look is longest ago (then the nearest)"""
    waiting = [q for q in self.vehicles if q.unseen == 0.0 and q.since_look >= LOOK_EVERY]
    return min(waiting, key=lambda q: (-min(q.since_look, 1e6), q.ahead), default=None)

  def looked(self, q: Vehicle, score: float | None) -> None:
    """None: too little of it was in the picture. That is a look too, or the same one would be tried on every frame."""
    q.since_look = 0.0
    if score is None:
      return
    q.scores.append(score)
    if len(q.scores) >= LOOKS_MIN:
      q.truck = q.score > (self.cut - MARGIN if q.truck else self.cut)
