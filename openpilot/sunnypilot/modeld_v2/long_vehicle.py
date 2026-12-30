"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(truck-room): finds a long vehicle (a semi) in the lane next to ours from the car's forward radar.
# HL-FEAT(truck-cam): or takes the road camera's word for it (truck_cam/), which comes much sooner; where it is stays the radar's.
# A car gives returns at one spot, its tail. A semi gives returns at one speed spread along its body, so a spread of more than MIN_SPAN
# means a long vehicle. The radar looks forward: the tail leaves its view 8 to 10 m ahead of our bumper, the front of the truck stays in
# view for longer, and beside the cab there is nothing. So the tail is carried on by the truck's own speed, and put right by whatever
# part of the body is still in view.
# Sides are -1 (left) and +1 (right), the model's lateral sign. Distances are metres ahead of our front bumper.
import numpy as np

from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X_IDXS = np.array(ModelConstants.X_IDXS)
LEFT, RIGHT = -1, 1
RADAR_TO_CAMERA = 1.52  # m, as in radard: the model's x starts at the camera, the radar's at the bumper
NEXT_LANE = (1.9, 5.3)  # m from the middle of our lane to a return that belongs to the next one
MAX_RANGE = 45.0  # m
MIN_OTHER_SPEED = 12.0  # m/s over the ground: drops barriers, signs and oncoming traffic
SAME_SPEED = 1.5  # m/s: returns of one body
MIN_SPAN = 9.0  # m: longer than any car or pickup
BODY = 22.0  # m: the longest single vehicle looked for; returns further ahead of the tail are somebody else
MIN_BODY = 16.0  # m: a long vehicle is taken to be at least this long when judging whether its front is behind us
# Two cars in a row at one speed look like a long body with an empty stretch in it. Up to MAX_HOLE is taken as one body. Many semis show only
# their tail and their cab, up to MAX_HOLE_SIDE apart; that counts when the front part is SIDE_VIEW nearer to our lane than the tail: past the
# tail the radar sees the side of a truck, but the middle of a car ahead of a car. (Six logged highway drives: 97 found, 1 of them a pair of cars.)
MAX_HOLE = 9.0  # m
MAX_HOLE_SIDE = 14.0  # m
SIDE_VIEW = 0.3  # m
TAIL_VIEW = (9.0, 25.0)  # m: nearer, the tail is leaving the radar's view; further, the bend of the lane blurs its lateral place
BIN = 1.0  # m
CONFIRM = 6  # frames with the spread (0.3 s)
CONFIRM_RANGE = 30.0  # m: tail no further ahead than this when the spread is counted
TAIL_JUMP = 2.5  # m: a nearest return this much ahead of the carried tail is another part of the body
OUR_LENGTH = 5.0  # m
FORGET = 1.0  # s without a return: a vehicle not found to be long is dropped
FORGET_LONG = 5.0  # s without a return: a long one is dropped where the radar should see it, or once the blind spot light has gone out,
FORGET_BESIDE = 12.0  # s: or after this with its tail nearer than BESIDE. The radar sees little of a truck there, and the light says nothing
# when it stays off: on nine logged drives it never came on for 57 of the 87 trucks we went past. (5 s let go of 6 trucks still beside us.)
FORGET_LIT = 15.0  # s: or after this when the light says something is still beside us
BESIDE = 5.0  # m ahead of our bumper
LIGHT_GAP = 2.0  # s: the light may blink off this long
CAMERA_NEAR = 10.5  # m: nearer than this its silence means nothing: it speaks of nothing nearer than 8 m (vehicle_watch.NEAREST), and a carried
# tail may be 2.5 m off
CAMERA_SILENT = 2.0  # s without a word about a vehicle further off than that: its answer is dropped
CAMERA_PLACE, CAMERA_SPEED = 4.0, 3.0  # m, m/s: a vehicle the camera program speaks of, this near the one followed here, is the same one
ALONE = 5.0  # s with the tail in view and nothing ahead of it: whatever was long has gone, this is a car
# Beside us, between the blind spot light and the radar's view, nothing sees a vehicle: anything seen on a side is taken to be there for BUSY.
# (Logged: 9 of 10 vehicles that came past showed up on the radar within 8 s of the light going out.)
BUSY = 10.0  # s
STEADY = 4  # frames of returns that make a vehicle on a side
# A semi reflects off a barrier on our other side: returns there close to our nose at the truck's own speed, up to 17 frames on the logged drives.
# A real vehicle there was seen on its way in, by the light or further ahead, so it is remembered without them.
STEADY_REFLECTION = 30  # frames
REFLECTION_RANGE = 9.0  # m
SIDE_RANGE = 25.0  # m ahead: a vehicle nearer than this counts as beside us
REFLECTS = 15.0  # m ahead: a truck that only the camera knows sends no reflections to our other side from further away than this
ONCOMING_SPEED = -10.0  # m/s over the ground
ONCOMING_RANGE = 80.0  # m


class SideTrack:
  """The nearest vehicle in one next lane."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.rear: float | None = None
    self.speed = 0.0
    self.unseen = 0.0
    self.unlit = np.inf
    self._new_body()

  def _new_body(self) -> None:
    self.found = False
    self.camera = False  # HL-FEAT(truck-cam): the camera says it is a truck
    self.silent = 0.0  # s since it last said anything about this one
    self.count, self.length, self.alone = 0, 0.0, 0.0
    self.body = np.zeros(int(BODY / BIN) + 1, dtype=bool)  # where along the body there has been a return
    self.tail_at = np.zeros(2)  # sum and number of the lateral places seen: of the tail,
    self.front_at = np.zeros(2)  # and of what is more than MIN_SPAN ahead of it

  @property
  def front(self) -> float:
    return -np.inf if self.rear is None else self.rear + min(max(self.length, MIN_BODY), BODY)

  def hole(self) -> float:
    """The longest stretch of the body, from the tail to the furthest return, that never gave a return."""
    hits = np.flatnonzero(self.body)
    return float(np.diff(hits).max() * BIN) if len(hits) > 1 else np.inf

  def one_body(self) -> bool:
    hole = self.hole()
    if hole <= MAX_HOLE:
      return True
    if hole > MAX_HOLE_SIDE or not self.tail_at[1] or not self.front_at[1]:
      return False
    return bool(self.tail_at[0] / self.tail_at[1] - self.front_at[0] / self.front_at[1] >= SIDE_VIEW)

  def _forget(self) -> float:
    """How long this one is kept without a return."""
    if not self.found:
      return FORGET
    if self.rear < 0.0 and self.unlit < LIGHT_GAP:
      return FORGET_LIT
    went_out = LIGHT_GAP <= self.unlit < self.unseen  # it was on since the last return, and is off now
    return FORGET_BESIDE if self.rear < BESIDE and not went_out else FORGET_LONG

  def update(self, dt: float, v_ego: float, x: np.ndarray, speed: np.ndarray, lateral: np.ndarray, blind_spot: bool,
             camera: tuple[tuple[float, float, bool], ...] | None = None) -> None:
    """x, speed over the ground and lateral (metres from the middle of our lane, always positive) of the returns in this next lane.
    camera: (distance, speed, is it a truck) of the vehicles in it that the camera has an answer for; None = the camera is switched off."""
    if self.rear is not None:
      self.rear += (self.speed - v_ego) * dt
      self.unseen += dt
      self.unlit = 0.0 if blind_spot else self.unlit + dt
    if len(x) and self.rear is None:
      i = int(np.argmin(x))
      self.rear, self.speed = float(x[i]), float(speed[i])

    if self.rear is None:
      return
    ours = (np.abs(speed - self.speed) < SAME_SPEED) & (x < self.rear + BODY + TAIL_JUMP)
    if ours.any():
      order = np.argsort(x[ours])
      x, lateral = x[ours][order], lateral[ours][order]
      self.speed += 0.1 * (float(np.median(speed[ours])) - self.speed)
      if x[0] < self.rear + TAIL_JUMP:
        if x[0] < self.rear - TAIL_JUMP:  # something nearer than the tail we knew: it is the tail now, start over
          self._new_body()
        self.rear = float(min(x[0], self.rear + 0.3))
      elif self.found and x[-1] > self.rear + BODY:  # the carried tail has slipped back too far for the part in view
        self.rear = float(x[-1] - BODY)
      along = x[(x >= self.rear) & (x <= self.rear + BODY)] - self.rear
      if len(along):
        self.unseen = 0.0
        self.body[0] = True
        self.body[(along / BIN).astype(int)] = True
        tail, front = np.abs(x - self.rear) < TAIL_JUMP, (x - self.rear > MIN_SPAN) & (x - self.rear <= BODY)
        if TAIL_VIEW[0] < self.rear < TAIL_VIEW[1]:
          self.tail_at += lateral[tail].sum(), tail.sum()
        if self.rear < TAIL_VIEW[1]:
          self.front_at += lateral[front].sum(), front.sum()
        if along[-1] > MIN_SPAN and self.rear < CONFIRM_RANGE:
          self.count += 1
          self.length = max(self.length, float(along[-1]))
        if along[-1] > MIN_SPAN:
          self.alone = 0.0
        elif TAIL_VIEW[0] < self.rear < TAIL_VIEW[1] and not self.camera:
          self.alone += dt
          if self.alone > ALONE:
            self._new_body()
    radar_says = self.count >= CONFIRM and self.one_body()
    said = next((truck for ahead, over_ground, truck in camera or () if abs(ahead - self.rear) < CAMERA_PLACE and abs(over_ground - self.speed) < CAMERA_SPEED), None)
    self.silent = 0.0 if said is not None or self.rear < CAMERA_NEAR else self.silent + dt
    if said is None:  # HL-FEAT(truck-cam): no word is not a no beside us, out of the camera's view. Further off, or switched off, it is
      said = self.camera and camera is not None and self.silent < CAMERA_SILENT
    if self.camera and not said:
      self.found = False  # unless the radar knows it too, below
    self.camera = said
    if radar_says or self.camera:
      self.found = True

    if self.unseen > self._forget() or self.front < -OUR_LENGTH or self.rear > MAX_RANGE:
      self.reset()


class LongVehicleFinder:
  def __init__(self):
    self.sides = {LEFT: SideTrack(), RIGHT: SideTrack()}
    self.occupied = {LEFT: False, RIGHT: False}  # a vehicle in that lane: beside us, a little ahead of us, or oncoming
    self.busy = {LEFT: 0.0, RIGHT: 0.0}  # s left of BUSY
    self.steady = {LEFT: 0, RIGHT: 0}

  def reset(self) -> None:
    self.__init__()

  def update(self, dt: float, points: np.ndarray, v_ego: float, left_line: np.ndarray, right_line: np.ndarray, blind_spot: dict[int, bool],
             camera: tuple[tuple[int, float, float, bool], ...] | None = None) -> None:
    """points: (n, 3) of the radar's distance, lateral place (+ = left, as the radar has it) and relative speed.
    left_line, right_line: our lane's lines at X_IDXS, + = right. camera: (side, distance, speed, is it a truck), as camera_trucks gives them;
    None = switched off."""
    x, speed = points[:, 0], v_ego + points[:, 2]
    lateral = -points[:, 1] - np.interp(x + RADAR_TO_CAMERA, X_IDXS, (left_line + right_line) / 2)
    moving = (speed > MIN_OTHER_SPEED) & (x < MAX_RANGE)
    for side, track in self.sides.items():
      k = moving & (lateral * side > NEXT_LANE[0]) & (lateral * side < NEXT_LANE[1])
      track.update(dt, v_ego, x[k], speed[k], lateral[k] * side, blind_spot[side], None if camera is None else tuple(c[1:] for c in camera if c[0] == side))
    for side, track in self.sides.items():
      self._look(dt, side, x, speed, lateral * side, blind_spot[side])
      self.occupied[side] = self.busy[side] > 0.0 or self.close(side)

  def close(self, side: int, within: float = SIDE_RANGE) -> bool:
    """HL-FEAT(truck-cam): a truck on this side that matters to a car about to move toward it. The radar knows one only when it is near; the
    camera already does when it is far ahead."""
    track = self.sides[side]
    return track.found and (not track.camera or track.rear < within)

  def _look(self, dt: float, side: int, x: np.ndarray, speed: np.ndarray, lateral: np.ndarray, blind_spot: bool) -> None:
    """Is there anything on this side, for a car that is about to move toward it. Stopped vehicles are not seen: a barrier looks the same."""
    lane = (lateral > NEXT_LANE[0]) & (lateral < NEXT_LANE[1])
    near = lane & (speed > MIN_OTHER_SPEED) & (x < SIDE_RANGE)
    oncoming = lane & (speed < ONCOMING_SPEED) & (x < ONCOMING_RANGE)
    needed = STEADY
    other = self.sides[-side]
    if near.any() and not oncoming.any() and self.close(-side, REFLECTS) and (np.abs(speed[near] - other.speed) < SAME_SPEED).all() and (x[near] < REFLECTION_RANGE).all():
      needed = STEADY_REFLECTION
    self.steady[side] = min(self.steady[side] + 1, STEADY_REFLECTION) if near.any() or oncoming.any() else max(self.steady[side] - 1, 0)
    if blind_spot or ((near.any() or oncoming.any()) and self.steady[side] >= needed):
      self.busy[side] = BUSY
    else:
      self.busy[side] = max(0.0, self.busy[side] - dt)
