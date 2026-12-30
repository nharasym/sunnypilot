"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(truck-room): beside a semi, Blendful stops centring and keeps the car in a band on the far side of the lane middle instead.
# This module decides whether there is a truck to make room for and hands Blendful the band; long_vehicle.py finds the truck. Inside the
# band Blendful does not pull, so the driving model picks the spot. Any doubt gives the band (0, 0), which is Blendful as it always was.
# Lateral values are + = right, as in the model.
from enum import IntEnum

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.modeld_v2.long_vehicle import LEFT, RIGHT, X_IDXS, LongVehicleFinder

NO_BAND = (0.0, 0.0)
NO_POINTS = np.zeros((0, 3))
# The car should sit 0.15 to 0.25 m (6 to 10 in) from the lane middle. The driving model pulls back toward its own spot about as hard as
# Blendful pushes, so a car the model wants in the middle settles short of the inner edge: 0.18 m is what holds it at 0.15 (truck_room sim).
NEAR, FAR = 0.18, 0.25  # m
HALF_WIDTH = 0.97  # m, half our body
MIN_GAP = 0.45  # m kept between our body and the far line
MIN_ROOM = 0.05  # m: less than this to give is not worth moving for
START = 15.0  # m: the truck's tail this far ahead of our bumper starts the move
START_CAMERA = 25.0  # m: HL-FEAT(truck-cam): the same for one the camera knows, so that the car is over before it is beside the truck,
STAY_CAMERA = 28.0  # m: and this far once it has begun: following a truck at 25 m is no reason to go to and fro
SPEED_ON, SPEED_OFF = 20.1, 18.8  # m/s (45 and 42 mph)
MAX_LAT_ACCEL = 1.5  # m/s^2
RADAR_MAX_AGE = 0.5  # s
CAMERA_MAX_AGE = 0.5  # s
REAR_MAX_AGE = 3.0  # s: HL-FEAT(rear-truck): a message comes about once a second
START_BEHIND = 30.0  # m: a truck coming up on us, this far behind our rear bumper, starts the move. Its picture is 2 to 3 s old by then
REAR_HOLD = 8.0  # s after the last word of it: beside us the rear camera no longer sees it, and the radar not yet
REAR_LIGHT = 3.0  # s more for as long as the blind spot light says something is there,
REAR_NEW = 3.0  # s: a move only begins on a word no older than this; one that has begun is held as above
REAR_LIT_MAX = 60.0  # s: but no longer than this without a word of the truck itself
CAMERA_LOOKS = 4  # HL-FEAT(truck-cam): before this many looks at a vehicle there is no answer yet (vehicle_watch.LOOKS_MIN)
MOVE_OVER, MOVE_BACK, MOVE_BACK_SOON = 1 / 2.0, 1 / 3.0, 1.0  # share of the band per second
AGAINST_LANE, AGAINST_CAR = 0.20, 0.35  # m: the plan this far onto the truck's side of the lane middle, or this far from the car toward it
AGAINST_FRAMES = 3
CALM_FRAMES = 20  # HL-FEAT(truck-cam): 1 s of plans that do not ends a pause; nearer to the truck than START it is no pause but the end
TRUCK_GONE = 3.0  # s without this side's truck: the next one found there is another truck
LANE_JUMP = 1.5  # m in one frame: the lane lines are another lane's now


class Reason(IntEnum):
  """Why there is no band, or that there is one. Equal to custom.ModelDataV2SP.TruckRoom.Reason (pinned by test_truck_room)."""
  noTruck = 0
  active = 1
  switchedOff = 2
  noRadar = 3
  notSteering = 4
  tooSlow = 5
  laneChange = 6
  otherSide = 7
  laneLines = 8
  curve = 9
  narrowLane = 10
  modelAgainst = 11
  fault = 12


SOON = (Reason.laneChange, Reason.otherSide, Reason.modelAgainst)


class ComingTrack:
  """HL-FEAT(rear-truck): a truck that came up from behind on one side, from the rear camera's word until it has gone past or fallen back"""

  def __init__(self):
    self.left, self.silent = 0.0, 0.0

  @property
  def here(self) -> bool:
    return self.left > 0.0

  def update(self, dt: float, said: bool, blind_spot: bool) -> None:
    if said:
      self.left, self.silent = REAR_HOLD, 0.0
      return
    self.silent += dt
    self.left = max(0.0, self.left - dt)
    if self.here and blind_spot and self.silent < REAR_LIT_MAX:
      self.left = max(self.left, REAR_LIGHT)


class TruckRoom:
  def __init__(self):
    self.enabled = False
    self.fault = False
    self._reset()

  def _reset(self) -> None:
    self.finder = LongVehicleFinder()
    self.coming = {LEFT: ComingTrack(), RIGHT: ComingTrack()}  # HL-FEAT(rear-truck)
    self.deaf = 0.0  # s: after our own lane change the rear camera program's last message is still about the other lanes
    self.reason = Reason.noTruck
    self.side = 0  # the truck's side while there is any band
    self.share = 0.0  # 0 to 1, how much of the band is in force
    self.near = self.far = 0.0
    self.band = NO_BAND
    self.t: float | None = None
    self.fast = False
    self.against = {LEFT: 0, RIGHT: 0}
    self.given_up = {LEFT: False, RIGHT: False}
    self.paused = {LEFT: False, RIGHT: False}
    self.gone = {LEFT: 0.0, RIGHT: 0.0}
    self.here: float | None = None

  def update(self, *args, **kwargs) -> tuple[float, float]:
    """The band for Blendful this frame. Never raises: a fault means no band until the next start."""
    if self.fault:
      return NO_BAND
    try:
      return self._update(*args, **kwargs)
    except Exception:
      cloudlog.exception("truck room failed, off until the next start")
      self._reset()
      self.fault, self.reason = True, Reason.fault
      return NO_BAND

  def _update(self, t: float, points: np.ndarray | None, v_ego: float, lat_active: bool, lane_change: bool, blind_spot: dict[int, bool],
              model_output: dict[str, np.ndarray], both_lines: bool, model_curvature: float,
              camera: tuple[tuple[int, float, float, bool], ...] | None = None, rear: dict[int, float] | None = None) -> tuple[float, float]:
    if not self.enabled and self.share == 0.0:
      if self.t is not None or self.reason != Reason.switchedOff:
        self._reset()
        self.reason = Reason.switchedOff
      return self.band
    dt = t - self.t if self.t is not None else 0.0
    self.t = t
    if not 0.0 <= dt < 0.5:  # a gap in the pictures: what the finder carried on is worth nothing
      self._reset()
      self.t, dt = t, 0.0

    lines = model_output['lane_lines'][0, 1:3, :, 0]
    plan = model_output['plan'][0, :, :2]
    here = float(-(lines[0, 0] + lines[1, 0]) / 2)
    if self.here is not None and abs(here - self.here) > LANE_JUMP:  # we changed lanes: the sides are not the ones the finder knows
      self.finder.reset()
      self.coming = {LEFT: ComingTrack(), RIGHT: ComingTrack()}
      self.deaf = REAR_MAX_AGE + dt
    self.deaf = max(0.0, self.deaf - dt)
    self.here = here
    # without radar the finder carries on what it had and forgets it after a few seconds; the band goes meanwhile (noRadar)
    self.finder.update(dt, points if points is not None else NO_POINTS, v_ego, lines[0], lines[1], blind_spot, camera)
    self.fast = v_ego > (SPEED_OFF if self.fast else SPEED_ON)
    for s, track in self.coming.items():  # HL-FEAT(rear-truck): rear None = switched off
      if rear is None:
        track.__init__()
      else:
        track.update(dt, self.deaf == 0.0 and rear.get(s, np.inf) < START_BEHIND, blind_spot[s])

    beside = [s for s, track in self.finder.sides.items() if track.found and track.rear < self._start(s)]
    beside += [s for s, track in self.coming.items() if track.here and s not in beside and (track.silent < REAR_NEW or (self.share > 0.0 and self.side == s))]
    for s in (LEFT, RIGHT):
      self.gone[s] = 0.0 if self.finder.sides[s].found or self.coming[s].here else self.gone[s] + dt
      if self.gone[s] > TRUCK_GONE:
        self.against[s], self.given_up[s], self.paused[s] = 0, False, False
    if lat_active:  # the driver's own steering says nothing about the model's
      self._watch_plan(beside, lines, plan, v_ego)

    self.reason = self._reason(points, v_ego, lat_active, lane_change, beside, lines, both_lines, model_curvature)
    if self.reason == Reason.active and self.share == 0.0:
      self.side = beside[0]
    if self.reason == Reason.active and self.side == beside[0]:
      self.share = min(1.0, self.share + MOVE_OVER * dt)
      room = float(np.median(lines[1, :10] - lines[0, :10])) / 2 - HALF_WIDTH - MIN_GAP
      self.far = min(FAR, room)
      self.near = min(NEAR, self.far)
    else:
      self.share = max(0.0, self.share - (MOVE_BACK_SOON if self.reason in SOON else MOVE_BACK) * dt)
    if self.share == 0.0:
      self.band = NO_BAND
    else:
      near, far = -self.side * self.share * self.near, -self.side * self.share * self.far
      self.band = (min(near, far), max(near, far))
    return self.band

  def _start(self, side: int) -> float:
    if not self.finder.sides[side].camera:
      return START
    return STAY_CAMERA if self.share > 0.0 and self.side == side else START_CAMERA

  def _watch_plan(self, beside: list[int], lines: np.ndarray, plan: np.ndarray, v_ego: float) -> None:
    """The model wants to go toward the truck, past something on our other side: stop holding the car over there, for this truck."""
    ahead = 1.5 * v_ego
    centre = (lines[0] + lines[1]) / 2
    planned = float(np.interp(ahead, plan[:, 0], plan[:, 1]) - np.interp(ahead, X_IDXS, centre))
    here = float(-centre[0])
    for s in beside:
      against = planned * s > AGAINST_LANE or (planned - here) * s > AGAINST_CAR
      self.against[s] = max(self.against[s], 0) + 1 if against else min(self.against[s], 0) - 1  # frames in a row, + = against
      if self.against[s] >= AGAINST_FRAMES:
        track = self.finder.sides[s]
        if not track.found or track.rear > START:  # HL-FEAT(rear-truck): or still behind us; HL-FEAT(truck-cam): still far from it: the end of a lane change looks the same
          self.paused[s] = True
        else:
          self.given_up[s] = True
      elif self.against[s] <= -CALM_FRAMES:
        self.paused[s] = False

  def _reason(self, points: np.ndarray | None, v_ego: float, lat_active: bool, lane_change: bool, beside: list[int], lines: np.ndarray,
              both_lines: bool, model_curvature: float) -> Reason:
    if not self.enabled:
      return Reason.switchedOff
    if points is None:
      return Reason.noRadar
    if not beside:
      return Reason.noTruck
    if not lat_active:
      return Reason.notSteering
    if lane_change:
      return Reason.laneChange
    if self.finder.occupied[-beside[0]] or self.coming[-beside[0]].here:  # a truck on both sides included
      return Reason.otherSide
    if self.given_up[beside[0]] or self.paused[beside[0]]:
      return Reason.modelAgainst
    if not self.fast:
      return Reason.tooSlow
    if not both_lines:
      return Reason.laneLines
    if abs(model_curvature) * v_ego ** 2 > MAX_LAT_ACCEL:
      return Reason.curve
    if float(np.median(lines[1, :10] - lines[0, :10])) / 2 - HALF_WIDTH - MIN_GAP < MIN_ROOM:
      return Reason.narrowLane
    return Reason.active

  def fill(self, msg) -> None:
    """modelDataV2SP.truckRoom, every frame."""
    msg.reason = int(self.reason)
    msg.bandLeft, msg.bandRight = self.band
    msg.share = float(self.share)
    for side, name in ((LEFT, 'left'), (RIGHT, 'right')):
      track = self.finder.sides[side]
      out = getattr(msg, name)
      out.found = track.found
      out.occupied = self.finder.occupied[side]
      out.tail = float(track.rear) if track.rear is not None else 255.0
      out.length = float(track.length)
      out.speed = float(track.speed)
      out.camera = track.camera  # HL-FEAT(truck-cam)
      out.behind = self.coming[side].here  # HL-FEAT(rear-truck)


def radar_points(sm, now: float) -> np.ndarray | None:
  """radarTracks as (n, 3): distance, lateral place (+ = left), relative speed. None when it is missing, invalid or old.
  now: carState's time, sent by the same loop just before radarTracks, so a fresh one is a little ahead of it."""
  if not sm.seen['radarTracks'] or not sm.valid['radarTracks'] or abs(now - sm.logMonoTime['radarTracks'] * 1e-9) > RADAR_MAX_AGE:
    return None
  tracks = sm['radarTracks']
  errors = tracks.errors
  if errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary:
    return None
  points = np.array([(p.dRel, p.yRel, p.vRel) for p in tracks.points], dtype=np.float64).reshape(-1, 3)
  return points[np.isfinite(points).all(axis=1)]


def camera_trucks(sm, now: float) -> tuple[tuple[int, float, float, bool], ...]:
  """HL-FEAT(truck-cam): what the camera program says about the vehicles in the next lanes: (side, m ahead of our bumper, m/s over the ground,
  is it a truck). Empty when it does not run, is late, or anything about it is wrong: then Truck Room goes by the radar alone."""
  try:
    if not sm.seen['truckCamSP'] or not sm.valid['truckCamSP'] or abs(now - sm.logMonoTime['truckCamSP'] * 1e-9) > CAMERA_MAX_AGE:
      return ()
    said = [(RIGHT if v.right else LEFT, float(v.ahead), float(v.speed), bool(v.truck)) for v in sm['truckCamSP'].vehicles if v.looks >= CAMERA_LOOKS]
    return tuple(v for v in said if np.isfinite(v[1]) and np.isfinite(v[2]))
  except Exception:
    return ()


def rear_trucks(sm, now: float) -> dict[int, float]:
  """HL-FEAT(rear-truck): what the rear camera program says: {side: m behind our rear bumper} of the trucks coming up on us. Empty when it does
  not run, is late, or anything about it is wrong: then Truck Room goes by the rest."""
  try:
    if not sm.seen['rearTruckSP'] or not sm.valid['rearTruckSP'] or abs(now - sm.logMonoTime['rearTruckSP'] * 1e-9) > REAR_MAX_AGE:
      return {}
    msg = sm['rearTruckSP']
    said = {side: float(s.behind) for side, s in ((LEFT, msg.left), (RIGHT, msg.right)) if s.truck and s.coming}
    return {side: behind for side, behind in said.items() if np.isfinite(behind)}
  except Exception:
    return {}
