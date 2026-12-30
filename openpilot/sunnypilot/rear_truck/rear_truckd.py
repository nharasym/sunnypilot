"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-truck): tells Truck Room about trucks coming up from behind in the next lanes, by the dash cam's rear view.

When it runs: the manager starts it only while driving, with the rear view being recorded (RearCamera) and TruckRoomLog or TruckRoomRear on.
It only looks and sends rearTruckSP. One reader: Truck Room (modeld_v2/truck_room.py), which moves the car for it only with TruckRoom and
TruckRoomRear on. Otherwise the message is for the log.

What it knows is old: the dash cam's picture comes about 1 s late, the recorder hands on only what the dash cam has vouched for, up to 1 s
later, and a picture that is complete by itself comes about every 1.25 s. The first two looks take that long too.

How it stays out of the way: as the truck finder of the road camera (truck_cam/truck_camd.py): niced, on the small cores, nothing waits for
it, and it rests at least as long as a look took.
"""
import time
from dataclasses import dataclass

SERVICE = "rearTruckSP"
IDLE, LOOKING, NO_PICTURE = 0, 1, 2     # rearTruckSP.State
SPEED_ON, SPEED_OFF = 17.0, 15.0        # m/s, as truck_camd
HEARTBEAT_S = 1.0
GAP_S = 0.5                             # a gap in the driving model's frames longer than this: start over
PICTURE_OLD_S = 3.0                     # since it arrived: not looked at any more
PICTURE_GONE_S = 5.0                    # without a picture for this long nothing is known
LANE_JUMP = 1.5                         # m in one frame: we changed lanes, the sides are not the same ones
LANE_NEW_S = 1.0                        # and a picture that arrived less than this after it is from before it
PACE = 1.0
WEIGHTS = "rear_truck_model.npy"
SUBSCRIPTIONS = ("modelV2",)            # speed, lanes and time all come from the driving model: carState has too many readers already


@dataclass
class Inputs:
  now: float                            # s, the driving model's frame
  speed: float = 0.0                    # m/s, the driving model's own
  left: float = 0.0                     # certainty of the far line of the lane to our left, to our right
  right: float = 0.0
  middle: float | None = None           # m, our lane's middle from the car


class RearTruck:
  """the decisions of one pass, without any messaging: step() returns the fields of a message to send, or None"""

  def __init__(self, take, decode, model, clock=time.monotonic):
    from openpilot.sunnypilot.rear_truck import rear_watch
    from openpilot.sunnypilot.rear_truck.key_picture import HEIGHT, WIDTH
    from openpilot.sunnypilot.stop_line.finder import Camera
    self._w, self._take, self._decode, self._model, self._clock = rear_watch, take, decode, model, clock
    self._camera = Camera(1.0, 1.0, 0.0, 0.0, WIDTH, HEIGHT)     # only its size is used
    self._boxes = {side: rear_watch.boxes(side) for side in (rear_watch.LEFT, rear_watch.RIGHT)}
    self.lanes = rear_watch.Lanes()
    self.sides = {side: rear_watch.SideWatch() for side in (rear_watch.LEFT, rear_watch.RIGHT)}
    self.faults = self.unreadable = 0
    self._brightness = 0.0
    self._busy = 0.0                    # s the last look kept us from the driving model's frames
    self._not_from_before = -1e9
    self._last: float | None = None
    self._middle: float | None = None
    self._fast = False
    self._not_before = self._sent = -1e9
    self._picture_at: float | None = None
    self._state = None

  def _start_over(self) -> None:
    for side in self.sides.values():
      side.reset()

  def _message(self, now: float, state: int, took: float = 0.0, age: float = 0.0) -> dict | None:
    if took == 0.0 and state == self._state and 0.0 <= now - self._sent < HEARTBEAT_S:
      return None
    self._sent, self._state = now, state
    out = {"version": self._w.VERSION, "state": state, "faults": min(self.faults, 2 ** 32 - 1), "execTimeMs": 1000.0 * took, "pictureAge": age,
           "unreadable": min(self.unreadable, 2 ** 32 - 1), "brightness": self._brightness}
    for name, side in (("left", self._w.LEFT), ("right", self._w.RIGHT)):
      s = self.sides[side]
      out[name] = {"lane": self.lanes.there(side), "score": s.score, "looks": s.looks, "truck": s.truck, "coming": s.coming, "behind": s.behind}
    return out

  def step(self, inp: Inputs) -> dict | None:
    dt = inp.now - self._last if self._last is not None else 0.0
    self._last = inp.now
    gap, self._busy = GAP_S + self._busy, 0.0
    jumped = inp.middle is None or (self._middle is not None and abs(inp.middle - self._middle) > LANE_JUMP)
    self._middle = inp.middle
    if jumped:
      self._not_from_before = self._clock() + LANE_NEW_S
    if jumped or not 0.0 <= dt < gap:
      self._start_over()
      self.lanes.reset()
    self.lanes.update(inp.now, inp.left, inp.right)
    self._fast = inp.speed > (SPEED_OFF if self._fast else SPEED_ON)
    if not self._fast:
      self._start_over()
      self._picture_at = inp.now
      return self._message(inp.now, IDLE)
    if self._picture_at is None or inp.now < self._picture_at:
      self._picture_at = inp.now
    if inp.now >= self._not_before:
      new = self._take()
      if new is not None and 0.0 <= self._clock() - new[0] <= PICTURE_OLD_S and new[0] >= self._not_from_before:
        return self._look(inp.now, *new)
    if inp.now - self._picture_at > PICTURE_GONE_S:
      self._start_over()
      return self._message(inp.now, NO_PICTURE)
    return self._message(inp.now, LOOKING)

  def _look(self, now: float, arrived: float, data: bytes) -> dict | None:
    start = self._clock()
    there = {side: self.lanes.there(side) for side in self.sides}
    picture = self._decode(data) if any(there.values()) else None
    if picture is None and any(there.values()):     # it could not be read: as if it had not come
      self.unreadable += 1
      self._busy = max(0.0, self._clock() - start)
      self._not_before = now + (1.0 + PACE) * self._busy
      return self._message(now, LOOKING)
    self._picture_at = now
    if picture is not None:
      self._brightness = float(picture[::8, ::8].mean())
    for side, watch in self.sides.items():
      watch.update(now, self._model.look(picture, self._camera, self._boxes[side]) if there[side] else None)
    took = self._busy = max(1e-6, self._clock() - start)
    self._not_before = now + (1.0 + PACE) * took
    return self._message(now, LOOKING, took, max(0.0, start - arrived))


class SpotModel:
  """the truck model with the rear camera's weights, at a row of spots"""

  def __init__(self, path: str | None = None):
    import os
    from openpilot.sunnypilot.truck_cam import truck_model
    self._tm = truck_model
    self._model = truck_model.TruckModel(path or os.path.join(os.path.dirname(__file__), WEIGHTS))

  def look(self, picture, camera, boxes):
    import numpy as np
    views = [self._tm.view(picture, camera, box) for box in boxes]
    return np.array([self._model.score(v) if v is not None else -np.inf for v in views]) if any(v is not None for v in views) else None


def read_inputs(sm) -> Inputs:
  import math
  inp = Inputs(now=sm.logMonoTime["modelV2"] * 1e-9)
  try:
    md = sm["modelV2"]
    speed = float(md.velocity.x[0]) if len(md.velocity.x) else 0.0
    if len(md.laneLines) == 4 and len(md.laneLineProbs) == 4 and len(md.laneLines[1].y) and len(md.laneLines[2].y):
      middle = (float(md.laneLines[1].y[0]) + float(md.laneLines[2].y[0])) / 2
      if math.isfinite(speed) and math.isfinite(middle):
        inp.speed, inp.middle = speed, middle
        inp.left, inp.right = float(md.laneLineProbs[0]), float(md.laneLineProbs[3])
  except Exception:
    return Inputs(now=inp.now)
  return inp


def fill(message, fields: dict) -> None:
  for name, value in fields.items():
    if isinstance(value, dict):
      side = getattr(message, name)
      for k, v in value.items():
        setattr(side, k, v)
    else:
      setattr(message, name, value)


def make_step(sm, pm, rear: RearTruck):
  """one pass against real subscriptions: wait for the driving model's frame (or 100 ms), look, send"""
  import openpilot.cereal.messaging as messaging

  def step(faults: int) -> None:
    rear.faults = faults
    sm.update(100)
    if not sm.updated["modelV2"]:
      return
    fields = rear.step(read_inputs(sm))
    if fields is not None:
      msg = messaging.new_message(SERVICE, valid=True)
      fill(msg.rearTruckSP, fields)
      pm.send(SERVICE, msg)

  return step


def run() -> None:
  from openpilot.sunnypilot.stop_line.stop_lined import be_polite
  be_polite()

  import openpilot.cereal.messaging as messaging
  from openpilot.common.swaglog import cloudlog
  from openpilot.sunnypilot.rear_truck.key_picture import Taker, decode
  from openpilot.sunnypilot.stop_line.stop_lined import loop

  sm = messaging.SubMaster(list(SUBSCRIPTIONS), poll="modelV2")
  pm = messaging.PubMaster([SERVICE])
  rear = RearTruck(Taker().take, decode, SpotModel())
  loop(make_step(sm, pm, rear), lambda text: cloudlog.error(text.replace("stop_line", "rear_truck")), lambda: time.sleep(0.05))


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    run()
  except Exception as e:                # nothing but the manager's interrupt leaves this process with a report
    cloudlog.error(f"rear_truck: stopped {type(e).__name__}")


if __name__ == "__main__":
  main()
