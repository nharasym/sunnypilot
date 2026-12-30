"""HL-FEAT(truck-cam): tells Truck Room which vehicles in the next lanes are trucks, by the road camera, as a program of its own.

Why: the forward radar places a vehicle from 70 m on, but it knows a truck only by its length, and from behind it sees no length until we
are nearly beside it. The camera sees the difference from far away. So the radar says where to look, a small trained model (truck_model.py)
looks there a few times a second, and vehicle_watch.py keeps the answers with the vehicle they belong to.

When it runs: the manager starts it only while driving, with the TruckRoom, the TruckRoomCamera or the TruckRoomLog switch on. It only looks and sends
truckCamSP. One reader: Truck Room (modeld_v2/truck_room.py), and only with TruckRoomCamera on. Otherwise the message is for the log.

How it stays out of the way: as the stop line finder, whose camera and priority code it uses (stop_line/stop_lined.py): niced, on the small
cores, nothing waits for it, at most one look per frame of the driving model and never more than half of one core for looking.
"""
import time
from dataclasses import dataclass

SERVICE = "truckCamSP"
IDLE, LOOKING, NO_CALIBRATION, NO_CAMERA = 0, 1, 2, 3   # truckCamSP.State
SPEED_ON, SPEED_OFF = 17.0, 15.0    # m/s (38 and 34 mph): a little under Truck Room's own, so the answer is there in time
HEARTBEAT_S = 1.0                   # a message this often when there is no vehicle to speak of
FRESH_S = 0.5                       # an input older than this against the model's frame is not used
PACE = 1.0                          # idle time after a look, as a multiple of the time it took
GAP_S = 0.5                         # a gap in the frames longer than this: whatever was followed is somewhere else now
SUBSCRIPTIONS = ("modelV2", "radarTracks", "carState", "extrinsicsCalibration", "narrowRoadCameraState", "deviceState")


@dataclass
class Inputs:
  """what one pass knows. A field that could not be read safely holds its "nothing" value, which can only make the program look less."""
  now: float                        # s, the driving model's frame
  frame_id: int = 0
  v_ego: float = 0.0
  points: object = None             # radar (n, 3): distance, lateral place (+ = left), relative speed
  left_line: object = None
  right_line: object = None
  angles: tuple | None = None       # roll, pitch, yaw of the calibration
  height: float = 0.0
  camera: object = None             # finder.Camera, or None when the camera type is not known


class TruckCam:
  """the decisions of one pass, without any messaging: step() returns the fields of a message to send, or None."""

  def __init__(self, get_frame, model, clock=time.perf_counter):
    from openpilot.sunnypilot.stop_line.stop_lined import NO_STREAM
    from openpilot.sunnypilot.truck_cam import truck_model, vehicle_watch
    self._tm, self._no_stream = truck_model, NO_STREAM
    self._get_frame, self._model, self._clock = get_frame, model, clock
    self.watch = vehicle_watch.VehicleWatch(truck_model.CUT)
    self.faults = 0
    self._last: float | None = None
    self._fast = False
    self._not_before = -1.0
    self._sent = -1e9
    self._state = None

  def _message(self, now: float, state: int, took: float = 0.0) -> dict | None:
    if state != LOOKING or not self.watch.vehicles:
      if state == self._state and 0.0 <= now - self._sent < HEARTBEAT_S:
        return None
    self._sent, self._state = now, state
    return {"version": self._tm.VERSION, "state": state, "faults": min(self.faults, 2 ** 32 - 1), "execTimeMs": 1000.0 * took,
            "vehicles": [{"number": q.number & 0xFFFFFFFF, "right": q.side > 0, "ahead": q.ahead, "speed": q.speed, "score": q.score, "looks": len(q.scores),
                          "truck": q.truck} for q in self.watch.vehicles]}

  def step(self, inp: Inputs) -> dict | None:
    dt = inp.now - self._last if self._last is not None else 0.0
    self._last = inp.now
    self._fast = inp.v_ego > (SPEED_OFF if self._fast else SPEED_ON)
    if not 0.0 <= dt < GAP_S:
      self.watch.reset()
      dt = 0.0
    if not self._fast or inp.points is None or inp.left_line is None or inp.right_line is None:
      self.watch.reset()
      return self._message(inp.now, IDLE)
    if inp.camera is None or inp.angles is None:
      self.watch.reset()
      return self._message(inp.now, NO_CAMERA if inp.camera is None else NO_CALIBRATION)
    self.watch.follow(dt, inp.points, inp.v_ego, inp.left_line, inp.right_line)
    q = self.watch.due()
    if q is None or inp.now < self._not_before:
      return self._message(inp.now, LOOKING)
    t0 = self._clock()
    frame = self._get_frame(inp.frame_id)
    cam = inp.camera
    if frame is self._no_stream or (frame is not None and (frame.width, frame.height) != (cam.width, cam.height)):
      self.watch.reset()
      return self._message(inp.now, NO_CAMERA)
    if frame is None:               # none for this frame number (yet): the next pass
      return self._message(inp.now, LOOKING)
    picture = self._tm.view(frame.y, cam, self._tm.view_box(cam, self._tm.rotation(*inp.angles), inp.height, q.ahead, q.left))
    self.watch.looked(q, self._model.score(picture) if picture is not None else None)
    took = max(0.0, self._clock() - t0)
    self._not_before = inp.now + (1.0 + PACE) * took
    return self._message(inp.now, LOOKING, took)


def read_inputs(sm, camera_for) -> Inputs:
  """one pass's inputs from the subscriptions. Every block stands alone: one that fails leaves its fields at "nothing"."""
  import numpy as np
  inp = Inputs(now=sm.logMonoTime["modelV2"] * 1e-9)

  def fresh(s: str) -> bool:
    return sm.recv_frame[s] > 0 and sm.valid[s] and abs(sm.logMonoTime["modelV2"] - sm.logMonoTime[s]) <= FRESH_S * 1e9

  try:
    md = sm["modelV2"]
    inp.frame_id = int(md.frameId)
    if len(md.laneLines) == 4:
      left, right = (np.array(md.laneLines[i].y, dtype=np.float64) for i in (1, 2))
      if len(left) == len(right) == 33 and np.isfinite(left).all() and np.isfinite(right).all():
        inp.left_line, inp.right_line = left, right
  except Exception:
    inp.left_line = inp.right_line = None
  try:
    if fresh("carState"):
      inp.v_ego = float(sm["carState"].vEgo)
  except Exception:
    inp.v_ego = 0.0
  try:
    errors = sm["radarTracks"].errors
    if fresh("radarTracks") and not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary):
      points = np.array([(p.dRel, p.yRel, p.vRel) for p in sm["radarTracks"].points], dtype=np.float64).reshape(-1, 3)
      inp.points = points[np.isfinite(points).all(axis=1)]
  except Exception:
    inp.points = None
  try:
    cal = sm["extrinsicsCalibration"]
    if sm.recv_frame["extrinsicsCalibration"] > 0 and str(cal.calStatus) == "calibrated" and len(cal.rpyCalib) == 3 and len(cal.height) >= 1:
      values = [float(x) for x in cal.rpyCalib] + [float(cal.height[0])]
      if np.isfinite(values).all() and values[3] > 0.0:
        inp.angles, inp.height = tuple(values[:3]), values[3]
  except Exception:
    inp.angles = None
  try:
    if sm.recv_frame["deviceState"] > 0 and sm.recv_frame["narrowRoadCameraState"] > 0:
      inp.camera = camera_for(str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor))
  except Exception:
    inp.camera = None
  return inp


def fill(message, fields: dict) -> None:
  for name, value in fields.items():
    if name == "vehicles":
      vehicles = message.init("vehicles", len(value))
      for i, vehicle in enumerate(value):
        for k, v in vehicle.items():
          setattr(vehicles[i], k, v)
    else:
      setattr(message, name, value)


def make_step(sm, pm, cam: TruckCam, camera_for):
  """one pass against real subscriptions: wait for the driving model's frame (or 100 ms), look, send."""
  import openpilot.cereal.messaging as messaging

  def step(faults: int) -> None:
    cam.faults = faults
    sm.update(100)
    if not sm.updated["modelV2"]:
      return
    fields = cam.step(read_inputs(sm, camera_for))
    if fields is not None:
      msg = messaging.new_message(SERVICE, valid=True)
      fill(msg.truckCamSP, fields)
      pm.send(SERVICE, msg)

  return step


def run() -> None:
  from openpilot.sunnypilot.stop_line.stop_lined import be_polite
  be_polite()

  import openpilot.cereal.messaging as messaging
  from openpilot.common.swaglog import cloudlog
  from openpilot.sunnypilot.stop_line.stop_lined import camera_lookup, frame_source, loop
  from openpilot.sunnypilot.truck_cam.truck_model import TruckModel

  sm = messaging.SubMaster(list(SUBSCRIPTIONS), poll="modelV2")
  pm = messaging.PubMaster([SERVICE])
  cam = TruckCam(frame_source(), TruckModel())
  loop(make_step(sm, pm, cam, camera_lookup()), lambda text: cloudlog.error(text.replace("stop_line", "truck_cam")), lambda: time.sleep(0.05))


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    run()
  except Exception as e:            # nothing but the manager's interrupt leaves this process with a report
    cloudlog.error(f"truck_cam: stopped {type(e).__name__}")


if __name__ == "__main__":
  main()
