"""HL-FEAT(stop-line): the stop line finder as a logged-only program.

What it is for: measuring, on the car's own full-resolution camera, how well the painted stop line can be found, before
anything acts on it. It writes stopLineSP into the drive log and controls nothing: nothing in the fork reads that message.

When it runs: the manager starts it only while driving with the StopLineLog switch on. It then looks at a camera frame only
while there is a reason to: the car's own camera reports a stop sign (carStateSP.stopSignCam), or openpilot's plan shows a
stop (the same test the stop-sign feature uses), and for HOLD_S after. Otherwise it sends one small message a second, and one at once whenever its state changes.

How it stays out of the way:
- its own process at normal priority, niced, kept off the cores that controls, the screen, the camera and the driving model
  run on; nothing waits for it and selfdrived ignores it when it is not running;
- after a frame that took T it waits PACE x T before the next, so it never takes more than 40 % of one core;
- every pass is caught: an error is counted (stopLineSP.faults), named once in the log, and the next pass starts clean.

One pass: the driving model's motion estimate for a frame arrives (cameraOdometry), the newest camera frame is taken (the
same frame, or one newer when the model was slow: frameLag), its pitch is the calibration plus this frame's nose dive
(finder.DivePitch), and finder.find() reports the bright bands across the car's path. Everything else about them (which
one is the stop line, how readings add up over an approach) is left to whoever reads the log.
"""
import time
from dataclasses import dataclass

ENABLED_KEY = "StopLineLog"
SERVICE = "stopLineSP"
NICE = 10
CORES = (0, 1, 2, 3)        # the small cores; 4 to 7 belong to controls, the screen, the camera and the driving model

HOLD_S = 3.0                # keep looking this long after the last reason to (the car's camera repeats its report about once a second)
FRESH_S = 0.5               # an input older than this against the model's frame is not used (the stop-sign feature's own limit)
MOVING_V = 0.3              # m/s: slower is standing; a standing car sees the same picture again
HEARTBEAT_S = 1.0           # a message this often when no frame is being read
PACE = 1.5                  # idle time after a frame, as a multiple of the time the frame took
FRAME_WAIT_MS = 20          # how long to wait for the camera frame of a pass
LAG_MAX = 1                 # frames between the picture and the motion estimate for its pitch to be used
CONNECT_EVERY_S = 1.0       # how often the camera stream is tried while it is not there

TRIGGER_SIGN, TRIGGER_PLAN = 1, 2
IDLE, LOOKING, STANDING, NO_CALIBRATION, NO_CAMERA, NO_FRAME = 0, 1, 2, 3, 4, 5   # stopLineSP.State


@dataclass
class Inputs:
  """what one pass knows, already checked for freshness: a field that could not be read safely holds its "nothing" value."""
  now: float                                  # s, a steady clock (intervals only)
  new_pose: bool = False                      # the driving model's motion estimate for a new frame arrived in this pass
  pose_frame_id: int = 0
  trans_x: float = float("nan")               # that estimate's velocity, forward and down (m/s)
  trans_z: float = float("nan")
  calibrated: bool = False
  roll: float = 0.0
  pitch: float = float("nan")
  yaw: float = 0.0
  height: float = float("nan")
  v_ego: float = 0.0
  a_ego: float = 0.0
  sign: bool = False                          # the car's camera reports a stop sign
  plan_stop: bool = False                     # openpilot's plan shows a stop
  camera: object = None                       # finder.Camera, or None when the camera type is not known


@dataclass
class Frame:
  y: object                                   # the picture's brightness, indexed [row, column]
  width: int
  height: int
  frame_id: int
  timestamp_eof: int


class StopLineShadow:
  """the decisions of one pass, without any messaging: step() returns the fields of a message to send, or None."""

  def __init__(self, get_frame, clock=time.perf_counter):
    from openpilot.sunnypilot.stop_line import finder
    self._finder = finder
    self._get_frame = get_frame               # () -> Frame | None: the newest camera frame, None when there is none
    self._clock = clock
    self._dive = finder.DivePitch()
    self._look_until = -1.0
    self._trigger = 0
    self._not_before = -1.0
    self._last_sent = None
    self._last_state = None
    self._last_look = None
    self._skipped = 0
    self.faults = 0

  def _reason(self, inp: Inputs) -> int:
    trigger = (TRIGGER_SIGN if inp.sign else 0) | (TRIGGER_PLAN if inp.plan_stop else 0)
    if trigger:
      self._look_until = inp.now + HOLD_S
      self._trigger = trigger
    elif inp.now >= self._look_until:
      self._trigger = 0
    return self._trigger                       # during the hold: the last reason seen

  def _state(self, inp: Inputs, trigger: int) -> int:
    if not trigger:
      return IDLE
    if inp.camera is None:
      return NO_CAMERA
    if not (inp.calibrated and all(_finite(x) for x in (inp.roll, inp.pitch, inp.yaw, inp.height)) and inp.height > 0.0):
      return NO_CALIBRATION
    if not (_finite(inp.v_ego) and inp.v_ego >= MOVING_V):
      return STANDING
    if not inp.new_pose:
      return NO_FRAME                          # no new frame from the driving model in this pass: nothing to read against
    return LOOKING

  def _message(self, state: int, trigger: int, **fields) -> dict:
    out = {"version": self._finder.VERSION, "state": state, "trigger": trigger, "skipped": min(self._skipped, 65535),
           "faults": min(self.faults, 2 ** 32 - 1)}
    out.update(fields)
    return out

  def _heartbeat(self, inp: Inputs, state: int, trigger: int) -> dict | None:
    """a message without a reading: at once when the state changes, then once every HEARTBEAT_S."""
    if state == self._last_state and self._last_sent is not None and 0.0 <= inp.now - self._last_sent < HEARTBEAT_S:
      return None
    self._last_sent, self._last_state = inp.now, state
    return self._message(state, trigger)

  def step(self, inp: Inputs) -> dict | None:
    trigger = self._reason(inp)
    state = self._state(inp, trigger)
    if state != LOOKING:
      if state in (IDLE, STANDING, NO_CALIBRATION, NO_CAMERA):
        self._dive.reset()                     # the next look starts without an old dive estimate
        self._last_look = None
      return self._heartbeat(inp, state, trigger)
    if inp.now < self._not_before:
      self._skipped += 1
      return None
    frame = self._get_frame()
    if frame is None:
      return self._heartbeat(inp, NO_FRAME, trigger)
    cam = inp.camera
    if frame.width != cam.width or frame.height != cam.height or frame.y.shape[0] < cam.height or frame.y.shape[1] < cam.width:
      return self._heartbeat(inp, NO_CAMERA, trigger)     # not the picture this camera type is known to give
    t0 = self._clock()
    f = self._finder
    lag = int(frame.frame_id) - int(inp.pose_frame_id)
    pose = f.pose_pitch(inp.trans_x, inp.trans_z) if abs(lag) <= LAG_MAX else None
    dt = (inp.now - self._last_look) if self._last_look is not None else 0.0
    pitch, source = self._dive.update(inp.pitch, pose, inp.v_ego, inp.a_ego, dt)
    found = f.find(frame.y, cam, inp.roll, pitch, inp.yaw, inp.height)
    took = max(0.0, self._clock() - t0)
    self._last_look = inp.now
    self._not_before = inp.now + (1.0 + PACE) * took
    self._last_sent, self._last_state = inp.now, LOOKING
    out = self._message(LOOKING, trigger, frameId=int(frame.frame_id) & 0xFFFFFFFF, timestampEof=int(frame.timestamp_eof),
                        frameLag=max(-128, min(127, lag)), pitch=float(pitch), pitchSource=int(source), height=float(inp.height),
                        execTimeMs=1000.0 * took,
                        bands=[{"distance": float(b[0]), "contrast": float(b[1]), "score": float(b[2]), "depth": float(b[3])} for b in found])
    self._skipped = 0
    return out


def _finite(x) -> bool:
  try:
    return x == x and abs(x) != float("inf")
  except Exception:
    return False


def fill(message, fields: dict) -> None:
  for name, value in fields.items():
    if name == "bands":
      bands = message.init("bands", len(value))
      for i, band in enumerate(value):
        for k, v in band.items():
          setattr(bands[i], k, v)
    else:
      setattr(message, name, value)


def read_inputs(sm, now: float, camera_for, planned_stop) -> Inputs:
  """one pass's inputs from the subscriptions. Every block stands alone: one that fails leaves its fields at "nothing"
  (no calibration, no sign, no planned stop, standing), which can only make the program look less."""
  inp = Inputs(now=now)
  try:
    t_ref = sm.logMonoTime["cameraOdometry"]
    fresh = lambda s: sm.recv_frame[s] > 0 and abs(t_ref - sm.logMonoTime[s]) <= FRESH_S * 1e9   # noqa: E731
  except Exception:
    return inp
  try:
    if sm.updated["cameraOdometry"]:
      od = sm["cameraOdometry"]
      inp.pose_frame_id, inp.trans_x, inp.trans_z = int(od.frameId), float(od.trans[0]), float(od.trans[2])
      inp.new_pose = True
  except Exception:
    inp.new_pose = False
  try:
    cal = sm["extrinsicsCalibration"]
    if sm.recv_frame["extrinsicsCalibration"] > 0 and str(cal.calStatus) == "calibrated" and len(cal.rpyCalib) == 3 and len(cal.height) >= 1:
      inp.roll, inp.pitch, inp.yaw, inp.height = (float(cal.rpyCalib[0]), float(cal.rpyCalib[1]), float(cal.rpyCalib[2]),
                                                    float(cal.height[0]))
      inp.calibrated = True
  except Exception:
    inp.calibrated = False
  try:
    if fresh("carState"):
      inp.v_ego, inp.a_ego = float(sm["carState"].vEgo), float(sm["carState"].aEgo)
  except Exception:
    inp.v_ego, inp.a_ego = 0.0, 0.0
  try:
    inp.sign = bool(fresh("carStateSP") and sm["carStateSP"].stopSignCam)
  except Exception:
    inp.sign = False
  try:
    if fresh("modelV2"):
      md = sm["modelV2"]
      inp.plan_stop = planned_stop(md.position.x, md.velocity.x) is not None
  except Exception:
    inp.plan_stop = False
  try:
    if sm.recv_frame["deviceState"] > 0 and sm.recv_frame["narrowRoadCameraState"] > 0:
      inp.camera = camera_for(str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor))
  except Exception:
    inp.camera = None
  return inp


def loop(step, report, pause) -> None:
  """Forever: one pass. A pass that fails is counted and reported by its class name only, then a short pause so a pass
  that fails every time cannot spin. Only Exception is caught, so the manager's interrupt ends the process at once."""
  faults = 0
  while True:
    try:
      step(faults)
    except Exception as e:
      faults += 1
      if faults in (1, 10, 100) or faults % 1000 == 0:
        report(f"stop_line: pass failed {type(e).__name__} x{faults}")
      pause()


def run() -> None:
  import os

  import numpy as np
  import openpilot.cereal.messaging as messaging
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType
  from openpilot.common.swaglog import cloudlog
  from openpilot.common.transformations.camera import DEVICE_CAMERAS
  from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import sign_planned_stop
  from openpilot.sunnypilot.stop_line import finder

  try:
    os.nice(NICE)
  except OSError:
    pass
  try:
    os.sched_setaffinity(0, CORES)             # Linux only; elsewhere the scheduler decides
  except (AttributeError, OSError, ValueError):
    pass

  cameras: dict = {}

  def camera_for(device_type: str, sensor: str):
    key = (device_type, sensor)
    if key not in cameras:
      try:
        c = DEVICE_CAMERAS[key].narrow_road
        cameras[key] = finder.Camera.from_sensor(c.width, c.height, c.focal_length)
      except KeyError:
        cameras[key] = None
    return cameras[key]

  vipc: list = [None, -1e9]                    # the client (made once: a dropped client keeps its reader slot) and the last try

  def get_frame():
    client = vipc[0]
    if client is None or not client.is_connected():
      if time.monotonic() - vipc[1] < CONNECT_EVERY_S:
        return None
      vipc[1] = time.monotonic()
      if client is None:
        if VisionStreamType.VISION_STREAM_NARROW_ROAD not in VisionIpcClient.available_streams("camerad", block=False):
          return None
        client = vipc[0] = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)   # True: only the newest frame
      if not client.connect(False):
        return None
    buf = client.recv(FRAME_WAIT_MS)
    if buf is None:
      return None
    rows = buf.uv_offset // buf.stride         # the brightness plane comes first in the buffer, stride bytes to a row
    y = np.frombuffer(buf.data, dtype=np.uint8, count=rows * buf.stride).reshape((rows, buf.stride))   # no copy: read at once
    return Frame(y, int(buf.width), int(buf.height), int(client.frame_id), int(client.timestamp_eof))

  sm = messaging.SubMaster(["cameraOdometry", "extrinsicsCalibration", "carState", "carStateSP", "modelV2",
                            "narrowRoadCameraState", "deviceState"], poll="cameraOdometry")
  pm = messaging.PubMaster([SERVICE])
  shadow = StopLineShadow(get_frame)

  def step(faults: int) -> None:
    shadow.faults = faults
    sm.update(100)                             # wakes on the driving model's frame, or after 100 ms without one
    fields = shadow.step(read_inputs(sm, time.monotonic(), camera_for, sign_planned_stop))
    if fields is not None:
      msg = messaging.new_message(SERVICE, valid=True)
      fill(msg.stopLineSP, fields)
      pm.send(SERVICE, msg)

  loop(step, cloudlog.error, lambda: time.sleep(0.05))


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    run()
  except Exception as e:     # nothing but the manager's interrupt leaves this process with a report
    cloudlog.error(f"stop_line: stopped {type(e).__name__}")


if __name__ == "__main__":
  main()
