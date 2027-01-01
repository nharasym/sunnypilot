"""HL-FEAT(stop-line): the stop line finder as a program of its own.

What it is for: measuring, on the car's own full-resolution camera, how well the painted stop line can be found. It writes
stopLineSP and controls nothing itself. Two readers, each with its own switch: the stop sign feature (ToyotaStopSignStopLine) ends a
stop it has already started at the line (HL-FEAT(sign-line), stop_assist/stop_sign.py), and a red-light stop that would go past the line
ends before it (RedLightStopLine, HL-FEAT(light-line), stop_assist/light_line.py). The rest of the message is for the log.

When it runs: the manager starts it only while driving with the StopLineLog switch or one of those on. It then looks at a camera frame only
while there is a reason to: the car's own camera reports a stop sign (carStateSP.stopSignCam), or openpilot's plan shows a
stop (the same test the stop-sign feature uses), and for HOLD_S after. Otherwise it sends one small message a second, and
one at once whenever its state changes.

How it stays out of the way:
- its own process at normal priority, niced, kept off the cores that controls, the screen, the camera and the driving model
  run on; nothing waits for it and selfdrived ignores it when it is not running;
- after a frame that took T (fetching it and searching it) it waits PACE x T before the next, so that work never takes
  more than 50 % of one core; reading its inputs and sending its message come on top (the process log has the whole cost);
- it only reads the camera's picture (the view it gets is made read-only) and sends nothing but its own message;
- every pass is caught: an error is counted (stopLineSP.faults), named once in the log, and the next pass starts clean.

One pass: the driving model's motion estimate for a frame arrives (cameraOdometry) and the camera frame with the same
number is read; a frame that arrived one early is kept for its own estimate (FramePicker), and no pass ever waits for a
frame. So the picture and the estimate belong to the same frame (frameLag 0). Its pitch is the calibration plus this
frame's nose dive (finder.DivePitch) and finder.find() reports the bright bands across the car's path. How a band
reads over an approach is worked out next to it (HL-FEAT(line-model)): line_track.py follows the bands along
the road, a small trained model (line_model.py) says which are stop lines, and the message says where the car would stop for the
nearest one. sign_watch.py works out, for the log, where a stop for a sign the camera did not report would have been (HL-FEAT(sign-watch)).
"""
import time
from dataclasses import dataclass

ENABLED_KEY = "StopLineLog"
SERVICE = "stopLineSP"
CAMERA_SERVER = "camerad"
NICE = 10
CORES = (0, 1, 2, 3)        # the small cores; 4 to 7 belong to controls, the screen, the camera and the driving model

HOLD_S = 3.0                # keep looking this long after the last reason to (the car's camera repeats its report about once a second)
FRESH_S = 0.5               # an input older than this against the model's frame is not used (the stop-sign feature's own limit)
MOVING_V = 0.3              # m/s: slower is standing; a standing car sees the same picture again
HEARTBEAT_S = 1.0           # a message this often when no frame is being read
PACE = 1.0                  # idle time after a frame, as a multiple of the time the frame took
MISSES_MAX = 3              # passes in a row without a camera frame before that is said (noFrame)
LAG_MAX = 1                 # frames between the picture and the motion estimate for its pitch to be used
CONNECT_EVERY_S = 1.0       # how often the camera stream is tried while it is not there

TRIGGER_SIGN, TRIGGER_PLAN = 1, 2
IDLE, LOOKING, STANDING, NO_CALIBRATION, NO_CAMERA, NO_FRAME = 0, 1, 2, 3, 4, 5   # stopLineSP.State
NO_STREAM = "no stream"     # what a frame source returns when the camera's picture stream is not there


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
  plan: object = None                         # HL-FEAT(sign-watch): sign_watch.Plan, the plan's slowest point
  signal: bool = False                        # ... a turn signal, or the model was given a turn
  car: object = None                          # ... (distance, speed) of the car ahead, None without one


@dataclass
class Frame:
  y: object                                   # the picture's brightness, indexed [row, column]
  width: int
  height: int
  frame_id: int
  timestamp_eof: int


class StopLineShadow:
  """the decisions of one pass, without any messaging: step() returns the fields of a message to send, or None."""

  def __init__(self, get_frame, clock=time.perf_counter, lines=None, watch=None):
    from openpilot.sunnypilot.stop_line import finder, line_track, sign_watch
    self._finder = finder
    self._watch = watch if watch is not None else sign_watch.SafeWatch()
    self._lines = lines if lines is not None else line_track.LineWatch()
    self._get_frame = get_frame               # (frame number wanted) -> Frame, None (no frame to read) or NO_STREAM
    self._clock = clock
    self._dive = finder.DivePitch()
    self._look_until = -1.0
    self._trigger = 0
    self._not_before = -1.0
    self._last_sent = None
    self._last_state = None
    self._last_pose = None                    # when the dive estimate was last fed
    self._skipped = 0
    self._misses = 0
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
    out = {"version": self._finder.VERSION, "state": state, "trigger": trigger, "faults": min(self.faults, 2 ** 32 - 1)}
    out.update(self._lines.fields())           # HL-FEAT(line-model): also while standing, where the car is then is the point of it
    out.update(self._watch.fields())           # HL-FEAT(sign-watch)
    out.update(fields)
    return out

  def _heartbeat(self, inp: Inputs, state: int, trigger: int) -> dict | None:
    """a message without a reading: at once when the state changes, then once every HEARTBEAT_S."""
    if state == self._last_state and self._last_sent is not None and 0.0 <= inp.now - self._last_sent < HEARTBEAT_S:
      return None
    self._last_sent, self._last_state = inp.now, state
    return self._message(state, trigger)

  def _pitch(self, inp: Inputs, pose) -> tuple[float, int]:
    """this pass's pitch. Called on every pass that has a new motion estimate while looking, also when the frame is not
    read, so the estimate's short average runs over frames in time, not over the frames that happened to be read."""
    dt = (inp.now - self._last_pose) if self._last_pose is not None else 0.0
    self._last_pose = inp.now
    return self._dive.update(inp.pitch, pose, inp.v_ego, inp.a_ego, dt)

  def step(self, inp: Inputs) -> dict | None:
    f = self._finder
    trigger = self._reason(inp)
    state = self._state(inp, trigger)
    self._lines.advance(inp.now, inp.v_ego, state != IDLE)     # on every pass: at a red light the reason to look ends once the car stands
    line = self._lines.fields()                # HL-FEAT(sign-watch): 2 = line_track.LINE
    self._watch.step(inp.now, inp.v_ego, inp.sign, inp.signal, inp.plan, inp.car,
                     line["wouldStopIn"] if line.get("lineState") == 2 else None, line.get("lineLooks", 0))
    if state != LOOKING:
      self._skipped = self._misses = 0         # the counts belong to one run of looking
      if state != NO_FRAME:
        self._dive.reset()                     # the next look starts without an old dive estimate
        self._last_pose = None
      return self._heartbeat(inp, state, trigger)
    own_pose = f.pose_pitch(inp.trans_x, inp.trans_z)
    if inp.now < self._not_before:
      self._pitch(inp, own_pose)               # keep the dive estimate in step with the frames
      self._skipped += 1
      return None
    t0 = self._clock()
    frame = self._get_frame(inp.pose_frame_id)
    if frame is NO_STREAM:
      return self._heartbeat(inp, NO_CAMERA, trigger)
    if frame is None:                          # none for this estimate (yet): a frame that came early waits one pass
      self._pitch(inp, own_pose)
      self._misses += 1
      if self._misses < MISSES_MAX:
        self._skipped += 1
        return None
      return self._heartbeat(inp, NO_FRAME, trigger)
    self._misses = 0
    cam = inp.camera
    if frame.width != cam.width or frame.height != cam.height or frame.y.shape[0] < cam.height or frame.y.shape[1] < cam.width:
      return self._heartbeat(inp, NO_CAMERA, trigger)     # not the picture this camera type is known to give
    lag = int(frame.frame_id) - int(inp.pose_frame_id)
    pitch, source = self._pitch(inp, own_pose if abs(lag) <= LAG_MAX else None)
    found = f.find(frame.y, cam, inp.roll, pitch, inp.yaw, inp.height)
    scores = self._lines.read(found, frame.y, cam, inp.roll, pitch, inp.yaw, inp.height)
    took = max(0.0, self._clock() - t0)
    self._not_before = inp.now + (1.0 + PACE) * took
    self._last_sent, self._last_state = inp.now, LOOKING
    out = self._message(LOOKING, trigger, frameId=int(frame.frame_id) & 0xFFFFFFFF, timestampEof=int(frame.timestamp_eof),
                        frameLag=max(-128, min(127, lag)), pitch=float(pitch), pitchSource=int(source), height=float(inp.height),
                        execTimeMs=1000.0 * took, skipped=min(self._skipped, 65535),
                        bands=[{"distance": float(b[0]), "contrast": float(b[1]), "score": float(b[2]), "step": float(b[3]), "slant": float(b[4]),
                                "looked": i in scores, "modelScore": scores.get(i, 0.0)} for i, b in enumerate(found)])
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
  from openpilot.sunnypilot.stop_line.sign_watch import plan_of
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
    if (sm.recv_frame["extrinsicsCalibration"] > 0 and str(cal.calStatus) == "calibrated" and len(cal.rpyCalib) == 3
        and len(cal.height) >= 1):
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
      inp.plan = plan_of(md.position.x, md.velocity.x)
  except Exception:
    inp.plan_stop, inp.plan = False, None
  try:                                         # HL-FEAT(sign-watch): the turn signal, and the turn the model was given
    if fresh("carState"):
      inp.signal = bool(sm["carState"].leftBlinker or sm["carState"].rightBlinker)
    if fresh("modelDataV2SP"):
      turn = sm["modelDataV2SP"].laneTurnDirection
      inp.signal = inp.signal or int(getattr(turn, "raw", turn)) != 0
  except Exception:
    pass
  try:
    if fresh("radarState") and sm["radarState"].leadOne.present:
      inp.car = (float(sm["radarState"].leadOne.dRel), float(sm["radarState"].leadOne.vLead))
  except Exception:
    inp.car = None
  try:
    if sm.recv_frame["deviceState"] > 0 and sm.recv_frame["narrowRoadCameraState"] > 0:
      inp.camera = camera_for(str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor))
  except Exception:
    inp.camera = None
  return inp


def be_polite(nice=None, set_affinity=None) -> None:
  """low priority and the small cores, before anything heavy is loaded. Where either is not possible the scheduler decides."""
  import os
  try:
    (nice or os.nice)(NICE)
  except OSError:
    pass
  try:
    (set_affinity or os.sched_setaffinity)(0, CORES)       # Linux only
  except (AttributeError, OSError, ValueError):
    pass


def camera_lookup():
  """(device type, sensor) -> finder.Camera of the narrow road camera, or None for a pair that is not known."""
  from openpilot.common.transformations.camera import DEVICE_CAMERAS
  from openpilot.sunnypilot.stop_line import finder
  known: dict = {}

  def camera_for(device_type: str, sensor: str):
    key = (device_type, sensor)
    if key not in known:
      try:
        c = DEVICE_CAMERAS[key].narrow_road
        known[key] = finder.Camera.from_sensor(c.width, c.height, c.focal_length)
      except KeyError:
        known[key] = None
    return known[key]

  return camera_for


class FramePicker:
  """Which camera frame a pass reads. The stream hands over only the newest frame that has arrived since the last pass. If
  that is the frame the motion estimate is for, it is read. If it is a newer one (this pass started late), it is kept
  for the pass its own estimate arrives in, and this pass reads nothing: one pass is lost, and the picture and the pitch
  stay those of one frame. A frame older than the wanted one is read as it is (the caller sees the difference)."""

  def __init__(self):
    self.held = None

  def pick(self, new, want: int):
    held = self.held
    if new is not None and new.frame_id == want:
      self.held = None
      return new
    if held is not None and held.frame_id == want:
      self.held = new                          # a newer one (or nothing) waits in its place
      return held
    ahead = new if new is not None else held   # the newest frame there is
    if ahead is not None and ahead.frame_id > want:
      self.held = ahead                        # it waits for its own estimate
      return None
    self.held = None
    return new                                 # older than wanted: as it is, or nothing


def frame_source(server: str = CAMERA_SERVER, clock=time.monotonic):
  """get_frame(wanted frame number) for StopLineShadow, reading the narrow road camera's stream: a Frame, None when there
  is no frame to read in this pass, or NO_STREAM when the stream is not there. It never waits for a frame."""
  import numpy as np
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType

  state: list = [None, -1e9]                   # the client (made once: a dropped client keeps its reader slot) and the last try
  picker = FramePicker()

  def get_frame(want: int):
    client = state[0]
    if client is None or not client.is_connected():
      picker.held = None                       # connecting maps the buffers afresh: a kept view must not outlive that
      if clock() - state[1] < CONNECT_EVERY_S:
        return NO_STREAM
      state[1] = clock()
      if client is None:
        if VisionStreamType.VISION_STREAM_NARROW_ROAD not in VisionIpcClient.available_streams(server, block=False):
          return NO_STREAM
        client = state[0] = VisionIpcClient(server, VisionStreamType.VISION_STREAM_NARROW_ROAD, True)   # True: only the newest frame
      if not client.connect(False):
        return NO_STREAM
    buf = client.recv(0)                       # 0: what is already there, never a wait
    new = None
    if buf is not None:
      rows = buf.uv_offset // buf.stride       # the brightness plane comes first in the buffer, stride bytes to a row
      y = np.frombuffer(buf.data, dtype=np.uint8, count=rows * buf.stride).reshape((rows, buf.stride))   # no copy
      y.setflags(write=False)                  # the buffer is the one the driving model reads: never written through here
      new = Frame(y, int(buf.width), int(buf.height), int(client.frame_id), int(client.timestamp_eof))
    return picker.pick(new, int(want))

  return get_frame


SUBSCRIPTIONS = ("cameraOdometry", "extrinsicsCalibration", "carState", "carStateSP", "modelV2", "narrowRoadCameraState", "deviceState",
                 "radarState", "modelDataV2SP")   # HL-FEAT(sign-watch): the last two


def make_step(sm, pm, shadow: StopLineShadow, camera_for, planned_stop, clock=time.monotonic):
  """one pass against real subscriptions: wait for the driving model's frame (or 100 ms), decide, send."""
  import openpilot.cereal.messaging as messaging

  def step(faults: int) -> None:
    shadow.faults = faults
    sm.update(100)
    fields = shadow.step(read_inputs(sm, clock(), camera_for, planned_stop))
    if fields is not None:
      msg = messaging.new_message(SERVICE, valid=True)
      fill(msg.stopLineSP, fields)
      pm.send(SERVICE, msg)

  return step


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
  be_polite()

  import openpilot.cereal.messaging as messaging
  from openpilot.common.swaglog import cloudlog
  from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import sign_planned_stop
  from openpilot.sunnypilot.stop_line.line_track import LineWatch
  from openpilot.sunnypilot.stop_line.sign_watch import SafeWatch

  sm = messaging.SubMaster(list(SUBSCRIPTIONS), poll="cameraOdometry")
  pm = messaging.PubMaster([SERVICE])
  shadow = StopLineShadow(frame_source(), lines=LineWatch(report=cloudlog.error), watch=SafeWatch(report=cloudlog.error))
  loop(make_step(sm, pm, shadow, camera_lookup(), sign_planned_stop), cloudlog.error, lambda: time.sleep(0.05))


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    run()
  except Exception as e:     # nothing but the manager's interrupt leaves this process with a report
    cloudlog.error(f"stop_line: stopped {type(e).__name__}")


if __name__ == "__main__":
  main()
