"""HL-FEAT(stop-line): the program's real parts against a real camera-frame server and real messages, in this process and
in a message namespace of its own (OpenpilotPrefix), so nothing of a running system is touched: the camera client and its
buffer (laid out as on the comma four: rows 1408 bytes wide for a 1344 wide picture), the subscriptions, the pass, and
the message as a subscriber receives it."""
import gc
import os
import time
import unittest

import numpy as np

import openpilot.cereal.messaging as messaging
from msgq.visionipc import VisionIpcClient, VisionIpcServer
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import sign_planned_stop
from openpilot.sunnypilot.stop_line import finder as F
from openpilot.sunnypilot.stop_line import stop_lined as D
from openpilot.sunnypilot.stop_line.tests import scenes as S

W, H, STRIDE, Y_ROWS, SIZE = 1344, 760, 1408, 768, 2428928
UV_OFFSET = STRIDE * Y_ROWS
STREAM = VisionStreamType.VISION_STREAM_NARROW_ROAD
SERVER = "stoplinetest"                      # never "camerad"


def camera_buffer(img: np.ndarray) -> bytes:
  buf = np.full(SIZE, 128, dtype=np.uint8)
  y = buf[:UV_OFFSET].reshape(Y_ROWS, STRIDE)
  y[:] = 255                                 # the padding beside and below the picture: must never be read
  y[:H, :W] = img
  return buf.tobytes()


FRAMES = {at: camera_buffer(S.render(paints=[S.line(at)], noise=2.0)) for at in (16.0, 12.0)}


class Live:
  """`with Live() as r:` = a camera-frame server, the program's inputs and its real pass, inside a message namespace of its own.
  Everything is set up and taken down inside the test's own `with`: the release gate runs a test without its cleanup hooks."""

  def __enter__(self):
    self.prefix = OpenpilotPrefix()
    self.prefix.__enter__()
    try:
      self._start()
    except BaseException:
      self.__exit__(None, None, None)
      raise
    return self

  def __exit__(self, *exc):
    for name in ("step", "shadow", "sm", "out", "pm", "pm_out", "server"):
      self.__dict__.pop(name, None)            # the sockets and the server's listener go with their last reference
    gc.collect()
    self.prefix.__exit__(None, None, None)
    return False

  def _start(self):
    self.server = VisionIpcServer(SERVER)
    self.server.create_buffers_with_sizes(STREAM, 4, W, H, SIZE, STRIDE, UV_OFFSET)
    self.server.start_listener()
    for _ in range(200):
      if STREAM in VisionIpcClient.available_streams(SERVER, block=False):
        break
      time.sleep(0.01)
    self.pm = messaging.PubMaster(list(D.SUBSCRIPTIONS))
    self.out = messaging.sub_sock(D.SERVICE, conflate=False, timeout=100)
    self.sm = messaging.SubMaster(list(D.SUBSCRIPTIONS), poll="cameraOdometry")
    # the test's passes follow each other at once, so the two clocks are the test's: 50 ms from pass to pass, 1 ms a frame
    self.now, self.work = [100.0], [0.0]
    self.shadow = D.StopLineShadow(D.frame_source(SERVER), clock=self.tick_work)
    self.pm_out = messaging.PubMaster([D.SERVICE])
    self.step = D.make_step(self.sm, self.pm_out, self.shadow, D.camera_lookup(), sign_planned_stop, clock=self.tick_pass)
    self.n = 500
    time.sleep(0.05)                          # the subscriptions are in place
    for _ in range(3):                        # the first passes: a subscription counts a message only from its second pass on
      self.one_pass(sign=False)
    assert self.one_pass() == []              # the first look connects to the stream: the frame sent before that is not its

  def tick_pass(self):
    self.now[0] += 0.05
    return self.now[0]

  def tick_work(self):
    self.work[0] += 0.001
    return self.work[0]

  def frame(self, at=12.0):
    self.n += 1
    self.server.send(STREAM, FRAMES[at], self.n, 1_000_000 * self.n - 11_000_000, 1_000_000 * self.n)
    return self.n

  def estimate(self, n, sign=True, v=8.0):
    send = self.pm.send
    m = messaging.new_message("narrowRoadCameraState")
    m.narrowRoadCameraState.sensor = "os04c10"
    send("narrowRoadCameraState", m)
    m = messaging.new_message("deviceState")
    m.deviceState.deviceType = "mici"
    send("deviceState", m)
    m = messaging.new_message("extrinsicsCalibration")
    m.extrinsicsCalibration.calStatus = "calibrated"
    m.extrinsicsCalibration.rpyCalib = [S.ROLL, S.PITCH, S.YAW]
    m.extrinsicsCalibration.height = [S.HEIGHT]
    send("extrinsicsCalibration", m)
    m = messaging.new_message("carState")
    m.carState.vEgo = v
    send("carState", m)
    m = messaging.new_message("carStateSP")
    m.carStateSP.stopSignCam = sign
    send("carStateSP", m)
    m = messaging.new_message("modelV2")
    m.modelV2.position.x = [0.0, 20.0, 40.0]
    m.modelV2.velocity.x = [8.0, 8.0, 8.0]
    send("modelV2", m)
    m = messaging.new_message("cameraOdometry")
    m.cameraOdometry.frameId = n
    m.cameraOdometry.trans = [8.0, 0.0, 0.0]
    send("cameraOdometry", m)

  def one_pass(self, at=12.0, **kw):
    """a frame, the driving model's estimate for it, one pass of the program; returns what it sent."""
    self.estimate(self.frame(at), **kw)
    return self.passes()

  def passes(self, step=None):
    (step or self.step)(0)
    return [e.stopLineSP for e in messaging.drain_sock(self.out)]


class TestTheRealStreamAndMessages(unittest.TestCase):
  def test_a_reading_goes_from_the_camera_buffer_to_a_subscriber(self):
    with Live() as r:
      got = r.one_pass(at=12.0)
      self.assertEqual(len(got), 1)
      m = got[0]
      self.assertEqual((str(m.state), m.trigger, m.frameId, m.timestampEof, m.frameLag, m.version),
                       ("looking", D.TRIGGER_SIGN, r.n, 1_000_000 * r.n, 0, F.VERSION))
      self.assertEqual((str(m.pitchSource), m.faults, m.skipped), ("motion", 0, 1))   # 1: the pass that connected
      self.assertAlmostEqual(m.pitch, S.PITCH, places=5)
      self.assertAlmostEqual(m.height, S.HEIGHT, places=5)
      self.assertEqual(len(m.bands), 1)                              # the 255 padding of the buffer was not read as paint
      self.assertAlmostEqual(m.bands[0].distance, 12.225, delta=0.05)
      self.assertGreaterEqual(m.bands[0].score, F.SCORE_LOCK)
      self.assertAlmostEqual(m.execTimeMs, 1.0, places=3)

  def test_every_frame_is_read_with_its_own_estimate_and_the_line_is_followed(self):
    with Live() as r:
      seen = []
      for at in (16.0, 16.0, 12.0, 12.0, 12.0):
        got = r.one_pass(at=at)
        self.assertEqual(len(got), 1)
        seen.append((got[0].frameId - r.n, got[0].frameLag, round(got[0].bands[0].distance, 1)))
      self.assertEqual(seen, [(0, 0, 16.2), (0, 0, 16.2), (0, 0, 12.2), (0, 0, 12.2), (0, 0, 12.2)])

  def test_a_pass_that_starts_late_does_not_mix_two_frames(self):
    with Live() as r:
      self.assertEqual(len(r.one_pass()), 1)
      n = r.frame(at=16.0)
      newer = r.frame(at=12.0)                                       # the next frame is already there when the pass begins
      r.estimate(n)
      self.assertEqual(r.passes(), [])                               # the newer frame is kept; nothing is read against n
      r.estimate(newer)
      got = r.passes()
      self.assertEqual(len(got), 1)
      self.assertEqual((got[0].frameId, got[0].frameLag, got[0].skipped), (newer, 0, 1))
      self.assertAlmostEqual(got[0].bands[0].distance, 12.225, delta=0.05)
      self.assertEqual(len(r.one_pass()), 1)                         # and it is back in step

  def test_without_a_reason_and_standing_it_reads_nothing(self):
    with Live() as r:
      self.assertEqual([str(m.state) for m in r.one_pass(sign=True)], ["looking"])
      self.assertEqual([str(m.state) for m in r.one_pass(sign=True, v=0.0)], ["standing"])
      self.assertEqual(r.one_pass(sign=True, v=0.0), [])

  def test_the_picture_cannot_be_written_through_the_programs_view(self):
    with Live() as r:
      get_frame = D.frame_source(SERVER)
      self.assertIsNone(get_frame(0))                                # connects; a frame sent before that is not this client's
      n = r.frame()
      frame = get_frame(n)
      self.assertEqual((frame.frame_id, frame.width, frame.height, frame.y.shape), (n, W, H, (Y_ROWS, STRIDE)))
      self.assertFalse(frame.y.flags.writeable)
      with self.assertRaises(ValueError):
        frame.y[0, 0] = 1
      self.assertIsNone(get_frame(n + 1))                            # nothing new: it does not wait
      del frame, get_frame

  def test_a_stream_that_is_not_there(self):
    with Live() as r:
      clock = [0.0]
      get_frame = D.frame_source("stoplinenone", clock=lambda: clock[0])
      self.assertIs(get_frame(1), D.NO_STREAM)
      clock[0] = 0.5
      self.assertIs(get_frame(1), D.NO_STREAM)                       # not tried again before a second has passed
      shadow = D.StopLineShadow(get_frame)
      step = D.make_step(r.sm, r.pm_out, shadow, D.camera_lookup(), sign_planned_stop, clock=r.tick_pass)
      r.estimate(r.frame())
      self.assertEqual([str(m.state) for m in r.passes(step)], ["noCamera"])

  def test_nothing_of_the_namespace_is_left_behind(self):
    before = os.environ.get("OPENPILOT_PREFIX")
    with Live() as r:
      inside = os.environ.get("OPENPILOT_PREFIX")
      path = r.prefix.msgq_path
      self.assertTrue(os.path.isdir(path))
      self.assertNotEqual(inside, before)
    self.assertEqual(os.environ.get("OPENPILOT_PREFIX"), before)
    self.assertFalse(os.path.exists(path))


if __name__ == "__main__":
  unittest.main()
