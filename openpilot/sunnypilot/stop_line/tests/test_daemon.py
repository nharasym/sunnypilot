"""HL-FEAT(stop-line): the logged-only program's decisions, pass by pass, on painted test frames. No camera, no sockets."""
import unittest

import numpy as np

from openpilot.cereal import custom, log
import openpilot.cereal.messaging as messaging
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import sign_planned_stop
from openpilot.sunnypilot.stop_line import finder as F
from openpilot.sunnypilot.stop_line import line_track as T
from openpilot.sunnypilot.stop_line import stop_lined as D
from openpilot.sunnypilot.stop_line.tests import scenes as S

IMG = S.render(paints=[S.line(12.0)], noise=2.0)


class Rig:
  """a StopLineShadow with a frame source and a clock the test controls."""

  def __init__(self, img=IMG, took=0.010):
    self.img, self.took = img, took
    self.frame_id = 100
    self.frames_read = 0
    self.give_frame = True
    self.wanted = []
    self._clock = 0.0
    self.shadow = D.StopLineShadow(self.get_frame, clock=self.clock)
    self.now = 50.0

  def clock(self):
    self._clock += self.took              # read before and after a frame: the frame "took" self.took
    return self._clock

  def get_frame(self, want):
    self.frames_read += 1
    self.wanted.append(want)
    if self.give_frame is not True:
      return self.give_frame                 # None (no frame in this pass) or D.NO_STREAM
    return D.Frame(self.img, S.COMMA_FOUR.width, S.COMMA_FOUR.height, self.frame_id, 123_000_000 + self.frame_id)

  def inputs(self, **kw) -> D.Inputs:
    base = {"now": self.now, "new_pose": True, "pose_frame_id": self.frame_id, "trans_x": 8.0, "trans_z": 0.0, "calibrated": True,
            "roll": S.ROLL, "pitch": S.PITCH, "yaw": S.YAW, "height": S.HEIGHT, "v_ego": 8.0, "a_ego": 0.0, "sign": True,
            "plan_stop": False, "camera": S.COMMA_FOUR}
    base.update(kw)
    return D.Inputs(**base)

  def step(self, dt=0.05, **kw):
    self.now += dt
    self.frame_id += 1
    return self.shadow.step(self.inputs(**kw))


class TestWhenItLooks(unittest.TestCase):
  def test_with_the_cars_camera_reporting_a_stop_sign_it_reads_the_frame_and_reports_the_line(self):
    rig = Rig()
    out = rig.step()
    self.assertEqual((out["state"], out["trigger"]), (D.LOOKING, D.TRIGGER_SIGN))
    self.assertEqual(len(out["bands"]), 1)
    self.assertAlmostEqual(out["bands"][0]["distance"], 12.225, delta=0.05)
    self.assertGreaterEqual(out["bands"][0]["score"], F.SCORE_LOCK)
    self.assertEqual((out["frameId"], out["timestampEof"], out["frameLag"]), (101, 123_000_101, 0))
    self.assertEqual(out["version"], F.VERSION)
    self.assertAlmostEqual(out["height"], S.HEIGHT)
    self.assertAlmostEqual(out["execTimeMs"], 10.0, places=6)

  def test_with_openpilots_plan_showing_a_stop_it_looks_too_and_says_which_reason(self):
    rig = Rig()
    self.assertEqual(rig.step(sign=False, plan_stop=True)["trigger"], D.TRIGGER_PLAN)
    self.assertEqual(rig.step(sign=True, plan_stop=True)["trigger"], D.TRIGGER_SIGN | D.TRIGGER_PLAN)

  def test_with_no_reason_it_reads_no_frame_and_says_so_once_a_second(self):
    rig = Rig()
    sent = [rig.step(sign=False) for _ in range(59)]                 # just under 3 s of passes
    got = [m for m in sent if m is not None]
    self.assertEqual(len(got), 3)                                    # the first pass, then one a second
    self.assertEqual({(m["state"], m["trigger"]) for m in got}, {(D.IDLE, 0)})
    self.assertTrue(all("bands" not in m and "frameId" not in m for m in got))
    self.assertEqual(rig.frames_read, 0)

  def test_it_keeps_looking_for_3_s_after_the_last_reason_with_that_reason(self):
    rig = Rig()
    rig.step()
    states = [rig.step(sign=False) for _ in range(58)]               # 2.9 s after the reason went
    self.assertTrue(all(m["state"] == D.LOOKING and m["trigger"] == D.TRIGGER_SIGN for m in states))
    rig.step(sign=False)
    rig.step(sign=False)                                             # 3.0 s
    after = [rig.step(sign=False) for _ in range(30)]                # 3.05 s to 4.5 s
    self.assertEqual([(m["state"], m["trigger"]) for m in after if m is not None], [(D.IDLE, 0), (D.IDLE, 0)])
    self.assertIsNotNone(after[0])                                   # the change of state is said at once
    self.assertEqual(D.HOLD_S, 3.0)

  def test_a_standing_car_is_not_read(self):
    rig = Rig()
    out = rig.step(v_ego=0.29)
    self.assertEqual((out["state"], out["trigger"]), (D.STANDING, D.TRIGGER_SIGN))
    self.assertEqual(rig.frames_read, 0)
    self.assertEqual(rig.step(v_ego=float("nan")), None)             # the same state, inside the same second: nothing to send
    self.assertEqual(rig.frames_read, 0)
    self.assertEqual(rig.step(v_ego=0.3)["state"], D.LOOKING)


class TestWhenItCannotLook(unittest.TestCase):
  def test_without_a_calibration(self):
    for bad in ({"calibrated": False}, {"pitch": float("nan")}, {"height": float("inf")}, {"height": 0.0}, {"yaw": float("nan")}):
      rig = Rig()
      self.assertEqual(rig.step(**bad)["state"], D.NO_CALIBRATION, bad)
      self.assertEqual(rig.frames_read, 0)

  def test_with_a_camera_type_it_does_not_know(self):
    rig = Rig()
    self.assertEqual(rig.step(camera=None)["state"], D.NO_CAMERA)
    self.assertEqual(rig.frames_read, 0)

  def test_with_a_picture_of_another_size_than_that_camera_gives(self):
    rig = Rig(img=S.render(S.LOW_RES))                               # a 526x330 picture handed over as the full camera's
    out = rig.shadow.step(rig.inputs())
    self.assertEqual(out["state"], D.NO_CAMERA)
    small = Rig()
    small.get_frame = lambda want: D.Frame(IMG[:400], 1344, 760, 1, 1)   # fewer rows in the buffer than the picture has
    small.shadow._get_frame = small.get_frame
    self.assertEqual(small.shadow.step(small.inputs())["state"], D.NO_CAMERA)

  def test_without_a_new_frame_from_the_driving_model(self):
    rig = Rig()
    self.assertEqual(rig.step(new_pose=False)["state"], D.NO_FRAME)
    self.assertEqual(rig.frames_read, 0)

  def test_a_pass_or_two_without_a_camera_frame_is_passed_over_quietly_the_third_is_said(self):
    rig = Rig()
    rig.step()
    rig.give_frame = None
    self.assertEqual([rig.step(), rig.step()], [None, None])         # e.g. a frame that came early waits for its own estimate
    self.assertEqual(rig.step()["state"], D.NO_FRAME)
    self.assertEqual(rig.step(), None)                               # then once a second, not on every pass
    rig.give_frame = True
    out = rig.step()
    self.assertEqual((out["state"], out["skipped"]), (D.LOOKING, 2))
    self.assertEqual(D.MISSES_MAX, 3)

  def test_one_missing_frame_does_not_interrupt_the_readings(self):
    rig = Rig()
    got = []
    for n in range(12):
      rig.give_frame = None if n in (4, 8) else True
      got.append(rig.step())
    self.assertEqual([m is not None for m in got], [n not in (4, 8) for n in range(12)])
    self.assertTrue(all(m["state"] == D.LOOKING for m in got if m is not None))
    self.assertEqual([m["skipped"] for m in got if m is not None], [0, 0, 0, 0, 1, 0, 0, 1, 0, 0])

  def test_without_the_cameras_picture_stream(self):
    rig = Rig()
    rig.give_frame = D.NO_STREAM
    self.assertEqual(rig.step()["state"], D.NO_CAMERA)
    self.assertEqual(rig.step(), None)

  def test_it_asks_for_the_frame_of_the_motion_estimate(self):
    rig = Rig()
    rig.step()
    rig.step()
    self.assertEqual(rig.wanted, [101, 102])


class TestItsShareOfTheProcessor(unittest.TestCase):
  def test_a_frame_that_took_10_ms_lets_it_read_every_frame(self):
    rig = Rig(took=0.010)
    out = [rig.step() for _ in range(20)]
    self.assertTrue(all(m is not None and m["skipped"] == 0 for m in out))

  def test_a_frame_that_took_30_ms_makes_it_read_every_second_frame(self):
    rig = Rig(took=0.030)
    out = [rig.step() for _ in range(20)]
    self.assertEqual([m is not None for m in out], [True, False] * 10)
    self.assertEqual([m["skipped"] for m in out if m is not None], [0] + [1] * 9)

  def test_the_count_of_passed_over_frames_belongs_to_one_run_of_looking(self):
    rig = Rig(took=0.030)
    for _ in range(3):
      rig.step()                                                     # read, passed over, read
    rig.step()                                                       # passed over ...
    idle = [rig.step(sign=False, plan_stop=False, dt=3.1)]           # ... and the reason is gone
    self.assertEqual(idle[0]["state"], D.IDLE)
    self.assertNotIn("skipped", idle[0])
    again = rig.step()
    self.assertEqual((again["state"], again["skipped"]), (D.LOOKING, 0))

  def test_the_time_of_a_frame_includes_fetching_it(self):
    rig = Rig(took=0.010)
    calls = []
    real = rig.get_frame
    rig.shadow._get_frame = lambda want: (calls.append(rig._clock), real(want))[1]
    out = rig.step()
    self.assertEqual(calls, [0.010])                                 # the clock was started before the frame was fetched
    self.assertAlmostEqual(out["execTimeMs"], 10.0, places=6)

  def test_it_never_takes_more_than_half_a_core_however_slow_a_frame_is(self):
    for took in (0.005, 0.020, 0.045, 0.080, 0.200, 0.700):
      rig = Rig(took=took)
      looked = sum(1 for _ in range(400) if rig.step() is not None)   # 20 s of frames, the first of them read
      self.assertLessEqual((looked - 1) * took / 20.0, 0.50 + 1e-9, took)
      self.assertGreaterEqual(looked * took / 20.0, min(0.24, took / 0.05 - 1e-9), took)   # and it does not idle more than it must
    self.assertEqual(D.PACE, 1.0)


class TestThePitchItUses(unittest.TestCase):
  def test_the_motion_estimate_of_the_same_frame(self):
    rig = Rig()
    out = rig.step(trans_x=8.0, trans_z=-0.056)                      # travelling 7 mrad upward in the camera's frame
    self.assertAlmostEqual(out["pitch"], S.PITCH + 0.007, places=5)
    self.assertEqual(out["pitchSource"], F.PITCH_POSE)

  def test_a_picture_one_frame_newer_than_the_estimate_still_uses_it_and_says_so(self):
    rig = Rig()
    rig.now += 0.05
    out = rig.shadow.step(rig.inputs(pose_frame_id=rig.frame_id - 1, trans_z=-0.056))
    self.assertEqual((out["frameLag"], out["pitchSource"]), (1, F.PITCH_POSE))

  def test_a_picture_two_frames_away_from_the_estimate_falls_back_to_the_braking(self):
    for lag in (2, -2, 40):
      rig = Rig()
      rig.now += 0.05
      out = rig.shadow.step(rig.inputs(pose_frame_id=rig.frame_id - lag, trans_z=-0.056, a_ego=-2.0))
      self.assertEqual(out["frameLag"], lag)
      self.assertEqual(out["pitchSource"], F.PITCH_ACCEL)
      self.assertAlmostEqual(out["pitch"], S.PITCH + F.NOSE_DIVE * 2.0, places=5)

  def test_a_frame_number_gap_too_big_for_the_field_is_capped(self):
    rig = Rig()
    rig.now += 0.05
    self.assertEqual(rig.shadow.step(rig.inputs(pose_frame_id=rig.frame_id - 5000))["frameLag"], 127)

  def test_the_dive_estimate_follows_every_frame_also_the_ones_not_read(self):
    rig = Rig(took=0.030)                                            # every second frame is read
    out = [rig.step(trans_x=8.0, trans_z=-8.0 * p) for p in (0.003, 0.006, 0.009, 0.012, 0.015)]
    self.assertEqual([m is not None for m in out], [True, False, True, False, True])
    # the average of the last three frames in time, not of the last three that were read
    self.assertAlmostEqual(out[2]["pitch"] - S.PITCH, 0.006, places=4)
    self.assertAlmostEqual(out[4]["pitch"] - S.PITCH, 0.012, places=4)

  def test_a_gap_in_the_driving_models_frames_starts_the_dive_estimate_again(self):
    rig = Rig()
    for _ in range(4):
      rig.step(trans_z=-0.16)                                        # 20 mrad of dive
    for _ in range(18):
      rig.step(new_pose=False)                                       # 0.9 s without a frame from the driving model
    out = rig.step(trans_z=0.0)
    self.assertEqual(out["state"], D.LOOKING)
    self.assertAlmostEqual(out["pitch"], S.PITCH, places=6)          # not averaged with the dive from before the gap

  def test_after_a_pause_the_dive_estimate_starts_again(self):
    rig = Rig()
    for _ in range(5):
      rig.step(trans_z=-0.16)                                        # 20 mrad of dive
    for _ in range(80):
      rig.step(sign=False)                                           # the reason goes, the hold runs out
    out = rig.step(trans_z=0.0)
    self.assertAlmostEqual(out["pitch"], S.PITCH, places=6)


class TestTheMessage(unittest.TestCase):
  def test_a_reading_fills_the_message_and_reads_back(self):
    rig = Rig(img=S.render(paints=[S.line(10.0), S.line(14.0)], noise=2.0))
    rig.shadow.faults = 3
    fields = rig.step()
    msg = messaging.new_message(D.SERVICE, valid=True)
    D.fill(msg.stopLineSP, fields)
    r = log.Event.from_bytes(msg.to_bytes())
    with r as ev:
      m = ev.stopLineSP
      self.assertEqual(ev.which(), "stopLineSP")
      self.assertEqual((m.version, str(m.state), m.trigger, m.frameId, m.timestampEof, m.frameLag), (F.VERSION, "looking", 1, 101, 123_000_101, 0))
      self.assertEqual((str(m.pitchSource), m.skipped, m.faults), ("motion", 0, 3))
      self.assertAlmostEqual(m.pitch, fields["pitch"], places=6)
      self.assertEqual(len(m.bands), 2)
      self.assertAlmostEqual(m.bands[0].distance, 10.225, delta=0.05)
      self.assertAlmostEqual(m.bands[1].distance, 14.225, delta=0.08)
      self.assertGreater(m.bands[0].score, 3.0)
      self.assertGreater(m.bands[0].contrast, 50.0)
      self.assertGreater(m.bands[1].step, m.bands[0].step)

  def test_a_once_a_second_message_fills_too(self):
    rig = Rig()
    msg = messaging.new_message(D.SERVICE, valid=True)
    D.fill(msg.stopLineSP, rig.step(sign=False))
    m = msg.stopLineSP
    self.assertEqual((str(m.state), m.trigger, len(m.bands), m.frameId, m.skipped, str(m.pitchSource)), ("idle", 0, 0, 0, 0, "calibration"))

  def test_the_programs_numbers_are_the_messages_names(self):
    states = custom.StopLineSP.State.schema.enumerants
    self.assertEqual(states, {"idle": D.IDLE, "looking": D.LOOKING, "standing": D.STANDING, "noCalibration": D.NO_CALIBRATION,
                              "noCamera": D.NO_CAMERA, "noFrame": D.NO_FRAME})
    self.assertEqual(custom.StopLineSP.PitchSource.schema.enumerants,
                     {"calibration": F.PITCH_CALIB, "motion": F.PITCH_POSE, "braking": F.PITCH_ACCEL})
    self.assertEqual((D.TRIGGER_SIGN, D.TRIGGER_PLAN), (1, 2))

  def test_every_field_the_program_sends_is_in_the_message_and_the_other_way_round(self):
    rig = Rig()
    sent = set(rig.step())
    self.assertEqual(sent, set(custom.StopLineSP.schema.fields))
    band = set(rig.step()["bands"][0])
    self.assertEqual(band, set(custom.StopLineSP.Band.schema.fields))

  def test_the_counters_stop_at_the_fields_size(self):
    rig = Rig()
    rig.shadow.faults = 2 ** 40
    rig.shadow._skipped = 10 ** 6
    rig.shadow._not_before = -1.0
    out = rig.step()
    self.assertEqual((out["faults"], out["skipped"]), (2 ** 32 - 1, 65535))
    D.fill(messaging.new_message(D.SERVICE).stopLineSP, out)        # fits


class Approach(Rig):
  """the painted line comes nearer as the car rolls; a stand-in for the model that gives the same score to everything"""
  class Model:
    def __init__(self, value):
      self.value, self.calls = value, 0

    def score(self, *_):
      self.calls += 1
      if self.value is None:
        raise RuntimeError("no score")
      return self.value

  def __init__(self, value=5.0, at=14.0):
    super().__init__(took=0.001)
    self.model, self.at = self.Model(value), at
    self.shadow = D.StopLineShadow(self.get_frame, clock=self.clock, lines=T.LineWatch(model=self.model))

  def roll(self, n, v=8.0, **kw):
    out = None
    for _ in range(n):
      self.at -= v * 0.05
      self.img = S.render(paints=[S.line(self.at)], noise=2.0, sub=1)
      out = self.step(v_ego=v, **kw) or out
    return out


class TestWhereItWouldStop(unittest.TestCase):   # HL-FEAT(line-model)
  def test_the_message_says_how_far_it_is_to_the_stop(self):
    rig = Approach()
    out = rig.roll(14)
    self.assertEqual((out["state"], out["lineState"], out["modelVersion"]), (D.LOOKING, T.LINE, 1))
    old = 8.0 * T.PICTURE_AGE_S                          # this rig hands over a picture of now; the road says it is a little old
    self.assertAlmostEqual(out["lineDistance"], rig.at + 0.225 - old, delta=0.1)
    self.assertAlmostEqual(out["wouldStopIn"], rig.at + 0.225 - old - 2.3, delta=0.15)

  def test_standing_right_after_the_approach_the_distance_stays(self):
    rig = Approach()
    rig.roll(14)
    last = [m for m in (rig.step(v_ego=0.0) for _ in range(60)) if m][-1]
    self.assertEqual((last["state"], last["lineState"]), (D.STANDING, T.LINE))
    self.assertAlmostEqual(last["wouldStopIn"], rig.at + 0.225 - 8.0 * T.PICTURE_AGE_S - 2.3, delta=0.15)
    D.fill(messaging.new_message(D.SERVICE).stopLineSP, last)

  def test_the_score_goes_to_the_band_that_was_looked_at_and_there_only(self):
    rig = Approach(value=3.25)
    seen = [b for _ in range(14) for b in (rig.roll(1) or {"bands": []})["bands"]]
    self.assertEqual({b["modelScore"] for b in seen if b["looked"]}, {3.25})
    self.assertEqual({b["modelScore"] for b in seen if not b["looked"]}, {0.0})
    self.assertEqual(sum(b["looked"] for b in seen), rig.model.calls)

  def test_the_model_gets_the_frames_own_pitch_and_its_time_counts(self):
    rig = Rig(took=0.010)
    asked = []

    class Lines:
      def advance(self, *_):
        pass

      def read(self, found, y, cam, roll, pitch, yaw, height):
        asked.append((roll, pitch, yaw, height))
        rig._clock += 0.030
        return {}

      def fields(self):
        return {}

    rig.shadow._lines = Lines()
    out = [rig.step(trans_z=0.1) for _ in range(12)]
    read = [m for m in out if m is not None]
    self.assertEqual([m["pitch"] for m in read], [a[1] for a in asked])
    self.assertNotAlmostEqual(asked[-1][1], S.PITCH, places=3)      # this frame's own, not the calibration's
    self.assertEqual({(a[0], a[2], a[3]) for a in asked}, {(S.ROLL, S.YAW, S.HEIGHT)})
    self.assertAlmostEqual(read[0]["execTimeMs"], 40.0, places=6)
    self.assertEqual([m is not None for m in out], [True, False] * 6)   # 40 ms of work, then as much rest

  def test_a_failing_model_leaves_the_finders_readings_as_they_are(self):
    good, bad = Approach(), Approach(value=None)
    a, b = good.roll(10), bad.roll(10)
    self.assertEqual((b["lineState"], b["modelVersion"], b["faults"]), (T.OFF, 0, 0))
    self.assertEqual([x["distance"] for x in a["bands"]], [x["distance"] for x in b["bands"]])

  def test_at_a_red_light_the_reason_ends_but_the_stop_point_stays_in_the_message(self):
    rig = Approach()
    rig.roll(14, sign=False, plan_stop=True)
    got = [m for m in (rig.step(sign=False, plan_stop=False, v_ego=0.0) for _ in range(400)) if m]   # 20 s, no planned stop at a standstill
    self.assertEqual((got[-1]["state"], got[-1]["lineState"]), (D.IDLE, T.LINE))
    self.assertAlmostEqual(got[-1]["wouldStopIn"], got[0]["wouldStopIn"], delta=1e-6)
    self.assertAlmostEqual(got[-1]["wouldStopIn"], rig.at + 0.225 - 2.3 - 8.0 * T.PICTURE_AGE_S, delta=0.15)

  def test_driving_on_without_a_reason_to_look_forgets_the_line(self):
    rig = Approach(at=30.0)
    rig.roll(12)
    out = [m for m in (rig.step(sign=False, v_ego=2.0) for _ in range(230)) if m][-1]     # 3 s of looking on, then 17 m
    self.assertEqual((out["state"], out["lineState"], rig.shadow._lines._tracker.tracks), (D.IDLE, T.NONE, []))

  def test_the_states_are_the_messages_names(self):
    self.assertEqual(custom.StopLineSP.LineState.schema.enumerants,
                     {"none": T.NONE, "unsure": T.UNSURE, "line": T.LINE, "done": T.DONE, "off": T.OFF})


class TestWhichFrameIsRead(unittest.TestCase):
  """The camera stream hands over only the newest frame since the last pass. FramePicker makes sure a picture is read
  with the motion estimate of its own frame, on the car's timing too (the estimate for frame N arrives about 30 ms
  after the frame, and frame N+1 about 20 ms after that)."""

  @staticmethod
  def frame(n):
    return D.Frame(None, 1344, 760, n, n)

  def test_on_time_each_pass_reads_its_own_frame(self):
    p = D.FramePicker()
    self.assertEqual([p.pick(self.frame(n), n).frame_id for n in (10, 11, 12)], [10, 11, 12])
    self.assertIsNone(p.held)

  def test_a_late_pass_keeps_the_newer_frame_for_its_own_estimate_and_loses_one_pass(self):
    p = D.FramePicker()
    self.assertIsNone(p.pick(self.frame(11), 10))                    # the pass for 10 started late: 11 is already the newest
    self.assertEqual(p.pick(None, 11).frame_id, 11)                  # 11's own pass: nothing new yet, the kept one is read
    self.assertEqual(p.pick(self.frame(12), 12).frame_id, 12)        # back on time

  def test_always_late_still_reads_every_frame_with_its_own_estimate(self):
    p = D.FramePicker()
    self.assertIsNone(p.pick(self.frame(11), 10))
    got = [p.pick(self.frame(n + 1), n) for n in range(11, 40)]
    self.assertEqual([f.frame_id for f in got], list(range(11, 40)))

  def test_two_frames_ahead_it_waits_for_that_frame(self):
    p = D.FramePicker()
    self.assertIsNone(p.pick(self.frame(12), 10))
    self.assertIsNone(p.pick(None, 11))                              # 11 was never seen
    self.assertEqual(p.pick(None, 12).frame_id, 12)

  def test_an_older_frame_than_wanted_is_read_as_it_is(self):
    p = D.FramePicker()
    self.assertEqual(p.pick(self.frame(7), 10).frame_id, 7)          # the caller sees the difference (frameLag)
    self.assertIsNone(p.pick(None, 11))

  def test_a_kept_frame_that_no_pass_asks_for_is_dropped(self):
    p = D.FramePicker()
    self.assertIsNone(p.pick(self.frame(11), 10))
    self.assertEqual(p.pick(self.frame(14), 14).frame_id, 14)        # the pass for 11 never came (frames passed over)
    self.assertIsNone(p.held)
    self.assertIsNone(p.pick(self.frame(16), 15))
    self.assertIsNone(p.pick(None, 20))                              # 16 is older than wanted and no longer the newest: dropped
    self.assertIsNone(p.held)


class TestItsPlaceAmongTheOtherPrograms(unittest.TestCase):
  def test_low_priority_and_the_small_cores(self):
    calls = []
    D.be_polite(nice=lambda n: calls.append(("nice", n)), set_affinity=lambda pid, cores: calls.append(("cores", pid, cores)))
    self.assertEqual(calls, [("nice", 10), ("cores", 0, (0, 1, 2, 3))])

  def test_where_that_is_not_possible_it_carries_on(self):
    def refuse(*a):
      raise OSError("not permitted")
    D.be_polite(nice=refuse, set_affinity=refuse)

    def absent(*a):
      raise AttributeError("no such call on this system")
    D.be_polite(nice=lambda n: None, set_affinity=absent)

  def test_the_camera_it_knows(self):
    camera_for = D.camera_lookup()
    self.assertEqual(camera_for("mici", "os04c10"), S.COMMA_FOUR)
    self.assertIs(camera_for("mici", "os04c10"), camera_for("mici", "os04c10"))
    self.assertIsNone(camera_for("mici", "imx999"))
    self.assertIsNone(camera_for("", ""))


class FakeSM:
  """a SubMaster as read_inputs sees it."""

  def __init__(self, t=100.0):
    self.t = t
    self.data, self.logMonoTime, self.recv_frame, self.updated = {}, {}, {}, {}
    for s in ("cameraOdometry", "extrinsicsCalibration", "carState", "carStateSP", "modelV2", "narrowRoadCameraState", "deviceState"):
      self.logMonoTime[s], self.recv_frame[s], self.updated[s] = 0, 0, False

  def put(self, service, msg, age=0.0, updated=True):
    self.data[service] = msg
    self.logMonoTime[service] = int((self.t - age) * 1e9)
    self.recv_frame[service] = 1
    self.updated[service] = updated

  def __getitem__(self, service):
    return self.data[service]


def driving(sm=None, **age):
  """a fake SubMaster holding one good pass: 8 m/s, calibrated, the sign reported, the plan stopping 30 m ahead."""
  sm = sm or FakeSM()
  od = log.CameraOdometry.new_message(frameId=77, trans=[8.0, 0.0, -0.056])
  cal = log.ExtrinsicsCalibration.new_message(calStatus="calibrated", rpyCalib=[0.001, 0.058, -0.019], height=[1.37])
  cs = messaging.new_message("carState").carState
  cs.vEgo, cs.aEgo = 8.0, -1.0
  sp = custom.CarStateSP.new_message(stopSignCam=True)
  md = messaging.new_message("modelV2").modelV2
  md.position.x = [0.0, 10.0, 20.0, 30.0]
  md.velocity.x = [8.0, 6.0, 3.0, 0.5]
  cam = messaging.new_message("narrowRoadCameraState").narrowRoadCameraState
  cam.sensor = "os04c10"
  dev = messaging.new_message("deviceState").deviceState
  dev.deviceType = "mici"
  for name, msg in (("cameraOdometry", od), ("extrinsicsCalibration", cal), ("carState", cs), ("carStateSP", sp), ("modelV2", md),
                    ("narrowRoadCameraState", cam), ("deviceState", dev)):
    sm.put(name, msg, age=age.get(name, 0.0))
  return sm


def camera_for(device_type, sensor):
  return S.COMMA_FOUR if (device_type, sensor) == ("mici", "os04c10") else None


def read(sm):
  return D.read_inputs(sm, 5.0, camera_for, sign_planned_stop)


class TestReadingTheInputs(unittest.TestCase):
  def test_a_good_pass(self):
    inp = read(driving())
    self.assertEqual((inp.now, inp.new_pose, inp.pose_frame_id, inp.calibrated, inp.sign, inp.plan_stop), (5.0, True, 77, True, True, True))
    self.assertEqual((inp.trans_x, inp.v_ego, inp.a_ego), (8.0, 8.0, -1.0))
    self.assertAlmostEqual(inp.trans_z, -0.056, places=6)
    np.testing.assert_allclose((inp.roll, inp.pitch, inp.yaw, inp.height), (0.001, 0.058, -0.019, 1.37), rtol=1e-6)
    self.assertEqual(inp.camera, S.COMMA_FOUR)

  def test_what_the_sign_watch_gets(self):      # HL-FEAT(sign-watch)
    sm = driving()
    inp = read(sm)                             # no radar message and no turn message at all
    self.assertEqual((inp.car, inp.signal, inp.plan.v, inp.plan.x, inp.plan.first), (None, False, 0.5, 30.0, False))
    radar = messaging.new_message("radarState").radarState
    radar.leadOne.present, radar.leadOne.dRel, radar.leadOne.vLead = True, 12.0, 3.0
    sm.put("radarState", radar)
    sm["carState"].leftBlinker = True
    inp = read(sm)
    self.assertEqual((inp.car, inp.signal), ((12.0, 3.0), True))
    sm["carState"].leftBlinker = False
    turn = custom.ModelDataV2SP.new_message(laneTurnDirection="turnLeft")
    sm.put("modelDataV2SP", turn)
    self.assertTrue(read(sm).signal)
    sm.put("radarState", radar, age=0.6)
    sm.put("modelDataV2SP", turn, age=0.6)
    self.assertEqual((read(sm).car, read(sm).signal), (None, False))

  def test_an_old_sign_report_is_no_sign_and_an_old_plan_no_stop_and_an_old_speed_is_standing(self):
    inp = read(driving(carStateSP=0.51, modelV2=0.51, carState=0.51))
    self.assertEqual((inp.sign, inp.plan_stop, inp.v_ego, inp.a_ego), (False, False, 0.0, 0.0))
    inp = read(driving(carStateSP=0.49, modelV2=0.49, carState=0.49))
    self.assertEqual((inp.sign, inp.plan_stop, inp.v_ego), (True, True, 8.0))
    inp = read(driving(carStateSP=-0.6))                             # stamped ahead of the model's frame by more than the limit
    self.assertFalse(inp.sign)

  def test_what_was_never_received_is_nothing(self):
    sm = driving()
    for s in ("carStateSP", "modelV2", "carState", "extrinsicsCalibration", "deviceState"):
      sm.recv_frame[s] = 0
    inp = read(sm)
    self.assertEqual((inp.sign, inp.plan_stop, inp.v_ego, inp.calibrated, inp.camera), (False, False, 0.0, False, None))

  def test_a_plan_without_a_stop_and_a_camera_without_a_sign(self):
    sm = driving()
    sm["modelV2"].velocity.x = [8.0, 7.0, 6.0, 5.0]
    sm["carStateSP"].stopSignCam = False
    inp = read(sm)
    self.assertEqual((inp.sign, inp.plan_stop), (False, False))

  def test_a_calibration_that_is_not_finished_is_none(self):
    for change in ({"calStatus": "uncalibrated"}, {"calStatus": "recalibrating"}, {"rpyCalib": [0.0, 0.05]}, {"height": []}):
      sm = driving()
      cal = log.ExtrinsicsCalibration.new_message(calStatus="calibrated", rpyCalib=[0.001, 0.058, -0.019], height=[1.37])
      for k, v in change.items():
        setattr(cal, k, v)
      sm.put("extrinsicsCalibration", cal)
      self.assertFalse(read(sm).calibrated, change)

  def test_an_unknown_camera_type_is_no_camera(self):
    sm = driving()
    sm["narrowRoadCameraState"].sensor = "ox03c10"
    self.assertIsNone(read(sm).camera)

  def test_no_new_motion_estimate_in_this_pass(self):
    sm = driving()
    sm.updated["cameraOdometry"] = False
    inp = read(sm)
    self.assertEqual((inp.new_pose, inp.sign), (False, True))

  def test_a_read_that_blows_up_leaves_only_its_own_fields_at_nothing(self):
    class Boom(FakeSM):
      def __getitem__(self, service):
        if service in self.broken:
          raise RuntimeError("bad message")
        return super().__getitem__(service)
    for broken, check in (("carStateSP", lambda i: (i.sign, i.plan_stop, i.calibrated) == (False, True, True)),
                          ("modelV2", lambda i: (i.sign, i.plan_stop, i.calibrated) == (True, False, True)),
                          ("extrinsicsCalibration", lambda i: (i.sign, i.calibrated) == (True, False)),
                          ("carState", lambda i: (i.v_ego, i.sign) == (0.0, True)),
                          ("cameraOdometry", lambda i: (i.new_pose, i.sign) == (False, True)),
                          ("deviceState", lambda i: (i.camera, i.sign) == (None, True))):
      sm = driving(Boom())
      sm.broken = {broken}
      self.assertTrue(check(read(sm)), broken)

  def test_without_any_subscription_state_it_is_an_idle_pass(self):
    inp = D.read_inputs(object(), 5.0, camera_for, sign_planned_stop)
    self.assertEqual((inp.now, inp.new_pose, inp.sign, inp.plan_stop, inp.calibrated, inp.camera), (5.0, False, False, False, False, None))

  def test_the_whole_way_from_the_subscriptions_to_a_reading(self):
    rig = Rig(img=S.render(paints=[S.line(12.0)], pitch=S.PITCH + 0.007, noise=2.0))   # the picture of a car diving 7 mrad
    rig.frame_id = 77                                                                # the frame the motion estimate is for
    out = rig.shadow.step(read(driving()))                                           # whose motion estimate says 7 mrad
    self.assertEqual((out["state"], out["trigger"]), (D.LOOKING, D.TRIGGER_SIGN | D.TRIGGER_PLAN))
    self.assertEqual(out["pitchSource"], F.PITCH_POSE)
    self.assertAlmostEqual(out["bands"][0]["distance"], 12.225, delta=0.05)


class TestTheLoop(unittest.TestCase):
  class Stop(BaseException):
    pass

  def run_loop(self, plan):
    """plan: what each pass does (None = fine, an Exception = raise it); then the loop is stopped from outside."""
    seen, reports, pauses = [], [], []

    def step(faults):
      seen.append(faults)
      if len(seen) > len(plan):
        raise self.Stop()
      if plan[len(seen) - 1] is not None:
        raise plan[len(seen) - 1]

    with self.assertRaises(self.Stop):
      D.loop(step, reports.append, lambda: pauses.append(1))
    return seen, reports, pauses

  def test_a_failing_pass_is_counted_named_once_and_followed_by_a_pause(self):
    seen, reports, pauses = self.run_loop([None, ValueError("the text is never logged"), None, KeyError("x"), None])
    self.assertEqual(seen, [0, 0, 1, 1, 2, 2])                       # each pass is told how many failed before it
    self.assertEqual(reports, ["stop_line: pass failed ValueError x1"])
    self.assertEqual(len(pauses), 2)

  def test_a_pass_that_always_fails_is_reported_at_1_10_100_and_every_1000th(self):
    _, reports, pauses = self.run_loop([RuntimeError()] * 2100)
    self.assertEqual([r.rsplit("x", 1)[1] for r in reports], ["1", "10", "100", "1000", "2000"])
    self.assertEqual(len(pauses), 2100)

  def test_the_managers_interrupt_is_not_swallowed(self):
    for stop in (KeyboardInterrupt, SystemExit):
      def step(faults, stop=stop):
        raise stop()
      with self.assertRaises(stop):
        D.loop(step, lambda r: None, lambda: None)


if __name__ == "__main__":
  unittest.main()
