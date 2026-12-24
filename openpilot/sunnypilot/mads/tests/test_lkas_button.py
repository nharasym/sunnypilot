"""HL-FIX(lkas-button): the steering-assist button during startup and while the car cannot be steered.

What the driver gets for a press, checked on selfdrived's own step() with the real MADS (see lkas_button_rig.py):
  - before the comma has finished starting, or before the panda reads the button: "Not Ready", nothing armed, and one
    "comma ready" when a press counts and steering can start;
  - while the big model loads: armed, and steering starts by itself when the load ends;
  - a press that arms plays the "on" chime and says "Steering Assist Armed", not the refusal;
  - a press while armed and unable to steer (Park, Reverse, parking brake, door, belt, the load) switches it off.
The six press situations logged on 2026-12-23 (routes 000001d8 to 000001db) come first.
"""
import ast
import os
import unittest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.mads.mads import NOTICE_S, PANDA_SETTLE_FRAMES, PANDA_SETTLE_S
from openpilot.sunnypilot.mads.tests.lkas_button_rig import (
  SELFDRIVED, T_INIT, T_MODEL, T_PANDA, AudibleAlert, EventName, EventNameSP, Rig, SafetyModel, State,
)
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, AlertSize, AlertStatus, Priority

NOT_READY, READY, ARMED, OFF = "Not Ready", "comma ready", "Steering Assist Armed", "Steering Assist Off"
MARKER = "HL-FIX(lkas-" + "button)"
SP = os.path.join(BASEDIR, "openpilot", "sunnypilot")
T_BUTTON = T_PANDA + PANDA_SETTLE_S  # from here on a press counts


def texts(frames) -> str:
  return " | ".join(Rig.shown(frames))


class TestTheDec23Presses(unittest.TestCase):
  def test_parked_28_s_after_start(self):
    # 3:30:48 pm: Park, parking brake on, belt off. Was: armed, with the refusal buzz and "Gear not D / openpilot Unavailable"
    r = Rig()
    r.belt_off = True
    r.to(24.0)
    r.press(4.0)
    after = r.since(24.0)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(["engage"], Rig.heard(after))
    self.assertEqual([ARMED], Rig.shown(after))

  def test_press_half_a_second_before_startup_ends(self):
    # 3:52:27 pm: Park, 9.6 s after the log starts, startup ended 0.5 s later. Was: lost without a word; the next 45
    # minutes were driven without steering assist
    r = Rig()
    r.to(5.6)
    r.press()
    r.to(30.0)
    self.assertTrue(all(f.state == State.disabled for f in r.frames))
    self.assertEqual([NOT_READY, READY], Rig.shown(r.frames))
    self.assertEqual(["prompt"], Rig.heard(r.frames))  # the ready chime, nothing else
    # and the press after "comma ready" arms
    r.press(1.0)
    self.assertEqual(State.paused, r.state)

  def test_parked_press_arms(self):
    # 4:37:02 pm: Park. Was: armed, refusal buzz, "openpilot Unavailable"
    r = Rig().to(40.0)
    r.press(4.0)
    after = r.since(40.0)
    self.assertEqual(State.paused, r.state)
    self.assertTrue(r.mads.enabled and not r.mads.active)
    self.assertEqual(["engage"], Rig.heard(after))
    self.assertEqual([ARMED], Rig.shown(after))

  def test_seven_presses_while_armed_and_parked(self):
    # 5:05:55 pm: armed in Park, seven presses 1.64, 0.38, 0.21, 0.16, 0.17 and 0.18 s apart. Was: seven refusal buzzes
    # ("Gear not D", "Parking Brake Engaged / openpilot Unavailable") and steering assist still armed
    r = Rig().to(40.0)
    r.press(10.0)
    t0 = r.t
    states = []
    for gap in (1.64, 0.38, 0.21, 0.16, 0.17, 0.18, 4.0):
      r.press()
      states.append(r.state)
      r.go(gap - DT_CTRL)
    after = r.since(t0)
    off, armed = State.disabled, State.paused
    self.assertEqual([off, armed, off, armed, off, armed, off], states)
    self.assertEqual(["disengage", "engage"] * 3 + ["disengage"], Rig.heard(after))
    self.assertNotIn("Unavailable", texts(after))
    self.assertEqual(OFF, Rig.shown(after)[-1])
    self.assertEqual(State.disabled, r.state)

  def test_drive_29_s_after_start(self):
    # 5:48:13 pm: Drive at 3.6 mph. Steering assist on with the chime: unchanged, and no text
    r = Rig(gear="drive")
    r.v_ego = 1.6
    r.to(25.0)
    r.press(4.0)
    after = r.since(25.0)
    self.assertEqual(State.enabled, r.state)
    self.assertTrue(r.mads.active)
    self.assertEqual(["engage"], Rig.heard(after))
    self.assertEqual([], Rig.shown(after))

  def test_off_press_while_steering(self):
    # 5:54:04 pm: steering at 8.7 mph, press. Off with the chime: unchanged, and no text
    r = Rig(gear="drive")
    r.v_ego = 3.9
    r.to(25.0)
    r.press(10.0)
    t0 = r.t
    r.press(4.0)
    after = r.since(t0)
    self.assertEqual(State.disabled, r.state)
    self.assertEqual(["disengage"], Rig.heard(after))
    self.assertEqual([], Rig.shown(after))


class TestTooEarly(unittest.TestCase):
  def _not_ready(self, gear, t):
    r = Rig(gear=gear).to(t)
    r.press(0.5)
    after = r.since(t)
    self.assertEqual(State.disabled, r.state, (gear, t))
    self.assertFalse(r.mads.enabled, (gear, t))
    self.assertEqual([NOT_READY], Rig.shown(after), (gear, t))
    self.assertEqual([], Rig.heard(after), (gear, t))
    self.assertTrue(r.mads.early_press, (gear, t))
    self.assertTrue(all(not f.events_sp or f.events_sp == ["lkasNotReady"] for f in after), (gear, t))

  def test_before_startup_ends(self):
    for gear in ("park", "drive"):
      for t in (0.5, 3.0, T_INIT - 0.02):
        self._not_ready(gear, t)

  def test_the_pandas_blind_stretch_after_startup(self):
    # startup has ended, but the panda has not had the car's safety mode long enough to hold the camera's baseline: a
    # press here would arm the comma and not the panda
    for gear in ("park", "drive"):
      for t in (T_INIT, T_PANDA, 7.0, T_BUTTON - 0.05):
        self._not_ready(gear, t)

  def test_startup_not_over_is_too_early_whatever_the_panda_shows(self):
    # the panda's count alone is not enough: here it is full before selfdrived's init
    r = Rig(t_panda=1.0).to(T_INIT - 0.5)
    self.assertGreaterEqual(r.mads.panda_frames, PANDA_SETTLE_FRAMES)
    r.press(0.2)
    self.assertEqual(State.disabled, r.state)
    self.assertEqual(NOT_READY, r.frames[-1].text)
    r.to(T_INIT + 0.1)
    r.press(0.2)
    self.assertEqual(State.paused, r.state)

  def test_the_first_frame_a_press_counts(self):
    probe = Rig()
    first_car_frame = None
    while first_car_frame is None:
      probe.step()
      if probe.sm["pandaStates"][0].safetyModel == SafetyModel.toyota:
        first_car_frame = probe.sm.frame
    ready_frame = first_car_frame + PANDA_SETTLE_FRAMES - 1
    self.assertEqual(220, PANDA_SETTLE_FRAMES)

    late = Rig()
    while late.sm.frame < ready_frame - 2:
      late.step()
    late.press()  # on frame ready_frame - 1
    self.assertEqual(ready_frame - 1, late.sm.frame)
    self.assertEqual(State.disabled, late.state)
    self.assertEqual(NOT_READY, late.go(0.3).frames[-1].text)

    first = Rig()
    while first.sm.frame < ready_frame - 1:
      first.step()
    first.press()  # on frame ready_frame
    self.assertEqual(State.paused, first.state)

  def test_another_brand_counts_from_the_first_frame_of_the_cars_mode(self):
    # the 2.2 s are the Toyota camera's once-a-second frame; a brand with a continuous button message has no such wait
    for brand in ("honda", "hyundai"):
      before = Rig(brand=brand)
      before.acc_main = True
      before.to(T_PANDA - 0.05)
      before.press(0.02)
      self.assertEqual(State.disabled, before.state, brand)
      self.assertEqual(NOT_READY, before.frames[-1].text, brand)
      after = Rig(brand=brand)
      after.acc_main = True
      after.to(T_PANDA + 0.05)
      after.press(0.2)
      self.assertEqual(State.paused, after.state, brand)

  def test_the_wait_starts_again_when_the_panda_leaves_the_cars_mode(self):
    r = Rig().to(30.0)
    r.panda_mode = SafetyModel.elm327
    r.go(0.05)
    r.panda_mode = None
    r.go(PANDA_SETTLE_S - 0.1)
    r.press()
    self.assertEqual(State.disabled, r.state)
    self.assertEqual(NOT_READY, r.frames[-1].text)
    r.go(1.0)
    self.assertEqual(READY, r.frames[-1].text)  # the wait ended 0.1 s after that press
    r.press(0.5)
    self.assertEqual(State.paused, r.state)

  def test_a_panda_in_no_car_mode_at_all_never_counts(self):
    for mode in (SafetyModel.noOutput, SafetyModel.silent, SafetyModel.elm327):
      r = Rig()
      r.panda_mode = mode
      r.to(30.0)
      r.press(0.5)
      self.assertEqual(State.disabled, r.state, mode)
      self.assertEqual(NOT_READY, r.frames[-1].text, mode)

  def test_no_panda_report_never_counts(self):
    r = Rig().to(30.0)
    r.mads.panda_frames = 0
    r.sm["pandaStates"] = []
    r.mads.sample_button_ready()
    self.assertEqual(0, r.mads.panda_frames)
    self.assertFalse(r.mads.button_ready())

  def test_the_count_reads_the_real_panda_message(self):
    # the rig's panda report is a plain object; this is the message itself, as selfdrived's SubMaster holds it
    r = Rig().to(1.0)
    for mode, counts in (("elm327", False), ("noOutput", False), ("silent", False), ("toyota", True)):
      msg = messaging.new_message("pandaStates", 1)
      msg.pandaStates[0].safetyModel = mode
      r.sm["pandaStates"] = msg.as_reader().pandaStates
      r.mads.panda_frames = 5
      r.mads.sample_button_ready()
      self.assertEqual(6 if counts else 0, r.mads.panda_frames, mode)
    # a second panda that is not in the car's mode holds the count at zero; one in an ignored mode does not
    for second, counts in (("elm327", False), ("noOutput", True)):
      msg = messaging.new_message("pandaStates", 2)
      msg.pandaStates[0].safetyModel = "toyota"
      msg.pandaStates[1].safetyModel = second
      r.sm["pandaStates"] = msg.as_reader().pandaStates
      r.mads.panda_frames = 5
      r.mads.sample_button_ready()
      self.assertEqual(6 if counts else 0, r.mads.panda_frames, second)

  def test_a_press_while_armed_is_never_too_early(self):
    # the off switch works whatever the panda's count says
    r = Rig().to(30.0)
    r.press(5.0)
    self.assertEqual(State.paused, r.state)
    r.panda_mode = SafetyModel.elm327
    r.go(0.1)
    r.press(0.5)
    self.assertEqual(State.disabled, r.state)
    self.assertEqual(OFF, r.frames[-1].text)

  def test_a_dashcam_car_gets_no_notice(self):
    r = Rig(passive=True)
    r.to(3.0)
    r.press()
    r.to(30.0)
    r.press(1.0)
    self.assertEqual([], Rig.shown(r.frames))
    self.assertFalse(r.mads.early_press)
    self.assertTrue(all(f.state == State.disabled for f in r.frames))


class TestCommaReady(unittest.TestCase):
  def test_once_when_the_model_is_ready(self):
    r = Rig()
    r.to(3.0)
    r.press()
    r.to(40.0)
    ready = [f for f in r.frames if f.text == READY]
    self.assertEqual(1, Rig.shown(r.frames).count(READY))
    self.assertGreaterEqual(ready[0].t, T_MODEL)
    self.assertLess(ready[0].t, T_MODEL + 0.3)
    self.assertLessEqual(len(ready) * DT_CTRL, NOTICE_S + 1e-6)
    self.assertGreater(len(ready) * DT_CTRL, NOTICE_S - 0.3)
    self.assertTrue(all(f.sound == "none" and f.text2 == "" for f in ready))
    self.assertFalse(r.mads.early_press)

  def test_the_ready_chime_keeps_its_alert(self):
    # both come up on the frame the load ends: the chime's alert must stay the current one for its 0.2 s (soundd reads
    # the latest alert 20 times a second), then the text follows
    r = Rig()
    r.to(3.0)
    r.press()
    r.to(T_MODEL + 1.0)
    chime = [f for f in r.frames if f.sound == "prompt"]
    self.assertGreaterEqual(len(chime), 20)
    self.assertTrue(all(f.alert_type == "bigModelReady/permanent" for f in chime))
    self.assertEqual(READY, r.frames[-1].text)

  def test_not_after_a_second_press_that_armed(self):
    r = Rig()
    r.to(3.0)
    r.press()
    r.to(9.5)
    r.press()
    self.assertEqual(State.paused, r.state)
    r.to(40.0)
    self.assertNotIn(READY, Rig.shown(r.frames))
    self.assertFalse(r.mads.early_press)

  def test_never_without_an_early_press(self):
    r = Rig().to(40.0)
    self.assertEqual([], Rig.shown(r.frames))

  def test_without_a_big_model_it_comes_when_a_press_counts(self):
    r = Rig(t_model=0.0)
    r.to(3.0)
    r.press()
    r.to(40.0)
    ready = [f for f in r.frames if f.text == READY]
    self.assertEqual([NOT_READY, READY], Rig.shown(r.frames))
    self.assertAlmostEqual(T_BUTTON, ready[0].t, delta=0.03)
    self.assertEqual([], Rig.heard(r.frames))

  def test_it_ends_with_the_press(self):
    r = Rig()
    r.to(3.0)
    r.press()
    r.to(T_MODEL + 1.0)
    self.assertEqual(READY, r.frames[-1].text)
    r.press(0.5)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(ARMED, r.frames[-1].text)
    self.assertEqual(1, Rig.shown(r.frames).count(READY))

  def test_it_does_not_cut_an_armed_notice_short(self):
    # too early, then a press that armed half a second before the load ends: "armed" stays up for its three seconds
    r = Rig()
    r.to(3.0)
    r.press()
    r.to(T_MODEL - 0.5)
    r.press()
    r.to(T_MODEL + 1.5)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(ARMED, r.frames[-1].text)
    r.to(40.0)
    self.assertNotIn(READY, Rig.shown(r.frames))

  def test_not_after_presses_that_counted(self):
    # too early, then a press that armed and a press that switched off, all before the load ends: nothing is owed,
    # and the "off" text is not cut short
    r = Rig()
    r.to(5.0)
    r.press()
    r.to(9.0)
    r.press()
    r.to(11.0)
    r.press()
    self.assertEqual(State.disabled, r.state)
    self.assertFalse(r.mads.early_press)
    r.to(40.0)
    self.assertNotIn(READY, Rig.shown(r.frames))
    # its three seconds less the two 0.2 s chime alerts that take the screen: its own "off" chime and the ready chime
    self.assertGreater(Rig.seconds(r.since(11.0), OFF), NOTICE_S - 0.5)

  def test_not_after_a_press_that_armed_even_if_something_else_switched_it_off(self):
    r = Rig()
    r.to(3.0)
    r.press()
    r.to(9.0)
    r.press()
    self.assertEqual(State.paused, r.state)
    r.to(10.0)
    r.inject_sp = [EventNameSP.controlsMismatchLateral]
    r.to(40.0)
    self.assertEqual(State.disabled, r.state)
    self.assertNotIn(READY, Rig.shown(r.frames))

  def test_not_after_an_off_press(self):
    # too early; ACC main arms it (the setting where ACC main switches steering assist); the press switches it off
    r = Rig()
    r.mads.main_enabled_toggle = True
    r.to(3.0)
    r.press()
    r.to(9.0)
    r.acc_main = True
    r.to(11.0)
    self.assertEqual(State.paused, r.state)
    r.press()
    self.assertEqual(State.disabled, r.state)
    r.to(40.0)
    self.assertNotIn(READY, Rig.shown(r.frames))

  def test_not_when_something_else_armed_it(self):
    # too early, then ACC main arms it (the setting where ACC main switches steering assist) half a second before the
    # load ends: no "comma ready", and "armed" stays up for its three seconds
    r = Rig()
    r.mads.main_enabled_toggle = True
    r.to(3.0)
    r.press()
    r.to(T_MODEL - 0.5)
    r.acc_main = True
    r.to(T_MODEL + 1.5)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(ARMED, r.frames[-1].text)
    r.to(40.0)
    self.assertNotIn(READY, Rig.shown(r.frames))

  def test_a_failed_big_model_shows_its_own_text(self):
    # the failure notice (20 s) comes up on the same frame and is the one that stays; a press works on the small model
    r = Rig(model_ok=False)
    r.to(3.0)
    r.press()
    r.to(T_MODEL + 5.0)
    self.assertTrue(r.frames[-1].text.startswith("Big Model Failed"))
    r.press(0.5)
    self.assertEqual(State.paused, r.state)


class TestArmWhileTheModelLoads(unittest.TestCase):
  def test_drive_press_arms_and_steering_starts_when_the_load_ends(self):
    # was: the refusal buzz and "Big Model Loading / openpilot Unavailable", press again later
    r = Rig(gear="drive").to(9.0)
    r.press()
    self.assertEqual(State.paused, r.state)
    r.to(T_MODEL - 0.02)
    waiting = r.since(9.0)
    self.assertTrue(all(f.state == State.paused and not f.active for f in waiting))
    self.assertEqual(["engage"], Rig.heard(waiting))
    self.assertEqual([ARMED], Rig.shown(waiting))
    r.to(T_MODEL + 4.0)
    start = next(f for f in r.frames if f.active)
    self.assertLess(abs(start.t - T_MODEL), 0.02)
    self.assertEqual(State.enabled, r.state)
    self.assertEqual(["engage", "engage"], Rig.heard(r.since(9.0)))  # armed, then started
    self.assertEqual([ARMED], Rig.shown(r.since(9.0)))
    self.assertNotIn("refuse", [f.sound for f in r.frames])

  def test_no_start_attempt_while_it_loads(self):
    r = Rig(gear="drive").to(9.0)
    r.press()
    r.to(T_MODEL - 0.02)
    for f in r.since(9.0 + DT_CTRL):
      self.assertNotIn("silentLkasEnable", f.events_sp, f.t)
      self.assertNotIn("lkasEnable", f.events_sp, f.t)

  def test_parked_press_stays_armed_until_drive_and_then_starts_silently(self):
    r = Rig().to(9.0)
    r.press()
    self.assertEqual(State.paused, r.state)
    r.to(T_MODEL + 5.0)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(["engage", "prompt"], Rig.heard(r.since(9.0)))  # armed; the ready chime; no second "on" chime
    t0 = r.t
    r.drive().go(3.0)
    self.assertEqual(State.enabled, r.state)
    self.assertTrue(r.mads.active)
    self.assertEqual([], Rig.heard(r.since(t0)))
    self.assertEqual([], Rig.shown(r.since(t0)))

  def test_a_second_press_while_it_loads_switches_off(self):
    r = Rig(gear="drive").to(9.0)
    r.press(1.0)
    r.press(0.5)
    self.assertEqual(State.disabled, r.state)
    self.assertEqual(OFF, r.frames[-1].text)
    r.to(T_MODEL + 5.0)
    self.assertTrue(all(f.state == State.disabled for f in r.since(10.1)))
    self.assertEqual(["engage", "disengage", "prompt"], Rig.heard(r.since(9.0)))

  def test_a_press_on_the_frame_the_load_ends_is_still_off(self):
    # armed, and the press lands on the very frame steering would start by itself: off, as one frame earlier or later
    probe = Rig(gear="drive").to(9.0)
    probe.press()
    probe.to(T_MODEL + 1.0)
    start = next(f for f in probe.frames if f.active)
    start_frame = round(start.t / DT_CTRL)
    for offset in (-1, 0, 1):
      r = Rig(gear="drive").to(9.0)
      r.press()
      while r.sm.frame < start_frame + offset - 1:
        r.step()
      r.press(1.0)
      self.assertEqual(State.disabled, r.state, offset)
      self.assertFalse(r.mads.active, offset)
      # one frame later steering had started: that press is the ordinary off while steering, chime only
      self.assertEqual(offset <= 0, OFF in texts(r.since(start.t - 0.05)), offset)

  def test_a_press_on_the_frame_drive_is_first_seen_is_still_off(self):
    for frames_after_shift in (0, 1, 2):
      r = Rig().to(30.0)
      r.press(5.0)
      self.assertEqual(State.paused, r.state)
      r.drive()
      for _ in range(frames_after_shift):
        r.step()
      r.press(1.0)
      self.assertEqual(State.disabled, r.state, frames_after_shift)

  def test_armed_and_held_by_a_fault_a_press_switches_off(self):
    # armed in Park, then Drive with a fault: every frame's start attempt is refused. The press ends that, as it ends
    # every other armed state; before, it was one more refused request
    r = Rig().to(30.0)
    r.press(5.0)
    r.fault = True
    r.drive().go(2.0)
    self.assertEqual(State.paused, r.state)
    self.assertIn("Electronic Stability Control Disabled", texts(r.since(35.0)))
    t0 = r.t
    r.press(4.0)
    self.assertEqual(State.disabled, r.state)
    self.assertIn("disengage", Rig.heard(r.since(t0)))
    self.assertEqual("", r.frames[-1].text)
    r.fault = False
    r.go(2.0)
    self.assertEqual(State.disabled, r.state)

  def test_a_failed_big_model_starts_on_the_small_one(self):
    r = Rig(gear="drive", model_ok=False).to(9.0)
    r.press()
    r.to(T_MODEL + 4.0)
    self.assertEqual(State.enabled, r.state)
    self.assertTrue(r.mads.active)

  def test_a_fault_at_the_end_of_the_load_keeps_it_armed_and_says_why(self):
    # as for any armed steering assist that cannot start for a reason of its own: the refusal names it
    r = Rig(gear="drive").to(9.0)
    r.press()
    r.to(11.0)
    r.fault = True
    r.to(T_MODEL + 2.0)
    self.assertEqual(State.paused, r.state)
    self.assertIn("Electronic Stability Control Disabled", texts(r.since(T_MODEL)))
    r.fault = False
    r.go(1.0)
    self.assertEqual(State.enabled, r.state)


class TestParked(unittest.TestCase):
  def test_on_off_on(self):
    r = Rig().to(30.0)
    seen = []
    for _ in range(3):
      r.press(1.5)
      seen.append(r.state)
    after = r.since(30.0)
    self.assertEqual([State.paused, State.disabled, State.paused], seen)
    self.assertEqual(["engage", "disengage", "engage"], Rig.heard(after))
    self.assertEqual([ARMED, OFF, ARMED], Rig.shown(after))
    self.assertNotIn("Unavailable", texts(after))

  def test_every_reason_the_car_cannot_be_steered(self):
    def park(r): pass
    def reverse(r): r.gear, r.park_brake = "reverse", False
    def parking_brake(r): r.gear, r.park_brake = "drive", True
    def door(r): r.gear, r.park_brake, r.door = "drive", False, True
    def belt(r): r.gear, r.park_brake, r.belt_off = "drive", False, True
    for setup in (park, reverse, parking_brake, door, belt):
      r = Rig()
      setup(r)
      r.to(30.0)
      r.press(1.5)
      self.assertEqual(State.paused, r.state, setup.__name__)
      self.assertEqual(["engage"], Rig.heard(r.since(30.0)), setup.__name__)
      self.assertIn(ARMED, Rig.shown(r.since(30.0)), setup.__name__)
      t0 = r.t
      r.press(1.5)
      self.assertEqual(State.disabled, r.state, setup.__name__)
      self.assertEqual(["disengage"], Rig.heard(r.since(t0)), setup.__name__)
      self.assertIn(OFF, Rig.shown(r.since(t0)), setup.__name__)
      self.assertNotIn("Unavailable", texts(r.since(30.0)), setup.__name__)
      self.assertNotIn("refuse", [f.sound for f in r.frames], setup.__name__)

  def test_a_notice_lasts_three_seconds(self):
    for presses, text in ((1, ARMED), (2, OFF)):
      r = Rig().to(30.0)
      for _ in range(presses - 1):
        r.press(5.0)
      t0 = r.t
      r.press(6.0)
      up = [f for f in r.since(t0) if f.text == text]
      self.assertLessEqual(len(up) * DT_CTRL, NOTICE_S + 1e-6, text)
      self.assertGreater(len(up) * DT_CTRL, NOTICE_S - 0.3, text)  # its first 0.2 s are behind the chime's alert
      self.assertLess(up[-1].t, t0 + NOTICE_S + 0.05, text)
      self.assertEqual("", r.frames[-1].text, text)

  def test_the_armed_notice_ends_when_steering_starts(self):
    r = Rig().to(30.0)
    r.press(1.0)
    self.assertEqual(ARMED, r.frames[-1].text)
    t0 = r.t
    r.drive().go(1.0)
    self.assertTrue(r.mads.active)
    self.assertTrue(all(f.text != ARMED for f in r.since(t0 + 0.05)))

  def test_the_off_notice_ends_when_it_is_armed_again(self):
    r = Rig().to(30.0)
    r.press(5.0)
    r.press(1.0)
    self.assertEqual(OFF, r.frames[-1].text)
    t0 = r.t
    r.press(1.0)
    self.assertTrue(all(f.text != OFF for f in r.since(t0)))
    self.assertEqual(ARMED, r.frames[-1].text)

  def test_armed_starts_by_itself_in_drive_and_silently(self):
    r = Rig().to(30.0)
    r.press(5.0)
    t0 = r.t
    r.drive().go(2.0)
    self.assertEqual(State.enabled, r.state)
    self.assertEqual([], Rig.heard(r.since(t0)))

  def test_the_off_text_is_only_for_the_press(self):
    # armed, then switched off by something else (here the lateral mismatch guard's event): its own alert, no "off" notice
    r = Rig().to(30.0)
    r.press(5.0)
    t0 = r.t
    r.inject_sp = [EventNameSP.controlsMismatchLateral]
    r.go(4.0)
    self.assertEqual(State.disabled, r.state)
    self.assertTrue(all("lkasOff" not in f.events_sp for f in r.since(t0)))
    self.assertNotIn(OFF, texts(r.since(t0)))

  def test_the_off_text_does_not_come_back_after_an_earlier_off_press(self):
    r = Rig().to(30.0)
    r.press(5.0)
    r.press(5.0)                      # off, by the press
    r.press(5.0)                      # armed again
    t0 = r.t
    r.inject_sp = [EventNameSP.controlsMismatchLateral]
    r.go(4.0)
    self.assertEqual(State.disabled, r.state)
    self.assertTrue(all("lkasOff" not in f.events_sp for f in r.since(t0)))

  def test_the_armed_text_does_not_come_back_after_an_earlier_clean_arming(self):
    r = Rig().to(30.0)
    r.press(5.0)                      # armed, cleanly
    r.press(5.0)                      # off
    r.fault = True
    t0 = r.t
    r.press(5.0)                      # paused with the refusal, as before
    self.assertEqual(State.paused, r.state)
    self.assertTrue(all("lkasArmed" not in f.events_sp for f in r.since(t0)))

  def test_the_panda_heartbeat_follows(self):
    # pandad reports mads.enabled to the panda: on while armed, off after the off press
    r = Rig().to(30.0)
    r.press(1.0)
    self.assertTrue(r.frames[-1].enabled)
    r.press(1.0)
    self.assertFalse(r.frames[-1].enabled)


class TestRealRefusal(unittest.TestCase):
  def _refused(self, r, t):
    after = r.since(t)
    self.assertEqual(["refuse"], Rig.heard(after))
    self.assertIn("openpilot Unavailable", texts(after))
    self.assertNotIn(ARMED, texts(after))
    self.assertTrue(all("lkasArmed" not in f.events_sp for f in after))

  def test_drive_with_a_fault_is_refused_as_before(self):
    r = Rig(gear="drive")
    r.fault = True
    r.to(30.0)
    r.press(2.0)
    self.assertEqual(State.disabled, r.state)
    self._refused(r, 30.0)

  def test_park_with_a_fault_is_as_before(self):
    # paused, with the refusal: unchanged
    r = Rig()
    r.fault = True
    r.to(30.0)
    r.press(2.0)
    self.assertEqual(State.paused, r.state)
    self._refused(r, 30.0)

  def test_loading_with_a_fault_is_refused_as_before(self):
    r = Rig(gear="drive")
    r.fault = True
    r.to(9.5)
    r.press(1.0)
    self.assertEqual(State.disabled, r.state)
    self._refused(r, 9.5)


  def test_park_with_a_refusing_sunnypilot_event_is_as_before(self):
    r = Rig().to(30.0)
    r.inject_sp = [EventNameSP.controlsMismatchLateral]
    r.press(2.0)
    self.assertEqual(State.paused, r.state)
    self._refused(r, 30.0)


class TestUnifiedEngagementKept(unittest.TestCase):
  # "unified engagement mode": engaging cruise also asks MADS to start. openpilot's own state machine refuses that request
  # with the same events, so it stays one refusal, with nothing armed by the load and no "on" chime
  def _engage(self, gear, t):
    r = Rig(gear=gear)
    r.mads.unified_engagement_mode = True
    r.to(t)
    r.inject = [EventName.pcmEnable]
    r.go(2.0)
    return r

  def test_cruise_engaged_while_the_model_loads_is_refused_and_arms_nothing(self):
    r = self._engage("drive", 9.5)
    self.assertEqual(State.disabled, r.state)
    self.assertEqual(["refuse"], Rig.heard(r.since(9.5)))
    self.assertIn("Big Model Loading", texts(r.since(9.5)))
    self.assertTrue(all("lkasArmed" not in f.events_sp for f in r.frames))
    r.to(T_MODEL + 3.0)
    self.assertTrue(all(not f.active for f in r.frames))

  def test_cruise_engaged_in_park_pauses_with_the_refusal_as_before(self):
    r = self._engage("park", 30.0)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(["refuse"], Rig.heard(r.since(30.0)))
    self.assertTrue(all("lkasArmed" not in f.events_sp for f in r.frames))

  def test_the_button_still_arms_with_the_mode_on(self):
    r = Rig()
    r.mads.unified_engagement_mode = True
    r.to(30.0)
    r.press(2.0)
    self.assertEqual(State.paused, r.state)
    self.assertEqual(["engage"], Rig.heard(r.since(30.0)))


class TestTheBrake(unittest.TestCase):
  # the brake pauses steering only in "pause steering on brake" mode (1). In the owner's mode (0) it changes nothing here.
  def test_mode_0_armed_in_park_starts_in_drive_with_the_foot_on_the_brake(self):
    r = Rig().to(30.0)
    r.brake = True
    r.press(5.0)
    self.assertEqual(State.paused, r.state)
    r.drive().go(1.0)
    self.assertEqual(State.enabled, r.state)
    self.assertTrue(r.mads.active)

  def test_mode_0_armed_and_held_by_a_fault_a_press_switches_off_with_the_foot_on_the_brake(self):
    r = Rig().to(30.0)
    r.brake = True
    r.press(5.0)
    r.fault = True
    r.drive().go(2.0)
    self.assertEqual(State.paused, r.state)
    r.press(1.0)
    self.assertEqual(State.disabled, r.state)

  def test_mode_1_in_park_with_the_foot_on_the_brake_a_press_switches_off(self):
    # a wait reason is present: the press is the off switch, whatever the brake does
    r = Rig(steering_mode=1).to(30.0)
    r.brake = True
    r.press(5.0)
    self.assertEqual(State.paused, r.state)
    t0 = r.t
    r.press(1.0)
    self.assertEqual(State.disabled, r.state)
    self.assertIn(OFF, texts(r.since(t0)))

  def test_mode_1_after_the_brake_is_released_the_press_is_off_again(self):
    r = Rig(gear="drive", steering_mode=1).to(30.0)
    r.v_ego = 10.0
    r.press(1.0)
    r.brake = True
    r.go(1.0)
    self.assertEqual(State.paused, r.state)
    r.brake = False
    r.go(1.0)
    self.assertTrue(r.mads.active)  # it came back by itself
    r.press(1.0)
    self.assertEqual(State.disabled, r.state)


class TestRulesKept(unittest.TestCase):
  def test_paused_by_the_brake_a_press_still_means_start(self):
    # "pause steering on brake" mode: paused with nothing to wait for but the driver's foot
    r = Rig(gear="drive", steering_mode=1).to(30.0)
    r.v_ego = 10.0
    r.press(1.0)
    self.assertTrue(r.mads.active)
    r.brake = True
    r.go(1.0)
    self.assertEqual(State.paused, r.state)
    t0 = r.t
    r.press(1.0)
    pressed = r.since(t0)[0]
    self.assertIn("lkasEnable", pressed.events_sp)
    self.assertNotIn("lkasDisable", pressed.events_sp)
    self.assertTrue(r.mads.enabled)
    self.assertNotIn(OFF, texts(r.since(t0)))

  def test_a_press_with_cruise_engaged_asks_for_manual_steering(self):
    r = Rig(gear="drive").to(30.0)
    r.v_ego = 20.0
    r.press(1.0)
    r.state_machine.state = log.SelfdriveState.OpenpilotState.enabled
    r.go(0.5)
    self.assertTrue(r.enabled)
    t0 = r.t
    r.press()
    self.assertIn("manualSteeringRequired", r.since(t0)[0].events_sp)

  def test_should_silent_enable_is_false_only_while_loading(self):
    r = Rig(gear="drive").to(9.0)
    cs = r.CS_prev
    self.assertFalse(r.mads.should_silent_lkas_enable(cs))
    r.to(T_MODEL + 1.0)
    self.assertTrue(r.mads.should_silent_lkas_enable(cs))


class TestTheNotices(unittest.TestCase):
  NOTICES = ((EventNameSP.lkasNotReady, NOT_READY, Priority.LOW), (EventNameSP.lkasReady, READY, Priority.LOWER),
             (EventNameSP.lkasArmed, ARMED, Priority.LOW), (EventNameSP.lkasOff, OFF, Priority.LOW))

  def test_one_line_silent_and_shown_in_every_state(self):
    for name, text, priority in self.NOTICES:
      entry = EVENTS_SP[name]
      self.assertEqual([ET.PERMANENT], list(entry), text)
      alert = entry[ET.PERMANENT]
      self.assertEqual((text, ""), (alert.alert_text_1, alert.alert_text_2))
      self.assertEqual(AudibleAlert.none, alert.audible_alert, text)
      self.assertEqual(AlertSize.small, alert.alert_size, text)
      self.assertEqual(AlertStatus.normal, alert.alert_status, text)
      self.assertEqual(priority, alert.priority, text)

  def test_event_numbers(self):
    # the log readers know them by number
    self.assertEqual((45, 46, 47, 48), tuple(int(n) for n, _, _ in self.NOTICES))

  def test_the_chimes_are_the_ones_of_enable_and_disable(self):
    self.assertEqual(AudibleAlert.engage, EVENTS_SP[EventNameSP.lkasEnable][ET.ENABLE].audible_alert)
    self.assertEqual(AudibleAlert.disengage, EVENTS_SP[EventNameSP.lkasDisable][ET.USER_DISABLE].audible_alert)


class TestTheRigIsSelfdrived(unittest.TestCase):
  def _step_calls(self):
    with open(SELFDRIVED) as f:
      tree = ast.parse(f.read())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SelfdriveD")
    step = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "step")
    return [ast.unparse(c.func) for c in sorted((n for n in ast.walk(step) if isinstance(n, ast.Call)), key=lambda c: (c.lineno, c.col_offset))]

  def test_step_order(self):
    # events, then openpilot's state machine, then MADS, then the alerts: the notices MADS adds in its update reach the
    # alert manager on the same frame
    self.assertEqual(["self.data_sample", "self.update_events", "self.state_machine.update", "self.mads.update", "self.update_alerts",
                      "self.button_state_tracker.update", "self.publish_selfdriveState"], self._step_calls())

  def test_the_models_events_come_before_the_return_for_startup(self):
    with open(SELFDRIVED) as f:
      src = f.read()
    self.assertLess(src.index("self.events.add(EventName.bigModelLoading)"), src.index("self.events.add(EventName.selfdriveInitializing)"))

  def test_pandad_reports_mads_enabled(self):
    with open(os.path.join(BASEDIR, "openpilot", "selfdrive", "pandad", "pandad.cc")) as f:
      src = f.read()
    self.assertIn('return sm->allAliveAndValid({"selfdriveStateSP"}) && mads.getEnabled();', src)

  def test_markers(self):
    for path, n in ((("mads", "mads.py"), 17), (("mads", "state.py"), 6), (("selfdrive", "selfdrived", "events.py"), 2)):
      with open(os.path.join(SP, *path)) as f:
        self.assertEqual(n, f.read().count(MARKER), path)
    with open(os.path.join(BASEDIR, "openpilot", "cereal", "custom.capnp")) as f:
      self.assertEqual(1, f.read().count(MARKER))


if __name__ == "__main__":
  unittest.main()
