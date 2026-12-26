"""HL-FIX(lkas-button): one press of the steering-assist button is one toggle, whatever the car's camera is doing.

openpilot reads the button from the car camera's own frames. With cruise engaged the camera goes active about 4 s after
an on-press, gives up 2 s later and stays in a fault look until the next press, and that press only clears the look.
Before this fix that press was not counted, so on 2026-12-25 nearly every press after the first needed a second one
about a second later (21 such presses since October, 9 that day); and once the camera's own blip was counted as a press
and switched steering assist off by itself (route 000001e3 at 425.55 s).

The camera models and the logged frames go through the real carstate (opendbc) into selfdrived's own step() with the
real MADS (lkas_button_camera.py, lkas_button_rig.py). The panda's side of the same sequences: test_lkas_button_panda.py.
"""
import unittest

from opendbc.car.toyota.tests.test_toyota_lkas_button import DRIVE_0F, DRIVE_1E2, DRIVE_1E3, FAULT, OFF
from openpilot.sunnypilot.mads.tests.lkas_button_camera import Camera, LoggedCamera, Road
from openpilot.sunnypilot.mads.tests.lkas_button_rig import T_MODEL, Rig, State

T0 = T_MODEL + 2.0  # after startup and the model's load: every press counts


def road(**kw) -> Road:
  return Road(**kw).to(T0).cruise()


class TestOnePressOneToggle(unittest.TestCase):
  def test_on_with_cruise_engaged_and_the_camera_gives_up(self):
    d = road()
    d.press(0.5)
    self.assertTrue(d.on and d.steering)
    t0 = d.rig.t
    d.go(12.0)                                       # the camera goes active, gives up, and stays in its fault look
    self.assertEqual(FAULT, d.camera.sent[-1][1])
    self.assertTrue(d.on and d.steering)
    self.assertEqual(1, len(d.counted))              # none of the camera's own moves was a press
    self.assertEqual([], Rig.heard(d.rig.since(t0)))
    self.assertEqual([], Rig.shown(d.rig.since(t0)))

  def test_off_with_cruise_engaged_is_one_press(self):
    # was: the press only cleared the camera's fault look and nothing happened; the second press switched it off
    d = road()
    d.press(12.0)
    t0 = d.rig.t
    d.press()
    self.assertEqual(OFF, d.camera.sent[-1][1])      # the camera's frame for it: its off look, status 0 as before
    self.assertFalse(d.on)
    self.assertEqual(State.disabled, d.rig.state)
    d.go(5.0)
    self.assertFalse(d.on)
    self.assertEqual(2, len(d.counted))
    self.assertEqual(["disengage"], Rig.heard(d.rig.since(t0)))

  def test_on_again_is_one_press(self):
    d = road()
    d.press(12.0)
    d.press(8.0)
    d.press(0.5)
    self.assertTrue(d.on and d.steering)
    d.go(12.0)                                       # the camera gives up again
    self.assertTrue(d.on and d.steering)
    self.assertEqual(3, len(d.counted))

  def test_on_while_the_camera_is_in_its_fault_look_is_one_press(self):
    # the comma off and the camera left on (in its fault look): the press that clears the look is the on-press
    # (was: nothing, then on at the second press)
    d = road()
    d.press(12.0)                                    # on; the camera gives up
    d.press(0.3)                                     # off
    d.press(12.0)                                    # on again; the camera gives up again
    d.rig.mads.state_machine.state = State.disabled  # steering assist ended some other way: the camera is not told
    d.go(1.0)
    self.assertFalse(d.on)
    self.assertEqual(FAULT, d.camera.sent[-1][1])
    d.press(0.5)
    self.assertEqual(OFF, d.camera.sent[-1][1])
    self.assertTrue(d.on and d.steering)

  def test_two_presses_a_second_apart_are_two_toggles(self):
    # the habit the old rule taught: press, nothing, press again. Now the first press already did it and the second
    # one undoes it
    d = road()
    d.press(12.0)
    self.assertTrue(d.on)
    d.press(1.0)
    self.assertFalse(d.on)
    d.press(1.0)
    self.assertTrue(d.on)
    self.assertEqual(3, len(d.counted))
    for gap in (0.2, 0.5, 1.0, 2.7):
      d = road()
      d.press(12.0)
      for n in range(1, 7):
        d.press(gap)
        self.assertEqual(n % 2 == 0, d.on, (gap, n))
      self.assertEqual(7, len(d.counted), gap)

  def test_a_press_while_the_camera_is_active_is_off(self):
    d = road()
    d.press(5.0)                                     # 5 s after the on-press: the camera is in its active state
    self.assertEqual("active", d.camera.state)
    d.press(0.5)
    self.assertFalse(d.on)
    d.go(10.0)
    self.assertFalse(d.on)
    self.assertEqual(2, len(d.counted))

  def test_every_moment_after_an_on_press(self):
    # an off-press at any moment of the camera's own sequence (standby, active, the beeps, the fault look) is one press
    for tenths in range(1, 100, 4):
      d = road()
      d.press(tenths / 10)
      self.assertTrue(d.on, tenths)
      d.press(0.5)
      self.assertFalse(d.on, tenths)
      d.press(0.5)
      self.assertTrue(d.on, tenths)
      self.assertEqual(3, len(d.counted), tenths)

  def test_without_cruise_the_camera_stays_in_standby(self):
    d = Road(camera=Camera(gives_up=False)).to(T0)
    d.press(30.0)
    self.assertTrue(d.on)
    d.press(30.0)
    self.assertFalse(d.on)
    d.press(1.0)
    self.assertTrue(d.on)
    self.assertEqual(3, len(d.counted))

  def test_a_camera_left_on_at_the_start_of_the_drive(self):
    # lane tracing remembered on: the first press switches the camera off and the comma on
    d = Road(camera=Camera(on=True)).to(T0).cruise()
    self.assertEqual(0, len(d.counted))
    d.press(12.0)
    self.assertTrue(d.on)
    d.press(12.0)                                    # the camera's on-press, then it gives up
    self.assertFalse(d.on)
    d.press(1.0)                                     # out of its fault look
    self.assertTrue(d.on)


class TestLoggedStretches(unittest.TestCase):
  def _play(self, frames, on):
    d = road()
    if on:
      d.rig.press(1.0)
    self.assertEqual(on, d.on)
    d.camera = LoggedCamera(frames, d.rig.t + 1.0)
    t0 = d.rig.t + 1.0 - frames[0][0]
    states = []
    while not d.camera.done:
      n = len(d.counted)
      d.step()
      if len(d.counted) > n:
        states.append((round(d.rig.t - t0, 2), d.on))
    d.go(2.0)
    return d, states

  def test_dec_25_route_1e2(self):
    # as driven: on at 198.64, nothing at 207.73, OFF at 209.03, nothing at 227.36, ON at 228.21
    d, states = self._play(DRIVE_1E2, on=False)
    self.assertEqual([(198.64, True), (207.73, False), (209.03, True), (227.36, False), (228.21, True)], states)
    self.assertTrue(d.on)

  def test_dec_25_route_1e3_the_blip(self):
    # as driven: nothing at 419.07, on at 419.84, OFF BY ITSELF at 425.55 (the blip's return), nothing at 429.94, on
    # at 432.26. Now the blip changes nothing, and each of the four presses is one toggle
    d, states = self._play(DRIVE_1E3, on=True)
    self.assertEqual([(419.07, False), (419.84, True), (429.94, False), (432.26, True)], states)
    blip = [f for f in d.rig.frames if 424.0 < f.t - (d.rig.frames[-1].t - 2.0 - 438.15) < 429.0]
    self.assertTrue(blip and all(f.enabled for f in blip))
    self.assertEqual([], Rig.heard(blip))

  def test_july_route_0f_eleven_presses_in_twelve_seconds(self):
    d, states = self._play(DRIVE_0F, on=True)
    self.assertEqual([t for t, _, pressed in DRIVE_0F if pressed], [t for t, _ in states])
    self.assertEqual([i % 2 == 1 for i in range(11)], [on for _, on in states])
    self.assertFalse(d.on)


if __name__ == "__main__":
  unittest.main()
