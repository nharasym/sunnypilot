"""HL-FIX(lkas-button): the comma and the panda end every press sequence in the same state.

The rig of test_lkas_button.py (selfdrived's step with the real MADS) runs side by side with the panda's real safety code
(opendbc's libsafety, compiled here, Toyota mode with MADS). Both get the same presses, as the car delivers them:
  - the camera sends its status frame (0x412, bus 2) once a second and at once on a press, and a press restarts that second
    (route 000001da, 2026-12-23 17:05:55: frames 1.01 s apart, press frames 0.16 to 0.38 s apart, the next one 1.01 s later);
  - the panda gets the car's safety mode shortly after selfdrived's init, and its first camera frame is only a baseline;
  - pandad reports mads.enabled to the panda 10 times a second, the panda checks it once a second and withdraws steering
    after three checks in a row that said "off" (board/main.c, the 1 Hz part of the tick; opendbc safety/sunnypilot/mads.h);
  - the comma reads the panda's permission back 10 times a second (pandaStates.controlsAllowedLateral).

Not a gate module: it compiles C with the host compiler. Run it on the Mac (pytest, or python -m unittest).
"""
import unittest
from unittest import mock

from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

import openpilot.sunnypilot.mads.mads as mads_module
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.mads.mads import LATERAL_MISMATCH_MAX_COUNT, PANDA_SETTLE_S
from openpilot.sunnypilot.mads.tests.lkas_button_rig import T_MODEL, T_PANDA, Rig, SafetyModel, State

EPS_SCALE = 73     # the Toyota torque mode's safety param (test_toyota.py)
CAMERA_PERIOD = 1.01
WITHDRAWN_BY = 3.2  # three 1 Hz checks, and the 0.1 s report


class Pair:
  def __init__(self, camera_status=0, camera_phase=0.4, check_phase=0.7, **rig):
    self.rig = Rig(**rig)
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety("toyota_nodsu_pt_generated")
    self.car_mode = False
    self.status = camera_status           # the camera's own LKAS_STATUS: it toggles on every press
    self.next_camera = camera_phase       # when its next once-a-second frame is due
    self.next_check = check_phase         # the panda's next 1 Hz check
    self.allowed: list[bool] = []         # the panda's permission, frame by frame
    self.worst = 0                        # the longest the comma steered without the panda's permission, in frames
    self.rig.panda_mode = SafetyModel.elm327
    self.rig.panda_allows = False

  def _rx(self, name, bus, values):
    self.safety.safety_rx_hook(self.packer.make_can_msg_safety(name, bus, values))

  def _camera_frame(self, pulse):
    if self.car_mode:
      self._rx("LKAS_HUD", 2, {"LKAS_STATUS": self.status, "LDA_ON_MESSAGE": pulse})
      self._rx("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": 0 for w in ("FR", "FL", "RR", "RL")})  # the bus's next message
    self.next_camera = self.rig.t + CAMERA_PERIOD

  def step(self, press=False):
    r = self.rig
    t = r.t + DT_CTRL
    if not self.car_mode and t >= r.t_panda:
      self.safety.set_current_safety_param_sp(0)
      self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, EPS_SCALE)
      self.safety.init_tests()
      self.safety.set_mads_params(True, False, False)       # MADS on, steering stays on while braking
      self.safety.set_mads_main_cruise_keep_lateral(True)   # and when ACC main goes off
      self.safety.set_heartbeat_engaged_mads(False)
      self.car_mode = True
      r.panda_mode = SafetyModel.toyota
    if press:
      self.status = 0 if self.status else 1
      self._camera_frame(pulse=1 if self.status else 0)
      r.press_next = True
    elif t >= self.next_camera:
      self._camera_frame(pulse=0)
    r.step()
    if self.car_mode:
      if r.sm.frame % 10 == 0:
        self.safety.set_heartbeat_engaged_mads(bool(r.mads.enabled))
        r.panda_allows = bool(self.safety.get_controls_allowed_lateral())
      if r.t >= self.next_check:
        self.safety.mads_heartbeat_check()
        self.next_check += 1.0
    self.allowed.append(bool(self.car_mode and self.safety.get_controls_allowed_lateral()))
    self.worst = max(self.worst, r.mads.lateral_mismatch_counter)

  def to(self, t):
    while self.rig.t < t - 1e-9:
      self.step()
    return self

  def go(self, seconds):
    return self.to(self.rig.t + seconds)

  def press(self, settle=0.0):
    self.step(press=True)
    return self.go(settle)

  @property
  def panda_allows(self) -> bool:
    return bool(self.safety.get_controls_allowed_lateral())

  @property
  def comma_on(self) -> bool:
    return bool(self.rig.mads.enabled)

  def mismatch_alarm(self) -> bool:
    return any("controlsMismatchLateral" in f.events_sp for f in self.rig.frames)

  def worst_mismatch(self) -> int:
    return self.worst


class TestCommaAndPandaAgree(unittest.TestCase):
  def _same(self, p, on, msg=""):
    self.assertEqual(on, p.comma_on, f"comma {msg}")
    self.assertEqual(on, p.panda_allows, f"panda {msg}")
    self.assertFalse(p.mismatch_alarm(), msg)

  def test_parked_on_then_off(self):
    p = Pair().to(30.0)
    p.press(0.5)
    self._same(p, True, "armed")
    self.assertEqual(State.paused, p.rig.state)
    p.go(20.0)
    self._same(p, True, "armed for 20 s: the heartbeat keeps the permission")
    p.press()
    self.assertFalse(p.comma_on)
    p.go(WITHDRAWN_BY)
    self._same(p, False, "off")

  def test_on_off_on_0_16_s_apart(self):
    p = Pair().to(30.0)
    p.press(0.15)
    p.press(0.15)
    p.press(WITHDRAWN_BY)
    self._same(p, True)
    p.go(10.0)
    self._same(p, True)

  def test_on_off_0_16_s_apart(self):
    p = Pair().to(30.0)
    p.press(0.15)
    p.press(WITHDRAWN_BY)
    self._same(p, False)

  def test_the_seven_presses_of_dec_23(self):
    for camera_phase in (0.0, 0.25, 0.5, 0.75):
      for check_phase in (0.0, 0.33, 0.66):
        p = Pair(camera_phase=camera_phase, check_phase=check_phase).to(30.0)
        p.press(10.0)
        self._same(p, True, "armed")
        for gap in (1.64, 0.38, 0.21, 0.16, 0.17, 0.18):
          p.press(gap - DT_CTRL)
        p.press(WITHDRAWN_BY)
        self._same(p, False, (camera_phase, check_phase))

  def test_steady_pressing_in_park_and_in_drive(self):
    # every rhythm and both end states, against every phase of the panda's 1 Hz check
    for gear in ("park", "drive"):
      for gap in (0.16, 0.3, 0.5, 0.7, 1.0, 1.3, 2.0):
        for n in (6, 7):
          for check_phase in (0.0, 0.25, 0.5, 0.75):
            p = Pair(gear=gear, check_phase=check_phase).to(30.0)
            for _ in range(n):
              p.press(gap - DT_CTRL)
            p.go(WITHDRAWN_BY)
            self._same(p, n % 2 == 1, (gear, gap, n, check_phase))
            # the comma never asked for steering the panda did not allow for longer than the 0.1 s report
            self.assertLess(p.worst_mismatch(), 30, (gear, gap, n, check_phase))

  def test_armed_while_the_model_loads_then_steering(self):
    p = Pair(gear="drive").to(9.5)
    p.press(0.5)
    self._same(p, True, "armed")
    p.to(T_MODEL + 10.0)
    self.assertTrue(p.rig.mads.active)
    self._same(p, True, "steering")
    self.assertTrue(all(p.allowed[i] for i, f in enumerate(p.rig.frames) if f.active))

  def test_a_press_before_the_panda_has_the_cars_mode(self):
    p = Pair().to(3.0)
    p.press()
    p.to(30.0)
    self._same(p, False)
    self.assertNotIn(True, p.allowed)
    p.press(0.5)
    self._same(p, True, "the next press")

  def test_a_press_the_panda_takes_as_its_baseline(self):
    # the car's mode is set and no camera frame has come yet: the press frame only sets the panda's baseline
    for camera_status in (0, 1):
      p = Pair(camera_status=camera_status, camera_phase=T_PANDA + 0.9).to(T_PANDA + 0.3)
      p.press()
      p.to(30.0)
      self.assertNotIn(True, p.allowed, camera_status)
      self._same(p, False, camera_status)
      self.assertIn("Not Ready", Rig.shown(p.rig.frames))
      p.press(0.5)
      self._same(p, True, "the next press")

  def test_a_press_only_the_panda_counts(self):
    # in the wait after startup, once the panda has its baseline: it allows steering, the comma says "Not Ready" and
    # reports off, and the panda withdraws by itself
    p = Pair(camera_phase=T_PANDA + 0.2).to(T_PANDA + PANDA_SETTLE_S - 0.5)
    p.press()
    self.assertTrue(p.panda_allows)
    self.assertFalse(p.comma_on)
    p.go(WITHDRAWN_BY)
    self._same(p, False)
    p.to(30.0)
    p.press(0.5)
    self._same(p, True, "the next press")

  def test_without_the_wait_that_press_arms_only_the_comma(self):
    # why PANDA_SETTLE_S exists: the same baseline press with the wait taken out leaves the comma armed and the panda
    # not allowing, and the first steering ends in the lateral mismatch alarm
    with mock.patch.object(mads_module, "PANDA_SETTLE_FRAMES", 0):
      p = Pair(gear="drive", camera_phase=T_PANDA + 0.9).to(T_PANDA + 0.3)
      p.press()
      p.to(T_MODEL - 0.5)
      self.assertTrue(p.comma_on)
      self.assertFalse(p.panda_allows)
      p.to(T_MODEL + 3.0)
      self.assertTrue(p.mismatch_alarm())
      self.assertGreaterEqual(LATERAL_MISMATCH_MAX_COUNT, 100)


if __name__ == "__main__":
  unittest.main()
