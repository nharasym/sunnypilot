"""
HL-FEAT(curve-slowdown-toggle): the CurveSlowdown setting switches upstream's gentle curve slowdown (#39307) on and off.
Default ON = stock. Off: the e2e curve offset eases to zero at upstream's offset jerk and stays there.
Plain unittest (no pytest fixtures) so the on-device gate can run it.
"""
import os
import re
import json
import unittest
from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_ACCEL_OFFSET, MAX_OFFSET_JERK
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import (CURVE_SLOWDOWN_PARAM, CurveSlowdownOff,
                                                                             LongitudinalPlannerSP, NoCurveSpeed)

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[os.pardir] * 6))

# a sharp curve 2 s ahead: 20 m/s at 0.3 rad/s = 6 m/s2 lateral, well past upstream's 2.8
SHARP = SimpleNamespace(position=SimpleNamespace(t=[0.0, 1.0, 2.0, 3.0]), velocity=SimpleNamespace(x=[20.0] * 4),
                        orientationRate=SimpleNamespace(z=[0.0, 0.0, 0.3, 0.3]))


class FakeParams:
  def __init__(self, value):
    self.value, self.reads = value, 0

  def get(self, key, return_default=False):
    assert key == CURVE_SLOWDOWN_PARAM
    self.reads += 1
    return self.value


def _planner(curve_slowdown=True, vision=False, op_long=True):
  return SimpleNamespace(scc=SimpleNamespace(vision=SimpleNamespace(enabled=vision)), openpilot_longitudinal=op_long,
                         curve_speed=CurveSpeed(DT_MDL), dt=DT_MDL, curve_slowdown=curve_slowdown,
                         _curve_params=None, _curve_frame=0)


def _swap(p):
  LongitudinalPlannerSP._update_curve_speed(p)


def _run(p, model, seconds):
  out = 0.0
  for _ in range(int(round(seconds / DT_MDL))):
    _swap(p)
    out = p.curve_speed.update(model, 0.0)
  return out


class TestCurveSlowdownSetting(unittest.TestCase):
  def test_on_is_upstream(self):
    p = _planner(True)
    before = p.curve_speed
    _swap(p)
    self.assertIs(p.curve_speed, before)
    self.assertAlmostEqual(_run(p, SHARP, 2.0), -MAX_ACCEL_OFFSET)

  def test_planner_without_the_attribute_behaves_as_on(self):
    # upstream's own swap test builds a planner without curve_slowdown: it must stay stock
    p = _planner()
    del p.curve_slowdown
    _swap(p)
    self.assertIsInstance(p.curve_speed, CurveSpeed)

  def test_off_never_slows_for_a_curve(self):
    p = _planner(False)
    _swap(p)
    self.assertIsInstance(p.curve_speed, CurveSlowdownOff)
    self.assertEqual(_run(p, SHARP, 3.0), 0.0)

  def test_off_mid_curve_eases_out_at_upstream_jerk(self):
    p = _planner(True)
    self.assertAlmostEqual(_run(p, SHARP, 2.0), -MAX_ACCEL_OFFSET)
    p.curve_slowdown = False
    prev = p.curve_speed.accel_offset
    for _ in range(int(round(0.5 / DT_MDL))):
      _swap(p)
      now = p.curve_speed.update(SHARP, 0.0)
      self.assertLessEqual(now - prev, MAX_OFFSET_JERK * DT_MDL + 1e-9)  # no step
      self.assertGreaterEqual(now, prev)                                  # only easing out
      prev = now
    self.assertAlmostEqual(prev, -MAX_ACCEL_OFFSET + MAX_OFFSET_JERK * 0.5, places=6)
    self.assertEqual(_run(p, SHARP, 1.0), 0.0)

  def test_back_on_starts_fresh_and_ramps(self):
    p = _planner(False)
    _run(p, SHARP, 1.0)
    p.curve_slowdown = True
    _swap(p)
    self.assertIsInstance(p.curve_speed, CurveSpeed)
    self.assertNotIsInstance(p.curve_speed, NoCurveSpeed)
    first = p.curve_speed.update(SHARP, 0.0)
    self.assertAlmostEqual(first, -MAX_OFFSET_JERK * DT_MDL)  # ramps in, no step

  def test_reset_clears_the_ease_out(self):
    off = CurveSlowdownOff(DT_MDL, -0.4)
    off.reset()
    self.assertEqual(off.update(SHARP, 0.0), 0.0)

  def test_scc_vision_keeps_owning_curves_either_way(self):
    for setting in (True, False):
      p = _planner(setting, vision=True)
      _swap(p)
      self.assertIs(type(p.curve_speed), NoCurveSpeed)
      self.assertEqual(p.curve_speed.update(SHARP, 0.0), 0.0)

  def test_without_op_long_the_setting_still_applies(self):
    p = _planner(False, vision=True, op_long=False)
    _swap(p)
    self.assertIsInstance(p.curve_speed, CurveSlowdownOff)

  def test_setting_is_read_every_params_period(self):
    p = _planner(True)
    p._curve_params = FakeParams(False)
    LongitudinalPlannerSP._read_curve_slowdown(p)
    self.assertFalse(p.curve_slowdown)
    p._curve_params.value = True
    for _ in range(10):
      LongitudinalPlannerSP._read_curve_slowdown(p)
    self.assertFalse(p.curve_slowdown)  # not re-read every frame
    self.assertEqual(p._curve_params.reads, 1)

  def test_unset_param_reads_as_on(self):
    p = _planner(False)
    p._curve_params = FakeParams(None)
    LongitudinalPlannerSP._read_curve_slowdown(p)
    self.assertTrue(p.curve_slowdown)

  def test_param_declared_default_on(self):
    with open(os.path.join(ROOT, "openpilot", "common", "params_keys.h")) as f:
      keys = f.read()
    self.assertRegex(keys, r'\{"CurveSlowdown", \{PERSISTENT \| BACKUP, BOOL, "1"\}\}')

  def test_toggle_in_the_sunnylink_settings(self):
    with open(os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui.json")) as f:
      text = f.read()
    json.loads(text)
    self.assertEqual(len(re.findall(r'"key": "CurveSlowdown"', text)), 1)


if __name__ == "__main__":
  unittest.main()
