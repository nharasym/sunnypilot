"""
HL-FEAT(accel-boost-restore) + HL-FEAT(relaxed-follow) + HL-FEAT(personality-alert): the three personality behaviours
this fork keeps after upstream removed or changed them in the 2026-11 sync:
  - sunnypilot's Acceleration Boost and its AccelBoostSP toggle (removed by sunnypilot #2124),
  - Relaxed following at 1.75 s (comma #39440 made it 1.45 s, the same as Standard),
  - the "Following Distance: <name>" alert on the comma four (comma #39327 blanked it there).
Plain unittest, no pytest fixtures and no acados import, so it runs on the Mac and through the on-device gate.
"""
import ast
import importlib
import inspect
import json
import os
import re
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import log
from openpilot.common.hardware import HARDWARE
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost, get_accel_boost
from openpilot.selfdrive.selfdrived import events as events_mod
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import ACCEL_BOOST_MAX, AccelBoostSP, get_boost_max
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[os.pardir] * 6))
Personality = log.LongitudinalPersonality
PERSONALITIES = (Personality.aggressive, Personality.standard, Personality.relaxed)
# the same map selfdrived builds (selfdrived.py LONGITUDINAL_PERSONALITY_MAP); importing selfdrived pulls in camera IPC
LONGITUDINAL_PERSONALITY_MAP = {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}


def _read(*parts):
  with open(os.path.join(ROOT, *parts)) as f:
    return f.read()


def _t_follow():
  """get_T_FOLLOW compiled from the long_mpc.py source: the module itself imports acados, which the Mac lacks."""
  tree = ast.parse(_read("openpilot", "selfdrive", "controls", "lib", "longitudinal_mpc_lib", "long_mpc.py"))
  fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "get_T_FOLLOW")
  ns = {"log": log}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), "long_mpc.get_T_FOLLOW", "exec"), ns)
  return ns["get_T_FOLLOW"]


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get_bool(self, key):
    assert key == "AccelBoostSP"
    return self.on


def _sm(personality=Personality.standard, enabled=True, brake_prob=0.05, gas_prob=0.3, v_ego=30.0, should_stop=False, lat_accel=0.0):
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  return {'modelV2': SimpleNamespace(meta=meta, action=action), 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality)}


def _settled(sm, e2e=0.0, frames=200):
  boost = AccelBoostSP()
  out = e2e
  for _ in range(frames):
    out = boost.update(sm, e2e, 0.0)
  return out


def _planner(op_long=True, on=True):
  sp = AccelBoostSP()
  sp.params = FakeParams(on)
  return SimpleNamespace(accel_boost_sp=sp, accel_boost=AccelBoost(), openpilot_longitudinal=op_long)


class TestAccelBoostRestore(unittest.TestCase):
  def test_same_interface_as_the_stock_boost(self):
    # the stock planner calls self.accel_boost.reset() and .update(sm, e2e, curve_offset) on whichever class is swapped
    # in: a missing method or a different argument list would crash plannerd on the road (the r20 lesson)
    for name in ("reset", "update"):
      stock = list(inspect.signature(getattr(AccelBoost, name)).parameters)
      ours = list(inspect.signature(getattr(AccelBoostSP, name)).parameters)
      self.assertEqual(len(ours), len(stock), name)
    self.assertEqual(list(inspect.signature(AccelBoostSP.update).parameters), ["self", "sm", "output_a_target_e2e", "curve_offset"])

  def test_stock_planner_only_uses_that_interface(self):
    src = _read("openpilot", "selfdrive", "controls", "lib", "longitudinal_planner.py")
    uses = set(re.findall(r"self\.accel_boost\.(\w+)", src))
    self.assertTrue(uses, "the stock planner no longer uses self.accel_boost: re-check the restore")
    self.assertLessEqual(uses, {"reset", "update"}, uses)
    for name in uses:
      self.assertTrue(callable(getattr(AccelBoostSP, name, None)), name)
    self.assertRegex(src, r"self\.accel_boost\.update\(sm, output_a_target_e2e, curve_offset\)")

  def test_caps_per_personality_are_r68s(self):
    self.assertEqual(ACCEL_BOOST_MAX, (0.4, 0.25, 0.1))
    self.assertEqual([get_boost_max(p) for p in PERSONALITIES], [0.4, 0.25, 0.1])

  def test_relaxed_gets_a_boost_again(self):
    # upstream's own boost gives Relaxed nothing; the restored one lifts a flat model request in every personality
    self.assertEqual(get_accel_boost(Personality.relaxed), (0.0, 0.0))
    self.assertAlmostEqual(_settled(_sm(Personality.relaxed)), 0.10, places=6)
    self.assertAlmostEqual(_settled(_sm(Personality.standard)), 0.25, places=6)
    self.assertAlmostEqual(_settled(_sm(Personality.aggressive)), 0.40, places=6)

  def test_never_lifts_a_braking_or_stopping_model(self):
    for p in PERSONALITIES:
      self.assertEqual(_settled(_sm(p), e2e=-0.7), -0.7)                 # the model is braking: nothing added
      self.assertEqual(_settled(_sm(p), e2e=-1.5), -1.5)
      self.assertEqual(_settled(_sm(p, should_stop=True), e2e=0.0), 0.0)  # the model plans a stop
      self.assertEqual(_settled(_sm(p, brake_prob=0.5), e2e=0.0), 0.0)    # the model expects a brake press
      self.assertEqual(_settled(_sm(p, lat_accel=2.5), e2e=0.0), 0.0)     # in a curve
      self.assertEqual(_settled(_sm(p, enabled=False), e2e=0.0), 0.0)     # not engaged
      self.assertEqual(_settled(_sm(p, v_ego=0.5), e2e=0.0), 0.0)         # crawling

  def test_only_ever_adds(self):
    for p in PERSONALITIES:
      for e2e in (-2.0, -0.7, -0.45, -0.2, 0.0, 0.5, 1.5):
        out = _settled(_sm(p), e2e=e2e)
        self.assertGreaterEqual(out, e2e)
        self.assertLessEqual(out - e2e, get_boost_max(p) + 1e-9)

  def test_builds_slowly_and_reset_clears_it(self):
    boost, sm = AccelBoostSP(), _sm(Personality.aggressive)
    first = boost.update(sm, 0.0, 0.0)
    self.assertAlmostEqual(first, 0.2 * DT_MDL)   # 0.2 m/s3 build: no step
    for _ in range(200):
      boost.update(sm, 0.0, 0.0)
    boost.reset()
    self.assertEqual((boost.boost, boost.total_boost), (0.0, 0.0))
    self.assertAlmostEqual(boost.update(sm, 0.0, 0.0), 0.2 * DT_MDL)

  def test_toggle_on_swaps_in_the_sunnypilot_boost(self):
    p = _planner(op_long=True, on=True)
    LongitudinalPlannerSP._update_accel_boost(p)
    self.assertIs(p.accel_boost, p.accel_boost_sp)

  def test_toggle_off_or_no_op_long_keeps_the_stock_boost(self):
    for op_long, on in ((True, False), (False, True), (False, False)):
      p = _planner(op_long=op_long, on=on)
      for _ in range(3):
        LongitudinalPlannerSP._update_accel_boost(p)
      self.assertIs(type(p.accel_boost), AccelBoost, (op_long, on))

  def test_toggle_read_every_params_period_and_switching_off_restores_stock(self):
    p = _planner(op_long=True, on=True)
    LongitudinalPlannerSP._update_accel_boost(p)
    self.assertIs(p.accel_boost, p.accel_boost_sp)
    p.accel_boost_sp.params.on = False
    period = int(PARAMS_UPDATE_PERIOD / DT_MDL)
    for _ in range(period - 1):
      LongitudinalPlannerSP._update_accel_boost(p)
    self.assertIs(p.accel_boost, p.accel_boost_sp)        # not re-read before the period is over
    LongitudinalPlannerSP._update_accel_boost(p)
    self.assertIs(type(p.accel_boost), AccelBoost)

  def test_planner_update_calls_the_swap(self):
    src = inspect.getsource(LongitudinalPlannerSP.update)
    self.assertIn("self._update_accel_boost()", src)

  def test_param_declared_default_on(self):
    self.assertRegex(_read("openpilot", "common", "params_keys.h"), r'\{"AccelBoostSP", \{PERSISTENT \| BACKUP, BOOL, "1"\}\}')

  def test_toggle_in_the_sunnylink_settings(self):
    text = _read("openpilot", "sunnypilot", "sunnylink", "settings_ui.json")
    json.loads(text)
    self.assertEqual(len(re.findall(r'"key": "AccelBoostSP"', text)), 1)


class TestRelaxedFollow(unittest.TestCase):
  def test_follow_times(self):
    t = _t_follow()
    self.assertEqual(t(Personality.relaxed), 1.75)
    self.assertEqual(t(Personality.standard), 1.45)
    self.assertEqual(t(Personality.aggressive), 1.25)
    self.assertEqual(t(), 1.45)

  def test_relaxed_is_the_longest_gap(self):
    t = _t_follow()
    self.assertGreater(t(Personality.relaxed), t(Personality.standard))
    self.assertGreater(t(Personality.standard), t(Personality.aggressive))

  def test_settings_text_no_longer_says_same_as_standard(self):
    self.assertNotIn("same distance as Standard", _read("openpilot", "selfdrive", "ui", "mici", "layouts", "settings", "driving.py"))


class TestPersonalityAlert(unittest.TestCase):
  def _alert(self, mod, personality):
    entry = mod.EVENTS[mod.EventName.personalityChanged]
    self.assertIn(ET.WARNING, entry)
    # selfdrived passes the personality's name (LONGITUDINAL_PERSONALITY_MAP), not the raw enum value
    return entry[ET.WARNING](None, None, None, False, 0, LONGITUDINAL_PERSONALITY_MAP[int(personality)])

  def test_comma_four_shows_the_name(self):
    # the comma-four alert table is applied at import time behind HARDWARE.get_device_type()
    with patch.object(HARDWARE, "get_device_type", return_value="mici"):
      mod = importlib.reload(events_mod)
    try:
      for personality, name in ((Personality.aggressive, "Aggressive"), (Personality.standard, "Standard"), (Personality.relaxed, "Relaxed")):
        alert = self._alert(mod, personality)
        self.assertEqual(alert.alert_text_1, "Following Distance: " + name)
        self.assertGreater(alert.duration, 1.0)
    finally:
      importlib.reload(events_mod)

  def test_other_devices_unchanged(self):
    with patch.object(HARDWARE, "get_device_type", return_value="tici"):
      mod = importlib.reload(events_mod)
    try:
      self.assertEqual(self._alert(mod, Personality.relaxed).alert_text_1, "Following Distance: Relaxed")
    finally:
      importlib.reload(events_mod)

  def test_no_blank_override_left_in_the_source(self):
    self.assertNotRegex(_read("openpilot", "selfdrive", "selfdrived", "events.py"), r"EventName\.personalityChanged:\s*\{\s*\}")


if __name__ == "__main__":
  unittest.main()
