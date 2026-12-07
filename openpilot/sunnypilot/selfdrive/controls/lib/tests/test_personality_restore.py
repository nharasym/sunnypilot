"""
HL-FEAT(accel-boost-restore) + HL-FEAT(relaxed-follow) + HL-FEAT(personality-alert): the three personality behaviours
this fork keeps after upstream removed or changed them in the 2026-11 sync:
  - sunnypilot's Acceleration Boost and its AccelBoostSP toggle (removed by sunnypilot #2124),
  - Relaxed following at 1.75 s (comma #39440 made it 1.45 s, the same as Standard),
  - the "Following Distance: <name>" alert on the comma four (comma #39327 blanked it there),
and HL-FIX(personality-flicker), comma #39566 taken early: a press must not flip back for a params-thread tick.
Plain unittest, no pytest fixtures and no acados import, so it runs on the Mac and through the on-device gate.
"""
import ast
import importlib.util
import inspect
import json
import math
import os
import re
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from openpilot.cereal import log
from openpilot.common.hardware import HARDWARE
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost, get_accel_boost
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.selfdrived import events as events_mod
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import ACCEL_BOOST_MAX, AccelBoostSP, get_boost_max
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Priority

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


def _params_thread():
  """SelfdriveD.params_thread compiled from the selfdrived.py source: importing selfdrived pulls in camera IPC."""
  tree = ast.parse(_read("openpilot", "selfdrive", "selfdrived", "selfdrived.py"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SelfdriveD")
  fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "params_thread")
  ns = {"time": SimpleNamespace(sleep=lambda _s: None)}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), "selfdrived.params_thread", "exec"), ns)
  return ns["params_thread"]


class OnePass:
  """An event that lets the params thread's loop run exactly once."""
  def __init__(self):
    self.checks = 0

  def is_set(self):
    self.checks += 1
    return self.checks > 1


class StoredParams:
  """The params store as the thread sees it: LongitudinalPersonality is whatever has landed on disk so far."""
  def __init__(self, personality):
    self.personality = personality

  def get(self, key, return_default=False):
    assert key == "LongitudinalPersonality", key
    return self.personality

  def get_bool(self, key):
    return False


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get_bool(self, key):
    assert key == "AccelBoostSP"
    return self.on


def _plan(v_ego, stop_at=None, v_floor=0.0):
  """The model's 10 s plan: hold v_ego, or brake evenly to v_floor at stop_at metres (0 = a planned stop)."""
  t = [float(x) for x in ModelConstants.T_IDXS]
  if stop_at is None:
    return [v_ego * k for k in t], [v_ego] * len(t)
  a = (v_ego ** 2 - v_floor ** 2) / (2.0 * stop_at)
  t_end = (v_ego - v_floor) / a
  v = [max(v_ego - a * k, v_floor) for k in t]
  x = [v_ego * min(k, t_end) - 0.5 * a * min(k, t_end) ** 2 + v_floor * max(k - t_end, 0.0) for k in t]
  return x, v


def _sm(personality=Personality.standard, enabled=True, brake_prob=0.05, gas_prob=0.3, v_ego=30.0, should_stop=False, lat_accel=0.0,
        stop_at=None, v_floor=0.0):
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  x, v = _plan(v_ego if math.isfinite(v_ego) else 30.0, stop_at, v_floor)
  model = SimpleNamespace(meta=meta, action=action, position=SimpleNamespace(x=x), velocity=SimpleNamespace(x=v))
  return {'modelV2': model, 'carState': SimpleNamespace(vEgo=v_ego),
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
      self.assertEqual(_settled(_sm(p, should_stop=True), e2e=0.0), 0.0)  # the model says stop
      self.assertEqual(_settled(_sm(p, stop_at=50.0), e2e=0.0), 0.0)     # the model plans a stop ahead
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

  def test_no_boost_while_the_model_plans_a_stop(self):
    # HL-FIX(boost-stop-gate): the owner's call 2026-12-07, "a bad idea to add boost when we want to stop"
    # (speed, stop distance) pairs the model's 10 s plan can reach: 67 mph up to 99 m, 22 mph up to 45 m
    for p in PERSONALITIES:
      for v_ego, stop_at in ((30.0, 5.0), (30.0, 30.0), (30.0, 99.0), (10.0, 5.0), (10.0, 30.0), (10.0, 45.0)):
        self.assertEqual(_settled(_sm(p, v_ego=v_ego, stop_at=stop_at)), 0.0, (p, v_ego, stop_at))

  def test_a_stop_ahead_releases_the_boost_at_one_m_per_s3(self):
    boost = AccelBoostSP()
    for _ in range(200):
      boost.update(_sm(Personality.aggressive), 0.0, 0.0)
    self.assertAlmostEqual(boost.boost, 0.4)
    outs = [boost.update(_sm(Personality.aggressive, stop_at=60.0), 0.0, 0.0) for _ in range(12)]
    expected = [max(0.4 - 1.0 * DT_MDL * (k + 1), 0.0) for k in range(12)]
    np.testing.assert_allclose(outs, expected, atol=1e-9)
    self.assertEqual(outs[-1], 0.0)  # 0.4 s from the cap to nothing

  def test_the_boost_builds_back_once_the_stop_clears(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(_sm(Personality.standard, stop_at=40.0), 0.0, 0.0)
    self.assertEqual(boost.boost, 0.0)
    self.assertAlmostEqual(boost.update(_sm(Personality.standard), 0.0, 0.0), 0.2 * DT_MDL)  # the light turned green

  def test_slowing_or_far_stops_keep_the_boost(self):
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      self.assertAlmostEqual(_settled(_sm(p, stop_at=150.0)), cap, places=6)               # beyond 100 m: not yet
      self.assertAlmostEqual(_settled(_sm(p, stop_at=40.0, v_floor=1.5)), cap, places=6)  # slowing to 1.5 m/s, not stopping

  def test_no_boost_while_the_curve_slowdown_eases_off(self):
    # HL-FIX(boost-curve-gate): comma's boost does the same; off, the boost cancelled up to 0.40 of the 0.5 ease-off
    for p in PERSONALITIES:
      boost = AccelBoostSP()
      for _ in range(200):
        boost.update(_sm(p), 0.0, 0.0)
      prev, offset = None, 0.0
      for _ in range(30):  # the stock CurveSpeed ramp: 0.5 m/s3 to -0.5
        offset = max(offset - 0.5 * DT_MDL, -0.5)
        out = boost.update(_sm(p), 0.0 + offset, offset)
        if prev is not None:
          self.assertLessEqual(out, prev + 1e-12)
        prev = out
      self.assertEqual(boost.boost, 0.0)
      self.assertEqual(out, -0.5)  # the full ease-off, nothing taken back
      self.assertAlmostEqual(boost.update(_sm(p), 0.0, 0.0), 0.2 * DT_MDL)  # past the bend: builds back from zero

  def test_light_model_braking_fades_the_boost(self):
    # the fade follows the model's own request: full at -0.2 and above, half at -0.45, none at -0.7 and below
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      self.assertAlmostEqual(_settled(_sm(p), e2e=-0.45), -0.45 + 0.5 * cap, places=6)
      self.assertAlmostEqual(_settled(_sm(p), e2e=-0.2), -0.2 + cap, places=6)

  def test_each_gate_scales_the_boost(self):
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      self.assertAlmostEqual(_settled(_sm(p, brake_prob=0.2)), 0.5 * cap, places=6)                # halfway up the brake gate
      self.assertAlmostEqual(_settled(_sm(p, brake_prob=0.5, gas_prob=0.7)), 0.5 * cap, places=6)  # gas outvotes a closed brake gate
      self.assertAlmostEqual(_settled(_sm(p, lat_accel=2.0)), 0.5 * cap, places=6)                 # halfway into the curve fade
      self.assertAlmostEqual(_settled(_sm(p, v_ego=1.5)), 0.5 * cap, places=6)                     # halfway up the speed fade

  def test_releases_at_one_m_per_s3(self):
    boost = AccelBoostSP()
    for _ in range(200):
      boost.update(_sm(Personality.aggressive), 0.0, 0.0)
    out = boost.update(_sm(Personality.aggressive, brake_prob=0.5), 0.0, 0.0)  # the brake gate closes
    self.assertAlmostEqual(out, 0.4 - 1.0 * DT_MDL, places=9)

  def test_a_toggle_change_zeroes_the_boost(self):
    boost = AccelBoostSP()
    boost.params = FakeParams(True)
    self.assertTrue(boost.update_params())
    for _ in range(200):
      boost.update(_sm(Personality.aggressive), 0.0, 0.0)
    boost.params.on = False
    for _ in range(int(PARAMS_UPDATE_PERIOD / DT_MDL) - 1):
      self.assertFalse(boost.update_params())
    self.assertAlmostEqual(boost.boost, 0.4)  # nothing changes before the next read
    self.assertTrue(boost.update_params())
    self.assertEqual((boost.boost, boost.total_boost), (0.0, 0.0))

  def test_an_unchanged_setting_never_touches_the_boost(self):
    # without the 'enabled == self.enabled' early return the boost would drop to 0 at every 3 s read while driving
    boost = AccelBoostSP()
    boost.params = FakeParams(True)
    self.assertTrue(boost.update_params())
    for _ in range(200):
      boost.update(_sm(Personality.aggressive), 0.0, 0.0)
    for _ in range(3 * int(PARAMS_UPDATE_PERIOD / DT_MDL)):
      self.assertFalse(boost.update_params())
      boost.update(_sm(Personality.aggressive), 0.0, 0.0)
      self.assertAlmostEqual(boost.boost, 0.4)

  def test_the_first_frame_of_a_curve_slowdown_starts_the_release(self):
    # HL-FIX(boost-curve-gate): any offset closes the gate, not only a big one
    for p in PERSONALITIES:
      boost = AccelBoostSP()
      for _ in range(200):
        boost.update(_sm(p), 0.0, 0.0)
      offset = -0.5 * DT_MDL  # CurveSpeed's first step (0.5 m/s3)
      boost.update(_sm(p), offset, offset)
      self.assertAlmostEqual(boost.boost, get_boost_max(p) - 1.0 * DT_MDL)

  def test_a_bad_value_never_sticks(self):
    # HL-FIX(accel-boost-nan): before the guard one NaN kept the boost (and with it the e2e candidate) NaN until the
    # next disengage, and the planner's min() then never picked the model's own braking
    nan, inf = float("nan"), float("inf")
    good = _sm(Personality.aggressive)
    bad_frames = {
      "brake prob": (_sm(Personality.aggressive, brake_prob=nan), 0.0),
      "gas prob": (_sm(Personality.aggressive, gas_prob=nan), 0.0),
      "curvature": (_sm(Personality.aggressive, lat_accel=nan), 0.0),
      "speed": (_sm(Personality.aggressive, v_ego=inf), 0.0),
      "model request": (good, nan),
    }
    for name, (bad, e2e) in bad_frames.items():
      boost = AccelBoostSP()
      for _ in range(200):
        boost.update(good, 0.0, 0.0)
      self.assertAlmostEqual(boost.boost, 0.4, msg=name)
      out = boost.update(bad, e2e, 0.0)
      self.assertTrue(out == e2e or (math.isnan(out) and math.isnan(e2e)), (name, out))  # the request passes unchanged
      self.assertEqual((boost.boost, boost.total_boost), (0.0, 0.0), name)
      self.assertAlmostEqual(boost.update(good, 0.0, 0.0), 0.2 * DT_MDL, msg=name)      # the next good frame builds from zero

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


def _events_as(device_type):
  """A private copy of events.py imported as if on `device_type` (the comma-four table is applied at import time
  behind HARDWARE.get_device_type()). Reloading the shared module instead left later tests in the same process with
  two sets of alert classes (3 state-machine tests failed after this class)."""
  spec = importlib.util.spec_from_file_location(f"_events_{device_type}_copy", inspect.getsourcefile(events_mod))
  mod = importlib.util.module_from_spec(spec)
  with patch.object(HARDWARE, "get_device_type", return_value=device_type):
    spec.loader.exec_module(mod)
  return mod


class TestPersonalityAlert(unittest.TestCase):
  def _alert(self, mod, personality):
    entry = mod.EVENTS[mod.EventName.personalityChanged]
    self.assertIn(mod.ET.WARNING, entry)
    # selfdrived passes the personality's name (LONGITUDINAL_PERSONALITY_MAP), not the raw enum value
    return entry[mod.ET.WARNING](None, None, None, False, 0, LONGITUDINAL_PERSONALITY_MAP[int(personality)])

  def test_comma_four_shows_the_name(self):
    mod = _events_as("mici")
    for personality, name in ((Personality.aggressive, "Aggressive"), (Personality.standard, "Standard"), (Personality.relaxed, "Relaxed")):
      alert = self._alert(mod, personality)
      self.assertEqual(alert.alert_text_1, "Following Distance: " + name)
      self.assertEqual(alert.duration, int(1.5 / DT_CTRL))  # Alert.duration is in frames

  def test_comma_four_alert_is_a_small_silent_banner(self):
    alert = self._alert(_events_as("mici"), Personality.relaxed)
    self.assertEqual(alert.alert_text_2, "")
    self.assertEqual(alert.priority, Priority.LOWER)
    self.assertEqual(alert.alert_size, log.SelfdriveState.AlertSize.small)
    self.assertEqual(alert.audible_alert, log.SelfdriveState.AudibleAlert.none)

  def test_other_devices_unchanged(self):
    self.assertEqual(self._alert(_events_as("tici"), Personality.relaxed).alert_text_1, "Following Distance: Relaxed")

  def test_shared_events_module_untouched(self):
    before = events_mod.EVENTS
    _events_as("mici")
    self.assertIs(events_mod.EVENTS, before)

  def test_no_blank_override_left_in_the_source(self):
    self.assertNotRegex(_read("openpilot", "selfdrive", "selfdrived", "events.py"), r"EventName\.personalityChanged:\s*\{\s*\}")


class TestPersonalityFlicker(unittest.TestCase):
  """The button saves without waiting (Params.put block=False) and the params thread re-reads every 0.1 s. Before the
  fix a re-read that landed before the save set the personality back to the old value for a tick (r72 logs: 7 presses
  looked like 21 changes), and r73's restored alert reads that value."""
  def setUp(self):
    self.thread = _params_thread()
    self.sd = SimpleNamespace(params=StoredParams(Personality.relaxed), mads=SimpleNamespace(read_params=lambda: None),
                              personality=Personality.relaxed, _personality_param=Personality.relaxed)

  def _tick(self):
    self.thread(self.sd, OnePass())

  def _press(self):
    # what selfdrived's button handler does: decrement now, save without waiting
    self.sd.personality = (self.sd.personality - 1) % 3

  def test_press_survives_a_reread_before_the_save_lands(self):
    self._press()
    self._tick()  # the store still says relaxed
    self.assertEqual(self.sd.personality, Personality.standard)

  def test_adopts_the_saved_value_once_it_lands(self):
    self._press()
    self._tick()
    self.sd.params.personality = Personality.standard
    self._tick()
    self.assertEqual(self.sd.personality, Personality.standard)
    self.assertEqual(self.sd._personality_param, Personality.standard)

  def test_still_follows_a_change_made_elsewhere(self):
    # the settings screens and sunnylink only write the param: the thread must still pick that up
    self.sd.params.personality = Personality.aggressive
    self._tick()
    self.assertEqual(self.sd.personality, Personality.aggressive)
    self._tick()
    self.assertEqual(self.sd.personality, Personality.aggressive)

  def test_init_seeds_the_last_seen_value(self):
    self.assertRegex(_read("openpilot", "selfdrive", "selfdrived", "selfdrived.py"),
                     r"self\.personality = self\._personality_param = get_sanitize_int_param\(")


if __name__ == "__main__":
  unittest.main()
