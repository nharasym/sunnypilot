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
from openpilot.sunnypilot.selfdrive.controls.lib import accel_boost as sp_accel_boost
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import ACCEL_BOOST_MAX, AccelBoostSP, get_boost_max, plan_ahead
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import planned_stop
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
    if key == "ChestnutActive":  # read by the thread since comma #39527 (r75); not written in this store
      return None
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


T_PLAN = [float(x) for x in ModelConstants.T_IDXS]  # the plan's times, position.t (the plan gate integrates velocity.x over them)


def _plan(v_ego, stop_at=None, v_floor=0.0):
  """The model's 10 s plan: hold v_ego, or brake evenly to v_floor at stop_at metres (0 = a planned stop)."""
  t = T_PLAN
  if stop_at is None:
    return [v_ego * k for k in t], [v_ego] * len(t)
  a = (v_ego ** 2 - v_floor ** 2) / (2.0 * stop_at)
  t_end = (v_ego - v_floor) / a
  v = [max(v_ego - a * k, v_floor) for k in t]
  x = [v_ego * min(k, t_end) - 0.5 * a * min(k, t_end) ** 2 + v_floor * max(k - t_end, 0.0) for k in t]
  return x, v


def _easing(v_ego, behind):
  """A plan that eases evenly over all 10 s, so its average speed runs `behind` m/s below v_ego (comma's plan_ahead is
  -behind) and it ends well above a stop: only the plan gate can see it."""
  a = behind / (0.5 * T_PLAN[-1])
  return [v_ego * k - 0.5 * a * k * k for k in T_PLAN], [v_ego - a * k for k in T_PLAN]


def _sm(personality=Personality.standard, enabled=True, brake_prob=0.05, gas_prob=0.3, v_ego=30.0, should_stop=False, lat_accel=0.0,
        stop_at=None, v_floor=0.0, plan=None, t=None):
  """plan: (x, v) instead of _plan's; t: the plan's times instead of T_PLAN."""
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  x, v = plan if plan is not None else _plan(v_ego if math.isfinite(v_ego) else 30.0, stop_at, v_floor)
  model = SimpleNamespace(meta=meta, action=action, position=SimpleNamespace(x=x, t=T_PLAN if t is None else t),
                          velocity=SimpleNamespace(x=v))
  return {'modelV2': model, 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality)}


def _no_plan_gate():
  """HL-FIX(boost-plan-gate) off (no plan_ahead is below -inf): what a test that pins another gate on its own needs,
  since the plan gate now also closes for most of the plans those tests use."""
  return patch.object(sp_accel_boost, "PLAN_SLOW_GATE", -math.inf)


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
    # (speed, stop distance) pairs the model's 10 s plan can reach: 67 mph up to 99 m, 22 mph up to 45 m.
    # HL-FIX(boost-plan-gate) closes for every one of these plans too, so the stop gate is pinned with it off as well.
    for p in PERSONALITIES:
      for v_ego, stop_at in ((30.0, 5.0), (30.0, 30.0), (30.0, 99.0), (10.0, 5.0), (10.0, 30.0), (10.0, 45.0)):
        self.assertEqual(_settled(_sm(p, v_ego=v_ego, stop_at=stop_at)), 0.0, (p, v_ego, stop_at))
        with _no_plan_gate():
          self.assertEqual(_settled(_sm(p, v_ego=v_ego, stop_at=stop_at)), 0.0, (p, v_ego, stop_at))

  def test_a_slow_stop_is_the_stop_gates_alone(self):
    # a stop planned 7 m ahead at 1.6 m/s: the plan's average speed stays within 1 m/s of the car's (0.7 against 1.6),
    # so the plan gate stays open and only the stop gate takes the boost away (0.6 of the cap at this speed otherwise)
    for p in PERSONALITIES:
      sm = _sm(p, v_ego=1.6, stop_at=7.0)
      self.assertIsNotNone(planned_stop(sm['modelV2'].position.x, sm['modelV2'].velocity.x))
      self.assertGreaterEqual(plan_ahead(sm['modelV2'].position, sm['modelV2'].velocity, 1.6), -1.0)
      self.assertEqual(_settled(sm), 0.0, p)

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
    # the stop gate reopens on the first clear frame (pinned with the plan gate off: this test's original meaning)
    with _no_plan_gate():
      boost = AccelBoostSP()
      for _ in range(100):
        boost.update(_sm(Personality.standard, stop_at=40.0), 0.0, 0.0)
      self.assertEqual(boost.boost, 0.0)
      self.assertAlmostEqual(boost.update(_sm(Personality.standard), 0.0, 0.0), 0.2 * DT_MDL)  # the light turned green
    # changed by HL-FIX(boost-plan-gate): this plan ran 26 m/s below the car (40 m in 10 s at 30 m/s), and the 0.3 s
    # filter takes 22 frames to follow it back above -1.0 m/s (26 * (6/7)^21 = 1.02, 26 * (6/7)^22 = 0.88), so the
    # boost now starts its 0.2 m/s3 build from zero 1.1 s after the plan clears
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(_sm(Personality.standard, stop_at=40.0), 0.0, 0.0)
    outs = [boost.update(_sm(Personality.standard), 0.0, 0.0) for _ in range(23)]
    np.testing.assert_allclose(outs, [0.0] * 21 + [0.2 * DT_MDL, 0.4 * DT_MDL], atol=1e-12)

  def test_slowing_or_far_stops_keep_the_boost_from_the_stop_gate(self):
    # the stop gate's own limits (100 m, below 1 m/s), pinned with the plan gate off: this test's original meaning
    with _no_plan_gate():
      for p in PERSONALITIES:
        cap = get_boost_max(p)
        self.assertAlmostEqual(_settled(_sm(p, stop_at=150.0)), cap, places=6)               # beyond 100 m: not yet
        self.assertAlmostEqual(_settled(_sm(p, stop_at=40.0, v_floor=1.5)), cap, places=6)  # slowing to 1.5 m/s, not stopping
    # changed by HL-FIX(boost-plan-gate): both plans run far below the car's 30 m/s (15 and 24.9 m/s behind on average),
    # so the plan gate now takes the boost away from them; that is the gate's purpose (r73 final review BG-1)
    for p in PERSONALITIES:
      self.assertEqual(_settled(_sm(p, stop_at=150.0)), 0.0, p)
      self.assertEqual(_settled(_sm(p, stop_at=40.0, v_floor=1.5)), 0.0, p)

  # HL-FIX(boost-plan-gate): (a)-(f) of the plan gate. SLOWING = the model eases from 13 to 6 m/s over 60 m and holds 6:
  # no stop anywhere in the plan, so only the plan gate can see it (plan_ahead -4.79 m/s)
  SLOWING = _plan(13.0, stop_at=60.0, v_floor=6.0)

  def _cruising(self, p, frames=200):
    boost = AccelBoostSP()
    for _ in range(frames):
      boost.update(_sm(p, v_ego=13.0), 0.0, 0.0)
    self.assertAlmostEqual(boost.boost, get_boost_max(p))
    return boost

  def _slowing(self, p, **kw):
    return _sm(p, v_ego=13.0, plan=self.SLOWING, **kw)

  def test_the_slowing_plan_has_no_stop(self):
    self.assertIsNone(planned_stop(*self.SLOWING))
    # measured along the path: the speeds integrated over the plan's times (the kink at 6.3 s falls between two samples)
    self.assertAlmostEqual(plan_ahead(SimpleNamespace(t=T_PLAN), SimpleNamespace(x=self.SLOWING[1]), 13.0), -4.786, places=3)

  def test_a_planned_slowdown_releases_the_boost_at_one_m_per_s3(self):
    # (a) the filter crosses -1.0 m/s on the second frame (0.68, then 1.27 m/s behind); from there the normal release
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      boost = self._cruising(p)
      outs = [boost.update(self._slowing(p), 0.0, 0.0) for _ in range(12)]
      np.testing.assert_allclose(outs, [cap] + [max(cap - 1.0 * DT_MDL * k, 0.0) for k in range(1, 12)], atol=1e-9)
      for _ in range(200):
        self.assertEqual(boost.update(self._slowing(p), 0.0, 0.0), 0.0)  # and stays off while the plan stays slow

  def test_a_plan_just_below_the_current_speed_keeps_the_full_boost(self):
    # (b) the threshold is -1.0 m/s: 0.5 or 0.99 m/s behind keeps the cap, 1.01 m/s behind takes it away
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      for behind in (0.5, 0.99):
        self.assertAlmostEqual(_settled(_sm(p, v_ego=13.0, plan=_easing(13.0, behind))), cap, places=9, msg=(p, behind))
      self.assertEqual(_settled(_sm(p, v_ego=13.0, plan=_easing(13.0, 1.01))), 0.0, p)

  def test_a_short_dip_in_the_plan_keeps_the_boost(self):
    # (c) comma's 0.3 s filter: a 1, 2 or 3 frame dip that would close an unfiltered gate leaves the boost untouched,
    # while the same 2 m/s dip held closes the gate on its 5th frame (2 * (1 - (6/7)^5) = 1.07)
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      for frames, behind in ((1, 5.0), (2, 3.0), (3, 2.0)):
        boost = self._cruising(p)
        dip = [boost.update(_sm(p, v_ego=13.0, plan=_easing(13.0, behind)), 0.0, 0.0) for _ in range(frames)]
        after = [boost.update(_sm(p, v_ego=13.0), 0.0, 0.0) for _ in range(40)]
        np.testing.assert_allclose(dip + after, cap, atol=1e-12, err_msg=f"{p} {frames} {behind}")
      boost = self._cruising(p)
      held = [boost.update(_sm(p, v_ego=13.0, plan=_easing(13.0, 2.0)), 0.0, 0.0) for _ in range(6)]
      np.testing.assert_allclose(held, [cap] * 4 + [cap - 1.0 * DT_MDL, max(cap - 2.0 * DT_MDL, 0.0)], atol=1e-9)

  def test_the_boost_builds_back_once_the_slowdown_clears(self):
    # (d) the filter follows the clear plan back above -1.0 m/s in 11 frames (4.79 * (6/7)^11 = 0.88), then the boost
    # builds from zero at the normal 0.2 m/s3 up to the cap
    for p in PERSONALITIES:
      cap = get_boost_max(p)
      boost = self._cruising(p)
      for _ in range(100):
        boost.update(self._slowing(p), 0.0, 0.0)
      self.assertEqual(boost.boost, 0.0)
      outs = [boost.update(_sm(p, v_ego=13.0), 0.0, 0.0) for _ in range(60)]
      np.testing.assert_allclose(outs, [0.0] * 10 + [min(0.2 * DT_MDL * k, cap) for k in range(1, 51)], atol=1e-9)

  def test_a_disengage_forgets_the_slowdown(self):
    # (e) the filter's history goes with the boost: after a disengage (or a planner reset, or a toggle change) a clear
    # road builds at once instead of waiting 0.5 s for an old slowdown to fade, and a slowdown gets nothing instead of a
    # frame of boost from an old clear road
    def disengage(boost, p):
      boost.update(_sm(p, v_ego=13.0, enabled=False), 0.0, 0.0)

    def reset(boost, p):
      boost.reset()  # the stock planner's, while long control is off

    def toggle(boost, p):
      boost.params = FakeParams(not boost.enabled)
      while not boost.update_params():
        pass

    for name, clear in (("disengage", disengage), ("reset", reset), ("toggle", toggle)):
      for p in PERSONALITIES:
        boost = self._cruising(p)
        for _ in range(100):
          boost.update(self._slowing(p), 0.0, 0.0)
        clear(boost, p)
        self.assertAlmostEqual(boost.update(_sm(p, v_ego=13.0), 0.0, 0.0), 0.2 * DT_MDL, msg=(name, p))
        boost = self._cruising(p)
        clear(boost, p)
        self.assertEqual(boost.update(self._slowing(p), 0.0, 0.0), 0.0, (name, p))

  def test_a_bad_plan_end_never_sticks(self):
    # (f) a non-finite plan speed or time, times that do not increase, or lengths that differ zero the boost for that
    # frame and never enter the filter: on a clear road the next good frame builds from zero and the cap comes back; in a
    # slowdown the gate stays shut (a NaN or inf held in the filter would open it for good; a 0 time would raise in plannerd)
    nan, inf = float("nan"), float("inf")
    flat_x, flat_v = _plan(13.0)

    def speed_at(i, value):
      return flat_v[:i] + [value] + flat_v[i + 1:]

    def time_at(i, value):
      return T_PLAN[:i] + [value] + T_PLAN[i + 1:]

    bad_plans = {"v end nan": (speed_at(-1, nan), T_PLAN), "v mid nan": (speed_at(16, nan), T_PLAN),
                 "v end inf": (speed_at(32, inf), T_PLAN), "v mid -inf": (speed_at(8, -inf), T_PLAN),
                 "t end nan": (flat_v, time_at(32, nan)), "t end inf": (flat_v, time_at(32, inf)),
                 "t end zero": (flat_v, time_at(32, 0.0)), "t end negative": (flat_v, time_at(32, -10.0)),
                 "t end tiny": (flat_v, time_at(32, 5e-324)), "t mid repeated": (flat_v, time_at(10, T_PLAN[9])),
                 "v one short": (flat_v[:-1], T_PLAN)}
    for name, (bad_v, bad_t) in bad_plans.items():
      bad = (flat_x, bad_v)
      for p in PERSONALITIES:
        cap = get_boost_max(p)
        boost = self._cruising(p)
        self.assertEqual(boost.update(_sm(p, v_ego=13.0, plan=bad, t=bad_t), 0.0, 0.0), 0.0, (name, p))
        self.assertEqual((boost.boost, boost.total_boost), (0.0, 0.0), (name, p))
        self.assertTrue(math.isfinite(boost.plan_ahead_filter.x), (name, p))
        outs = [boost.update(_sm(p, v_ego=13.0), 0.0, 0.0) for _ in range(60)]
        np.testing.assert_allclose(outs, [min(0.2 * DT_MDL * k, cap) for k in range(1, 61)], atol=1e-9, err_msg=f"{name} {p}")
        boost = AccelBoostSP()
        for _ in range(100):
          boost.update(self._slowing(p), 0.0, 0.0)
        boost.update(_sm(p, v_ego=13.0, plan=bad, t=bad_t), 0.0, 0.0)
        for _ in range(100):
          self.assertEqual(boost.update(self._slowing(p), 0.0, 0.0), 0.0, (name, p))

  def test_a_bend_ahead_is_no_slowdown(self):
    # HL-FIX(boost-plan-gate): the plan gate measures the plan's distance along the path. A bend held at a steady speed,
    # or a loop on-ramp the model accelerates through, keeps the boost; comma's straight-ahead x[-1] / t[-1] reads both as
    # slowdowns (below -1.0 m/s here), which on the owner's drives cut the boost through highway curves and merges
    def bend(v0, lat, accel=0.0):
      radius = v0 ** 2 / lat
      s = [v0 * k + 0.5 * accel * k * k for k in T_PLAN]
      return [radius * math.sin(d / radius) for d in s], [v0 + accel * k for k in T_PLAN]

    cases = {"highway 1.5 m/s2": bend(30.0, 1.5), "highway 2.0 m/s2": bend(30.0, 2.0), "ramp 2.5 m/s2": bend(25.0, 2.5),
             "town 1.5 m/s2": bend(11.0, 1.5), "loop on-ramp, speeding up": bend(11.0, 2.12, accel=0.5)}
    for name, (x, v) in cases.items():
      self.assertLess(x[-1] / T_PLAN[-1] - v[0], sp_accel_boost.PLAN_SLOW_GATE, name)  # what comma's formula would read
      self.assertGreaterEqual(plan_ahead(SimpleNamespace(t=T_PLAN), SimpleNamespace(x=v), v[0]), 0.0, name)
      for p in PERSONALITIES:
        # the car is not in the bend yet (no curvature now): only the plan can see it
        self.assertAlmostEqual(_settled(_sm(p, v_ego=v[0], plan=(x, v))), get_boost_max(p), places=9, msg=f"{name} {p}")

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
