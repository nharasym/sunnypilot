"""
HL-FEAT(curve-slowdown-toggle) + HL-FEAT(accel-boost-restore): drive the REAL LongitudinalPlannerSP.update(), so a missing
read, a missing swap, a swap before the read or a read that never repeats fails here (the r73 review found four such
mutants that passed every other planner test). The planner is built without __init__ (no car, no models, no real
Params): only what update() touches. Plain unittest, no pytest fixtures, so the on-device gate can run it.
"""
import os
import unittest
from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP

ROOT = os.path.abspath(os.path.join(os.path.dirname(lp.__file__), *[os.pardir] * 5))
PERIOD = int(PARAMS_UPDATE_PERIOD / DT_MDL)


class Store:
  """One fake for both readers: get_bool (the boost) and get (curve slowdown). Counts the reads per key."""
  def __init__(self, boost=True, curve=True):
    self.v = {"AccelBoostSP": boost, lp.CURVE_SLOWDOWN_PARAM: curve}
    self.reads = dict.fromkeys(self.v, 0)

  def get_bool(self, key):
    self.reads[key] += 1
    return self.v[key]

  def get(self, key, return_default=False):
    self.reads[key] += 1
    return self.v[key]


def _planner(store, op_long=True, vision=False):
  p = object.__new__(lp.LongitudinalPlannerSP)
  p.dt = DT_MDL
  p.openpilot_longitudinal = op_long
  p.scc = SimpleNamespace(vision=SimpleNamespace(enabled=vision))
  p.accel_boost_sp = AccelBoostSP()
  p.accel_boost_sp.params = store
  p.accel_boost = AccelBoost()        # what the stock planner creates
  p.curve_speed = CurveSpeed(DT_MDL)  # what the stock planner creates
  p.curve_slowdown, p._curve_params, p._curve_frame = True, store, 0
  p.calls = []
  p.events_sp = SimpleNamespace(clear=lambda: p.calls.append("clear"))
  p.e2e_alerts_helper = SimpleNamespace(update=lambda sm, events: None)
  p.weather_caution = SimpleNamespace(update=lambda sm: p.calls.append(("caution", sm)))  # HL-FEAT(weather-caution)
  return p


class TestUpdateWiring(unittest.TestCase):
  def test_first_frame_reads_both_settings_and_swaps(self):
    store = Store(boost=True, curve=False)
    p = _planner(store)
    p.update(None)
    self.assertEqual(store.reads, {"AccelBoostSP": 1, lp.CURVE_SLOWDOWN_PARAM: 1})
    self.assertIs(p.accel_boost, p.accel_boost_sp)
    self.assertIs(type(p.curve_speed), lp.CurveSlowdownOff)  # same frame: a swap before the read would lag one period

  def test_defaults_on_keep_the_stock_curve_object(self):
    p = _planner(Store(boost=True, curve=True))
    first = p.curve_speed
    p.update(None)
    self.assertIs(p.curve_speed, first)

  def test_a_change_while_driving_applies_at_the_next_period(self):
    store = Store(boost=True, curve=True)
    p = _planner(store)
    p.update(None)
    curve, boost = p.curve_speed, p.accel_boost
    store.v.update({"AccelBoostSP": False, lp.CURVE_SLOWDOWN_PARAM: False})  # the owner flips both right after a read
    for _ in range(PERIOD - 1):
      p.update(None)
      self.assertIs(p.curve_speed, curve)
      self.assertIs(p.accel_boost, boost)
    self.assertEqual(store.reads, {"AccelBoostSP": 1, lp.CURVE_SLOWDOWN_PARAM: 1})
    p.update(None)
    self.assertEqual(store.reads, {"AccelBoostSP": 2, lp.CURVE_SLOWDOWN_PARAM: 2})
    self.assertIs(type(p.curve_speed), lp.CurveSlowdownOff)
    self.assertIs(type(p.accel_boost), AccelBoost)

  def test_boost_stays_stock_without_op_long(self):
    p = _planner(Store(boost=True, curve=True), op_long=False)
    p.update(None)
    self.assertIs(type(p.accel_boost), AccelBoost)

  def test_the_caution_level_is_decided_every_frame_after_the_events_are_cleared(self):
    # HL-FEAT(weather-caution): the planner reads the gap from it later in the same frame, and its announcement goes into
    # this frame's events: decided before the clear, the announcement would be wiped
    p = _planner(Store())
    for _ in range(3):
      p.update("sm")
    self.assertEqual(p.calls, ["clear", ("caution", "sm")] * 3)

  def test_param_names_are_the_declared_keys(self):
    self.assertEqual(lp.CURVE_SLOWDOWN_PARAM, "CurveSlowdown")
    with open(os.path.join(ROOT, "openpilot", "common", "params_keys.h")) as f:
      keys = f.read()
    for name in (lp.CURVE_SLOWDOWN_PARAM, "AccelBoostSP"):
      self.assertEqual(keys.count(f'{{"{name}",'), 1, name)


if __name__ == "__main__":
  unittest.main()
