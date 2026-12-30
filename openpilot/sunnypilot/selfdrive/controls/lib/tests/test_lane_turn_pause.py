"""
HL-FEAT(lane-turn-pause): LaneTurnPauseWhileStopped (sunnylink Steering page, default off) pauses Lane Turn Desire's turn hint
while the car is stopped: latched below LANE_TURN_PAUSE_STOPPED_SPEED (0.3 m/s), released only above
LANE_TURN_PAUSE_RESUME_SPEED (1.0 m/s). While paused the direction is none, so the model gets no turn desire and the
"Turning Left/Right" notice is hidden. Off (or unset) is today's behaviour exactly.

Plain unittest with setUp only (the on-device gate runs every module in one process and calls only setUp). FakeParams only:
the DesireHelper and its LaneTurnController are built inside `with patch.object(...)` in one helper, so no patch outlives the
construction (test_params_patch_is_undone pins that); the instances keep their FakeParams. No real Params, no messaging.
"""
import ast
import json
import os
import re
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.cereal import custom, log
from openpilot.common.params import Params as REAL_PARAMS
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.sunnypilot.selfdrive.controls.lib import auto_lane_change, lane_turn_desire
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import (LANE_TURN_PAUSE_PARAM, LANE_TURN_PAUSE_RESUME_SPEED,
                                                                          LANE_TURN_PAUSE_STOPPED_SPEED)

TurnDirection = custom.ModelDataV2SP.TurnDirection
Desire = log.Desire
MPH = 2.23694
OP = os.path.abspath(os.path.join(os.path.dirname(lane_turn_desire.__file__), *[os.pardir] * 4))  # the openpilot package dir
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
STEERING_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "steering.yaml")
SUNNYLINKD = os.path.join(OP, "sunnypilot", "sunnylink", "athena", "params_guard.py")
CONTROLLER = lane_turn_desire.__file__
MARKER = "HL-FEAT(lane-turn-pause)"
DEFAULTS = {"LaneTurnValue": 19.0, "AutoLaneChangeTimer": 0}


class FakeParams:
  """dict-backed; get(return_default=True) falls back to the declared defaults the two controllers read; records every write"""

  def __init__(self, values=None):
    self.values = dict(values or {})
    self.writes = []

  def get(self, key, return_default=False):
    if key in self.values:
      return self.values[key]
    return DEFAULTS.get(key) if return_default else None

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put(self, key, value, **kw):
    self.writes.append((key, value))

  def put_bool(self, key, value, **kw):
    self.writes.append((key, value))

  def put_nonblocking(self, key, value):
    self.writes.append((key, value))

  def put_bool_nonblocking(self, key, value):
    self.writes.append((key, value))

  def remove(self, key):
    self.writes.append((key, None))


def build(pause=None, lane_turn_desire_on=True):
  """a DesireHelper (and its LaneTurnController) on one FakeParams; pause None = the switch never written (unset)"""
  values = {"LaneTurnDesire": lane_turn_desire_on}
  if pause is not None:
    values[LANE_TURN_PAUSE_PARAM] = pause
  fake = FakeParams(values)
  with patch.object(lane_turn_desire, "Params", lambda: fake), patch.object(auto_lane_change, "Params", lambda: fake):
    dh = DesireHelper()
  return dh, fake


def step(ctl, v_ego, left=True, right=False):
  """one model frame of the controller as the DesireHelper drives it: params cadence, then the turn rule"""
  ctl.update_params()
  ctl.update_lane_turn(False, False, left, right, v_ego)
  return ctl.get_turn_direction()


def carstate(v_ego, left=True, right=False):
  return NS(vEgo=v_ego, leftBlinker=left, rightBlinker=right, leftBlindspot=False, rightBlindspot=False, steeringPressed=False,
            steeringTorque=0.0, brakePressed=False)


def dh_step(dh, v_ego, left=True):
  dh.update(carstate(v_ego, left=left), True, 0.0)
  return dh.desire


def read(path):
  with open(path) as f:
    return f.read()


def entry():
  panels = json.loads(read(SETTINGS_JSON))["panels"]
  holders = [(p, s, i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == LANE_TURN_PAUSE_PARAM]
  return panels, holders


class TestPauseController(unittest.TestCase):
  def test_unset_switch_turns_at_standstill_as_today(self):
    dh, _ = build(pause=None)
    self.assertEqual(TurnDirection.turnLeft, step(dh.lane_turn_controller, 0.0))

  def test_off_turns_at_standstill(self):
    dh, _ = build(pause=False)
    self.assertEqual(TurnDirection.turnLeft, step(dh.lane_turn_controller, 0.0))
    self.assertEqual(TurnDirection.turnRight, step(dh.lane_turn_controller, 0.0, left=False, right=True))

  def test_on_no_left_turn_at_standstill(self):
    dh, _ = build(pause=True)
    self.assertEqual(TurnDirection.none, step(dh.lane_turn_controller, 0.0))

  def test_on_no_right_turn_at_standstill(self):
    dh, _ = build(pause=True)
    self.assertEqual(TurnDirection.none, step(dh.lane_turn_controller, 0.0, left=False, right=True))

  def test_blinker_switched_on_while_stopped_is_paused(self):
    # route 000001a9: stopped at a red, then the left signal
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    for _ in range(20):
      self.assertEqual(TurnDirection.none, step(ctl, 0.0, left=False))
    for _ in range(200):
      self.assertEqual(TurnDirection.none, step(ctl, 0.0))

  def test_keeps_the_turn_while_slowing_until_stopped(self):
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    for v in (5.0, 3.0, 1.0, 0.5, 0.31, LANE_TURN_PAUSE_STOPPED_SPEED):
      self.assertEqual(TurnDirection.turnLeft, step(ctl, v))
    self.assertEqual(TurnDirection.none, step(ctl, 0.29))

  def test_stop_without_a_blinker_still_pauses(self):
    # HL-FEAT(lane-turn-pause): the stop arms the pause whatever the blinker, so a signal put on while creeping stays paused
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    self.assertEqual(TurnDirection.none, step(ctl, 0.0, left=False))
    self.assertEqual(TurnDirection.none, step(ctl, 0.5, left=False))
    self.assertEqual(TurnDirection.none, step(ctl, 0.5))

  def test_stays_paused_while_creeping(self):
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    self.assertEqual(TurnDirection.none, step(ctl, 0.0))
    for v in (0.5, 0.99, 1.0):
      self.assertEqual(TurnDirection.none, step(ctl, v))

  def test_returns_above_the_resume_speed(self):
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    self.assertEqual(TurnDirection.none, step(ctl, 0.0))
    self.assertEqual(TurnDirection.none, step(ctl, 1.0))
    self.assertEqual(TurnDirection.turnLeft, step(ctl, 1.01))
    self.assertEqual(TurnDirection.turnLeft, step(ctl, 0.5))  # the latch stays released until the next stop

  def test_repauses_at_the_next_stop(self):
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    step(ctl, 0.0)
    self.assertEqual(TurnDirection.turnLeft, step(ctl, 1.5))
    self.assertEqual(TurnDirection.none, step(ctl, 0.2))
    self.assertEqual(TurnDirection.none, step(ctl, 0.8))

  def test_crawl_with_no_stop_keeps_the_turn(self):
    dh, _ = build(pause=True)
    ctl = dh.lane_turn_controller
    for v in (2.0, 1.0, 0.6, 0.31, 0.6, 1.0, 2.0):
      self.assertEqual(TurnDirection.turnLeft, step(ctl, v))

  def test_switch_off_while_paused_restores_the_turn_at_the_next_read(self):
    dh, fake = build(pause=True)
    ctl = dh.lane_turn_controller
    self.assertEqual(TurnDirection.none, step(ctl, 0.0))  # call 0 reads the switch
    fake.values[LANE_TURN_PAUSE_PARAM] = False
    for _ in range(49):
      self.assertEqual(TurnDirection.none, step(ctl, 0.0))
    self.assertEqual(TurnDirection.turnLeft, step(ctl, 0.0))  # call 50 reads it again

  def test_switch_read_within_50_frames(self):
    dh, fake = build(pause=False)
    ctl = dh.lane_turn_controller
    self.assertEqual(TurnDirection.turnLeft, step(ctl, 0.0))
    fake.values[LANE_TURN_PAUSE_PARAM] = True
    for _ in range(49):
      self.assertEqual(TurnDirection.turnLeft, step(ctl, 0.0))
    self.assertEqual(TurnDirection.none, step(ctl, 0.0))

  def test_lane_turn_desire_off_wins(self):
    dh, _ = build(pause=True, lane_turn_desire_on=False)
    ctl = dh.lane_turn_controller
    for v in (3.0, 1.5, 0.0, 1.5):
      self.assertEqual(TurnDirection.none, step(ctl, v))


class TestPauseDesireHelper(unittest.TestCase):
  def test_no_desire_or_pulse_while_paused(self):
    dh, _ = build(pause=True)
    for _ in range(10):
      self.assertEqual(Desire.turnLeft, dh_step(dh, 3.0))
    desires = [dh_step(dh, 0.0) for _ in range(300)]
    self.assertEqual({Desire.none}, set(desires))
    self.assertEqual(0, dh.turn_frames)

  def test_fresh_pulse_on_the_first_frame_above_resume(self):
    dh, _ = build(pause=True)
    for _ in range(30):
      dh_step(dh, 0.0)
    self.assertEqual(Desire.none, dh_step(dh, LANE_TURN_PAUSE_RESUME_SPEED))
    self.assertEqual(Desire.turnLeft, dh_step(dh, LANE_TURN_PAUSE_RESUME_SPEED + 0.01))  # none -> turnLeft: a rising edge
    self.assertEqual(1, dh.turn_frames)

  def test_off_re_pulses_at_standstill(self):
    dh, _ = build(pause=False)
    desires = [dh_step(dh, 0.0) for _ in range(200)]
    self.assertEqual(Desire.turnLeft, desires[0])
    nones = [i for i, d in enumerate(desires) if d == Desire.none]
    self.assertEqual([dh.turn_repulse - 1, 2 * dh.turn_repulse - 1], nones)  # today's one-frame re-pulse every turn_repulse frames

  def test_paused_direction_is_none_for_the_alert(self):
    # selfdrived shows "Turning Left/Right" from the laneTurnDirection the runner publishes from DH.lane_turn_direction
    dh, _ = build(pause=True)
    dh_step(dh, 3.0)
    self.assertEqual(TurnDirection.turnLeft, dh.lane_turn_direction)
    dh_step(dh, 0.0)
    self.assertEqual(TurnDirection.none, dh.lane_turn_direction)
    dh_step(dh, 1.5)
    self.assertEqual(TurnDirection.turnLeft, dh.lane_turn_direction)

  def test_no_params_writes(self):
    dh, fake = build(pause=True)
    for v in [3.0] * 60 + [0.0] * 120 + [1.5] * 60:
      dh_step(dh, v)
    fake.values[LANE_TURN_PAUSE_PARAM] = False
    for _ in range(60):
      dh_step(dh, 0.0)
    self.assertEqual([], fake.writes)

  def test_params_patch_is_undone(self):
    build(pause=True)
    self.assertIs(REAL_PARAMS, lane_turn_desire.Params)
    self.assertIs(REAL_PARAMS, auto_lane_change.Params)


class TestPauseWiring(unittest.TestCase):
  def test_param_declared_once_default_off(self):
    keys = read(PARAMS_KEYS)
    self.assertEqual(1, len(re.findall(rf'\{{"{LANE_TURN_PAUSE_PARAM}",', keys)))
    self.assertIn(f'{{"{LANE_TURN_PAUSE_PARAM}", {{PERSISTENT | BACKUP, BOOL, "0"}}}},', keys)

  def test_not_blocked_in_sunnylinkd(self):
    tree = ast.parse(read(SUNNYLINKD))
    blocked = [n.value for n in ast.walk(tree) if isinstance(n, ast.Assign) and any(getattr(t, "id", None) == "BLOCKED_PARAMS" for t in n.targets)]
    self.assertEqual(1, len(blocked))
    names = {e.value for e in blocked[0].elts}
    self.assertIn("ParamsVersion", names)  # the set was found and read
    self.assertNotIn(LANE_TURN_PAUSE_PARAM, names)

  def test_sunnylink_entry(self):
    _, holders = entry()
    self.assertEqual(1, len(holders))
    self.assertEqual(1, len(re.findall(rf'"key": "{LANE_TURN_PAUSE_PARAM}"', read(SETTINGS_JSON))))
    panel, section, item = holders[0]
    self.assertEqual(("steering", "lane_turn_pause"), (panel["id"], section["id"]))
    self.assertIs(True, panel.get("remote_configurable"))
    self.assertEqual("toggle", item["widget"])
    shown_with_lane_turn_desire = [{"type": "param", "key": "LaneTurnDesire", "equals": True}]
    self.assertEqual(shown_with_lane_turn_desire, item["visibility"])
    self.assertEqual(shown_with_lane_turn_desire, section["visibility"])
    self.assertNotIn("enablement", item)
    self.assertNotIn("enablement", section)
    self.assertFalse(item.get("needs_onroad_cycle", False))  # read every ~2.5 s

  def test_sunnylink_text_matches_the_speeds(self):
    _, holders = entry()
    _, section, item = holders[0]
    self.assertEqual("Lane Turn Desire", section["title"])
    self.assertEqual("Lane Turn Desire: Pause While Stopped", item["title"])
    self.assertEqual(0.7, round(LANE_TURN_PAUSE_STOPPED_SPEED * MPH, 1))
    self.assertEqual(2, round(LANE_TURN_PAUSE_RESUME_SPEED * MPH))
    self.assertIn("below about 0.7 mph", item["description"])
    self.assertIn("about 2 mph", item["description"])
    self.assertIn("mid-intersection", item["description"])
    self.assertIn('"Turning Left/Right" notice is hidden', item["description"])
    self.assertTrue(item["description"].endswith("Default off."))

  def test_yaml_entry_is_marked(self):
    self.assertRegex(read(STEERING_YAML), r"HL-FEAT\(lane-turn-pause\)[^\n]*\n(?:#[^\n]*\n)*- id: lane_turn_pause\n")

  def test_controller_is_marked(self):
    src = read(CONTROLLER)
    self.assertEqual(4, src.count(MARKER))
    self.assertRegex(src, r"HL-FEAT\(lane-turn-pause\)[^\n]*\n(?:#[^\n]*\n)*LANE_TURN_PAUSE_PARAM = ")

  def test_models_page_still_not_remote(self):
    # why the switch lives on the Steering page: Lane Turn Desire's own page cannot be changed from sunnylink
    panels, _ = entry()
    models = [p for p in panels if p["id"] == "models"]
    self.assertEqual(1, len(models))
    self.assertIs(False, models[0].get("remote_configurable"))


if __name__ == "__main__":
  unittest.main()
