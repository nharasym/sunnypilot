"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(blendful-low-speed) 2026-12-09: Blendful lets go below MIN_SPEED (5 m/s, 11.2 mph). With BlendfulLowSpeed on (sunnylink
# Steering page, default on, the owner's decision) it keeps centring down to LOW_SPEED_FLOOR (3 m/s, 6.7 mph): the runner hands the
# switch to Blendful.set_low_speed in its 60-frame params read, and update() compares v_ego with the instance's min_speed. These tests pin
# the floor both ways, that the resets inside update (disabled path, finite guard) keep the runner's choice, that a fresh instance keeps
# the upstream floor, the runner wiring (read as text: the runner module is never imported), the param and the sunnylink entry.
# Synthetic frames only: no Params, no messaging, no raylib; runs under the on-device gate shim (unittest.TestCase with setUp).
import ast
import itertools
import json
import os
import re
import unittest

import numpy as np

import openpilot.sunnypilot.modeld_v2.blendful as blendful_module
from openpilot.sunnypilot.modeld_v2.blendful import LOW_SPEED_FLOOR, MIN_SPEED, Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
MPH = 2.23694
KEY = "BlendfulLowSpeed"
ROOT = os.path.abspath(os.path.join(os.path.dirname(blendful_module.__file__), *[".."] * 3))
BLENDFUL = blendful_module.__file__
RUNNER = os.path.join(ROOT, "openpilot", "sunnypilot", "modeld_v2", "modeld.py")
PARAMS_KEYS = os.path.join(ROOT, "openpilot", "common", "params_keys.h")
SETTINGS_JSON = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui.json")
STEERING_YAML = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui_src", "pages", "steering.yaml")
RUNNER_LINE = 'blendful.set_low_speed(params.get("BlendfulLowSpeed", return_default=True))'
BETWEEN = 4.0  # m/s (8.9 mph): above the low floor, below the stock one
SETTLE = 120  # frames (6 s): the 1.5 s trust ramp and the 0.5 s smoothing have settled


def _read(path):
  with open(path) as f:
    return f.read()


def frame(center=0.4, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.6):
  """A straight road in the parser's shapes (float32): lane lines at `center` +- the half width (+y = right), so the car sits `center`
  metres from the lane centre; the plan straight ahead at y = 0."""
  lines = np.zeros((1, 4, 33, 2), dtype=np.float32)
  lane_stds = np.ones((1, 4, 33, 2), dtype=np.float32)
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8), dtype=np.float32)
  lane_probs[0, 3], lane_probs[0, 5] = probs
  plan = np.zeros((1, 33, 15), dtype=np.float32)
  plan[0, :, 0] = X
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': plan}


def drive(b, v, n=SETTLE, center=0.4, active=True, enabled=True):
  mo = frame(center=center)
  return [b.update(mo, v, active, 0.0, enabled=enabled) for _ in range(n)]


class TestBlendfulLowSpeedFloor(unittest.TestCase):
  def setUp(self):
    self.b = Blendful()

  def test_floors(self):
    self.assertEqual(MIN_SPEED, 5.0)
    self.assertEqual(LOW_SPEED_FLOOR, 3.0)
    self.assertEqual(Blendful.min_speed, MIN_SPEED)  # an instance nobody tells keeps the upstream floor
    self.assertEqual(self.b.min_speed, MIN_SPEED)

  def test_set_low_speed_switches_the_instance_only(self):
    self.b.set_low_speed(True)
    self.assertEqual(self.b.min_speed, LOW_SPEED_FLOOR)
    self.assertEqual(Blendful.min_speed, MIN_SPEED)
    self.assertEqual(Blendful().min_speed, MIN_SPEED)
    self.b.set_low_speed(False)
    self.assertEqual(self.b.min_speed, MIN_SPEED)

  def test_off_lets_go_below_11_mph_as_upstream(self):
    self.b.set_low_speed(False)
    self.assertEqual(drive(self.b, BETWEEN), [0.0] * SETTLE)
    self.assertEqual(self.b.trust, 0.0)
    self.assertNotEqual(drive(self.b, MIN_SPEED)[-1], 0.0)  # at the stock floor it steers

  def test_on_centres_between_the_floors(self):
    ref = drive(Blendful(), 20.0)[-1]  # the direction it pulls above both floors
    self.assertNotEqual(ref, 0.0)
    self.b.set_low_speed(True)
    out = drive(self.b, BETWEEN)
    self.assertNotEqual(out[-1], 0.0)
    self.assertEqual(np.sign(out[-1]), np.sign(ref))
    self.assertGreater(self.b.trust, 0.5)

  def test_on_still_lets_go_below_7_mph(self):
    self.b.set_low_speed(True)
    self.assertEqual(drive(self.b, 2.9), [0.0] * SETTLE)
    self.assertEqual(self.b.trust, 0.0)

  def test_on_lets_go_gently_when_crawling_below_the_floor(self):
    self.b.set_low_speed(True)
    held = drive(self.b, BETWEEN)[-1]
    out = drive(self.b, 2.5, n=200)
    self.assertNotEqual(out[0], 0.0)  # released at the fading rate, not dropped in one frame
    self.assertLess(abs(out[0]), abs(held))
    self.assertTrue(all(abs(b) <= abs(a) for a, b in itertools.pairwise(out)))
    self.assertLess(abs(out[-1]), 1e-6)  # the 0.5 s smoothing decays toward zero (10 s here)
    self.assertEqual(self.b.trust, 0.0)

  def test_disabled_reset_keeps_the_floor(self):
    self.b.set_low_speed(True)
    drive(self.b, BETWEEN)
    self.assertNotEqual(self.b.curvature, 0.0)
    self.assertEqual(self.b.update(frame(), BETWEEN, True, 0.0, enabled=False), 0.0)  # state present: self.__init__() runs
    self.assertEqual(self.b.curvature, 0.0)
    self.assertEqual(self.b.min_speed, LOW_SPEED_FLOOR)
    self.assertNotEqual(drive(self.b, BETWEEN)[-1], 0.0)

  def test_finite_guard_reset_keeps_the_floor(self):
    self.b.set_low_speed(True)
    drive(self.b, BETWEEN)
    self.assertEqual(self.b.update(frame(), float('nan'), True, 0.0, enabled=True), 0.0)
    self.assertEqual(self.b.min_speed, LOW_SPEED_FLOOR)
    self.assertNotEqual(drive(self.b, BETWEEN)[-1], 0.0)

  def test_the_floor_is_read_in_one_place(self):
    tree = ast.parse(_read(BLENDFUL))
    names = [n for n in ast.walk(tree) if isinstance(n, ast.Name) and n.id == "MIN_SPEED"]
    self.assertEqual(len(names), 3)  # the constant, the class default, set_low_speed's off value (code only, comments not counted)
    attrs = [type(n.ctx).__name__ for n in ast.walk(tree) if isinstance(n, ast.Attribute) and n.attr == "min_speed"]
    self.assertEqual(sorted(attrs), ["Load", "Store"])  # set_low_speed writes it, update reads it
    update = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "update")
    self.assertIn("fading = not active or v_ego < self.min_speed", ast.unparse(update))
    init = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "__init__")
    self.assertNotIn("min_speed", ast.unparse(init))  # the resets (self.__init__()) must not touch it


class TestBlendfulLowSpeedWiring(unittest.TestCase):
  def test_runner_hands_the_switch_over_in_its_params_read(self):
    src = _read(RUNNER)
    self.assertEqual(src.count(RUNNER_LINE), 1)
    self.assertEqual(src.count("set_low_speed"), 1)
    self.assertNotIn("min_speed", src)
    tree = ast.parse(src)
    blocks = [n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == "sm.frame % 60 == 0"]
    self.assertEqual(len(blocks), 1)
    body = [ast.unparse(s) for s in blocks[0].body]
    want = ast.unparse(ast.parse(RUNNER_LINE).body[0])
    self.assertIn(want, body)
    self.assertEqual(body[body.index(want) - 1], "blendful_enabled = params.get_bool('Blendful')")

  def test_param_declared_once_default_on(self):
    keys = _read(PARAMS_KEYS)
    self.assertEqual(len(re.findall(rf'\{{"{KEY}",', keys)), 1)
    self.assertRegex(keys, rf'\{{"{KEY}", \{{PERSISTENT \| BACKUP, BOOL, "1"\}}\}}')

  def test_sunnylink_entry(self):
    panels = json.loads(_read(SETTINGS_JSON))["panels"]
    holders = [(p, s, i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == KEY]
    self.assertEqual(len(holders), 1)
    self.assertEqual(len(re.findall(rf'"key": "{KEY}"', _read(SETTINGS_JSON))), 1)  # on no other page or brand list either
    panel, section, item = holders[0]
    self.assertEqual((panel["id"], section["id"]), ("steering", "blendful_low_speed"))
    self.assertIs(panel.get("remote_configurable"), True)  # the Models page, Blendful's own, is not
    self.assertEqual(item["widget"], "toggle")
    # no custom-model capability rule: ModelRunnerTypeCache is cleared at every onroad edge and could grey it out while parked
    self.assertEqual(item["enablement"], [{"type": "param", "key": "Blendful", "equals": True}])
    self.assertNotIn("visibility", item)
    self.assertFalse(item.get("needs_onroad_cycle", False))  # the runner reads it every 3 s

  def test_sunnylink_text_matches_the_floors(self):
    item = next(i for p in json.loads(_read(SETTINGS_JSON))["panels"] for s in p.get("sections", []) for i in s.get("items", [])
                if i.get("key") == KEY)
    self.assertEqual(round(MIN_SPEED * MPH), 11)
    self.assertEqual(round(LOW_SPEED_FLOOR * MPH), 7)
    self.assertIn("11 mph", item["title"])
    self.assertIn("about 7 mph", item["description"])
    self.assertIn("11 mph", item["description"])
    self.assertIn("Default on.", item["description"])

  def test_yaml_entry_is_marked(self):
    self.assertRegex(_read(STEERING_YAML), r"HL-FEAT\(blendful-low-speed\)[^\n]*\n(?:#[^\n]*\n)*- id: blendful_low_speed\n")


if __name__ == "__main__":
  unittest.main()
