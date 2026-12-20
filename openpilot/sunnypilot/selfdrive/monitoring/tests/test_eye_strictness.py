"""
HL-FEAT(dm-eye): the DmEyeLessStrict switch raises the one number the eyes-closed check compares the model's score with, and
nothing else. Checked on the rule (monitor_settings), on the policy's own check (DriverMonitoring._get_distracted_types), and where
the switch lives: dmonitoringd.py, params_keys.h, the toggles.yaml source and the compiled settings_ui.json. Fakes only: nothing
reads or writes real params.
"""
import ast
import json
import os
import re
import unittest
from unittest.mock import patch

import openpilot
from openpilot.selfdrive.monitoring import policy
from openpilot.selfdrive.monitoring.policy import DRIVER_MONITOR_SETTINGS, DriverMonitoring
from openpilot.sunnypilot.selfdrive.monitoring import eye_strictness
from openpilot.sunnypilot.selfdrive.monitoring.eye_strictness import BLINK_THRESHOLD_LESS_STRICT, PARAM, monitor_settings

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
DMONITORINGD = os.path.join(OPENPILOT, "selfdrive", "monitoring", "dmonitoringd.py")
CAR_INTERFACES = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "car", "interfaces.py")
TOGGLES_YAML = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "toggles.yaml")
SETTINGS_JSON = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui.json")

MARKER = "HL-FEAT(dm-eye)"
TITLE = "Less Strict Eyes-Closed Check"
STOCK_BLINK_THRESHOLD = 0.865


class FakeParams:
  """Only what the code under test calls. A key that was never given reads as unset, like the real one."""

  def __init__(self, **values):
    self.values = dict(values)
    self.asked = []

  def get_bool(self, key):
    self.asked.append(key)
    return bool(self.values.get(key, False))

  def get(self, key):
    self.asked.append(key)
    return self.values.get(key)


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _monitor(settings) -> DriverMonitoring:
  with patch.object(policy, "Params", FakeParams):
    return DriverMonitoring(settings=settings)


def _eyes(settings, left: float, right: float, sleep: float = 0., phone: float = 0.) -> dict:
  dm = _monitor(settings)
  dm.blink.left, dm.blink.right, dm.sleep_prob, dm.phone_prob = left, right, sleep, phone
  dm._get_distracted_types()
  return dict(dm.distracted_types)


def _yaml_section_items(text: str, section_id: str) -> list[str]:
  keys, inside = [], False
  for line in text.splitlines():
    m = re.match(r"^- id: (\w+)\s*$", line)
    if m:
      inside = m.group(1) == section_id
      continue
    k = re.match(r"^  - key: (\w+)\s*$", line)
    if inside and k:
      keys.append(k.group(1))
  return keys


def _yaml_item_block(text: str, key: str) -> str:
  lines = text.splitlines()
  for i, line in enumerate(lines):
    m = re.match(r"^(\s*)- key: (\w+)\s*$", line)
    if m and m.group(2) == key:
      indent, block = len(m.group(1)), [line]
      for nxt in lines[i + 1:]:
        stripped = nxt.lstrip()
        if stripped and (len(nxt) - len(stripped)) <= indent and not stripped.startswith("#"):
          break
        block.append(nxt)
      return "\n".join(block)
  raise AssertionError(f"{key} not in toggles.yaml")


def _json_holders(obj, path=()):
  if isinstance(obj, dict):
    if obj.get("key") == PARAM:
      yield path, obj
    for k, v in obj.items():
      yield from _json_holders(v, path + (k,))
  elif isinstance(obj, list):
    for i, v in enumerate(obj):
      yield from _json_holders(v, path + (i,))


class TestEyeRule(unittest.TestCase):
  def test_the_stock_number_is_the_one_the_rule_was_sized_against(self):
    # an upstream change of the stock number means the less strict one has to be looked at again
    self.assertEqual(STOCK_BLINK_THRESHOLD, DRIVER_MONITOR_SETTINGS()._BLINK_THRESHOLD)
    self.assertEqual(0.90, BLINK_THRESHOLD_LESS_STRICT)
    self.assertLess(STOCK_BLINK_THRESHOLD, BLINK_THRESHOLD_LESS_STRICT)
    self.assertLess(BLINK_THRESHOLD_LESS_STRICT, 1.)

  def test_switch_off_or_unset_is_the_stock_settings(self):
    stock = vars(DRIVER_MONITOR_SETTINGS())
    for params in (FakeParams(), FakeParams(**{PARAM: False})):
      settings = monitor_settings(params)
      self.assertIs(DRIVER_MONITOR_SETTINGS, type(settings))
      self.assertEqual(stock, vars(settings))
      self.assertEqual([PARAM], params.asked)  # the one key, read once

  def test_switch_on_changes_that_one_number(self):
    stock, relaxed = vars(DRIVER_MONITOR_SETTINGS()), vars(monitor_settings(FakeParams(**{PARAM: True})))
    self.assertEqual(set(stock), set(relaxed))
    self.assertEqual(["_BLINK_THRESHOLD"], [name for name in stock if stock[name] != relaxed[name]])
    self.assertEqual(BLINK_THRESHOLD_LESS_STRICT, relaxed["_BLINK_THRESHOLD"])

  def test_the_switch_never_makes_the_check_stricter(self):
    with patch.object(eye_strictness, "BLINK_THRESHOLD_LESS_STRICT", 0.5):
      self.assertEqual(STOCK_BLINK_THRESHOLD, monitor_settings(FakeParams(**{PARAM: True}))._BLINK_THRESHOLD)

  def test_each_call_gives_its_own_settings(self):
    first = monitor_settings(FakeParams(**{PARAM: True}))
    self.assertEqual(STOCK_BLINK_THRESHOLD, monitor_settings(FakeParams())._BLINK_THRESHOLD)
    self.assertEqual(BLINK_THRESHOLD_LESS_STRICT, first._BLINK_THRESHOLD)


class TestEyeCheck(unittest.TestCase):
  """The policy's own check with the two settings."""

  def setUp(self):
    self.stock = monitor_settings(FakeParams())
    self.relaxed = monitor_settings(FakeParams(**{PARAM: True}))

  def test_open_eyes_scored_just_over_the_stock_number_no_longer_count_as_closed(self):
    for left, right in ((0.88, 0.88), (0.93, 0.85), (0.89, 0.90)):
      self.assertTrue(_eyes(self.stock, left, right)["eye"], (left, right))
      self.assertFalse(_eyes(self.relaxed, left, right).get("eye", False), (left, right))

  def test_closed_eyes_still_count(self):
    for left, right in ((0.95, 0.95), (1.0, 0.85), (0.91, 0.90)):
      self.assertTrue(_eyes(self.stock, left, right)["eye"], (left, right))
      self.assertTrue(_eyes(self.relaxed, left, right)["eye"], (left, right))

  def test_below_the_stock_number_nothing_changes(self):
    for left, right in ((0., 0.), (0.5, 0.5), (0.86, 0.86)):
      self.assertEqual(_eyes(self.stock, left, right), _eyes(self.relaxed, left, right), (left, right))

  def test_sleep_and_phone_checks_are_the_stock_ones(self):
    self.assertEqual((self.stock._SLEEP_THRESH, self.stock._PHONE_THRESH), (self.relaxed._SLEEP_THRESH, self.relaxed._PHONE_THRESH))
    for settings in (self.stock, self.relaxed):
      types = _eyes(settings, 0.2, 0.2, sleep=0.6, phone=0.6)
      self.assertEqual((True, True, False), (types["sleep"], types["phone"], types.get("eye", False)))
      types = _eyes(settings, 0.2, 0.2, sleep=0.4, phone=0.4)
      self.assertEqual((False, False), (types.get("sleep", False), types.get("phone", False)))

  def test_the_policy_holds_the_settings_it_was_given(self):
    self.assertIs(self.relaxed, _monitor(self.relaxed).settings)


class TestWiring(unittest.TestCase):
  def test_dmonitoringd_builds_the_policy_with_the_rule(self):
    text = _read(DMONITORINGD)
    self.assertEqual(1, text.count("from openpilot.sunnypilot.selfdrive.monitoring.eye_strictness import monitor_settings"))
    self.assertEqual(1, text.count("settings=monitor_settings(params)"))
    calls = [node for node in ast.walk(ast.parse(text)) if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "DriverMonitoring"]
    self.assertEqual(1, len(calls))
    self.assertEqual(["rhd_saved", "settings", "always_on"], [kw.arg for kw in calls[0].keywords])
    self.assertEqual(2, text.count(MARKER))

  def test_declared_once_default_off(self):
    text = _read(PARAMS_KEYS_H)
    self.assertEqual(1, len(re.findall(rf'\{{"{PARAM}",', text)))
    self.assertRegex(text, rf'\{{"{PARAM}", \{{PERSISTENT \| BACKUP, BOOL, "0"\}}\}}')
    lines = text.splitlines()
    idx = next(i for i, line in enumerate(lines) if f'{{"{PARAM}",' in line)
    self.assertTrue(any(MARKER in line for line in lines[max(0, idx - 2):idx]))

  def test_not_a_car_start_param(self):
    for node in ast.walk(ast.parse(_read(CAR_INTERFACES))):
      if isinstance(node, ast.Constant) and node.value == PARAM:
        self.fail(f"{PARAM} is listed in sunnypilot/selfdrive/car/interfaces.py")


class TestSunnylinkEntry(unittest.TestCase):
  def test_yaml_item_follows_always_on_monitoring(self):
    text = _read(TOGGLES_YAML)
    keys = _yaml_section_items(text, "core_toggles")
    self.assertEqual(keys.index("AlwaysOnDM") + 1, keys.index(PARAM))
    block = _yaml_item_block(text, PARAM)
    self.assertIn(MARKER, block)
    self.assertRegex(block, r"(?m)^\s+widget: toggle$")
    self.assertRegex(block, r"(?m)^\s+needs_onroad_cycle: true$")
    self.assertRegex(block, rf"(?m)^\s+title: {TITLE}$")

  def test_json_single_holder(self):
    data = json.loads(_read(SETTINGS_JSON))
    holders = list(_json_holders(data))
    self.assertEqual(1, len(holders))
    path, item = holders[0]
    panel = data[path[0]][path[1]]
    section = panel[path[2]][path[3]]
    self.assertEqual(("toggles", "core_toggles"), (panel.get("id"), section.get("id")))
    self.assertEqual(("toggle", TITLE), (item.get("widget"), item.get("title")))
    self.assertIs(True, item.get("needs_onroad_cycle"))
    self.assertNotIn("enablement", item)
    self.assertNotIn("visibility", item)

  def test_description_says_what_it_costs(self):
    item = next(obj for _, obj in _json_holders(json.loads(_read(SETTINGS_JSON))))
    for words in ("Sleep detection, looking away and phone use are checked as before", "may get the device banned",
                  "Takes effect at the next start", "Default off"):
      self.assertIn(words, item["description"])


if __name__ == "__main__":
  unittest.main()
