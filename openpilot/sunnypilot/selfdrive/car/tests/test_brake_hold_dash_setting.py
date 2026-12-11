"""
HL-FEAT(brake-hold-dash): the ToyotaBrakeHoldDashPrompt switch exists where the device and sunnylink read it: params_keys.h
(default OFF, the owner's decision of 2026-12-11: not worth the risk; it was "1" from r77 to the r79 cut), the car-start key list (an unlisted key never reaches the opendbc latch),
the vehicle.yaml source and the compiled settings_ui.json. Source-text checks only (stdlib: PyYAML and the native Params are
not on the device's test path), so nothing reads or writes real params. unittest.TestCase, no setUp state.
"""
import ast
import json
import os
import re
import unittest

import openpilot

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
CAR_INTERFACES = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "car", "interfaces.py")
VEHICLE_YAML = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui.json")

KEY = "ToyotaBrakeHoldDashPrompt"
HOLD = "ToyotaStandstillBrakeHold"
TITLE = "Brake to Hold: Dash Resume Prompt"
# the hold's own rules plus the hold itself: the switch only means something with Brake to Hold on, and like the hold it is
# latched at car start, so it is editable with the car off only
ENABLEMENT = [
  {"type": "offroad_only"},
  {"type": "capability", "field": "has_longitudinal_control", "equals": True},
  {"type": "param", "key": HOLD, "equals": True},
  {"type": "param", "key": "ToyotaEnforceStockLongitudinal", "equals": False},
  {"type": "param", "key": "DisengageOnAccelerator", "equals": False},
  {"type": "capability", "field": "toyota_tss2", "equals": True},
]


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _yaml_item_keys(text: str) -> list[str]:
  return re.findall(r"^\s*- key: (\w+)\s*$", text, re.M)


def _yaml_item_block(text: str, key: str) -> str:
  """The lines of `- key: <key>` up to the next item at the same indent (stdlib only)."""
  lines = text.splitlines()
  for i, line in enumerate(lines):
    m = re.match(r"^(\s*)- key: (\w+)\s*$", line)
    if m and m.group(2) == key:
      indent = len(m.group(1))
      block = [line]
      for nxt in lines[i + 1:]:
        stripped = nxt.lstrip()
        if stripped and (len(nxt) - len(stripped)) <= indent and not stripped.startswith('#'):
          break
        block.append(nxt)
      return "\n".join(block)
  raise AssertionError(f"{key} not in vehicle.yaml")


class TestBrakeHoldDashSetting(unittest.TestCase):
  def test_param_declared_once_default_off(self):
    text = _read(PARAMS_KEYS_H)
    self.assertEqual(len(re.findall(rf'\{{"{KEY}",', text)), 1)
    self.assertRegex(text, rf'\{{"{KEY}", \{{PERSISTENT \| BACKUP, BOOL, "0"\}}\}}')

  def test_read_at_car_start_next_to_the_hold(self):
    # the car start hands opendbc only the listed keys (params.get(k, return_default=True)): unlisted, the latch stays off
    lists = []
    for node in ast.walk(ast.parse(_read(CAR_INTERFACES))):
      if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "extend" and node.args
          and isinstance(node.args[0], ast.List) and all(isinstance(e, ast.Constant) for e in node.args[0].elts)):
        lists.append([e.value for e in node.args[0].elts])
    self.assertEqual(sum(lst.count(KEY) for lst in lists), 1)
    toyota = next(lst for lst in lists if HOLD in lst)
    self.assertEqual(toyota.index(KEY), toyota.index(HOLD) + 1)

  def test_yaml_entry_follows_brake_to_hold(self):
    text = _read(VEHICLE_YAML)
    keys = _yaml_item_keys(text)
    self.assertEqual(keys.count(KEY), 1)
    self.assertEqual(keys.index(KEY), keys.index(HOLD) + 1)
    block = _yaml_item_block(text, KEY)
    self.assertIn("HL-FEAT(brake-hold-dash)", block)
    self.assertIn("widget: toggle", block)
    self.assertIn("needs_onroad_cycle: true", block)
    self.assertIn(f"title: '{TITLE}'", block)
    self.assertIn("Lift your foot off the brake before pressing Resume.", block)

  def test_compiled_entry_matches_the_source(self):
    items = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    keys = [i["key"] for i in items]
    self.assertEqual(keys.count(KEY), 1)
    self.assertEqual(keys.index(KEY), keys.index(HOLD) + 1)
    item = items[keys.index(KEY)]
    self.assertEqual((item["widget"], item["title"], item["needs_onroad_cycle"]), ("toggle", TITLE, True))
    self.assertEqual(item["enablement"], ENABLEMENT)
    self.assertIn("Lift your foot off the brake before pressing Resume.", item["description"])


if __name__ == "__main__":
  unittest.main()
