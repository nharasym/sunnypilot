"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the one setting exists where the device and sunnylink read it (design v4 section 8). Source-text
# checks (stdlib only, no native Params): params_keys.h, the vehicle.yaml source, the compiled settings_ui.json, and no
# row in the comma four's own settings screen. A key missing from params_keys.h makes Params raise on the device.
# unittest.TestCase, setUp only.
import ast
import json
import os
import re
import unittest

import openpilot

from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
VEHICLE_YAML = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui.json")
MICI_SETTINGS = os.path.join(OPENPILOT, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
PACKAGE = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib", "pass_accel")
KEY = "PassAccel"


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _rule_types(rules) -> set[str]:
  out = set()
  for r in rules or []:
    out.add(r.get("type"))
    if "condition" in r:
      out |= _rule_types([r["condition"]])
    out |= _rule_types(r.get("conditions"))
  return out


def _yaml_item_block(text: str, key: str) -> list[str]:
  """The lines of `- key: <key>` up to the next item at the same indent (stdlib only: PyYAML is not on the device)."""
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
      return block
  raise AssertionError(f"{key} not in vehicle.yaml")


class TestParamsKey(unittest.TestCase):
  def setUp(self):
    self.text = _read(PARAMS_KEYS_H)

  def test_the_constant_is_the_key(self):
    self.assertEqual(C.PARAM, KEY)

  def test_declared_once_as_a_bool_default_off(self):
    m = re.search(r'\{"' + KEY + r'",\s*\{([^,}]+),\s*(\w+),\s*"([^"]*)"\}\}', self.text)
    self.assertIsNotNone(m, "PassAccel missing from params_keys.h")
    flags, typ, default = m.group(1), m.group(2), m.group(3)
    self.assertEqual((typ, default), ("BOOL", "0"))
    self.assertIn("PERSISTENT", flags)
    self.assertIn("BACKUP", flags)
    self.assertEqual(self.text.count('{"' + KEY + '",'), 1)

  def test_every_key_the_package_reads_is_declared(self):
    read = set()
    names = set()
    for name in sorted(os.listdir(PACKAGE)):
      if name.endswith(".py"):
        for node in ast.walk(ast.parse(_read(os.path.join(PACKAGE, name)))):
          if isinstance(node, ast.Call) and getattr(node.func, "attr", "") in ("get", "get_bool", "put", "put_bool") and node.args:
            arg = node.args[0]
            if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
              read.add(arg.value)
            else:
              names.add(ast.unparse(node))
    # the one read is params.get_bool(C.PARAM); T_FOLLOW.get(...) is a dict
    self.assertEqual(read, set())
    self.assertEqual(names, {"self.params.get_bool(C.PARAM)", "C.T_FOLLOW.get(_raw(sm['selfdriveState'].personality), math.nan)"})

  def test_the_package_never_writes_a_param(self):
    for name in sorted(os.listdir(PACKAGE)):
      if name.endswith(".py"):
        src = _read(os.path.join(PACKAGE, name))
        for word in (".put(", ".put_bool(", ".put_nonblocking(", ".put_bool_nonblocking(", ".remove("):
          self.assertNotIn(word, src, (name, word))


class TestVehicleYaml(unittest.TestCase):
  def setUp(self):
    self.text = _read(VEHICLE_YAML)
    self.block = "\n".join(_yaml_item_block(self.text, KEY))

  def test_item_sits_in_the_toyota_section_once(self):
    start = self.text.index("- id: toyota")
    nxt = self.text.find("\n- id: ", start + 1)
    section = self.text[start:nxt if nxt > 0 else None]
    self.assertIn(f"- key: {KEY}\n", section)
    self.assertEqual(self.text.count(f"- key: {KEY}\n"), 1)

  def test_toggle_with_no_driving_state_gating(self):
    self.assertIn("widget: toggle", self.block)
    self.assertIn("title: Passing Acceleration", self.block)
    for bad in ("offroad", "not_engaged", "needs_onroad_cycle"):
      self.assertNotIn(bad, self.block)

  def test_enablement_is_stop_sign_stops(self):
    def rules(key):
      block = _yaml_item_block(self.text, key)
      i = [k for k, ln in enumerate(block) if ln.strip() == "enablement:"][0]
      return [ln.strip() for ln in block[i:] if ln.strip() and not ln.strip().startswith('#')]
    self.assertEqual(rules(KEY), rules("ToyotaStopSignStop"))
    self.assertIn("$ref: '#/macros/longitudinal'", self.block)
    self.assertIn("key: ToyotaEnforceStockLongitudinal", self.block)
    self.assertIn("field: toyota_tss2", self.block)

  def test_marked(self):
    self.assertIn("# HL-FEAT(pass-accel)", self.block)


class TestCompiledSettings(unittest.TestCase):
  def setUp(self):
    items = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    self.items = {i["key"]: i for i in items}
    self.keys = [i["key"] for i in items]
    self.item = self.items[KEY]

  def test_compiled_once(self):
    self.assertEqual(self.keys.count(KEY), 1)
    self.assertEqual(_read(SETTINGS_JSON).count('"' + KEY + '"'), 1)

  def test_appended_at_the_end_of_the_toyota_list(self):
    # other gate modules pin the order of the rows above it
    # HL-FEAT(weather-caution), changed on purpose: one row was appended after it (weather_caution/tests/test_weather_settings.py)
    # HL-FIX(handback-permit), changed on purpose: one row was put between the two (opendbc test_toyota_handback.py and
    # selfdrive/car/tests/test_handback_setting.py)
    # HL-FEAT(angle-steer), changed on purpose: two rows were appended after them (angle_steer/tests/test_angle_steer_settings.py)
    # HL-FEAT(weather-caution), changed on purpose again: its second row, Act on Road Weather, was put under its first
    # HL-FEAT(angle-limit), changed on purpose: one row was appended after Angle Steering's two; HL-FEAT(wheel-limit): and another
    self.assertEqual(self.keys[-8:], [KEY, "ToyotaGasReleaseNoBrake", "WeatherCaution", "WeatherCautionRoad", "ToyotaAngleSteering",
                                      "ToyotaAngleSteeringTorqueFeel", "ToyotaAngleSteeringForce", "ToyotaAngleSteeringWheel"])

  def test_toggle(self):
    self.assertEqual(self.item["widget"], "toggle")
    self.assertEqual(self.item["title"], "Passing Acceleration")
    self.assertNotIn("needs_onroad_cycle", self.item)

  def test_enablement(self):
    rules = self.item["enablement"]
    self.assertEqual(rules, self.items["ToyotaStopSignStop"]["enablement"])
    self.assertIn({"type": "capability", "field": "has_longitudinal_control", "equals": True}, rules)
    self.assertIn({"type": "param", "key": "ToyotaEnforceStockLongitudinal", "equals": False}, rules)
    self.assertIn({"type": "capability", "field": "toyota_tss2", "equals": True}, rules)
    self.assertFalse(_rule_types(rules) & {"offroad_only", "not_engaged"})

  def test_the_text_quotes_the_constants(self):
    text = self.item["description"]
    self.assertIn(f"at {round(C.START_SPEED / C.MPH_TO_MS)} mph or more", text)
    self.assertIn(f"at least {round(C.ROOM / C.MPH_TO_MS)} mph above", text)
    self.assertEqual((round(C.START_SPEED / C.MPH_TO_MS, 6), round(C.ROOM / C.MPH_TO_MS, 6)), (50.0, 2.0))
    self.assertEqual(sorted(re.findall(r"(\d+) mph", text)), ["2", "50"])

  def test_the_text_says_what_it_does_not_do(self):
    text = self.item["description"]
    for phrase in ("signal left", "left blind spot", "on a right signal", "The gas or the brake pedal ends it"):
      self.assertIn(phrase, text)
    self.assertTrue(text.endswith("Default off."))

  def test_the_text_promises_no_slower_car(self):
    # the start check has no "the car ahead is slower" test: any radar lead in the lane counts
    text = self.item["description"]
    self.assertIn("behind a car in your lane", text)
    self.assertNotIn("slower", text)


class TestNoDeviceRow(unittest.TestCase):
  def test_no_row_in_the_comma_four_settings_screen(self):
    # sunnylink only (design v4 section 8): the device's own settings screen has no row for it
    self.assertNotIn(KEY, _read(MICI_SETTINGS))
