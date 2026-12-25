"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the switch exists where the device and sunnylink read it, and the developer value exists as
# a key and in no settings page. Source-text checks (stdlib only, no native Params): params_keys.h, the vehicle.yaml
# source, the compiled settings_ui.json. A key missing from params_keys.h makes Params raise on the device.
# unittest.TestCase, setUp only.
import json
import os
import re
import unittest

import openpilot

from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
SUNNYLINK = os.path.join(OPENPILOT, "sunnypilot", "sunnylink")
VEHICLE_YAML = os.path.join(SUNNYLINK, "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(SUNNYLINK, "settings_ui.json")
MICI_SETTINGS = os.path.join(OPENPILOT, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
MANAGER = os.path.join(OPENPILOT, "system", "manager", "manager.py")
KEY = "WeatherCaution"
FORCE_KEY = "WeatherCautionForceLevel"
MPH = 0.44704


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _declared(text: str, key: str):
  return re.search(r'\{"' + key + r'",\s*\{([^,}]+),\s*(\w+),\s*"([^"]*)"\}\}', text)


class TestParamsKeys(unittest.TestCase):
  def setUp(self):
    self.text = _read(PARAMS_KEYS_H)

  def test_the_constants_are_the_keys(self):
    self.assertEqual((W.PARAM, W.FORCE_PARAM), (KEY, FORCE_KEY))

  def test_the_switch_is_declared_once_as_a_bool_default_off(self):
    m = _declared(self.text, KEY)
    self.assertIsNotNone(m, "WeatherCaution missing from params_keys.h")
    flags, typ, default = m.group(1), m.group(2), m.group(3)
    self.assertEqual((typ, default), ("BOOL", "0"))
    self.assertIn("PERSISTENT", flags)
    self.assertIn("BACKUP", flags)
    self.assertEqual(self.text.count('{"' + KEY + '",'), 1)

  def test_the_developer_value_lasts_one_drive(self):
    m = _declared(self.text, FORCE_KEY)
    self.assertIsNotNone(m, "WeatherCautionForceLevel missing from params_keys.h")
    flags, typ, default = m.group(1), m.group(2), m.group(3)
    self.assertEqual((typ, default), ("INT", "0"))
    # not kept, not backed up; gone when the drive ends and at every boot
    self.assertEqual({f.strip() for f in flags.split("|")}, {"CLEAR_ON_MANAGER_START", "CLEAR_ON_OFFROAD_TRANSITION"})
    self.assertEqual(self.text.count('{"' + FORCE_KEY + '",'), 1)

  def test_the_manager_clears_such_values_when_the_drive_ends_and_when_it_starts(self):
    # the manager runs from boot to shutdown, so "cleared at manager start" alone would outlast a drive
    manager = _read(MANAGER)
    self.assertIn("    elif not started and started_prev:\n      params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)\n", manager)
    init = manager[manager.index("def manager_init()"):manager.index("# device boot mode")]
    self.assertIn("params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)", init)
    self.assertIn("params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)", init)

  def test_the_developer_value_is_in_no_settings_page(self):
    for root, _, files in os.walk(SUNNYLINK):
      for name in files:
        if name.endswith((".json", ".yaml", ".yml")):
          self.assertNotIn(FORCE_KEY, _read(os.path.join(root, name)), name)
    self.assertNotIn(FORCE_KEY, _read(MICI_SETTINGS))

  def test_nothing_in_openpilot_writes_either_key(self):
    writers = []
    for root, dirs, files in os.walk(OPENPILOT):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "third_party", ".git")]
      for name in files:
        if name.endswith(".py"):
          text = _read(os.path.join(root, name))
          for key in (KEY, FORCE_KEY):
            if re.search(r"put(_bool)?(_nonblocking)?\(\s*['\"]" + key + r"['\"]", text):
              writers.append((name, key))
    self.assertEqual(writers, [])


class TestVehicleYaml(unittest.TestCase):
  def setUp(self):
    self.text = _read(VEHICLE_YAML)
    i = self.text.index(f"- key: {KEY}\n")
    # HL-FEAT(angle-steer), changed on purpose: the item is no longer the last one in the file, so its block ends at the next
    self.block = self.text[i:self.text.index("\n  - key: ", i)]

  def test_item_sits_in_the_toyota_section_once(self):
    start = self.text.index("- id: toyota")
    nxt = self.text.find("\n- id: ", start + 1)
    section = self.text[start:nxt if nxt > 0 else None]
    self.assertIn(f"- key: {KEY}\n", section)
    self.assertEqual(self.text.count(f"- key: {KEY}\n"), 1)

  def test_toggle_with_no_driving_state_gating(self):
    self.assertIn("widget: toggle", self.block)
    self.assertIn("title: Weather Caution", self.block)
    for bad in ("offroad", "not_engaged", "needs_onroad_cycle"):
      self.assertNotIn(bad, self.block)

  def test_marked(self):
    self.assertIn("# HL-FEAT(weather-caution)", self.block)


class TestCompiledSettings(unittest.TestCase):
  def setUp(self):
    items = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    self.items = {i["key"]: i for i in items}
    self.keys = [i["key"] for i in items]
    self.item = self.items[KEY]
    self.text = self.item["description"]

  def test_compiled_once_at_the_end_of_the_toyota_list(self):
    self.assertEqual(self.keys.count(KEY), 1)
    self.assertEqual(_read(SETTINGS_JSON).count('"' + KEY + '"'), 1)
    # HL-FEAT(angle-steer), changed on purpose: two rows were appended after it (angle_steer/tests/test_angle_steer_settings.py)
    self.assertEqual(self.keys[-3:], [KEY, "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel"])

  def test_toggle(self):
    self.assertEqual(self.item["widget"], "toggle")
    self.assertEqual(self.item["title"], "Weather Caution")
    self.assertNotIn("needs_onroad_cycle", self.item)

  def test_enablement_is_passing_accelerations(self):
    rules = self.item["enablement"]
    self.assertEqual(rules, self.items["PassAccel"]["enablement"])
    self.assertIn({"type": "capability", "field": "has_longitudinal_control", "equals": True}, rules)
    self.assertIn({"type": "param", "key": "ToyotaEnforceStockLongitudinal", "equals": False}, rules)
    self.assertIn({"type": "capability", "field": "toyota_tss2", "equals": True}, rules)

  def test_the_text_quotes_the_constants(self):
    self.assertIn(f"at {round(W.SLIP_MIN_SPEED / MPH)} mph or more", self.text)
    self.assertIn(f"for {round(W.SLIP_HOLD_S / 60)} minutes", self.text)
    self.assertIn(f"starts the {round(W.SLIP_HOLD_S / 60)} minutes again", self.text)
    self.assertEqual((round(W.SLIP_MIN_SPEED / MPH, 6), W.SLIP_HOLD_S), (25.0, 600.0))

  def test_the_launch_time_follows_from_the_limit(self):
    # "about 17 seconds to 30 mph": 30 mph at the icy and slip limit
    self.assertIn("about 17 seconds to 30 mph", self.text)
    self.assertEqual(round(30.0 * MPH / W.LIMIT_ICY), 17)

  def test_the_text_says_what_it_does_and_does_not_do(self):
    for phrase in ("Relaxed distance", "distance button locked", "dash bars on Relaxed", "Acceleration Boost and Passing Acceleration are off",
                   '"Slippery Roads"', "never brakes by itself", "opening the gap can ease the speed", "the gas pedal overrides",
                   "Wheel spin while pulling away does not start it"):
      self.assertIn(phrase, self.text)
    self.assertTrue(self.text.endswith("Default off."))

  def test_the_text_promises_no_weather_lookup(self):
    # this version acts on the car's slip light only
    for word in ("rain", "snow", "forecast", "position", "temperature"):
      self.assertNotIn(word, self.text.lower())


class TestNoDeviceRow(unittest.TestCase):
  def test_no_row_in_the_comma_four_settings_screen(self):
    # sunnylink only in this version, like Passing Acceleration and Slip Pause
    self.assertNotIn(KEY, _read(MICI_SETTINGS))


if __name__ == "__main__":
  unittest.main()
