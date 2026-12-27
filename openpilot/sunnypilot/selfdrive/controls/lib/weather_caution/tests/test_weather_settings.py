"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the two switches exist where the device and sunnylink read them (Weather Caution, and Act on
# Road Weather directly under it), and the developer value exists as a key and in no settings page. Source-text checks
# (stdlib only, no native Params): params_keys.h, the vehicle.yaml source, the compiled settings_ui.json. A key missing
# from params_keys.h makes Params raise on the device.
# unittest.TestCase, setUp only.
import json
import os
import re
import unittest

import openpilot

from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
SUNNYLINK = os.path.join(OPENPILOT, "sunnypilot", "sunnylink")
VEHICLE_YAML = os.path.join(SUNNYLINK, "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(SUNNYLINK, "settings_ui.json")
MICI_SETTINGS = os.path.join(OPENPILOT, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
MANAGER = os.path.join(OPENPILOT, "system", "manager", "manager.py")
KEY = "WeatherCaution"
ROAD_KEY = "WeatherCautionRoad"
FORCE_KEY = "WeatherCautionForceLevel"
LOOKUP_KEY = "RoadWeather"   # the lookup program's own switch (Device page)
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
    self.assertEqual((W.PARAM, W.FORCE_PARAM, W.ROAD_PARAM), (KEY, FORCE_KEY, ROAD_KEY))

  def test_the_road_weather_switch_is_declared_once_as_a_bool_default_off(self):
    m = _declared(self.text, ROAD_KEY)
    self.assertIsNotNone(m, "WeatherCautionRoad missing from params_keys.h")
    flags, typ, default = m.group(1), m.group(2), m.group(3)
    self.assertEqual((typ, default), ("BOOL", "0"))
    self.assertEqual({f.strip() for f in flags.split("|")}, {"PERSISTENT", "BACKUP"})
    self.assertEqual(self.text.count('{"' + ROAD_KEY + '",'), 1)
    # the same kind of key as the first switch
    self.assertEqual(_declared(self.text, KEY).groups(), m.groups())

  def test_the_lookup_switch_keeps_its_own_key(self):
    # the lookup program's switch is not this feature's: turning the lookups on must never by itself change the driving
    self.assertIsNotNone(_declared(self.text, LOOKUP_KEY))
    self.assertNotIn(LOOKUP_KEY, open(os.path.abspath(W.__file__)).read())
    self.assertNotIn(LOOKUP_KEY, open(os.path.abspath(RI.__file__)).read())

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

  def test_nothing_in_openpilot_writes_any_of_the_keys(self):
    writers = []
    for root, dirs, files in os.walk(OPENPILOT):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "third_party", ".git")]
      for name in files:
        if name.endswith(".py"):
          text = _read(os.path.join(root, name))
          for key in (KEY, FORCE_KEY, ROAD_KEY):
            if re.search(r"put(_bool)?(_nonblocking)?\(\s*['\"]" + key + r"['\"]", text):
              writers.append((name, key))
    self.assertEqual(writers, [])


class TestVehicleYaml(unittest.TestCase):
  def setUp(self):
    self.text = _read(VEHICLE_YAML)
    self.start = self.text.index(f"- key: {KEY}\n")
    # HL-FEAT(angle-steer), changed on purpose: the item is no longer the last one in the file, so its block ends at the next
    self.block = self.text[self.start:self.text.index("\n  - key: ", self.start)]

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

  def test_the_road_weather_row_is_the_next_item(self):
    self.assertEqual(self.text.count(f"- key: {ROAD_KEY}\n"), 1)
    following = re.findall(r"^ *- key: (\w+)$", self.text[self.start:], re.M)
    self.assertEqual(following[:2], [KEY, ROAD_KEY])
    # its block ends at the next item as well: the two Angle Steering rows follow it
    i = self.text.index(f"- key: {ROAD_KEY}\n")
    block = self.text[i:self.text.index("\n  - key: ", i)]
    self.assertIn("widget: toggle", block)
    self.assertIn("title: Act on Road Weather", block)
    self.assertIn("# HL-FEAT(weather-caution)", block)
    for bad in ("offroad", "not_engaged", "needs_onroad_cycle"):
      self.assertNotIn(bad, block)


class TestCompiledSettings(unittest.TestCase):
  def setUp(self):
    items = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    self.items = {i["key"]: i for i in items}
    self.keys = [i["key"] for i in items]
    self.item = self.items[KEY]
    self.text = self.item["description"]

  def test_compiled_once_with_the_road_weather_row_right_after_it(self):
    self.assertEqual(self.keys.count(KEY), 1)
    self.assertEqual(self.keys.count(ROAD_KEY), 1)
    self.assertEqual(self.keys.index(ROAD_KEY), self.keys.index(KEY) + 1)
    # its own row, and the condition on the row under it
    self.assertEqual(_read(SETTINGS_JSON).count('"' + KEY + '"'), 2)
    self.assertEqual(_read(SETTINGS_JSON).count('"' + ROAD_KEY + '"'), 1)
    # HL-FEAT(angle-steer), changed on purpose: two rows were appended after them (angle_steer/tests/test_angle_steer_settings.py)
    # HL-FEAT(angle-limit), changed on purpose: and a third; HL-FEAT(wheel-limit): and a fourth
    self.assertEqual(self.keys[-6:], [KEY, ROAD_KEY, "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel", "ToyotaAngleSteeringForce",
                                      "ToyotaAngleSteeringWheel"])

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

  def test_alone_it_starts_no_lookup_and_acts_on_none(self):
    # by itself this switch goes by the car's slip light only; the text says where the looked-up road state comes in
    for word in ("rain", "snow", "forecast", "position", "temperature"):
      self.assertNotIn(word, self.text.lower())
    self.assertIn("By itself it goes by that light only", self.text)
    self.assertIn("counts only with Act on Road Weather, the next switch, on as well", self.text)


class TestRoadWeatherRow(unittest.TestCase):
  def setUp(self):
    items = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    self.items = {i["key"]: i for i in items}
    self.item = self.items[ROAD_KEY]
    self.text = self.item["description"]

  def test_toggle(self):
    self.assertEqual((self.item["widget"], self.item["title"]), ("toggle", "Act on Road Weather"))
    self.assertNotIn("needs_onroad_cycle", self.item)

  def test_its_five_conditions(self):
    rules = self.item["enablement"]
    own = self.items[KEY]["enablement"]
    self.assertEqual(len(own), 3)
    self.assertEqual(rules[:3], own)
    self.assertEqual(rules[3:], [{"type": "param", "key": KEY, "equals": True}, {"type": "param", "key": LOOKUP_KEY, "equals": True}])

  def test_the_launch_times_follow_from_the_limits(self):
    for limit, seconds in ((W.LIMIT_WET, 11), (W.LIMIT_HEAVY, 13), (W.LIMIT_ICY, 17)):
      self.assertEqual(round(30.0 * MPH / limit), seconds)
    self.assertIn("about 11 seconds to 30 mph instead of 7", self.text)
    self.assertIn("about 13 and 17 seconds to 30 mph", self.text)
    self.assertEqual(round(30.0 * MPH / 2.0), 7)

  def test_the_text_quotes_the_rules(self):
    self.assertEqual((RI.EASE_ANSWERS, RI.HOLD_S), (2, 600.0))
    self.assertIn("milder only after two answers in a row", self.text)
    self.assertIn(f"held for up to {round(RI.HOLD_S / 60)} minutes", self.text)
    self.assertIn("stricter on the first answer that says so", self.text)
    self.assertEqual(R.verdict(R.Period(t=0.0, condition=R.MOIST))[0], R.LEVEL_NORMAL)
    self.assertIn("A damp road does nothing.", self.text)

  def test_the_text_says_what_it_does_and_does_not_do(self):
    for phrase in ("With Weather Caution and Road Weather both on", "shows a raindrop; nothing else changes",
                   "Relaxed distance with the distance button locked", "turns Acceleration Boost and Passing Acceleration off",
                   'says "Heavy Rain" or "Icy Roads" once', "never starts a level and never makes one stricter",
                   "with its icon dimmed", "never brakes by itself", "the gas pedal overrides it",
                   "Off, the car drives exactly as with Weather Caution alone"):
      self.assertIn(phrase, self.text)
    self.assertTrue(self.text.endswith("Default off."))

  def test_the_words_on_the_screen_are_the_alerts(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import gap_lock as G
    self.assertEqual((G.LABELS[W.Level.HEAVY_WATER], G.LABELS[W.Level.ICY]), ("Heavy Rain", "Icy Roads"))


class TestNoDeviceRow(unittest.TestCase):
  def test_no_row_in_the_comma_four_settings_screen(self):
    # sunnylink only in this version, like Passing Acceleration and Slip Pause
    self.assertNotIn(KEY, _read(MICI_SETTINGS))
    self.assertNotIn(ROAD_KEY, _read(MICI_SETTINGS))


if __name__ == "__main__":
  unittest.main()
