"""
HL-FIX(handback-permit): the setting "No Brake Tap After Gas" (ToyotaGasReleaseNoBrake), from the stored value to the car
controller.

The rule itself and what goes on the wire are tested in opendbc (opendbc/car/toyota/tests/test_toyota_handback.py). This
module pins the openpilot side: the key is declared (a missing key makes Params raise at the car start), card reads it at
the car start and hands it to the latch, a real car start on the owner's car class sets the flag from it and from nothing
else, and the sunnylink Vehicle page has the row, editable only with the car off.
unittest.TestCase with setUp only; a fake Params over params_keys.h, never the real one; the car start's cloudlog is patched.
"""
import json
import os
import re
import unittest
from unittest.mock import patch

import openpilot

from opendbc.car import DT_CTRL
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.handback import BRAKE_REQ, GRACE_FRAMES, MAX_V, PCM_ACTIVE_FRAMES, HandbackPermit
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
SUNNYLINK = os.path.join(OPENPILOT, "sunnypilot", "sunnylink")
VEHICLE_YAML = os.path.join(SUNNYLINK, "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(SUNNYLINK, "settings_ui.json")
MICI_SETTINGS = os.path.join(OPENPILOT, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
KEY = "ToyotaGasReleaseNoBrake"
TITLE = "No Brake Tap After Gas"
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
MPH = 0.44704
BIT = ToyotaFlagsSP.HANDBACK_PERMIT.value


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _declared() -> dict[str, tuple[str, str, str]]:
  """params_keys.h as {key: (flags, type, default)}, for every key declared with a default"""
  found = re.findall(r'\{"(\w+)",\s*\{([^,}]+),\s*(\w+),\s*"([^"]*)"\}\}', _read(PARAMS_KEYS_H))
  return {key: (flags.strip(), typ, default) for key, flags, typ, default in found}


class FakeParams:
  """Params as initialize_params reads it, over a dict and params_keys.h: a stored value, else the declared default with
  return_default (typed as Params returns it), else None. It has no put."""

  def __init__(self, **stored):
    self.stored = stored
    self.declared = _declared()

  def get(self, key, return_default=False):
    if key in self.stored:
      return self.stored[key]
    if return_default and key in self.declared:
      _, typ, default = self.declared[key]
      return default == "1" if typ == "BOOL" else int(default) if typ == "INT" else default
    return None


def car_start(hybrid=True, **stored):
  """One car start the way card runs it: initialize_params, then the latch on a real Highlander CarInterface."""
  with patch.object(sp_interfaces, "cloudlog"):
    params_list = sp_interfaces.initialize_params(FakeParams(**stored))
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if hybrid:
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return params_list, CP, CP_SP, CarInterface(CP, CP_SP)


class TestParamsKeys(unittest.TestCase):
  def setUp(self):
    self.text = _read(PARAMS_KEYS_H)

  def test_declared_once_as_a_bool_default_off_kept_and_backed_up(self):
    self.assertEqual(self.text.count('{"' + KEY + '",'), 1)
    flags, typ, default = _declared()[KEY]
    self.assertEqual((typ, default), ("BOOL", "0"))
    self.assertEqual([f.strip() for f in flags.split("|")], ["PERSISTENT", "BACKUP"])

  def test_marked(self):
    i = self.text.index('{"' + KEY + '",')
    comment = self.text[self.text.rindex("}},\n", 0, i):i]  # the comment lines between the previous key and this one
    self.assertIn("// HL-FIX(handback-permit)", comment)
    self.assertIn("default OFF", comment)

  def test_nothing_in_openpilot_writes_it(self):
    writers = []
    for root, dirs, files in os.walk(OPENPILOT):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "third_party", ".git")]
      for name in files:
        if name.endswith(".py") and re.search(r"put(_bool)?(_nonblocking)?\(\s*['\"]" + KEY + r"['\"]", _read(os.path.join(root, name))):
          writers.append(name)
    self.assertEqual(writers, [])


class TestCarStart(unittest.TestCase):
  def test_card_hands_it_to_the_latch_before_the_torque_limit(self):
    params_list, _, _, _ = car_start()
    keys = [k for d in params_list for k in d]
    self.assertEqual(1, keys.count(KEY))
    # HL-FEAT(angle-steer), changed on purpose: two keys were added between it and the torque limit
    # HL-FEAT(angle-limit), changed on purpose: and a third; HL-FEAT(wheel-limit): and a fourth
    self.assertEqual(["ToyotaLowSetSpeedDash", KEY, "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel", "ToyotaAngleSteeringForce",
                      "ToyotaAngleSteeringWheel", "ToyotaSteerTorqueMax"], keys[-7:])
    self.assertIs(False, {k: v for d in params_list for k, v in d.items()}[KEY])  # the declared default, not None

  def test_default_is_off(self):
    _, _, CP_SP, CI = car_start()
    self.assertEqual(0, CP_SP.flags & BIT)
    self.assertIsNone(CI.CC.handback)

  def test_on(self):
    _, CP, CP_SP, CI = car_start(**{KEY: True})
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertEqual(BIT, CP_SP.flags & BIT)
    self.assertIsInstance(CI.CC.handback, HandbackPermit)

  def test_stored_off(self):
    _, _, CP_SP, CI = car_start(**{KEY: False})
    self.assertEqual(0, CP_SP.flags & BIT)
    self.assertIsNone(CI.CC.handback)

  def test_the_switch_changes_the_flag_and_nothing_else(self):
    _, cp_off, off, _ = car_start()
    _, cp_on, on, _ = car_start(**{KEY: True})
    self.assertEqual(BIT, off.flags ^ on.flags)
    self.assertEqual(off.safetyParam, on.safetyParam)  # nothing for the panda
    self.assertEqual(cp_off.to_dict(), cp_on.to_dict())  # CarParams itself is the same car

  def test_no_other_switch_sets_it(self):
    others = {"ToyotaStandstillBrakeHold": True, "ToyotaStopAndGoHack": True, "ToyotaEnhancedBsm": True, "ToyotaTSS2Smooth": True,
              "ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedDash": True, "ToyotaStockHudLatOff": True}
    _, _, CP_SP, CI = car_start(**others)
    self.assertEqual(0, CP_SP.flags & BIT)
    self.assertIsNone(CI.CC.handback)

  def test_not_with_the_cars_own_cruise(self):
    _, CP, CP_SP, CI = car_start(**{KEY: True, "ToyotaEnforceStockLongitudinal": True})
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertEqual(0, CP_SP.flags & BIT)
    self.assertIsNone(CI.CC.handback)

  def test_not_on_a_car_that_is_not_a_hybrid(self):
    _, _, CP_SP, CI = car_start(hybrid=False, **{KEY: True})
    self.assertEqual(0, CP_SP.flags & BIT)
    self.assertIsNone(CI.CC.handback)


class TestVehicleYaml(unittest.TestCase):
  def setUp(self):
    self.text = _read(VEHICLE_YAML)
    i = self.text.index(f"- key: {KEY}\n")
    self.block = self.text[i:self.text.index("\n  - key: ", i)]

  def test_item_sits_in_the_toyota_section_once(self):
    start = self.text.index("- id: toyota")
    nxt = self.text.find("\n- id: ", start + 1)
    section = self.text[start:nxt if nxt > 0 else None]
    self.assertIn(f"- key: {KEY}\n", section)
    self.assertEqual(self.text.count(f"- key: {KEY}\n"), 1)

  def test_toggle_editable_only_with_the_car_off(self):
    self.assertIn("widget: toggle", self.block)
    self.assertIn(f"title: {TITLE}", self.block)
    self.assertIn("needs_onroad_cycle: true", self.block)
    self.assertIn("- $ref: '#/macros/offroad'", self.block)

  def test_marked(self):
    self.assertIn("# HL-FIX(handback-permit)", self.block)


class TestCompiledSettings(unittest.TestCase):
  def setUp(self):
    items = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    self.items = {i["key"]: i for i in items}
    self.keys = [i["key"] for i in items]
    self.item = self.items[KEY]
    self.text = self.item["description"]

  def test_compiled_once_right_after_passing_acceleration(self):
    self.assertEqual(self.keys.count(KEY), 1)
    self.assertEqual(_read(SETTINGS_JSON).count('"' + KEY + '"'), 1)
    self.assertEqual(self.keys.index(KEY), self.keys.index("PassAccel") + 1)

  def test_toggle_that_needs_a_car_restart(self):
    self.assertEqual(self.item["widget"], "toggle")
    self.assertEqual(self.item["title"], TITLE)
    self.assertIs(self.item["needs_onroad_cycle"], True)

  def test_enablement_is_brake_to_holds_without_its_own_extra_rule(self):
    rules = self.item["enablement"]
    hold = self.items["ToyotaStandstillBrakeHold"]["enablement"]
    self.assertEqual(rules, [r for r in hold if r.get("key") != "DisengageOnAccelerator"])
    self.assertEqual(rules, [{"type": "offroad_only"},
                             {"type": "capability", "field": "has_longitudinal_control", "equals": True},
                             {"type": "param", "key": "ToyotaEnforceStockLongitudinal", "equals": False},
                             {"type": "capability", "field": "toyota_tss2", "equals": True}])

  def test_the_text_quotes_the_constants(self):
    mph = round(MAX_V / MPH)
    self.assertEqual(15, mph)
    self.assertIn(f"Below {mph} mph", self.text)
    self.assertIn(f"A press at {mph} mph or more", self.text)
    self.assertIn("for a quarter of a second after", self.text)
    self.assertEqual(0.24, round(GRACE_FRAMES * 3 * DT_CTRL, 6))  # ACC_CONTROL goes out every third 10 ms frame
    self.assertIn("within 2 seconds after cruise engages", self.text)
    self.assertEqual(1.98, round(PCM_ACTIVE_FRAMES * 3 * DT_CTRL, 6))
    # "to slow firmly": a request has to be below BRAKE_REQ, well under the 0 a plain "slow down" would mean
    self.assertEqual(-0.3, BRAKE_REQ)

  def test_the_text_says_what_it_does_and_what_it_costs(self):
    for phrase in ("Toyota hybrids with openpilot gas and brake control", "no longer taps the brake", "a tap on the gas to go at a stop sign",
                   "unless openpilot asks to stop or to slow firmly", "the brake may start about a tenth of a second later",
                   "on a steep downhill", "after leaving a Brake to Hold stop", "is handled as today",
                   "Takes effect at the next car start."):
      self.assertIn(phrase, self.text)
    self.assertTrue(self.text.endswith("Default off."))

  def test_the_text_does_not_promise_more_than_the_rule(self):
    # the bit can stay clear past 15 mph while openpilot keeps asking to speed up, and a mild request to slow waits
    for phrase in ("does nothing", "to slow down", "never"):
      self.assertNotIn(phrase, self.text)


class TestNoDeviceRow(unittest.TestCase):
  def test_no_row_in_the_comma_four_settings_screen(self):
    # sunnylink only, like Passing Acceleration and Slip Pause
    self.assertNotIn(KEY, _read(MICI_SETTINGS))


if __name__ == "__main__":
  unittest.main()
