"""
HL-FEAT(angle-limit): the force limit of Angle Steering where the driver sets it ("Angle Force Limit",
ToyotaAngleSteeringForce).

Pinned here: the key is declared (a missing key makes Params raise at the car start) as an int with comma's 1500, kept, not in a
backup; the sunnylink Vehicle page has the item right after Torque-Like Feel, 1500 to 2250 in steps of 50, editable only with the
car off, Angle Steering on and Torque-Like Feel off; the committed settings_ui.json carries what the YAML compiles to; the
comma 4 (mici) screen has the row after the two switches, with the number picker of the steering torque limit over this
module's numbers; what the row shows is what the car start would latch.
page_mici.py and settings.py import raylib, which neither the Mac gate nor the device gate shim loads, so their wiring is
checked as SOURCE, like test_angle_steer_settings.py. Stdlib and the pure modules only. unittest.TestCase, instance setUp only.
"""
import ast
import json
import os
import re
import unittest

from opendbc.sunnypilot.car.toyota import angle_limit
from openpilot.sunnypilot.angle_steer import limit_setting as setting
from openpilot.sunnypilot.torque_cap import setting as torque_cap_setting

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "angle_steer")
PAGE = os.path.join(PKG, "page_mici.py")
VEHICLE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
SUNNYLINKD = os.path.join(OP, "sunnypilot", "sunnylink", "athena", "sunnylinkd.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
CONTROLSD_EXT = os.path.join(OP, "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")

MARKER = "HL-FEAT(angle-limit)"
KEY, ANGLE, FEEL = "ToyotaAngleSteeringForce", "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel"
# the compiled item, in compile_settings_ui.py's key order: any other field or order means a hand edit
EXPECTED = {
  "key": KEY, "widget": "option", "needs_onroad_cycle": True, "requires_attestation": True, "title": "Angle Force Limit",
  "description": setting.DESCRIPTION, "min": 1500, "max": 2250, "step": 50,
  "enablement": [{"type": "offroad_only"}, {"type": "capability", "field": "toyota_tss2", "equals": True},
                 {"type": "param", "key": ANGLE, "equals": True}, {"type": "param", "key": FEEL, "equals": False}],
}


def _read(path: str) -> str:
  with open(path, encoding="utf-8") as f:
    return f.read()


def _class(tree: ast.AST, name: str) -> ast.ClassDef:
  return next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == name)


def _method(cls: ast.ClassDef, name: str) -> ast.FunctionDef:
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


class FakeParams:
  """In-memory Params: it records every write and, like the real put, takes nothing but a plain int for this INT key"""

  def __init__(self, **values):
    self.values = values
    self.writes: list[tuple] = []

  def get(self, key, block=False, return_default=False):
    return self.values.get(key, 1500 if return_default else None)

  def put(self, key, dat, block=False):
    if type(dat) is not int:
      raise TypeError(key)
    self.writes.append((key, dat, block))
    self.values[key] = dat


class TestDeclared(unittest.TestCase):
  def test_key(self):
    text = _read(PARAMS_KEYS)
    self.assertEqual(1, text.count('{"' + KEY + '",'))
    self.assertIn('    {"' + KEY + '", {PERSISTENT, INT, "1500"}},\n', text)
    comment = text[text.rindex("}},\n", 0, text.index('{"' + KEY)):text.index('{"' + KEY)]
    self.assertIn(f"// {MARKER}", comment)
    self.assertIn("No BACKUP", comment)
    self.assertEqual(KEY, setting.PARAM)


class TestSunnylinkItem(unittest.TestCase):
  def setUp(self):
    self.yaml = _read(VEHICLE_YAML)
    self.toyota = json.loads(_read(SETTINGS_JSON))["vehicle_settings"]["toyota"]["items"]
    self.keys = [item["key"] for item in self.toyota]

  def test_compiled_item(self):
    self.assertEqual(1, _read(SETTINGS_JSON).count(f'"key": "{KEY}",'))
    item = self.toyota[self.keys.index(KEY)]
    self.assertEqual(EXPECTED, item)
    self.assertEqual(list(EXPECTED), list(item))
    self.assertEqual(self.keys.index(FEEL) + 1, self.keys.index(KEY))

  def test_yaml_item(self):
    self.assertEqual(1, self.yaml.count(f"  - key: {KEY}\n"))
    block = self.yaml[self.yaml.index(f"  - key: {KEY}\n"):]
    block = re.split(r"\n(?:  - key: |- id: )", block)[0]
    self.assertIn(f"# {MARKER}", block)
    self.assertIn(setting.DESCRIPTION, re.sub(r"\s+", " ", block))
    self.assertIn("    min: 1500\n    max: 2250\n    step: 50\n", block)
    self.assertIn("    - $ref: '#/macros/offroad'\n", block)

  def test_the_web_can_write_it(self):
    blocked: set[str] = set()
    for node in ast.walk(ast.parse(_read(SUNNYLINKD))):
      if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "BLOCKED_PARAMS" for t in node.targets):
        blocked = {e.value for e in node.value.elts if isinstance(e, ast.Constant)}
    self.assertTrue(blocked)
    self.assertNotIn(KEY, blocked)


class TestSetting(unittest.TestCase):
  def test_options_are_the_values_the_car_start_latches(self):
    self.assertEqual(tuple(range(1500, 2251, 50)), setting.OPTIONS)
    self.assertEqual(16, len(setting.OPTIONS))
    for code, value in enumerate(setting.OPTIONS):
      self.assertEqual(code, angle_limit.angle_limit_code(value))

  def test_texts(self):
    self.assertEqual("With Angle Steering: 1500 = the standard limit (default). Higher values push harder in curves. Values above " +
                     "1500 are untested. Not with Torque-Like Feel. Applies at the next start.", setting.DESCRIPTION)
    self.assertIn(f"Values above {angle_limit.ANGLE_LIMIT_VALIDATED} are untested.", setting.DESCRIPTION)
    self.assertEqual(("1500, default", "1550, untested", "2250, untested"), tuple(setting.row_value(v) for v in (1500, 1550, 2250)))
    self.assertEqual(("default", "untested", ""), (setting.status_text(1500), setting.status_text(1750), setting.status_text(None)))
    # the owner's rule for the screen: two short lines, lower case
    lines = setting.ROW_TITLE.split("\n")
    self.assertEqual((2, setting.ROW_TITLE.lower()), (len(lines), setting.ROW_TITLE))
    self.assertTrue(all(len(line) <= 11 for line in lines))

  def test_read_shows_what_the_car_start_would_latch(self):
    self.assertEqual(1500, setting.read_value(FakeParams()))
    for stored, shown in ((1750, 1750), ("1750", 1750), (b"2250", 2250), (2300, 1500), (1525, 1500), (3800, 1500), (0, 1500), ("x", 1500),
                          (True, 1500), (None, 1500), (1750.0, 1500)):
      self.assertEqual(shown, setting.read_value(FakeParams(**{KEY: stored})), stored)

    class Raising(FakeParams):
      def get(self, key, block=False, return_default=False):
        raise RuntimeError(key)
    self.assertEqual(1500, setting.read_value(Raising()))

  def test_write_takes_an_option_and_nothing_else(self):
    for value in setting.OPTIONS:
      params = FakeParams()
      self.assertIs(True, setting.write_value(params, value))
      self.assertEqual([(KEY, value, True)], params.writes)
      self.assertEqual(value, setting.read_value(params))
    params = FakeParams()
    for value in (1450, 1525, 2300, 3800, 0, None, "1750", 1750.5):
      self.assertIs(False, setting.write_value(params, value), value)
    self.assertEqual([], params.writes)

  def test_usable_only_while_it_decides_something(self):
    self.assertEqual([False, False, True, False],
                     [setting.usable(angle, feel) for angle, feel in ((False, False), (False, True), (True, False), (True, True))])

  def test_the_picker_can_take_this_module_like_the_torque_limits(self):
    # torque_cap/page_mici.py hands the module it edits to its picker and calls these on it
    for name in ("OPTIONS", "read_value", "write_value", "status_text"):
      self.assertIs(type(getattr(torque_cap_setting, name)), type(getattr(setting, name)), name)

  def test_module_is_pure(self):
    tree = ast.parse(_read(os.path.join(PKG, "limit_setting.py")))
    self.assertEqual(["opendbc.sunnypilot.car.toyota.angle_limit"],
                     [n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)] + [n for n in ast.walk(tree) if isinstance(n, ast.Import)])


class TestMiciRow(unittest.TestCase):
  def setUp(self):
    self.src = _read(PAGE)
    self.row = _class(ast.parse(self.src), "AngleLimitRow")

  def test_row(self):
    init = ast.unparse(_method(self.row, "__init__"))
    self.assertIn("super().__init__(limit_setting.ROW_TITLE, ' ', description=limit_setting.DESCRIPTION)", init)
    self.assertIn("self._picker = TorqueCapPicker(self.refresh, limit_setting)", init)
    self.assertIn("self.set_enabled(lambda: self._usable)", init)
    refresh = ast.unparse(_method(self.row, "refresh"))
    self.assertIn("self._usable = limit_setting.usable(params.get_bool(setting.PARAM), params.get_bool(setting.PARAM_TORQUE_FEEL))", refresh)
    self.assertIn("limit_setting.row_value(limit_setting.read_value(params))", refresh)

  def test_params_are_read_once_a_second_not_per_frame(self):
    update = _method(self.row, "_update_state")
    self.assertEqual("super()._update_state()", ast.unparse(update.body[0]))
    gate = update.body[-1]
    self.assertIsInstance(gate, ast.If)
    self.assertEqual("now - self._last_refresh > REFRESH_S", ast.unparse(gate.test))
    self.assertNotIn("refresh(", "\n".join(ast.unparse(s) for s in update.body[:-1]))

  def test_it_writes_nothing_itself(self):
    for node in ast.walk(self.row):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        self.assertNotIn(node.func.attr, ("put", "put_bool", "remove", "write_value"))

  def test_it_enters_after_the_two_switches_through_add_widget(self):
    init = _method(_class(ast.parse(_read(SETTINGS_PY)), "SettingsLayoutSP"), "__init__")
    stmts = [ast.unparse(s) for s in init.body]
    i = stmts.index("sc.add_widget(torque_feel_row_mici())")
    self.assertEqual(["sc._items.insert(5, sc._items.pop())", "sc.add_widget(angle_limit_row_mici())", "sc._items.insert(6, sc._items.pop())"],
                     stmts[i + 1:i + 4])
    self.assertIn(f"# {MARKER}", _read(SETTINGS_PY))

  def test_marked(self):
    for path in (PAGE, os.path.join(PKG, "limit_setting.py"), os.path.join(PKG, "__init__.py"), CONTROLSD_EXT,
                 os.path.join(OP, "sunnypilot", "selfdrive", "controls", "lib", "angle_limit.py"),
                 os.path.join(OP, "sunnypilot", "selfdrive", "car", "interfaces.py"),
                 os.path.join(OP, "sunnypilot", "selfdrive", "car", "car_specific.py"),
                 os.path.join(OP, "sunnypilot", "selfdrive", "selfdrived", "events.py"), os.path.abspath(__file__)):
      self.assertIn(MARKER, _read(path), path)
    for path in (os.path.join(PKG, "limit_setting.py"), os.path.abspath(__file__)):
      self.assertTrue(_read(path).isascii(), path)


if __name__ == "__main__":
  unittest.main()
