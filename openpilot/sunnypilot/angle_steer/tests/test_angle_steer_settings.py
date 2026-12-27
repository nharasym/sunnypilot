"""
HL-FEAT(angle-steer): the two settings where the driver sets them: the switch "Angle Steering" (ToyotaAngleSteering) and
its sub-setting "Torque-Like Feel" (ToyotaAngleSteeringTorqueFeel).

Pinned here: both keys are declared (a missing key makes Params raise at the car start), default off, kept, and not in a
backup; the sunnylink Vehicle page has both items, editable only with the car off, the sub-setting only while the switch
is on; the committed settings_ui.json carries exactly what the YAML compiles to; the comma 4 (mici) screen has both rows on
the device page; the rows' texts (setting.py) are the sunnylink items' texts.
page_mici.py and settings.py import raylib, which neither the Mac gate nor the device gate shim loads, so their wiring is
checked as SOURCE (ast and text), like torque_cap/tests/test_torque_cap_settings.py. Stdlib and the pure modules only: no
Params, no raylib, no PyYAML (not on the device). unittest.TestCase, instance setUp only. That the fresh compile equals
the committed JSON is sunnylink/tests/test_compile_settings_ui.py's test (Mac only: it needs PyYAML).
"""
import ast
import json
import os
import re
import unittest

from openpilot.sunnypilot.angle_steer import setting

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "angle_steer")
PAGE = os.path.join(PKG, "page_mici.py")
VEHICLE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
SUNNYLINKD = os.path.join(OP, "sunnypilot", "sunnylink", "athena", "sunnylinkd.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")

MARKER = "HL-FEAT(angle-steer)"
KEY, FEEL = "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel"
OFFROAD = {"type": "offroad_only"}
TSS2 = {"type": "capability", "field": "toyota_tss2", "equals": True}
# the compiled items, in compile_settings_ui.py's key order (_ITEM_KEY_ORDER): any other field or order means a hand edit
EXPECTED = {
  KEY: {"key": KEY, "widget": "toggle", "needs_onroad_cycle": True, "title": "Angle Steering", "description": setting.DESCRIPTION,
        "enablement": [OFFROAD, TSS2]},
  FEEL: {"key": FEEL, "widget": "toggle", "needs_onroad_cycle": True, "title": "Torque-Like Feel",
         "description": setting.DESCRIPTION_TORQUE_FEEL, "enablement": [OFFROAD, TSS2, {"type": "param", "key": KEY, "equals": True}]},
}
# every file this feature touches or adds on the openpilot side, apart from the tests
TOUCHED = [PARAMS_KEYS, VEHICLE_YAML, SETTINGS_PY, os.path.join(OP, "selfdrive", "car", "card.py"),
           os.path.join(OP, "selfdrive", "ui", "sunnypilot", "ui_state.py"),
           os.path.join(OP, "sunnypilot", "selfdrive", "car", "interfaces.py"),
           os.path.join(OP, "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")]
NEW = [os.path.join(PKG, name) for name in ("__init__.py", "rules.py", "setting.py", "page_mici.py")] + \
      [os.path.join(OP, "sunnypilot", "selfdrive", "car", "steer_mode_learned.py")]


def _read(path: str) -> str:
  with open(path, encoding="utf-8") as f:
    return f.read()


def _tree(path: str) -> ast.Module:
  return ast.parse(_read(path))


def _class(tree: ast.AST, name: str) -> ast.ClassDef:
  return next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == name)


def _method(cls: ast.ClassDef, name: str) -> ast.FunctionDef:
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _yaml_section(text: str, section_id: str) -> str:
  start = text.index(f"\n- id: {section_id}\n")
  nxt = text.find("\n- id: ", start + 1)
  return text[start:nxt if nxt != -1 else len(text)]


def _yaml_items(section: str) -> list[tuple[str, str]]:
  """(key, block) for every item of a section, in file order (stdlib only)"""
  parts = re.split(r"\n  - key: ", section)
  return [(p.split("\n", 1)[0].strip(), p) for p in parts[1:]]


def _yaml_fields(block: str) -> dict[str, str]:
  """An item's own scalar fields (4-space keys). A scalar's continuation lines (deeper indent) fold into it with single
  spaces, as YAML folds them; a key with no inline value (a list such as enablement) keeps "" and its lines are left out."""
  fields: dict[str, str] = {}
  last = None
  for line in block.split("\n")[1:]:
    if line.strip().startswith("#"):
      continue
    m = re.match(r"^    (\w+):(?: (.*))?$", line)
    if m:
      last = m.group(1)
      fields[last] = m.group(2) or ""
    elif last is not None and fields[last] and line.startswith("      "):
      fields[last] += " " + line.strip()
  return fields


def _yaml_list(block: str, field: str) -> list[str]:
  """the stripped lines of an item's list field (enablement) up to the next field or item"""
  lines = block.split("\n")
  i = lines.index(f"    {field}:")
  out = []
  for line in lines[i + 1:]:
    if not line.startswith(("    - ", "      ")):
      break
    out.append(line.strip())
  return out


def _unquoted(scalar: str) -> str:
  """a YAML scalar as its text: the single quotes YAML needs around a value with ": " in it are not part of the text"""
  return scalar[1:-1].replace("''", "'") if scalar.startswith("'") and scalar.endswith("'") else scalar


def _json_items(node):
  """every item (a dict with "key" and "widget") anywhere in settings_ui.json"""
  if isinstance(node, dict):
    if "key" in node and "widget" in node:
      yield node
    for value in node.values():
      yield from _json_items(value)
  elif isinstance(node, list):
    for value in node:
      yield from _json_items(value)


class TestParamsKeys(unittest.TestCase):
  def setUp(self):
    self.text = _read(PARAMS_KEYS)

  def test_both_declared_once_as_bools_default_off_kept_and_not_backed_up(self):
    # no BACKUP, like the steering torque limit and the dash experiment: a test feature that changes what the comma
    # transmits must never be switched on by a sunnylink restore
    for key in (KEY, FEEL):
      self.assertEqual(1, self.text.count('{"' + key + '",'), key)
      self.assertEqual(1, self.text.count('    {"' + key + '", {PERSISTENT, BOOL, "0"}},\n'), key)

  def test_marked(self):
    i = self.text.index('{"' + KEY + '",')
    comment = self.text[self.text.rindex("}},\n", 0, i):i]  # the comment lines between the previous key and this one
    self.assertIn(f"// {MARKER}", comment)
    self.assertIn("default OFF", comment)
    self.assertLess(i, self.text.index('{"' + FEEL + '",'))

  def test_the_names_are_the_ones_the_rows_and_the_car_start_use(self):
    self.assertEqual((KEY, FEEL), (setting.PARAM, setting.PARAM_TORQUE_FEEL))
    interfaces = _read(os.path.join(OP, "sunnypilot", "selfdrive", "car", "interfaces.py"))
    for key in (KEY, FEEL):
      self.assertIn(f'    "{key}",  # {MARKER}', interfaces)


class TestVehicleYamlItems(unittest.TestCase):
  def setUp(self):
    self.text = _read(VEHICLE_YAML)
    self.items = _yaml_items(_yaml_section(self.text, "toyota"))
    self.blocks = dict(self.items)

  def test_both_items_once_at_the_end_of_the_toyota_section(self):
    for key in (KEY, FEEL):
      self.assertEqual(1, self.text.count(f"- key: {key}\n"), key)
    # HL-FEAT(weather-caution), changed on purpose: the row before them is now Weather Caution's own second row
    # HL-FEAT(angle-limit), changed on purpose: and the row after them is this feature's own force limit; HL-FEAT(wheel-limit): then
    # its wheel limit
    self.assertEqual(["WeatherCaution", "WeatherCautionRoad", KEY, FEEL, "ToyotaAngleSteeringForce", "ToyotaAngleSteeringWheel"],
                     [k for k, _ in self.items][-6:])

  def test_toggles_that_need_a_car_restart(self):
    for key, title in ((KEY, "Angle Steering"), (FEEL, "Torque-Like Feel")):
      fields = _yaml_fields(self.blocks[key])
      self.assertEqual(["widget", "needs_onroad_cycle", "title", "description", "enablement"], list(fields), key)
      self.assertEqual(("toggle", "true", title), (fields["widget"], fields["needs_onroad_cycle"], fields["title"]), key)

  def test_editable_only_with_the_car_off_and_the_sub_setting_only_with_the_switch_on(self):
    tss2 = ["- type: capability", "field: toyota_tss2", "equals: true"]
    self.assertEqual(["- $ref: '#/macros/offroad'", *tss2], _yaml_list(self.blocks[KEY], "enablement"))
    self.assertEqual(["- $ref: '#/macros/offroad'", *tss2, "- type: param", f"key: {KEY}", "equals: true"],
                     _yaml_list(self.blocks[FEEL], "enablement"))

  def test_the_texts_are_the_rows_texts(self):
    self.assertEqual(setting.DESCRIPTION, _unquoted(_yaml_fields(self.blocks[KEY])["description"]))
    self.assertEqual(setting.DESCRIPTION_TORQUE_FEEL, _unquoted(_yaml_fields(self.blocks[FEEL])["description"]))
    self.assertEqual((setting.TITLE, setting.TITLE_TORQUE_FEEL), (_yaml_fields(self.blocks[KEY])["title"], _yaml_fields(self.blocks[FEEL])["title"]))

  def test_marked(self):
    for key in (KEY, FEEL):
      self.assertIn(f"# {MARKER}", self.blocks[key], key)


class TestCompiledSettingsJson(unittest.TestCase):
  def setUp(self):
    self.schema = json.loads(_read(SETTINGS_JSON))
    self.toyota = self.schema["vehicle_settings"]["toyota"]["items"]
    self.keys = [item["key"] for item in self.toyota]

  def test_one_holder_each_at_the_end_of_the_toyota_list(self):
    for key in (KEY, FEEL):
      self.assertEqual(1, len([item for item in _json_items(self.schema) if item["key"] == key]), key)
    # HL-FEAT(weather-caution), changed on purpose: the row before them is now Weather Caution's own second row
    # HL-FEAT(angle-limit), changed on purpose: and the row after them is this feature's own force limit; HL-FEAT(wheel-limit): then
    # its wheel limit
    self.assertEqual(["WeatherCaution", "WeatherCautionRoad", KEY, FEEL, "ToyotaAngleSteeringForce", "ToyotaAngleSteeringWheel"], self.keys[-6:])

  def test_compiled_items_fields_and_key_order(self):
    for key in (KEY, FEEL):
      item = self.toyota[self.keys.index(key)]
      self.assertEqual(EXPECTED[key], item, key)
      self.assertEqual(list(EXPECTED[key]), list(item), key)
      self.assertIs(item["needs_onroad_cycle"], True, key)

  def test_enablement_is_the_newest_latched_switchs_without_the_gas_and_brake_rules(self):
    # "No Brake Tap After Gas" is latched at car start too; this switch steers, so it does not ask for openpilot gas and brake
    newest = self.toyota[self.keys.index("ToyotaGasReleaseNoBrake")]["enablement"]
    self.assertEqual([OFFROAD, TSS2], [rule for rule in newest if rule in (OFFROAD, TSS2)])
    self.assertEqual([OFFROAD, TSS2], self.toyota[self.keys.index(KEY)]["enablement"])

  def test_the_web_can_write_both(self):
    blocked: set[str] = set()
    for node in ast.walk(_tree(SUNNYLINKD)):
      if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "BLOCKED_PARAMS" for t in node.targets):
        blocked = {e.value for e in node.value.elts if isinstance(e, ast.Constant)}
    self.assertTrue(blocked, "could not parse BLOCKED_PARAMS from sunnylinkd.py")
    self.assertEqual(set(), blocked & {KEY, FEEL})
    self.assertIn("OnroadCycleRequested", blocked)   # needs_onroad_cycle only badges the item: the web cannot start a cycle


class TestSettingTexts(unittest.TestCase):
  def test_row_value_says_what_is_stored_and_whether_the_car_runs_on_it(self):
    self.assertEqual("off", setting.row_value(False, False))
    self.assertEqual("on", setting.row_value(True, True))
    self.assertEqual("on at next start", setting.row_value(True, False))    # switched on since, or the first start after an update
    self.assertEqual("off at next start", setting.row_value(False, True))

  def test_the_sub_settings_row_only_promises_a_change_while_the_switch_is_on(self):
    for stored in (False, True):
      for latched in (False, True):
        self.assertEqual(setting.row_value(stored, latched), setting.sub_row_value(stored, latched, True))
        self.assertEqual("on" if stored else "off", setting.sub_row_value(stored, latched, False))

  def test_screen_texts_are_short(self):
    # the owner's rule for the screen: one line, a few words; the explanation is the description (a long press)
    for title in (setting.ROW_TITLE, setting.ROW_TITLE_TORQUE_FEEL):
      lines = title.split("\n")
      self.assertLessEqual(len(lines), 2, title)
      self.assertTrue(all(len(line) <= 11 for line in lines), title)   # "home tunnel", the longest line already on the page
      self.assertEqual(title, title.lower())
    for switch_on in (False, True):
      for latched in (False, True):
        self.assertLessEqual(len(setting.row_value(switch_on, latched)), 17)

  def test_descriptions_say_when_a_change_applies(self):
    self.assertEqual("Steer by wheel-angle commands instead of steering force. Test feature. Applies at the next start.", setting.DESCRIPTION)
    self.assertEqual("With Angle Steering: the assist stays on under your hand, like today. Off: it fades at a firm push. " +
                     "Applies at the next start.", setting.DESCRIPTION_TORQUE_FEEL)

  def test_setting_module_is_pure(self):
    tree = _tree(os.path.join(PKG, "setting.py"))
    self.assertEqual([], [n for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom))])


class TestMiciPageSource(unittest.TestCase):
  def setUp(self):
    self.src = _read(PAGE)
    self.page = _tree(PAGE)

  def test_page_parses_and_the_rows_are_the_switches_themselves(self):
    self.assertEqual(["BigParamControl"], [ast.unparse(b) for b in _class(self.page, "SwitchRow").bases])
    self.assertEqual("super().__init__(title, param, description=description)", ast.unparse(_method(_class(self.page, "SwitchRow"), "__init__").body[0]))
    self.assertIn("super().__init__(setting.ROW_TITLE, setting.PARAM, setting.DESCRIPTION)", self.src)
    self.assertIn("super().__init__(setting.ROW_TITLE_TORQUE_FEEL, setting.PARAM_TORQUE_FEEL, setting.DESCRIPTION_TORQUE_FEEL)", self.src)
    for name in ("AngleSteerRow", "TorqueFeelRow"):
      self.assertEqual(["SwitchRow"], [ast.unparse(b) for b in _class(self.page, name).bases], name)

  def test_the_sub_setting_takes_a_tap_only_while_the_switch_is_on(self):
    init = ast.unparse(_method(_class(self.page, "TorqueFeelRow"), "__init__"))
    self.assertIn("self._angle_on = self.params.get_bool(setting.PARAM)", init)
    self.assertIn("self.set_enabled(lambda: self._angle_on)", init)
    refresh = ast.unparse(_method(_class(self.page, "TorqueFeelRow"), "refresh"))
    self.assertIn("super().refresh()", refresh)
    self.assertIn("self._angle_on = self.params.get_bool(setting.PARAM)", refresh)
    self.assertEqual(0, ast.unparse(_class(self.page, "AngleSteerRow")).count("set_enabled"))  # the switch itself is always there

  def test_params_are_read_once_a_second_not_per_frame(self):
    update = _method(_class(self.page, "SwitchRow"), "_update_state")
    gate = next(s for s in update.body if isinstance(s, ast.If))
    self.assertEqual("now - self._last_refresh > REFRESH_S", ast.unparse(gate.test))
    self.assertEqual(["self._last_refresh = now", "self.refresh()", "self._last_latched = self._latched()"], [ast.unparse(s) for s in gate.body])
    outside = "\n".join(ast.unparse(s) for s in update.body if s is not gate)
    for word in ("get_bool", "params", "refresh(", "_latched()"):
      self.assertNotIn(word, outside)
    self.assertIn("REFRESH_S = 1.0\n", self.src)

  def test_the_value_line_comes_from_the_pure_module_and_the_last_start(self):
    switch_row, sub_row = _class(self.page, "SwitchRow"), _class(self.page, "TorqueFeelRow")
    self.assertIn("value = self._value()", ast.unparse(_method(switch_row, "_update_state")))
    self.assertEqual("return setting.row_value(self._checked, self._last_latched)", ast.unparse(_method(switch_row, "_value").body[0]))
    self.assertEqual("return setting.sub_row_value(self._checked, self._last_latched, self._angle_on)", ast.unparse(_method(sub_row, "_value").body[0]))
    self.assertEqual("return angle_steer_by_switch(ui_state.CP, ui_state.CP_SP)", ast.unparse(_method(_class(self.page, "AngleSteerRow"), "_latched").body[0]))
    self.assertEqual("return angle_steer_by_switch(ui_state.CP, ui_state.CP_SP) and torque_feel_latched(ui_state.CP_SP)",
                     ast.unparse(_method(_class(self.page, "TorqueFeelRow"), "_latched").body[0]))

  def test_page_writes_nothing_itself_and_requests_no_cycle(self):
    # the one write is BigParamControl's own, of the row's key, on a tap
    for node in ast.walk(self.page):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in ("put", "put_bool", "put_nonblocking", "remove"):
        self.fail(f"a direct params write: {ast.unparse(node)}")
    self.assertNotIn("OnroadCycleRequested", self.src)

  def test_row_factories(self):
    for name, row in (("angle_steer_row_mici", "AngleSteerRow"), ("torque_feel_row_mici", "TorqueFeelRow")):
      fn = next(n for n in self.page.body if isinstance(n, ast.FunctionDef) and n.name == name)
      self.assertEqual(f"return {row}()", ast.unparse(fn.body[-1]), name)


class TestSettingsPy(unittest.TestCase):
  def setUp(self):
    self.src = _read(SETTINGS_PY)
    init = _method(_class(_tree(SETTINGS_PY), "SettingsLayoutSP"), "__init__")
    self.stmts = [ast.unparse(s) for s in init.body]

  def test_rows_enter_after_the_home_tunnel_row_through_add_widget(self):
    i = self.stmts.index("sc.add_widget(home_tunnel_row_mici())")
    self.assertEqual(["sc._items.insert(3, sc._items.pop())", "sc.add_widget(angle_steer_row_mici())", "sc._items.insert(4, sc._items.pop())",
                      "sc.add_widget(torque_feel_row_mici())", "sc._items.insert(5, sc._items.pop())"], self.stmts[i + 1:i + 6])
    # HL-FEAT(angle-limit), changed on purpose: its row's factory is imported on the same line
    rows = "angle_limit_row_mici, angle_steer_row_mici, torque_feel_row_mici"
    self.assertIn(f"from openpilot.sunnypilot.angle_steer.page_mici import {rows}  # {MARKER}", self.src)

  def test_the_rows_before_them_keep_their_places(self):
    i = self.stmts.index("sc = device_panel._scroller")
    self.assertEqual(["sc.add_widget(log_archive_row_mici())", "sc._items.insert(1, sc._items.pop())", "sc.add_widget(torque_cap_row_mici())",
                      "sc._items.insert(2, sc._items.pop())", "sc.add_widget(home_tunnel_row_mici())", "sc._items.insert(3, sc._items.pop())"],
                     self.stmts[i + 1:i + 7])

  def test_never_a_bare_insert_of_a_row(self):
    # add_widget wraps the row's touch-valid callback with the scroller's; a bare insert would let it fire during a scroll
    for stmt in self.stmts:
      if ".insert(" in stmt:
        self.assertNotIn("_row_mici", stmt)


class TestMarkers(unittest.TestCase):
  def test_every_touched_file_carries_the_marker(self):
    for path in (*TOUCHED, *NEW, os.path.abspath(__file__)):
      self.assertIn(MARKER, _read(path), path)

  def test_new_files_name_the_feature_in_their_docstring(self):
    for path in NEW:
      self.assertIn(MARKER, ast.get_docstring(_tree(path)) or "", path)

  def test_new_files_are_ascii(self):
    tests = [os.path.join(OP, "sunnypilot", "angle_steer", "tests", "test_angle_steer_settings.py"),
             os.path.join(OP, "sunnypilot", "selfdrive", "car", "tests", "test_angle_steer_guard.py"),
             os.path.join(OP, "sunnypilot", "selfdrive", "car", "tests", "test_steer_mode_learned.py"),
             os.path.join(OP, "sunnypilot", "selfdrive", "controls", "lib", "tests", "test_angle_steer_selection.py"),
             os.path.join(OP, "selfdrive", "ui", "sunnypilot", "tests", "test_angle_steer_torque_settings.py")]
    for path in (*NEW, *tests):
      self.assertTrue(_read(path).isascii(), path)

  def test_the_lines_this_feature_added_to_other_files_are_ascii(self):
    for path in TOUCHED:
      for line in _read(path).splitlines():
        if MARKER in line:
          self.assertTrue(line.isascii(), (path, line))


if __name__ == "__main__":
  unittest.main()
