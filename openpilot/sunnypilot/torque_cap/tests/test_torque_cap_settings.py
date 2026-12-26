"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(torque-cap): the steering torque limit setting where the driver sets it (plan 2.1, 3): the sunnylink item in vehicle.yaml and
the committed settings_ui.json, and the comma 4 (mici) row's pure helpers (setting.py) through FakeParams. page_mici.py and
settings.py import raylib, which neither the Mac nor the device gate shim can load, so their wiring is checked as SOURCE (ast and
text), like log_archive/tests/test_wiring.py. Stdlib + the pure modules only: no Params, no raylib, no PyYAML (not on the device).
unittest.TestCase, instance setUp only. The fresh compile equals the committed JSON in sunnylink/tests/test_compile_settings_ui.py
(Mac only: it takes pytest fixtures and needs PyYAML).
"""
import ast
import json
import os
import re
import unittest

from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_BASE, TORQUE_CAP_MAX, TORQUE_CAP_STEP, TORQUE_CAP_VALIDATED, torque_cap_code
from openpilot.sunnypilot.torque_cap import setting

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "torque_cap")
PAGE = os.path.join(PKG, "page_mici.py")
SETTING = os.path.join(PKG, "setting.py")
VEHICLE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
SUNNYLINKD = os.path.join(OP, "sunnypilot", "sunnylink", "athena", "sunnylinkd.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")

MARKER = "HL-FEAT(torque-cap)"
PARAM = "ToyotaSteerTorqueMax"
BRAKE_HOLD = "ToyotaStandstillBrakeHold"
TITLE = "Steering Torque Limit"
ENABLEMENT = [{"type": "capability", "field": "toyota_tss2", "equals": True}]
# the compiled item, in compile_settings_ui.py's key order (_ITEM_KEY_ORDER): any other field or order means a hand edit
EXPECTED_ITEM = {
  "key": PARAM,
  "widget": "option",
  "needs_onroad_cycle": True,
  "requires_attestation": True,
  "title": TITLE,
  "description": setting.DESCRIPTION,
  "min": TORQUE_CAP_BASE,
  "max": TORQUE_CAP_MAX,
  "step": TORQUE_CAP_STEP,
  "enablement": ENABLEMENT,
}
UNTESTED_RE = re.compile(r"\bValues above (\d+) are untested\.")


def _read(path: str) -> str:
  with open(path, encoding="utf-8") as f:
    return f.read()


def _tree(path: str) -> ast.Module:
  return ast.parse(_read(path))


def _src(node: ast.AST) -> str:
  return ast.unparse(node)


def _class(tree: ast.AST, name: str) -> ast.ClassDef:
  return next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == name)


def _method(cls: ast.ClassDef, name: str) -> ast.FunctionDef:
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _enclosing_functions(tree: ast.AST) -> dict:
  """node -> the name of the innermost function that holds it"""
  out = {}

  def visit(node, fn):
    for child in ast.iter_child_nodes(node):
      name = child.name if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)) else fn
      out[child] = name
      visit(child, name)
  visit(tree, None)
  return out


def _calls_to(tree: ast.AST, dotted: str) -> list[ast.Call]:
  return [n for n in ast.walk(tree) if isinstance(n, ast.Call) and _src(n.func) == dotted]


def _yaml_section(text: str, section_id: str) -> str:
  start = text.index(f"\n- id: {section_id}\n")
  nxt = text.find("\n- id: ", start + 1)
  return text[start:nxt if nxt != -1 else len(text)]


def _yaml_items(section: str) -> list[tuple[str, str]]:
  """(key, block) for every item of a section, in file order (stdlib only)"""
  parts = re.split(r"\n  - key: ", section)
  return [(p.split("\n", 1)[0].strip(), p) for p in parts[1:]]


def _yaml_fields(block: str) -> dict[str, str]:
  """An item's own scalar fields (4-space keys). A plain scalar's continuation lines (deeper indent) fold into it with single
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
  """the stripped lines of an item's list field (enablement, visibility) up to the next field"""
  lines = block.split("\n")
  i = lines.index(f"    {field}:")
  out = []
  for line in lines[i + 1:]:
    if not line.startswith(("    - ", "      ")):
      break
    out.append(line.strip())
  return out


def _json_items(node):
  """every item (a dict with "key" and "widget") anywhere in settings_ui.json"""
  if isinstance(node, dict):
    if isinstance(node.get("key"), str) and "widget" in node:
      yield node
    for v in node.values():
      yield from _json_items(v)
  elif isinstance(node, list):
    for v in node:
      yield from _json_items(v)


class FakeParams:
  """In-memory Params with the real signatures (common/params.py): get(key, block=False, return_default=False),
  get_bool(key, block=False), put(key, dat, block=False), put_bool(key, val, block=False), remove(key). It records every write,
  and like the real put it refuses anything but a plain int for an INT key (PYTHON_2_CPP has only (int, INT))."""

  INT_KEYS = (PARAM,)

  def __init__(self, values=None, defaults=None):
    self._d = dict(values or {})
    self._defaults = dict(defaults or {})
    self.writes: list[tuple] = []

  def get(self, key, block=False, return_default=False):
    if key in self._d:
      return self._d[key]
    return self._defaults.get(key) if return_default else None

  def get_bool(self, key, block=False):
    return bool(self._d.get(key, False))

  def put(self, key, dat, block=False):
    if key in self.INT_KEYS and type(dat) is not int:
      raise TypeError(f"Type mismatch while writing param {key}: {type(dat)}")
    self.writes.append(("put", key, dat, block))
    self._d[key] = dat

  def put_bool(self, key, val, block=False):
    self.writes.append(("put_bool", key, val, block))
    self._d[key] = bool(val)

  def remove(self, key):
    self.writes.append(("remove", key, None, False))
    self._d.pop(key, None)


class RaisingParams(FakeParams):
  def get(self, key, block=False, return_default=False):
    raise RuntimeError(f"unknown key {key}")


class TestVehicleYamlItem(unittest.TestCase):
  def setUp(self):
    self.text = _read(VEHICLE_YAML)
    self.items = _yaml_items(_yaml_section(self.text, "toyota"))
    self.block = dict(self.items)[PARAM]

  def test_one_item_right_after_brake_hold_in_the_toyota_section(self):
    self.assertEqual(self.text.count(f"- key: {PARAM}\n"), 1)
    keys = [k for k, _ in self.items]
    self.assertEqual(keys.index(PARAM), keys.index(BRAKE_HOLD) + 1)
    self.assertEqual(keys.index("StopAssistLights") + 1, keys.index("StopAssistLightsOffsetFt"))   # the pair stays together

  def test_option_fields_attestation_and_restart_badge(self):
    fields = _yaml_fields(self.block)
    self.assertEqual(list(fields), ["widget", "needs_onroad_cycle", "requires_attestation", "title", "description", "min", "max", "step",
                                    "enablement"])
    self.assertEqual(fields["widget"], "option")
    self.assertEqual((fields["min"], fields["max"], fields["step"]), (str(TORQUE_CAP_BASE), str(TORQUE_CAP_MAX), str(TORQUE_CAP_STEP)))
    self.assertEqual((fields["min"], fields["max"], fields["step"]), ("1500", "3800", "50"))
    self.assertEqual(fields["requires_attestation"], "true")   # item-level: a per-write confirmation on the web
    self.assertEqual(fields["needs_onroad_cycle"], "true")
    self.assertEqual(fields["title"], TITLE)

  def test_enablement_is_the_tss2_capability_only(self):
    self.assertEqual(_yaml_list(self.block, "enablement"), ["- type: capability", "field: toyota_tss2", "equals: true"])
    self.assertNotIn("$ref", self.block)          # no offroad or not_engaged macro: it must stay writable onroad
    self.assertNotIn("    visibility:", self.block)

  def test_description_number_is_the_validated_constant(self):
    description = _yaml_fields(self.block)["description"]
    found = UNTESTED_RE.findall(description)
    self.assertEqual(len(found), 1, description)
    self.assertEqual(int(found[0]), TORQUE_CAP_VALIDATED)
    self.assertTrue(description.startswith(f"{TORQUE_CAP_BASE} = today's limit (default). "), description)
    self.assertEqual(description, setting.DESCRIPTION)   # the mici row's long-press text says the same
    self.assertIn(MARKER, self.block)


class TestCompiledSettingsJson(unittest.TestCase):
  def setUp(self):
    self.schema = json.loads(_read(SETTINGS_JSON))
    self.toyota = self.schema["vehicle_settings"]["toyota"]["items"]

  def test_one_holder_right_after_brake_hold(self):
    holders = [item for item in _json_items(self.schema) if item["key"] == PARAM]
    self.assertEqual(len(holders), 1)
    keys = [item["key"] for item in self.toyota]
    self.assertEqual(keys.index(PARAM), keys.index(BRAKE_HOLD) + 1)

  def test_compiled_item_fields_and_key_order(self):
    item = self.toyota[[i["key"] for i in self.toyota].index(PARAM)]
    self.assertEqual(item, EXPECTED_ITEM)
    self.assertEqual(list(item), list(EXPECTED_ITEM))
    for field in ("min", "max", "step"):
      self.assertIs(type(item[field]), int, field)
    for flag in ("needs_onroad_cycle", "requires_attestation"):
      self.assertIs(item[flag], True, flag)

  def test_compiled_description_number_is_the_validated_constant(self):
    item = self.toyota[[i["key"] for i in self.toyota].index(PARAM)]
    found = UNTESTED_RE.findall(item["description"])
    self.assertEqual([int(n) for n in found], [TORQUE_CAP_VALIDATED])

  def test_web_can_write_it_but_cannot_request_a_cycle(self):
    blocked: set[str] = set()
    for node in ast.walk(_tree(SUNNYLINKD)):
      if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "BLOCKED_PARAMS" for t in node.targets):
        blocked = {e.value for e in node.value.elts if isinstance(e, ast.Constant)}
    self.assertTrue(blocked, "could not parse BLOCKED_PARAMS from sunnylinkd.py")
    self.assertNotIn(PARAM, blocked)
    self.assertIn("OnroadCycleRequested", blocked)   # needs_onroad_cycle only badges the item: the web cannot start a cycle

  def test_key_declared_int_with_default_1500_and_no_backup(self):
    text = _read(PARAMS_KEYS)
    self.assertEqual(text.count('{"' + PARAM + '",'), 1)
    self.assertIn('{"' + PARAM + '", {PERSISTENT, INT, "' + str(TORQUE_CAP_BASE) + '"}},', text)
    self.assertEqual(TORQUE_CAP_BASE, 1500)


class TestMiciOptions(unittest.TestCase):
  def setUp(self):
    self.params = FakeParams(defaults={PARAM: TORQUE_CAP_BASE})

  def test_option_list_is_1500_to_3800_in_steps_of_50(self):
    self.assertEqual(setting.OPTIONS, tuple(range(1500, 3801, 50)))
    self.assertEqual(len(setting.OPTIONS), 47)
    self.assertEqual(setting.PARAM, PARAM)
    self.assertEqual(torque_cap_code(setting.OPTIONS[0]), 0)
    for idx, value in enumerate(setting.OPTIONS[1:], start=1):
      self.assertEqual(torque_cap_code(value), idx, value)   # OPTIONS[code] is the value the car start latches

  def test_status_and_row_texts(self):
    self.assertEqual(setting.status_text(TORQUE_CAP_BASE), "default")
    self.assertEqual(setting.row_value(TORQUE_CAP_BASE), "1500, default")
    self.assertEqual(setting.status_text(None), "")
    for value in setting.OPTIONS[1:]:
      untested = value > TORQUE_CAP_VALIDATED
      self.assertEqual(setting.status_text(value), "untested" if untested else "", value)
      self.assertEqual(setting.row_value(value), f"{value}, untested" if untested else str(value))
    above = TORQUE_CAP_VALIDATED + TORQUE_CAP_STEP
    self.assertEqual(setting.row_value(above), f"{above}, untested")
    self.assertEqual(setting.row_value(TORQUE_CAP_MAX), "3800, untested")

  def test_read_shows_what_the_car_start_would_latch(self):
    self.assertEqual(setting.read_value(self.params), 1500)                 # missing: the params_keys.h default
    self.assertEqual(setting.read_value(FakeParams()), 1500)               # missing, no default
    self.assertEqual(setting.read_value(RaisingParams()), 1500)            # an unreadable key never breaks the screen
    for stored, shown in ((2100, 2100), (1550, 1550), (3800, 3800), ("2100", 2100), (b"2100", 2100), (2125, 1500), (3850, 1500),
                          (1450, 1500), (0, 1500), (-2100, 1500), ("x", 1500), ("", 1500), (True, 1500), (2100.0, 1500),
                          ("\u00b2", 1500), ("\uff12\uff11\uff10\uff10", 1500)):  # non-ASCII digits: a superscript two, a full-width 2100
      self.assertEqual(setting.read_value(FakeParams({PARAM: stored})), shown, stored)
      self.assertEqual(shown, TORQUE_CAP_BASE + torque_cap_code(stored) * TORQUE_CAP_STEP, stored)

  def test_setter_writes_a_plain_int_to_its_key_only(self):
    for value in setting.OPTIONS:
      params = FakeParams(defaults={PARAM: TORQUE_CAP_BASE})
      self.assertIs(setting.write_value(params, value), True)
      self.assertEqual(params.writes, [("put", PARAM, value, True)])
      self.assertIs(type(params.writes[0][2]), int)
      self.assertEqual(setting.read_value(params), value)
      self.assertEqual(setting.OPTIONS.index(setting.read_value(params)), torque_cap_code(value))

  def test_setter_never_writes_onroad_cycle_requested(self):
    for value in (*setting.OPTIONS, 1525, None):
      setting.write_value(self.params, value)
    self.assertEqual({key for _, key, _, _ in self.params.writes}, {PARAM})
    self.assertEqual({op for op, _, _, _ in self.params.writes}, {"put"})
    self.assertIsNone(self.params.get("OnroadCycleRequested"))

  def test_setter_refuses_anything_but_an_option(self):
    for value in (1450, 1525, 2125, 3850, 0, None, "2100", True, 2100.5):
      self.assertIs(setting.write_value(self.params, value), False, value)
    self.assertEqual(self.params.writes, [])
    self.assertEqual(setting.read_value(self.params), 1500)


class TestMiciPageSource(unittest.TestCase):
  def setUp(self):
    self.page = _tree(PAGE)
    self.functions = _enclosing_functions(self.page)

  def _handed_over(self):
    """(class, the default of its `rules` argument) for the two widgets that take the setting module they edit"""
    out = []
    for name in ("TorqueCapScroller", "TorqueCapPicker"):
      init = _method(_class(self.page, name), "__init__")
      self.assertEqual([a.arg for a in init.args.args], ["self", "change_callback", "rules"])
      out.append((name, _src(init.args.defaults[-1])))
    self.assertIn("self._picker = TorqueCapPicker(self.refresh)", _read(PAGE))   # this row keeps the default: its own module
    return out

  def test_row_enters_after_the_log_archive_row_through_add_widget(self):
    init = _method(_class(_tree(SETTINGS_PY), "SettingsLayoutSP"), "__init__")
    stmts = [_src(s) for s in init.body]
    i = stmts.index("sc.add_widget(log_archive_row_mici())")
    self.assertEqual(stmts[i + 1:i + 4], ["sc._items.insert(1, sc._items.pop())", "sc.add_widget(torque_cap_row_mici())",
                                          "sc._items.insert(2, sc._items.pop())"])
    self.assertIn(f"from openpilot.sunnypilot.torque_cap.page_mici import torque_cap_row_mici  # {MARKER}", _read(SETTINGS_PY))

  def test_page_writes_only_through_the_setter_when_a_value_locks(self):
    writes = _calls_to(self.page, "self._setting.write_value")  # HL-FEAT(angle-limit): the module the picker was handed
    self.assertEqual(self._handed_over(), [("TorqueCapScroller", "setting"), ("TorqueCapPicker", "setting")])
    self.assertEqual([self.functions[c] for c in writes], ["_lock"])
    self.assertEqual(_src(writes[0]), "self._setting.write_value(ui_state.params, self._options[self._locked_idx])")
    for node in ast.walk(self.page):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in ("put", "put_bool", "put_nonblocking",
                                                                                                    "remove"):
        self.fail(f"a direct params write: {_src(node)}")
    text = _read(PAGE)
    self.assertNotIn("OnroadCycleRequested", text)
    self.assertNotIn("restart_needed_callback", text)

  def test_page_reads_only_on_open_or_after_a_write(self):
    reads = _calls_to(self.page, "setting.read_value") + _calls_to(self.page, "self._setting.read_value")
    self.assertEqual(sorted(self.functions[c] for c in reads), ["refresh", "show_event"])
    for node in ast.walk(self.page):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in ("get", "get_bool"):
        self.assertNotIn("params", _src(node.func), _src(node))
    scroller = _class(self.page, "TorqueCapScroller")
    self.assertIn("self._options = list(self._setting.OPTIONS)", _src(_method(scroller, "show_event")))
    for name in ("_update_state", "_render"):
      self.assertNotIn("read_value", _src(_method(scroller, name)), name)
    self.assertIn("self.refresh()", _src(_method(_class(self.page, "TorqueCapRow"), "show_event")))

  def test_markers_and_no_raylib_in_tests(self):
    for path in (PAGE, SETTING, os.path.join(PKG, "__init__.py"), os.path.abspath(__file__)):
      self.assertIn(MARKER, ast.get_docstring(_tree(path)) or "", path)
    self.assertGreaterEqual(_read(SETTINGS_PY).count(MARKER), 2)
    tests_dir = os.path.dirname(os.path.abspath(__file__))
    for name in sorted(os.listdir(tests_dir)):
      if name.startswith("test_") and name.endswith(".py"):
        tree = _tree(os.path.join(tests_dir, name))
        mods = [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
        mods += [n.module or "" for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
        for mod in mods:
          self.assertNotIn(mod.split(".")[0], ("pyray", "raylib", "raylib_nb"), name)
          self.assertNotEqual(mod, "openpilot.sunnypilot.torque_cap.page_mici", name)


if __name__ == "__main__":
  unittest.main()
