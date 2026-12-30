"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): source contracts and wiring of the log archive (plan 4.4). The UI files import raylib_nb, which neither the
Mac nor the on-device gate shim can load, so they are checked as SOURCE (ast and text, like
selfdrive/ui/sunnypilot/mici/onroad/tests/test_blind_spot_hold.py); the config files (params_keys.h, sunnylinkd.py,
process_config.py, device.yaml, settings_ui.json) are read as text or JSON; the state schema runs the pure rules.build_state().
Stdlib + the pure fork modules only: no Params, no messaging, no raylib, no PyYAML.
"""
import ast
import json
import os
import re
import unittest

from openpilot.sunnypilot.log_archive import rules
from openpilot.sunnypilot.log_archive.rules import Code, Inputs, Memory, Phase, Reason

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "log_archive")
PAGE = os.path.join(PKG, "page_mici.py")
OVERLAY = os.path.join(PKG, "overlay_mici.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
SUNNYLINKD = os.path.join(OP, "sunnypilot", "sunnylink", "athena", "params_guard.py")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")
SELFDRIVED = os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")
DEVICE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "device.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
UI_STATE_SP = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "ui_state.py")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
HOME_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "home.py")
ROAD_VIEW = os.path.join(OP, "selfdrive", "ui", "mici", "onroad", "augmented_road_view.py")

MARKER = "HL-FEAT(log-archive)"
# IncludeVideo: HL-FEAT(log-archive-video)
SWITCHES = ("LogArchiveEnabled", "LogArchiveIncludeQcamera", "LogArchiveIncludeVideo", "LogArchiveDeleteAfterUpload")
BLOCKED = ("LogArchiveDestination", "LogArchivePublicKey", "LogArchiveStats", "LogArchiveState", "LogArchiveRequest")
# plan 2.2 with DECISIONS (2026-12-12): the low-res clip is included by default
PARAM_LINES = {
  "LogArchiveEnabled": '{"LogArchiveEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},',
  "LogArchiveIncludeQcamera": '{"LogArchiveIncludeQcamera", {PERSISTENT | BACKUP, BOOL, "1"}},',
  "LogArchiveDeleteAfterUpload": '{"LogArchiveDeleteAfterUpload", {PERSISTENT | BACKUP, BOOL, "0"}},',   # r91: delete after archiving
  "LogArchiveDestination": '{"LogArchiveDestination", {PERSISTENT | DONT_LOG, STRING}},',
  "LogArchivePublicKey": '{"LogArchivePublicKey", {PERSISTENT | DONT_LOG, STRING}},',
  "LogArchiveStats": '{"LogArchiveStats", {PERSISTENT | DONT_LOG, JSON}},',
  "LogArchiveState": '{"LogArchiveState", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},',
  "LogArchiveRequest": '{"LogArchiveRequest", {CLEAR_ON_MANAGER_START | DONT_LOG, STRING}},',
}
PURE_MODULES = ("rules.py", "archiver.py", "transport.py", "status_text.py")
IMPURE_PREFIXES = ("pyray", "raylib", "raylib_nb", "cereal", "openpilot.cereal", "openpilot.common.params", "openpilot.selfdrive",
                   "openpilot.system.ui", "msgq")

HOST = "192.0.2.50"
DEST = f"archive@{HOST}:/"
KNOWN = f"{HOST} ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIAABAgMEBQYHCAkKCwwNDg8QERITFBUWFxgZGhscHR4f\n"
SSID = "hihy-test-ssid-7f3a"   # synthetic: must never reach a param
WALL = 1_765_600_000.0


def _read(path: str) -> str:
  with open(path, encoding="utf-8") as f:
    return f.read()


def _tree(path: str) -> ast.Module:
  return ast.parse(_read(path))


def _class(tree: ast.AST, name: str) -> ast.ClassDef:
  return next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == name)


def _method(cls: ast.ClassDef, name: str) -> ast.FunctionDef:
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _src(node: ast.AST) -> str:
  return ast.unparse(node)


def _parents(tree: ast.AST) -> dict:
  parents = {}
  for node in ast.walk(tree):
    for child in ast.iter_child_nodes(node):
      parents[child] = node
  return parents


def _enclosing_function(node: ast.AST, parents: dict) -> str | None:
  while node in parents:
    node = parents[node]
    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
      return node.name
  return None


def _calls(tree: ast.AST):
  return [n for n in ast.walk(tree) if isinstance(n, ast.Call)]


def _is_params_call(call: ast.Call, names: tuple[str, ...]) -> bool:
  f = call.func
  if not (isinstance(f, ast.Attribute) and f.attr in names):
    return False
  v = f.value
  return (isinstance(v, ast.Attribute) and v.attr in ("params", "_params")) or (isinstance(v, ast.Name) and v.id == "params")


def _bench(**kw) -> Inputs:
  base = {"now": 1000.0, "enabled": True, "destination": DEST, "allowed": (SSID,), "key_present": True, "known_hosts": KNOWN,
          "binaries_ok": True, "device_fresh": True, "started": False, "ignition": False, "network": "wifi", "ssid": SSID,
          "pending_segments": 14, "pending_bytes": 210_000_000, "thermal": "ok"}
  base.update(kw)
  return Inputs(**base)


def _yaml_section(text: str, section_id: str) -> str:
  start = text.index(f"\n- id: {section_id}\n")
  nxt = text.find("\n- id: ", start + 1)
  return text[start:nxt if nxt != -1 else len(text)]


def _yaml_items(section: str) -> dict[str, str]:
  parts = re.split(r"\n  - key: ", section)
  return {p.split("\n", 1)[0].strip(): p for p in parts[1:]}


def _json_holders(node, path=()):
  """(key, path of ids) for every item with a "key" in settings_ui.json"""
  if isinstance(node, dict):
    if isinstance(node.get("key"), str) and "widget" in node:
      yield node["key"], path, node
    here = path + ((node["id"],) if isinstance(node.get("id"), str) else ())
    for v in node.values():
      yield from _json_holders(v, here)
  elif isinstance(node, list):
    for v in node:
      yield from _json_holders(v, path)


class TestParamsDeclared(unittest.TestCase):
  def test_seven_keys_with_flags_types_defaults(self):
    text = _read(PARAMS_KEYS)
    for key, line in PARAM_LINES.items():
      with self.subTest(key=key):
        self.assertEqual(text.count('{"' + key + '",'), 1, f"{key} must be declared exactly once")
        self.assertIn(line, text)

  def test_marker_above_the_block_and_no_networks_key(self):
    lines = _read(PARAMS_KEYS).splitlines()
    first = next(i for i, ln in enumerate(lines) if '{"LogArchiveEnabled"' in ln)
    above = lines[first - 3:first]
    self.assertTrue(above[0].strip().startswith(f"// {MARKER}"), above)
    self.assertTrue(all(ln.strip().startswith("//") for ln in above), above)
    self.assertNotIn("LogArchiveNetworks", "\n".join(lines))   # SSIDs live in files, never in a param (2.2)


class TestStateSchema(unittest.TestCase):
  def _assert_no_ssid(self, state: dict):
    self.assertNotIn("ssid", state)
    self.assertNotIn(SSID, json.dumps(state))

  def test_waiting_not_chosen_state_carries_no_ssid(self):
    inp = _bench(allowed=("other-net",))       # a NON-empty list without the current SSID (core API deviation 4)
    d = rules.decide(inp, Memory())
    self.assertEqual((d.phase, d.reason), (Phase.WAITING, Reason.WIFI_NOT_CHOSEN))
    state = rules.build_state(d.mem, inp, ts=WALL, saved_networks=3)
    self.assertIsNone(state["detail"])
    self.assertEqual(state["networks"], {"allowed": 1, "saved": 3})
    self._assert_no_ssid(state)

  def test_empty_allowed_list_is_off_and_carries_no_ssid(self):
    inp = _bench(allowed=())
    d = rules.decide(inp, Memory())
    self.assertEqual((d.phase, d.reason), (Phase.OFF, Reason.NO_NETWORK))
    state = rules.build_state(d.mem, inp, ts=WALL)
    self.assertIsNone(state["detail"])
    self._assert_no_ssid(state)

  def test_transferring_and_error_states_carry_no_ssid(self):
    inp = _bench()
    d = rules.decide(inp, Memory())
    self.assertTrue(d.probe)
    d = rules.decide(inp, rules.on_probe(d.mem, Code.OK, inp.now))
    self.assertTrue(d.start)
    transfer = rules.transfer_block(WALL, "2026-12-12--10-00-00--0", 1, 14, 0, 210_000_000, 10_000_000)
    state = rules.build_state(d.mem, inp, ts=WALL, transfer=transfer)
    self.assertEqual(state["phase"], Phase.TRANSFERRING)
    self.assertEqual(state["transfer"]["total"], 14)
    self._assert_no_ssid(state)

    mem = rules.on_failure(d.mem, Code.OTHER, inp.now, detail=f"connect from {SSID} failed")
    state = rules.build_state(mem, inp, ts=WALL)
    self.assertEqual(state["phase"], Phase.ERROR)
    self._assert_no_ssid(state)
    mem = rules.on_failure(d.mem, Code.UNREACHABLE, inp.now, detail=HOST)
    state = rules.build_state(mem, inp, ts=WALL)
    self.assertEqual(state["detail"], HOST)
    self._assert_no_ssid(state)


class TestBlockedParams(unittest.TestCase):
  def test_five_keys_blocked_switches_writable(self):
    blocked: set[str] = set()
    for node in ast.walk(_tree(SUNNYLINKD)):
      if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "BLOCKED_PARAMS" for t in node.targets):
        blocked = {e.value for e in node.value.elts if isinstance(e, ast.Constant)}
    self.assertTrue(blocked, "could not parse BLOCKED_PARAMS from params_guard.py")
    for key in BLOCKED:
      with self.subTest(key=key):
        self.assertIn(key, blocked)
    for key in SWITCHES:
      with self.subTest(key=key):
        self.assertNotIn(key, blocked)       # the web page's two switches must stay writable


class TestProcessRegistered(unittest.TestCase):
  def test_log_archived_always_run(self):
    text = _read(PROCESS_CONFIG)
    line = 'PythonProcess("log_archived", "openpilot.sunnypilot.log_archive.log_archived", always_run),'
    self.assertEqual(text.count(line), 1)
    self.assertEqual(text.count('"log_archived"'), 1)
    lines = text.splitlines()
    i = next(k for k, ln in enumerate(lines) if line in ln)
    self.assertIn(MARKER, lines[i - 1])

  def test_log_archived_death_does_not_block_engagement(self):
    # reviewA F2: always_run + never restarted = a dead watcher would block engagement until the next reboot
    lines = _read(SELFDRIVED).splitlines()
    base = [k for k, ln in enumerate(lines) if ln.strip() == "self.ignored_processes = {'mapd', }"]
    add = [k for k, ln in enumerate(lines) if ln.strip() == "self.ignored_processes.add('log_archived')"]
    self.assertEqual((len(base), len(add)), (1, 1))
    self.assertEqual(add[0] - base[0], 3)
    self.assertIn(MARKER, lines[add[0] - 2])
    name = re.search(r'PythonProcess\("(log_archived)"', _read(PROCESS_CONFIG)).group(1)
    self.assertEqual(name, "log_archived")   # the ignored name is the registered process name


class TestDeviceYaml(unittest.TestCase):
  def test_section_order_and_marker(self):
    text = _read(DEVICE_YAML)
    ids = re.findall(r"^- id: (\S+)$", text, re.M)
    i = ids.index("log_archive")
    self.assertEqual(ids[i - 1:i + 2], ["general", "log_archive", "language"])
    above = text[:text.index("\n- id: log_archive\n")].splitlines()[-3:]
    self.assertTrue(above[0].startswith(f"# {MARKER}"), above)
    self.assertTrue(all(ln.startswith("#") for ln in above), above)

  def test_items_blocked_rows_and_enablement(self):
    section = _yaml_section(_read(DEVICE_YAML), "log_archive")
    items = _yaml_items(section)
    self.assertEqual(list(items), [*SWITCHES, "LogArchiveDestination", "LogArchivePublicKey"])
    for key in SWITCHES:
      with self.subTest(key=key):
        self.assertIn("    widget: toggle\n", items[key])
        self.assertNotIn("blocked:", items[key])
    for key in ("LogArchiveDestination", "LogArchivePublicKey"):
      with self.subTest(key=key):
        self.assertIn("    widget: info\n", items[key])
        self.assertIn("    blocked: true\n", items[key])
    self.assertIn("    enablement:\n    - type: param\n      key: LogArchiveEnabled\n      equals: true", items["LogArchiveIncludeQcamera"])
    self.assertRegex(items["LogArchiveIncludeQcamera"], r"Default on\.\s*\n    enablement:")   # DECISIONS: clip on by default
    self.assertRegex(items["LogArchiveEnabled"], r"Default off\.")


class TestSettingsUiJson(unittest.TestCase):
  def test_one_holder_per_key_under_device_log_archive(self):
    holders = list(_json_holders(json.loads(_read(SETTINGS_JSON))))
    for key in (*SWITCHES, "LogArchiveDestination", "LogArchivePublicKey"):
      with self.subTest(key=key):
        found = [p for k, p, _ in holders if k == key]
        self.assertEqual(len(found), 1, found)
        self.assertEqual(found[0][-2:], ("device", "log_archive"))

  def test_widgets_blocked_and_enablement(self):
    items = {k: node for k, p, node in _json_holders(json.loads(_read(SETTINGS_JSON))) if p[-1:] == ("log_archive",)}
    self.assertEqual(items["LogArchiveEnabled"]["widget"], "toggle")
    self.assertEqual(items["LogArchiveIncludeQcamera"]["widget"], "toggle")
    self.assertEqual(items["LogArchiveIncludeQcamera"]["enablement"], [{"type": "param", "key": "LogArchiveEnabled", "equals": True}])
    for key in ("LogArchiveDestination", "LogArchivePublicKey"):
      with self.subTest(key=key):
        self.assertEqual(items[key]["widget"], "info")
        self.assertIs(items[key]["blocked"], True)
    for key in SWITCHES:
      with self.subTest(key=key):
        self.assertNotIn("blocked", items[key])


class TestDeleteSwitch(unittest.TestCase):
  """r91: LogArchiveDeleteAfterUpload ("Delete From Device After Archiving"): declared, writable, offered in sunnylink and on the
  comma four's archive page, nowhere else."""
  KEY = "LogArchiveDeleteAfterUpload"
  TITLE = "Delete From Device After Archiving"

  def test_param_declared_off_by_default_next_to_the_other_switches(self):
    lines = _read(PARAMS_KEYS).splitlines()
    hits = [i for i, ln in enumerate(lines) if '{"' + self.KEY + '",' in ln]
    self.assertEqual(len(hits), 1)
    self.assertEqual(lines[hits[0]].strip(), '{"LogArchiveDeleteAfterUpload", {PERSISTENT | BACKUP, BOOL, "0"}},')
    self.assertIn('{"LogArchiveIncludeQcamera",', lines[hits[0] - 1])
    self.assertIn('{"LogArchiveDestination",', lines[hits[0] + 1])

  def test_daemon_reads_that_key_with_the_qcamera_switch(self):
    from openpilot.sunnypilot.log_archive import log_archived
    self.assertEqual(log_archived.DELETE_KEY, self.KEY)
    body = _src(_method(_class(_tree(os.path.join(PKG, "log_archived.py")), "LogArchiveDaemon"), "_read_pending"))
    self.assertIn("self.params.get_bool(QCAMERA_KEY)", body)
    self.assertIn("self._delete_after = self._read_delete_switch()", body)

  def test_writable_from_sunnylink(self):
    self.assertNotIn('"' + self.KEY + '"', _read(SUNNYLINKD))                 # not in BLOCKED_PARAMS (nor anywhere else there)

  def test_yaml_row(self):
    items = _yaml_items(_yaml_section(_read(DEVICE_YAML), "log_archive"))
    self.assertEqual(list(items).index(self.KEY), 3)                            # after the two video switches, before the info rows
    row = items[self.KEY]
    self.assertIn("    widget: toggle\n", row)
    self.assertIn(f"    title: {self.TITLE}\n", row)
    self.assertNotIn("blocked:", row)
    self.assertIn("    enablement:\n    - type: param\n      key: LogArchiveEnabled\n      equals: true", row)
    self.assertRegex(row, r"Default off\.\s*\n    enablement:")

  def test_json_row_says_what_is_lost(self):
    rows = [(p, node) for k, p, node in _json_holders(json.loads(_read(SETTINGS_JSON))) if k == self.KEY]
    self.assertEqual(len(rows), 1)
    path, node = rows[0]
    self.assertEqual(path[-2:], ("device", "log_archive"))
    self.assertEqual((node["widget"], node["title"]), ("toggle", self.TITLE))
    self.assertEqual(node["enablement"], [{"type": "param", "key": "LogArchiveEnabled", "equals": True}])
    self.assertNotIn("blocked", node)
    text = node["description"]
    for phrase in ("copied to the server", "deleted from the device", "small preview files", "comma connect", "may be missing",
                   "lives only on the server", "Default off."):
      self.assertIn(phrase, text)

  def test_comma_four_page_has_the_toggle(self):
    init = _src(_method(_class(_tree(PAGE), "LogArchivePage"), "__init__"))
    self.assertIn("self._delete_toggle = BigParamControl('delete after archiving', 'LogArchiveDeleteAfterUpload', description=DELETE_DESCRIPTION)",
                  init)
    self.assertIn("self._qcamera_toggle, self._video_toggle, self._delete_toggle, self._destination_btn,", init)
    self.assertIn("self._delete_toggle.refresh()", _src(_method(_class(_tree(PAGE), "LogArchivePage"), "show_event")))
    text = re.search(r'DELETE_DESCRIPTION = \(([^)]*)\)', _read(PAGE)).group(1)
    for phrase in ("deleted from the device", "previews", "comma connect", "only on the server"):
      self.assertIn(phrase, text)

  def test_descriptions_say_what_goes_and_that_uncopied_hd_video_stays(self):   # HL-FEAT(hd-keep), changed on purpose
    rows = [node for k, _, node in _json_holders(json.loads(_read(SETTINGS_JSON))) if k == self.KEY]
    for phrase in ("never copied", "HD video", "low-res video", "that is set now", "Default off."):
      self.assertIn(phrase, rows[0]["description"])
    yaml_text = _yaml_items(_yaml_section(_read(DEVICE_YAML), "log_archive"))[self.KEY].replace("\n      ", " ")
    for phrase in ("never copied", "low-res video", "A segment with HD video stays until that video is copied", "oldest drives first"):
      self.assertIn(phrase, yaml_text)
    page = " ".join(re.search(r'DELETE_DESCRIPTION = \((.*?)\)\n', _read(PAGE), re.S).group(1).replace('"', "").replace("+", "").split())
    for phrase in ("low-res video whose switch is off is deleted too", "HD video not copied yet stays until space runs out"):
      self.assertIn(phrase, page)

  def test_main_takes_the_single_instance_lock_before_the_daemon(self):
    body = _src(next(n for n in _tree(os.path.join(PKG, "log_archived.py")).body if isinstance(n, ast.FunctionDef) and n.name == "main"))
    self.assertIn("acquire_instance_lock(", body)
    self.assertLess(body.index("acquire_instance_lock("), body.index("LogArchiveDaemon("))

  def test_no_row_outside_the_archive_page(self):
    hits = []
    for base in (os.path.join(OP, "selfdrive", "ui"), os.path.join(OP, "system", "ui")):
      for d, _, names in os.walk(base):
        for n in names:
          if n.endswith(".py") and self.KEY in _read(os.path.join(d, n)):
            hits.append(os.path.join(d, n))
    self.assertEqual(hits, [])                                                  # no big-UI (tici / tizi) row


class TestUiStateRead(unittest.TestCase):
  def test_update_params_assigns_the_state_through_the_guarded_helper(self):
    cls = _class(_tree(UI_STATE_SP), "UIStateSP")
    body = _src(_method(cls, "update_params"))
    self.assertIn("self.log_archive_state = self._read_log_archive_state()", body)
    self.assertIn("self.log_archive_state: dict | None = None", _src(_method(cls, "__init__")))

  def test_helper_wraps_the_get_in_try_except(self):
    cls = _class(_tree(UI_STATE_SP), "UIStateSP")
    helper = _method(cls, "_read_log_archive_state")
    tries = [n for n in ast.walk(helper) if isinstance(n, ast.Try)]
    self.assertEqual(len(tries), 1)
    self.assertIn("self.params.get('LogArchiveState')", _src(ast.Module(body=tries[0].body, type_ignores=[])))
    handler = tries[0].handlers[0]
    self.assertEqual(_src(handler.type), "Exception")
    self.assertTrue(any(isinstance(n, ast.Return) and isinstance(n.value, ast.Constant) and n.value.value is None for n in handler.body))
    gets = [c for c in _calls(helper) if _is_params_call(c, ("get",))]
    self.assertTrue(all(any(c is n for n in ast.walk(tries[0])) for c in gets))   # every read sits inside the try


class TestSettingsRow(unittest.TestCase):
  def test_row_enters_through_add_widget_then_moves_to_index_1(self):
    init = _method(_class(_tree(SETTINGS_PY), "SettingsLayoutSP"), "__init__")
    stmts = [_src(s) for s in init.body]
    i = stmts.index("sc = device_panel._scroller")
    self.assertEqual(stmts[i + 1], "sc.add_widget(log_archive_row_mici())")
    self.assertEqual(stmts[i + 2], "sc._items.insert(1, sc._items.pop())")
    for call in _calls(init):    # never a bare insert of the row (it would skip the touch-valid wrapper)
      if isinstance(call.func, ast.Attribute) and call.func.attr == "insert":
        self.assertNotIn("log_archive_row_mici", _src(call))
    self.assertIn("from openpilot.sunnypilot.log_archive.page_mici import log_archive_row_mici", _read(SETTINGS_PY))


class TestOnroadStripWiring(unittest.TestCase):
  def test_import_under_the_sunnypilot_block(self):
    tree = _tree(ROAD_VIEW)
    blocks = [n for n in tree.body if isinstance(n, ast.If) and _src(n.test) == "gui_app.sunnypilot_ui()"]
    imports = [_src(s) for b in blocks for s in b.body if isinstance(s, ast.ImportFrom)]
    self.assertIn("from openpilot.sunnypilot.log_archive.overlay_mici import ArchiveStrip", imports)

  def test_constructed_next_to_the_rail_and_rendered_in_its_branch(self):
    cls = _class(_tree(ROAD_VIEW), "AugmentedRoadView")
    self.assertIn("self._archive_strip = ArchiveStrip() if gui_app.sunnypilot_ui() else None", _src(_method(cls, "__init__")))
    render = _method(cls, "_render")
    branches = [n for n in ast.walk(render) if isinstance(n, ast.If) and _src(n.test) == "self._startup_rail is not None"]
    self.assertEqual(len(branches), 1)
    body = _src(ast.Module(body=branches[0].body, type_ignores=[]))
    self.assertIn("self._startup_rail.render(self._content_rect)", body)
    self.assertIn("self._archive_strip.render(self._content_rect)", body)
    self.assertLess(body.index("self._startup_rail.render"), body.index("self._archive_strip.render"))


class TestStripGates(unittest.TestCase):
  def _render(self) -> ast.FunctionDef:
    return _method(_class(_tree(OVERLAY), "ArchiveStrip"), "_render")

  def _early_return(self, needle: str) -> bool:
    for node in self._render().body:
      if isinstance(node, ast.If) and needle in _src(node.test) and any(isinstance(s, ast.Return) for s in node.body):
        return True
    return False

  def test_alerts_own_the_screen(self):
    self.assertTrue(self._early_return("alertSize != 0"))
    self.assertTrue(self._early_return("not ui_state.started"))

  def test_banner_suppressed_in_the_first_seconds_onroad(self):
    src = _src(self._render())
    self.assertRegex(src, r"banner_on = .*self\._onroad_age\(\) >= BANNER_SUPPRESS_S")
    self.assertIn("time.monotonic() - ui_state.started_time", _src(_method(_class(_tree(OVERLAY), "ArchiveStrip"), "_onroad_age")))

  def test_stopped_phase_draws_nothing(self):
    self.assertTrue(self._early_return("Phase.STOPPED"))
    render = self._render()
    stop_if = next(n for n in render.body if isinstance(n, ast.If) and "Phase.STOPPED" in _src(n.test))
    first_draw = next(n for n in render.body if "_draw_" in _src(n))
    self.assertLess(render.body.index(stop_if), render.body.index(first_draw))

  def test_edges_come_from_the_tracker_every_frame(self):
    upd = _src(_method(_class(_tree(OVERLAY), "ArchiveStrip"), "_update_state"))
    self.assertIn("self._tracker.update(ui_state.log_archive_state, _wall())", upd)


class TestNoBlockingCalls(unittest.TestCase):
  def test_no_subprocess_socket_open_or_block_in_the_ui_modules(self):
    for path in (PAGE, OVERLAY):
      tree = _tree(path)
      with self.subTest(path=os.path.basename(path)):
        names = {a.name for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom)) for a in n.names}
        mods = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
        for bad in ("subprocess", "socket", "threading"):
          self.assertNotIn(bad, names)
          self.assertNotIn(bad, mods)
        self.assertNotIn("transport", names)          # the daemon owns ssh; the page only reads archiver's small files
        for call in _calls(tree):
          self.assertFalse(isinstance(call.func, ast.Name) and call.func.id == "open", _src(call))
          self.assertFalse(any(k.arg == "block" for k in call.keywords), _src(call))
          self.assertNotEqual(_src(call.func), "Params")    # only BigParamControl's own Params (button.py)

  def test_params_writes_only_in_callbacks(self):
    tree = _tree(PAGE)
    parents = _parents(tree)
    writes = [c for c in _calls(tree) if _is_params_call(c, ("put", "put_bool", "remove"))]
    self.assertGreaterEqual(len(writes), 5)
    for call in writes:
      with self.subTest(call=_src(call)):
        self.assertTrue((_enclosing_function(call, parents) or "").startswith("_on_"))
    self.assertNotRegex(_read(OVERLAY), r"params\.(get|put|remove)|Params\(")   # the overlay never touches params

  def test_request_param_only_inside_callbacks(self):
    tree = _tree(PAGE)
    parents = _parents(tree)
    uses = [c for c in _calls(tree) if _is_params_call(c, ("put",)) and c.args and _src(c.args[0]) in ("REQUEST_PARAM", "'LogArchiveRequest'")]
    self.assertEqual(len(uses), 6)    # test, destination saved (test), trust, keygen, forget_host, send over cellular (HL-FEAT(log-archive-cell))
    for call in uses:
      self.assertTrue(_enclosing_function(call, parents).startswith("_on_"))
    self.assertIn('REQUEST_PARAM = "LogArchiveRequest"', _read(PAGE))

  def test_params_reads_only_on_open(self):
    tree = _tree(PAGE)
    parents = _parents(tree)
    reads = [c for c in _calls(tree) if _is_params_call(c, ("get", "get_bool"))]
    self.assertTrue(reads)
    for call in reads:
      with self.subTest(call=_src(call)):
        self.assertEqual(_enclosing_function(call, parents), "show_event")

  def test_file_reads_only_on_open_and_writes_only_on_tap(self):
    tree = _tree(PAGE)
    parents = _parents(tree)
    reads = [c for c in _calls(tree) if isinstance(c.func, ast.Attribute) and _src(c.func.value) == "archiver" and c.func.attr.startswith("read_")]
    writes = [c for c in _calls(tree) if isinstance(c.func, ast.Attribute) and _src(c.func.value) == "archiver" and c.func.attr.startswith("write_")]
    self.assertEqual({c.func.attr for c in reads},
                     {"read_saved_networks", "read_allowed_networks", "read_current_network", "read_public_key"})
    for call in reads:
      self.assertEqual(_enclosing_function(call, parents), "show_event", _src(call))
    self.assertEqual([c.func.attr for c in writes], ["write_allowed_networks"])
    self.assertEqual(_enclosing_function(writes[0], parents), "_on_toggle")

  def test_destination_dialog_accepts_empty_to_clear(self):
    src = _src(_method(_class(_tree(PAGE), "LogArchivePage"), "_on_destination"))
    self.assertIn("minimum_length=0", src)
    self.assertIn("text_validator=lambda t: t == '' or rules.destination_valid(t)", src)
    self.assertIn("auto_return_to_letters='@:/.'", src)
    self.assertTrue(rules.dialog_text_valid(""))
    self.assertTrue(rules.dialog_text_valid(DEST))
    self.assertFalse(rules.dialog_text_valid("-oProxyCommand=x@h:/p"))

  def test_status_text_gets_the_wall_clock(self):
    # the daemon stamps ts with time.time(); rl.get_time() (seconds since the window opened) would make every state look stale
    for path in (PAGE, OVERLAY, HOME_PY):
      with self.subTest(path=os.path.basename(path)):
        src = _read(path)
        self.assertNotRegex(src, r"(page_lines|row_value|pill_text|pill_view|is_stale|\.update)\([^)]*rl\.get_time\(\)")
    self.assertIn("return time.time()  # noqa: TID251", _read(PAGE))
    self.assertIn("return time.time()  # noqa: TID251", _read(OVERLAY))


class TestPureModulesStayPure(unittest.TestCase):
  def test_no_ui_params_or_messaging_imports_at_module_level(self):
    for name in PURE_MODULES:
      tree = _tree(os.path.join(PKG, name))
      with self.subTest(module=name):
        mods = []
        for node in tree.body:
          if isinstance(node, ast.Import):
            mods += [a.name for a in node.names]
          elif isinstance(node, ast.ImportFrom):
            mods.append(node.module or "")
        for mod in mods:
          self.assertFalse(any(mod == p or mod.startswith(p + ".") for p in IMPURE_PREFIXES), mod)

  def test_no_test_module_imports_raylib(self):
    tests_dir = os.path.dirname(os.path.abspath(__file__))
    for name in sorted(os.listdir(tests_dir)):
      if name.startswith("test_") and name.endswith(".py"):
        with self.subTest(module=name):
          tree = _tree(os.path.join(tests_dir, name))
          mods = [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
          mods += [n.module or "" for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
          for mod in mods:
            self.assertFalse(mod.split(".")[0] in ("pyray", "raylib", "raylib_nb"), mod)
            self.assertNotIn(mod, ("openpilot.sunnypilot.log_archive.page_mici", "openpilot.sunnypilot.log_archive.overlay_mici"))


class TestHomePill(unittest.TestCase):
  def test_pill_registered_after_the_egpu_badge(self):
    init = _src(_method(_class(_tree(HOME_PY), "MiciHomeLayoutSP"), "__init__"))
    self.assertIn("self._archive_pill = self._status_bar_layout._child(ArchivePill())", init)
    self.assertIn("children.insert(children.index(self._egpu_badge) + 1, self._archive_pill)", init)
    self.assertLess(init.index("children.insert(slot, self._egpu_badge)"), init.index("self._archive_pill ="))

  def test_hook_sets_the_pill_state(self):
    hook = _method(_class(_tree(HOME_PY), "MiciHomeLayoutSP"), "_set_chestnut_visibility")
    src = _src(hook)
    self.assertIn("text, kind = self._pill_tracker.update(ui_state.log_archive_state, time.time())", src)
    self.assertIn("self._fit_archive_pill(text, kind)", src)

  def test_the_pill_keeps_its_words_as_long_as_any_type_size_fits(self):
    # HL-FEAT(home-tunnel): the full text at every size before the count alone, always with the same colour, and nothing at
    # all rather than a pill under the alerts pill
    fit = _src(_method(_class(_tree(HOME_PY), "MiciHomeLayoutSP"), "_fit_archive_pill"))
    self.assertIn("for candidate in dict.fromkeys((text, pill_short(text))):", fit)
    self.assertIn("for size in PILL_FONTS:", fit)
    self.assertLess(fit.index("for candidate in"), fit.index("for size in"))
    self.assertIn("self._archive_pill.set_state(candidate, kind, size)", fit)
    fits = "if not candidate or self._status_bar_right() <= self._status_bar_limit():"
    self.assertIn(fits, fit)
    self.assertEqual(fit[fit.index(fits) + len(fits):].split()[0], "return")
    self.assertTrue(fit.rstrip().endswith("self._archive_pill.set_state(None)"))

  def test_the_bar_limit_makes_room_for_the_alerts_pill_only_when_it_is_drawn(self):
    cls = _class(_tree(HOME_PY), "MiciHomeLayoutSP")
    limit = _src(_method(cls, "_status_bar_limit"))
    self.assertIn("self._alert_count_callback() > 0", limit)
    self.assertIn("self._alerts_pill.rect.width + HOME_PADDING if shown else 0", limit)
    right = _src(_method(cls, "_status_bar_right"))
    self.assertIn("[w for w in self._status_bar_layout.widgets if w.is_visible]", right)
    self.assertIn("self._pill_tracker = PillTracker()", _src(_method(cls, "__init__")))

  def test_overlay_pill_colours_and_kind(self):
    cls = _class(_tree(OVERLAY), "ArchivePill")
    self.assertIn("{PILL_DONE: _COLOR_READY, PILL_FAILED: _HOME_PILL_FAILED}.get(self._kind, _COLOR_TEXT)", _src(_method(cls, "_render")))
    self.assertEqual(ast.unparse(_method(cls, "set_state").body[0]), "self._kind = kind")   # every call, not only on a new text


class TestTrustAnswer(unittest.TestCase):
  def test_trust_slide_waits_for_the_daemons_answer(self):
    # integrate: the daemon answers a trust request as name "trust" (it probes again at once); the test button must show it
    tree = _tree(PAGE)
    confirmed = _src(_method(_class(tree, "TrustPage"), "_on_trust_confirmed"))
    self.assertIn("self._page.mark_test_sent()", confirmed)
    self.assertLess(confirmed.index("ui_state.params.put(REQUEST_PARAM"), confirmed.index("self._page.mark_test_sent()"))
    self.assertIn("self._test_btn.mark_sent()", _src(_method(_class(tree, "LogArchivePage"), "mark_test_sent")))
    upd = _src(_method(_class(tree, "_TestButton"), "poll"))
    self.assertIn("req.get('name') in (rules.REQUEST_TEST, rules.REQUEST_TRUST)", upd)   # ast.unparse quotes

  def test_answer_watch_runs_while_the_button_is_off_screen(self):
    # reviewB F2: the scroller skips _update_state for an off-screen card, so the page (always rendered) drives the watch
    tree = _tree(PAGE)
    btn = _class(tree, "_TestButton")
    self.assertFalse(any(isinstance(n, ast.FunctionDef) and n.name == "_update_state" for n in btn.body))
    page_upd = _src(_method(_class(tree, "LogArchivePage"), "_update_state"))
    self.assertIn("self._test_btn.poll()", page_upd)
    self.assertLess(page_upd.index("super()._update_state()"), page_upd.index("self._test_btn.poll()"))


class TestMarkers(unittest.TestCase):
  def test_new_files_and_upstream_hunks_carry_the_marker(self):
    for path in (PAGE, OVERLAY, os.path.abspath(__file__)):
      with self.subTest(path=os.path.basename(path)):
        doc = ast.get_docstring(_tree(path)) or ""
        self.assertIn(MARKER, doc)
    for path, n in ((SETTINGS_PY, 2), (HOME_PY, 5), (UI_STATE_SP, 3), (ROAD_VIEW, 3)):
      with self.subTest(path=os.path.basename(path)):
        self.assertGreaterEqual(_read(path).count(MARKER), n)

  def test_no_em_dashes(self):
    for name in sorted(os.listdir(PKG)) + [os.path.join("tests", n) for n in sorted(os.listdir(os.path.join(PKG, "tests")))]:
      if name.endswith(".py"):
        with self.subTest(name=name):
          self.assertNotIn("\u2014", _read(os.path.join(PKG, name)))


if __name__ == "__main__":
  unittest.main()
