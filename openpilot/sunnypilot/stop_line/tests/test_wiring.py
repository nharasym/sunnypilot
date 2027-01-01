"""HL-FEAT(stop-line): source contracts of the wiring. The config and UI files are read as text; no Params, no raylib."""
import ast
import json
import os
import re
import unittest

from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.sunnypilot.stop_line import stop_lined as D

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "stop_line")
STOP_SIGN = os.path.join("sunnypilot", "selfdrive", "controls", "lib", "stop_assist", "")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")
SELFDRIVED = os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")
PLANNERD = os.path.join(OP, "selfdrive", "controls", "plannerd.py")
SERVICES = os.path.join(OP, "cereal", "services.py")
LOG_CAPNP = os.path.join(OP, "cereal", "log.capnp")
CUSTOM_CAPNP = os.path.join(OP, "cereal", "custom.capnp")
VEHICLE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
MARKER = "HL-FEAT(stop-line)"


def read(path):
  with open(path, errors="replace") as f:      # one generated file in the tree is not text
    return f.read()


def function_source(path, name):
  src = read(path)
  for node in ast.walk(ast.parse(src)):
    if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name == name:
      return ast.get_source_segment(src, node)
  raise AssertionError(f"{name} not found in {path}")


def top_imports(path):
  tree = ast.parse(read(path))
  names = [a.name for n in tree.body if isinstance(n, ast.Import) for a in n.names]
  return sorted(names + [n.module for n in tree.body if isinstance(n, ast.ImportFrom)])


def python_files_mentioning(word):
  hits = []
  for folder, dirs, names in os.walk(OP):
    dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", ".git")]
    for n in names:
      if n.endswith(".py") and word in read(os.path.join(folder, n)):
        hits.append(os.path.relpath(os.path.join(folder, n), OP))
  return sorted(hits)


class TestNeverInTheWayOfDriving(unittest.TestCase):
  def test_a_finder_that_is_not_running_is_no_reason_to_refuse_to_drive(self):
    self.assertEqual(read(SELFDRIVED).count("self.ignored_processes.add('stop_lined')"), 1)

  def test_one_feature_reads_its_message_and_only_the_line(self):
    # the program itself (it sends it), the service table, and HL-FEAT(sign-line): plannerd subscribes, stop_sign.py reads, for itself and
    # for HL-FEAT(light-line), which names it in its text. No selfdrived, no screen
    self.assertEqual(python_files_mentioning("stopLineSP"), ["cereal/services.py", "selfdrive/controls/plannerd.py", STOP_SIGN + "constants.py",
                                                             STOP_SIGN + "light_line.py",
                                                             STOP_SIGN + "stop_sign.py", "sunnypilot/stop_line/stop_lined.py"])
    self.assertEqual(python_files_mentioning("stop_line.stop_lined"), ["sunnypilot/cell_check/cell_checkd.py", "sunnypilot/rear_truck/rear_truckd.py",
                                                                         "sunnypilot/truck_cam/truck_camd.py",
                                                                         "system/manager/process_config.py"])   # HL-FEAT(truck-cam), HL-FEAT(rear-truck), HL-FEAT(cell-check): its camera and priority code
    src = read(os.path.join(OP, STOP_SIGN, "stop_sign.py"))
    self.assertEqual(src.count("sm['stopLineSP']"), 1)
    self.assertNotIn("sm['stopLineSP']", read(os.path.join(OP, STOP_SIGN, "light_line.py")))
    self.assertEqual(sorted(set(re.findall(r"\bsl\.(\w+)", src))), ["lineLooks", "lineState", "wouldStopIn"])
    for word in ("faint", "miss", "bands"):                       # logged only: HL-FEAT(faint-line), HL-FEAT(sign-watch)
      self.assertEqual([p for p in python_files_mentioning(word + "State") + python_files_mentioning(word + "Kind")
                        if not p.startswith("sunnypilot/stop_line/")], [], word)
    self.assertNotIn("stopLine", read(SELFDRIVED))
    self.assertEqual(read(SELFDRIVED).count("stop_line"), 1)        # the ignore line's name only

  def test_nothing_else_imports_the_finder(self):
    self.assertEqual(python_files_mentioning("stop_line import finder"), ["sunnypilot/stop_line/line_track.py", "sunnypilot/stop_line/stop_lined.py"])
    self.assertEqual(python_files_mentioning("stop_line.finder"), ["sunnypilot/rear_truck/rear_truckd.py", "sunnypilot/stop_line/line_model.py", "sunnypilot/truck_cam/truck_model.py"])

  def test_the_line_model_and_its_tracker_are_used_by_the_program_alone(self):   # HL-FEAT(line-model)
    for name in ("import line_model", "import line_track", "stop_line.line_", "LineWatch", "LineTracker", "SignWatch", "import sign_watch",
                 "stop_line.sign_watch", "stop_line import"):
      for path in python_files_mentioning(name):
        self.assertTrue(path.startswith("sunnypilot/stop_line/"), (name, path))
    self.assertEqual(top_imports(os.path.join(PKG, "sign_watch.py")), ["dataclasses"])
    # numpy and nothing else: no messaging, no Params, no graphics chip
    self.assertEqual(top_imports(os.path.join(PKG, "line_model.py")), ["numpy", "openpilot.sunnypilot.stop_line.finder", "os"])
    self.assertEqual(top_imports(os.path.join(PKG, "line_track.py")), ["collections", "itertools", "numpy", "openpilot.sunnypilot.stop_line"])

  def test_the_programs_top_loads_nothing_heavy(self):
    # numpy, the camera stream and the messaging are loaded inside the functions that need them, after the priority is lowered
    self.assertEqual(top_imports(os.path.join(PKG, "stop_lined.py")), ["dataclasses", "time"])

  def test_it_runs_at_normal_priority_niced_on_the_small_cores_before_anything_heavy_is_loaded(self):
    body = function_source(os.path.join(PKG, "stop_lined.py"), "run")
    self.assertTrue(body.split("\n", 1)[1].lstrip().startswith("be_polite()"), body[:80])
    polite = function_source(os.path.join(PKG, "stop_lined.py"), "be_polite")
    self.assertIn("(nice or os.nice)(NICE)", polite)
    self.assertIn("(set_affinity or os.sched_setaffinity)(0, CORES)", polite)
    self.assertNotIn("config_realtime_process", read(os.path.join(PKG, "stop_lined.py")))
    self.assertEqual((D.NICE, D.CORES), (10, (0, 1, 2, 3)))

  def test_it_only_listens_and_sends_its_own_message(self):
    src = read(os.path.join(PKG, "stop_lined.py"))
    self.assertEqual(src.count("messaging.PubMaster([SERVICE])"), 1)
    self.assertEqual(src.count("PubMaster"), 1)
    self.assertEqual(src.count("pm.send(SERVICE, msg)"), 1)
    self.assertEqual(src.count(".send("), 1)
    for word in ("Params(", ".put(", "put_bool", "sendcan", "open(", "subprocess", "socket", "requests"):
      self.assertNotIn(word, src + read(os.path.join(PKG, "finder.py")), word)

  def test_the_camera_client_is_made_once_takes_only_the_newest_frame_never_waits_and_cannot_write(self):
    body = function_source(os.path.join(PKG, "stop_lined.py"), "frame_source")
    self.assertEqual(body.count("VisionIpcClient(server, VisionStreamType.VISION_STREAM_NARROW_ROAD, True)"), 1)
    self.assertIn("if client is None:", body)
    self.assertEqual(body.count("client.recv(0)"), 1)
    self.assertEqual(body.count(".recv("), 1)
    self.assertIn("y.setflags(write=False)", body)
    self.assertEqual(D.CAMERA_SERVER, "camerad")

  def test_it_uses_the_stop_sign_features_own_test_for_a_planned_stop(self):
    body = function_source(os.path.join(PKG, "stop_lined.py"), "run")
    self.assertIn("from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import sign_planned_stop", body)
    self.assertIn("make_step(sm, pm, shadow, camera_lookup(), sign_planned_stop)", body)
    self.assertIn('messaging.SubMaster(list(SUBSCRIPTIONS), poll="cameraOdometry")', body)
    self.assertEqual(D.SUBSCRIPTIONS, ("cameraOdometry", "extrinsicsCalibration", "carState", "carStateSP", "modelV2",
                                       "narrowRoadCameraState", "deviceState", "radarState", "modelDataV2SP"))


class TestTheSwitch(unittest.TestCase):
  def test_it_exists_and_ships_off(self):
    self.assertEqual(read(PARAMS_KEYS).count('    {"StopLineLog", {PERSISTENT | BACKUP, BOOL, "0"}},\n'), 1)
    self.assertEqual(read(PARAMS_KEYS).count("StopLineLog"), 1)
    self.assertEqual(D.ENABLED_KEY, "StopLineLog")

  def test_the_program_runs_only_while_driving_with_the_switch_on(self):
    cond = function_source(PROCESS_CONFIG, "stop_line")
    self.assertIn('  return started and (params.get_bool("StopLineLog") or params.get_bool("RedLightStopLine") or (params.get_bool("ToyotaStopSignStop") and '
                  'params.get_bool("ToyotaStopSignStopLine")))', cond)                                     # HL-FEAT(sign-line), HL-FEAT(light-line)
    space = {}
    exec("def stop_line(started, params, CP):\n" + "\n".join(cond.split("\n")[1:]), space)
    for log_on, sign, at_line, light in ((a, b, c, d) for a in (0, 1) for b in (0, 1) for c in (0, 1) for d in (0, 1)):
      params = {"StopLineLog": log_on, "ToyotaStopSignStop": sign, "ToyotaStopSignStopLine": at_line, "RedLightStopLine": light}
      p = type("P", (), {"get_bool": staticmethod(lambda k, d=params: bool(d[k]))})
      self.assertEqual(bool(space["stop_line"](True, p, None)), bool(log_on or light or (sign and at_line)), params)
      self.assertFalse(space["stop_line"](False, p, None))
    line = '  PythonProcess("stop_lined", "openpilot.sunnypilot.stop_line.stop_lined", stop_line, enabled=not PC),  # HL-FEAT(stop-line)\n'
    self.assertEqual(read(PROCESS_CONFIG).count(line), 1)
    self.assertEqual(read(PROCESS_CONFIG).count("stop_lined"), 2)

  def test_nothing_else_reads_the_switch(self):
    self.assertEqual(python_files_mentioning("StopLineLog"), ["sunnypilot/stop_line/stop_lined.py", "system/manager/process_config.py"])

  def test_it_is_a_row_on_the_vehicle_page(self):
    src = read(VEHICLE_YAML)
    self.assertEqual(src.count("  - key: StopLineLog\n"), 1)
    row = src.split("  - key: StopLineLog\n", 1)[1].split("\n  - key: ", 1)[0]
    self.assertIn("    widget: toggle\n", row)
    self.assertIn("    title: Stop Line Finder (Log Only)\n", row)
    self.assertIn("Nothing in the car acts on it", " ".join(row.split()))
    self.assertIn("Default off.", row)
    self.assertTrue(row.endswith("    enablement:\n    - type: capability\n      field: toyota_tss2\n      equals: true"), row[-120:])
    self.assertNotIn("needs_onroad_cycle", row)                      # it starts and stops while driving
    self.assertLess(src.index("  - key: ToyotaStopSignStopTurn\n"), src.index("  - key: StopLineLog\n"))
    self.assertLess(src.index("  - key: StopLineLog\n"), src.index("  - key: ToyotaStandstillBrakeHold\n"))

  def test_the_compiled_settings_file_has_the_same_row(self):
    def items(node):
      if isinstance(node, dict):
        if node.get("key") == "StopLineLog":
          yield node
        for v in node.values():
          yield from items(v)
      elif isinstance(node, list):
        for v in node:
          yield from items(v)
    found = list(items(json.loads(read(SETTINGS_JSON))))
    self.assertEqual(len(found), 1)
    self.assertEqual((found[0]["widget"], found[0]["title"]), ("toggle", "Stop Line Finder (Log Only)"))
    self.assertEqual(found[0]["enablement"], [{"type": "capability", "field": "toyota_tss2", "equals": True}])
    self.assertTrue(found[0]["description"].endswith("Default off."))

  def test_it_is_not_on_the_devices_own_settings_screen(self):
    self.assertNotIn("StopLine", read(SETTINGS_PY))


class TestTheMessage(unittest.TestCase):
  def test_it_is_logged_and_not_in_the_small_log(self):
    self.assertEqual(read(SERVICES).count('  "stopLineSP": (True, 20.),'), 1)
    service = SERVICE_LIST["stopLineSP"]
    self.assertEqual((service.should_log, service.frequency, service.decimation), (True, 20.0, None))

  def test_it_took_the_highest_free_reserved_slot_in_place(self):
    self.assertEqual(read(LOG_CAPNP).count("    stopLineSP @144 :Custom.StopLineSP;"), 1)
    self.assertNotIn("customReserved18", read(LOG_CAPNP))
    src = read(CUSTOM_CAPNP)
    self.assertEqual(src.count("struct StopLineSP @0xc86a3d38d13eb3ef {"), 1)
    self.assertNotIn("CustomReserved18", src)
    self.assertIn("struct CustomReserved14 @0xb057204d7deadf3f {\n}", src)        # the lower ones are still free for upstream
    self.assertEqual(custom.StopLineSP.schema.node.id, 0xc86a3d38d13eb3ef)
    fields = log.Event.schema.fields
    self.assertEqual(fields["stopLineSP"].proto.discriminantValue, fields["truckCamSP"].proto.discriminantValue + 1)
    self.assertEqual(fields["stopLineSP"].proto.discriminantValue, fields["roadWeatherSP"].proto.discriminantValue - 1)

  def test_it_holds_no_position_and_no_picture(self):
    struct = read(CUSTOM_CAPNP).split("struct StopLineSP @0xc86a3d38d13eb3ef {", 1)[1].split("\n}\n", 1)[0]
    top = re.findall(r"^  (\w+) @(\d+) :", struct, re.M)
    self.assertEqual(top, [("version", "0"), ("state", "1"), ("trigger", "2"), ("frameId", "3"), ("timestampEof", "4"), ("frameLag", "5"),
                           ("pitch", "6"), ("pitchSource", "7"), ("height", "8"), ("bands", "9"), ("execTimeMs", "10"),
                           ("skipped", "11"), ("faults", "12"), ("modelVersion", "13"), ("lineState", "14"), ("lineDistance", "15"),
                           ("lineSlant", "16"), ("lineScore", "17"), ("lineLooks", "18"), ("wouldStopIn", "19"),
                           ("faintState", "20"), ("faintDistance", "21"), ("faintScore", "22"), ("faintLooks", "23"),   # HL-FEAT(faint-line)
                           ("missKind", "24"), ("missEnd", "25"), ("missCount", "26"), ("missNeed", "27"), ("missStopIn", "28")])  # HL-FEAT(sign-watch)
    band = re.findall(r"^    (\w+) @(\d+) :", struct.split("struct Band {", 1)[1].split("}", 1)[0], re.M)
    self.assertEqual(band, [("distance", "0"), ("contrast", "1"), ("score", "2"), ("step", "3"), ("slant", "4"), ("looked", "5"), ("modelScore", "6")])
    for word in ("lat", "lon", "Data", "Text", "road"):
      self.assertFalse(any(word in name for name, _ in top + band), word)


class TestTheTouchedFilesAreMarked(unittest.TestCase):
  def test_every_change_outside_its_own_folder_carries_the_marker(self):
    for path in (PARAMS_KEYS, PROCESS_CONFIG, SELFDRIVED, SERVICES, LOG_CAPNP, CUSTOM_CAPNP, VEHICLE_YAML):
      self.assertIn(MARKER, read(path), path)
    for name in ("line_model.py", "line_track.py"):
      self.assertTrue(read(os.path.join(PKG, name)).startswith('"""HL-FEAT(line-model)'), name)
    self.assertTrue(read(os.path.join(PKG, "sign_watch.py")).startswith('"""HL-FEAT(sign-watch)'))
    for name in ("finder.py", "stop_lined.py"):
      self.assertTrue(read(os.path.join(PKG, name)).startswith('"""' + MARKER), name)


if __name__ == "__main__":
  unittest.main()
