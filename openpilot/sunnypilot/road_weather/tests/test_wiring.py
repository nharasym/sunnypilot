"""HL-FEAT(road-weather): source contracts of the wiring. The config and UI files are read as text; no Params, no raylib."""
import ast
import os
import re
import unittest

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import status_drum as sd
from openpilot.sunnypilot.road_weather import rules as R

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "road_weather")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")
SELFDRIVED = os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")
EVENTS_SP = os.path.join(OP, "sunnypilot", "selfdrive", "selfdrived", "events.py")
SERVICES = os.path.join(OP, "cereal", "services.py")
LOG_CAPNP = os.path.join(OP, "cereal", "log.capnp")
CUSTOM_CAPNP = os.path.join(OP, "cereal", "custom.capnp")
DEVICE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "device.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
PLANNERD = os.path.join(OP, "selfdrive", "controls", "plannerd.py")
UI_STATE_SP = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "ui_state.py")
HUD = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "onroad", "hud_renderer.py")
DRUM = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "onroad", "status_drum.py")
MARKER = "HL-FEAT(road-weather)"
CODE = ("rules.py", "client.py", "road_weatherd.py", "notice.py")


def read(path):
  with open(path) as f:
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


class TestNeverInTheWayOfDriving(unittest.TestCase):
  def test_a_lookup_program_that_is_not_running_is_no_reason_to_refuse_to_drive(self):
    self.assertEqual(read(SELFDRIVED).count("self.ignored_processes.add('road_weatherd')"), 1)

  def test_its_message_is_in_selfdriveds_three_ignore_lists(self):
    src = read(SELFDRIVED)
    add = "    ignore += [road_weather_notice.SERVICE]\n"
    self.assertEqual(src.count(add), 1)
    self.assertLess(src.index("    ignore = self.sensor_packets"), src.index(add))
    self.assertLess(src.index(add), src.index("    self.sm = messaging.SubMaster("))
    self.assertIn("ignore_alive=ignore, ignore_avg_freq=ignore,\n                                  ignore_valid=ignore", src)
    self.assertIn("[road_weather_notice.SERVICE],  # HL-FEAT(torque-cap), HL-FEAT(road-weather)", src)

  def test_selfdrived_raises_the_notice_through_the_latch_only(self):
    src = read(SELFDRIVED)
    body = function_source(SELFDRIVED, "update_events")
    call = "    if self.road_weather_notice.update(self.sm, self.sm.frame * DT_CTRL, self.initialized):\n" + \
           "      self.events_sp.add(custom.OnroadEventSP.EventName.roadWeatherAllowance)\n"
    self.assertEqual(src.count(call), 1)
    self.assertIn(call, body)
    self.assertLess(body.index("    if not self.initialized:\n      self.events.add(EventName.selfdriveInitializing)\n      return\n"), body.index(call))
    self.assertEqual(src.count("self.road_weather_notice = road_weather_notice.Latch()"), 1)
    self.assertEqual(src.count("roadWeather"), 1)          # nothing else in selfdrived reads the message
    self.assertEqual(src.count("road_weather_notice."), 4)

  def test_the_alert_is_text_only_and_reads_the_message_through_the_never_raise_helper(self):
    body = function_source(EVENTS_SP, "road_weather_allowance_alert")
    self.assertIn("title, left = road_weather_notice.lines(sm)", body)
    self.assertIn("return NormalPermanentAlert(title, left, duration=road_weather_notice.SHOW_S)", body)
    self.assertNotIn("sm[", body)
    self.assertIn("  EventNameSP.roadWeatherAllowance: {\n    ET.PERMANENT: road_weather_allowance_alert,\n  },\n", read(EVENTS_SP))

  def test_what_selfdrived_and_the_screen_import_pulls_in_nothing(self):
    self.assertEqual(top_imports(os.path.join(PKG, "notice.py")), [])
    self.assertEqual(top_imports(os.path.join(PKG, "rules.py")), ["dataclasses", "math"])

  def test_the_manager_imports_the_program_before_it_forks_so_its_top_is_light(self):
    self.assertEqual(top_imports(os.path.join(PKG, "road_weatherd.py")),
                     ["collections.abc", "dataclasses", "json", "math", "openpilot.sunnypilot.home_tunnel",
                      "openpilot.sunnypilot.road_weather", "os", "time"])


class TestThePlannerReadsIt(unittest.TestCase):
  """HL-FEAT(weather-caution): the planner subscribes to the message and ignores it in every check, so a missing or late
  one can never make the plan invalid. Whether it acts on it is the planner's own setting (test_weather_rules)."""

  def setUp(self):
    self.src = read(PLANNERD)
    self.tree = ast.parse(self.src)

  def test_subscribed_once(self):
    subs = [n for n in ast.walk(self.tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == "messaging.SubMaster"]
    self.assertEqual(len(subs), 1)
    services = [ast.unparse(e) for e in subs[0].args[0].elts]
    self.assertEqual(services.count("'roadWeatherSP'"), 1)
    self.assertEqual(self.src.count("roadWeatherSP"), 3)   # the ignore list, its comment, the subscription

  def test_ignored_in_all_three_checks(self):
    ignore = [n for n in ast.walk(self.tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "ignore_services"]
    self.assertEqual(len(ignore), 1)
    self.assertIn('"roadWeatherSP"', [ast.unparse(e).replace("'", '"') for e in ignore[0].value.elts])
    subs = [n for n in ast.walk(self.tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == "messaging.SubMaster"][0]
    keywords = {k.arg: ast.unparse(k.value) for k in subs.keywords}
    self.assertEqual((keywords["ignore_alive"], keywords["ignore_avg_freq"], keywords["ignore_valid"]),
                     ("ignore_services", "ignore_services", "ignore_services"))
    self.assertEqual(keywords["poll"], "'modelV2'")   # the planner still runs on the model's frames alone

  def test_the_touched_lines_are_marked(self):
    lines = [ln for ln in self.src.splitlines() if "roadWeatherSP" in ln]
    self.assertEqual(len(lines), 3)
    self.assertEqual(sum(1 for ln in lines if "HL-FEAT(weather-caution)" in ln), 3)

  def test_the_planner_reads_it_in_one_place(self):
    lib = os.path.join(OP, "sunnypilot", "selfdrive", "controls", "lib")
    readers = []
    for folder, dirs, names in os.walk(os.path.join(OP, "selfdrive", "controls")):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__")]
      readers += [os.path.join(folder, n) for n in names if n.endswith(".py") and "roadWeatherSP" in read(os.path.join(folder, n))]
    for folder, dirs, names in os.walk(lib):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__")]
      readers += [os.path.join(folder, n) for n in names if n.endswith(".py") and "roadWeatherSP" in read(os.path.join(folder, n))]
    self.assertEqual(sorted(os.path.relpath(r, OP) for r in readers),
                     ["selfdrive/controls/plannerd.py", "sunnypilot/selfdrive/controls/lib/weather_caution/road_input.py",
                      "sunnypilot/selfdrive/controls/lib/weather_caution/weather_caution.py"])

  def test_the_message_says_which_rules_made_its_verdict(self):
    self.assertIn('"rulesVersion": rules.RULES_VERSION,', read(os.path.join(PKG, "road_weatherd.py")))
    self.assertEqual(R.RULES_VERSION, 2)


class TestNothingLeaks(unittest.TestCase):
  """The request's address holds the account's secret and the car's position: no text of an exception, no stack and no
  print may come out of this package."""

  def test_banned_ways_of_reporting(self):
    for name in CODE:
      src = read(os.path.join(PKG, name))
      tree = ast.parse(src)
      called = {n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
      called |= {n.func.id for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
      for word in ("exception", "print", "format_exc", "print_exc", "format_exception", "repr", "capture_exception"):
        self.assertNotIn(word, called, f"{name}: {word}()")
      used = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
      used |= {k.arg for n in ast.walk(tree) if isinstance(n, ast.Call) for k in n.keywords if k.arg}
      for word in ("traceback", "exc_info", "stack_info", "__traceback__", "args"):
        self.assertNotIn(word, used, f"{name}: {word}")
      imported = {a.name.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
      imported |= {(n.module or "").split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
      for word in ("traceback", "sentry_sdk", "logging", "subprocess", "requests", "urllib", "urllib3", "socket"):
        self.assertNotIn(word, imported, f"{name}: import {word}")

  def test_an_exception_is_only_ever_named_by_its_class(self):
    for name in CODE:
      tree = ast.parse(read(os.path.join(PKG, name)))
      for handler in (n for n in ast.walk(tree) if isinstance(n, ast.ExceptHandler)):
        if handler.name is None:
          continue
        uses = [n for n in ast.walk(handler) if isinstance(n, ast.Name) and n.id == handler.name]
        self.assertGreater(len(uses), 0)
        src = ast.unparse(handler)
        self.assertEqual(src.count(handler.name + ")"), src.count(f"type({handler.name})"), f"{name}: {src[:80]}")
        self.assertEqual(len(uses), src.count(f"type({handler.name}).__name__"), f"{name}: {src[:80]}")

  def test_only_exception_is_caught(self):
    for name in CODE:
      tree = ast.parse(read(os.path.join(PKG, name)))
      for handler in (n for n in ast.walk(tree) if isinstance(n, ast.ExceptHandler)):
        self.assertIsNotNone(handler.type, f"{name}: a bare except would swallow the manager's interrupt")
        self.assertIn(ast.unparse(handler.type), ("Exception", "OSError", "FileNotFoundError"), name)

  def test_the_lookup_thread_is_a_daemon_and_is_never_waited_for(self):
    body = function_source(os.path.join(PKG, "road_weatherd.py"), "ThreadRunner")
    self.assertIn('threading.Thread(target=work, name="road_weather_lookup", daemon=True).start()', body)
    src = read(os.path.join(PKG, "road_weatherd.py"))
    self.assertEqual(src.count("Thread("), 1)
    for word in (".join()", ".join(timeout", "ThreadPool", "Executor", "concurrent"):
      self.assertNotIn(word, src)

  def test_main_reports_a_stop_by_class_name_and_the_loop_is_the_tested_one(self):
    main = function_source(os.path.join(PKG, "road_weatherd.py"), "main")
    self.assertIn('cloudlog.error(f"road_weather: stopped {type(e).__name__}")', main)
    run = function_source(os.path.join(PKG, "road_weatherd.py"), "run")
    self.assertIn("loop(step, rk.keep_time, cloudlog.error)", run)
    self.assertIn('messaging.new_message("roadWeatherSP", valid=True)', run)      # a message built without it says "not valid"
    self.assertIn("RoadWeatherDaemon(DeviceFiles(), client.fetch, ThreadRunner(), time.monotonic, wall_time, read_boot_id(),", run)
    self.assertIn("os.nice(NICE)", run)

  def test_the_key_the_count_and_the_last_answer_live_outside_the_code_tree(self):
    src = read(os.path.join(PKG, "road_weatherd.py"))
    self.assertIn('DEVICE_DIR = os.environ.get("ROAD_WEATHER_DIR", "/data/roadweather")', src)
    self.assertEqual(src.count("self.files.write("), 2)        # the count and the last good answer, nothing else
    self.assertEqual(src.count("open("), 4)                    # DeviceFiles' read and write, the lock, the boot id
    for name in CODE:
      self.assertNotIn("client_secret=", read(os.path.join(PKG, name)).replace("&client_secret={key.client_secret}", ""))


class TestWiring(unittest.TestCase):
  def test_the_switch_is_declared_and_defaults_off(self):
    keys = read(PARAMS_KEYS)
    self.assertEqual(re.findall(r'\{"RoadWeather", \{PERSISTENT \| BACKUP, BOOL, "(\d)"\}\}', keys), ["0"])
    self.assertEqual(keys.count('"RoadWeather'), 1)         # one setting: no key, no count and no state is a param

  def test_the_program_runs_only_while_driving_with_the_switch_on(self):
    self.assertIn('return started and params.get_bool("RoadWeather")', function_source(PROCESS_CONFIG, "road_weather"))
    line = '  PythonProcess("road_weatherd", "openpilot.sunnypilot.road_weather.road_weatherd", road_weather, enabled=not PC),'
    self.assertEqual(read(PROCESS_CONFIG).count(line), 1)
    self.assertIn('ENABLED_KEY = "RoadWeather"', read(os.path.join(PKG, "road_weatherd.py")))

  def test_the_message_is_logged_and_not_in_the_small_log(self):
    self.assertEqual(read(SERVICES).count('  "roadWeatherSP": (True, 1.),'), 1)

  def test_the_message_took_the_last_reserved_slot_in_place(self):
    self.assertEqual(read(LOG_CAPNP).count("    roadWeatherSP @145 :Custom.RoadWeatherSP;"), 1)
    self.assertNotIn("customReserved19", read(LOG_CAPNP))
    custom = read(CUSTOM_CAPNP)
    self.assertEqual(custom.count("struct RoadWeatherSP @0xa4f1eb3323f5f582 {"), 1)
    self.assertNotIn("CustomReserved19", custom)
    self.assertIn("struct CustomReserved14 @0xb057204d7deadf3f {\n}", custom)      # the others are still free for upstream (18: stop-line, 17: truck-cam, 16: rear-truck, 15: cell-check)
    self.assertEqual(custom.count("    roadWeatherAllowance @44;"), 1)

  def test_the_message_holds_no_position_and_no_name(self):
    struct = read(CUSTOM_CAPNP).split("struct RoadWeatherSP @0xa4f1eb3323f5f582 {", 1)[1].split("\n}\n", 1)[0]
    fields = re.findall(r"^\s+(\w+) @\d+ :", struct, re.M)
    self.assertEqual(len(fields), 44)
    for field in fields:
      for word in ("lat", "lon", "name", "place", "road" + "Name", "bearing", "position"):
        self.assertFalse(field.lower().startswith(word) or field.lower().endswith(word), field)

  def test_the_setting_is_on_sunnylink_and_not_on_the_device(self):
    self.assertEqual(read(DEVICE_YAML).count("  - key: RoadWeather\n"), 1)
    self.assertEqual(read(SETTINGS_JSON).count('"RoadWeather"'), 2)   # its own row, and the condition on Act on Road Weather
    self.assertNotIn("RoadWeather", read(SETTINGS_PY))

  def test_the_settings_text_states_the_numbers_in_force(self):
    text = " ".join(read(DEVICE_YAML).split("  - key: RoadWeather\n", 1)[1].split())
    self.assertIn(f"every {R.FAST_S / 60:.0f} to {R.SLOW_S / 60:.0f} minutes", text)
    self.assertIn(f"From {R.NOTICE_AT:,} of the month's {R.ALLOWANCE:,} free accesses", text)
    self.assertIn(f"lookups stop at {R.ALLOWANCE - R.RESERVE:,}", text)
    self.assertIn("Nothing in the car acts on it unless Act on Road Weather (Vehicle page) is on.", text)
    self.assertIn("The car's position is sent to the service.", text)
    self.assertIn("Default off.", text)


class TestDrum(unittest.TestCase):
  def test_paused_is_the_drums_third_item(self):
    self.assertEqual((sd.EGPU, sd.TUNNEL, sd.WEATHER), ("egpu", "tunnel", "weather"))
    hud = read(HUD)
    add = "    if self._weather_paused:  # HL-FEAT(road-weather)\n      items.append(sd.WEATHER)\n"
    self.assertEqual(hud.count(add), 1)
    self.assertLess(hud.index("items.append(sd.TUNNEL)"), hud.index("items.append(sd.WEATHER)"))
    self.assertIn("      elif key == sd.WEATHER:\n        self._draw_weather_item(rect, dx, k)\n", hud)

  def test_the_item_needs_a_live_message_and_a_drive(self):
    hud = read(HUD)
    tunnel = "    self._tunnel_down = self._tunnel_tracker.update(ui_state.home_tunnel_state, time.monotonic()) is not None and ui_state.started\n"
    want = "    self._weather_paused = weather_text.paused(sm) and ui_state.started  # HL-FEAT(road-weather): never raises\n"
    self.assertEqual(hud.count(tunnel + want), 1)       # every frame, beside the tunnel's item
    self.assertIn("from openpilot.sunnypilot.road_weather import notice as weather_text  # HL-FEAT(road-weather)", read(HUD))
    self.assertEqual(read(UI_STATE_SP).count('      "roadWeatherSP",  # HL-FEAT(road-weather)'), 1)

  def test_the_item_is_amber_never_red(self):
    src = function_source(HUD, "_draw_weather_item")
    self.assertIn("self._draw_badge(rect, weather_text.DRUM_WORD, weather_text.AMBER, weather_text.BADGE_INK, dx, int(255 * k))", src)
    self.assertIn("self._draw_drum_line(rect, [(weather_text.DRUM_LINE, weather_text.AMBER)], dx, k)", src)
    self.assertNotIn("BADGE_STYLE", src)

  def test_three_items_take_turns(self):
    drum, items = sd.Drum(), [sd.EGPU, sd.TUNNEL, sd.WEATHER]
    up = [drum.update(items, t * 0.5).draws[-1][0] for t in range(int(3 * sd.DWELL_S / 0.5) + 2)]
    self.assertEqual(list(dict.fromkeys(up)), items)
    self.assertEqual(drum.update(items, 3 * sd.DWELL_S + 1.0).count, 3)

  def test_alone_it_sits_still(self):
    drum = sd.Drum()
    for t in range(40):
      view = drum.update([sd.WEATHER], float(t))
    self.assertEqual((view.count, view.index, view.draws), (1, 0, ((sd.WEATHER, 0.0, 1.0),)))

  def test_the_ui_files_parse(self):
    for path in (HUD, DRUM, UI_STATE_SP):
      ast.parse(read(path))


class TestMarkers(unittest.TestCase):
  def test_every_touched_file_carries_the_marker(self):
    for path in (PARAMS_KEYS, PROCESS_CONFIG, SELFDRIVED, EVENTS_SP, SERVICES, LOG_CAPNP, CUSTOM_CAPNP, DEVICE_YAML, UI_STATE_SP, HUD, DRUM,
                 *(os.path.join(PKG, name) for name in CODE)):
      self.assertIn(MARKER, read(path), path)

  def test_no_private_address_home_folder_or_mail_address_is_in_the_package(self):
    for folder, _, names in os.walk(PKG):
      for name in names:
        if not name.endswith(".py"):
          continue
        src = read(os.path.join(folder, name))
        for word in ("192." + "168.", "10." + "0.0.", "@" + "gmail", "/" + "Users/", "/" + "home/"):
          self.assertNotIn(word, src, name)


if __name__ == "__main__":
  unittest.main()
