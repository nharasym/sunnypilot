"""
HL-FEAT(home-tunnel): source contracts of the wiring. The config files are read as text; no Params, no hardware layer.
"""
import ast
import os
import re
import unittest

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "home_tunnel")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")
PIGEOND = os.path.join(OP, "system", "ubloxd", "pigeond.py")
SUNNYLINKD = os.path.join(OP, "sunnypilot", "sunnylink", "athena", "params_guard.py")
DEVICE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "device.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")
UI_STATE_SP = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "ui_state.py")
SETTINGS_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "settings.py")
ROAD_VIEW = os.path.join(OP, "selfdrive", "ui", "mici", "onroad", "augmented_road_view.py")
PAGE = os.path.join(PKG, "page_mici.py")
HUD = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "onroad", "hud_renderer.py")
HOME_PY = os.path.join(OP, "selfdrive", "ui", "sunnypilot", "mici", "layouts", "home.py")
HOME_PILL = os.path.join(PKG, "home_pill_mici.py")
SELFDRIVED = os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")
MANAGER_PROCESS = os.path.join(OP, "system", "manager", "process.py")
MARKER = "HL-FEAT(home-tunnel)"


def read(path):
  with open(path) as f:
    return f.read()


def function_source(path, name):
  src = read(path)
  for node in ast.walk(ast.parse(src)):
    if isinstance(node, ast.FunctionDef) and node.name == name:
      return ast.get_source_segment(src, node)
  raise AssertionError(f"{name} not found in {path}")


class TestNeverInTheWayOfDriving(unittest.TestCase):
  def test_a_tunnel_manager_that_is_not_running_is_no_reason_to_refuse_to_drive(self):
    # the manager never restarts a dead process while driving: without this its death would raise processNotRunning
    self.assertEqual(read(SELFDRIVED).count("self.ignored_processes.add('home_tunneld')"), 1)

  def test_a_process_that_died_while_parked_is_started_again(self):
    body = function_source(MANAGER_PROCESS, "ensure_running")
    dead = "dead = p.proc is not None and p.proc.exitcode is not None"
    ask = "if home_tunnel_rules.respawn_parked(p.name, started, dead, time.monotonic() - _respawned_at.get(p.name, -1e9)):"
    for line in (dead, ask, "_respawned_at[p.name] = time.monotonic()", "p.stop(block=False)", "p.start()"):
      self.assertIn(line, body)
    self.assertLess(body.index(dead), body.index(ask))
    self.assertLess(body.index("p.stop(block=False)", body.index(ask)), body.rindex("p.start()"))   # cleared, then started
    self.assertIn("from openpilot.sunnypilot.home_tunnel import rules as home_tunnel_rules", read(MANAGER_PROCESS))

  def test_the_rules_module_the_process_manager_imports_pulls_in_nothing_of_ours(self):
    tree = ast.parse(read(os.path.join(PKG, "rules.py")))
    names = [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
    names += [n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
    self.assertEqual(sorted(names), ["dataclasses", "ipaddress", "math"])

  def test_the_root_runner_never_signals_its_child(self):
    # a root child takes no signal from this process: subprocess.run would try and raise in the middle of a stop request
    body = function_source(os.path.join(PKG, "home_tunneld.py"), "sudo_runner")
    self.assertIn("subprocess.Popen(", body)
    self.assertIn("communicate(timeout=", body)
    for word in ("subprocess.run(", ".kill(", ".terminate(", "BaseException", "KeyboardInterrupt"):
      self.assertNotIn(word, body)


class TestWiring(unittest.TestCase):
  def test_params_are_declared(self):
    keys = read(PARAMS_KEYS)
    self.assertRegex(keys, r'\{"HomeTunnel", \{PERSISTENT \| BACKUP, BOOL, "0"\}\}')
    self.assertRegex(keys, r'\{"HomeTunnelState", \{CLEAR_ON_MANAGER_START \| DONT_LOG, JSON\}\}')
    self.assertRegex(keys, r'\{"HomeTunnelClockGuess", \{CLEAR_ON_MANAGER_START \| DONT_LOG, BOOL, "0"\}\}')

  def test_switch_defaults_off(self):
    self.assertEqual(re.findall(r'\{"HomeTunnel", \{[^}]*"(\d)"\}\}', read(PARAMS_KEYS)), ["0"])

  def test_process_is_registered_always_run(self):
    line = 'PythonProcess("home_tunneld", "openpilot.sunnypilot.home_tunnel.home_tunneld", always_run, enabled=not PC)'
    self.assertEqual(read(PROCESS_CONFIG).count(line), 1)

  def test_gps_runs_while_parked_only_with_the_switch(self):
    body = function_source(PROCESS_CONFIG, "ublox")
    self.assertIn('return (started or params.get_bool("HomeTunnel")) and use_ublox', body)

  def test_gps_gets_no_time_hint_from_a_guessed_clock(self):
    # in send_time itself, so both callers (the start-up hint and the one after the assist data) are covered
    body = function_source(PIGEOND, "send_time")
    self.assertIn('if not system_time_valid() or Params().get_bool("HomeTunnelClockGuess"):\n    return', body)
    self.assertLess(body.index("HomeTunnelClockGuess"), body.index("UBX-MGA-INI-TIME_UTC"))
    self.assertEqual(read(PIGEOND).count("HomeTunnelClockGuess"), 1)

  def test_gps_assist_data_is_fetched_again_at_each_drive_start(self):
    # the receiver process now lives across drives when the switch is on
    body = function_source(PIGEOND, "download_assistnow")
    self.assertIn("wanted = wanted or (started and not was_started)", body)
    self.assertIn("assist_attempted = False", body)
    self.assertNotIn("while assist_messages is None:", body)

  def test_marker_is_on_every_touched_file(self):
    for path in (PARAMS_KEYS, PROCESS_CONFIG, PIGEOND, os.path.join(PKG, "rules.py"), os.path.join(PKG, "home_tunneld.py"),
                 os.path.join(PKG, "status_text.py"), PAGE, HUD, HOME_PY, HOME_PILL, UI_STATE_SP, SETTINGS_PY, SUNNYLINKD, DEVICE_YAML):
      self.assertIn(MARKER, read(path), path)

  def test_no_owner_details_in_the_package(self):
    for name in ("rules.py", "home_tunneld.py"):
      src = read(os.path.join(PKG, name))
      # the direct check's public address is the one literal allowed (rules.PROBE_ADDR), and only in rules.py
      addresses = re.findall(r"\b\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}\b", src)
      self.assertEqual(addresses, ['8.8.8.8'] if name == "rules.py" else [], name)
      self.assertNotIn("PublicKey =", src)

  def test_the_direct_check_runs_from_one_place_only(self):
    src = read(os.path.join(PKG, "home_tunneld.py"))
    self.assertEqual(src.count("rules.probe_command()"), 1)
    body = src[src.index("  def check_internet"):src.index("  def publish")]
    self.assertIn("rules.probe_command()", body)
    self.assertLess(body.index("if state != rules.TRYING:"), body.index("rules.probe_command()"))

  def test_state_is_written_as_an_object(self):
    src = read(os.path.join(PKG, "home_tunneld.py"))
    self.assertIn('self.params.put(STATE_KEY, {"state": state,', src)
    self.assertNotIn("json.dumps", src)

  def test_the_switch_is_acted_on_before_anything_that_can_fail(self):
    body = function_source(os.path.join(PKG, "home_tunneld.py"), "tick")
    first = body.index("if not self._enabled():")
    for later in ("self.files.installed()", "self.files.read(", "self._wifi_name()", "self._load_config()"):
      self.assertLess(first, body.index(later), later)

  def test_root_commands_have_a_time_limit_root_can_enforce(self):
    body = function_source(os.path.join(PKG, "home_tunneld.py"), "sudo_runner")
    self.assertIn('["sudo", "-n", "timeout", "-k", "2", str(ROOT_TIMEOUT_S), *argv]', body)

  def test_the_real_process_uses_both_runners(self):
    body = function_source(os.path.join(PKG, "home_tunneld.py"), "main")
    self.assertIn("HomeTunnelDaemon(Params(), sudo_runner, DeviceFiles(), log=cloudlog.warning, plain=plain_runner,", body)
    self.assertIn("car_home=lambda now: car_router.home_names(car_router.read(), now))", body)

  def test_daemon_keys_match_the_declared_params(self):
    src = read(os.path.join(PKG, "home_tunneld.py"))
    for key in ("HomeTunnel", "HomeTunnelState", "HomeTunnelClockGuess"):
      self.assertIn(f'"{key}"', src)


class TestUiWiring(unittest.TestCase):
  """The UI files import raylib, which the gate cannot load: they are checked as source."""

  def test_ui_files_parse(self):
    for path in (PAGE, HUD, HOME_PY, HOME_PILL):
      ast.parse(read(path))

  def test_status_is_read_on_the_params_thread_and_cannot_raise(self):
    body = function_source(UI_STATE_SP, "_read_home_tunnel_state")
    self.assertIn('self.params.get("HomeTunnelState")', body)
    self.assertIn("except Exception:", body)
    self.assertIn("isinstance(state, dict)", body)
    self.assertIn("self.home_tunnel_state = self._read_home_tunnel_state()", read(UI_STATE_SP))

  def test_row_is_on_the_device_page_through_add_widget(self):
    src = read(SETTINGS_PY)
    self.assertIn("sc.add_widget(home_tunnel_row_mici())\n    sc._items.insert(3, sc._items.pop())", src)

  def test_row_is_the_switch_itself(self):
    src = read(PAGE)
    self.assertIn("class HomeTunnelRow(BigParamControl):", src)
    self.assertIn('super().__init__(status_text.ROW_TITLE, "HomeTunnel", description=status_text.ROW_DESCRIPTION)', src)

  def test_driving_screen_item_lives_in_the_status_drum(self):
    hud = read(HUD)
    self.assertIn("from openpilot.sunnypilot.home_tunnel import status_text as tunnel_text  # HL-FEAT(home-tunnel)", hud)
    self.assertIn("items.append(sd.TUNNEL)", hud)
    self.assertNotIn("TunnelIcon", read(ROAD_VIEW))
    self.assertFalse(os.path.exists(os.path.join(PKG, "overlay_mici.py")))

  def test_driving_screen_draws_nothing_when_connected(self):
    src = read(os.path.join(PKG, "status_text.py"))
    body = src[src.index("class IconTracker"):]
    self.assertIn("if _state_name(state, now_s) != rules.TRYING:", body)
    self.assertNotIn("CONNECTED", body)

  def test_home_screen_pill_sits_right_after_the_network_icon(self):
    src = read(HOME_PY)
    init = src[src.index("class MiciHomeLayoutSP"):src.index("  def _get_version_text")]
    self.assertIn("self._tunnel_pill = self._status_bar_layout._child(TunnelPill())", init)
    self.assertIn("children.insert(next(i for i, w in enumerate(children) if isinstance(w, NetworkIcon)) + 1, self._tunnel_pill)", init)

  def test_home_screen_pill_is_set_before_the_bar_is_measured(self):
    hook = function_source(HOME_PY, "_set_chestnut_visibility")
    self.assertIn("tunnel = tunnel_text.home_pill(ui_state.home_tunnel_state, time.monotonic())", hook)
    self.assertIn("self._tunnel_pill.set_kind(tunnel)", hook)
    self.assertLess(hook.index("self._tunnel_pill.set_kind(tunnel)"), hook.index("self._fit_archive_pill(text, kind)"))

  def test_the_bar_closes_up_only_while_the_tunnel_pill_is_in_it(self):
    hook = function_source(HOME_PY, "_set_chestnut_visibility")
    gap = "self._status_bar_layout._spacing = _BAR_GAP_WITH_TUNNEL if tunnel is not None else self._bar_gap"
    self.assertIn(gap, hook)
    self.assertLess(hook.index(gap), hook.index("self._fit_archive_pill(text, kind)"))
    self.assertIn("self._bar_gap = self._status_bar_layout._spacing", read(HOME_PY))

  def test_home_screen_pill_only_draws_what_the_rules_say(self):
    src = read(HOME_PILL)
    self.assertIn("status_text.HOME_PILL_STYLE.get(kind)", src)
    self.assertIn("self.set_visible(style is not None)", src)
    self.assertNotIn("ui_state", src)

  def test_settings_row_reads_the_state_with_the_clock(self):
    self.assertIn("status_text.row_value(ui_state.home_tunnel_state, now) if self._checked", read(PAGE))

  def test_remote_settings_carry_the_switch_only(self):
    self.assertIn("key: HomeTunnel\n", read(DEVICE_YAML))
    compiled = read(SETTINGS_JSON)
    self.assertEqual(compiled.count('"HomeTunnel"'), 1)
    self.assertNotIn("HomeTunnelState", compiled)
    self.assertNotIn("HomeTunnelClockGuess", compiled)

  def test_status_params_are_blocked_from_remote_writes(self):
    src = read(SUNNYLINKD)
    self.assertIn('  "HomeTunnelState",\n', src)
    self.assertIn('  "HomeTunnelClockGuess",\n', src)
    self.assertNotIn('  "HomeTunnel",\n', src)


if __name__ == "__main__":
  unittest.main()
