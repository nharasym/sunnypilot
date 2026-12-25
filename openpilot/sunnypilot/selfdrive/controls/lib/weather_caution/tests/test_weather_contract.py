"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the planner's hooks, pinned on the source text (no solver needed): where the stock planner
# calls the feature and with what, that every touched line is marked, that the sunnypilot planner builds, updates and
# fills it, and that the package never writes a setting (the saved gap least of all). unittest.TestCase, setUp only.
import ast
import os
import unittest

import openpilot

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
STOCK = os.path.join(OPENPILOT, "selfdrive", "controls", "lib", "longitudinal_planner.py")
SP = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib", "longitudinal_planner.py")
PACKAGE_DIR = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib", "weather_caution")
MARKER = "# HL-FEAT(weather-caution)"

GAP = "personality = self.weather_caution.personality(sm['selfdriveState'].personality)"
BOOST = "output_a_target_e2e = self.weather_caution.fade_boost(output_a_target_e2e, " + \
        "self.accel_boost.update(sm, output_a_target_e2e, curve_offset))"
LIMIT = "self.output_a_target = self.weather_caution.limit(np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX), reset_state)"
PASS = "self.pass_accel.update(sm, v_cruise, prev_output_a_target, reset_state, self.fcw, output_a_target_mpc, " + \
       "output_a_target_e2e, curve_offset, self.mpc, self.v_desired_filter.x, self.weather_caution.pass_blocked)"


def _read(path):
  with open(path) as f:
    return f.read()


def _method(tree, cls, name):
  for node in ast.walk(tree):
    if isinstance(node, ast.ClassDef) and node.name == cls:
      for item in node.body:
        if isinstance(item, ast.FunctionDef) and item.name == name:
          return item
  raise AssertionError(f"{cls}.{name} not found")


def _package_sources():
  for name in sorted(os.listdir(PACKAGE_DIR)):
    if name.endswith(".py"):
      yield name, _read(os.path.join(PACKAGE_DIR, name))


class TestStockPlannerHooks(unittest.TestCase):
  def setUp(self):
    self.src = _read(STOCK)
    self.tree = ast.parse(self.src)
    self.update = _method(self.tree, "LongitudinalPlanner", "update")
    self.body = self.update.body
    self.stmts = [ast.unparse(s) for s in self.body]

  def test_four_statements_once_each_in_order(self):
    places = [self.stmts.index(s) for s in (GAP, BOOST, PASS, LIMIT)]
    self.assertEqual(places, sorted(places))
    for s in (GAP, BOOST, PASS, LIMIT):
      self.assertEqual(self.stmts.count(s), 1)

  def test_they_are_top_level_and_the_only_references(self):
    refs = [n for n in ast.walk(self.tree) if isinstance(n, ast.Attribute) and n.attr == "weather_caution"]
    self.assertEqual(len(refs), 4)
    top = [ast.unparse(s) for s in self.body if any(isinstance(n, ast.Attribute) and n.attr == "weather_caution" for n in ast.walk(s))]
    self.assertEqual(top, [GAP, BOOST, PASS, LIMIT])

  def test_the_gap_is_read_once_and_is_what_the_solver_gets(self):
    # the saved setting is read in one place, through the feature; the solver's two calls take that local
    reads = [ast.unparse(n) for n in ast.walk(self.update) if isinstance(n, ast.Attribute) and n.attr == "personality"
             and ast.unparse(n) != "self.weather_caution.personality"]
    self.assertEqual(reads, ["sm['selfdriveState'].personality"])
    uses = [ast.unparse(k.value) for n in ast.walk(self.update) if isinstance(n, ast.Call) for k in n.keywords if k.arg == "personality"]
    self.assertEqual(uses, ["personality"] * 3)

  def test_the_gap_is_decided_before_the_solver_runs(self):
    i = self.stmts.index(GAP)
    first_solver = min(j for j, s in enumerate(self.stmts) if "self.mpc." in s)
    self.assertLess(i, first_solver)

  def test_the_boost_line_hands_over_the_request_before_the_boost_first(self):
    call = self.body[self.stmts.index(BOOST)].value
    self.assertEqual(ast.unparse(call.args[0]), "output_a_target_e2e")
    self.assertEqual(ast.unparse(call.args[1]), "self.accel_boost.update(sm, output_a_target_e2e, curve_offset)")
    self.assertEqual(len(call.args), 2)
    # the boost is still called exactly once
    self.assertEqual(sum(1 for n in ast.walk(self.update) if isinstance(n, ast.Call) and ast.unparse(n.func) == "self.accel_boost.update"), 1)

  def test_the_limit_is_the_last_thing_done_to_the_request(self):
    i = self.stmts.index(LIMIT)
    assigns = [j for j, s in enumerate(self.body) if isinstance(s, ast.Assign) and
               any(ast.unparse(t) == "self.output_a_target" for t in s.targets)]
    self.assertEqual(assigns[-1], i)
    # stock's own clip is inside it, unchanged
    self.assertEqual(ast.unparse(self.body[i].value.args[0]), "np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)")
    self.assertEqual(ast.unparse(self.body[i].value.args[1]), "reset_state")
    # only the speed state's own update follows
    self.assertEqual(len(self.body) - 1, i + 1)
    self.assertTrue(self.stmts[-1].startswith("self.v_desired_filter.x = "))

  def test_every_touched_line_is_marked(self):
    lines = [ln for ln in self.src.splitlines() if "weather_caution" in ln or "weather-caution" in ln]
    # the gap; a comment and the boost over two lines; the pass's argument; a comment and the limit
    self.assertEqual(len(lines), 7, lines)
    for ln in lines:
      self.assertIn("HL-FEAT(weather-caution)", ln)
    self.assertEqual(sum(1 for ln in lines if ln.strip().startswith("#")), 2)

  def test_not_imported_by_the_stock_planner(self):
    for node in ast.walk(self.tree):
      if isinstance(node, ast.ImportFrom):
        self.assertNotIn("weather_caution", node.module or "")
      if isinstance(node, ast.Import):
        self.assertFalse(any("weather_caution" in a.name for a in node.names))


class TestSunnypilotPlanner(unittest.TestCase):
  def setUp(self):
    self.src = _read(SP)
    self.tree = ast.parse(self.src)

  def test_import_construction_update_and_fill_are_the_only_lines(self):
    marked = [ln.strip() for ln in self.src.splitlines() if "weather_caution" in ln or "WeatherCaution" in ln or "weather-caution" in ln]
    self.assertEqual(len(marked), 4, marked)
    self.assertEqual(marked[0], f"from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import WeatherCaution  {MARKER}")
    self.assertEqual(marked[1], f"self.weather_caution = WeatherCaution(CP, self.events_sp)  {MARKER}")
    self.assertTrue(marked[2].startswith(f"self.weather_caution.update(sm)  {MARKER}"), marked[2])
    self.assertTrue(marked[3].startswith(f"self.weather_caution.fill(longitudinalPlanSP)  {MARKER}"), marked[3])

  def test_updated_once_per_cycle_in_update(self):
    fn = _method(self.tree, "LongitudinalPlannerSP", "update")
    stmts = [ast.unparse(s) for s in fn.body]
    self.assertEqual(stmts.count("self.weather_caution.update(sm)"), 1)
    self.assertNotIn("weather_caution", ast.unparse(_method(self.tree, "LongitudinalPlannerSP", "update_targets")))

  def test_filled_once_in_the_publish_before_the_send(self):
    pub = _method(self.tree, "LongitudinalPlannerSP", "publish_longitudinal_plan_sp")
    stmts = [ast.unparse(s) for s in pub.body]
    fill = "self.weather_caution.fill(longitudinalPlanSP)"
    self.assertEqual(stmts.count(fill), 1)
    self.assertLess(stmts.index(fill), stmts.index("pm.send('longitudinalPlanSP', plan_sp_send)"))
    # the field is read inside fill()'s own try, never in the caller
    self.assertEqual([ast.unparse(n) for n in ast.walk(self.tree) if isinstance(n, ast.Attribute) and n.attr == "weatherCaution"], [])


class TestThePackageWritesNothing(unittest.TestCase):
  def test_no_setting_is_ever_written(self):
    for name, src in _package_sources():
      for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.Attribute):
          self.assertNotIn(node.attr, ("put", "put_bool", "put_nonblocking", "put_bool_nonblocking", "remove"), name)

  def test_the_saved_gap_is_not_named(self):
    for name, src in _package_sources():
      self.assertNotIn("LongitudinalPersonality\"", src, name)
      self.assertNotIn("LongitudinalPersonality'", src, name)

  def test_the_package_init_imports_nothing(self):
    # the dash-bar, button and screen readers import gap_lock.py from this package: nothing of the planner may come along
    self.assertEqual(_read(os.path.join(PACKAGE_DIR, "__init__.py")).strip(), "")

  def test_the_engine_reads_three_settings_and_nothing_else(self):
    src = _read(os.path.join(PACKAGE_DIR, "weather_caution.py"))
    tree = ast.parse(src)
    reads = [ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr in ("get", "get_bool") and ast.unparse(n.func.value) == "self.params"]
    self.assertEqual(sorted(reads), ["self.params.get(FORCE_PARAM)", "self.params.get_bool(PARAM)", "self.params.get_bool(ROAD_PARAM)"])

  def test_the_other_modules_of_the_package_read_no_setting(self):
    for name, src in _package_sources():
      if name != "weather_caution.py":
        self.assertNotIn("Params", src, name)
        self.assertNotIn("params", src, name)

  def test_the_road_message_is_read_in_one_place_behind_its_switch(self):
    src = _read(os.path.join(PACKAGE_DIR, "weather_caution.py"))
    self.assertEqual(src.count("road_input.read("), 1)
    fn = _method(ast.parse(src), "WeatherCaution", "_road_level")
    body = ast.unparse(fn)
    # the switch is tested before the message is read, and the read sits inside this method's own try
    self.assertLess(body.index("if not self._road_on:"), body.index("road_input.read(sm, t)"))
    tries = [n for n in fn.body if isinstance(n, ast.Try)]
    self.assertEqual(len(tries), 1)
    self.assertIn("road_input.read(sm, t)", ast.unparse(tries[0].body))
    self.assertEqual([ast.unparse(h.type) for h in tries[0].handlers], ["Exception"])


if __name__ == "__main__":
  unittest.main()
