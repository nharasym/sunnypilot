"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(pass-accel): the planner contract passing acceleration relies on (design v4 section 8), checked on the source
# (ast, nothing imported, so it runs on the Mac where the compiled solver is missing). It fails loudly when an
# upstream sync moves a line:
#  - the stock planner has exactly three pass-accel statements, in this order, directly after accel_boost.update and
#    directly before the candidates list: update(...), lift_lead, lift_model,
#  - the solver's stop flag is computed from the UNLIFTED solver request (before lift_lead),
#  - the set-speed request is computed before the lifts and is not touched by them,
#  - the call reads no message itself (everything goes through update(), inside its try),
#  - the sunnypilot planner constructs PassAccel in __init__, fills passAccel in the publish, and calls nothing in update().
# unittest.TestCase, setUp only.
import ast
import os
import unittest

import openpilot

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
STOCK = os.path.join(OPENPILOT, "selfdrive", "controls", "lib", "longitudinal_planner.py")
SP = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib", "longitudinal_planner.py")
PACKAGE_DIR = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib", "pass_accel")
MARKER = "# HL-FEAT(pass-accel)"

UPDATE = "self.pass_accel.update(sm, v_cruise, prev_output_a_target, reset_state, self.fcw, output_a_target_mpc, " + \
         "output_a_target_e2e, curve_offset, self.mpc, self.v_desired_filter.x, self.weather_caution.pass_blocked)"
LIFT_LEAD = "output_a_target_mpc = self.pass_accel.lift_lead(output_a_target_mpc)"
LIFT_MODEL = "output_a_target_e2e = self.pass_accel.lift_model(output_a_target_e2e)"
# HL-FEAT(weather-caution): the boost line is wrapped by the caution level's fade, and the call has an 11th argument (hold_off)
BOOST = "output_a_target_e2e = self.weather_caution.fade_boost(output_a_target_e2e, " + \
        "self.accel_boost.update(sm, output_a_target_e2e, curve_offset))"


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


class TestStockPlannerHooks(unittest.TestCase):
  def setUp(self):
    self.src = _read(STOCK)
    self.tree = ast.parse(self.src)
    self.update = _method(self.tree, "LongitudinalPlanner", "update")
    self.body = self.update.body
    self.stmts = [ast.unparse(s) for s in self.body]

  def test_three_statements_once_each_in_order(self):
    i = self.stmts.index(UPDATE)
    self.assertEqual(self.stmts[i:i + 3], [UPDATE, LIFT_LEAD, LIFT_MODEL])
    for s in (UPDATE, LIFT_LEAD, LIFT_MODEL):
      self.assertEqual(self.stmts.count(s), 1)

  def test_they_are_top_level_and_unconditional(self):
    # every pass_accel reference of the whole file is one of the three top-level statements of update()
    refs = [n for n in ast.walk(self.tree) if isinstance(n, ast.Attribute) and n.attr == "pass_accel"]
    self.assertEqual(len(refs), 3)
    top = [s for s in self.body if any(isinstance(n, ast.Attribute) and n.attr == "pass_accel" for n in ast.walk(s))]
    self.assertEqual([ast.unparse(s) for s in top], [UPDATE, LIFT_LEAD, LIFT_MODEL])
    self.assertIsInstance(top[0], ast.Expr)
    self.assertIsInstance(top[1], ast.Assign)
    self.assertIsInstance(top[2], ast.Assign)

  def test_directly_after_the_boost_and_before_the_candidates(self):
    i = self.stmts.index(UPDATE)
    self.assertEqual(self.stmts[i - 1], BOOST)
    nxt = self.body[i + 3]
    self.assertTrue(isinstance(nxt, ast.Assign) and ast.unparse(nxt.targets[0]) == "candidates" and isinstance(nxt.value, ast.List),
                    ast.unparse(nxt))

  def test_the_candidates_use_the_lifted_names(self):
    i = self.stmts.index(UPDATE)
    elts = self.body[i + 3].value.elts
    self.assertEqual([ast.unparse(e) for e in elts], [
      "(output_a_target_mpc, self.mpc.source, output_should_stop_mpc)",
      "(self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)",
      "(output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)",
    ])

  def test_the_solver_stop_flag_comes_from_the_unlifted_request(self):
    flag = "output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)"
    self.assertEqual(self.stmts.count(flag), 1)
    self.assertLess(self.stmts.index(flag), self.stmts.index(UPDATE))
    assigns = [i for i, s in enumerate(self.body) if isinstance(s, ast.Assign) and
               any(ast.unparse(t) == "output_a_target_mpc" for t in s.targets)]
    # the solver's request is assigned twice: get_accel_from_plan, then the lift
    self.assertEqual(len(assigns), 2)
    self.assertLess(assigns[0], self.stmts.index(flag))
    self.assertEqual(self.stmts[assigns[1]], LIFT_LEAD)
    self.assertTrue(self.stmts[assigns[0]].startswith("output_a_target_mpc = get_accel_from_plan("))

  def test_the_set_speed_request_is_computed_before_and_left_alone(self):
    cruise = [i for i, s in enumerate(self.body) for n in ast.walk(s)
              if isinstance(n, ast.Assign) and any(ast.unparse(t) == "self.a_cruise" for t in n.targets)]
    i = self.stmts.index(UPDATE)
    # HL-FEAT(stop-sign), changed on purpose: one assignment follows, after the candidates list is built and StopSign.go()
    # has run. It is the value the cruise law starts the NEXT frame from (stop_assist/stop_sign.py go_cruise(): its own
    # value, or the go accel in a reset frame of a go at a stop sign); this frame's set-speed request, its list entry
    # and what update() was given are all read before it (stop_assist/tests/test_sign_go.py pins that order)
    go_cruise = self.stmts.index("self.a_cruise = self.stop_sign.go_cruise(self.a_cruise)")
    self.assertLess(self.stmts.index("candidates = self.stop_sign.go(candidates, reset_state)"), go_cruise)
    self.assertTrue(cruise and cruise[-1] == go_cruise and all(c < i for c in cruise[:-1]), cruise)
    self.assertGreater(len(cruise), 1)
    stop = "cruise_should_stop = should_stop(v_ego, self.a_cruise)"
    self.assertLess(self.stmts.index(stop), i)

  def test_the_call_reads_no_message_and_no_attribute_chain_that_can_raise(self):
    call = self.body[self.stmts.index(UPDATE)].value
    for arg in call.args:
      self.assertNotIsInstance(arg, ast.Subscript, ast.unparse(arg))
      self.assertFalse(any(isinstance(n, (ast.Subscript, ast.Call)) for n in ast.walk(arg)), ast.unparse(arg))
    self.assertEqual(len(call.args), 11)
    self.assertEqual(call.keywords, [])

  def test_arguments_are_bound_before_the_call(self):
    # each local the call hands over is assigned earlier at the top level of update() (never inside a branch only)
    i = self.stmts.index(UPDATE)
    assigned = set()
    for s in self.body[:i]:
      if isinstance(s, ast.Assign):
        for t in s.targets:
          for n in ast.walk(t):
            if isinstance(n, ast.Name):
              assigned.add(n.id)
            elif isinstance(n, ast.Attribute):
              assigned.add(ast.unparse(n))
    for name in ("v_cruise", "prev_output_a_target", "reset_state", "self.fcw", "output_a_target_mpc", "output_a_target_e2e", "curve_offset"):
      self.assertIn(name, assigned)

  def test_every_touched_line_is_marked(self):
    lines = [ln for ln in self.src.splitlines() if "pass_accel" in ln or "pass-accel" in ln]
    self.assertEqual(len(lines), 6, lines)   # two comment lines, the call over two lines, the two lifts
    for ln in lines:
      self.assertIn("HL-FEAT(pass-accel)", ln)
    self.assertEqual(sum(1 for ln in lines if ln.strip().startswith("#")), 2)

  def test_the_stop_assist_hunk_test_still_holds(self):
    # stop_assist's contract test allows exactly one line of the stock planner with its package name in it
    for ln in self.src.splitlines():
      if "pass" in ln and "HL-FEAT(pass-accel)" in ln:
        self.assertNotIn("stop_assist", ln)
        self.assertNotIn("HL-FEAT(stop-assist)", ln)

  def test_not_imported_by_the_stock_planner(self):
    # the object comes from LongitudinalPlannerSP.__init__: no import line in the stock file
    for node in ast.walk(self.tree):
      if isinstance(node, ast.ImportFrom):
        self.assertNotIn("pass_accel", node.module or "")
      if isinstance(node, ast.Import):
        self.assertFalse(any("pass_accel" in a.name for a in node.names))


class TestSunnypilotPlanner(unittest.TestCase):
  def setUp(self):
    self.src = _read(SP)
    self.tree = ast.parse(self.src)

  def test_import_construction_and_fill_are_the_only_lines(self):
    marked = [ln.strip() for ln in self.src.splitlines() if "pass_accel" in ln or "PassAccel" in ln or "pass-accel" in ln]
    self.assertEqual(len(marked), 3, marked)
    self.assertEqual(marked[0], f"from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import PassAccel  {MARKER}")
    self.assertEqual(marked[1], f"self.pass_accel = PassAccel(CP)  {MARKER}")
    self.assertTrue(marked[2].startswith(f"self.pass_accel.fill(longitudinalPlanSP, self)  {MARKER}"), marked[2])

  def test_constructed_in_init_after_stop_sign(self):
    init = _method(self.tree, "LongitudinalPlannerSP", "__init__")
    stmts = [ast.unparse(s) for s in init.body]
    i = stmts.index("self.pass_accel = PassAccel(CP)")
    self.assertEqual(stmts[i - 2:i], ["self.stop_sign = StopSign(CP, self.events_sp)", "self.light_line = LightLine(CP, self.events_sp)"])   # HL-FEAT(light-line): the second

  def test_filled_once_in_the_publish_before_stop_assist(self):
    pub = _method(self.tree, "LongitudinalPlannerSP", "publish_longitudinal_plan_sp")
    stmts = [ast.unparse(s) for s in pub.body]
    fill = "self.pass_accel.fill(longitudinalPlanSP, self)"
    self.assertEqual(stmts.count(fill), 1)
    self.assertEqual(stmts[-5:], [fill, "self.stop_assist.fill(longitudinalPlanSP.stopAssist)",
                                  "self.stop_sign.fill(longitudinalPlanSP.stopSign)",
                                  "self.light_line.fill(longitudinalPlanSP.lightLine)", "pm.send('longitudinalPlanSP', plan_sp_send)"])

  def test_the_fill_call_reads_nothing_in_the_caller(self):
    # both arguments are plain names: longitudinalPlanSP.passAccel and the planner's a_cruise are read inside fill()'s
    # own try, so a schema without the field (a tree whose custom.capnp is older than its planner code) cannot raise here
    pub = _method(self.tree, "LongitudinalPlannerSP", "publish_longitudinal_plan_sp")
    calls = [s.value for s in pub.body if isinstance(s, ast.Expr) and ast.unparse(s).startswith("self.pass_accel.fill(")]
    self.assertEqual(len(calls), 1)
    self.assertEqual([type(a) for a in calls[0].args], [ast.Name, ast.Name])
    self.assertEqual([a.id for a in calls[0].args], ["longitudinalPlanSP", "self"])
    self.assertEqual(calls[0].keywords, [])
    self.assertEqual([ast.unparse(n) for n in ast.walk(self.tree) if isinstance(n, ast.Attribute) and n.attr == "passAccel"], [])

  def test_nothing_in_update_or_update_targets(self):
    for name in ("update", "update_targets"):
      fn = _method(self.tree, "LongitudinalPlannerSP", name)
      self.assertNotIn("pass_accel", ast.unparse(fn), name)

  def test_referenced_nowhere_else(self):
    refs = [n for n in ast.walk(self.tree) if isinstance(n, ast.Attribute) and n.attr == "pass_accel"]
    self.assertEqual(len(refs), 2)   # the construction and the fill


class TestPackageImports(unittest.TestCase):
  """The package imports only cheap, Mac-importable modules: never long_mpc, a planner or longcontrol."""
  ALLOWED = {
    "math",
    "openpilot.cereal",
    "openpilot.common.constants",
    "openpilot.common.filter_simple",
    "openpilot.common.params",
    "openpilot.common.realtime",
    "openpilot.common.swaglog",
    "openpilot.selfdrive.car.cruise",
    "openpilot.sunnypilot",
    "openpilot.sunnypilot.selfdrive.controls.lib.accel_boost",
    "openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point",
  }
  PACKAGE = "openpilot.sunnypilot.selfdrive.controls.lib.pass_accel"

  def test_allowed_imports_only(self):
    seen = set()
    for name in sorted(os.listdir(PACKAGE_DIR)):
      if not name.endswith(".py"):
        continue
      for node in ast.walk(ast.parse(_read(os.path.join(PACKAGE_DIR, name)))):
        if isinstance(node, ast.Import):
          mods = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
          mods = [node.module or ""]
        else:
          continue
        for mod in mods:
          self.assertTrue(mod in self.ALLOWED or mod == self.PACKAGE or mod.startswith(self.PACKAGE + "."), (name, mod))
          seen.add(mod)
    for mod in seen:
      for bad in ("long_mpc", "longitudinal_planner", "longcontrol", "longitudinal_mpc_lib"):
        self.assertNotIn(bad, mod)

  def test_the_two_borrowed_helpers_import_no_solver_either(self):
    # accel_boost.plan_ahead and stop_point.planned_stop come from modules that must stay Mac-importable
    lib = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib")
    for path in (os.path.join(lib, "accel_boost.py"), os.path.join(lib, "stop_assist", "stop_point.py")):
      for node in ast.walk(ast.parse(_read(path))):
        mods = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ""] if isinstance(node, ast.ImportFrom) else []
        for mod in mods:
          for bad in ("long_mpc", "longitudinal_planner", "longcontrol", "longitudinal_mpc_lib"):
            self.assertNotIn(bad, mod, (path, mod))

  def test_the_package_has_no_module_level_state_beyond_constants(self):
    # nothing is read at import time: no Params(), no file, no message
    for name in ("__init__.py", "constants.py", "pass_accel.py"):
      tree = ast.parse(_read(os.path.join(PACKAGE_DIR, name)))
      for node in tree.body:
        for call in [n for n in ast.walk(node) if isinstance(n, ast.Call)] if not isinstance(node, (ast.FunctionDef, ast.ClassDef)) else []:
          self.assertNotIn(ast.unparse(call.func), ("Params", "open", "messaging.SubMaster"), (name, ast.unparse(call)))


class TestEntryPointsCannotRaise(unittest.TestCase):
  """The four methods the planner calls: the whole body of each sits in one outer try whose handler does nothing, so
  nothing the inner fault handler does can leave the method as an exception (review of af62abc0cb, containment 1b)."""

  def setUp(self):
    self.tree = ast.parse(_read(os.path.join(PACKAGE_DIR, "pass_accel.py")))

  def outer(self, name: str, tail: list[str]) -> ast.Try:
    fn = _method(self.tree, "PassAccel", name)
    body = [s for s in fn.body if not (isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant))]   # the docstring
    self.assertIsInstance(body[0], ast.Try, name)
    outer = body[0]
    self.assertEqual(len(outer.handlers), 1, name)
    self.assertEqual(ast.unparse(outer.handlers[0].type), "Exception", name)
    self.assertEqual([ast.unparse(s) for s in outer.handlers[0].body], ["pass"], name)
    self.assertEqual((outer.orelse, outer.finalbody), ([], []), name)
    self.assertEqual([ast.unparse(s) for s in body[1:]], tail, name)
    return outer

  def test_update(self):
    outer = self.outer("update", [])
    self.assertEqual([ast.unparse(s) for s in outer.body[:2]], ["self._lead_out = None", "self._model_out = None"])

  def test_lifts_return_their_input_after_the_outer_try(self):
    for name, arg in (("lift_lead", "a_mpc"), ("lift_model", "a_e2e")):
      outer = self.outer(name, [f"return {arg}"])
      self.assertEqual(len(outer.body), 1)
      inner = outer.body[0]
      self.assertIsInstance(inner, ast.Try)
      # the decision is taken out (and cleared) first; every return inside hands back the input or the checked value
      self.assertTrue(ast.unparse(inner.body[0]).startswith("new, self._"), ast.unparse(inner.body[0]))
      returns = [ast.unparse(n) for n in ast.walk(inner) if isinstance(n, ast.Return)]
      self.assertEqual(sorted(returns), sorted([f"return {arg}", f"return checked_lift({arg}, new)"]))

  def test_fill(self):
    outer = self.outer("fill", [])
    self.assertEqual(len(outer.body), 1)
    inner = outer.body[0]
    self.assertIsInstance(inner, ast.Try)
    self.assertEqual(ast.unparse(inner.body[0]), "pa = plan_sp.passAccel")

  def test_the_fault_latch_is_only_compared_by_identity(self):
    # `if self._faulted:` would call a truth test that can raise on a nonsense value
    cls = [n for n in ast.walk(self.tree) if isinstance(n, ast.ClassDef) and n.name == "PassAccel"][0]
    uses = 0
    for node in ast.walk(cls):
      for child in ast.iter_child_nodes(node):
        if isinstance(child, ast.Attribute) and child.attr == "_faulted" and isinstance(child.ctx, ast.Load):
          uses += 1
          self.assertIsInstance(node, ast.Compare, ast.unparse(node))
          self.assertTrue(all(isinstance(op, (ast.Is, ast.IsNot)) for op in node.ops), ast.unparse(node))
    self.assertGreaterEqual(uses, 6)
