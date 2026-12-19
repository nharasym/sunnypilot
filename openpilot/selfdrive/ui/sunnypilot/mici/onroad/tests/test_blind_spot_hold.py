"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(bsm-hold): the blind-spot glyph holds BSM_HOLD_S after the radar's last report (blind_spot_hold.py, wired in the fork's mici
# hud_renderer.py and long_indicator.py). Pure tests of the helper and a replay of the hole lengths measured on the 2026-12-10/11
# drives; source contracts on the two wired files; a pin of the upstream class body the subclass builds on. Source only for the raylib
# side: hud_renderer imports raylib_nb, which the on-device gate shim and the Mac cannot load. Nothing here touches params or messaging.
import ast
import os
import re
import unittest

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.blind_spot_hold import BSM_HOLD_S, HeldFlag

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 7))
MICI = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "mici", "onroad")
HOLD = os.path.join(MICI, "blind_spot_hold.py")
HUD = os.path.join(MICI, "hud_renderer.py")
LONG = os.path.join(MICI, "long_indicator.py")
UPSTREAM = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "onroad", "blind_spot_indicators.py")

FPS = 60  # the replay's sample rate (the mici panel paces the UI at about 60 Hz); the helper itself is time-based
FADE_RC = 0.15  # upstream's alpha filter: FirstOrderFilter(0, 0.15, 1 / fps), drawn while x > 0.01
DRAW_THRESHOLD = 0.01

# 0x3F6 hole lengths measured on the 2026-12-10/11 drives (left side): what a 1.0 s hold bridges and what it still lets fade
BRIDGED_HOLES_S = (0.079, 0.16, 0.24, 0.32, 0.40, 0.64, 0.80, 0.96)
RELEASED_HOLES_S = (1.04, 1.36, 2.40)

# the names the subclass reaches into: the raw carState bits and upstream's two filters; nothing outside it may read them
RAW_NAMES = ("leftBlindspot", "rightBlindspot", "_blind_spot_left_alpha_filter", "_blind_spot_right_alpha_filter")

# Upstream's BlindSpotIndicators at r80 (openpilot/selfdrive/ui/sunnypilot/onroad/blind_spot_indicators.py), as ast.unparse printed
# it from this tree. BlindSpotIndicatorsSP replaces update() wholesale and reuses the two filters by name, so a parity port that adds
# state in update() and reads it in render(), or renames a filter, must fail HERE and not in the UI process on its first onroad frame.
# Re-pin only after re-reading the subclass against the new upstream body; the failure message prints the live text to paste.
UPSTREAM_UPDATE_R80 = """\
def update(self) -> None:
    sm = ui_state.sm
    CS = sm['carState']
    self._blind_spot_left_alpha_filter.update(1.0 if CS.leftBlindspot else 0.0)
    self._blind_spot_right_alpha_filter.update(1.0 if CS.rightBlindspot else 0.0)
"""
UPSTREAM_RENDER_R80 = """\
def render(self, rect: rl.Rectangle) -> None:
    if not ui_state.blindspot:
        return
    BLIND_SPOT_MARGIN_X = 20
    BLIND_SPOT_Y_OFFSET = 100
    if self._blind_spot_left_alpha_filter.x > 0.01:
        pos_x = int(rect.x + BLIND_SPOT_MARGIN_X)
        pos_y = int(rect.y + BLIND_SPOT_Y_OFFSET)
        alpha = int(255 * self._blind_spot_left_alpha_filter.x)
        color = rl.Color(255, 255, 255, alpha)
        rl.draw_texture_ex(self._txt_blind_spot_left, rl.Vector2(pos_x, pos_y), 0.0, 1.0, color)
    if self._blind_spot_right_alpha_filter.x > 0.01:
        pos_x = int(rect.x + rect.width - BLIND_SPOT_MARGIN_X - self._txt_blind_spot_right.width)
        pos_y = int(rect.y + BLIND_SPOT_Y_OFFSET)
        alpha = int(255 * self._blind_spot_right_alpha_filter.x)
        color = rl.Color(255, 255, 255, alpha)
        rl.draw_texture_ex(self._txt_blind_spot_right, rl.Vector2(pos_x, pos_y), 0.0, 1.0, color)
"""


def _read(path):
  with open(path) as f:
    return f.read()


def _class(tree, name):
  return next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)


def _method(cls, name):
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _raw_reads(node, exclude=()):
  """(line, name) of every attribute access or string constant naming a raw flag or an upstream filter under node, outside the
  line ranges of the `exclude` nodes (a string constant catches the old getattr(..., "_blind_spot_right_alpha_filter") form too)"""
  hits = []
  for n in ast.walk(node):
    name = None
    if isinstance(n, ast.Attribute) and n.attr in RAW_NAMES:
      name = n.attr
    elif isinstance(n, ast.Constant) and isinstance(n.value, str) and n.value in RAW_NAMES:
      name = n.value
    if name is not None and not any(e.lineno <= n.lineno <= e.end_lineno for e in exclude):
      hits.append((n.lineno, name))
  return hits


def _predicate_gates(fn):
  """the `if` statements of fn whose test calls blind_spot_showing(right=True)"""
  gates = []
  for node in ast.walk(fn):
    if isinstance(node, ast.If):
      for sub in ast.walk(node.test):
        if isinstance(sub, ast.Call) and ast.unparse(sub.func) == "blind_spot_showing":
          kws = {k.arg: k.value for k in sub.keywords}
          if not sub.args and isinstance(kws.get("right"), ast.Constant) and kws["right"].value is True:
            gates.append(node)
  return gates


class TestHeldFlag(unittest.TestCase):
  """The helper alone: held = raw or (now - last_true) < hold_s."""

  def test_true_is_held_at_once(self):
    f = HeldFlag(1.0)
    self.assertTrue(f.update(True, 100.0))  # no rise delay of its own: the fade filter downstream owns the rise, as before

  def test_starts_released(self):
    f = HeldFlag(1.0)
    self.assertFalse(f.update(False, 0.0))  # no phantom hold before the first report
    self.assertFalse(f.update(False, 1e9))

  def test_false_inside_the_hold_stays_true(self):
    f = HeldFlag(1.0)
    f.update(True, 10.0)
    for dt in (0.001, 0.08, 0.5, 0.999):
      with self.subTest(dt=dt):
        self.assertTrue(f.update(False, 10.0 + dt))

  def test_releases_at_exactly_hold_s(self):
    f = HeldFlag(1.0)
    f.update(True, 10.0)
    self.assertFalse(f.update(False, 11.0))  # strict: a 1.0 s hold is over at 1.0 s
    self.assertFalse(f.update(False, 11.5))

  def test_redetection_restarts_the_clock(self):
    f = HeldFlag(1.0)
    f.update(True, 10.0)
    self.assertTrue(f.update(False, 10.5))
    self.assertTrue(f.update(True, 10.75))  # re-acquired inside the hold: the clock restarts here
    self.assertTrue(f.update(False, 11.5))  # 0.75 s after the re-detection (1.5 s after the first report: released without the restart)
    self.assertFalse(f.update(False, 11.75))

  def test_two_instances_are_independent(self):
    left, right = HeldFlag(1.0), HeldFlag(1.0)
    left.update(True, 10.0)
    self.assertFalse(right.update(False, 10.0))
    self.assertTrue(left.update(False, 10.5))
    self.assertFalse(right.update(False, 10.5))

  def test_default_hold_is_the_pinned_constant(self):
    self.assertEqual(BSM_HOLD_S, HeldFlag().hold_s)


class TestMeasuredHoles(unittest.TestCase):
  """The measured hole lengths replayed through the helper, and through upstream's fade filter behind it, at the UI's frame rate:
  the trade-off behind BSM_HOLD_S written down in code."""

  def _replay(self, hole_s):
    """the radar reports a car up to t = 0, nothing for hole_s, then the car again; returns (held per frame during the hole,
    the fade filter's alpha per frame during the hole), the filter having first risen through a second of steady reports"""
    f, alpha = HeldFlag(BSM_HOLD_S), FirstOrderFilter(0, FADE_RC, 1 / FPS)
    for k in range(-FPS, 1):
      alpha.update(1.0 if f.update(True, k / FPS) else 0.0)
    held, alphas = [], []
    k = 1
    while k / FPS < hole_s:
      held.append(f.update(False, k / FPS))
      alphas.append(alpha.update(1.0 if held[-1] else 0.0))
      k += 1
    self.assertTrue(f.update(True, k / FPS))  # the radar reports the car again
    return held, alphas

  def test_short_holes_are_bridged(self):
    for hole in BRIDGED_HOLES_S:
      with self.subTest(hole_s=hole):
        held, alphas = self._replay(hole)
        self.assertTrue(held, "the hole spans at least one frame")
        self.assertTrue(all(held), f"a {hole} s hole must never release the glyph")
        self.assertGreater(min(alphas), 0.99, f"the glyph stays solid through a {hole} s hole (it dipped to 0.9^n before)")

  def test_long_holes_are_released_when_the_hold_runs_out(self):
    release = round(BSM_HOLD_S * FPS) - 1  # index of the frame at t = BSM_HOLD_S (held[i] is the frame at t = (i + 1) / FPS)
    for hole in RELEASED_HOLES_S:
      with self.subTest(hole_s=hole):
        held, alphas = self._replay(hole)
        self.assertTrue(all(held[:release]), "held for the whole hold")
        self.assertFalse(held[release], f"released at exactly {BSM_HOLD_S} s, then the usual fade")
        self.assertFalse(any(held[release:]))
        self.assertGreater(min(alphas[:release]), 0.99, "solid until the hold runs out")
        self.assertLess(alphas[-1], alphas[release], "still fading when the car is reported again")

  def test_the_fade_after_the_hold_is_upstreams(self):
    # 0.9 per frame at 60 Hz: at or below the draw threshold 44 frames (0.73 s) after the last held frame, exactly as the raw flag
    # faded before; the release frame is the first decay step
    _, alphas = self._replay(RELEASED_HOLES_S[-1])
    last_held = round(BSM_HOLD_S * FPS) - 2
    first_gone = next(i for i, a in enumerate(alphas) if a <= DRAW_THRESHOLD)
    self.assertEqual(44, first_gone - last_held)


class TestSourceContracts(unittest.TestCase):
  """hud_renderer.py and long_indicator.py as wired at r80, and the constant (source only: both modules import raylib_nb)."""

  # instance setUp, never setUpClass: the device gate shim (release_gate.sh) runs each test as `inst = cls(); inst.setUp(); fn(inst)`
  # and calls no class fixture, so a classmethod here passes on the Mac and fails on the device with AttributeError (no self.hud etc.)
  def setUp(self):
    self.hud = ast.parse(_read(HUD))
    self.long = ast.parse(_read(LONG))
    self.subclass = _class(self.hud, "BlindSpotIndicatorsSP")

  def test_hold_constant_pinned(self):
    self.assertRegex(_read(HOLD), r"(?m)^BSM_HOLD_S = 1\.0$")
    self.assertEqual(1.0, BSM_HOLD_S)

  def test_hud_instantiates_the_held_subclass(self):
    init = _method(_class(self.hud, "HudRendererSP"), "__init__")
    assigns = [n for n in ast.walk(init) if isinstance(n, ast.Assign)
               and any(isinstance(t, ast.Attribute) and t.attr == "blind_spot_indicators" for t in n.targets)]
    self.assertEqual(1, len(assigns))
    self.assertIsInstance(assigns[0].value, ast.Call)
    self.assertEqual("BlindSpotIndicatorsSP", ast.unparse(assigns[0].value.func))
    # the bare upstream class is never built anywhere in the module: it is only the subclass's base
    self.assertEqual([], [n.lineno for n in ast.walk(self.hud) if isinstance(n, ast.Call) and ast.unparse(n.func) == "BlindSpotIndicators"])

  def test_subclass_builds_on_the_upstream_class(self):
    self.assertEqual(["BlindSpotIndicators"], [ast.unparse(b) for b in self.subclass.bases])
    imports = [n for n in self.hud.body if isinstance(n, ast.ImportFrom) and n.module == "openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators"]
    self.assertEqual(["BlindSpotIndicators"], [a.name for imp in imports for a in imp.names])

  def test_only_the_subclass_reads_the_raw_flags_and_filters(self):
    self.assertEqual([], _raw_reads(self.hud, exclude=(self.subclass,)))
    self.assertEqual([], _raw_reads(self.long))
    self.assertEqual(set(RAW_NAMES), {name for _, name in _raw_reads(self.subclass)})

  def test_predicate_written_from_the_held_filters_each_frame(self):
    update = _method(self.subclass, "update")
    targets = [ast.unparse(n.targets[0]) for n in update.body if isinstance(n, ast.Assign) and len(n.targets) == 1]
    self.assertIn("_blind_spot_showing[0]", targets)
    self.assertIn("_blind_spot_showing[1]", targets)
    self.assertIn("time.monotonic()", ast.unparse(update))  # the hold's clock; ruff bans time.time

  def test_cpu_line_is_gone(self):
    # r89 HL-FEAT(egpu-quiet): the CPU temp line that used to hide behind the right glyph was removed; the eGPU line never sat there
    temps = _method(_class(self.hud, "HudRendererSP"), "_draw_temps")
    self.assertEqual([], _predicate_gates(temps))
    self.assertNotIn("cpuTempC", ast.unparse(temps))
    self.assertNotIn('"CPU"', ast.unparse(temps))

  def test_long_indicator_hides_behind_the_predicate(self):
    imports = [n for n in self.long.body if isinstance(n, ast.ImportFrom) and n.module == "openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer"]
    self.assertIn("blind_spot_showing", [a.name for imp in imports for a in imp.names])
    gates = _predicate_gates(_method(_class(self.long, "LongIndicatorSP"), "_render"))
    self.assertEqual(1, len(gates))
    self.assertEqual("self._should_draw = False", ast.unparse(gates[0].body[0]))


class TestUpstreamPin(unittest.TestCase):
  """The upstream class body the subclass builds on, pinned as of r80 (the port tripwire)."""

  def setUp(self):  # instance setUp for the device gate shim, as in TestSourceContracts
    self.upstream = _class(ast.parse(_read(UPSTREAM)), "BlindSpotIndicators")

  def _assert_body(self, name, pinned):
    live = _method(self.upstream, name)
    want = ast.parse(pinned).body[0]
    same = ast.dump(want) == ast.dump(live)  # the structure: no positions, no comments; the live text is in the message, as source
    moved = f"\nupstream BlindSpotIndicators.{name}() moved since the r80 pin; re-read BlindSpotIndicatorsSP against it, then re-pin:\n"
    self.assertTrue(same, moved + ast.unparse(live))

  def test_update_body_unchanged(self):
    self._assert_body("update", UPSTREAM_UPDATE_R80)

  def test_render_body_unchanged(self):
    self._assert_body("render", UPSTREAM_RENDER_R80)

  def test_filter_attribute_names(self):
    init = _method(self.upstream, "__init__")
    # BlindSpotIndicatorsSP calls super().__init__() bare: a port that gives this constructor a required argument would raise
    # TypeError while HudRendererSP is built, before the first frame
    self.assertEqual("self", ast.unparse(init.args))
    built = {n.targets[0].attr: ast.unparse(n.value.func) for n in init.body
             if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Attribute) and isinstance(n.value, ast.Call)}
    self.assertEqual("FirstOrderFilter", built.get("_blind_spot_left_alpha_filter"))
    self.assertEqual("FirstOrderFilter", built.get("_blind_spot_right_alpha_filter"))
    # and the filter is still the one the subclass drives: .update(x) in, .x out
    self.assertRegex(_read(UPSTREAM), re.compile(r"^from openpilot\.common\.filter_simple import FirstOrderFilter$", re.M))


if __name__ == "__main__":
  unittest.main()
