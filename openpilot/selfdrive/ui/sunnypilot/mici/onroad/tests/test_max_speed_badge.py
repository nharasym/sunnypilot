"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(max-speed-badge): the always-on max-speed box (max_speed_badge.py, drawn by the fork's mici hud_renderer.py). Pure tests
# of the state mapping; source contracts on the wiring (hud_renderer imports raylib_nb, which the on-device gate shim and the Mac
# cannot load). Nothing here touches params or messaging.
import ast
import os
import re
import unittest

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import max_speed_badge as msb

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 7))
HUD = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "mici", "onroad", "hud_renderer.py")
UPSTREAM_HUD = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "mici", "onroad", "hud_renderer.py")


def _read(path):
  with open(path) as f:
    return f.read()


def _method(source, name, cls=None):
  """The def `name`, inside class `cls` when given (the fork's HUD file holds several classes)."""
  tree = ast.parse(source)
  scopes = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls] if cls else [tree]
  for scope in scopes:
    for node in ast.walk(scope):
      if isinstance(node, ast.FunctionDef) and node.name == name:
        return node
  return None


class TestMaxSpeedText(unittest.TestCase):
  def test_acc_main_off_shows_nothing(self):
    self.assertIsNone(msb.max_speed_text(False, False, 255, False))
    self.assertIsNone(msb.max_speed_text(False, True, 64.4, False))

  def test_armed_shows_the_dash(self):
    self.assertEqual(msb.DASH, msb.max_speed_text(True, False, 255, False))
    self.assertEqual(msb.DASH, msb.max_speed_text(True, False, 64.4, False))

  def test_engaged_without_a_speed_shows_the_dash(self):
    self.assertEqual(msb.DASH, msb.max_speed_text(True, True, 255, False))
    self.assertEqual(msb.DASH, msb.max_speed_text(True, True, 0, False))
    self.assertEqual(msb.DASH, msb.max_speed_text(True, True, -1, False))

  def test_engaged_shows_mph(self):
    self.assertEqual("40", msb.max_speed_text(True, True, 64.37, False))
    self.assertEqual("18", msb.max_speed_text(True, True, 28.97, False))
    self.assertEqual("65", msb.max_speed_text(True, True, 104.6, False))

  def test_engaged_shows_kph_when_metric(self):
    self.assertEqual("64", msb.max_speed_text(True, True, 64.37, True))
    self.assertEqual("100", msb.max_speed_text(True, True, 100.0, True))

  def test_constants_match_upstream(self):
    up = _read(UPSTREAM_HUD)
    self.assertRegex(up, r"(?m)^SET_SPEED_NA = 255$")
    self.assertRegex(up, r"(?m)^KM_TO_MILE = 0\.621371$")
    self.assertIn(f"CRUISE_DISABLED_CHAR = '{msb.DASH}'", up)


class TestMaxSpeedWiring(unittest.TestCase):
  def setUp(self):
    self.hud = _read(HUD)

  def test_personality_popup_stays_off(self):
    # the no-op _draw_set_speed also swallows upstream's following-distance pop-up, so it is only safe while that is gated off
    self.assertRegex(_read(UPSTREAM_HUD), r"(?m)^PERSONALITY_POPUP = False$")

  def test_upstream_popup_is_a_no_op(self):
    fn = _method(self.hud, "_draw_set_speed", "HudRendererSP")
    self.assertIsNotNone(fn)
    body = [s for s in fn.body if not (isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant))]
    self.assertEqual(1, len(body))
    self.assertIsInstance(body[0], ast.Return)
    self.assertIsNone(body[0].value)

  def test_upstream_alpha_lives_in_the_popup(self):
    # drawing_top_icons() reads _set_speed_alpha, which upstream writes only inside _draw_set_speed: the no-op keeps it 0
    up = _read(UPSTREAM_HUD)
    writes = re.findall(r"self\._set_speed_alpha = ", up)
    self.assertEqual(2, len(writes), "__init__ + _draw_set_speed")
    self.assertIn("self._set_speed_alpha = ", ast.get_source_segment(up, _method(up, "_draw_set_speed")))

  def test_box_drawn_after_super_and_before_the_glyphs(self):
    render = ast.get_source_segment(self.hud, _method(self.hud, "_render", "HudRendererSP"))
    a = render.index("super()._render(rect)")
    b = render.index("self._draw_max_speed(rect)")
    c = render.index("self.blind_spot_indicators.render(rect)")
    self.assertLess(a, b)
    self.assertLess(b, c)

  def test_box_hides_with_alerts(self):
    draw = ast.get_source_segment(self.hud, _method(self.hud, "_draw_max_speed", "HudRendererSP"))
    self.assertIn("if text is None or not self._can_draw_top_icons:", draw)

  def test_state_inputs(self):
    upd = ast.get_source_segment(self.hud, _method(self.hud, "_update_state", "HudRendererSP"))
    self.assertIn("car_state.cruiseState.available, sm['selfdriveState'].enabled", upd)
    self.assertIn("car_state.vCruiseCluster, ui_state.is_metric", upd)
    self.assertIn('ui_state.received_since_started("carState")', upd)


if __name__ == "__main__":
  unittest.main()
