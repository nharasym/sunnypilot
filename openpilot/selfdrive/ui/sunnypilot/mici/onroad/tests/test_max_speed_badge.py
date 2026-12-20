"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(max-speed-badge): the always-on max-speed box (max_speed_badge.py, drawn by the fork's mici hud_renderer.py). Pure tests
# of the state mapping; source contracts on the wiring (hud_renderer imports raylib_nb, which the on-device gate shim and the Mac
# cannot load). Nothing here touches params or sockets.
# HL-FEAT(low-set-speed): the red state, the comma's own speed below the car's lowest set speed (TestLowSpeedView, TestBoxStyle,
# TestLowSpeedWiring). One test builds a CarStateSP message from the schema: the field the HUD reads must exist as a Float32.
import ast
import os
import re
import struct
import unittest

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import max_speed_badge as msb

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 7))
HUD = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "mici", "onroad", "hud_renderer.py")
UPSTREAM_HUD = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "mici", "onroad", "hud_renderer.py")
UI_STATE_SP = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "ui_state.py")
CRUISE = os.path.join(ROOT, "openpilot", "selfdrive", "car", "cruise.py")

CAR_18_KPH = 18 * CV.MPH_TO_KPH  # carState.vCruiseCluster with the car's own number on 18, where it sits under a lower speed
LOW_12 = 12 * CV.MPH_TO_MS       # carStateSP.cruiseLowSpeedCluster as the Toyota port publishes it: whole dash mph, in m/s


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


def _float32(value):
  """The value as a Float32 field carries it."""
  return struct.unpack("f", struct.pack("f", value))[0]


class TestLowSpeedView(unittest.TestCase):
  """HL-FEAT(low-set-speed): max_speed_view, the red state on top of max_speed_text."""

  def _view(self, low, trusted=True, available=True, engaged=True, car_kph=CAR_18_KPH, is_metric=False):
    return msb.max_speed_view(available, engaged, car_kph, is_metric, low, trusted)

  def test_without_a_low_speed_the_view_is_the_car_text(self):
    for args in ((False, False, 255, False), (False, True, 64.37, False), (True, False, 255, False), (True, False, 64.37, False),
                 (True, True, 255, False), (True, True, 64.37, False), (True, True, 64.37, True)):
      want = msb.MaxSpeedView(msb.max_speed_text(*args), False)
      self.assertEqual(want, msb.max_speed_view(*args), args)  # the two new arguments default to "no low speed"
      self.assertEqual(want, msb.max_speed_view(*args, 0.0, True), args)
    self.assertEqual(msb.MaxSpeedView(None, False), msb.MaxSpeedView())  # what the HUD holds before the first carState

  def test_engaged_with_a_trusted_low_speed_is_the_red_number(self):
    self.assertEqual(msb.MaxSpeedView("12", True), self._view(LOW_12))

  def test_every_low_speed_shows_its_own_mph(self):
    # 5..17 is the whole range the comma can hold; the wire is a Float32
    for mph in range(5, 18):
      self.assertEqual(msb.MaxSpeedView(str(mph), True), self._view(_float32(mph * CV.MPH_TO_MS)), mph)

  def test_a_metric_comma_shows_kph(self):
    self.assertEqual(msb.MaxSpeedView("19", True), self._view(LOW_12, is_metric=True))  # 12 mph = 19.31 km/h
    self.assertEqual(msb.MaxSpeedView("25", True), self._view(_float32(25 / 3.6), is_metric=True))

  def test_it_rounds_to_the_nearest_number(self):
    self.assertEqual("12", self._view(12.4 / msb.KM_TO_MILE / msb.MS_TO_KPH).text)
    self.assertEqual("13", self._view(12.6 / msb.KM_TO_MILE / msb.MS_TO_KPH).text)
    self.assertEqual("19", self._view(19.4 / msb.MS_TO_KPH, is_metric=True).text)
    self.assertEqual("20", self._view(19.6 / msb.MS_TO_KPH, is_metric=True).text)

  def test_same_unit_maths_as_the_car_number(self):
    # m/s -> km/h -> the comma's unit, the car number's own two steps (KM_TO_MILE is cut to six digits). Just past 13.5 and 15.5
    # mph is where a straight m/s -> mph factor rounds the other way (13.49999 -> 13 here, 13.500002 -> 14 there)
    for ms in (5 * CV.MPH_TO_MS, LOW_12, 13.5 * CV.MPH_TO_MS, 13.500002 * CV.MPH_TO_MS, 15.500002 * CV.MPH_TO_MS, 17 * CV.MPH_TO_MS, 3.0, 6.9):
      for is_metric in (False, True):
        car_text = msb.max_speed_text(True, True, ms * CV.MS_TO_KPH, is_metric)
        self.assertEqual(msb.MaxSpeedView(car_text, True), self._view(ms, is_metric=is_metric), (ms, is_metric))
    self.assertEqual("13", self._view(13.500002 * CV.MPH_TO_MS).text)
    self.assertEqual("15", self._view(15.500002 * CV.MPH_TO_MS).text)

  def test_ms_to_kph_is_the_factor_cruise_uses(self):
    self.assertEqual(CV.MS_TO_KPH, msb.MS_TO_KPH)
    self.assertIn("self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH", _read(CRUISE))

  def test_the_red_number_does_not_depend_on_the_car_number(self):
    for car_mph in (18, 19, 40):
      self.assertEqual(msb.MaxSpeedView("12", True), self._view(LOW_12, car_kph=car_mph * CV.MPH_TO_KPH), car_mph)

  def test_above_18_the_comma_number_is_red_too(self):
    # r93: after "+" past 18 the comma keeps holding its own number while the car's is higher, and the box stays red
    for mph, car_mph in ((19, 27), (25, 33), (40, 48)):
      self.assertEqual(msb.MaxSpeedView(str(mph), True), self._view(_float32(mph * CV.MPH_TO_MS), car_kph=car_mph * CV.MPH_TO_KPH), mph)

  def test_a_dead_or_invalid_message_shows_the_car_number(self):
    self.assertEqual(msb.MaxSpeedView("18", False), self._view(LOW_12, trusted=False))
    self.assertEqual(msb.MaxSpeedView("29", False), self._view(LOW_12, trusted=False, is_metric=True))

  def test_zero_or_negative_shows_the_car_number(self):
    for low in (0.0, -0.0, -LOW_12, -1e-9):
      self.assertEqual(msb.MaxSpeedView("18", False), self._view(low), low)

  def test_nan_or_infinite_shows_the_car_number(self):
    # round() raises on both: the HUD would die on its next frame
    for low in (float("nan"), float("inf"), float("-inf")):
      self.assertEqual(msb.MaxSpeedView("18", False), self._view(low), low)

  def test_at_or_past_no_max_speed_shows_the_car_number(self):
    for low in (71.0, 1000.0):  # 255.6 km/h and up: not a set speed (SET_SPEED_NA), like the car's own 255
      self.assertEqual(msb.MaxSpeedView("18", False), self._view(low), low)
    self.assertEqual(msb.MaxSpeedView("157", True), self._view(70.0))  # 252 km/h: still read as a speed, however unlikely

  def test_not_engaged_keeps_the_dash(self):
    self.assertEqual(msb.MaxSpeedView(msb.DASH, False), self._view(LOW_12, engaged=False))

  def test_acc_main_off_keeps_the_box_hidden(self):
    self.assertEqual(msb.MaxSpeedView(None, False), self._view(LOW_12, available=False))
    self.assertEqual(msb.MaxSpeedView(None, False), self._view(LOW_12, available=False, engaged=False))

  def test_engaged_without_a_car_number_keeps_the_dash(self):
    # the red number only ever replaces the car's number
    for car_kph in (255, 0, -1):
      self.assertEqual(msb.MaxSpeedView(msb.DASH, False), self._view(LOW_12, car_kph=car_kph), car_kph)


class TestBoxStyle(unittest.TestCase):
  """HL-FEAT(low-set-speed): the colours of each state, the HUD's only source for them."""

  def test_armed_and_set_are_the_colours_the_box_always_had(self):
    # the literals the HUD drew with before the styles moved here: fill alpha 110 / 150 on black, ring alpha 45 / 70 on white,
    # "MAX" alpha 110 / 170, number alpha 120 / 255
    self.assertEqual(((0, 0, 0, 110), (255, 255, 255, 45), 110, 120), tuple(msb.STYLE_ARMED))
    self.assertEqual(((0, 0, 0, 150), (255, 255, 255, 70), 170, 255), tuple(msb.STYLE_SET))

  def test_low_is_the_approved_solid_red(self):
    self.assertEqual((214, 38, 38, 225), msb.STYLE_LOW.fill)
    self.assertEqual((255, 255, 255, 110), msb.STYLE_LOW.ring)
    self.assertEqual(220, msb.STYLE_LOW.label_alpha)
    self.assertEqual(255, msb.STYLE_LOW.number_alpha)

  def test_each_state_has_its_style(self):
    self.assertEqual(msb.STYLE_ARMED, msb.box_style(msb.max_speed_view(True, False, 255, False)))
    self.assertEqual(msb.STYLE_ARMED, msb.box_style(msb.max_speed_view(True, True, 255, False)))
    self.assertEqual(msb.STYLE_SET, msb.box_style(msb.max_speed_view(True, True, 64.37, False)))
    self.assertEqual(msb.STYLE_LOW, msb.box_style(msb.max_speed_view(True, True, CAR_18_KPH, False, LOW_12, True)))
    self.assertEqual(3, len({msb.STYLE_ARMED, msb.STYLE_SET, msb.STYLE_LOW}))

  def test_every_fail_safe_keeps_the_car_style(self):
    self.assertEqual(msb.STYLE_SET, msb.box_style(msb.max_speed_view(True, True, CAR_18_KPH, False, LOW_12, False)))
    self.assertEqual(msb.STYLE_SET, msb.box_style(msb.max_speed_view(True, True, CAR_18_KPH, False, 0.0, True)))
    self.assertEqual(msb.STYLE_SET, msb.box_style(msb.max_speed_view(True, True, CAR_18_KPH, False, float("nan"), True)))
    self.assertEqual(msb.STYLE_ARMED, msb.box_style(msb.max_speed_view(True, False, CAR_18_KPH, False, LOW_12, True)))

  def test_colours_are_bytes(self):
    # each goes straight into a raylib colour
    for style in (msb.STYLE_ARMED, msb.STYLE_SET, msb.STYLE_LOW):
      self.assertEqual((4, 4), (len(style.fill), len(style.ring)))
      for value in (*style.fill, *style.ring, style.label_alpha, style.number_alpha):
        self.assertIsInstance(value, int)
        self.assertTrue(0 <= value <= 255, style)


class TestLowSpeedWiring(unittest.TestCase):
  """HL-FEAT(low-set-speed): what the HUD feeds max_speed_view and draws from (source only, as in TestMaxSpeedWiring)."""

  def setUp(self):
    self.hud = _read(HUD)

  def test_hud_feeds_the_low_speed_and_whether_to_trust_it(self):
    upd = ast.get_source_segment(self.hud, _method(self.hud, "_update_state", "HudRendererSP"))
    self.assertIn("self._max_speed = (msb.max_speed_view(car_state.cruiseState.available, sm['selfdriveState'].enabled,", upd)
    self.assertIn("sm['carStateSP'].cruiseLowSpeedCluster, sm.alive['carStateSP'] and sm.valid['carStateSP'])", upd)
    self.assertIn('if ui_state.received_since_started("carState") else msb.MaxSpeedView())', upd)
    self.assertEqual(1, upd.count("carStateSP'].cruiseLowSpeedCluster"))
    self.assertNotIn("_max_speed_text", self.hud)  # the text-only state the view replaced

  def test_box_draws_the_view_with_the_pinned_styles(self):
    fn = _method(self.hud, "_draw_max_speed", "HudRendererSP")
    draw = ast.get_source_segment(self.hud, fn)
    self.assertIn("view = self._max_speed\n    text = view.text\n", draw)
    self.assertIn("style = msb.box_style(view)", draw)
    colours = sorted(ast.unparse(n) for n in ast.walk(fn) if isinstance(n, ast.Call) and ast.unparse(n.func) == "rl.Color")
    self.assertEqual(["rl.Color(*style.fill)", "rl.Color(*style.ring)", "rl.Color(255, 255, 255, style.label_alpha)",
                      "rl.Color(255, 255, 255, style.number_alpha)"], colours)

  def test_ui_subscribes_to_the_message(self):
    init = _method(_read(UI_STATE_SP), "__init__", "UIStateSP")
    lists = [n.value for n in ast.walk(init) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "self.sm_services_ext"]
    self.assertEqual(1, len(lists))
    self.assertIn("carStateSP", ast.literal_eval(lists[0]))

  def test_schema_has_the_field_the_hud_reads(self):
    # a renamed or re-typed field would raise in the HUD on its first driving frame
    msg = custom.CarStateSP.new_message()
    self.assertEqual(0.0, msg.as_reader().cruiseLowSpeedCluster)  # unset = no low speed: the box is the car's
    self.assertEqual(msb.MaxSpeedView("18", False), msb.max_speed_view(True, True, CAR_18_KPH, False, msg.as_reader().cruiseLowSpeedCluster, True))
    msg.cruiseLowSpeedCluster = LOW_12
    low = msg.as_reader().cruiseLowSpeedCluster
    self.assertEqual(_float32(LOW_12), low)
    self.assertEqual(msb.MaxSpeedView("12", True), msb.max_speed_view(True, True, CAR_18_KPH, False, low, True))


if __name__ == "__main__":
  unittest.main()
