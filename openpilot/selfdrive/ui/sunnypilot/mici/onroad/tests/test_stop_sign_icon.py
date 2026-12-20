"""HL-FEAT(stop-sign): the stop-sign icon's view logic (stop_sign_icon.py) and source contracts on its wiring (hud_renderer.py
imports raylib_nb, which the gate shim and the Mac cannot load). No params, no sockets."""
import math
import os
import unittest

from openpilot.cereal import custom
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import max_speed_badge as msb
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import stop_sign_icon as ssi

HERE = os.path.dirname(os.path.abspath(__file__))
HUD = os.path.join(HERE, os.pardir, "hud_renderer.py")
UI_STATE_SP = os.path.join(HERE, *[os.pardir] * 3, "ui_state.py")


class TestStopSignIcon(unittest.TestCase):
  def test_states(self):
    self.assertIsNone(ssi.icon_state(True, False, True, "idle"))
    self.assertEqual(ssi.icon_state(True, True, True, "idle"), ssi.HOLLOW)
    self.assertEqual(ssi.icon_state(True, True, True, "confirm"), ssi.HOLLOW)
    self.assertEqual(ssi.icon_state(True, True, False, "off"), ssi.HOLLOW)       # the braking switch off: only ever hollow
    self.assertIsNone(ssi.icon_state(False, True, True, "idle"))                 # a dead carStateSP shows nothing
    for st in ("approach", "final", "queue", "hold"):
      self.assertEqual(ssi.icon_state(True, True, True, st), ssi.SOLID)
      self.assertEqual(ssi.icon_state(False, False, True, st), ssi.SOLID)        # the camera dropped it in the last metres
      self.assertIsNone(ssi.icon_state(False, False, False, st))                 # a dead plan message is never solid
    for st in ("off", "idle", "confirm", "released", "rampOut", "faulted"):
      self.assertIsNone(ssi.icon_state(True, False, True, st))

  def test_hold_caption(self):
    self.assertEqual(ssi.hold_caption(True, "hold"), "tap gas to go")
    for st in ("off", "idle", "confirm", "approach", "final", "queue", "released", "rampOut", "faulted"):
      self.assertIsNone(ssi.hold_caption(True, st))
    self.assertIsNone(ssi.hold_caption(False, "hold"))                           # a dead plan message shows no caption
    # the OK wording only once the button really releases the hold
    self.assertFalse(ssi.OK_BUTTON_RELEASES)
    self.assertEqual(ssi.CAPTION_GAS_OR_OK, "tap gas or press ok on wheel to go")
    self.assertGreaterEqual(ssi.CAPTION_Y, 0)
    self.assertLess(ssi.CAPTION_Y + ssi.CAPTION_SIZE * 1.2 + 2 * ssi.CAPTION_PAD_Y, msb.Y)   # clear of the MAX box row

  def test_no_alert_is_raised_for_a_stop(self):
    with open(os.path.join(HERE, *[os.pardir] * 6, "sunnypilot", "selfdrive", "controls", "lib", "stop_assist", "stop_sign.py")) as f:
      src = f.read()
    self.assertIn("if not self._faulted:\n      return\n    event = int(custom.OnroadEventSP.EventName.stopSign)", src)

  def test_stopping_states_exist_in_the_schema(self):
    names = custom.LongitudinalPlanSP.StopSign.State.schema.enumerants
    for st in ssi.STOPPING_STATES:
      self.assertIn(st, names)
    self.assertEqual(str(custom.LongitudinalPlanSP.new_message().stopSign.state), "off")
    self.assertFalse(custom.CarStateSP.new_message().stopSignCam)

  def test_geometry_sits_right_of_the_max_box_inside_the_view(self):
    pts = ssi.octagon(ssi.CX, ssi.CY, ssi.R)
    self.assertEqual(len(pts), 8)
    self.assertGreaterEqual(min(x for x, _ in pts), msb.X + msb.W + 4)
    self.assertLessEqual(max(x for x, _ in pts), 160)
    self.assertGreaterEqual(min(y for _, y in pts), msb.Y)
    self.assertLessEqual(max(y for _, y in pts), msb.Y + msb.H)
    self.assertAlmostEqual(pts[5][1], pts[6][1])                                 # a flat top
    for x, y in pts:
      self.assertAlmostEqual(math.hypot(x - ssi.CX, y - ssi.CY), ssi.R)

  def test_wiring(self):
    with open(HUD) as f:
      hud = f.read()
    self.assertIn("sm['carStateSP'].stopSignCam", hud)
    self.assertIn("sm['longitudinalPlanSP'].stopSign.state", hud)
    self.assertIn("if state is None or not self._can_draw_top_icons:", hud)
    self.assertIn("if text is None or not self._can_draw_top_icons:", hud)
    self.assertIn("self._draw_stop_caption(rect)", hud)
    r = hud.index("  def _render(self")
    self.assertLess(hud.index("self._draw_stop_sign(rect)", r), hud.index("self.blind_spot_indicators.render(rect)", r))
    with open(UI_STATE_SP) as f:
      ui = f.read()
    self.assertIn('"longitudinalPlanSP"', ui)
    self.assertIn('"carStateSP"', ui)


if __name__ == "__main__":
  unittest.main()
