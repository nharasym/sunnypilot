"""
HL-FEAT(blendful-readout): the comma four's Blendful number box, as it was before sunnypilot #2172, shown while
BlendfulReadout is on. Drives the REAL BlendfulRenderer with fake messages and records the raylib draw calls instead of
drawing. Needs raylib_nb (DEVICE ONLY: 'FAIL import' on the Mac). No window; reads but never writes real params; importing
ui_state opens the UI SubMaster, like test_lane_change_arrow.
"""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.sunnypilot.onroad import blendful
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
from openpilot.selfdrive.ui.ui_state import ui_state

RECT = rl.Rectangle(0, 0, 536, 240)  # box: x 173..363, centre 268; bar half width 71 px
NO_LINES = SimpleNamespace(_lane_lines=[None, SimpleNamespace(raw_points=np.empty((0, 3), dtype=np.float32)),
                                        SimpleNamespace(raw_points=np.empty((0, 3), dtype=np.float32))])


class FakeSM(dict):
  def __init__(self):
    super().__init__()
    self.updated = {'modelDataV2SP': True}


class TestBlendfulReadout(unittest.TestCase):
  def setUp(self):
    self.calls = []
    def rec(name):
      return lambda *a: self.calls.append((name, a))
    fake_rl = SimpleNamespace(Rectangle=rl.Rectangle, Vector2=rl.Vector2, Color=rl.Color,
                              draw_rectangle_rounded=rec('rounded'), draw_text_ex=rec('text'),
                              draw_triangle_fan=rec('triangle'), draw_rectangle=rec('rect'))
    self.sm = FakeSM()
    self.sm['carState'] = SimpleNamespace(vEgo=20.0)
    self.sm['modelV2'] = SimpleNamespace(laneLineStds=[0.1] * 4)
    self._blendful(curvature=0.0)
    for patcher in (patch.object(blendful, 'rl', fake_rl),
                    patch.object(blendful, 'draw_polygon', rec('polygon')),
                    patch.object(blendful, 'measure_text_cached', lambda font, text, size, spacing: SimpleNamespace(x=20 * len(text))),
                    patch.object(blendful.gui_app, 'font', return_value='bold'),
                    patch.object(UIStateSP, 'lateral_active', lambda _ui_state: True),
                    patch.object(ui_state, 'sm', self.sm),
                    patch.object(ui_state, 'blendful_readout', True)):  # also fails if UIStateSP no longer declares it
      patcher.start()
      self.addCleanup(patcher.stop)
    self.r = blendful.BlendfulRenderer(rect_relative=True)  # as the comma four builds it

  def _blendful(self, curvature, trust=0.8):
    self.sm['modelDataV2SP'] = SimpleNamespace(blendfulTrust=trust, blendfulCurvature=curvature, blendfulLeftProb=0.9,
                                               blendfulRightProb=0.9, blendfulLaneWidth=3.6)

  def _settle(self, r=None, frames=100):  # 5 s of 20 Hz frames
    for _ in range(frames):
      (r or self.r).update(NO_LINES, 0)

  def _show(self, pull, trust=1.0, alpha=1.0, r=None):
    r = r or self.r
    r._pull_display.x, r._trust_display.x, r._alpha.x, r._trust = pull, trust, alpha, trust
    r._center_points = np.ones((4, 2), dtype=np.float32)
    self.calls.clear()
    r.draw(RECT)

  def _drawn(self, name):
    return [a for n, a in self.calls if n == name]

  def _text(self):
    texts = self._drawn('text')
    return texts[0][1] if texts else None

  def _rgb(self, color):
    return (color.r, color.g, color.b)

  def test_number_is_the_pull_in_cm_at_the_lookahead(self):
    self._blendful(curvature=2e-4)  # 20 m/s: lookahead 30 m, 2e-4 * 30^2 / 2 = 0.09 m
    self._settle()
    self.assertAlmostEqual(self.r._pull_display.x, 0.09, places=3)
    self._show(self.r._pull_display.x)
    self.assertEqual(self._text(), "9")

  def test_slow_speeds_use_the_10_m_minimum_lookahead(self):
    self.sm['carState'] = SimpleNamespace(vEgo=3.0)  # 1.5 s * 3 m/s = 4.5 m, below the 10 m floor
    self._blendful(curvature=1e-3)
    self._settle()
    self.assertAlmostEqual(self.r._pull_display.x, 0.05, places=3)

  def test_pull_right_lights_the_right_arrow(self):
    self._show(0.09)  # +curvature = right in the model frame
    left, right = self._drawn('triangle')
    self.assertEqual(self._rgb(left[2]), (255, 255, 255))
    self.assertEqual(self._rgb(right[2]), blendful.BLENDFUL_COLOR)
    self.assertEqual(right[2].a, int(0.9 * 255))  # full brightness from 10 cm

  def test_pull_left_lights_the_left_arrow_and_shows_the_same_number(self):
    self._show(-0.09)
    left, right = self._drawn('triangle')
    self.assertEqual(self._rgb(left[2]), blendful.BLENDFUL_COLOR)
    self.assertEqual(self._rgb(right[2]), (255, 255, 255))
    self.assertEqual(self._text(), "9")

  def test_bar_fills_from_the_centre_toward_the_pull(self):
    self._show(0.25)  # sqrt scale: 25 cm fills half of one side, 1 m all of it
    fill = self._drawn('rounded')[2][0]
    self.assertAlmostEqual(fill.x, 268.0, places=3)
    self.assertAlmostEqual(fill.width, 35.5, places=3)
    self._show(-0.25)
    fill = self._drawn('rounded')[2][0]
    self.assertAlmostEqual(fill.x, 268.0 - 35.5, places=3)
    self._show(0.0001)  # under a pixel: box and empty bar only
    self.assertEqual(len(self._drawn('rounded')), 2)

  def test_switch_off_hides_the_box_but_keeps_the_centre_line(self):
    with patch.object(ui_state, 'blendful_readout', False):
      self._show(0.09)
    self.assertEqual(len(self._drawn('polygon')), 1)
    self.assertEqual(self._drawn('text') + self._drawn('rounded') + self._drawn('triangle'), [])

  def test_switching_on_mid_drive_shows_the_current_number(self):
    self._blendful(curvature=2e-4)
    with patch.object(ui_state, 'blendful_readout', False):
      self._settle()
    self._show(self.r._pull_display.x)
    self.assertEqual(self._text(), "9")

  def test_the_real_renderers_build_it_that_way(self):
    # the comma four gets the box only through its init order: mici ModelRenderer.__init__ runs super().__init__() (the 3X
    # mixin builds readout=False), then the comma four mixin, which rebuilds it with the box on. Build the real ones.
    from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer as MiciModelRenderer
    from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer as TiciModelRenderer
    mici = MiciModelRenderer().blendful
    self.assertTrue(mici._readout, "comma four renderer built without the number box")
    self.assertTrue(mici._rect_relative)
    self.assertFalse(TiciModelRenderer().blendful._readout)

  def test_comma_3x_renderer_never_draws_the_box(self):
    tici = blendful.BlendfulRenderer(readout=False)
    self._blendful(curvature=2e-4)
    self._settle(tici)
    self.assertEqual(tici._pull_display.x, 0.0)
    self._show(0.09, r=tici)
    self.assertIsNone(self._text())

  def test_nothing_without_lateral_control(self):
    with patch.object(UIStateSP, 'lateral_active', lambda _ui_state: False):
      self._show(0.09)
    self.assertEqual(self.calls, [])

  def test_no_box_without_both_lane_lines(self):
    self._blendful(curvature=2e-4)
    self._settle()
    self.calls.clear()
    self.r.draw(RECT)  # NO_LINES left no centre line to anchor the box
    self.assertEqual(self.calls, [])

  def test_numbers_only_move_on_new_blendful_frames(self):
    self._blendful(curvature=2e-4)
    self.sm.updated['modelDataV2SP'] = False
    self._settle()
    self.assertEqual(self.r._pull_display.x, 0.0)

  def test_box_fades_with_the_centre_line(self):
    self._show(0.09, alpha=0.5)
    self.assertEqual(self._drawn('rounded')[0][3].a, int(170 * 0.5))


if __name__ == "__main__":
  unittest.main()
