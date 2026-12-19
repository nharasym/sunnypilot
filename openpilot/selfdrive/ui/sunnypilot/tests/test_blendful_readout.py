"""
HL-FEAT(blendful-readout): the comma four's Blendful number box, brought back after sunnypilot #2172 removed it, shown while
BlendfulReadout is on; compact (190 x 40) since r90. Drives the REAL BlendfulRenderer with fake messages and records the
raylib draw calls instead of drawing. Needs raylib_nb (DEVICE ONLY: 'FAIL import' on the Mac). No window; reads but never
writes real params; importing ui_state opens the UI SubMaster, like test_lane_change_arrow.
"""
import unittest
from contextlib import ExitStack, contextmanager
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.sunnypilot.onroad import blendful
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
from openpilot.selfdrive.ui.ui_state import ui_state

RECT = rl.Rectangle(0, 0, 536, 240)  # box: x 173..363, y 10..50, centre 268; bar half width 71 px
NO_LINES = SimpleNamespace(_lane_lines=[None, SimpleNamespace(raw_points=np.empty((0, 3), dtype=np.float32)),
                                        SimpleNamespace(raw_points=np.empty((0, 3), dtype=np.float32))])
LINE_PER_SIZE = 1.16  # raylib's line height for a font size on the comma four (the UI's font scale)


def _measure(font, text, size, spacing):
  """measure_text_cached's stand-in: 20 px a character, raylib's line height."""
  return SimpleNamespace(x=20 * len(text), y=size * LINE_PER_SIZE)


class FakeSM(dict):
  def __init__(self):
    super().__init__()
    self.updated = {'modelDataV2SP': True}


class TestBlendfulReadout(unittest.TestCase):
  def setUp(self):
    self.calls = []
    self.sm = FakeSM()
    self.sm['carState'] = SimpleNamespace(vEgo=20.0)
    self.sm['modelV2'] = SimpleNamespace(laneLineStds=[0.1] * 4)
    self._blendful(curvature=0.0)
    with self._ui():
      self.r = blendful.BlendfulRenderer(rect_relative=True)  # as the comma four builds it

  @contextmanager
  def _ui(self):
    """The fakes around the real renderer, for one with block. Every test runs inside one: the gate shim calls setUp and the
    test and nothing after it, so a patch started in setUp would stay on for every later module of the gate."""
    def rec(name):
      return lambda *a: self.calls.append((name, a))
    fake_rl = SimpleNamespace(Rectangle=rl.Rectangle, Vector2=rl.Vector2, Color=rl.Color,
                              draw_rectangle_rounded=rec('rounded'), draw_text_ex=rec('text'),
                              draw_triangle_fan=rec('triangle'), draw_rectangle=rec('rect'))
    with ExitStack() as stack:
      for patcher in (patch.object(blendful, 'rl', fake_rl),
                      patch.object(blendful, 'draw_polygon', rec('polygon')),
                      patch.object(blendful, 'measure_text_cached', _measure),
                      patch.object(blendful.gui_app, 'font', return_value='bold'),
                      patch.object(UIStateSP, 'lateral_active', lambda _ui_state: True),
                      patch.object(ui_state, 'sm', self.sm),
                      patch.object(ui_state, 'blendful_readout', True)):  # also fails if UIStateSP no longer declares it
        stack.enter_context(patcher)
      yield

  def _blendful(self, curvature, trust=0.8):
    self.sm['modelDataV2SP'] = SimpleNamespace(blendfulTrust=trust, blendfulCurvature=curvature, blendfulLeftProb=0.9,
                                               blendfulRightProb=0.9, blendfulLaneWidth=3.6)

  def _settle(self, r=None, frames=100):  # 5 s of 20 Hz frames
    for _ in range(frames):
      (r or self.r).update(NO_LINES, 0)

  def _show(self, pull, trust=1.0, alpha=1.0, r=None, rect=RECT):
    r = r or self.r
    r._pull_display.x, r._trust_display.x, r._alpha.x, r._trust = pull, trust, alpha, trust
    r._center_points = np.ones((4, 2), dtype=np.float32)
    self.calls.clear()
    r.draw(rect)

  def _drawn(self, name):
    return [a for n, a in self.calls if n == name]

  def _text(self):
    texts = self._drawn('text')
    return texts[0][1] if texts else None

  def _rgb(self, color):
    return (color.r, color.g, color.b)

  def _xywh(self, rect):
    return (rect.x, rect.y, rect.width, rect.height)

  def test_number_is_the_pull_in_cm_at_the_lookahead(self):
    with self._ui():
      self._blendful(curvature=2e-4)  # 20 m/s: lookahead 30 m, 2e-4 * 30^2 / 2 = 0.09 m
      self._settle()
      self.assertAlmostEqual(self.r._pull_display.x, 0.09, places=3)
      self._show(self.r._pull_display.x)
      self.assertEqual(self._text(), "9")

  def test_slow_speeds_use_the_10_m_minimum_lookahead(self):
    with self._ui():
      self.sm['carState'] = SimpleNamespace(vEgo=3.0)  # 1.5 s * 3 m/s = 4.5 m, below the 10 m floor
      self._blendful(curvature=1e-3)
      self._settle()
      self.assertAlmostEqual(self.r._pull_display.x, 0.05, places=3)

  def test_pull_right_lights_the_right_arrow(self):
    with self._ui():
      self._show(0.09)  # +curvature = right in the model frame
      left, right = self._drawn('triangle')
      self.assertEqual(self._rgb(left[2]), (255, 255, 255))
      self.assertEqual(self._rgb(right[2]), blendful.BLENDFUL_COLOR)
      self.assertEqual(right[2].a, int(0.9 * 255))  # full brightness from 10 cm

  def test_pull_left_lights_the_left_arrow_and_shows_the_same_number(self):
    with self._ui():
      self._show(-0.09)
      left, right = self._drawn('triangle')
      self.assertEqual(self._rgb(left[2]), blendful.BLENDFUL_COLOR)
      self.assertEqual(self._rgb(right[2]), (255, 255, 255))
      self.assertEqual(self._text(), "9")

  def test_bar_fills_from_the_centre_toward_the_pull(self):
    with self._ui():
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
    with self._ui():
      with patch.object(ui_state, 'blendful_readout', False):
        self._show(0.09)
      self.assertEqual(len(self._drawn('polygon')), 1)
      self.assertEqual(self._drawn('text') + self._drawn('rounded') + self._drawn('triangle'), [])

  def test_switching_on_mid_drive_shows_the_current_number(self):
    with self._ui():
      self._blendful(curvature=2e-4)
      with patch.object(ui_state, 'blendful_readout', False):
        self._settle()
      self._show(self.r._pull_display.x)
      self.assertEqual(self._text(), "9")

  def test_the_real_renderers_build_it_that_way(self):
    # the comma four gets the box only through its init order: mici ModelRenderer.__init__ runs super().__init__() (the 3X
    # mixin builds readout=False), then the comma four mixin, which rebuilds it with the box on. Build the real ones.
    with self._ui():
      from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer as MiciModelRenderer
      from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer as TiciModelRenderer
      mici = MiciModelRenderer().blendful
      self.assertTrue(mici._readout, "comma four renderer built without the number box")
      self.assertTrue(mici._rect_relative)
      self.assertFalse(TiciModelRenderer().blendful._readout)

  def test_comma_3x_renderer_never_draws_the_box(self):
    with self._ui():
      tici = blendful.BlendfulRenderer(readout=False)
      self._blendful(curvature=2e-4)
      self._settle(tici)
      self.assertEqual(tici._pull_display.x, 0.0)
      self._show(0.09, r=tici)
      self.assertIsNone(self._text())

  def test_nothing_without_lateral_control(self):
    with self._ui():
      with patch.object(UIStateSP, 'lateral_active', lambda _ui_state: False):
        self._show(0.09)
      self.assertEqual(self.calls, [])

  def test_no_box_without_both_lane_lines(self):
    with self._ui():
      self._blendful(curvature=2e-4)
      self._settle()
      self.calls.clear()
      self.r.draw(RECT)  # NO_LINES left no centre line to anchor the box
      self.assertEqual(self.calls, [])

  def test_numbers_only_move_on_new_blendful_frames(self):
    with self._ui():
      self._blendful(curvature=2e-4)
      self.sm.updated['modelDataV2SP'] = False
      self._settle()
      self.assertEqual(self.r._pull_display.x, 0.0)

  def test_box_fades_with_the_centre_line(self):
    with self._ui():
      self._show(0.09, alpha=0.5)
      self.assertEqual(self._drawn('rounded')[0][3].a, int(170 * 0.5))

  # HL-FEAT(blendful-readout) r90: the compact box (the owner: "Compress it, width is fine"):
  # 190 x 40 at the old spot, number size 26 on a line centred 16 px down, arrows 11 x 15, pull bar 3 px thick 8 px above the bottom

  def test_box_is_190_by_40_at_the_top_centre(self):
    with self._ui():
      self._show(0.09)
      box, roundness, segments, color = self._drawn('rounded')[0]
      self.assertEqual((173.0, 10.0, 190.0, 40.0), self._xywh(box))
      self.assertEqual((0.5, 12), (roundness, segments))  # corners of radius 0.5 * 40 / 2 = 10 px
      self.assertEqual((0, 0, 0, 170), (color.r, color.g, color.b, color.a))

  def test_box_follows_the_view_it_is_drawn_in(self):
    with self._ui():
      self._show(0.09, rect=rl.Rectangle(30, 6, 400, 228))  # as before r90: centred in the view (x 230), 10 px below its top (y 16)
      box, bar = (shape[0] for shape in self._drawn('rounded')[:2])
      number = self._drawn('text')[0][2]
      left, right = (points for points, _, _ in self._drawn('triangle'))
      self.assertEqual((135.0, 16.0, 190.0, 40.0), self._xywh(box))
      self.assertAlmostEqual(number.x, 230.0 - 20 / 2, places=3)
      self.assertAlmostEqual(number.y, 16.0 + 16 - 26 * LINE_PER_SIZE / 2, places=3)
      self.assertEqual(((153.0, 32.0), (307.0, 32.0)), ((left[0].x, left[0].y), (right[2].x, right[2].y)))  # the two arrow tips
      self.assertEqual((159.0, 48.0, 142.0, 3.0), self._xywh(bar))

  def test_number_is_size_26_on_a_line_centred_16_px_down(self):
    with self._ui():
      self._show(0.09)
      font, text, pos, size, spacing, color = self._drawn('text')[0]
      self.assertEqual(("bold", "9", 26, 0), (font, text, size, spacing))
      self.assertAlmostEqual(pos.x, 268.0 - 20 / 2, places=3)                    # centred on the box
      self.assertAlmostEqual(pos.y, 26.0 - 26 * LINE_PER_SIZE / 2, places=3)     # its 30.16 px line centred on y 26 = 10 + 16
      self.assertEqual((255, 255, 255, 255), (color.r, color.g, color.b, color.a))
      self._show(1.234)  # three digits stay centred
      self.assertEqual("123", self._text())
      self.assertAlmostEqual(self._drawn('text')[0][2].x, 268.0 - 60 / 2, places=3)

  def test_arrows_are_11_wide_and_15_high(self):
    with self._ui():
      self._show(0.09)
      left, right = self._drawn('triangle')
      self.assertEqual([(191.0, 26.0), (202.0, 33.5), (202.0, 18.5)], [(p.x, p.y) for p in left[0]])   # tip 18 px inside the left edge
      self.assertEqual([(334.0, 18.5), (334.0, 33.5), (345.0, 26.0)], [(p.x, p.y) for p in right[0]])  # tip 18 px inside the right edge
      self.assertEqual((3, 3), (left[1], right[1]))

  def test_bar_is_3_px_thick_8_px_above_the_bottom_edge(self):
    with self._ui():
      self._show(0.25)
      _, bar, fill = self._drawn('rounded')
      self.assertEqual((197.0, 42.0, 142.0, 3.0), self._xywh(bar[0]))  # 24 px in from both sides; the box ends at y 50
      self.assertEqual((1.0, 6), (bar[1], bar[2]))                     # round ends
      self.assertEqual((42.0, 3.0), (fill[0].y, fill[0].height))
      tick, = self._drawn('rect')
      self.assertEqual((267, 40, 2, 7), tick[:4])                      # the centre tick stands 2 px over the bar on both sides

  def test_nothing_leaves_the_box(self):
    with self._ui():
      for pull in (-1.0, 1.0):  # a full bar on either side
        self._show(pull)
        box = self._drawn('rounded')[0][0]
        left, top, right, bottom = box.x, box.y, box.x + box.width, box.y + box.height
        for shape in self._drawn('rounded')[1:]:
          x, y, w, h = self._xywh(shape[0])
          self.assertTrue(left <= x and x + w <= right and top <= y and y + h <= bottom, (pull, x, y, w, h))
        for points, _, _ in self._drawn('triangle'):
          for p in points:
            self.assertTrue(left <= p.x <= right and top <= p.y <= bottom, (pull, p.x, p.y))
        x, y, w, h = self._drawn('rect')[0][:4]
        self.assertTrue(left <= x and x + w <= right and top <= y and y + h <= bottom, (pull, x, y, w, h))
        number, bar_top = self._drawn('text')[0][2], self._drawn('rounded')[1][0].y
        self.assertTrue(top <= number.y and number.y + 26 * LINE_PER_SIZE <= bar_top, (pull, number.y))  # the number's line ends above the bar


if __name__ == "__main__":
  unittest.main()
