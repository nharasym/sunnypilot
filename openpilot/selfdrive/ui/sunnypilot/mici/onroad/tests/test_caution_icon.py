"""HL-FEAT(weather-caution): the caution icon beside the gap bars. The view logic and the four shapes (caution_icon.py, pure)
and source contracts on its drawing (long_indicator.py imports raylib_nb, which the gate shim and the Mac cannot load).
No params, no sockets."""
import ast
import math
import os
import unittest
from itertools import pairwise

from openpilot.cereal import custom
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import caution_icon as ci
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import startup_phases as sp
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import gap_lock as G

HERE = os.path.dirname(os.path.abspath(__file__))
OURS = os.path.join(HERE, os.pardir, "long_indicator.py")
STOCK = os.path.join(HERE, *[os.pardir] * 4, "mici", "onroad", "long_indicator.py")
ICON = os.path.join(HERE, os.pardir, "caution_icon.py")
VIEW_W, VIEW_H = 536, 240
X_FROM_RIGHT, Y_SHIFT = 46, 60   # long_indicator.py's own (pinned below)
CX = VIEW_W - sp.BALL_LANE_PX - X_FROM_RIGHT - ci.DX
CY = ci.Y + Y_SHIFT


def _read(path):
  with open(path) as f:
    return f.read()


def _inside(test, pts, slack=0.0):
  for x, y in pts:
    test.assertLessEqual(abs(x - CX), ci.R + slack, (x, y))
    test.assertLessEqual(abs(y - CY), ci.R + slack, (x, y))


class TestKind(unittest.TestCase):
  def test_one_icon_per_level(self):
    self.assertIsNone(ci.icon_kind(0))
    self.assertEqual([ci.icon_kind(n) for n in (1, 2, 3, 4)], [ci.DROP, ci.FLAKE, ci.SKID, ci.HEAVY])
    self.assertEqual(len(set(ci.KINDS.values())), 4)

  def test_an_unknown_level_shows_nothing(self):
    for level in (-1, 5, 7, 255):
      self.assertIsNone(ci.icon_kind(level))

  def test_the_levels_are_the_schemas_and_the_alert_words(self):
    names = dict(custom.LongitudinalPlanSP.WeatherCaution.Level.schema.enumerants)
    self.assertEqual({names[n]: ci.KINDS[names[n]] for n in ("wet", "icy", "slip", "heavyWater")},
                     {1: ci.DROP, 2: ci.FLAKE, 3: ci.SKID, 4: ci.HEAVY})
    self.assertEqual(names["normal"], 0)
    self.assertEqual(set(ci.KINDS), set(G.LABELS))
    self.assertEqual(set(ci.KINDS), set(names.values()) - {0})   # every level but normal has an icon

  def test_colours(self):
    self.assertEqual(set(ci.COLORS), {ci.DROP, ci.FLAKE, ci.SKID, ci.HEAVY})
    self.assertEqual(len(set(ci.COLORS.values())), 3)
    self.assertEqual(ci.COLORS[ci.HEAVY], ci.COLORS[ci.DROP])   # both are water; the shape tells them apart
    for rgb in ci.COLORS.values():
      self.assertEqual(len(rgb), 3)
      self.assertTrue(all(0 <= c <= 255 for c in rgb))
    self.assertEqual(ci.ALPHA, 0.9)

  def test_the_module_is_pure(self):
    imports = [n for n in ast.walk(ast.parse(_read(ICON))) if isinstance(n, (ast.Import, ast.ImportFrom))]
    self.assertEqual([ast.unparse(n) for n in imports], ["import math"])
    self.assertNotIn("texture", _read(ICON))


class TestPlace(unittest.TestCase):
  def test_left_of_the_widest_bar_with_a_gap(self):
    self.assertGreaterEqual(ci.DX - ci.R - ci.BAR_HALF_WIDTH, 6)

  def test_inside_the_view(self):
    self.assertGreater(CX - ci.R, VIEW_W / 2)   # the right half
    self.assertLessEqual(CY + ci.R + ci.STROKE, VIEW_H)
    self.assertGreaterEqual(CY - ci.R, 0)

  def test_the_bars_it_sits_beside_are_where_this_file_says(self):
    stock = _read(STOCK)
    self.assertIn("(self._texture('distance_2', 40, 9), 138), (self._texture('distance_3', 48, 10), 155)]", stock)
    self.assertEqual((ci.Y, ci.BAR_HALF_WIDTH), (138, 48 // 2))
    ours = _read(OURS)
    self.assertIn(f"_X_FROM_RIGHT = {X_FROM_RIGHT} ", ours)
    self.assertIn(f"_Y_SHIFT = {Y_SHIFT} ", ours)


class TestDrop(unittest.TestCase):
  def setUp(self):
    self.shape = ci.drop(CX, CY, ci.R)
    self.pts = self.shape["outline"]

  def test_tip_on_top_round_part_on_the_bottom_edge(self):
    self.assertEqual(self.pts[0], (CX, CY - ci.R))
    self.assertAlmostEqual(max(y for _, y in self.pts), CY + ci.R, places=6)
    _inside(self, self.pts, 1e-6)

  def test_the_round_part(self):
    ox, oy = self.shape["centre"]
    for x, y in self.pts[1:]:
      self.assertAlmostEqual(math.hypot(x - ox, y - oy), self.shape["radius"], places=6)
    self.assertEqual(ox, CX)

  def test_mirrored_left_to_right(self):
    body = self.pts[1:]
    for (x1, y1), (x2, y2) in zip(body, reversed(body), strict=True):
      self.assertAlmostEqual(x1 - CX, CX - x2, places=6)
      self.assertAlmostEqual(y1, y2, places=6)

  def test_convex_so_a_fan_from_the_centre_fills_it(self):
    n = len(self.pts)
    turns = []
    for i in range(n):
      (ax, ay), (bx, by), (cx, cy) = self.pts[i], self.pts[(i + 1) % n], self.pts[(i + 2) % n]
      turns.append((bx - ax) * (cy - by) - (by - ay) * (cx - bx))
    self.assertTrue(all(t > -1e-9 for t in turns) or all(t < 1e-9 for t in turns), turns)

  def test_the_straight_sides_touch_the_round_part(self):
    # the tip, the first round point and the round part's centre make a right angle at the round point
    (tx, ty), (px, py), (ox, oy) = self.pts[0], self.pts[1], self.shape["centre"]
    self.assertAlmostEqual((tx - px) * (ox - px) + (ty - py) * (oy - py), 0.0, places=6)


class TestHeavy(unittest.TestCase):
  def setUp(self):
    self.shape = ci.heavy(CX, CY, ci.R)
    self.drop, self.wave = self.shape["drop"], self.shape["wave"]

  def test_a_smaller_drop_in_the_upper_part(self):
    pts = self.drop["outline"]
    self.assertEqual(pts[0], (CX, CY - ci.R))                           # its tip on the box's top edge
    self.assertAlmostEqual(max(y for _, y in pts), CY + 0.4 * ci.R, places=6)
    self.assertAlmostEqual(self.drop["radius"], 0.7 * ci.drop(CX, CY, ci.R)["radius"], places=6)
    self.assertEqual(self.drop["centre"][0], CX)
    _inside(self, pts, 1e-6)

  def test_the_drop_is_the_raindrops_own_shape(self):
    self.assertEqual(self.drop, ci.drop(CX, CY - 0.3 * ci.R, 0.7 * ci.R))

  def test_a_wave_line_two_waves_wide_along_the_bottom(self):
    self.assertEqual(len(self.wave), 17)
    xs, ys = [x for x, _ in self.wave], [y for _, y in self.wave]
    self.assertEqual(xs, sorted(xs))
    self.assertAlmostEqual(xs[0], CX - ci.R, places=6)
    self.assertAlmostEqual(xs[-1], CX + ci.R, places=6)
    mid = CY + 0.8 * ci.R
    crossings = sum(1 for a, b in pairwise(ys) if (a - mid) * (b - mid) < 0 or a == mid)
    self.assertGreaterEqual(crossings, 3)                                # up, down, up, down
    self.assertAlmostEqual(max(ys) - min(ys), 0.32 * ci.R, places=6)
    _inside(self, self.wave, 1e-6)

  def test_the_wave_is_clear_of_the_drop(self):
    self.assertGreater(min(y for _, y in self.wave) - max(y for _, y in self.drop["outline"]), ci.STROKE)

  def test_it_does_not_look_like_the_plain_raindrop(self):
    self.assertNotEqual(self.drop, ci.drop(CX, CY, ci.R))


class TestDim(unittest.TestCase):
  def test_half_strength(self):
    self.assertEqual(ci.FROZEN_DIM, 0.5)
    self.assertGreater(ci.ALPHA * ci.FROZEN_DIM, 0.3)   # still plainly there


class TestFlake(unittest.TestCase):
  def setUp(self):
    self.segs = ci.flake(CX, CY, ci.R)

  def test_six_arms_from_the_centre(self):
    arms = [s for s in self.segs if (s[0], s[1]) == (CX, CY)]
    self.assertEqual(len(arms), 6)
    angles = sorted(round(math.degrees(math.atan2(y2 - CY, x2 - CX))) % 360 for _, _, x2, y2 in arms)
    self.assertEqual(angles, [30, 90, 150, 210, 270, 330])
    for _, _, x2, y2 in arms:
      self.assertAlmostEqual(math.hypot(x2 - CX, y2 - CY), ci.R, places=6)

  def test_a_v_on_every_arm(self):
    self.assertEqual(len(self.segs), 18)
    ticks = [s for s in self.segs if (s[0], s[1]) != (CX, CY)]
    self.assertEqual(len(ticks), 12)
    for x1, y1, x2, y2 in ticks:
      self.assertAlmostEqual(math.hypot(x1 - CX, y1 - CY), 0.55 * ci.R, places=6)   # starts on its arm
      self.assertGreater(math.hypot(x2 - CX, y2 - CY), 0.55 * ci.R)                  # opens outward
      self.assertLess(math.hypot(x2 - CX, y2 - CY), ci.R)

  def test_inside_its_box(self):
    _inside(self, [(s[2], s[3]) for s in self.segs], 1e-6)


class TestSkid(unittest.TestCase):
  def setUp(self):
    self.shape = ci.skid(CX, CY, ci.R)

  def _corners(self, box):
    x, y, w, h = box
    self.assertGreater(w, 0)
    self.assertGreater(h, 0)
    return [(x, y), (x + w, y + h)]

  def test_every_part_inside_its_box(self):
    for key in ("cabin", "window", "body"):
      _inside(self, self._corners(self.shape[key]), 1e-6)
    for wheel in self.shape["wheels"]:
      _inside(self, self._corners(wheel), 1e-6)
    for mark in self.shape["marks"]:
      _inside(self, mark, 1e-6)

  def test_the_cabin_sits_on_the_body_and_is_narrower(self):
    cx, cy, cw, ch = self.shape["cabin"]
    bx, by, bw, _ = self.shape["body"]
    self.assertAlmostEqual(cy + ch, by, places=6)
    self.assertGreater(cx, bx)
    self.assertLess(cx + cw, bx + bw)
    self.assertAlmostEqual(cy, CY - ci.R, places=6)

  def test_the_window_is_inside_the_cabin(self):
    wx, wy, ww, wh = self.shape["window"]
    cx, cy, cw, ch = self.shape["cabin"]
    self.assertTrue(cx < wx and wx + ww < cx + cw and cy < wy and wy + wh < cy + ch)

  def test_two_wheels_under_the_body(self):
    bx, by, bw, bh = self.shape["body"]
    left, right = self.shape["wheels"]
    for x, y, w, _ in (left, right):
      self.assertAlmostEqual(y, by + bh, places=6)
      self.assertTrue(bx < x and x + w < bx + bw)
    self.assertAlmostEqual((left[0] + left[2] / 2) - CX, CX - (right[0] + right[2] / 2), places=6)

  def test_two_s_shaped_marks_below_the_wheels_down_to_the_bottom_edge(self):
    left, right = self.shape["marks"]
    wheels_bottom = self.shape["wheels"][0][1] + self.shape["wheels"][0][3]
    for mark in (left, right):
      self.assertEqual(len(mark), 9)
      self.assertGreater(mark[0][1], wheels_bottom)
      self.assertAlmostEqual(mark[-1][1], CY + ci.R, places=6)
      ys = [y for _, y in mark]
      self.assertEqual(ys, sorted(ys))
      xs = [x - mark[0][0] for x, _ in mark]
      self.assertGreater(max(xs), 1.0)    # swings right, then left: an S
      self.assertLess(min(xs), -1.0)
    for (x1, y1), (x2, y2) in zip(left, right, strict=True):
      self.assertAlmostEqual(x2 - x1, ci.R, places=6)
      self.assertAlmostEqual(y1, y2, places=6)


class TestLevelReader(unittest.TestCase):
  def _sm(self, alive=True, **weather):
    msg = custom.LongitudinalPlanSP.new_message()
    for k, v in weather.items():
      setattr(msg.weatherCaution, k, v)
    sm = {G.SERVICE: msg.as_reader()}

    class SM(dict):
      pass
    out = SM(sm)
    out.alive = {G.SERVICE: alive}
    return out

  def test_the_level_of_a_live_message(self):
    self.assertEqual([G.caution_level(self._sm(level=n)) for n in ("normal", "wet", "icy", "slip", "heavyWater")], [0, 1, 2, 3, 4])

  def test_an_old_or_unreadable_message_is_no_level(self):
    self.assertEqual(G.caution_level(self._sm(alive=False, level="slip")), 0)
    for sm in (None, {}, object()):
      self.assertEqual(G.caution_level(sm), 0)
    self.assertIsNone(ci.icon_kind(G.caution_level(None)))

  def test_the_icon_goes_by_the_level_not_by_the_lock(self):
    self.assertEqual(ci.icon_kind(G.caution_level(self._sm(level="slip", gapLocked=False))), ci.SKID)


class TestDrawing(unittest.TestCase):
  """long_indicator.py as wired (source only: it imports raylib_nb)."""

  def setUp(self):
    self.src = _read(OURS)
    tree = ast.parse(self.src)
    cls = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "LongIndicatorSP"][0]
    self.methods = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}

  def test_drawn_after_the_bars_with_their_fade_in_the_corner_layout_only(self):
    body = self.methods["_render"].body
    self.assertEqual(ast.unparse(body[-2]), "super()._render(rect)")
    last = body[-1]
    self.assertIsInstance(last, ast.If)
    self.assertEqual(ast.unparse(last.test), "self._content_rect is not None")
    self.assertEqual([ast.unparse(s) for s in last.body], ["self._draw_caution(rect, float(self._alpha_filter.x[1]))"])
    self.assertEqual(self.src.count("_draw_caution("), 2)

  def test_the_bars_fade_is_the_second_value_of_the_stock_filter(self):
    stock = _read(STOCK)
    self.assertIn("self._alpha_filter = FirstOrderFilter(np.zeros(2), 0.05, 1 / gui_app.target_fps)", stock)
    self.assertIn("dial_alpha, icons_alpha = self._alpha_filter.update(np.array([not long, long]) * self._should_draw).tolist()", stock)

  def test_the_level_comes_from_the_one_reader(self):
    draw = ast.unparse(self.methods["_draw_caution"])
    self.assertIn("kind = ci.icon_kind(caution_level(ui_state.sm))", draw)
    self.assertEqual(draw.count("caution_level("), 1)
    self.assertNotIn("weatherCaution", self.src)   # no second reading of the message here

  def test_every_kind_has_a_branch_and_the_heavy_rain_one_draws_both_parts(self):
    draw = ast.unparse(self.methods["_draw_caution"])
    for kind in ("ci.DROP", "ci.HEAVY", "ci.FLAKE"):
      self.assertEqual(draw.count(f"self._caution_kind == {kind}"), 1, kind)
    wave = "shape = ci.heavy(cx, cy, ci.R)\n        self._fill_drop(shape['drop'], color)\n" + \
           "        for (x1, y1), (x2, y2) in pairwise(shape['wave']):"
    self.assertIn(wave, draw)
    self.assertIn("self._fill_drop(ci.drop(cx, cy, ci.R), color)", draw)
    self.assertEqual(self.src.count("def _fill_drop("), 1)

  def test_dimmed_while_the_level_is_held_through_the_one_reader(self):
    draw = ast.unparse(self.methods["_draw_caution"])
    self.assertIn("if caution_frozen(ui_state.sm):\n        alpha *= ci.FROZEN_DIM", draw)
    self.assertEqual(self.src.count("caution_frozen("), 1)
    self.assertLess(draw.index("alpha = self._caution_fade.update("), draw.index("alpha *= ci.FROZEN_DIM"))
    self.assertLess(draw.index("alpha *= ci.FROZEN_DIM"), draw.index("alpha < 0.01"))
    self.assertIn("gap_lock import caution_frozen, caution_level  # HL-FEAT(weather-caution)", self.src)

  def test_fades_in_and_out_and_keeps_the_last_icon_while_fading(self):
    draw = ast.unparse(self.methods["_draw_caution"])
    self.assertIn("if kind is not None:\n        self._caution_kind = kind", draw)
    self.assertIn("alpha = self._caution_fade.update(kind is not None) * bars_alpha * ci.ALPHA", draw)
    self.assertIn("if self._caution_kind is None or alpha < 0.01:\n        return", draw)
    self.assertIn("self._caution_fade = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)", self.src)

  def test_placed_from_the_bars_column(self):
    draw = ast.unparse(self.methods["_draw_caution"])
    self.assertIn("cx = rect.x + rect.width - ball_lane_px() - _X_FROM_RIGHT - ci.DX", draw)
    self.assertIn("cy = rect.y + ci.Y + _Y_SHIFT", draw)
    centred = ast.unparse(self.methods["_draw_centered"])
    self.assertIn("rect.x + rect.width - ball_lane_px() - _X_FROM_RIGHT - texture.width / 2", centred)
    self.assertIn("rect.y + y + _Y_SHIFT - texture.height / 2", centred)

  def test_each_kind_draws_its_own_shape(self):
    draw = ast.unparse(self.methods["_draw_caution"])
    i, j, k = draw.index("ci.drop(cx, cy, ci.R)"), draw.index("ci.flake(cx, cy, ci.R)"), draw.index("ci.skid(cx, cy, ci.R)")
    self.assertTrue(draw.index("self._caution_kind == ci.DROP") < i < draw.index("self._caution_kind == ci.FLAKE") < j < k)
    self.assertIn("ci.COLORS[self._caution_kind]", draw)


if __name__ == "__main__":
  unittest.main()
