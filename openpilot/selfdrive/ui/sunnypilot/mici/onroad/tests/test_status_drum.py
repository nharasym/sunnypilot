# HL-FEAT(status-drum): the top-right corner's drum (status_drum.py, drawn by the fork's mici hud_renderer.py). Pure tests of
# the turn logic, then source contracts of the HUD wiring (the HUD imports raylib, which the gate cannot load).
import ast
import itertools
import os
import unittest

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import status_drum as sd
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_phases import BALL_LANE_PX

HERE = os.path.dirname(os.path.abspath(__file__))
HUD = os.path.join(HERE, "..", "hud_renderer.py")
E, T = sd.EGPU, sd.TUNNEL


def _read(path):
  with open(path) as f:
    return f.read()


class TestDrum(unittest.TestCase):
  def setUp(self):
    self.d = sd.Drum()

  def test_no_item_draws_nothing(self):
    self.assertEqual(self.d.update([], 0.0), sd.DrumView())
    self.assertEqual(self.d.update([], 100.0), sd.DrumView())

  def test_one_item_sits_still_forever(self):
    for now in (0.0, 1.0, sd.DWELL_S, sd.DWELL_S * 10 + 0.1):
      self.assertEqual(self.d.update([E], now), sd.DrumView(((E, 0.0, 1.0),), 1, 0))

  def test_one_item_appears_without_a_slide(self):
    self.assertEqual(self.d.update([T], 5.0).draws, ((T, 0.0, 1.0),))

  def test_two_items_turn_after_the_dwell(self):
    self.assertEqual(self.d.update([E, T], 0.0), sd.DrumView(((E, 0.0, 1.0),), 2, 0))
    self.assertEqual(self.d.update([E, T], sd.DWELL_S - 0.01), sd.DrumView(((E, 0.0, 1.0),), 2, 0))
    v = self.d.update([E, T], sd.DWELL_S)
    self.assertEqual((v.count, v.index), (2, 1))
    self.assertEqual(v.draws, ((E, -0.0, 1.0), (T, sd.SLIDE_PX, 0.0)))

  def test_the_one_showing_slides_left_and_the_next_comes_from_the_right(self):
    self.d.update([E, T], 0.0)
    self.d.update([E, T], sd.DWELL_S)
    (old, old_dx, old_k), (new, new_dx, new_k) = self.d.update([E, T], sd.DWELL_S + sd.SLIDE_S / 2).draws
    self.assertEqual((old, new), (E, T))
    self.assertLess(old_dx, 0)
    self.assertGreater(new_dx, 0)
    self.assertAlmostEqual(old_dx, -sd.SLIDE_PX / 2)
    self.assertAlmostEqual(new_dx, sd.SLIDE_PX / 2)
    self.assertAlmostEqual(old_k + new_k, 1.0)

  def test_after_the_slide_only_the_new_one_is_drawn(self):
    self.d.update([E, T], 0.0)
    self.d.update([E, T], sd.DWELL_S)
    self.assertEqual(self.d.update([E, T], sd.DWELL_S + sd.SLIDE_S + 0.01).draws, ((T, 0.0, 1.0),))

  def test_it_keeps_turning_and_wraps(self):
    seen, now = [], 0.0
    while now < sd.DWELL_S * 4.5:
      seen.append(self.d.update([E, T], now).index)
      now += 0.05
    changes = [b for a, b in itertools.pairwise(seen) if a != b]
    self.assertEqual(changes, [1, 0, 1, 0])

  def test_three_items_go_round_in_order(self):
    order, now = [], 0.0
    while now < sd.DWELL_S * 3.5:
      v = self.d.update([E, T, "third"], now)
      order.append(v.draws[-1][0])
      now += 0.1
    dedup = [k for i, k in enumerate(order) if i == 0 or order[i - 1] != k]
    self.assertEqual(dedup, [E, T, "third", E])

  def test_the_item_showing_goes_away_the_next_takes_over_at_once(self):
    self.d.update([E, T], 0.0)
    self.assertEqual(self.d.update([T], 1.0), sd.DrumView(((T, 0.0, 1.0),), 1, 0))

  def test_the_leaving_item_vanishes_mid_slide(self):
    self.d.update([E, T], 0.0)
    self.d.update([E, T], sd.DWELL_S)
    self.assertEqual(self.d.update([T], sd.DWELL_S + sd.SLIDE_S / 2).draws, ((T, 0.0, 1.0),))

  def test_a_second_item_waits_its_turn(self):
    self.d.update([E], 0.0)
    self.assertEqual(self.d.update([E, T], 100.0).index, 1)   # the eGPU has long had its dwell: the new item is up next frame
    d2 = sd.Drum()
    d2.update([E], 0.0)
    d2.update([E], 1.0)
    self.assertEqual(d2.update([E, T], 1.5).draws, ((E, 0.0, 1.0),))   # not before the dwell is over

  def test_everything_gone_then_back_starts_clean(self):
    self.d.update([E, T], 0.0)
    self.d.update([E, T], sd.DWELL_S)
    self.d.update([], sd.DWELL_S + 0.1)
    self.assertEqual(self.d.update([T], sd.DWELL_S + 0.2), sd.DrumView(((T, 0.0, 1.0),), 1, 0))

  def test_duplicates_count_once(self):
    self.assertEqual(self.d.update([E, E, T], 0.0).count, 2)

  def test_opacity_and_offset_stay_in_range(self):
    now = 0.0
    while now < sd.DWELL_S * 3:
      for _key, dx, k in self.d.update([E, T], now).draws:
        self.assertGreaterEqual(k, 0.0)
        self.assertLessEqual(k, 1.0)
        self.assertLessEqual(abs(dx), sd.SLIDE_PX)
      now += 0.013


class TestDots(unittest.TestCase):
  def test_no_dots_for_none_or_one(self):
    self.assertEqual(sd.dot_centres(0, 100.0), [])
    self.assertEqual(sd.dot_centres(1, 100.0), [])

  def test_dots_are_centred_on_the_slot(self):
    for n in (2, 3, 4):
      xs = sd.dot_centres(n, 100.0)
      self.assertEqual(len(xs), n)
      self.assertAlmostEqual(sum(xs) / n, 100.0)
      self.assertAlmostEqual(xs[1] - xs[0], sd.DOT_GAP)

  def test_dots_fit_the_slot(self):
    xs = sd.dot_centres(5, 0.0)
    self.assertLess(xs[-1] - xs[0] + 2 * sd.DOT_R, sd.DRUM_W)


class TestGeometry(unittest.TestCase):
  def test_slot_stops_short_of_the_speed_strip(self):
    # 536 px view, the ball's lane and the 10 px gap on the right; the speed strip is 190 px wide, centred (blendful.py)
    strip_right = (536 + 190) / 2
    self.assertGreaterEqual(536 - BALL_LANE_PX - 10 - sd.DRUM_W, strip_right + 4)

  def test_dots_sit_under_the_line_and_above_the_lead_car(self):
    self.assertGreater(sd.DOT_Y, 40 + 16 + 4 + 20)     # the badge's half height, the gap, the 20 px line
    self.assertLess(sd.DOT_Y + sd.DOT_R, 130)          # the long indicator's car starts near y 140


class TestHudWiring(unittest.TestCase):
  def setUp(self):
    self.hud = _read(HUD)
    self.tree = ast.parse(self.hud)

  def _method(self, name):
    for cls in ast.walk(self.tree):
      if isinstance(cls, ast.ClassDef) and cls.name == "HudRendererSP":
        for node in ast.walk(cls):
          if isinstance(node, ast.FunctionDef) and node.name == name:
            return ast.get_source_segment(self.hud, node)
    self.fail(name)

  def test_the_corner_is_drawn_through_the_drum(self):
    src = self._method("_draw_model_source")
    self.assertIn("drum = self._drum.update(items, time.monotonic())", src)
    self.assertIn("for key, dx, k in drum.draws:", src)
    self.assertIn("self._draw_drum_dots(rect, drum)", src)

  def test_the_egpu_comes_first_and_keeps_its_own_rule(self):
    src = self._method("_draw_model_source")
    self.assertIn("if style is not None and view.alpha > 0.0:\n      items.append(sd.EGPU)", src)
    self.assertLess(src.index("items.append(sd.EGPU)"), src.index("items.append(sd.TUNNEL)"))

  def test_alerts_still_own_the_corner(self):
    src = self._method("_draw_model_source")
    self.assertLess(src.index("if ui_state.sm['selfdriveState'].alertSize != 0:\n      return"), src.index("self._drum.update"))

  def test_the_tunnel_item_needs_the_tracker_and_a_drive(self):
    upd = self._method("_update_state")
    want = "self._tunnel_down = self._tunnel_tracker.update(ui_state.home_tunnel_state, time.monotonic()) is not None and ui_state.started"
    self.assertIn(want, upd)

  def test_the_tunnel_item_is_amber_never_red(self):
    src = self._method("_draw_tunnel_item")
    self.assertIn("tunnel_text.AMBER", src)
    self.assertNotIn("BADGE_STYLE", src)

  def test_the_drum_fades_badge_line_and_nothing_else(self):
    self.assertIn("int(255 * opacity * view.alpha * k)", self._method("_draw_egpu_item"))
    self.assertIn("int(al * k)", self._method("_draw_drum_line"))

  def test_dots_use_the_pure_helper(self):
    self.assertIn("sd.dot_centres(drum.count, self._drum_centre(rect))", self._method("_draw_drum_dots"))


if __name__ == "__main__":
  unittest.main()
