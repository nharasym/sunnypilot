"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(egpu-quiet): when the driving screen shows the eGPU badge, its colour and the one line under it (egpu_display.py, drawn by
# the fork's mici hud_renderer.py). Pure tests of the decider; source pins against upstream's chestnut status thresholds and the
# wiring (hud_renderer imports raylib_nb, which the on-device gate shim and the Mac cannot load). No params, no messaging.
import ast
import os
import re
import unittest

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import egpu_display as ed
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.egpu_display import EgpuDisplay, EgpuView
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_phases import BADGE_STYLE

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 7))
HUD = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "mici", "onroad", "hud_renderer.py")
STATUS = os.path.join(ROOT, "openpilot", "system", "hardware", "chestnut", "status.py")
UI_STATE = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "ui_state.py")

GOOD = {"supply_valid": True, "supply_fault": False, "supply_mv": 12000}
NO_SUPPLY = {"supply_valid": False, "supply_fault": False, "supply_mv": 0}


def _read(path):
  with open(path) as f:
    return f.read()


class TestQuietWhenHealthy(unittest.TestCase):
  def setUp(self):
    self.d = EgpuDisplay()

  def test_loading_is_the_grey_badge(self):
    self.assertEqual(EgpuView("loading"), self.d.update("loading", 0.0, False, 0, 0, **NO_SUPPLY))

  def test_active_is_green_for_a_minute(self):
    self.assertEqual(EgpuView("active"), self.d.update("active", 100.0, True, 60, 70, **GOOD))
    self.assertEqual(EgpuView("active"), self.d.update("active", 159.9, True, 60, 70, **GOOD))

  def test_then_it_fades(self):
    self.d.update("active", 100.0, True, 60, 70, **GOOD)
    view = self.d.update("active", 160.5, True, 60, 70, **GOOD)
    self.assertEqual("active", view.style)
    self.assertAlmostEqual(0.5, view.alpha)
    self.assertIsNone(view.line)

  def test_then_it_is_gone(self):
    self.d.update("active", 100.0, True, 60, 70, **GOOD)
    self.assertEqual(EgpuView(), self.d.update("active", 161.0, True, 60, 70, **GOOD))
    self.assertEqual(EgpuView(), self.d.update("active", 5000.0, True, 78, 86, **GOOD))

  def test_the_minute_counts_from_the_first_active_frame(self):
    self.d.update("loading", 0.0, False, 0, 0, **NO_SUPPLY)
    self.d.update("loading", 40.0, False, 0, 0, **NO_SUPPLY)
    self.assertEqual(EgpuView("active"), self.d.update("active", 50.0, True, 60, 70, **GOOD))
    self.assertEqual(EgpuView("active"), self.d.update("active", 100.0, True, 60, 70, **GOOD))

  def test_ready_and_unknown_show_nothing(self):
    self.assertEqual(EgpuView(), self.d.update("ready", 0.0, False, 0, 0, **NO_SUPPLY))
    self.assertEqual(EgpuView(), self.d.update("something", 0.0, False, 0, 0, **NO_SUPPLY))

  def test_styles_exist(self):
    for style in ("loading", "active", "failed"):
      self.assertIn(style, BADGE_STYLE)


class TestHeatLatch(unittest.TestCase):
  def setUp(self):
    self.d = EgpuDisplay()
    self.d.update("active", 0.0, True, 60, 70, **GOOD)

  def test_core_amber_latches_the_temps(self):
    self.assertEqual(EgpuView(), self.d.update("active", 200.0, True, 84.9, 70, **GOOD))
    self.assertEqual(EgpuView("active", 1.0, "temps"), self.d.update("active", 201.0, True, 85.0, 70, **GOOD))
    self.assertEqual(EgpuView("active", 1.0, "temps"), self.d.update("active", 202.0, True, 60, 70, **GOOD))
    self.assertEqual((60.0, 70.0), (self.d.core_c, self.d.mem_c))

  def test_memory_amber_latches_the_temps(self):
    self.assertEqual(EgpuView(), self.d.update("active", 200.0, True, 70, 89.9, **GOOD))
    self.assertEqual(EgpuView("active", 1.0, "temps"), self.d.update("active", 201.0, True, 70, 90.0, **GOOD))

  def test_a_dead_reading_does_not_move_the_temps(self):
    self.d.update("active", 1.0, True, 86, 80, **GOOD)
    self.d.update("active", 2.0, False, 0, 0, **GOOD)
    self.d.update("active", 3.0, True, 0, 0, **GOOD)
    self.assertEqual((86.0, 80.0), (self.d.core_c, self.d.mem_c))

  def test_reset_clears_the_latch_and_the_minute(self):
    self.d.update("active", 1.0, True, 90, 80, **GOOD)
    self.d.reset()
    self.assertFalse(self.d.hot)
    self.assertEqual((0.0, 0.0), (self.d.core_c, self.d.mem_c))
    self.assertEqual(EgpuView("active"), self.d.update("active", 500.0, True, 60, 70, **GOOD))

  def test_temp_levels(self):
    self.assertEqual(0, EgpuDisplay.temp_level(84.9, ed.GPU_AMBER_C, ed.GPU_RED_C))
    self.assertEqual(1, EgpuDisplay.temp_level(85.0, ed.GPU_AMBER_C, ed.GPU_RED_C))
    self.assertEqual(2, EgpuDisplay.temp_level(100.0, ed.GPU_AMBER_C, ed.GPU_RED_C))
    self.assertEqual(1, EgpuDisplay.temp_level(90.0, ed.MEM_AMBER_C, ed.MEM_RED_C))
    self.assertEqual(2, EgpuDisplay.temp_level(95.0, ed.MEM_AMBER_C, ed.MEM_RED_C))


class TestBroken(unittest.TestCase):
  def setUp(self):
    self.d = EgpuDisplay()

  def test_broken_states_are_red(self):
    for state in ("failed", "uncompiled", "disconnected"):
      self.assertEqual(EgpuView("failed"), EgpuDisplay().update(state, 0.0, False, 0, 0, **NO_SUPPLY), state)
    self.assertEqual(((228, 42, 42), (255, 255, 255), False), BADGE_STYLE["failed"])

  def test_low_supply_says_no_12v(self):
    self.assertEqual(EgpuView("failed", 1.0, "no12v"),
                     self.d.update("failed", 0.0, False, 0, 0, supply_valid=True, supply_fault=False, supply_mv=4800))

  def test_supply_fault_says_no_12v(self):
    self.assertEqual(EgpuView("failed", 1.0, "no12v"),
                     self.d.update("failed", 0.0, False, 0, 0, supply_valid=True, supply_fault=True, supply_mv=12000))

  def test_an_invalid_reading_is_ignored(self):
    # a failed USB read publishes zeros with valid False: not a power verdict
    self.assertEqual(EgpuView("failed"), self.d.update("failed", 0.0, False, 0, 0, supply_valid=False, supply_fault=False, supply_mv=0))

  def test_the_last_trusted_reading_is_kept(self):
    # mid-drive 12 V loss: one trusted low reading before the message turns invalid, then the state goes failed
    self.d.update("active", 0.0, True, 60, 70, **GOOD)
    self.d.update("active", 1.0, True, 60, 70, supply_valid=True, supply_fault=False, supply_mv=4500)
    self.assertEqual(EgpuView("failed", 1.0, "no12v"), self.d.update("failed", 2.0, False, 0, 0, **NO_SUPPLY))
    self.assertEqual(EgpuView("failed", 1.0, "no12v"), self.d.update("failed", 900.0, False, 0, 0, **NO_SUPPLY))

  def test_a_good_reading_clears_a_startup_transient(self):
    self.d.update("loading", 0.0, False, 0, 0, supply_valid=True, supply_fault=False, supply_mv=4000)
    self.d.update("loading", 1.0, False, 0, 0, **GOOD)
    self.assertEqual(EgpuView("failed"), self.d.update("failed", 2.0, False, 0, 0, **NO_SUPPLY))

  def test_broken_after_heat_shows_the_last_temps(self):
    self.d.update("active", 0.0, True, 87, 91, **GOOD)
    self.assertEqual(EgpuView("failed", 1.0, "temps"), self.d.update("failed", 1.0, False, 0, 0, **NO_SUPPLY))
    self.assertEqual((87.0, 91.0), (self.d.core_c, self.d.mem_c))

  def test_no_12v_wins_over_the_temps(self):
    self.d.update("active", 0.0, True, 87, 91, **GOOD)
    self.d.update("active", 1.0, True, 87, 91, supply_valid=True, supply_fault=True, supply_mv=12000)
    self.assertEqual(EgpuView("failed", 1.0, "no12v"), self.d.update("failed", 2.0, False, 0, 0, **NO_SUPPLY))


class TestNoCardAtTheStart(unittest.TestCase):
  """HL-FEAT(egpu-quiet) r90: "disconnected" while started = the drive began with no card. Red for the minute green gets, then a
  fade to nothing for the rest of the drive; "failed" and "uncompiled" stay red until the next start, and so does this one
  while it has a line under it ("no 12 V", or the temperatures once they reached amber)."""

  def setUp(self):
    self.d = EgpuDisplay()

  def _no_card(self, now, **supply):
    return self.d.update("disconnected", now, False, 0, 0, **(supply or NO_SUPPLY))

  def test_red_for_the_first_minute(self):
    self.assertEqual(EgpuView("failed"), self._no_card(100.0))
    self.assertEqual(EgpuView("failed"), self._no_card(130.0))
    self.assertEqual(EgpuView("failed"), self._no_card(159.9))

  def test_then_it_fades(self):
    self._no_card(100.0)
    view = self._no_card(160.5)
    self.assertEqual("failed", view.style)
    self.assertAlmostEqual(0.5, view.alpha)
    self.assertIsNone(view.line)

  def test_then_it_stays_hidden_for_the_drive(self):
    self._no_card(100.0)
    self.assertEqual(EgpuView(), self._no_card(161.0))
    self.assertEqual(EgpuView(), self._no_card(5000.0))

  def test_the_minute_counts_from_the_first_no_card_frame(self):
    self.assertEqual(EgpuView("failed"), self._no_card(50.0))
    self.assertEqual(EgpuView("failed"), self._no_card(109.9))
    self.assertEqual(EgpuView(), self._no_card(111.0))

  def test_same_minute_and_fade_as_green(self):
    green, red = EgpuDisplay(), EgpuDisplay()
    for dt in (0.0, 30.0, 59.9, 60.0, 60.25, 60.5, 60.99, 61.0, 61.5, 900.0):
      g = green.update("active", 100.0 + dt, True, 60, 70, **GOOD)
      r = red.update("disconnected", 100.0 + dt, False, 0, 0, **NO_SUPPLY)
      self.assertEqual((g.style is None, g.alpha), (r.style is None, r.alpha), dt)
    self.assertEqual((60.0, 1.0), (ed.ACTIVE_SHOW_S, ed.FADE_S))

  def test_a_new_start_shows_it_again(self):
    self._no_card(100.0)
    self.assertEqual(EgpuView(), self._no_card(400.0))
    self.d.reset()  # what the HUD calls at every start
    self.assertIsNone(self.d.no_card_since)
    self.assertEqual(EgpuView("failed"), self._no_card(6000.0))
    self.assertEqual(EgpuView("failed"), self._no_card(6059.9))
    self.assertEqual(EgpuView(), self._no_card(6061.0))

  def test_a_later_failure_is_red_until_the_next_start(self):
    self._no_card(100.0)
    self.assertEqual(EgpuView(), self._no_card(400.0))
    for state in ("failed", "uncompiled"):
      self.assertEqual(EgpuView("failed"), self.d.update(state, 500.0, False, 0, 0, **NO_SUPPLY), state)
      self.assertEqual(EgpuView("failed"), self.d.update(state, 9000.0, False, 0, 0, **NO_SUPPLY), state)

  def test_failed_and_uncompiled_never_fade(self):
    for state in ("failed", "uncompiled"):
      d = EgpuDisplay()
      for now in (0.0, 59.9, 60.5, 61.0, 3600.0):
        self.assertEqual(EgpuView("failed"), d.update(state, now, False, 0, 0, **NO_SUPPLY), (state, now))

  def test_no_12v_never_fades(self):
    # a dock that answers without its 12 V is the failure this line is for: red until the next start, as "failed" is
    low = {"supply_valid": True, "supply_fault": False, "supply_mv": 4800}
    for now in (100.0, 159.9, 160.5, 161.0, 900.0):
      self.assertEqual(EgpuView("failed", 1.0, "no12v"), self._no_card(now, **low), now)
    self.assertEqual(EgpuView("failed", 1.0, "no12v"), self._no_card(5000.0))  # an unreadable dock keeps the last trusted verdict

  def test_no_12v_read_after_the_fade_brings_it_back(self):
    self._no_card(100.0)
    self.assertEqual(EgpuView(), self._no_card(400.0))
    self.assertEqual(EgpuView("failed", 1.0, "no12v"), self._no_card(500.0, supply_valid=True, supply_fault=True, supply_mv=12000))
    self.assertEqual(EgpuView("failed", 1.0, "no12v"), self._no_card(9000.0))

  def test_a_good_supply_reading_drops_the_no_12v_line(self):
    self._no_card(100.0, supply_valid=True, supply_fault=True, supply_mv=12000)
    self.assertEqual(EgpuView("failed"), self._no_card(101.0, **GOOD))
    # and the minute starts there: the badge had not been quiet for a moment yet
    self.assertEqual(EgpuView("failed"), self._no_card(160.9, **GOOD))
    self.assertEqual(EgpuView(), self._no_card(162.0, **GOOD))

  def test_a_fading_badge_never_has_a_line(self):
    # the HUD draws the line at full strength always: whatever puts a line under the badge also stops the fade
    low = {"supply_valid": True, "supply_fault": False, "supply_mv": 4800}
    faded = 0
    for supply in (NO_SUPPLY, GOOD, low):
      for hot in (False, True):
        for state in ("active", "disconnected"):
          d = EgpuDisplay()
          for tick in range(260):
            now = 100.0 + tick * 0.25
            view = d.update(state, now, hot and tick == 0, 87 if hot else 0, 91 if hot else 0, **supply)
            if view.style is None or view.alpha < 1.0:
              faded += 1
              self.assertIsNone(view.line, (supply, hot, state, now))
    self.assertGreater(faded, 0)

  def test_the_amber_latch_keeps_it_up(self):
    # a card that came up after the start edge and ran hot: shown until the next start, as the latch always has
    self.assertEqual(EgpuView("failed", 1.0, "temps"), self.d.update("disconnected", 100.0, True, 87, 91, **GOOD))
    self.assertEqual(EgpuView("failed", 1.0, "temps"), self.d.update("disconnected", 160.5, False, 0, 0, **NO_SUPPLY))
    self.assertEqual(EgpuView("failed", 1.0, "temps"), self.d.update("disconnected", 5000.0, False, 0, 0, **NO_SUPPLY))
    self.assertEqual((87.0, 91.0), (self.d.core_c, self.d.mem_c))

  def test_the_amber_latch_brings_it_back_after_the_fade(self):
    self._no_card(100.0)
    self.assertEqual(EgpuView(), self._no_card(400.0))
    self.assertEqual(EgpuView("failed", 1.0, "temps"), self.d.update("disconnected", 500.0, True, 70, 90, **GOOD))
    self.assertEqual(EgpuView("failed", 1.0, "temps"), self.d.update("disconnected", 9000.0, False, 0, 0, **NO_SUPPLY))


class TestUpstreamPins(unittest.TestCase):
  def setUp(self):
    self.status = _read(STATUS)

  def test_powered_voltage_matches_upstream(self):
    m = re.search(r"(?m)^CHESTNUT_POWERED_VOLTAGE = (\d+)", self.status)
    self.assertIsNotNone(m)
    self.assertEqual(int(m.group(1)), ed.POWERED_MV)

  def test_reds_match_upstream_limits(self):
    gpu = re.search(r"(?m)^GPU_TEMP_LIMIT = ([\d.]+)", self.status)
    mem = re.search(r"(?m)^MEMORY_TEMP_LIMIT = ([\d.]+)", self.status)
    self.assertEqual(float(gpu.group(1)), ed.GPU_RED_C)
    self.assertEqual(float(mem.group(1)), ed.MEM_RED_C)

  def test_state_values_match_ui_state(self):
    src = _read(UI_STATE)
    for state in ("loading", "active", *ed.BROKEN_STATES):
      self.assertRegex(src, rf"= ['\"]{state}['\"]", state)
    self.assertIn(ed.NO_CARD_STATE, ed.BROKEN_STATES)
    self.assertRegex(src, rf"(?m)^  DISCONNECTED = \"{ed.NO_CARD_STATE}\"$")

  def test_disconnected_while_started_is_no_card_at_the_start(self):
    # the premise of the no-card fade: ui_state takes the dock's presence at the start edge and while offroad, never mid-drive, and
    # a card that drops out mid-drive reads FAILED. A port that moves any of this must decide the fade again.
    src = _read(UI_STATE)
    self.assertEqual(2, src.count("self.chestnut_present = "), "the start edge + offroad (_initialize annotates its own)")
    # what counts as a card at the start edge: the dock's own report, or the card seen on USB. Anything else here and
    # "disconnected" while started no longer means that the drive began with no card
    presence = 'self.sm["deviceState"].chestnutPresent or (self.chestnut_compiled and self.usb_connected and not usb_host_connected())'
    self.assertEqual(1, src.count("self.chestnut_present = " + presence))
    ui = next(n for n in ast.parse(src).body if isinstance(n, ast.ClassDef) and n.name == "UIState")
    status = next(n for n in ui.body if isinstance(n, ast.FunctionDef) and n.name == "_update_status")
    edges = [n for n in ast.walk(status) if isinstance(n, ast.If) and ast.unparse(n.test) == "self.started"
             and any(ast.unparse(stmt).startswith("self.chestnut_present = ") for stmt in n.body)]
    self.assertEqual(1, len(edges))
    self.assertIn("self.started_time = time.monotonic()", [ast.unparse(stmt) for stmt in edges[0].body])  # the block that stamps a start
    fn = next(n for n in ui.body if isinstance(n, ast.FunctionDef) and n.name == "_update_chestnut_state")
    offroad = next(n for n in fn.body if isinstance(n, ast.If))
    self.assertEqual("not self.started", ast.unparse(offroad.test))
    self.assertEqual("self.chestnut_present = detected", ast.unparse(offroad.body[0]))
    self.assertIsInstance(offroad.body[-1], ast.Return)
    started = ast.unparse(ast.Module(body=fn.body[fn.body.index(offroad) + 1:], type_ignores=[]))
    self.assertNotIn("self.chestnut_present =", started)
    self.assertIn("if not self.chestnut_present:\n    self.chestnut_state = ChestnutState.DISCONNECTED\n", started)
    self.assertIn("self.chestnut_state == ChestnutState.FAILED or not detected or", started)


class TestWiring(unittest.TestCase):
  def setUp(self):
    self.hud = _read(HUD)

  def _method(self, name):
    for cls in ast.parse(self.hud).body:
      if isinstance(cls, ast.ClassDef) and cls.name == "HudRendererSP":
        for node in ast.walk(cls):
          if isinstance(node, ast.FunctionDef) and node.name == name:
            return ast.get_source_segment(self.hud, node)
    self.fail(name)

  def test_reset_on_every_start(self):
    # keyed on upstream's per-start stamp: the HUD is not drawn offroad, so a started edge seen in the HUD can be missed
    upd = self._method("_update_state")
    self.assertIn("if ui_state.started and ui_state.started_time != self._egpu_start:\n      self._egpu.reset()", upd)
    self.assertIn("self._egpu.reset()\n      self._egpu_start = ui_state.started_time", upd)
    self.assertNotIn("_was_started", self.hud)

  def test_upstream_stamps_every_start(self):
    src = _read(UI_STATE)
    self.assertIn("self.started_time = time.monotonic()", src)
    i = src.index("self.started_time = time.monotonic()")
    self.assertIn("if self.started:", src[i - 200:i])

  def test_supply_trusted_only_alive_and_valid(self):
    upd = self._method("_update_state")
    self.assertIn("alive and sm.valid['chestnutState'], cs.supplyFault, cs.supplyVoltage", upd)

  def test_badge_reads_the_view(self):
    src = self._method("_draw_model_source")
    self.assertIn("view = self._egpu_view", src)
    self.assertNotIn("ui_state.chestnut_state.value", src)

  def test_no_cpu_line(self):
    self.assertNotIn("cpuTempC", self.hud)

  def test_the_line_never_takes_the_egpus_own_fade(self):
    # r90: a fading badge never has a line (test_a_fading_badge_never_has_a_line), so the eGPU's own alpha never reaches the
    # line. HL-FEAT(status-drum): the line does slide and fade with the drum's turn (dx, k), like the badge above it
    self.assertIn("self._draw_temps(rect, view.line, dx, k)", self._method("_draw_egpu_item"))
    temps = self._method("_draw_temps")
    self.assertIn("def _draw_temps(self, rect: rl.Rectangle, line: str | None, dx: float = 0.0, k: float = 1.0) -> None:", temps)
    self.assertNotIn("alpha", temps)
    self.assertNotIn("view", temps)

  def test_one_reset_per_start_covers_both_minutes(self):
    self.assertEqual(1, self.hud.count("self._egpu.reset()"))
    d = EgpuDisplay()
    d.update("active", 1.0, True, 60, 70, **GOOD)
    d.update("disconnected", 2.0, False, 0, 0, **NO_SUPPLY)
    self.assertEqual((1.0, 2.0), (d.active_since, d.no_card_since))
    d.reset()
    self.assertEqual((None, None), (d.active_since, d.no_card_since))


if __name__ == "__main__":
  unittest.main()
