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


if __name__ == "__main__":
  unittest.main()
