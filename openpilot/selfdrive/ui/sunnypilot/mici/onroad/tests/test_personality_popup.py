"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FIX(personality-popup): comma #39554/#39567 added a mici popup (the personality name in the set-speed box, also when
# disengaged) on every personality change. This fork shows "Following Distance: <name>" (HL-FEAT(personality-alert)) on the
# same button press, so until the owner picks one the popup is gated off. These tests read the source only: the HUD module
# imports raylib_nb, which the on-device gate shim and the Mac cannot load, and nothing here touches params.
import ast
import os
import re
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 7))
HUD = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "mici", "onroad", "hud_renderer.py")
EVENTS = os.path.join(ROOT, "openpilot", "selfdrive", "selfdrived", "events.py")


def _read(path):
  with open(path) as f:
    return f.read()


class TestPersonalityPopup(unittest.TestCase):
  def test_popup_is_off(self):
    self.assertRegex(_read(HUD), r"(?m)^PERSONALITY_POPUP = False$")

  def test_show_personality_only_behind_the_gate(self):
    # exactly one place sets self._show_personality = True, and its `if` starts with the PERSONALITY_POPUP gate
    tree = ast.parse(_read(HUD))
    gates = []
    for node in ast.walk(tree):
      if isinstance(node, ast.If):
        for stmt in node.body:
          if (isinstance(stmt, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr == "_show_personality" for t in stmt.targets)
              and isinstance(stmt.value, ast.Constant) and stmt.value.value is True):
            gates.append(node.test)
    self.assertEqual(1, len(gates), "one guarded `self._show_personality = True`")
    test = gates[0]
    self.assertIsInstance(test, ast.BoolOp)
    self.assertIsInstance(test.op, ast.And)
    self.assertIsInstance(test.values[0], ast.Name)
    self.assertEqual("PERSONALITY_POPUP", test.values[0].id)

  def test_fork_alert_still_shows_following_distance(self):
    src = _read(EVENTS)
    self.assertIn('f"Following Distance: {personality}"', src)
    # the comma four table (HARDWARE 'mici' block) must not blank personalityChanged again (comma #39327 did)
    mici_block = src.split("if HARDWARE.get_device_type() == 'mici':", 1)[1]
    self.assertNotRegex(mici_block, re.compile(r"EventName\.personalityChanged:\s*\{\s*\}"))


if __name__ == "__main__":
  unittest.main()
