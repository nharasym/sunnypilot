"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(turn-clear-log): upstream's turn clear (#2217) replaced our own of r88. Upstream's test_clear_turn_desire.py proves what it
# clears; this file pins what the car depends on around it: the big model compiles it during warmup and never mid-drive, before
# the warmup buffers are reset; it runs inside the try whose except falls back to the small model, small model first; and every
# clear leaves one line in the drive log. Fakes and source order only: no GPU, no Params, no messaging, no raylib.
import ast
import inspect
from types import SimpleNamespace
from typing import cast
import unittest

import numpy as np

import openpilot.sunnypilot.modeld_v2.modeld as modeld
from openpilot.sunnypilot.modeld_v2.modeld import ModelState


def warmup_calls(chestnut: bool) -> list[str]:
  calls: list[str] = []
  adapter = SimpleNamespace(get_dummy_inputs=lambda: ({}, {}, {}), reset_warmup_buffers=lambda: calls.append('reset'))
  model = SimpleNamespace(adapter=adapter, chestnut=chestnut, prev_desire=np.ones(8), run=lambda *a: calls.append('run'),
                          clear_turn_desire=lambda: calls.append('clear'))
  ModelState.warmup(cast(ModelState, model))
  assert not model.prev_desire.any()
  return calls


class TestWarmup(unittest.TestCase):
  def setUp(self):
    pass

  def test_the_big_model_compiles_its_clear_before_the_reset(self):
    self.assertEqual(warmup_calls(True), ['run', 'clear', 'clear', 'reset'])  # a TinyJit is ready after its second call

  def test_the_small_model_has_nothing_to_compile(self):
    self.assertEqual(warmup_calls(False), ['run', 'reset'])


class TestMainLoop(unittest.TestCase):
  def setUp(self):
    tree = ast.parse(inspect.getsource(modeld.main))
    self.tries = [n for n in ast.walk(tree) if isinstance(n, ast.Try) and 'model.run(' in ast.unparse(ast.Module(n.body, []))]

  def test_one_clear_inside_the_fallback_try_ahead_of_the_run(self):
    self.assertEqual(len(self.tries), 1)
    body = ast.unparse(ast.Module(self.tries[0].body, []))
    self.assertLess(body.index('turn_model.clear_turn_desire()'), body.index('model.run('))
    self.assertIn('model = small_model', ast.unparse(self.tries[0].handlers[0]))
    self.assertEqual(ast.unparse(ast.parse(inspect.getsource(modeld.main))).count('.clear_turn_desire()'), 1)

  def test_the_small_model_is_cleared_first(self):
    self.assertIn('filter(None, (small_model, model))', ast.unparse(ast.Module(self.tries[0].body, [])))

  def test_each_clear_is_logged_once(self):
    due = [n for n in self.tries[0].body if isinstance(n, ast.If) and ast.unparse(n.test) == 'turn_clear_due']
    self.assertEqual(len(due), 1)
    logs = [n for n in due[0].body if isinstance(n, ast.Expr) and 'cloudlog.info' in ast.unparse(n)]
    self.assertEqual(len(logs), 1)
    self.assertIn('turn desire cleared in', ast.unparse(logs[0]))
    self.assertEqual(ast.unparse(due[0].body[0]), 'turn_clear_due = False')  # taken before the clear: a failing one is not repeated


if __name__ == "__main__":
  unittest.main()
