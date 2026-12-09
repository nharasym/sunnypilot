"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FIX(chestnut-default): comma #39550 ("modeld: force small model", in sunnypilot master via sync #2163) made
# chestnut_compiled() return False, which turns the eGPU slot's "Default" (= the built-in big model on the stock
# runner, see openpilot/sunnypilot/models/helpers.py get_active_bundle) into the SMALL model on a comma four with
# the dock. The fork keeps the r74 rule: the big pkl is a real file (> 1024 bytes, not a git-LFS pointer) and both
# big warp pkls exist. These tests pin that rule with fake files in a temp dir. They never read or write params,
# never touch the real models dir, and run under the on-device gate shim (no pytest fixtures, no tearDown).
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from openpilot.selfdrive.modeld import helpers

BIG_PKL = "big_driving_tinygrad.pkl"
WARPS = ("big_driving_warp_1344x760_tinygrad.pkl", "big_driving_warp_1928x1208_tinygrad.pkl")
# what git keeps in a dev checkout: the LFS pointer (the real one is 134 bytes)
POINTER = b"version https://git-lfs.github.com/spec/v1\noid sha256:" + b"8891809d" * 8 + b"\nsize 764657206\n"
REAL = b"\x80\x04\x95" + b"\0" * 4093  # pickle-ish header, 4 KiB: anything over 1024 bytes counts as compiled


def _compiled(pkl: bytes | None, warps=WARPS) -> bool:
  """chestnut_compiled() against a throw-away models dir: pkl=None leaves the big pkl out, warps are created real"""
  with tempfile.TemporaryDirectory() as d:
    root = Path(d)
    if pkl is not None:
      (root / BIG_PKL).write_bytes(pkl)
    for w in warps:
      (root / w).write_bytes(REAL)
    with mock.patch.object(helpers, "MODELS_DIR", root):
      assert helpers.modeld_pkl_path(chestnut=True) == root / BIG_PKL  # the patch reaches the pkl path too
      return helpers.chestnut_compiled()


class TestChestnutCompiled(unittest.TestCase):
  def test_real_pkl_and_both_warps_compile(self):
    self.assertIs(_compiled(REAL), True)

  def test_lfs_pointer_is_not_compiled(self):
    self.assertLess(len(POINTER), 1024)
    self.assertIs(_compiled(POINTER), False)

  def test_missing_pkl_is_not_compiled(self):
    self.assertIs(_compiled(None), False)

  def test_each_missing_warp_is_not_compiled(self):
    for keep in WARPS:
      self.assertIs(_compiled(REAL, warps=(keep,)), False, keep)
    self.assertIs(_compiled(REAL, warps=()), False)

  def test_small_model_path_untouched(self):
    self.assertEqual(helpers.modeld_pkl_path(chestnut=False).name, "driving_tinygrad.pkl")
    self.assertEqual(helpers.MODELS_DIR, Path(helpers.__file__).resolve().parent / "models")

  def test_source_contract(self):
    # the fork hunk must stay: a bare 'return False' is upstream's force-small-model
    src = Path(helpers.__file__).read_text()
    body = src.split("def chestnut_compiled() -> bool:", 1)[1]
    self.assertIn("modeld_pkl_path(chestnut=True)", body)
    self.assertIn("st_size > 1024", body)
    self.assertIn("big_driving_warp_{size}_tinygrad.pkl", body)
    self.assertNotIn("\n  return False\n", body.split("\ndef ", 1)[0])


if __name__ == "__main__":
  unittest.main()
