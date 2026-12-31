"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FIX(blendful-finite-guard) 2026-12-09: one non-finite value in what Blendful.update reads (the two ego lane lines, their stds and
# probabilities, the plan's x and y, v_ego, the model curvature) latched Blendful.curvature and .smooth at NaN for the rest of the process:
# the hook in sunnypilot's model runner (openpilot/sunnypilot/modeld_v2/modeld.py) then added NaN to modelV2.action.desiredCurvature on
# every frame, and controlsd (clip_curvature clips against the previous value) kept a NaN desired curvature and zeroed the steer torque
# until the ignition cycle. The guard resets the instance (its disabled path's mechanism) and returns 0.0 for that frame; the next good
# frame starts over. These tests pin the verifier's reproduction; NaN and inf in every input the class reads, on either line, through
# _inputs_finite itself and through update(), including the values where today's class returns a FINITE, changed result that only the
# input check can see; the result/state check on finite inputs (0/0); the deliberate supersets (an ego line or plan point this frame does
# not read, any input on a fading or inactive frame: ignored today, reset now); the identity with the guard switched off over a 680-frame
# sequence through every branch of the class; and the source contract, the runner's hook included (read as text: the runner module itself
# is never imported). Fakes and synthetic frames only: no Params, no messaging, no raylib; the module runs under the on-device gate shim
# (unittest.TestCase with setUp, no pytest fixtures).
import ast
import copy
import itertools
import math
import os
import unittest
import warnings

import numpy as np

import openpilot.sunnypilot.modeld_v2.blendful as blendful_module
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
NAN, INF = float('nan'), float('inf')
V = 20.0  # m/s: lookahead 30 m, fit window 15-45 m = X_IDXS[9:16] (15.19 .. 42.19 m); idx 13 = 31.69 m is the verifier's point
MARKER = 'HL-FIX(blendful-finite-guard) 2026-12-09'
READ_KEYS = {'lane_lines', 'lane_lines_stds', 'lane_lines_prob', 'plan'}
# what the input check hands to np.isfinite: the two scalars and exactly the sub-arrays _target indexes (lines 1 and 2, y and std; their two
# probabilities; plan x and y). Narrowing any slice drops a value the class reads.
CHECKED = ("v_ego", "model_curvature", "model_output['lane_lines'][0, 1:3, :, 0]", "model_output['lane_lines_stds'][0, 1:3, :, 0]",
           "model_output['lane_lines_prob'][0, 1::2][1:3]", "model_output['plan'][0, :, :2]")
ROOT = os.path.abspath(os.path.join(os.path.dirname(blendful_module.__file__), *[".."] * 3))
RUNNER = os.path.join(ROOT, "openpilot", "sunnypilot", "modeld_v2", "modeld.py")  # sunnypilot's model runner: imports the class, calls its update
IMPORT_LINE = "from openpilot.sunnypilot.modeld_v2.blendful import Blendful"
# what today's arithmetic (Unguarded) does on a bad update, against the same state on the clean one
TODAY_NAN, TODAY_RAISES, TODAY_CHANGED, TODAY_SAME = 'NaN', 'raises', 'finite, changed', 'finite, unchanged'

SEGMENTS = (  # sequence(), in order: (frames, what the class does there, frame() arguments, v_ego, active, model curvature)
  (60, "centred", {}, 20.0, True, 0.0),
  (60, "car 0.4 m off centre", {'center': 0.4}, 20.0, True, 0.0),
  (40, "curve", {'center': -0.3, 'k': 0.003}, 18.0, True, 0.003),
  (80, "the model going around something (plan 0.6 m off)", {'plan': 0.6}, 20.0, True, 0.0),
  (100, "the model back in the lane: going around ends (hysteresis)", {}, 20.0, True, 0.0),
  (40, "lone left line in a curve", {'k': 0.004, 'probs': (0.95, 0.05)}, 15.0, True, 0.004),
  (40, "lone right line in a curve", {'k': 0.004, 'probs': (0.05, 0.95)}, 15.0, True, 0.004),
  (40, "both lines going (0.25): relearn the usual offset", {'probs': (0.25, 0.25)}, 20.0, True, 0.0),
  (30, "no usable line (stds 0.7): zero trust", {'stds': (0.7, 0.7)}, 20.0, True, 0.0),
  (30, "curve, lines back", {'k': 0.004}, 15.0, True, 0.004),
  (25, "curve, lines lost: keep the last fit", {'k': 0.004, 'stds': (0.7, 0.7)}, 15.0, True, 0.004),
  (30, "a line dropping", {'probs': (0.2, 0.9)}, 25.0, True, 0.0),
  (20, "fading at 3 m/s", {'center': 0.3}, 3.0, True, 0.0),
  (15, "inactive (lane change)", {'center': 0.3}, 20.0, False, 0.0),
  (35, "curve at 30 m/s, wider stds", {'center': 0.2, 'k': -0.001, 'stds': (0.3, 0.15)}, 30.0, True, -0.001),
  (15, "inactive in that curve: the release limit binds", {'center': 0.2, 'k': -0.001, 'stds': (0.3, 0.15)}, 30.0, False, -0.001),
  (20, "the same curve after the lane change: trust builds again", {'center': 0.2, 'k': -0.001, 'stds': (0.3, 0.15)}, 30.0, True, -0.001),
)

# Recorded on 2026-12-30 from sunnypilot's own blendful.py of master 8d2909868f, which has no guard, driven through sequence(): the output at
# the last frame of each segment, two exact sums over all frames (a drift on any one frame moves them) and the end state. The byte-exact
# proof is the comparison with Unguarded in test_identical_with_and_without_the_guard; these pin the arithmetic itself against that file to
# 1e-9 relative. Re-record from sunnypilot's file, not from ours, if they retune Blendful (first recorded 2026-12-09, before #2223).
PRE_GUARD_LAST = (4.9453775153003034e-08, 0.0006509457561821149, -0.0006468765253514701, -3.181535701985684e-07,
                  -2.3254581666288906e-07, -5.759210698560741e-06, -1.678376193058662e-06, -6.218420735040425e-08,
                  -3.56368696143153e-09, -1.401459639856675e-06, -7.693699757396276e-07, -2.2799570865285416e-08,
                  -3.38901093080959e-09, -8.113022720610048e-10, 0.00010697907287754083, 3.2647422142804204e-09,
                  7.560364265214633e-05)  # one per SEGMENTS row (as good as nothing once the release has run out on the inactive frames)
PRE_GUARD_SUMS = (0.06366869815983982, 9.48831791724617)  # sums(outputs)
PRE_GUARD_END = (7.560364265214633e-05, 0.46722818351072665, 3.6200115052479864)  # curvature, trust, lane_width.x


def frame(center=0.0, plan=0.0, k=0.0, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.6, noise=None):
  """A model output in the parser's shapes (float32): lane lines at `center` +- the half width (+y = right) following a road of
  curvature k, line 1/2 stds, the two probabilities, a plan along X_IDXS offset by `plan`, deterministic noise from a frame index."""
  road = k * X ** 2 / 2
  lines = np.zeros((1, 4, 33, 2), dtype=np.float32)
  lane_stds = np.ones((1, 4, 33, 2), dtype=np.float32)
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = road + center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8), dtype=np.float32)
  lane_probs[0, 3], lane_probs[0, 5] = probs
  p = np.zeros((1, 33, 15), dtype=np.float32)
  p[0, :, 0] = X
  p[0, :, 1] = road + plan * np.clip(X / 10, 0, 1)
  if noise is not None:
    j = np.arange(33)
    lines[0, :, :, 0] += (0.02 * np.sin(1.7 * noise + 0.3 * j)[None, :] * np.array([[1.0], [-0.7], [0.5], [-1.3]])).astype(np.float32)
    lane_stds[0, 1:3, :, 0] *= (1 + 0.1 * np.cos(0.9 * noise + 0.5 * j)[None, :] * np.array([[1.0], [-1.0]])).astype(np.float32)
    p[0, :, 1] += (0.01 * np.sin(2.3 * noise + 0.2 * j)).astype(np.float32)
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': p}


def sequence():
  """680 frames through every branch of update and _target except the disabled path (test_disabled_path_unchanged): SEGMENTS in order,
  deterministic noise from the frame index. (frame, v_ego, active, model_curvature) per frame."""
  out = []
  for n, _, kw, v, active, k in SEGMENTS:
    start = len(out)
    out += [(frame(noise=start + j, **kw), v, active, k) for j in range(n)]
  return out


def sums(outputs):
  """Two exact sums over every frame: a drift on any one frame moves them."""
  return math.fsum(map(abs, outputs)), math.fsum(i * abs(o) for i, o in enumerate(outputs, 1))


def state(bf):
  """Everything the instance keeps, as plain values: equal tuples mean equal instances."""
  return (bf.curvature, bf.smooth, bf.trust, bf.line_trust, bf.dk, bf.l_prob, bf.r_prob, bf.since_turning, bf.model_curvature, bf.going_around,
          bf.lane_width.x, bf.lane_width.initialized, bf.usual_offset.x, bf.usual_offset.initialized, bf.usual_offset.alpha,
          tuple(bf.line_gone.x), tuple(bf.line_probs_slow.x), tuple(bf.line_probs.x))


def drive(bf, frames, v=V, active=True, k=0.0):
  return [bf.update(f, v, active, k) for f in frames]


def copied(mo, key, index, value):
  """The model output mo with one value replaced (mo itself untouched)."""
  out = {name: array.copy() for name, array in mo.items()}
  out[key][index] = value
  return out


class Unguarded(Blendful):
  """Today's class: both checks answer True, so update() runs exactly the pre-guard arithmetic on every frame."""

  def _inputs_finite(self, model_output, v_ego, model_curvature):
    return True

  def _state_finite(self):
    return True


def today(fn, *args):
  """What the pre-guard class does on a bad frame: the value fn(*args) returns, or the exception it raises (numpy's own warnings silenced)."""
  with warnings.catch_warnings():
    warnings.simplefilter("ignore", RuntimeWarning)
    try:
      return fn(*args)
    except Exception as e:  # the point is to record whatever today's code does
      return e


def outcome(u, clean, bad):
  """What today's arithmetic does on the bad update (args) against the same state on the clean one; u, an Unguarded, is left untouched."""
  reference = copy.deepcopy(u).update(*clean)
  r = today(copy.deepcopy(u).update, *bad)
  if isinstance(r, Exception):
    return TODAY_RAISES
  return TODAY_NAN if not math.isfinite(r) else (TODAY_SAME if r == reference else TODAY_CHANGED)


def latched(bf, frames=400):
  """Today's symptom: good frames after the bad one never recover."""
  out = today(drive, bf, [frame(center=-0.3)] * frames)
  return all(isinstance(o, float) and math.isnan(o) for o in out) and math.isnan(bf.curvature) and math.isnan(bf.smooth)


class TestBlendfulFiniteGuard(unittest.TestCase):
  def setUp(self):
    self.good = frame(center=-0.3)  # the car 0.3 m right of centre: a real, nonzero correction (steers left)
    self.bf = Blendful()
    drive(self.bf, [self.good] * 400)
    self.driven = copy.deepcopy(self.bf)  # untouched templates: every case below runs on a deep copy
    self.u = Unguarded()
    drive(self.u, [self.good] * 400)
    self.before = self.bf.curvature
    self.assertLess(self.before, -1e-4)
    self.assertGreater(self.bf.trust, 0.5)

  def bad(self, key=None, index=None, value=NAN, **kw):
    mo = frame(center=-0.3, **kw)
    if key is not None:
      mo[key][index] = value
    return mo

  def assert_reset_to_zero(self, bf, r):
    self.assertIs(type(r), float)
    self.assertEqual(r, 0.0)
    self.assertEqual(math.copysign(1.0, r), 1.0)  # +0.0, as the disabled path returns
    self.assertEqual(state(bf), state(Blendful()))
    for v in (bf.curvature, bf.trust, bf.model_curvature, bf.lane_width.x, bf.l_prob, bf.r_prob):  # the seven published fields minus the bool
      self.assertTrue(math.isfinite(v))

  def assert_recovers_like_fresh(self, bf):
    after = drive(bf, [self.good] * 400)
    self.assertEqual(after, drive(Blendful(), [self.good] * 400))  # a reset instance IS a fresh instance, byte for byte
    self.assertTrue(all(math.isfinite(o) for o in after))
    self.assertLess(after[-1], -1e-4)

  def assert_case(self, expect_today, bad, v=V, active=True, k=0.0, clean=None, u=None, bf=None):
    """update(bad, v, active, k) after the 400 good frames: today's arithmetic does expect_today (one outcome or a tuple of them) against the
    clean update (default: the good frame with the same v, active and k), _inputs_finite rejects the frame, and the guarded class resets to
    a fresh instance and returns +0.0. u / bf: other driven templates (deep-copied, left untouched)."""
    clean = (self.good, v, active, k) if clean is None else clean
    got = outcome(self.u if u is None else u, clean, (bad, v, active, k))
    self.assertIn(got, expect_today if isinstance(expect_today, tuple) else (expect_today,))
    bf = copy.deepcopy(self.driven if bf is None else bf)
    self.assertFalse(bf._inputs_finite(bad, v, k))
    self.assert_reset_to_zero(bf, bf.update(bad, v, active, k))

  def test_verifier_reproduction_and_either_line_in_the_window(self):
    bad = self.bad('lane_lines', (0, 1, 13, 0))  # x = 31.69 m, inside the 15-45 m window at 20 m/s
    u = copy.deepcopy(self.u)
    self.assertTrue(math.isnan(today(u.update, bad, V, True, 0.0)))  # today: NaN ...
    self.assertTrue(latched(u))  # ... and 400 good frames later still NaN (curvature, smooth and every return)
    self.assertFalse(self.bf._inputs_finite(bad, V, 0.0))
    r = self.bf.update(bad, V, True, 0.0)
    self.assert_reset_to_zero(self.bf, r)
    self.assert_recovers_like_fresh(self.bf)
    # the same point on line 2 (today NaN too), and +-inf at 18.75 m on either line: today a FINITE, changed correction (the clipped error
    # absorbs it), which no check of the result can see; only the input check resets
    for index, value, expect in (((0, 2, 13, 0), NAN, TODAY_NAN), ((0, 1, 10, 0), INF, TODAY_CHANGED), ((0, 2, 10, 0), INF, TODAY_CHANGED),
                                 ((0, 1, 10, 0), -INF, TODAY_CHANGED), ((0, 2, 10, 0), -INF, TODAY_CHANGED)):
      with self.subTest(index=index, value=value):
        self.assert_case(expect, self.bad('lane_lines', index, value))

  def test_inf_or_nan_std_on_either_line(self):
    bad = self.bad('lane_lines_stds', (0, 2, 12, 0), INF)  # x = 27 m, in the window
    u = copy.deepcopy(self.u)
    self.assertTrue(math.isnan(today(u.update, bad, V, True, 0.0)))
    self.assertFalse(self.bf._inputs_finite(bad, V, 0.0))
    self.assert_reset_to_zero(self.bf, self.bf.update(bad, V, True, 0.0))
    self.assert_recovers_like_fresh(self.bf)
    # the mirror on line 1 (today NaN too), and inf at 12 m on either line: the neighbour of the 15 m point where l_prob / r_prob read the
    # std, outside the window. Today that line's probability just drops to 0: a FINITE, changed result only the input check can see.
    for index, value, expect in (((0, 1, 12, 0), INF, TODAY_NAN), ((0, 1, 12, 0), NAN, TODAY_NAN), ((0, 1, 8, 0), INF, TODAY_CHANGED),
                                 ((0, 2, 8, 0), INF, TODAY_CHANGED), ((0, 1, 8, 0), NAN, TODAY_NAN)):
      with self.subTest(index=index, value=value):
        self.assert_case(expect, self.bad('lane_lines_stds', index, value))

  def test_non_finite_v_ego(self):
    # today a NaN or +inf speed is not "fading" (nan < 5 is False), the window is empty and np.interp raises (a modeld crash); -inf fades,
    # and so does any speed on an inactive frame, where abs(model_curvature) * v_ego ** 2 makes the smoothing NaN: latched
    for v, active, expect in ((NAN, True, (TODAY_RAISES, TODAY_NAN)), (INF, True, (TODAY_RAISES, TODAY_NAN)), (-INF, True, TODAY_NAN),
                              (NAN, False, TODAY_NAN), (INF, False, TODAY_NAN)):
      with self.subTest(v_ego=v, active=active):
        self.assert_case(expect, self.good, v=v, active=active, clean=(self.good, V, active, 0.0))
    bf = copy.deepcopy(self.driven)
    self.assert_reset_to_zero(bf, bf.update(self.good, NAN, True, 0.0))
    self.assert_recovers_like_fresh(bf)

  def test_non_finite_model_curvature(self):
    u = copy.deepcopy(self.u)
    self.assertTrue(math.isnan(today(u.update, self.good, V, True, NAN)))
    self.assertTrue(latched(u))
    self.assertFalse(self.bf._inputs_finite(self.good, V, NAN))
    r = self.bf.update(self.good, V, True, NAN)
    self.assert_reset_to_zero(self.bf, r)
    self.assertEqual(self.bf.model_curvature, 0.0)  # the published modelCurvature is finite too
    self.assert_recovers_like_fresh(self.bf)
    # NaN on an inactive frame latches too; +-inf gives today a FINITE, changed result (the lone weight and the plan share clamp, the error
    # clips) and publishes modelCurvature = inf: the input check rejects it, and the state check would too (self.model_curvature)
    for k, active, expect in ((NAN, False, TODAY_NAN), (INF, True, TODAY_CHANGED), (-INF, True, TODAY_CHANGED), (INF, False, TODAY_CHANGED)):
      with self.subTest(model_curvature=k, active=active):
        self.assert_case(expect, self.good, k=k, active=active, clean=(self.good, V, active, 0.0))

  def test_nan_or_inf_in_the_plan(self):
    y = self.bad('plan', (0, 14, 1))  # plan y at x = 36.75 m, a window point: today NaN
    u = copy.deepcopy(self.u)
    self.assertTrue(math.isnan(today(u.update, y, V, True, 0.0)))
    self.assertFalse(self.bf._inputs_finite(y, V, 0.0))
    self.assert_reset_to_zero(self.bf, self.bf.update(y, V, True, 0.0))
    self.assert_recovers_like_fresh(self.bf)
    # +-inf at that plan y point: today a FINITE, changed fit that only the input check sees. Plan x is np.interp's sample grid; on this flat
    # plan (plan y all 0.0) a NaN or inf there changes nothing today, because np.interp keeps fp[j] when the two plan y values around it are
    # equal: unchanged today, reset now (broader than this frame needs, like an ego line outside the window)
    for index, value, expect in (((0, 14, 1), INF, TODAY_CHANGED), ((0, 14, 1), -INF, TODAY_CHANGED), ((0, 14, 0), NAN, TODAY_SAME),
                                 ((0, 14, 0), INF, TODAY_SAME)):
      with self.subTest(index=index, value=value):
        self.assert_case(expect, self.bad('plan', index, value))
    # where the plan bends (a curve, 18 m/s, window 13.5-40.5 m) the grid matters: +-inf in plan x gives today a FINITE, wrong fit (np.interp
    # on a broken grid) that only the input check sees; a NaN there gives NaN
    curve = frame(center=-0.3, k=0.003)
    u, bf = Unguarded(), Blendful()
    drive(u, [curve] * 400, v=18.0, k=0.003)
    drive(bf, [curve] * 400, v=18.0, k=0.003)
    for value, expect in ((INF, TODAY_CHANGED), (-INF, TODAY_CHANGED), (NAN, TODAY_NAN)):
      with self.subTest(curve_plan_x=value):
        self.assert_case(expect, copied(curve, 'plan', (0, 14, 0), value), v=18.0, k=0.003, clean=(curve, 18.0, True, 0.003), u=u, bf=bf)

  def test_nan_or_inf_probability_on_either_line(self):
    bad = self.bad('lane_lines_prob', (0, 3))
    u = copy.deepcopy(self.u)
    self.assertTrue(math.isnan(today(u.update, bad, V, True, 0.0)))
    self.assertFalse(self.bf._inputs_finite(bad, V, 0.0))
    self.assert_reset_to_zero(self.bf, self.bf.update(bad, V, True, 0.0))
    self.assert_recovers_like_fresh(self.bf)
    # the right line's too, and +inf: today NaN on each. -inf: today a finite value on that frame, but the filtered probability then stays
    # at -inf and the class keeps its last fit for the rest of the process, no longer following the lane (line_trust is NaN, so the state
    # check sees it too)
    for index, value, expect in (((0, 5), NAN, TODAY_NAN), ((0, 3), INF, TODAY_NAN), ((0, 5), INF, TODAY_NAN), ((0, 5), -INF, TODAY_CHANGED)):
      with self.subTest(index=index, value=value):
        self.assert_case(expect, self.bad('lane_lines_prob', index, value))

  def test_finite_inputs_non_finite_result(self):
    # both lines' stds exactly 0.0 across the window (the parser's exp() underflows in float32 below about -104): l_var = r_var = 0 and the
    # centre is 0/0. The inputs pass the input check; the state check is what catches it.
    bad = self.bad('lane_lines_stds', (0, slice(1, 3), slice(9, 16), 0), 0.0)
    self.assertTrue(self.bf._inputs_finite(bad, V, 0.0))
    u = copy.deepcopy(self.u)
    self.assertTrue(math.isnan(today(u.update, bad, V, True, 0.0)))
    self.assertTrue(latched(u))
    r = today(self.bf.update, bad, V, True, 0.0)  # the guarded class divides the same 0/0 before its state check (numpy warns), then resets
    self.assertNotIsInstance(r, Exception)
    self.assert_reset_to_zero(self.bf, r)
    self.assert_recovers_like_fresh(self.bf)

  def test_values_the_class_never_reads_change_nothing(self):
    never_read = (('lane_lines', (0, 0, 13, 0)), ('lane_lines', (0, 3, 13, 0)), ('lane_lines', (0, 1, 13, 1)), ('lane_lines_stds', (0, 0, 13, 0)),
                  ('lane_lines_stds', (0, 3, 13, 0)), ('lane_lines_stds', (0, 2, 13, 1)), ('lane_lines_prob', (0, 0)), ('lane_lines_prob', (0, 1)),
                  ('lane_lines_prob', (0, 7)), ('plan', (0, 14, 2)), ('plan', (0, 14, 5)), ('plan', (0, 14, 14)))
    clean = copy.deepcopy(self.driven)
    expected = clean.update(self.good, V, True, 0.0)
    self.assertNotEqual(expected, 0.0)
    for key, index in never_read:
      with self.subTest(key=key, index=index):
        bf = copy.deepcopy(self.driven)
        self.assertTrue(bf._inputs_finite(self.bad(key, index), V, 0.0))
        self.assertEqual(bf.update(self.bad(key, index), V, True, 0.0), expected)  # byte for byte
        self.assertEqual(state(bf), state(clean))

  def test_nan_outside_the_window_or_while_fading_resets_deliberately(self):
    # The input check covers the whole of lines 1 and 2 (y and std) and the plan's x and y, not only the points this frame reads (the 0.5-1.5
    # x lookahead window, index 0 and the interpolation neighbours, all moving with speed), and it runs before fading is known. So a NaN the
    # class does not read on this frame (4.69 m or 75 m at 20 m/s; anything on a frame that fades below 5 m/s or is inactive in a lane
    # change) is ignored today and resets the nudge for that one frame now. On a fading or inactive frame the class is already releasing
    # toward 0.0, so the reset only finishes that release early. Index 0 of either line is read today (the centre now).
    for key, index in (('lane_lines', (0, 1, 5, 0)), ('lane_lines', (0, 1, 20, 0)), ('lane_lines', (0, 2, 5, 0)), ('lane_lines', (0, 2, 20, 0)),
                       ('lane_lines_stds', (0, 1, 5, 0)), ('lane_lines_stds', (0, 1, 20, 0)), ('lane_lines_stds', (0, 2, 5, 0)),
                       ('lane_lines_stds', (0, 2, 20, 0)), ('lane_lines_stds', (0, 1, 0, 0)), ('plan', (0, 3, 1)), ('plan', (0, 30, 1)),
                       ('plan', (0, 30, 0))):
      with self.subTest(key=key, index=index):
        self.assert_case(TODAY_SAME, self.bad(key, index))
    for index in ((0, 1, 0, 0), (0, 2, 0, 0)):
      with self.subTest(index=index):
        self.assert_case(TODAY_NAN, self.bad('lane_lines', index))
    for v, active in ((3.0, True), (4.9, True), (V, False)):
      for key, index in (('lane_lines', (0, 1, 13, 0)), ('lane_lines_stds', (0, 2, 12, 0)), ('lane_lines_prob', (0, 5)), ('plan', (0, 14, 1))):
        with self.subTest(v_ego=v, active=active, key=key):
          self.assert_case(TODAY_SAME, self.bad(key, index), v=v, active=active)
    bf = copy.deepcopy(self.driven)  # and the good frames after one of them are a fresh instance's
    self.assert_reset_to_zero(bf, bf.update(self.bad('lane_lines', (0, 1, 20, 0)), V, True, 0.0))
    self.assert_recovers_like_fresh(bf)

  def test_disabled_path_unchanged(self):
    for cls in (Blendful, Unguarded):
      with self.subTest(cls=cls.__name__):
        bf = cls()
        drive(bf, [self.good] * 400)
        r = bf.update(self.good, V, True, 0.0, enabled=False)
        self.assertIs(type(r), float)
        self.assertEqual(r, 0.0)
        self.assertEqual(bf.curvature, 0.0)
        self.assertEqual(bf.trust, 0.0)
        self.assertEqual(state(bf), state(cls()))
        # a bad frame with the toggle off: the disabled path answers first, as before
        self.assertEqual(bf.update(self.bad('lane_lines', (0, 1, 13, 0)), V, True, 0.0, enabled=False), 0.0)
        self.assertEqual(bf.update(self.bad('lane_lines', (0, 1, 13, 0)), NAN, True, 0.0, enabled=False), 0.0)
        self.assertEqual(bf.curvature, 0.0)

  def test_identical_with_and_without_the_guard(self):
    seq = sequence()
    guarded, unguarded = Blendful(), Unguarded()
    with_guard, without, seen = [], [], []
    for f, v, a, k in seq:
      with_guard.append(guarded.update(f, v, a, k))
      without.append(unguarded.update(f, v, a, k))
      seen.append((guarded.going_around, guarded.trust, guarded.l_prob + guarded.r_prob, a and v >= 5.0))
    self.assertEqual(with_guard, without)  # list equality is float equality: byte for byte, on every frame
    self.assertEqual(state(guarded), state(unguarded))
    # not degenerate, and through the branches a 300-frame sequence missed: going around for a while, zero trust, keep the last fit (exact
    # zeros only where the dk clip pins a sign flip in a sharp curve)
    self.assertGreater(len(set(with_guard)), 0.95 * len(seq))
    self.assertTrue(all(math.isfinite(o) for o in with_guard))
    self.assertGreaterEqual(sum(g for g, _, _, _ in seen), 40)
    self.assertTrue(any(t == 0.0 and p == 0.0 and moving for _, t, p, moving in seen))  # zero trust while active
    self.assertTrue(any(t > 0.0 and p == 0.0 for _, t, p, _ in seen))  # keep the last fit while the trust lets go
    self.assertTrue(any(v < 5.0 for _, v, _, _ in seq) and any(not a for _, _, a, _ in seq))  # fading and inactive frames included
    ends = list(itertools.accumulate(n for n, *_ in SEGMENTS))
    self.assertEqual(ends[-1], len(seq))
    for end, (_, label, *_), recorded in zip(ends, SEGMENTS, PRE_GUARD_LAST, strict=True):
      self.assertAlmostEqual(with_guard[end - 1], recorded, delta=1e-9 * abs(recorded), msg=label)
    for got, recorded in zip(sums(with_guard), PRE_GUARD_SUMS, strict=True):
      self.assertAlmostEqual(got, recorded, delta=1e-9 * abs(recorded))
    for got, recorded in zip((guarded.curvature, guarded.trust, guarded.lane_width.x), PRE_GUARD_END, strict=True):
      self.assertAlmostEqual(got, recorded, delta=1e-9 * abs(recorded))

  def test_source_contract(self):
    with open(blendful_module.__file__) as f:
      src = f.read()
    tree = ast.parse(src)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Blendful')
    methods = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
    # HL-FEAT(blendful-low-speed) r78: set_low_speed writes only min_speed, a class-level floor that is not state (not in __init__, not checked)
    self.assertEqual(list(methods), ['__init__', 'set_low_speed', 'update', '_inputs_finite', '_state_finite', '_target'])

    body = methods['update'].body
    resets = [i for i, n in enumerate(body) if isinstance(n, ast.If) and [ast.unparse(s) for s in n.body] == ['self.__init__()', 'return 0.0']]
    self.assertEqual([ast.unparse(body[i].test) for i in resets], ['not self._inputs_finite(model_output, v_ego, model_curvature)', 'not self._state_finite()'])
    enabled = [i for i, n in enumerate(body) if isinstance(n, ast.If) and ast.unparse(n.test) == 'not enabled']
    fading = [i for i, n in enumerate(body) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'fading']
    curvature = [i for i, n in enumerate(body) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'self.curvature']
    self.assertEqual(len(enabled), 1)
    self.assertEqual(len(fading), 1)
    self.assertEqual(len(curvature), 1)
    self.assertEqual(resets[0], enabled[0] + 1)  # the input check right after the toggle, before anything is read or filtered
    self.assertEqual(fading[0], resets[0] + 1)
    self.assertEqual(resets[1], curvature[0] + 1)  # the state check right after the curvature is stored ...
    self.assertEqual(ast.unparse(body[-1]), 'return self.curvature')
    self.assertEqual(resets[1], len(body) - 2)  # ... and right before it is returned

    def keys(node):
      return {n.slice.value for n in ast.walk(node) if isinstance(n, ast.Subscript) and ast.unparse(n.value) == 'model_output'
              and isinstance(n.slice, ast.Constant)}

    self.assertEqual(keys(methods['_target']), READ_KEYS)  # what the class reads ...
    self.assertEqual(keys(methods['_inputs_finite']), READ_KEYS)  # ... is what the check covers
    self.assertEqual(keys(methods['update']), set())
    checked = [ast.unparse(n.args[0]) for n in ast.walk(methods['_inputs_finite']) if isinstance(n, ast.Call) and ast.unparse(n.func) == 'np.isfinite']
    self.assertEqual(sorted(checked), sorted(CHECKED))  # ... slice for slice: no line, std, probability or plan column dropped

    numeric = [ast.unparse(n.targets[0])[5:] for n in methods['__init__'].body if isinstance(n, ast.Assign)
               and ast.unparse(n.targets[0]).startswith('self.') and ast.unparse(n.value) not in ('False', 'True')]
    attributes = [n for n in ast.walk(methods['_state_finite']) if isinstance(n, ast.Attribute)]
    checked = {n.attr for n in attributes if isinstance(n.value, ast.Name) and n.value.id == 'self'}
    self.assertEqual(checked, set(numeric))  # every numeric attribute __init__ sets is checked ...
    self.assertEqual(len(numeric), 14)
    self.assertEqual({ast.unparse(n) for n in attributes if n.attr == 'x'},
                     {'self.lane_width.x', 'self.usual_offset.x', 'self.line_gone.x', 'self.line_probs_slow.x', 'self.line_probs.x'})  # ... filters by .x

    self.assertEqual(src.count(MARKER), 3)  # one dated marker per hunk
    for line in src.splitlines():
      if MARKER in line:
        self.assertTrue(line.strip().startswith('#'), line)

    # sunnypilot's runner imports the one class, builds one instance and hands its update to get_action_from_model as the hook, which adds
    # the returned value to the desired curvature: the guard covers every frame that runner steers, and a reset frame's +0.0 leaves its
    # action as it is without Blendful. Read as text, never imported (the runner imports msgq.visionipc, messaging, Params and tinygrad).
    with open(RUNNER) as f:
      runner_src = f.read()
    self.assertEqual(runner_src.count(IMPORT_LINE), 1, RUNNER)
    runner = ast.parse(runner_src)
    built = [ast.unparse(n.targets[0]) for n in ast.walk(runner) if isinstance(n, ast.Assign) and isinstance(n.value, ast.Call)
             and ast.unparse(n.value.func) == 'Blendful']
    self.assertEqual(len(built), 1, RUNNER)
    calls = [n for n in ast.walk(runner) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == 'get_action_from_model']
    hooks = [a for c in calls for a in c.args if isinstance(a, ast.Call) and ast.unparse(a.func) == 'partial' and a.args
             and ast.unparse(a.args[0]) == built[0] + '.update']
    self.assertEqual(len(hooks), 1, RUNNER)
    action = [n for n in ast.walk(runner) if isinstance(n, ast.FunctionDef) and n.name == 'get_action_from_model']
    self.assertEqual(len(action), 1, RUNNER)
    self.assertIn('blendful', [a.arg for a in action[0].args.args])
    self.assertIn('desired_curvature += blendful(desired_curvature)', [ast.unparse(n) for n in ast.walk(action[0]) if isinstance(n, ast.AugAssign)])


if __name__ == "__main__":
  unittest.main()
