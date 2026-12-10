"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(blendful-low-speed) 2026-12-09: Blendful lets go below MIN_SPEED (5 m/s, 11.2 mph). With BlendfulLowSpeed on (sunnylink
# Steering page, default on, the owner's decision) it keeps centring down to LOW_SPEED_FLOOR (3 m/s, 6.7 mph): the runner hands the
# switch to Blendful.set_low_speed in its 60-frame params read, and update() compares v_ego with the instance's min_speed. These tests pin
# the floor both ways, that the resets inside update (disabled path, finite guard) keep the runner's choice, that a fresh instance keeps
# the upstream floor, the runner wiring (read as text: the runner module is never imported), the param and the sunnylink entry.
# The band guards (TestBlendfulLowSpeedBand, after the r78 review, the narrow-road study and the go-around sims): below MIN_SPEED Blendful
# acts only on a lane measured from both lines and not while both lines still count as gone after a turn or an intersection; a switch-on
# partway around an obstacle yields instead of pulling back toward it; a yield latches even while the obstacle hides its own line, and
# holds through an inside curve.
# Synthetic frames only: no Params, no messaging, no raylib; runs under the on-device gate shim (unittest.TestCase with setUp).
import ast
import itertools
import json
import os
import re
import unittest

import numpy as np

import openpilot.sunnypilot.modeld_v2.blendful as blendful_module
from openpilot.sunnypilot.modeld_v2.blendful import LOW_SPEED_FLOOR, MIN_SPEED, Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
MPH = 2.23694
KEY = "BlendfulLowSpeed"
ROOT = os.path.abspath(os.path.join(os.path.dirname(blendful_module.__file__), *[".."] * 3))
BLENDFUL = blendful_module.__file__
RUNNER = os.path.join(ROOT, "openpilot", "sunnypilot", "modeld_v2", "modeld.py")
PARAMS_KEYS = os.path.join(ROOT, "openpilot", "common", "params_keys.h")
SETTINGS_JSON = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui.json")
STEERING_YAML = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui_src", "pages", "steering.yaml")
RUNNER_LINE = 'blendful.set_low_speed(params.get("BlendfulLowSpeed", return_default=True))'
BETWEEN = 4.0  # m/s (8.9 mph): above the low floor, below the stock one
SETTLE = 120  # frames (6 s): the 1.5 s trust ramp and the 0.5 s smoothing have settled


def _read(path):
  with open(path) as f:
    return f.read()


def frame(center=0.4, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.6, plan_y=0.0):
  """A straight road in the parser's shapes (float32): lane lines at `center` +- the half width (+y = right), so the car sits `center`
  metres from the lane centre; the plan straight ahead at y = plan_y (0: where the car is)."""
  lines = np.zeros((1, 4, 33, 2), dtype=np.float32)
  lane_stds = np.ones((1, 4, 33, 2), dtype=np.float32)
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8), dtype=np.float32)
  lane_probs[0, 3], lane_probs[0, 5] = probs
  plan = np.zeros((1, 33, 15), dtype=np.float32)
  plan[0, :, 0] = X
  plan[0, :, 1] = plan_y
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': plan}


def road(car=0.0, plan=0.0, **kw):
  """The car `car` metres right of the lane centre, the plan `plan` metres right of the car: the plan sits car + plan from the centre."""
  return frame(center=-car, plan_y=plan, **kw)


def curve(k, car=0.0, plan=0.0, width=3.6):
  """A road curving at k (1/m, + = right): the lines and the plan bend with it (k x^2 / 2); the car `car` m right of the lane centre, the
  plan `plan` m right of the car, lane-parallel. Run it with model_curvature = k."""
  bend = (k * X ** 2 / 2).astype(np.float32)
  lines = np.zeros((1, 4, 33, 2), dtype=np.float32)
  lane_stds = np.ones((1, 4, 33, 2), dtype=np.float32)
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = -car + off + bend
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = 0.1, 0.1
  lane_probs = np.zeros((1, 8), dtype=np.float32)
  lane_probs[0, 3], lane_probs[0, 5] = 0.9, 0.9
  path = np.zeros((1, 33, 15), dtype=np.float32)
  path[0, :, 0] = X
  path[0, :, 1] = plan + bend
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': path}


def run(b, mo, v, n, k=0.0):
  return [b.update(mo, v, True, k) for _ in range(n)]


def drive(b, v, n=SETTLE, center=0.4, active=True, enabled=True):
  mo = frame(center=center)
  return [b.update(mo, v, active, 0.0, enabled=enabled) for _ in range(n)]


class TestBlendfulLowSpeedFloor(unittest.TestCase):
  def setUp(self):
    self.b = Blendful()

  def test_floors(self):
    self.assertEqual(MIN_SPEED, 5.0)
    self.assertEqual(LOW_SPEED_FLOOR, 3.0)
    self.assertEqual(Blendful.min_speed, MIN_SPEED)  # an instance nobody tells keeps the upstream floor
    self.assertEqual(self.b.min_speed, MIN_SPEED)

  def test_set_low_speed_switches_the_instance_only(self):
    self.b.set_low_speed(True)
    self.assertEqual(self.b.min_speed, LOW_SPEED_FLOOR)
    self.assertEqual(Blendful.min_speed, MIN_SPEED)
    self.assertEqual(Blendful().min_speed, MIN_SPEED)
    self.b.set_low_speed(False)
    self.assertEqual(self.b.min_speed, MIN_SPEED)

  def test_off_lets_go_below_11_mph_as_upstream(self):
    self.b.set_low_speed(False)
    self.assertEqual(drive(self.b, BETWEEN), [0.0] * SETTLE)
    self.assertEqual(self.b.trust, 0.0)
    self.assertNotEqual(drive(self.b, MIN_SPEED)[-1], 0.0)  # at the stock floor it steers

  def test_on_centres_between_the_floors(self):
    ref = drive(Blendful(), 20.0)[-1]  # the direction it pulls above both floors
    self.assertNotEqual(ref, 0.0)
    self.b.set_low_speed(True)
    out = drive(self.b, BETWEEN)
    self.assertNotEqual(out[-1], 0.0)
    self.assertEqual(np.sign(out[-1]), np.sign(ref))
    self.assertGreater(self.b.trust, 0.5)

  def test_on_still_lets_go_below_7_mph(self):
    self.b.set_low_speed(True)
    self.assertEqual(drive(self.b, 2.9), [0.0] * SETTLE)
    self.assertEqual(self.b.trust, 0.0)

  def test_on_lets_go_gently_when_crawling_below_the_floor(self):
    self.b.set_low_speed(True)
    held = drive(self.b, BETWEEN)[-1]
    out = drive(self.b, 2.5, n=200)
    self.assertNotEqual(out[0], 0.0)  # released at the fading rate, not dropped in one frame
    self.assertLess(abs(out[0]), abs(held))
    self.assertTrue(all(abs(b) <= abs(a) for a, b in itertools.pairwise(out)))
    self.assertLess(abs(out[-1]), 1e-6)  # the 0.5 s smoothing decays toward zero (10 s here)
    self.assertEqual(self.b.trust, 0.0)

  def test_disabled_reset_keeps_the_floor(self):
    self.b.set_low_speed(True)
    drive(self.b, BETWEEN)
    self.assertNotEqual(self.b.curvature, 0.0)
    self.assertEqual(self.b.update(frame(), BETWEEN, True, 0.0, enabled=False), 0.0)  # state present: self.__init__() runs
    self.assertEqual(self.b.curvature, 0.0)
    self.assertEqual(self.b.min_speed, LOW_SPEED_FLOOR)
    self.assertNotEqual(drive(self.b, BETWEEN)[-1], 0.0)

  def test_finite_guard_reset_keeps_the_floor(self):
    self.b.set_low_speed(True)
    drive(self.b, BETWEEN)
    self.assertEqual(self.b.update(frame(), float('nan'), True, 0.0, enabled=True), 0.0)
    self.assertEqual(self.b.min_speed, LOW_SPEED_FLOOR)
    self.assertNotEqual(drive(self.b, BETWEEN)[-1], 0.0)

  def test_the_floor_is_read_in_one_place(self):
    tree = ast.parse(_read(BLENDFUL))
    names = [n for n in ast.walk(tree) if isinstance(n, ast.Name) and n.id == "MIN_SPEED"]
    # the constant, the class default, set_low_speed's off value and its edge test + the band: switch_on, the recheck arming, held, the
    # recheck, the kept yield
    self.assertEqual(len(names), 9)  # code only, comments not counted
    compares = sorted(ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.Compare) and "MIN_SPEED" in ast.unparse(n))
    self.assertEqual(compares, ["self.min_speed < MIN_SPEED", "self.min_speed == MIN_SPEED"] + ["v_ego < MIN_SPEED"] * 4)  # below the stock floor only
    attrs = [type(n.ctx).__name__ for n in ast.walk(tree) if isinstance(n, ast.Attribute) and n.attr == "min_speed"]
    self.assertEqual(sorted(attrs), ["Load", "Load", "Load", "Store"])  # set_low_speed tests and writes it, update reads it (fading, switch_on)
    update = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "update")
    self.assertIn("fading = not active or v_ego < self.min_speed", ast.unparse(update))
    self.assertIn("switch_on = self.min_speed < MIN_SPEED", ast.unparse(update))
    init = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "__init__")
    self.assertNotIn("min_speed", ast.unparse(init))  # the resets (self.__init__()) must not touch it


class TestBlendfulLowSpeedBand(unittest.TestCase):
  """The band guards (switch on, 3-5 m/s): a lane measured from both lines only, outside the both-lines-gone window; a switch-on partway
  around something yields; a yield latches while the obstacle hides its line, and holds through an inside curve."""
  def setUp(self):
    self.b = Blendful()
    self.b.set_low_speed(True)

  def test_band_holds_off_without_both_lines(self):
    weak = frame(center=0.4, stds=(0.5, 0.1))  # the left (centre) line too uncertain to measure: l_prob 0.225, l * r 0.20
    self.assertEqual(run(self.b, weak, BETWEEN, SETTLE), [0.0] * SETTLE)
    self.assertEqual(self.b.trust, 0.0)
    self.assertLessEqual(self.b.l_prob * self.b.r_prob, 0.5)
    above = Blendful()
    above.set_low_speed(True)
    self.assertNotEqual(run(above, weak, 6.0, SETTLE)[-1], 0.0)  # at 13 mph upstream as ever: one line + the remembered width
    self.assertNotEqual(run(self.b, frame(center=0.4), BETWEEN, SETTLE)[-1], 0.0)  # both lines back: it centres again

  def test_band_never_aims_off_a_narrow_lane_with_a_faded_centre_line(self):
    narrow = frame(center=0.0, stds=(0.5, 0.1), width=2.6)  # car in the middle of a 2.6 m lane, centre line faded
    self.assertEqual(run(self.b, narrow, BETWEEN, SETTLE), [0.0] * SETTLE)
    above = Blendful()
    self.assertLess(run(above, narrow, 6.0, SETTLE)[-1], 0.0)  # upstream at 13 mph: the 3.6 m default aims left of the real middle

  def test_band_hold_off_learns_nothing(self):
    run(self.b, frame(center=0.4), BETWEEN, SETTLE)
    kept = (self.b.usual_offset.x, self.b.usual_offset.initialized, self.b.lane_width.x)
    run(self.b, frame(center=0.4, stds=(0.5, 0.1)), BETWEEN, 40)
    self.assertEqual((self.b.usual_offset.x, self.b.usual_offset.initialized, self.b.lane_width.x), kept)
    self.assertTrue(self.b.recheck)

  def test_switch_on_partway_around_an_obstacle_yields(self):
    run(self.b, road(), BETWEEN, SETTLE)  # the approach, centred: 'usual' learned
    run(self.b, road(), 0.0, 40)  # stopped behind it: a fade only for speed keeps 'usual'
    self.assertTrue(self.b.usual_offset.initialized)
    alongside = road(car=-1.0)  # pulling out: already 1 m left of the lane centre, the plan following the car
    out = run(self.b, alongside, 3.5, SETTLE)
    self.assertTrue(self.b.going_around)
    self.assertEqual(max(abs(c) for c in out), 0.0)
    # control: the same switch-on with the upstream reset (no kept spot, no recheck) pulls back toward the obstacle
    ctl = Blendful()
    ctl.set_low_speed(True)
    run(ctl, road(), BETWEEN, SETTLE)
    run(ctl, road(), 0.0, 40)
    ctl.usual_offset.initialized, ctl.recheck = False, False
    self.assertGreater(max(run(ctl, alongside, 3.5, SETTLE)), 0.005)  # + = right, toward the lane centre and the obstacle

  def test_first_switch_on_of_a_drive_partway_around_yields(self):
    run(self.b, road(car=-1.0), 0.0, 40)  # nothing learned yet: the lane centre stands in
    out = run(self.b, road(car=-1.0), 3.5, SETTLE)
    self.assertTrue(self.b.going_around)
    self.assertEqual(max(abs(c) for c in out), 0.0)

  def test_a_dip_below_the_floor_keeps_the_yield(self):
    run(self.b, road(), BETWEEN, SETTLE)  # centred, 'usual' learned, since_turning > 2 s
    run(self.b, road(plan=-1.0), BETWEEN, 20)  # the model starts around something on the right: the plan leads the car
    self.assertTrue(self.b.going_around)
    alongside = road(car=-1.0)
    out = run(self.b, alongside, BETWEEN, 20) + run(self.b, alongside, 2.5, 20) + run(self.b, alongside, BETWEEN, SETTLE)
    self.assertTrue(self.b.going_around)
    self.assertLess(max(abs(c) for c in out), 1e-6)

  def test_right_after_an_intersection_it_still_yields(self):
    run(self.b, road(), BETWEEN, SETTLE)  # centred approach: 'usual' learned
    run(self.b, road(probs=(0.05, 0.05)), BETWEEN, 40)  # into the intersection: both lines gone
    run(self.b, road(car=-1.0, probs=(0.05, 0.05)), BETWEEN, 60)  # 5 s in all; starting around something on the right, still no lines
    out = run(self.b, road(car=-1.0), BETWEEN, SETTLE)  # the lines back at once, the car already 1 m around it
    self.assertTrue(self.b.going_around)
    self.assertEqual(max(abs(c) for c in out), 0.0)  # acting inside the gone window relearned 'usual' alongside: +44 deg toward the obstacle

  def test_stop_just_past_an_intersection_then_around_a_parked_car_yields(self):
    run(self.b, road(), BETWEEN, SETTLE)
    run(self.b, road(probs=(0.05, 0.05)), BETWEEN, 100)  # a 5 s intersection
    run(self.b, road(probs=(0.05, 0.05)), 2.5, 20)  # slowing below the floor while still in it (the line filters freeze while faded)
    run(self.b, road(), 0.0, 80)  # stopped behind the double-parked car
    out = run(self.b, road(car=-1.0), 3.5, SETTLE)  # pulled out, 1 m around it
    self.assertTrue(self.b.going_around)
    self.assertEqual(max(abs(c) for c in out), 0.0)

  def _line_hidden_by_the_obstacle(self):
    """Centred with both lines; then a parked car half hides the right line BEFORE the model plans around it (l * r 0.45 once filtered:
    held off); then the plan leads the car 0.5 m left, under GO_AROUND_OFFSET. Returns the weak-line frame kwargs."""
    weak = {"probs": (0.9, 0.5)}
    run(self.b, road(), BETWEEN, SETTLE)
    run(self.b, road(**weak), BETWEEN, 40)
    self.assertLessEqual(self.b.l_prob * self.b.r_prob, 0.5)
    self.assertEqual(self.b.trust, 0.0)
    run(self.b, road(plan=-0.5, **weak), BETWEEN, 20)
    return weak

  def test_a_yield_latches_while_the_obstacle_hides_its_line(self):
    self._line_hidden_by_the_obstacle()
    self.assertTrue(self.b.going_around)  # upstream latches here (the plan leads the car); a held frame must not hide that
    self.assertEqual(self.b.trust, 0.0)

  def test_line_back_alongside_no_pull_toward_the_obstacle(self):
    self._line_hidden_by_the_obstacle()
    out = run(self.b, road(car=-0.5), BETWEEN, SETTLE)  # out with the plan, both lines back, still in the band
    self.assertLess(max(out), 1e-6)  # + = right, toward the lane centre and the parked car

  def test_leaving_the_band_alongside_no_pull_toward_the_obstacle(self):
    weak = self._line_hidden_by_the_obstacle()
    out = run(self.b, road(car=-0.5, **weak), 6.0, SETTLE)  # accelerates past 11.2 mph with the line still weak: no recheck up there
    self.assertLess(max(out), 1e-6)

  def test_switch_on_partway_around_toward_the_inside_of_a_curve_yields(self):
    k = -0.01  # a left curve, R 100 m: going around something parked on the right = toward the inside of the curve
    run(self.b, curve(k), BETWEEN, SETTLE, k)  # the approach, centred: 'usual' learned
    run(self.b, curve(k), 0.0, 40, k)  # stopped behind it
    out = run(self.b, curve(k, car=-1.0), 3.5, SETTLE, k)  # pulling out, already 1 m left of the lane centre
    self.assertTrue(self.b.going_around)
    self.assertLess(max(abs(c) for c in out), 1e-6)  # the curved approach leaves ~1e-12 in the filters

  def test_first_switch_on_of_a_drive_toward_the_inside_of_a_curve_yields(self):
    k = -0.01
    run(self.b, curve(k, car=-1.0), 0.0, 40, k)  # nothing learned: the lane centre stands in
    out = run(self.b, curve(k, car=-1.0), 3.5, SETTLE, k)
    self.assertTrue(self.b.going_around)
    self.assertLess(max(abs(c) for c in out), 1e-6)

  def test_the_band_yield_ends_in_an_inside_curve_at_the_stock_floor(self):
    # a band switch-on cannot tell a deep corner cut from a go-around; from 11.2 mph the inside curve rules as upstream (r77 corrects it)
    k = -0.01
    run(self.b, curve(k), BETWEEN, SETTLE, k)
    run(self.b, curve(k), 0.0, 40, k)
    run(self.b, curve(k, plan=-0.8), 3.5, 20, k)  # the plan 0.8 m inside at the switch-on: a yield (go-around or cut, unknowable here)
    self.assertTrue(self.b.going_around)
    out = run(self.b, curve(k, plan=-0.8), 6.0, SETTLE, k)
    self.assertFalse(self.b.going_around)
    self.assertGreater(out[-1], 0.0)  # + = right: back toward the lane centre, as upstream at 13 mph

  def test_go_around_toward_the_outside_of_a_curve_or_on_a_straight_yields(self):
    for k in (0.0, 0.01):  # a straight; a right curve, where going around to the LEFT is toward the outside
      b = Blendful()
      b.set_low_speed(True)
      run(b, curve(k), BETWEEN, SETTLE, k)
      run(b, curve(k), 0.0, 40, k)
      out = run(b, curve(k, car=-1.0), 3.5, SETTLE, k)
      self.assertTrue(b.going_around, k)
      self.assertLess(max(abs(c) for c in out), 1e-6)

  def test_switching_on_beside_an_obstacle_rechecks(self):
    b = Blendful()  # switch off: a centred approach at 13 mph, then alongside a parked car at 7.8 mph, where stock Blendful fades
    run(b, road(), 6.0, SETTLE)
    run(b, road(car=-1.0), 3.5, 40)
    self.assertFalse(b.usual_offset.initialized)
    b.set_low_speed(True)  # the sunnylink switch flipped on right there: the line filters are still converged, so no held frame arms a recheck
    out = run(b, road(car=-1.0), 3.5, SETTLE)
    self.assertTrue(b.going_around)
    self.assertEqual(max(abs(c) for c in out), 0.0)  # without the arm on the switch-on edge: +45 deg toward the parked car

  def test_a_deeper_queue_lean_still_centres(self):
    run(self.b, road(car=0.15), BETWEEN, SETTLE)  # a queue lean, learned
    run(self.b, road(car=0.15), 1.5, 200)  # a 10 s creep below the floor while the lean deepens
    out = run(self.b, road(car=0.5), BETWEEN, SETTLE)
    self.assertFalse(self.b.going_around)
    self.assertLess(out[-1], 0.0)  # pulls left, toward the centre
    self.assertGreater(self.b.trust, 0.5)
    fresh = Blendful()
    fresh.set_low_speed(True)
    run(fresh, road(car=0.5), 0.0, 40)
    self.assertLess(run(fresh, road(car=0.5), BETWEEN, SETTLE)[-1], 0.0)  # nothing learned: 0.5 m is a lean, not a go-around
    self.assertFalse(fresh.going_around)

  def test_switch_off_is_upstream_in_the_band(self):
    b = Blendful()  # switch off: every fade clears what was learned, nothing is rechecked
    for mo, v, n in ((road(), BETWEEN, 40), (road(), 6.0, SETTLE), (road(), 0.0, 40), (road(car=-1.0), 6.0, 40),
                     (frame(center=0.4, stds=(0.5, 0.1)), BETWEEN, 40), (road(car=-1.0), 3.5, 40)):
      for _ in range(n):
        b.update(mo, v, True, 0.0)
        self.assertFalse(b.recheck)
        if v < MIN_SPEED:  # fading below the stock floor, exactly as upstream
          self.assertEqual(b.trust, 0.0)
          self.assertFalse(b.usual_offset.initialized)
          self.assertFalse(b.going_around)


class TestBlendfulLowSpeedWiring(unittest.TestCase):
  def test_runner_hands_the_switch_over_in_its_params_read(self):
    src = _read(RUNNER)
    self.assertEqual(src.count(RUNNER_LINE), 1)
    self.assertEqual(src.count("set_low_speed"), 1)
    self.assertNotIn("min_speed", src)
    tree = ast.parse(src)
    blocks = [n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == "sm.frame % 60 == 0"]
    self.assertEqual(len(blocks), 1)
    body = [ast.unparse(s) for s in blocks[0].body]
    want = ast.unparse(ast.parse(RUNNER_LINE).body[0])
    self.assertIn(want, body)
    self.assertEqual(body[body.index(want) - 1], "blendful_enabled = params.get_bool('Blendful')")

  def test_param_declared_once_default_on(self):
    keys = _read(PARAMS_KEYS)
    self.assertEqual(len(re.findall(rf'\{{"{KEY}",', keys)), 1)
    self.assertRegex(keys, rf'\{{"{KEY}", \{{PERSISTENT \| BACKUP, BOOL, "1"\}}\}}')

  def test_sunnylink_entry(self):
    panels = json.loads(_read(SETTINGS_JSON))["panels"]
    holders = [(p, s, i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == KEY]
    self.assertEqual(len(holders), 1)
    self.assertEqual(len(re.findall(rf'"key": "{KEY}"', _read(SETTINGS_JSON))), 1)  # on no other page or brand list either
    panel, section, item = holders[0]
    self.assertEqual((panel["id"], section["id"]), ("steering", "blendful_low_speed"))
    self.assertIs(panel.get("remote_configurable"), True)  # the Models page, Blendful's own, is not
    self.assertEqual(item["widget"], "toggle")
    # no custom-model capability rule: ModelRunnerTypeCache is cleared at every onroad edge and could grey it out while parked
    self.assertEqual(item["enablement"], [{"type": "param", "key": "Blendful", "equals": True}])
    self.assertNotIn("visibility", item)
    self.assertFalse(item.get("needs_onroad_cycle", False))  # the runner reads it every 3 s

  def test_sunnylink_text_matches_the_floors(self):
    item = next(i for p in json.loads(_read(SETTINGS_JSON))["panels"] for s in p.get("sections", []) for i in s.get("items", [])
                if i.get("key") == KEY)
    self.assertEqual(round(MIN_SPEED * MPH), 11)
    self.assertEqual(round(LOW_SPEED_FLOOR * MPH), 7)
    self.assertIn("11 mph", item["title"])
    self.assertIn("about 7 mph", item["description"])
    self.assertIn("11 mph", item["description"])
    self.assertIn("Default on.", item["description"])

  def test_yaml_entry_is_marked(self):
    self.assertRegex(_read(STEERING_YAML), r"HL-FEAT\(blendful-low-speed\)[^\n]*\n(?:#[^\n]*\n)*- id: blendful_low_speed\n")


if __name__ == "__main__":
  unittest.main()
