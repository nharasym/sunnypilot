"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): the real planner with the REAL acados solver, closed loop (the passing module's
# sim_harness.py, which also feeds the slip light and the switch), with the feature's real code in its real place. This
# module needs the compiled solver: it runs on the comma and in the Mac gate's built tree, and fails at import on a plain
# Mac checkout (on purpose: no skips). It holds
#  - switch off is bit-identical to a planner without the feature (a do-nothing object in its place), slip light or not:
#    the car's motion, the planner's outputs, both published messages and the solver's carried state, frame by frame,
#  - the gap: a slip behind a steady lead opens the gap from Aggressive and from Standard to Relaxed's, the step never
#    asks for more than GAP_STEP_DECEL (measured: 0.22 at 74 mph), and nothing differs before the light,
#  - the limit: a launch with nobody ahead never exceeds it, the request never steps, it comes back up at RAMP when the
#    slip time ends, and the car is never asked to slow because of it,
#  - a pass in progress when the level starts ends softly,
#  - the road weather: with its own switch off a live "heavy water" message changes nothing, frame by frame, against no
#    message at all; with it on, wet holds 1.2 and leaves the gap alone, heavy water holds 1.0 at Relaxed, icy 0.8; the
#    request never steps and is never asked to slow; when the messages stop the level is held, then released at RAMP.
# A run is cached per scenario for the life of the process, as in test_pass_real_planner. unittest.TestCase, setUp only;
# every planner is built inside OpenpilotPrefix with fake params (sim_harness.run).
import unittest
from dataclasses import astuple
from unittest.mock import patch

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import End, State
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.sim_harness import MPH, PUBLISHED, Scenario, at, run
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import Level

_RUNS: dict = {}
IDENTITY_KEYS = ('cmd', 'v', 'x', 'a', 'a_cruise', 'should_stop', 'fcw', 'd')
GAP_STEP_DECEL = 0.3     # m/s2: the most the step to Relaxed may ask for behind a steady lead
SHORT_HOLD_S = 12.0      # the slip time used where a run has to see it end
# behind a steady lead, no signal. The model's own request is above what following needs, so the solver's request (the gap)
# is the one in force with the boost faded out too
FOLLOW = {'on': False, 'warm': 25.0, 'dur': 60.0, 'sig_on': 1e9, 'model_a': 0.5}
LAUNCH = {'on': False, 'warm': 2.0, 'dur': 25.0, 'sig_on': 1e9, 'model_a': 2.0, 'lead_gone': -1e9, 'v0_mph': 27.0,
          'room_mph': 45.0}                                                           # nobody ahead, far below the set speed
SLIP = (0.0, 1.0)
SHORT_ROAD_HOLD_S = 8.0  # the road weather's hold used where a run has to see it end
DRY, WET, HEAVY, ICY = R.LEVEL_NORMAL, R.LEVEL_WET, R.LEVEL_HEAVY_WATER, R.LEVEL_ICY
ROAD_STATE_FRESH, ROAD_STATE_FROZEN = float(RI.FRESH), float(RI.FROZEN)


def sim(hold_s: float | None = None, road_hold_s: float | None = None, **kw) -> dict:
  """The run of a scenario, simulated once per process. hold_s: SLIP_HOLD_S for this run only; road_hold_s: the road
  weather's HOLD_S for this run only."""
  sc = Scenario(**kw)
  key = (hold_s, road_hold_s) + astuple(sc)
  r = _RUNS.get(key)
  if r is None:
    with patch.object(W, "SLIP_HOLD_S", W.SLIP_HOLD_S if hold_s is None else hold_s), \
         patch.object(RI, "HOLD_S", RI.HOLD_S if road_hold_s is None else road_hold_s):
      r = run(sc)
    _RUNS[key] = r
  return r


def after(r: dict, t: float) -> np.ndarray:
  return r['t'] >= t - 1e-9


class TestPinned(unittest.TestCase):
  def test_frame_time(self):
    self.assertEqual(DT_MDL, 0.05)
    self.assertEqual(W.PARAMS_EVERY_FRAMES, 60)

  def test_relaxed_is_the_longest_gap(self):
    gaps = [long_mpc.get_T_FOLLOW(p) for p in (0, 1, 2)]
    self.assertEqual(max(gaps), long_mpc.get_T_FOLLOW(W.RELAXED))


class TestSwitchOffIsIdentical(unittest.TestCase):
  def identical(self, **kw):
    off = sim(weather=False, record=True, **kw)
    none = sim(weather_hooks=False, record=True, **kw)
    for k in IDENTITY_KEYS:
      self.assertTrue(np.array_equal(off[k], none[k]), k)
    self.assertEqual(len(off['published']), len(none['published']))
    for i, (a, b) in enumerate(zip(off['published'], none['published'], strict=True)):
      for name, x, y in zip(PUBLISHED, a, b, strict=True):
        self.assertEqual(x, y, (i, name))
    self.assertTrue(np.all(off['level'] == Level.NORMAL))
    self.assertTrue(np.all(off['gap_locked'] == 0.0))
    self.assertTrue(np.all(off['accel_limit'] == 2.0))
    self.assertTrue(np.all(off['boost_fade'] == 1.0))

  def test_behind_a_lead_with_a_slip_light(self):
    self.identical(personality='aggressive', slip=SLIP, **{**FOLLOW, 'dur': 15.0})

  def test_a_launch_with_a_slip_light(self):
    self.identical(personality='standard', slip=SLIP, **{**LAUNCH, 'dur': 10.0})

  def test_a_forced_level_with_the_switch_off(self):
    self.identical(personality='aggressive', forced=Level.ICY, **{**LAUNCH, 'dur': 10.0})


class TestGapStep(unittest.TestCase):
  def case(self, v0_mph: float, personality: str):
    on = sim(weather=True, slip=SLIP, personality=personality, v0_mph=v0_mph, **FOLLOW)
    off = sim(weather=False, slip=SLIP, personality=personality, v0_mph=v0_mph, **FOLLOW)
    return on, off

  def test_nothing_differs_before_the_light(self):
    for v0_mph in (34.0, 67.0):
      on, off = self.case(v0_mph, 'aggressive')
      m = on['t'] < -1e-9
      for k in IDENTITY_KEYS:
        self.assertTrue(np.array_equal(on[k][m], off[k][m]), (v0_mph, k))
      self.assertTrue(np.all(on['gap_locked'][m] == 0.0))

  def test_locked_from_the_lights_frame_for_the_whole_run(self):
    on, _ = self.case(67.0, 'aggressive')
    m = after(on, 0.0)
    self.assertTrue(np.all(on['gap_locked'][m] == 1.0))
    self.assertTrue(np.all(on['level'][m] == Level.SLIP))

  def test_the_gap_opens_to_relaxed(self):
    for v0_mph in (34.0, 67.0):
      for personality in ('aggressive', 'standard'):
        on, off = self.case(v0_mph, personality)
        v0 = v0_mph * MPH
        relaxed = long_mpc.get_T_FOLLOW(W.RELAXED) * v0 + 6.0
        self.assertAlmostEqual(at(on, 59.9, 'd'), relaxed, delta=1.5, msg=(v0_mph, personality))
        self.assertAlmostEqual(at(off, 59.9, 'd'), on['t_follow'] * v0 + 6.0, delta=1.0, msg=(v0_mph, personality))
        self.assertGreater(at(on, 59.9, 'd') - at(off, 59.9, 'd'), 3.0)

  def test_the_step_is_gentle(self):
    for v0_mph in (34.0, 67.0):
      for personality in ('aggressive', 'standard'):
        on, _ = self.case(v0_mph, personality)
        m = after(on, 0.0)
        self.assertGreaterEqual(float(on['cmd'][m].min()), -GAP_STEP_DECEL, (v0_mph, personality))
        jerk = np.diff(on['cmd'][m]) / DT_MDL
        self.assertGreaterEqual(float(jerk.min()), -0.5, (v0_mph, personality))
        self.assertLessEqual((v0_mph * MPH - float(on['v'][m].min())) / MPH, 3.0, (v0_mph, personality))
        self.assertFalse(on['fcw'].any())

  def test_already_relaxed_changes_nothing(self):
    on, off = self.case(67.0, 'relaxed')
    for k in ('cmd', 'v', 'd'):
      self.assertTrue(np.allclose(on[k], off[k], atol=0.02), k)


class TestLimit(unittest.TestCase):
  def setUp(self):
    self.off = sim(weather=False, slip=SLIP, personality='standard', **LAUNCH)
    self.on = sim(weather=True, slip=SLIP, personality='standard', **LAUNCH)

  def test_the_scenario_wants_more_than_the_limit(self):
    self.assertGreater(float(self.off['cmd'].max()), 1.2)
    self.assertTrue(np.all(self.off['accel_limit'] == 2.0))

  def test_identical_until_the_light(self):
    m = self.on['t'] < -1e-9
    for k in IDENTITY_KEYS:
      self.assertTrue(np.array_equal(self.on[k][m], self.off[k][m]), k)

  def test_never_above_the_limit_in_force(self):
    self.assertTrue(np.all(self.on['cmd'] <= self.on['accel_limit'] + 1e-6))

  def test_at_the_limit_from_1_2_s_on(self):
    m = after(self.on, 1.2)
    self.assertTrue(np.all(self.on['accel_limit'][m] == np.float32(0.8)))
    self.assertLessEqual(float(self.on['cmd'][m].max()), 0.8 + 1e-6)
    self.assertTrue(self.on['limiting'][m].any())

  def test_the_request_never_steps(self):
    m = after(self.on, 0.0)
    d = np.diff(self.on['cmd'][m])
    self.assertGreaterEqual(float(d.min()), -W.RAMP_SLIP_DOWN * DT_MDL - 1e-6)
    self.assertLessEqual(float(d.max()), float(np.diff(self.off['cmd']).max()) + 1e-6)

  def test_it_still_accelerates_and_never_asks_to_slow(self):
    m = after(self.on, 2.0) & (self.on['t'] < 20.0)
    self.assertGreaterEqual(float(self.on['cmd'][m].min()), 0.75)
    self.assertGreaterEqual(float(self.on['cmd'].min()), min(0.0, float(self.off['cmd'].min())) - 1e-6)
    self.assertGreater(at(self.on, 20.0, 'v'), at(self.on, 0.0, 'v') + 14.0)

  def test_slower_than_without_it(self):
    self.assertLess(at(self.on, 10.0, 'v'), at(self.off, 10.0, 'v') - 2.0)

  def test_the_boost_is_faded_out(self):
    self.assertEqual(at(self.on, 0.6, 'boost_fade'), 0.0)
    self.assertEqual(at(self.on, -0.1, 'boost_fade'), 1.0)


class TestRelease(unittest.TestCase):
  def setUp(self):
    self.on = sim(hold_s=SHORT_HOLD_S, weather=True, slip=SLIP, personality='standard', **{**LAUNCH, 'room_mph': 60.0})
    self.end = 1.0 - DT_MDL + SHORT_HOLD_S   # the last frame with the light, plus the slip time

  def test_the_level_ends_when_the_time_is_up(self):
    self.assertEqual(at(self.on, self.end - 0.1, 'level'), Level.SLIP)
    self.assertEqual(at(self.on, self.end + 0.05, 'level'), Level.NORMAL)
    self.assertEqual(at(self.on, self.end + 0.05, 'gap_locked'), 0.0)

  def test_the_limit_goes_back_up_at_the_ramp(self):
    m = after(self.on, self.end - 1.0)
    d = np.diff(self.on['accel_limit'][m])
    self.assertLessEqual(float(d.max()), W.RAMP * DT_MDL + 1e-6)
    self.assertGreaterEqual(float(d.min()), 0.0)
    self.assertEqual(at(self.on, self.end + 2.6, 'accel_limit'), 2.0)

  def test_the_request_rises_no_faster_than_the_ramp(self):
    m = after(self.on, self.end - 1.0) & (self.on['t'] <= self.end + 2.6)
    d = np.diff(self.on['cmd'][m])
    self.assertLessEqual(float(d.max()), W.RAMP * DT_MDL + 1e-6)
    self.assertGreater(at(self.on, self.end + 2.4, 'cmd'), 0.9)   # and it does come back

  def test_the_boost_comes_back_over_two_seconds(self):
    self.assertEqual(at(self.on, self.end - 0.1, 'boost_fade'), 0.0)
    self.assertLess(at(self.on, self.end + 1.0, 'boost_fade'), 0.6)
    self.assertEqual(at(self.on, self.end + 2.2, 'boost_fade'), 1.0)


class TestForcedLevels(unittest.TestCase):
  def test_wet_holds_1_2_heavy_water_1_0_and_icy_0_8(self):
    for forced, limit, locked in ((Level.WET, 1.2, 0.0), (Level.HEAVY_WATER, 1.0, 1.0), (Level.ICY, 0.8, 1.0)):
      r = sim(weather=True, forced=forced, personality='standard', **{**LAUNCH, 'warm': 6.0, 'dur': 10.0, 'v0_mph': 5.0})
      m = after(r, -2.0)
      self.assertTrue(np.all(r['level'][m] == forced), forced)
      self.assertLessEqual(float(r['cmd'][m].max()), limit + 1e-6, forced)
      self.assertGreaterEqual(float(r['cmd'][after(r, 0.0)].max()), limit - 0.05, forced)
      self.assertTrue(np.all(r['gap_locked'][m] == locked), forced)


class TestRoadSwitchOffIsIdentical(unittest.TestCase):
  """The key one. With "Act on Road Weather" off, a live message that says heavy water (or icy) changes nothing against a
  planner that never gets the message: the car's motion, the planner's outputs, both published messages (the
  weatherCaution part too), and the solver's carried state, frame by frame."""

  def identical(self, level: int, **kw):
    with_message = sim(weather=True, road_switch=False, road=((-99.0, level),), record=True, **kw)
    without = sim(weather=True, road_switch=False, record=True, **kw)
    for k in IDENTITY_KEYS + ('level', 'gap_locked', 'accel_limit', 'limiting', 'boost_fade', 'slip_left', 'road_level', 'road_state'):
      self.assertTrue(np.array_equal(with_message[k], without[k]), k)
    self.assertEqual(len(with_message['published']), len(without['published']))
    for i, (a, b) in enumerate(zip(with_message['published'], without['published'], strict=True)):
      for name, x, y in zip(PUBLISHED, a, b, strict=True):
        self.assertEqual(x, y, (i, name))
    self.assertTrue(np.all(with_message['road_level'] == Level.NORMAL))
    self.assertTrue(np.all(with_message['road_state'] == float(RI.OFF)))
    return with_message

  def test_behind_a_lead(self):
    r = self.identical(HEAVY, personality='aggressive', **{**FOLLOW, 'dur': 15.0})
    self.assertTrue(np.all(r['level'] == Level.NORMAL))
    self.assertTrue(np.all(r['gap_locked'] == 0.0))

  def test_a_launch(self):
    r = self.identical(ICY, personality='standard', **{**LAUNCH, 'dur': 10.0})
    self.assertTrue(np.all(r['accel_limit'] == 2.0))
    self.assertTrue(np.all(r['boost_fade'] == 1.0))

  def test_with_a_slip_light_the_slip_level_is_the_same_too(self):
    r = self.identical(HEAVY, personality='aggressive', slip=SLIP, **{**FOLLOW, 'dur': 15.0})
    self.assertEqual(at(r, 5.0, 'level'), Level.SLIP)

  def test_weather_caution_off_with_the_road_switch_on_is_the_planner_without_the_feature(self):
    kw = {'personality': 'standard', **LAUNCH, 'dur': 10.0}
    off = sim(weather=False, road_switch=True, road=((-99.0, ICY),), record=True, **kw)
    none = sim(weather_hooks=False, record=True, **kw)
    for k in IDENTITY_KEYS:
      self.assertTrue(np.array_equal(off[k], none[k]), k)
    for i, (a, b) in enumerate(zip(off['published'], none['published'], strict=True)):
      for name, x, y in zip(PUBLISHED, a, b, strict=True):
        self.assertEqual(x, y, (i, name))
    self.assertTrue(np.all(off['level'] == Level.NORMAL))

  def test_the_switch_on_and_a_dry_road_is_identical_as_well(self):
    kw = {'personality': 'aggressive', **FOLLOW, 'dur': 15.0}
    dry = sim(weather=True, road_switch=True, road=((-99.0, DRY),), record=True, **kw)
    without = sim(weather=True, road_switch=False, record=True, **kw)
    for k in IDENTITY_KEYS + ('level', 'gap_locked', 'accel_limit', 'boost_fade'):
      self.assertTrue(np.array_equal(dry[k], without[k]), k)
    for i, (a, b) in enumerate(zip(dry['published'], without['published'], strict=True)):
      for name, x, y in zip(PUBLISHED, a, b, strict=True):
        self.assertEqual(x, y, (i, name))
    self.assertTrue(np.all(dry['road_state'] == ROAD_STATE_FRESH))


class TestRoadLevelsLaunch(unittest.TestCase):
  """A launch with nobody ahead, the level starting at t = 0 from a dry road."""

  def case(self, level: int) -> tuple:
    """(the run with the level, the run without the feature's road part: no message, the switch off)."""
    kw = {'personality': 'standard', **LAUNCH}
    on = sim(weather=True, road_switch=True, road=((-99.0, DRY), (0.0, level)), **kw)
    off = sim(weather=True, **kw)
    return on, off

  def test_identical_until_the_answer(self):
    for level in (WET, HEAVY, ICY):
      on, off = self.case(level)
      m = on['t'] < -1e-9
      for k in IDENTITY_KEYS:
        self.assertTrue(np.array_equal(on[k][m], off[k][m]), (level, k))

  def test_each_level_holds_its_limit(self):
    for level, ours, limit in ((WET, Level.WET, 1.2), (HEAVY, Level.HEAVY_WATER, 1.0), (ICY, Level.ICY, 0.8)):
      on, off = self.case(level)
      self.assertGreater(float(off['cmd'].max()), 1.2)   # the scenario wants more than any of the limits
      m = after(on, 0.0)
      self.assertTrue(np.all(on['level'][m] == ours), level)
      self.assertTrue(np.all(on['cmd'] <= on['accel_limit'] + 1e-6), level)
      settled = after(on, (2.0 - limit) / W.RAMP + 0.05)
      self.assertTrue(np.all(on['accel_limit'][settled] == np.float32(limit)), level)
      self.assertLessEqual(float(on['cmd'][settled].max()), limit + 1e-6, level)
      self.assertTrue(on['limiting'][settled].any(), level)
      pulling = after(on, 4.0) & (on['t'] < 10.0)   # well before the set speed comes near
      self.assertTrue(np.allclose(on['cmd'][pulling], limit, atol=1e-6), level)   # at the limit: it does pull, and no more

  def test_the_request_never_steps_and_is_never_asked_to_slow(self):
    for level in (WET, HEAVY, ICY):
      on, off = self.case(level)
      m = after(on, 0.0)
      d = np.diff(on['cmd'][m])
      # while the limit is what holds the request, it comes down no faster than the ramp
      held = (on['limiting'][m][:-1] == 1.0) & (on['limiting'][m][1:] == 1.0)
      self.assertTrue(held.any())
      self.assertGreaterEqual(float(d[held].min()), -W.RAMP * DT_MDL - 1e-6, level)
      # and nowhere does it move faster than the planner's own request does without the feature (nearing the set speed)
      self.assertGreaterEqual(float(d.min()), min(-W.RAMP * DT_MDL, float(np.diff(off['cmd']).min())) - 1e-6, level)
      self.assertLessEqual(float(d.max()), float(np.diff(off['cmd']).max()) + 1e-6, level)
      self.assertGreaterEqual(float(on['cmd'].min()), min(0.0, float(off['cmd'].min())) - 1e-6, level)
      self.assertGreater(at(on, 20.0, 'v'), at(on, 0.0, 'v') + 14.0, level)
      self.assertFalse(on['fcw'].any())

  def test_a_stricter_level_is_slower(self):
    v = [at(self.case(level)[0], 10.0, 'v') for level in (WET, HEAVY, ICY)]
    self.assertGreater(v[0], v[1] + 0.5)
    self.assertGreater(v[1], v[2] + 0.5)
    self.assertLess(v[0], at(self.case(WET)[1], 10.0, 'v') - 1.0)

  def test_the_boost_fades_at_the_loud_levels_only(self):
    self.assertTrue(np.all(self.case(WET)[0]['boost_fade'] == 1.0))
    for level in (HEAVY, ICY):
      on, _ = self.case(level)
      self.assertEqual(at(on, 0.6, 'boost_fade'), 0.0, level)
      self.assertEqual(at(on, -0.1, 'boost_fade'), 1.0, level)


class TestRoadLevelsBehindALead(unittest.TestCase):
  """Behind a steady lead at the saved gap, the level starting at t = 0."""

  def case(self, level: int, personality: str = 'aggressive', v0_mph: float = 67.0) -> tuple:
    """(the run with the level, the run without the feature's road part: no message, the switch off)."""
    kw = {'personality': personality, 'v0_mph': v0_mph, **FOLLOW}
    on = sim(weather=True, road_switch=True, road=((-99.0, DRY), (0.0, level)), **kw)
    off = sim(weather=True, **kw)
    return on, off

  def test_wet_leaves_the_gap_and_everything_else_alone(self):
    # nothing here asks for more than 1.2 m/s2, so the quiet level changes nothing at all: the solver gets the saved gap
    for personality in ('aggressive', 'standard'):
      on, off = self.case(WET, personality)
      for k in IDENTITY_KEYS:
        self.assertTrue(np.array_equal(on[k], off[k]), (personality, k))
      self.assertTrue(np.all(on['gap_locked'] == 0.0))
      self.assertTrue(np.all(on['level'][after(on, 0.0)] == Level.WET))
      self.assertAlmostEqual(at(on, 59.9, 'd'), on['t_follow'] * 67.0 * MPH + 6.0, delta=1.0)

  def test_heavy_water_and_icy_open_the_gap_to_relaxed(self):
    for level, ours, speeds in ((HEAVY, Level.HEAVY_WATER, (34.0, 67.0)), (ICY, Level.ICY, (67.0,))):
      for v0_mph in speeds:
        on, off = self.case(level, 'aggressive', v0_mph)
        m = after(on, 0.0)
        self.assertTrue(np.all(on['gap_locked'][m] == 1.0), level)
        self.assertTrue(np.all(on['level'][m] == ours), level)
        v0 = v0_mph * MPH
        self.assertAlmostEqual(at(on, 59.9, 'd'), long_mpc.get_T_FOLLOW(W.RELAXED) * v0 + 6.0, delta=1.5, msg=(level, v0_mph))
        self.assertGreater(at(on, 59.9, 'd') - at(off, 59.9, 'd'), 3.0)

  def test_the_step_to_relaxed_stays_inside_the_slip_levels_bound(self):
    # the lock is the same act at both loud levels (the limit plays no part behind a steady lead): heavy water in full,
    # icy at the speed and setting where the step is largest
    for level, speeds, settings in ((HEAVY, (34.0, 67.0), ('aggressive', 'standard')), (ICY, (67.0,), ('aggressive',))):
      for v0_mph in speeds:
        for personality in settings:
          on, _ = self.case(level, personality, v0_mph)
          m = after(on, 0.0)
          self.assertGreaterEqual(float(on['cmd'][m].min()), -GAP_STEP_DECEL, (level, v0_mph, personality))
          self.assertGreaterEqual(float((np.diff(on['cmd'][m]) / DT_MDL).min()), -0.5, (level, v0_mph, personality))
          self.assertLessEqual((v0_mph * MPH - float(on['v'][m].min())) / MPH, 3.0, (level, v0_mph, personality))
          self.assertFalse(on['fcw'].any())

  def test_nothing_differs_before_the_answer(self):
    for level in (HEAVY, ICY):
      on, off = self.case(level)
      m = on['t'] < -1e-9
      for k in IDENTITY_KEYS:
        self.assertTrue(np.array_equal(on[k][m], off[k][m]), (level, k))


class TestRoadHoldAndRelease(unittest.TestCase):
  """The messages stop 3 s in. The last one counts for 5 s more, then the level is held (8 s here), then released."""

  def setUp(self):
    self.on = sim(road_hold_s=SHORT_ROAD_HOLD_S, weather=True, road_switch=True, road=((-99.0, DRY), (0.0, ICY)), road_stops=3.0,
                  personality='standard', **{**LAUNCH, 'room_mph': 60.0})
    self.frozen_from = 3.0 + RI.MESSAGE_FRESH_S + DT_MDL
    self.end = self.frozen_from + SHORT_ROAD_HOLD_S

  def test_fresh_then_frozen_then_normal(self):
    self.assertEqual((at(self.on, 2.0, 'level'), at(self.on, 2.0, 'road_state')), (Level.ICY, ROAD_STATE_FRESH))
    self.assertEqual((at(self.on, 7.9, 'level'), at(self.on, 7.9, 'road_state')), (Level.ICY, ROAD_STATE_FRESH))
    self.assertEqual((at(self.on, self.frozen_from + 0.1, 'level'), at(self.on, self.frozen_from + 0.1, 'road_state')),
                     (Level.ICY, ROAD_STATE_FROZEN))
    self.assertEqual((at(self.on, self.end - 0.1, 'level'), at(self.on, self.end - 0.1, 'gap_locked')), (Level.ICY, 1.0))
    self.assertEqual((at(self.on, self.end + 0.1, 'level'), at(self.on, self.end + 0.1, 'gap_locked')), (Level.NORMAL, 0.0))
    self.assertEqual(at(self.on, self.end + 0.1, 'road_state'), float(RI.NO_MESSAGE))

  def test_the_hold_counts_down_in_the_log(self):
    self.assertAlmostEqual(at(self.on, self.frozen_from + 2.0, 'road_hold'), SHORT_ROAD_HOLD_S - 2.0, delta=0.11)
    self.assertEqual(at(self.on, 2.0, 'road_hold'), 0.0)
    self.assertEqual(at(self.on, self.end + 1.0, 'road_hold'), 0.0)

  def test_held_at_the_limit_the_whole_time(self):
    m = after(self.on, 2.5) & (self.on['t'] < self.end - 0.05)
    self.assertTrue(np.all(self.on['accel_limit'][m] == np.float32(0.8)))
    self.assertLessEqual(float(self.on['cmd'][m].max()), 0.8 + 1e-6)

  def test_the_limit_and_the_request_go_back_up_at_the_ramp(self):
    m = after(self.on, self.end - 1.0)
    d = np.diff(self.on['accel_limit'][m])
    self.assertLessEqual(float(d.max()), W.RAMP * DT_MDL + 1e-6)
    self.assertGreaterEqual(float(d.min()), 0.0)
    self.assertEqual(at(self.on, self.end + 2.6, 'accel_limit'), 2.0)
    m = after(self.on, self.end - 1.0) & (self.on['t'] <= self.end + 2.6)
    self.assertLessEqual(float(np.diff(self.on['cmd'][m]).max()), W.RAMP * DT_MDL + 1e-6)
    self.assertGreater(at(self.on, self.end + 2.4, 'cmd'), 0.9)   # and it does come back

  def test_the_boost_comes_back_over_two_seconds(self):
    self.assertEqual(at(self.on, self.end - 0.1, 'boost_fade'), 0.0)
    self.assertEqual(at(self.on, self.end + 2.2, 'boost_fade'), 1.0)


class TestRoadAnnouncedInThePlan(unittest.TestCase):
  def frames(self, level: int, name: str, **kw):
    r = sim(record=True, weather=True, road=((-99.0, DRY), (0.0, level)), personality='aggressive', **{**FOLLOW, 'dur': 12.0}, **kw)
    return r, [i for i, frame in enumerate(r['published']) if name in frame[0]]

  def test_heavy_water_and_icy_reach_the_published_plan_for_five_seconds(self):
    for level, name in ((HEAVY, "weatherCautionHeavyWater"), (ICY, "weatherCautionIcy")):
      r, hits = self.frames(level, name, road_switch=True)
      self.assertEqual(len(hits), W.ANNOUNCE_FRAMES, name)
      self.assertEqual(hits, list(range(hits[0], hits[0] + W.ANNOUNCE_FRAMES)))
      self.assertAlmostEqual(float(r['t'][hits[0]]), 0.0, places=6)

  def test_wet_announces_nothing(self):
    r, _ = self.frames(WET, "weatherCaution", road_switch=True)
    self.assertEqual([i for i, frame in enumerate(r['published']) if "weatherCaution" in frame[0]], [])
    self.assertEqual(at(r, 5.0, 'level'), Level.WET)

  def test_nothing_with_the_switch_off(self):
    for level in (HEAVY, ICY):
      r, _ = self.frames(level, "weatherCaution", road_switch=False)
      self.assertEqual([i for i, frame in enumerate(r['published']) if "weatherCaution" in frame[0]], [])


class TestRoadEndsAPassSoftly(unittest.TestCase):
  PASS = {'on': True, 'sig_off': 99.0, 'lc_started': 1e9, 'dur': 8.0}   # a left signal held behind the lead

  def test_heavy_water_ends_a_pass_in_progress_softly_and_wet_does_not(self):
    plain = sim(weather=True, road_switch=True, road=((-99.0, DRY),), **self.PASS)
    self.assertEqual(at(plain, 2.5, 'state'), State.FOLLOW)
    heavy = sim(weather=True, road_switch=True, road=((-99.0, DRY), (2.0, HEAVY)), **self.PASS)
    ends = [e for e in heavy['ends'] if e[2] == 'weatherCaution']
    self.assertEqual(len(ends), 1, heavy['ends'])
    self.assertEqual(at(heavy, 2.0, 'state'), State.ENDING)
    m = after(heavy, 1.5) & (heavy['t'] <= 6.0)
    self.assertGreaterEqual(float(np.diff(heavy['cmd'][m]).min()), -0.06)
    wet = sim(weather=True, road_switch=True, road=((-99.0, DRY), (2.0, WET)), **self.PASS)
    self.assertEqual([e for e in wet['ends'] if e[2] == 'weatherCaution'], [])
    for k in IDENTITY_KEYS + ('a_pass', 'state'):
      self.assertTrue(np.array_equal(wet[k], plain[k]), k)   # a pass asks for 0.5 m/s2 at the most: the wet limit never binds
    self.assertEqual(at(wet, 5.0, 'level'), Level.WET)


class TestAnnouncedInThePlan(unittest.TestCase):
  """The announcement reaches the published plan: selfdrived takes the planner's events from longitudinalPlanSP."""

  def frames(self, **kw):
    r = sim(record=True, slip=SLIP, personality='aggressive', **{**FOLLOW, 'dur': 12.0}, **kw)
    return r, [i for i, frame in enumerate(r['published']) if "weatherCautionSlip" in frame[0]]

  def test_five_seconds_of_the_event_once_the_light_has_been_off_a_while(self):
    r, hits = self.frames(weather=True)
    self.assertEqual(len(hits), W.ANNOUNCE_FRAMES)
    self.assertEqual(hits, list(range(hits[0], hits[0] + W.ANNOUNCE_FRAMES)))
    self.assertAlmostEqual(float(r['t'][hits[0]]), SLIP[1] + W.ANNOUNCE_QUIET_S - DT_MDL, places=6)
    self.assertTrue(np.all(r['level'][hits] == Level.SLIP))

  def test_nothing_with_the_switch_off(self):
    _, hits = self.frames(weather=False)
    self.assertEqual(hits, [])


class TestPassEndsSoftly(unittest.TestCase):
  PASS = {'on': True, 'sig_off': 99.0, 'lc_started': 1e9, 'dur': 8.0}   # a left signal held behind the lead

  def setUp(self):
    self.plain = sim(weather=True, **self.PASS)
    self.slip = sim(weather=True, slip=(2.0, 3.0), **self.PASS)

  def test_the_pass_runs_without_a_level(self):
    self.assertEqual(at(self.plain, 2.5, 'state'), State.FOLLOW)
    self.assertGreater(at(self.plain, 2.5, 'a_pass'), 0.2)

  def test_identical_until_the_light(self):
    m = self.slip['t'] < 2.0 - 1e-9
    for k in IDENTITY_KEYS + ('a_pass', 'state'):
      self.assertTrue(np.array_equal(self.slip[k][m], self.plain[k][m]), k)

  def test_the_light_ends_the_pass_softly(self):
    ends = [e for e in self.slip['ends'] if e[2] == 'weatherCaution']
    self.assertEqual(len(ends), 1, self.slip['ends'])
    self.assertEqual(at(self.slip, 2.0, 'state'), State.ENDING)
    self.assertEqual(self.slip['pass_count'], 1)
    m = after(self.slip, 2.0)
    self.assertFalse(np.any(self.slip['state'][m] == State.FOLLOW))

  def test_the_request_never_steps_down(self):
    m = after(self.slip, 1.5) & (self.slip['t'] <= 6.0)
    self.assertGreaterEqual(float(np.diff(self.slip['cmd'][m]).min()), -0.06)

  def test_no_new_pass_while_the_level_lasts(self):
    again = sim(weather=True, slip=(-3.0, -2.0), **self.PASS)
    self.assertEqual(again['pass_count'], 0)
    self.assertTrue(np.all(again['state'] == State.OFF))
    self.assertEqual(End.WEATHER_CAUTION, 31)


if __name__ == "__main__":
  unittest.main()
