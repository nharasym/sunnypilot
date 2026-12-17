"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(stop-assist): the pure helpers. unittest.TestCase, setUp only (runs under the on-device shim too).
import math
import random
import unittest

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import (
  StopPointTracker, blocking_lead, comfort_offset, hold_go, median, model_go, offset_m_from_ft, onset_stop_distance,
  planned_stop, points_agree, required_decel,
)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import (
  T_IDXS, plan_cruise, plan_parked, plan_standstill_go, plan_stop,
)


class TestPlannedStop(unittest.TestCase):
  def test_stop_present(self):
    x, v = plan_stop(12.0, 40.0)
    d = planned_stop(x, v)
    assert d is not None and abs(d - 40.0) < 1e-3, d
    assert type(d) is float

  def test_no_stop_when_the_plan_keeps_speed(self):
    assert planned_stop(*plan_cruise(12.0)) is None

  def test_slow_down_that_stays_above_the_stop_speed_is_not_a_stop(self):
    v = np.linspace(10.0, 2.0, len(T_IDXS))
    x = np.cumsum(v) * 0.3
    assert planned_stop(x, v) is None

  def test_stop_speed_threshold(self):
    v = np.linspace(10.0, C.LIGHTS_STOP_V, len(T_IDXS))
    x = np.linspace(0.0, 60.0, len(T_IDXS))
    assert planned_stop(x, v) is None  # exactly 1.0 m/s is not below it
    v[-1] = C.LIGHTS_STOP_V - 0.01
    assert planned_stop(x, v) == 60.0

  def test_beyond_100_m_is_ignored(self):
    x, v = plan_stop(25.0, 120.0)  # stops inside the horizon, 120 m out
    assert float(np.min(v)) == 0.0
    assert planned_stop(x, v) is None

  def test_exactly_100_m_counts(self):
    x, v = plan_stop(25.0, C.MAX_STOP_DIST)
    assert planned_stop(x, v) == C.MAX_STOP_DIST

  def test_minimum_at_the_horizon(self):
    # still slowing at 10 s: the slowest point is the last one, below the stop speed and within 100 m
    v = np.linspace(9.0, 0.5, len(T_IDXS))
    x = np.linspace(0.0, 48.0, len(T_IDXS))
    assert planned_stop(x, v) == 48.0

  def test_minimum_at_the_first_point_is_not_a_planned_stop(self):
    assert planned_stop(*plan_parked()) is None
    assert planned_stop(*plan_standstill_go(30.0)) is None  # v[0..3] = 0: the minimum is the car's own speed

  def test_first_of_equal_minima_is_the_stop_point(self):
    x, v = plan_stop(10.0, 30.0)
    i = int(np.argmax(v == 0.0))
    assert i >= 1 and planned_stop(x, v) == float(x[i])

  def test_broken_plans(self):
    assert planned_stop([], []) is None
    assert planned_stop([1.0], [0.0]) is None
    x, v = plan_stop(12.0, 40.0)
    v = v.copy()
    v[5] = np.nan
    assert planned_stop(x, v) is None
    x2 = x.copy()
    x2[:] = np.nan
    assert planned_stop(x2, plan_stop(12.0, 40.0)[1]) is None
    x3, v3 = plan_stop(12.0, 40.0)
    assert planned_stop(-x3, v3) is None  # a stop behind the car


class TestModelGo(unittest.TestCase):
  def test_standstill_go_is_the_model_stop_flag(self):
    assert model_go(False, -0.5, 0.0)  # at a standstill modeld drops shouldStop only for raw accel >= 0.1
    assert not model_go(True, 0.5, 0.0)

  def test_moving_needs_the_model_to_ask_for_accel(self):
    # modeld's shouldStop is v_ego < 0.3 and accel < 0.1, so it is always False while moving
    assert not model_go(False, 0.0, 1.0)
    assert not model_go(False, 0.09, 0.5)
    assert model_go(False, C.GO_ACCEL, 1.0)
    assert not model_go(False, float('nan'), 1.0)


class TestRequiredDecel(unittest.TestCase):
  def test_value(self):
    v, rem = 10.0, 30.0
    eff = rem - C.LAT_S * v - C.RESERVE_M
    assert math.isclose(required_decel(v, rem), v * v / (2 * eff))

  def test_floor_keeps_it_finite_at_and_past_the_target(self):
    assert math.isclose(required_decel(1.0, 0.0), 1.0 / (2 * C.MIN_EFF_M))
    assert math.isclose(required_decel(1.0, -3.0), 1.0 / (2 * C.MIN_EFF_M))
    assert required_decel(0.0, 5.0) == 0.0


class TestBlockingLead(unittest.TestCase):
  def test_rules(self):
    assert blocking_lead(True, 25.0, 0.0, 20.0)       # before the stop point
    assert blocking_lead(True, 29.0, 0.0, 20.0)       # within the 10 m margin past it
    assert not blocking_lead(True, 31.0, 0.0, 20.0)   # beyond stop + 10 m
    assert not blocking_lead(True, 15.0, C.LEAD_AWAY_VREL, 20.0)  # pulling away by 2 m/s does not block
    assert blocking_lead(True, 15.0, 1.9, 20.0)
    assert not blocking_lead(False, 5.0, -3.0, 20.0)

  def test_measured_from_the_models_point_not_the_target(self):
    # the caller passes the distance to the model's own point: a car stopped 5 m beyond it blocks at any offset
    d_model = 40.0
    for offset_m in (0.0, 10 * C.FT_TO_M, 20 * C.FT_TO_M):
      assert blocking_lead(True, d_model + 5.0, -8.0, d_model), offset_m
      # r70 passed the distance to its target instead: the same car stopped blocking once the offset passed 5 m
      assert blocking_lead(True, d_model + 5.0, -8.0, d_model - offset_m) == (offset_m < 5.0), offset_m


class TestBlockingLeadThrough(unittest.TestCase):
  """r87, Take More Stops on (through=True): a lead that blocks by the r86 rule still lets Stop Assist act if it is driving
  through: braking at LEAD_THROUGH_DECEL from now it would come to rest at or beyond the model's point + LEAD_MARGIN_M.
  Off (the default arguments) is the r86 rule exactly."""

  @staticmethod
  def _r86(present, d_rel, v_rel, d_model):
    return bool(present) and d_rel < d_model + C.LEAD_MARGIN_M and v_rel < C.LEAD_AWAY_VREL

  def test_off_is_the_r86_rule_nan_included(self):
    nan, inf = float('nan'), float('inf')
    for present in (False, True):
      for d_rel in (0.0, 5.0, 29.9, 30.0, 30.1, 80.0, nan, inf):
        for v_rel in (-15.0, -2.0, 0.0, 1.99, 2.0, 5.0, nan):
          for d_model in (20.0, 70.0, nan):
            want = self._r86(present, d_rel, v_rel, d_model)
            assert blocking_lead(present, d_rel, v_rel, d_model) == want
            for v_ego in (0.0, 16.6, nan):
              assert blocking_lead(present, d_rel, v_rel, d_model, v_ego) == want
              assert blocking_lead(present, d_rel, v_rel, d_model, v_ego, False) == want

  def test_a_car_driving_through_does_not_block(self):
    # 50 m ahead at 14.3 m/s, you at 16.6: braking at 3.0 it would rest at 50 + 14.3^2 / 6 = 84.1 m, beyond 70 + 10
    assert blocking_lead(True, 50.0, 14.3 - 16.6, 70.0)
    assert not blocking_lead(True, 50.0, 14.3 - 16.6, 70.0, 16.6, True)

  def test_a_queue_car_still_blocks(self):
    # 33.4 m ahead at 15.5 m/s: it would rest at 33.4 + 15.5^2 / 6 = 73.4 m, short of 71 + 10
    assert blocking_lead(True, 33.4, 15.5 - 16.0, 71.0, 16.0, True)

  def test_a_stopped_or_crawling_car_blocks(self):
    for v_lead in (0.0, 0.5, 2.0):
      assert blocking_lead(True, 60.0, v_lead - 12.0, 55.0, 12.0, True), v_lead

  def test_the_boundary_pins_the_braking(self):
    assert C.LEAD_THROUGH_DECEL == 3.0
    v_ego, v_lead, d_model = 15.0, 12.0, 60.0
    d_edge = d_model + C.LEAD_MARGIN_M - v_lead * v_lead / (2 * 3.0)  # rests exactly at the point + 10 m: driving through
    assert blocking_lead(True, d_edge, v_lead - v_ego, d_model)        # r86 blocks it
    assert not blocking_lead(True, d_edge, v_lead - v_ego, d_model, v_ego, True)
    assert blocking_lead(True, d_edge - 0.01, v_lead - v_ego, d_model, v_ego, True)

  def test_a_lead_speed_below_zero_counts_as_stopped(self):
    assert blocking_lead(True, 40.0, -14.0, 50.0, 12.0, True)  # v_ego + v_rel = -2 m/s

  def test_non_finite_inputs_block_when_on_and_an_absent_lead_never_does(self):
    nan, inf = float('nan'), float('inf')
    good = [50.0, 14.3 - 16.6, 70.0, 16.6]  # d_rel, v_rel, d_model, v_ego: a car driving through
    assert not blocking_lead(True, *good[:3], good[3], True)
    for i in range(4):
      for bad in (nan, inf, -inf):
        args = list(good)
        args[i] = bad
        assert blocking_lead(True, *args[:3], args[3], True), (i, bad)
        assert not blocking_lead(False, *args[:3], args[3], True), (i, bad)

  def test_the_pulling_away_exemption_stays(self):
    for through in (False, True):
      assert not blocking_lead(True, 15.0, C.LEAD_AWAY_VREL, 20.0, 3.0, through)
      assert blocking_lead(True, 15.0, 1.9, 20.0, 3.0, through)  # 4.9 m/s rests at 15 + 4.0 = 19.0 m, short of 20 + 10: blocks

  def test_on_only_ever_removes_blocks(self):
    rng = random.Random(872)
    for _ in range(20000):
      d_rel, v_rel, d_model, v_ego = rng.uniform(0.0, 120.0), rng.uniform(-25.0, 6.0), rng.uniform(0.5, 100.0), rng.uniform(0.0, 25.0)
      if blocking_lead(True, d_rel, v_rel, d_model, v_ego, True):
        assert blocking_lead(True, d_rel, v_rel, d_model), (d_rel, v_rel, d_model, v_ego)


class TestHoldGo(unittest.TestCase):
  def test_needs_the_models_go_and_a_plan_past_its_own_point(self):
    off = 20 * C.FT_TO_M
    thr = off + C.CREEP_GUARD_M
    assert hold_go(False, 0.5, 0.0, thr, off)
    assert hold_go(False, 0.5, 0.0, 60.0, off)
    assert not hold_go(False, 0.5, 0.0, thr - 0.01, off)   # rolls up to its own point: no go
    assert not hold_go(True, 0.5, 0.0, 60.0, off)          # the model says stop
    assert not hold_go(False, 0.05, 0.5, 60.0, off)        # moving: the action must ask for GO_ACCEL
    assert not hold_go(False, 0.5, 0.0, float('nan'), off)
    assert hold_go(False, 0.5, 0.0, C.CREEP_GUARD_M, 0.0)


class TestComfortOffset(unittest.TestCase):
  def test_full_setting_when_reachable_gently(self):
    setting = 20 * C.FT_TO_M
    assert comfort_offset(setting, 80.0, 12.0) == setting
    assert required_decel(12.0, 80.0 - setting) <= C.COMFORT_DECEL

  def test_shrinks_to_exactly_the_room_a_comfortable_stop_needs(self):
    # the room: command lag + reserve + the stop whose braking builds from the model's action to COMFORT_DECEL at JERK_IN
    setting = 20 * C.FT_TO_M
    for v, d, a_model in ((12.0, 56.0, -0.5), (14.0, 72.0, -0.8), (8.0, 30.0, -0.3), (12.0, 58.0, 0.0)):
      off = comfort_offset(setting, d, v, a_model)
      assert 0.0 < off < setting, (v, d, a_model, off)
      need_room = C.LAT_S * v + C.RESERVE_M + onset_stop_distance(v, -a_model)
      assert math.isclose(d - off, need_room, rel_tol=1e-9), (v, d, a_model)
      assert required_decel(v, d - off) < C.COMFORT_DECEL  # an instant-decel sizing would have allowed more offset

  def test_more_model_braking_allows_more_offset(self):
    setting = 20 * C.FT_TO_M
    offs = [comfort_offset(setting, 56.0, 12.0, a) for a in (0.0, -0.3, -0.8, -1.6, -2.5)]
    assert offs == sorted(offs), offs
    assert comfort_offset(setting, 56.0, 12.0, float('nan')) == comfort_offset(setting, 56.0, 12.0, 0.0)
    assert comfort_offset(setting, 56.0, 12.0, 0.5) == comfort_offset(setting, 56.0, 12.0, 0.0)  # accelerating = no braking yet


class TestOnsetStopDistance(unittest.TestCase):
  @staticmethod
  def _integrate(v, a0, peak=C.COMFORT_DECEL, jerk=C.JERK_IN, dt=1e-4):
    s, a = 0.0, min(max(a0, 0.0), peak)
    while v > 0.0:
      s += v * dt - 0.5 * a * dt * dt
      v -= a * dt
      a = min(peak, a + jerk * dt)
    return s

  def test_matches_the_kinematics(self):
    for v, a0 in ((12.0, 0.0), (12.0, 0.5), (6.0, 0.2), (15.0, 1.0), (1.0, 0.0), (0.5, 0.3), (8.0, 1.6), (8.0, 2.4)):
      assert math.isclose(onset_stop_distance(v, a0), self._integrate(v, a0), rel_tol=2e-3, abs_tol=1e-3), (v, a0)

  def test_no_build_up_is_the_constant_decel_distance(self):
    for v in (3.0, 9.0, 18.0):
      assert math.isclose(onset_stop_distance(v, C.COMFORT_DECEL), v * v / (2 * C.COMFORT_DECEL), rel_tol=1e-12)
      assert math.isclose(onset_stop_distance(v, 2.5), v * v / (2 * C.COMFORT_DECEL), rel_tol=1e-12)  # clipped to peak

  def test_less_braking_now_needs_more_room(self):
    ds = [onset_stop_distance(12.0, a0) for a0 in (0.0, 0.4, 0.8, 1.2, 1.6)]
    assert ds == sorted(ds, reverse=True) and ds[0] > ds[-1], ds

  def test_zero_when_even_the_models_point_needs_more(self):
    for setting_ft in (0, 3, 10, 20):
      assert comfort_offset(setting_ft * C.FT_TO_M, 40.0, 12.0) == 0.0
    assert comfort_offset(0.0, 80.0, 12.0) == 0.0  # 0 stays 0

  def test_non_finite_is_zero(self):
    assert comfort_offset(3.0, float('nan'), 10.0) == 0.0
    assert comfort_offset(3.0, 50.0, float('inf')) == 0.0


class TestOffset(unittest.TestCase):
  def test_conversion_and_clamp(self):
    assert offset_m_from_ft(0) == 0.0
    assert math.isclose(offset_m_from_ft(3), 3 * 0.3048)
    assert math.isclose(offset_m_from_ft(10), 10 * 0.3048)
    assert math.isclose(offset_m_from_ft(20), 20 * 0.3048)
    assert math.isclose(offset_m_from_ft(25), 20 * 0.3048)
    assert offset_m_from_ft(-4) == 0.0
    assert math.isclose(offset_m_from_ft(b"7"), 7 * 0.3048)

  def test_unreadable_is_the_default(self):
    for raw in (None, "x", float('nan'), float('inf')):
      assert math.isclose(offset_m_from_ft(raw), C.OFFSET_DEFAULT_FT * 0.3048), raw

  def test_range_and_default(self):
    # owner, 2026-11-29: up to 20 ft, start at 10 ft (r70: 0-10, default 3)
    assert (C.OFFSET_MIN_FT, C.OFFSET_MAX_FT, C.OFFSET_DEFAULT_FT) == (0, 20, 10)


class TestAgreement(unittest.TestCase):
  def test_worst_point_is_dropped(self):
    pts = [40.0, 40.5, 39.8, 40.2, 40.1, 39.9, 40.3, 47.0]
    assert points_agree(pts, 3.0)
    pts2 = [40.0, 40.5, 39.8, 40.2, 40.1, 39.9, 44.0, 47.0]
    assert not points_agree(pts2, 3.0)

  def test_median(self):
    assert median([3.0, 1.0, 2.0]) == 2.0
    assert median([1.0, 2.0, 3.0, 4.0]) == 2.5


class TestTracker(unittest.TestCase):
  def setUp(self):
    self.tr = StopPointTracker()

  def test_target_is_the_median_minus_the_offset(self):
    pts = [50.0, 50.4, 49.8, 50.2, 54.4, 50.1, 49.9]  # one 4.4 m jump
    t = self.tr.start(pts, 0.9, s_now=0.0)
    assert math.isclose(t, 50.1 - 0.9)
    assert type(t) is float

  def test_far_moves_toward_the_car_at_once(self):
    self.tr.start([60.0] * 7, 0.0, s_now=0.0)
    for _ in range(4):
      self.tr.update(55.0, 0.0, 0.05)  # the median flips after 4 of 7
    assert math.isclose(self.tr.target, 55.0)

  def test_far_moves_away_are_rate_limited(self):
    self.tr.start([60.0] * 7, 0.0, s_now=0.0)
    for _ in range(4):
      self.tr.update(63.0, 0.0, 0.05)
    assert math.isclose(self.tr.target, 60.0 + C.FAR_FWD_RATE * 0.05)  # only since the median moved
    for _ in range(20):
      self.tr.update(63.0, 0.0, 0.05)
    assert math.isclose(self.tr.target, 60.0 + C.FAR_FWD_RATE * 0.05 * 21)

  def test_dropout_keeps_the_target(self):
    self.tr.start([60.0] * 7, 0.0, s_now=0.0)
    self.tr.update(None, 10.0, 0.05)
    assert self.tr.target == 60.0

  def test_near_phase_bounds(self):
    self.tr.start([30.0] * 7, 0.0, s_now=0.0)
    assert self.tr.anchor is None
    self.tr.update(30.0, 10.5, 0.05)  # remaining 19.5 <= NEAR_M: anchored
    assert self.tr.anchor == 30.0
    for _ in range(7):
      self.tr.update(40.0, 11.0, 0.05)
    assert math.isclose(self.tr.target, 30.0 + C.NEAR_FWD)
    for _ in range(7):
      self.tr.update(20.0, 11.0, 0.05)
    assert math.isclose(self.tr.target, 30.0 - C.NEAR_BACK)

  def test_anchor_at_start_when_already_near(self):
    self.tr.start([15.0] * 7, 0.0, s_now=0.0)
    assert self.tr.anchor == 15.0

  def test_freeze(self):
    self.tr.start([30.0] * 7, 0.0, s_now=25.0)
    self.tr.freeze()
    for _ in range(10):
      self.tr.update(28.0, 26.0, 0.05)
    assert self.tr.target == 30.0

  def test_reset(self):
    self.tr.start([30.0] * 7, 0.0, s_now=0.0)
    self.tr.reset()
    assert self.tr.target is None and self.tr.anchor is None and not self.tr.frozen
    assert self.tr.update(30.0, 0.0, 0.05) is None
