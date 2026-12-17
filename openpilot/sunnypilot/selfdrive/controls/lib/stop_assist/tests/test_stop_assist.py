"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(stop-assist): the state machine driven through whole stops on a closed-loop sim with numpy inputs.
# unittest.TestCase, setUp only (runs under the on-device shim too). Every scenario also checks the entry invariants.
import itertools
import math
import random
import unittest
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import SOURCE_E2E, StopAssist
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import stop_point as SP
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_assist import PARAMS_EVERY_FRAMES, State, Reason
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import planned_stop, required_decel
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import (
  DT_NS, EPS, T_IDXS, FakeEvents, FakeParams, Sim, assert_clamped, clamp_floor, make_sm, plan_cruise, plan_standstill_go,
  plan_stop, stock_candidates,
)

EVENT = int(custom.OnroadEventSP.EventName.stopAssist)  # the number itself is pinned in test_telemetry_and_events
HOLD_ENTRY = (0.0, SOURCE_E2E, True)
SMOOTH = 1.0 - math.exp(-0.05 / 0.3)  # modeld smooths the published action over 0.3 s


def no_stop_plan(v):
  """A plan without a planned stop: its minimum stays above LIGHTS_STOP_V."""
  x, vv = plan_cruise(v)
  return x, np.maximum(vv, C.LIGHTS_STOP_V + 0.3).astype(np.float32)


def far_stop_plan(v0, d, t_stop=9.5):
  """A plan whose speed falls linearly to 0 at t_stop, where it is d metres ahead (inside the horizon however far d
  is): planned_stop() reads only the first minimum of the speed and the position there."""
  frac = np.clip(T_IDXS / t_stop, 0.0, 1.0)
  return (d * (1.0 - (1.0 - frac) ** 2)).astype(np.float32), (max(float(v0), 0.0) * (1.0 - frac)).astype(np.float32)


def new_sa(lights=True, offset_ft=3, op_long=True, more=False):
  ev = FakeEvents()
  params = FakeParams(lights, offset_ft, more)
  sa = StopAssist(NS(openpilotLongitudinalControl=op_long), ev, params=params)
  return sa, ev, params


def states(records):
  seq = []
  for r in records:
    if not seq or seq[-1] != r['state']:
      seq.append(r['state'])
  return seq


class _Base(unittest.TestCase):
  def setUp(self):
    self.sa, self.ev, self.params = new_sa()
    self.sim = Sim(self.sa, v0=12.0, stop_at=55.0)

  def step(self, **kw):
    self.ev.clear()
    rec = self.sim.step(**kw)
    rec['events'] = list(self.ev.events)
    return rec

  def run_until(self, pred, max_frames=2000):
    for _ in range(max_frames):
      rec = self.step()
      if pred(rec):
        return rec
    raise AssertionError("condition not reached")

  def until_state(self, state, max_frames=2000):
    return self.run_until(lambda r: r['state'] == state, max_frames)

  def to_hold(self):
    self.until_state(State.HOLD)


class TestFullStop(_Base):
  def test_arm_confirm_approach_final_hold_release(self):
    self.to_hold()
    rest_x = self.sim.x
    hold_t0 = self.sim.t
    for _ in range(40):  # 2 s at the red light
      rec = self.step()
      assert rec['state'] == State.HOLD and rec['entries'] == [HOLD_ENTRY]
    self.sim.green = True
    go_t0 = self.sim.t + DT_NS
    rec = self.until_state(State.RELEASED, 40)
    assert rec['entries'] == []
    assert rec['t'] - hold_t0 >= 1e9 * C.HOLD_MIN_S
    assert C.GO_CONFIRM_S - EPS <= (rec['t'] - go_t0) / 1e9 <= C.GO_CONFIRM_S + 0.05 + EPS
    assert rec['reason'] == Reason.GREEN
    self.until_state(State.IDLE, 400)  # drove on: 10 m, 3 m/s, no planned stop for 0.5 s
    assert states(self.sim.records) == [State.CONFIRM, State.APPROACH, State.FINAL, State.HOLD, State.RELEASED, State.IDLE]

    # it stopped at the model's point minus the offset, not beyond the model's point, braking no harder than A_CAP
    target = 55.0 - 3 * C.FT_TO_M
    assert target - 1.0 <= rest_x <= target + 0.3, (rest_x, target)
    out = [r['out_a'] for r in self.sim.records]
    assert min(out) >= -C.A_CAP - EPS
    confirm = [r for r in self.sim.records if r['state'] == State.CONFIRM]
    assert len(confirm) >= int(C.CONFIRM_S / 0.05) and all(r['entries'] == [] for r in confirm)

  def test_event_only_while_approach_or_final(self):
    self.to_hold()
    for _ in range(20):
      self.step()
    self.sim.green = True
    self.until_state(State.IDLE, 600)
    for r in self.sim.records:
      shown = EVENT in r.get('events', [])
      assert shown == (r['state'] in (State.APPROACH, State.FINAL)), (r['state'], shown)

  def test_offset_moves_the_stop_point(self):
    rests = {}
    for ft in (0, 10):
      sa, _ev, _ = new_sa(offset_ft=ft)
      sim = Sim(sa, v0=12.0, stop_at=70.0)  # room for the full 10 ft within COMFORT_DECEL, braking build-up included
      sim.run_until(lambda r: r['state'] == State.HOLD)
      rests[ft] = sim.x
    assert math.isclose(rests[0] - rests[10], 10 * C.FT_TO_M, abs_tol=0.3), rests
    assert rests[0] < 70.0


class TestHoldRelease(_Base):
  def test_regression_hold_releases_on_the_degenerate_standstill_plan(self):
    # the merged plan released on "the plan shows no stop", which a standstill plan never shows: its minimum is
    # the car's own 0 m/s. The model's go must release it.
    self.to_hold()
    for _ in range(int(C.HOLD_MIN_S / 0.05)):  # the 1.0 s dwell
      assert self.step()['entries'] == [HOLD_ENTRY]
    x, v = plan_standstill_go(30.0)
    assert np.all(v[:4] == 0.0) and math.isclose(float(x[-1]), 30.0, abs_tol=1e-3)
    assert float(np.min(v)) < C.LIGHTS_STOP_V and planned_stop(x, v) is None
    self.sim.plan_override = (x, v)
    self.sim.model_stop_override = False
    self.sim.a_model_override = 0.5
    released = None
    for k in range(20):
      rec = self.step()
      if rec['state'] == State.RELEASED:
        released = k
        break
      assert rec['entries'] == [HOLD_ENTRY]
    assert released is not None, "the hold never released"
    assert (released * 0.05) >= C.GO_CONFIRM_S - EPS and released * 0.05 <= C.GO_CONFIRM_S + 0.05 + EPS, released

  def test_single_frame_stop_flicker_restarts_the_go(self):
    self.to_hold()
    for _ in range(25):
      self.step()
    self.sim.green = True
    for _ in range(6):  # 0.3 s of go
      assert self.step()['state'] == State.HOLD
    self.sim.model_stop_override = True  # one frame of "stop"
    assert self.step()['entries'] == [HOLD_ENTRY]
    self.sim.model_stop_override = None
    n = 0
    while self.step()['state'] == State.HOLD:
      n += 1
      assert n < 30
    assert n * 0.05 >= C.GO_CONFIRM_S - EPS, n  # a fresh 0.5 s after the flicker

  def test_single_frame_go_does_not_release(self):
    self.to_hold()
    for _ in range(30):
      self.step()
    self.sim.model_stop_override = False  # the measured 50-100 ms stop-flag dropout
    rec = self.step()
    assert rec['state'] == State.HOLD and rec['entries'] == [HOLD_ENTRY] and rec['out_stop']
    self.sim.model_stop_override = None
    for _ in range(40):
      rec = self.step()
      assert rec['state'] == State.HOLD and rec['entries'] == [HOLD_ENTRY]

  def test_hold_lasts_at_least_the_dwell(self):
    hold = self.until_state(State.HOLD)
    self.sim.green = True  # the light turns green just as the car stops
    rel = self.until_state(State.RELEASED, 100)
    assert rel['t'] - hold['t'] >= 1e9 * C.HOLD_MIN_S - 1

  def test_green_while_crawling_ramps_out_instead_of_stopping(self):
    # below LOW_V_GO the plan minimum is the car's own speed: green is the model asking for accel, held LOW_V_GO_S
    self.until_state(State.FINAL)
    self.run_until(lambda r: r['v'] < 1.0)
    self.sim.green = True
    rec = self.until_state(State.RAMP_OUT, 20)
    assert rec['reason'] == Reason.GREEN
    self.until_state(State.IDLE, 40)
    assert not any(r['state'] == State.HOLD for r in self.sim.records)


class TestCreepGuard(unittest.TestCase):
  """Stopped up to 20 ft short of the model's own stop point, the model may ask to roll up to that point: no go. HOLD
  releases only once the model's go and a plan ending at least CREEP_GUARD_M beyond the model's own point
  (position.x[-1] >= offset + CREEP_GUARD_M) have held together for GO_CONFIRM_S."""

  def _hold(self, ft, stop_at=80.0):
    sa, _, _ = new_sa(offset_ft=ft)
    sim = Sim(sa, v0=12.0, stop_at=stop_at)
    sim.run_until(lambda r: r['state'] == State.HOLD)
    for _ in range(int(C.HOLD_MIN_S / 0.05) + 2):  # past the dwell, the model still says stop
      assert sim.step()['entries'] == [HOLD_ENTRY]
    return sa, sim

  @staticmethod
  def _go(sim, x_end):
    """The model says go (action +0.5, shouldStop false) with a plan that ends x_end ahead."""
    sim.plan_override = plan_standstill_go(x_end)
    sim.model_stop_override = False
    sim.a_model_override = 0.5

  @staticmethod
  def _frames_to_release(sim, limit=40):
    for n in range(limit):
      rec = sim.step()
      if rec['state'] != State.HOLD:
        assert rec['state'] == State.RELEASED and rec['reason'] == Reason.GREEN and rec['entries'] == [], rec['state']
        return n
      assert rec['entries'] == [HOLD_ENTRY]
    return None

  def test_a_go_to_roll_up_to_the_models_point_keeps_the_hold_then_a_real_go_releases(self):
    for ft in (3, 10, 20):
      sa, sim = self._hold(ft)
      assert sa._offset_m == ft * C.FT_TO_M
      self._go(sim, sa._offset_m + 1.0)  # up to its own point and a little beyond
      assert self._frames_to_release(sim, 60) is None, ft  # 3 s of 'go': still held
      self._go(sim, 30.0)  # the real green: the plan drives on
      n = self._frames_to_release(sim)
      assert n is not None and abs(n * 0.05 - C.GO_CONFIRM_S) <= 0.05 + EPS, (ft, n)

  def test_the_threshold_is_offset_plus_the_guard(self):
    for ft in (0, 10, 20):
      for margin, releases in ((-0.5, False), (0.5, True)):
        sa, sim = self._hold(ft)
        self._go(sim, sa._offset_m + C.CREEP_GUARD_M + margin)
        n = self._frames_to_release(sim, 40)
        assert (n is not None) == releases, (ft, margin, n)

  def test_the_threshold_follows_the_comfort_limited_offset(self):
    sa, sim = self._hold(20, stop_at=55.0)  # a late light: the episode uses less than 20 ft
    off = sa._offset_m
    assert off < 20 * C.FT_TO_M - 1.0, off
    self._go(sim, off + C.CREEP_GUARD_M + 0.5)  # still short of 20 ft + the guard
    assert off + C.CREEP_GUARD_M + 0.5 < 20 * C.FT_TO_M + C.CREEP_GUARD_M
    assert self._frames_to_release(sim) is not None

  def test_a_one_frame_long_plan_does_not_release(self):
    sa, sim = self._hold(10)
    self._go(sim, sa._offset_m + 1.0)
    for _ in range(15):
      assert sim.step()['state'] == State.HOLD
    self._go(sim, 40.0)  # one frame of a long plan (the plan end is noisy at reds: p99 18.6 m, max 72 m)
    assert sim.step()['state'] == State.HOLD
    self._go(sim, sa._offset_m + 1.0)
    assert self._frames_to_release(sim, 60) is None


class TestGreenDuringApproach(_Base):
  def _dropout(self, rise_rate):
    self.until_state(State.APPROACH)
    for _ in range(20):
      self.step()
    a = self.sim.records[-1]['a_model']
    start = self._start = len(self.sim.records)
    self.sim.plan_override = plan_cruise(self.sim.v)
    for _ in range(80):
      a = min(a + rise_rate * 0.05, 0.5)
      self.sim.plan_override = plan_cruise(self.sim.v)
      self.sim.a_model_override = a
      rec = self.step()
      if rec['state'] in (State.IDLE, State.CONFIRM):
        break
    return self.sim.records[start:]

  def test_green_ramps_out_and_never_brakes_harder_than_the_model(self):
    recs = self._dropout(rise_rate=1.5)
    assert any(r['state'] == State.RAMP_OUT and r['reason'] == Reason.GREEN for r in recs)
    assert recs[-1]['state'] == State.IDLE
    assert_clamped(self.sim.records, self._start)
    assert not any(stop for r in recs for _, _, stop in r['entries'])

  def test_dropout_while_the_model_still_brakes_is_kept_then_lost(self):
    recs = self._dropout(rise_rate=0.0)
    ramp = [r for r in recs if r['state'] == State.RAMP_OUT]
    assert ramp and ramp[0]['reason'] == Reason.STOP_LOST
    kept = [r for r in recs if r['state'] in (State.APPROACH, State.FINAL)]
    assert (len(kept) + 1) * 0.05 > C.DROP_MAX_S - EPS  # kept for the whole 2.5 s
    assert_clamped(self.sim.records, self._start)

  def test_short_dropout_keeps_the_target(self):
    self.until_state(State.APPROACH)
    for _ in range(10):
      self.step()
    target = self.sa._tracker.target
    self.sim.plan_override = plan_cruise(self.sim.v)
    for _ in range(3):
      assert self.step()['state'] == State.APPROACH
    assert self.sa._tracker.target == target
    self.sim.plan_override = None
    for _ in range(5):
      assert self.step()['state'] == State.APPROACH


class TestExits(_Base):
  def test_lead_cut_in_ramps_out(self):
    self.until_state(State.APPROACH)
    for _ in range(10):
      self.step()
    self.sim.lead = (15.0, 0.0)
    rec = self.step()
    assert rec['state'] == State.RAMP_OUT and rec['reason'] == Reason.LEAD and rec['entries']
    rec = self.until_state(State.IDLE, 60)
    assert rec['reason'] == Reason.LEAD
    for _ in range(20):  # the lead keeps arming blocked
      assert self.step()['state'] == State.IDLE

  def test_gas_releases_and_blocks_rearm_until_cleared(self):
    self.until_state(State.APPROACH)
    for _ in range(10):
      self.step()
    self.sim.gas = True
    rec = self.step()
    assert rec['state'] == State.RELEASED and rec['entries'] == [] and rec['reason'] == Reason.GAS
    for _ in range(10):
      assert self.step()['state'] == State.RELEASED
    self.sim.gas = False
    # the same red light is still ahead and the model still plans it: no re-arm
    for _ in range(300):
      rec = self.step()
      assert rec['state'] == State.RELEASED and rec['entries'] == []
    assert self.sim.v < 0.5  # the model stopped the car on its own
    self.sim.green = True
    self.until_state(State.IDLE, 600)
    # a new stop ahead arms again
    self.sim.green = False
    self.sim.stop_at = self.sim.x + 5 * self.sim.v
    self.until_state(State.CONFIRM, 200)

  def test_gas_tap_before_stop_assist_acts_does_not_lock_out_the_light(self):
    # a tap while IDLE (the model not braking yet) or CONFIRM (no entry yet) ends at IDLE, not RELEASED: once the foot
    # is off, the same light still arms (r70 lost 7 of 68 eGPU red-light stops to this in the open-loop replay)
    for where in (State.IDLE, State.CONFIRM):
      self.setUp()
      self.sim = Sim(self.sa, v0=12.0, stop_at=60.0)
      if where == State.IDLE:
        self.sim.a_model_override = 0.0  # the model is not braking yet: no arm
        for _ in range(5):
          assert self.step()['state'] == State.IDLE
      else:
        self.until_state(State.CONFIRM, 5)
      self.sim.gas = True
      for _ in range(3):
        rec = self.step()
        assert rec['state'] == State.IDLE and rec['reason'] == Reason.GAS and rec['entries'] == [], (where, rec['state'])
      self.sim.gas = False
      self.sim.a_model_override = None
      rec = self.until_state(State.APPROACH, 60)
      assert rec['entries'], where
      self.until_state(State.HOLD)  # and it makes the stop

  def test_gas_once_stop_assist_acts_still_releases(self):
    for where in (State.APPROACH, State.FINAL, State.HOLD, State.RAMP_OUT, State.RELEASED):
      self.setUp()
      if where == State.RAMP_OUT:
        self.until_state(State.APPROACH)
        self.sim.big = True  # a model switch ramps out
        assert self.step()['state'] == State.RAMP_OUT
      elif where == State.RELEASED:
        self.to_hold()
        self.sim.green = True
        self.until_state(State.RELEASED, 40)
      else:
        self.until_state(where)
      self.sim.gas = True
      rec = self.step()
      assert rec['state'] == State.RELEASED and rec['entries'] == [], (where, rec['state'])
      if where != State.RELEASED:
        assert rec['reason'] == Reason.GAS, where

  def test_override_lag_after_the_accelerator_keeps_released(self):
    self.until_state(State.APPROACH)
    self.sim.gas = True
    self.step()
    self.sim.gas = False
    self.sim.long_active = False  # longActive clears 10-20 ms after the accelerator is lifted
    assert self.step()['state'] == State.RELEASED
    self.sim.long_active = True
    assert self.step()['state'] == State.RELEASED

  def test_brake_goes_idle_at_once(self):
    self.until_state(State.APPROACH)
    for _ in range(10):
      self.step()
    self.sim.brake = True
    self.sim.long_active = False
    rec = self.step()
    assert rec['state'] == State.IDLE and rec['entries'] == [] and rec['reason'] == Reason.BRAKE

  def test_disengage_goes_idle_at_once(self):
    self.to_hold()
    self.sim.long_active = False
    self.sim.enabled = False
    rec = self.step()
    assert rec['state'] == State.IDLE and rec['entries'] == [] and rec['reason'] == Reason.DISENGAGED

  def test_setting_off_while_approaching_ramps_out_then_off(self):
    self.until_state(State.APPROACH)
    self.params.d["StopAssistLights"] = False
    rec = self.until_state(State.RAMP_OUT, 61)
    assert rec['reason'] == Reason.SETTING_OFF and rec['entries']
    rec = self.until_state(State.OFF, 60)
    assert rec['entries'] == []
    for _ in range(100):
      assert self.step()['entries'] == []

  def test_setting_off_during_hold_keeps_the_hold(self):
    self.to_hold()
    self.params.d["StopAssistLights"] = False
    for _ in range(80):  # past the next settings read
      rec = self.step()
      assert rec['state'] == State.HOLD and rec['entries'] == [HOLD_ENTRY]
    self.sim.green = True
    rec = self.until_state(State.OFF, 40)
    assert rec['entries'] == []

  def test_offset_change_applies_only_from_idle(self):
    self.until_state(State.APPROACH)
    target = self.sa._tracker.target
    self.params.d["StopAssistLightsOffsetFt"] = 10
    for _ in range(70):
      self.step()
    assert self.sa._offset_m == 3 * C.FT_TO_M
    assert abs(self.sa._tracker.target - target) < 1.6  # tracked, not shifted by the new offset
    self.to_hold()
    self.sim.green = True
    self.until_state(State.IDLE, 600)
    self.step()
    assert math.isclose(self.sa._offset_m, 10 * C.FT_TO_M)

  def test_model_gap_goes_idle(self):
    self.until_state(State.APPROACH)
    rec = self.step(dt_ns=int((C.MODEL_GAP_S + 0.05) * 1e9))
    assert rec['state'] == State.IDLE and rec['entries'] == [] and rec['reason'] == Reason.MODEL_GAP

  def test_model_switch_ramps_out_and_blocks_arming(self):
    self.sim.model_scale = 1.0
    self.until_state(State.APPROACH)
    self.sim.big = True
    rec = self.step()
    t_switch = rec['t']
    assert rec['state'] == State.RAMP_OUT and rec['reason'] == Reason.MODEL_SWITCH and rec['entries']
    rec = self.run_until(lambda r: r['state'] == State.CONFIRM, 200)
    assert rec['t'] - t_switch >= 1e9 * C.MODEL_SWITCH_BLOCK_S

  def test_model_switch_keeps_a_hold(self):
    self.to_hold()
    self.sim.big = True
    for _ in range(10):
      rec = self.step()
      assert rec['state'] == State.HOLD and rec['entries'] == [HOLD_ENTRY]

  def test_new_stop_beyond_the_target_ramps_out(self):
    self.until_state(State.APPROACH)
    self.sim.stop_at += 12.0  # the model now plans a different stop, well beyond ours
    rec = self.until_state(State.RAMP_OUT, 30)
    assert rec['reason'] == Reason.NEW_STOP

  def test_no_e2e_candidate_returns_nothing(self):
    self.until_state(State.APPROACH)
    self.sim.with_e2e = False
    rec = self.step()
    assert rec['entries'] == [] and rec['reason'] == Reason.NO_MODEL_CANDIDATE and rec['state'] == State.IDLE
    for _ in range(100):
      assert self.step()['entries'] == []


class TestArming(_Base):
  def _never(self, frames=80, each=None):
    for _ in range(frames):
      if each is not None:
        each()
      rec = self.step()
      assert rec['state'] in (State.OFF, State.IDLE) and rec['entries'] == [], rec['state']
    return rec

  def test_too_late_is_refused(self):
    self.sim.stop_at = 25.0  # 12 m/s with 25 m left needs more than MAX_ARM_NEED
    rec = self._never(3)
    assert rec['reason'] == Reason.TOO_LATE

  def test_speed_band(self):
    self.sim.v = C.ARM_V_MIN - 0.1  # an easy stop (need ~0.4 m/s^2), refused only for the speed
    self.sim.stop_at = 12.0
    self.sim.a_model_override = -0.2
    self._never()
    # above ARM_V_MAX every stop within 100 m is also too late, so check that the speed gate is the one that fired
    sa, _ev, _ = new_sa()
    sim = Sim(sa, v0=C.ARM_V_MAX + 0.5, stop_at=90.0)
    sim.a_model_override = -0.2
    for _ in range(20):
      rec = sim.step()
      assert rec['state'] == State.IDLE and rec['reason'] == Reason.NONE, rec['reason']

  def test_model_not_braking_does_not_arm(self):
    self.sim.a_model_override = C.ARM_MODEL_ACCEL + 0.01
    self._never()

  def test_force_decel_blocks_arming(self):
    self.sim.force_decel = True
    self._never()

  def test_lead_blocks_arming(self):
    def queued():  # a car stopped 5 m before the line: the lead planner owns this stop
      self.sim.lead = (self.sim.stop_at - self.sim.x - 5.0, -self.sim.v)
    rec = self._never(each=queued)
    assert rec['reason'] == Reason.LEAD  # r87: IDLE records the refusal (r86 kept the old reason, NONE here)

  def test_queued_lead_blocks_at_every_offset(self):
    # a car waiting at the light, stopped 5 m beyond the model's own stop point: the lead planner owns this stop at any
    # offset. (Measured from our target, 20 ft let Stop Assist arm and stop ~35 ft behind the waiting car.)
    for ft in (0, 3, 10, 20):
      sa, _, _ = new_sa(offset_ft=ft)
      sim = Sim(sa, v0=12.0, stop_at=55.0)
      for _ in range(80):
        sim.lead = (sim.stop_at + 5.0 - sim.x, -sim.v)
        rec = sim.step()
        assert rec['state'] == State.IDLE and rec['entries'] == [], (ft, rec['state'])
      sa, _, _ = new_sa(offset_ft=ft)  # the same stop without the lead arms: the lead was the reason
      Sim(sa, v0=12.0, stop_at=55.0).run_until(lambda r: r['state'] == State.CONFIRM, 40)

  def test_queued_lead_appearing_mid_approach_ramps_out_at_20_ft(self):
    sa, _, _ = new_sa(offset_ft=20)
    sim = Sim(sa, v0=12.0, stop_at=55.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH)
    for _ in range(5):
      sim.step()
    sim.lead = (sim.stop_at + 5.0 - sim.x, -sim.v)
    rec = sim.step()
    assert rec['state'] == State.RAMP_OUT and rec['reason'] == Reason.LEAD and rec['entries'], rec['state']

  def test_lead_beyond_the_stop_point_plus_margin_does_not_block(self):
    self.sim.lead = (55.0 + C.LEAD_MARGIN_M + 5.0, 0.0)
    self.until_state(State.APPROACH, 40)

  def test_lead_pulling_away_does_not_block(self):
    self.sim.lead = (40.0, C.LEAD_AWAY_VREL + 0.5)
    self.until_state(State.APPROACH, 40)

  def test_scattered_points_do_not_confirm(self):
    flip = [0]

    def scatter():
      flip[0] ^= 1
      d = 55.0 - self.sim.x + (4.0 if flip[0] else -4.0)
      return plan_stop(self.sim.v, d)
    for _ in range(40):
      self.sim.plan_override = scatter()
      rec = self.step()
      assert rec['state'] in (State.IDLE, State.CONFIRM) and rec['entries'] == []

  def test_setting_off_never_arms(self):
    self.params.d["StopAssistLights"] = False
    rec = self._never(300)
    assert rec['state'] == State.OFF and rec['reason'] == Reason.SETTING_OFF


class TestComfortOffset(unittest.TestCase):
  """The offset is decided at confirmation and held for the episode: the full setting if that stop needs at most
  COMFORT_DECEL, else less, down to 0. Refused (TOO_LATE) only if even 0 needs more than MAX_ARM_NEED."""

  def _drive(self, ft, v0, stop_at):
    sa, _, _ = new_sa(offset_ft=ft)
    sim = Sim(sa, v0=v0, stop_at=stop_at)
    offsets, telemetry = [], []
    for _ in range(2000):
      rec = sim.step()
      if rec['state'] in (State.APPROACH, State.FINAL, State.HOLD):
        offsets.append(sa._offset_m)
        msg = custom.LongitudinalPlanSP.new_message()
        sa.fill(msg.stopAssist)
        telemetry.append(msg.stopAssist.offsetM)
      if rec['state'] == State.HOLD and len(offsets) > 1 and sim.records[-2]['state'] == State.HOLD:
        break
    return sa, sim, offsets, telemetry

  def test_full_offset_when_there_is_room(self):
    for ft in (3, 10, 20):
      _sa, sim, offsets, telemetry = self._drive(ft, 12.0, 80.0)
      assert sim.records[-1]['state'] == State.HOLD, ft
      assert all(o == ft * C.FT_TO_M for o in offsets), (ft, set(offsets))
      assert all(abs(o - ft * C.FT_TO_M) < 1e-6 for o in telemetry), ft  # offsetM logs the offset in use
      target = 80.0 - ft * C.FT_TO_M
      assert target - 1.0 <= sim.x <= target + 0.3, (ft, sim.x, target)

  def test_late_light_shrinks_the_offset_and_holds_it(self):
    # 12 m/s with the model's point 55 m ahead: 20 ft is not reachable at COMFORT_DECEL by the time it confirms
    _sa, sim, offsets, telemetry = self._drive(20, 12.0, 55.0)
    assert sim.records[-1]['state'] == State.HOLD
    off = offsets[0]
    assert 0.5 < off < 20 * C.FT_TO_M - 0.5, off
    assert all(o == off for o in offsets)  # decided once, held through approach, final and hold
    assert all(abs(o - off) < 1e-6 for o in telemetry)
    assert 55.0 - off - 1.0 <= sim.x <= 55.0 - off + 0.3, (sim.x, off)
    # the stop it made needed about COMFORT_DECEL, not the full 20 ft's harder stop (slew and lag add a little)
    entries = [r['entries'][0][0] for r in sim.records if r['entries'] and r['state'] in (State.APPROACH, State.FINAL)]
    assert min(entries) >= -C.COMFORT_DECEL - 0.2, min(entries)

  def test_regression_short_slow_stops_stay_near_the_comfort_decel(self):
    # r72 review F2: the offset was sized for COMFORT_DECEL from the first frame, but the command starts from the model's
    # weak action and deepens at JERK_IN, so short, slow stops at 10-20 ft peaked at 1.84-2.23 (0 ft: 1.15-1.27).
    # Sized with the build-up, they stay within 0.1 of COMFORT_DECEL (measured 1.61-1.64) and still pull back.
    for v0, stop_at, scale in ((6.0, 18.0, 0.8), (7.1, 26.2, 0.5), (7.0, 27.0, 0.56)):
      for ft in (10, 20):
        sa, _, _ = new_sa(offset_ft=ft)
        sim = Sim(sa, v0=v0, stop_at=stop_at, model_scale=scale, lag_s=0.2)
        sim.eof_age_s = 0.055
        peak, offset = 0.0, None
        for _ in range(3000):
          rec = sim.step()
          if rec['state'] in (State.APPROACH, State.FINAL):
            peak, offset = min(peak, rec['out_a']), sa._offset_m
          if rec['state'] == State.HOLD:
            break
        assert rec['state'] == State.HOLD, (v0, stop_at, ft, rec['state'])
        assert peak >= -C.COMFORT_DECEL - 0.1, (v0, stop_at, ft, peak, offset)
        assert offset > 1.0, (v0, stop_at, ft, offset)  # still a real pull-back, not a refusal

  def test_a_light_r70_refused_at_20_ft_now_gets_stop_assist(self):
    # 12 m/s, model's point 40 m ahead: r70's gate with the full 20 ft needed more than MAX_ARM_NEED and refused
    sa, _, _ = new_sa(offset_ft=20)
    sim = Sim(sa, v0=12.0, stop_at=40.0)
    rec0 = sim.step()
    d = 40.0 - (0.0 - 12.0 * sim.eof_age_s)
    assert required_decel(12.0, d - 20 * C.FT_TO_M) > C.MAX_ARM_NEED  # the r70 refusal
    assert required_decel(12.0, d) <= C.MAX_ARM_NEED                  # but the model's own point is reachable
    assert rec0['state'] == State.CONFIRM, rec0['state']
    sim.run_until(lambda r: r['state'] == State.HOLD, 2000)
    assert sa._offset_m < 20 * C.FT_TO_M
    assert sim.x <= 40.0 + 0.1, sim.x  # never beyond the model's point
    assert not any(r['reason'] == Reason.TOO_LATE for r in sim.records)

  def test_refused_only_if_even_zero_is_too_late(self):
    for ft in (0, 10, 20):
      sa, _, _ = new_sa(offset_ft=ft)
      sim = Sim(sa, v0=12.0, stop_at=33.0)
      d = 33.0 + 12.0 * sim.eof_age_s
      assert required_decel(12.0, d) > C.MAX_ARM_NEED
      for _ in range(3):
        rec = sim.step()
        assert rec['state'] == State.IDLE and rec['entries'] == [] and rec['reason'] == Reason.TOO_LATE, (ft, rec['state'])

  def test_idle_logs_the_setting_again_after_the_episode(self):
    sa, sim, offsets, _ = self._drive(20, 12.0, 55.0)
    assert offsets[0] < 20 * C.FT_TO_M
    sim.green = True
    sim.run_until(lambda r: r['state'] == State.IDLE, 600)
    sim.step()
    msg = custom.LongitudinalPlanSP.new_message()
    sa.fill(msg.stopAssist)
    assert abs(msg.stopAssist.offsetM - 20 * C.FT_TO_M) < 1e-6


class TestInert(unittest.TestCase):
  def test_no_openpilot_longitudinal_is_always_nothing(self):
    class Raising:
      def get_bool(self, k, block=False):
        raise AssertionError("params read while inert")
      get = get_bool
    sa = StopAssist(NS(openpilotLongitudinalControl=False), FakeEvents(), params=Raising())
    sim = Sim(sa, v0=12.0, stop_at=55.0)
    for _ in range(400):
      rec = sim.step()
      assert rec['entries'] == [] and rec['state'] == State.OFF
    assert not sa._faulted

  def test_a_broken_car_params_is_inert(self):
    sa = StopAssist(None, FakeEvents(), params=FakeParams())
    sim = Sim(sa, v0=12.0, stop_at=55.0)
    for _ in range(50):
      assert sim.step()['entries'] == []

  def test_constructor_reads_nothing(self):
    class Raising:
      def __getattr__(self, name):
        raise AssertionError("touched in the constructor")
    StopAssist(NS(openpilotLongitudinalControl=True), Raising(), params=Raising())


class TestDropoutNearTheStop(_Base):
  """Over the last seconds of every stop the model's action eases toward 0 by itself while it still brakes. A short
  plan dropout there is not a green unless the model has (nearly) stopped braking: the stop stays ours. (As built,
  a 0.1 m/s^2 rise during a 5-6 frame dropout ramped out, and the car then stopped where stock would.)"""

  def _drive_to(self, where):
    self.sim = Sim(self.sa, v0=11.0, stop_at=60.0)
    if where == State.APPROACH:
      self.run_until(lambda r: r['state'] == State.APPROACH and r['v'] < 8.0)
    else:
      self.run_until(lambda r: r['state'] == State.FINAL and r['v'] <= 2.6)
      assert self.sim.v >= C.LOW_V_GO  # the dropout rules apply here, not the low-speed go

  def test_easing_action_during_a_short_dropout_keeps_the_stop(self):
    for rate in (0.24, 0.5, 0.64):  # the logged end-of-stop easing is 0.46-0.64 m/s^3
      self.setUp()
      self._drive_to(State.FINAL)
      a = self.sim.records[-1]['a_model']
      prev = self.sim.records[-1]['entries'][0][0]
      assert a < C.DROP_GREEN_ACCEL - 0.1, a
      for _ in range(6):  # 0.3 s without a planned stop; the action rises 0.07-0.19 m/s^2 but still brakes
        a += rate * 0.05
        self.sim.plan_override = no_stop_plan(self.sim.v)
        self.sim.a_model_override = a
        rec = self.step()
        assert rec['state'] == State.FINAL and rec['entries'], (rate, rec['state'], a)
        assert rec['entries'][0][0] >= clamp_floor(prev, a) - EPS  # the dropout clamp still applies
        prev = rec['entries'][0][0]
      self.sim.plan_override = self.sim.a_model_override = None
      rec = self.run_until(lambda r: r['state'] != State.FINAL, 400)
      assert rec['state'] == State.HOLD, (rate, rec['state'])
      target = 60.0 - 3 * C.FT_TO_M
      assert target - 1.0 <= self.sim.x <= target + 0.3, (rate, self.sim.x, target)

  def test_a_real_green_is_still_caught_within_a_few_frames(self):
    for where in (State.APPROACH, State.FINAL):
      self.setUp()
      self._drive_to(where)
      a = self.sim.records[-1]['a_model']
      prev = self.sim.records[-1]['entries'][0][0]
      for k in range(1, 30):
        a = SMOOTH * 0.8 + (1.0 - SMOOTH) * a  # the raw action jumps to +0.8
        self.sim.plan_override = no_stop_plan(self.sim.v)
        self.sim.a_model_override = a
        rec = self.step()
        assert rec['entries'] == [] or rec['entries'][0][0] >= clamp_floor(prev, a) - EPS, (where, k)
        prev = rec['entries'][0][0] if rec['entries'] else None
        if rec['state'] == State.RAMP_OUT:
          break
      assert rec['state'] == State.RAMP_OUT and rec['reason'] == Reason.GREEN and k <= 4, (where, k, rec['state'])


class TestClampSlew(_Base):
  """r70 lifted the entry to the dropout clamp (the model's action - DROP_CLAMP) in one frame: replay steps p90
  0.45-0.60 m/s^2, up to ~1. It now rises at most RAMP_FAST_MAX, i.e. 0.2 m/s^2 per 50 ms frame, in the law
  (dropout while the model still brakes) and in the ramp-out (green)."""
  STEP = C.RAMP_FAST_MAX * 0.05

  def _deep(self):
    self.sim = Sim(self.sa, v0=12.0, stop_at=48.0)  # a late light: the entry brakes well beyond the model
    rec = self.run_until(lambda r: r['state'] == State.APPROACH and bool(r['entries']) and r['entries'][0][0] < -1.4)
    return rec['entries'][0][0]

  def _jump(self, a_model, frames):
    """The plan drops the stop and the model's action jumps (raw, unsmoothed: the worst case) to a_model."""
    recs = []
    for _ in range(frames):
      self.sim.plan_override = no_stop_plan(self.sim.v)
      self.sim.a_model_override = a_model
      recs.append(self.step())
    return recs

  def _steps(self, a0, recs):
    seq = [a0] + [r['entries'][0][0] for r in recs if r['entries']]
    return [b - a for a, b in itertools.pairwise(seq)]

  def test_green_jump_rises_at_most_0_2_per_frame(self):
    a0 = self._deep()
    assert 0.8 - C.DROP_CLAMP - a0 > 2 * self.STEP  # r70 would have jumped more than 0.4 in one frame
    recs = self._jump(0.8, 40)
    steps = self._steps(a0, recs)
    assert max(steps) <= self.STEP + EPS, max(steps)
    assert any(r['reason'] == Reason.GREEN for r in recs)
    # and it still lets go: the entry reaches the clamp line in the frames the slew needs, then ends
    n = math.ceil((0.8 - C.DROP_CLAMP - a0) / self.STEP)
    braking = [r for r in recs if r['entries'] and r['entries'][0][0] < 0.8 - C.DROP_CLAMP - EPS]
    assert len(braking) <= n, (len(braking), n)
    assert recs[-1]['state'] == State.IDLE and recs[-1]['entries'] == []

  def test_dropout_while_braking_rises_at_most_0_2_per_frame(self):
    a0 = self._deep()
    a_model = -0.5  # the model still brakes: no green, the stop is kept (law + clamp)
    assert a_model - C.DROP_CLAMP - a0 > 2 * self.STEP
    recs = self._jump(a_model, 15)
    assert all(r['state'] in (State.APPROACH, State.FINAL) and r['entries'] for r in recs), [r['state'] for r in recs]
    steps = self._steps(a0, recs)
    assert max(steps) <= self.STEP + EPS, max(steps)
    n = math.ceil((a_model - C.DROP_CLAMP - a0) / self.STEP)
    assert abs(recs[n]['entries'][0][0] - (a_model - C.DROP_CLAMP)) < 1e-6  # on the clamp line once the slew caught up
    assert_clamped(self.sim.records, len(self.sim.records) - len(recs))


class TestLowSpeedGreen(_Base):
  """A green while FINAL brakes below LOW_V_GO. The go is confirmed over LOW_V_GO_S, meanwhile the command may only
  ease; the ramp-out then reaches the stock minimum within GO_CONFIRM_S (at most RAMP_FAST_MAX), and a car that stops
  meanwhile is let go at once. The restraint after the model's go never exceeds what a held stop gets (HOLD_MIN_S +
  GO_CONFIRM_S). As built, a deep command kept the car stopped with a negative target until 2.15 s after the go."""
  BOUND_S = C.HOLD_MIN_S + C.GO_CONFIRM_S

  @staticmethod
  def _green(sim):
    """Turn the light green; the frames until Stop Assist no longer restrains the car (no hold, and the entry gone or
    at or above the stock minimum)."""
    sim.green = True
    t_go = sim.t
    recs = []
    for _ in range(200):
      rec = sim.step()
      recs.append(rec)
      e = rec['entries'][0] if rec['entries'] else None
      if e is None or (e[0] >= rec['stock_min'] - EPS and not e[2]):
        return t_go, recs
    raise AssertionError("still restraining 10 s after the go")

  def test_deep_braking_at_a_crawl_lets_go_quickly(self):
    # a slow car (lag 0.44 s) and a weak, late model: FINAL is at the -2.5 cap at 1.4 m/s when the light turns green.
    # (r70: 2 ft with the model's point at 56.64 m. The comfort limit now spends those 2 ft on this late stop, so the
    # same target is set with 0 ft and the point at 56.64 - 2 ft.)
    sa, _, _ = new_sa(offset_ft=0)
    sim = Sim(sa, v0=13.75, stop_at=56.03, model_scale=0.41, lag_s=0.44)
    sim.eof_age_s = 0.12
    rec = sim.run_until(lambda r: r['state'] == State.FINAL and 0.3 < r['v'] < 1.4 and bool(r['entries']) and
                        r['entries'][0][0] <= -2.0, 3000)
    a_go = rec['entries'][0][0]
    t_go, recs = self._green(sim)
    assert (recs[-1]['t'] - t_go) / 1e9 <= C.LOW_V_GO_S + C.GO_CONFIRM_S + 0.05 + EPS, (recs[-1]['t'] - t_go) / 1e9
    seq = [a_go] + [r['entries'][0][0] for r in recs if r['entries']]
    assert all(b >= a - EPS for a, b in itertools.pairwise(seq)), seq  # never brakes harder after the go
    assert any(r['state'] == State.RAMP_OUT and r['reason'] == Reason.GREEN for r in recs)
    assert not any(r['state'] == State.HOLD for r in recs)

  def test_a_ramp_out_at_a_standstill_ends_on_the_models_go(self):
    self.until_state(State.FINAL)
    self.run_until(lambda r: r['v'] < 1.0)
    self.sim.green = True
    self.until_state(State.RAMP_OUT, 20)
    self.sim.v = 0.0  # the car has come to a standstill and the model asks to go: nothing left to ease
    rec = self.step()
    assert rec['entries'] == [] and rec['state'] == State.IDLE and rec['reason'] == Reason.GREEN

  def test_a_ramp_out_at_a_standstill_keeps_easing_while_the_model_says_stop(self):
    self.until_state(State.FINAL)
    self.run_until(lambda r: r['v'] < 1.0)
    self.sim.big = True  # a model switch ramps out at once
    rec = self.step()
    assert rec['state'] == State.RAMP_OUT and rec['entries']
    self.sim.v = 0.0
    a = rec['entries'][0][0]
    rec = self.step()
    assert rec['state'] == State.RAMP_OUT and rec['entries'] and rec['entries'][0][0] > a  # no step, still easing

  def test_sweep_of_greens_at_a_crawl(self):
    rng = random.Random(1127)
    n, worst = 0, 0.0
    for _ in range(150):
      sa, _, _ = new_sa(offset_ft=rng.randint(C.OFFSET_MIN_FT, C.OFFSET_MAX_FT))
      sim = Sim(sa, v0=rng.uniform(4.0, 18.0), stop_at=rng.uniform(25.0, 100.0), model_scale=rng.uniform(0.5, 1.1),
                lag_s=rng.uniform(0.15, 0.4))
      sim.eof_age_s = rng.uniform(0.03, 0.12)
      v_go = rng.uniform(0.3, C.LOW_V_GO)
      rec = None
      for _ in range(4000):
        rec = sim.step()
        if rec['state'] == State.HOLD or (rec['state'] == State.FINAL and 0.3 < rec['v'] < v_go):
          break
      if rec['state'] != State.FINAL:
        continue
      v_at, a_at = sim.v, rec['entries'][0][0]
      t_go, recs = self._green(sim)
      n += 1
      worst = max(worst, (recs[-1]['t'] - t_go) / 1e9)
      moving = [r for r in recs if r['state'] != State.HOLD and r['entries']]
      assert all(b['entries'][0][0] >= a['entries'][0][0] - EPS for a, b in itertools.pairwise(moving))
      if v_at >= 0.7 and a_at >= -2.0:  # slower or deeper, the car's own lag stops it whatever the entry does
        assert min(r['v'] for r in recs) > 0.0, (v_at, a_at)
    assert n >= 60, n
    assert worst <= self.BOUND_S + EPS, worst


class TestRampEnd(_Base):
  def test_ends_without_a_step_at_a_launch(self):
    # launch-like stock candidates (MPC 1.5, cruise 2.0): as built the ramp stopped at +0.5 and the planner output
    # then jumped to the stock minimum in one frame (+0.51 m/s^2)
    self.until_state(State.FINAL)
    self.run_until(lambda r: r['v'] < 1.2)
    self.sim.mpc_accel, self.sim.cruise_accel = 1.5, 2.0
    self.sim.green = True
    self.sim.a_model_override = 1.0
    prev = self.sim.records[-1]
    for _ in range(80):
      rec = self.step()
      if prev['entries'] and not rec['entries']:
        break
      prev = rec
    else:
      raise AssertionError("the ramp never ended")
    assert prev['state'] == State.RAMP_OUT and rec['state'] == State.IDLE
    step = rec['out_a'] - prev['out_a']
    assert step <= max(rec['stock_min'] - prev['stock_min'], 0.0) + C.RAMP_FAST_MAX * 0.05 + EPS, step


class TestReleasedSurvivesHiccups(_Base):
  """After the accelerator ('I'll take this light') nothing re-arms on that light until RELEASED clears, not even
  after a model hiccup or one frame without the model's candidate."""

  def _released(self):
    self.sim = Sim(self.sa, v0=13.0, stop_at=95.0)
    self.until_state(State.APPROACH)
    self.sim.gas = True
    for _ in range(3):
      assert self.step()['state'] == State.RELEASED
    self.sim.gas = False
    for _ in range(10):
      assert self.step()['state'] == State.RELEASED

  def _no_rearm(self):
    for _ in range(200):  # the same light is still ahead and the model still plans it
      rec = self.step()
      assert rec['state'] == State.RELEASED and rec['entries'] == [], rec['state']

  def test_a_model_gap_keeps_released(self):
    self._released()
    rec = self.step(dt_ns=int((C.MODEL_GAP_S + 0.05) * 1e9))
    assert rec['state'] == State.RELEASED and rec['entries'] == []
    self._no_rearm()

  def test_a_frame_without_the_model_candidate_keeps_released(self):
    self._released()
    self.sim.with_e2e = False
    rec = self.step()
    assert rec['state'] == State.RELEASED and rec['entries'] == []
    self.sim.with_e2e = True
    self._no_rearm()


class TestInterleavedPlans(_Base):
  """A frame that plans a stop well beyond ours (the next light) is 'our stop missing' too, and mixed frames keep both
  timers running: a plan alternating between the next light and no stop cannot keep Stop Assist braking through a
  green. (As built: 8.5-9.4 s with 'Stopping' shown, the car up to 47 m past the target.)"""

  def _approach_then(self, pattern, a_toward, frames=60):
    self.sim = Sim(self.sa, v0=11.0, stop_at=60.0)
    self.run_until(lambda r: r['state'] == State.APPROACH and r['v'] < 9.0)
    a = self.sim.records[-1]['a_model']
    prev = self.sim.records[-1]['entries'][0][0]
    recs = []
    for k in range(1, frames + 1):
      a = SMOOTH * a_toward + (1.0 - SMOOTH) * a
      if pattern(k):  # the next light, 40 m beyond ours
        cam_x = self.sim.x - self.sim.v * self.sim.eof_age_s
        self.sim.plan_override = far_stop_plan(self.sim.v, self.sim.stop_at + 40.0 - cam_x)
      else:
        self.sim.plan_override = no_stop_plan(self.sim.v)
      self.sim.a_model_override = a
      rec = self.step()
      recs.append(rec)
      for e, _, _ in rec['entries']:
        assert e >= clamp_floor(prev, a) - EPS, (k, e, a)  # never harsher than the model once our stop is missing
      prev = rec['entries'][0][0] if rec['entries'] else None
      if rec['state'] not in (State.APPROACH, State.FINAL):
        return k, recs
    return None, recs

  def test_next_light_and_no_stop_alternating_after_a_green_ramps_out(self):
    for name, pattern in (("1:1", lambda k: k % 2 == 1), ("3:1", lambda k: k % 4 != 0), ("9:1", lambda k: k % 10 != 0)):
      self.setUp()
      k, recs = self._approach_then(pattern, a_toward=0.6)
      assert k is not None and k <= 20, (name, k)
      assert recs[-1]['state'] == State.RAMP_OUT, (name, recs[-1]['state'])

  def test_the_next_light_alone_while_the_model_brakes_is_a_new_stop(self):
    k, recs = self._approach_then(lambda k: True, a_toward=-0.5)
    assert k is not None and k * 0.05 <= C.NEW_STOP_S + 0.05 + EPS, k
    assert recs[-1]['state'] == State.RAMP_OUT and recs[-1]['reason'] == Reason.NEW_STOP


def drive_with_lead(sim, x_lead, v_lead, frames, decel_from=None, decel=0.0, stop_when=None):
  """Step sim with a lead car at world position x_lead moving at v_lead (holding speed; from frame decel_from on it brakes
  at decel to a stop). stop_when(rec) ends early. Returns the records."""
  recs = []
  for k in range(frames):
    sim.lead = (x_lead - sim.x, v_lead - sim.v)
    rec = sim.step()
    recs.append(rec)
    if decel_from is not None and k >= decel_from:
      v_lead = max(v_lead - decel * 0.05, 0.0)
    x_lead += v_lead * 0.05
    if stop_when is not None and stop_when(rec):
      break
  return recs


class TestTakeMoreStops(unittest.TestCase):
  """r87 StopAssistLightsMoreStops (default off): a car ahead that is driving through no longer blocks, the too-late limit is
  MAX_ARM_NEED_MORE and the new-stop distance NEW_STOP_M_MORE, all three or none. Read with the other settings every
  PARAMS_EVERY_FRAMES and latched at arm for the whole episode, like the offset. Off is r86."""

  def test_values(self):
    assert (C.MAX_ARM_NEED, C.NEW_STOP_M, C.NEW_STOP_S, C.LEAD_MARGIN_M, C.LEAD_AWAY_VREL) == (2.2, 5.0, 0.5, 10.0, 2.0)  # r86
    assert (C.MAX_ARM_NEED_MORE, C.NEW_STOP_M_MORE, C.LEAD_THROUGH_DECEL) == (2.3, 20.0, 3.0)
    assert C.MAX_ARM_NEED < C.MAX_ARM_NEED_MORE < C.A_CAP  # an armed stop stays within what the law may brake
    assert C.NEW_STOP_M < C.NEW_STOP_M_MORE <= 30.0        # the next light (40 m beyond in these tests) is still a new stop

  def test_read_with_the_other_settings_and_applied_from_idle(self):
    sa, _ev, params = new_sa()
    sim = Sim(sa, v0=12.0, stop_at=None)  # cruising, nothing to stop for: IDLE throughout
    sim.step()
    assert not sa._more_setting and not sa._lead_through
    assert (sa._arm_need, sa._new_stop_m) == (C.MAX_ARM_NEED, C.NEW_STOP_M)
    params.d["StopAssistLightsMoreStops"] = True
    for _ in range(PARAMS_EVERY_FRAMES - 1):
      sim.step()
      assert not sa._more_setting  # not read until the next settings read
    sim.step()  # frame PARAMS_EVERY_FRAMES: read, and applied in IDLE at once
    assert sa._more_setting and sa._lead_through
    assert (sa._arm_need, sa._new_stop_m) == (C.MAX_ARM_NEED_MORE, C.NEW_STOP_M_MORE)

  def test_an_ordinary_stop_is_the_same_with_the_switch_on(self):
    runs = []
    for more in (False, True):
      sa, _ev, _ = new_sa(more=more)
      sim = Sim(sa, v0=12.0, stop_at=55.0)
      sim.run_until(lambda r: r['state'] == State.HOLD)
      runs.append([(r['state'], r['reason'], r['entries'], round(r['x'], 9)) for r in sim.records])
    assert runs[0] == runs[1]

  def test_a_car_driving_through_no_longer_keeps_it_off(self):
    # you at 16.6 m/s, the light 70 m ahead, a car 50 m ahead holding 14.3 m/s through the light
    for more in (False, True):
      sa, ev, _ = new_sa(offset_ft=0, more=more)
      sim = Sim(sa, v0=16.6, stop_at=70.0)
      recs = drive_with_lead(sim, 50.0, 14.3, 400, stop_when=lambda r: r['state'] == State.HOLD)
      if not more:
        assert all(r['state'] == State.IDLE and r['entries'] == [] for r in recs[:40]), states(recs)
        assert recs[39]['reason'] == Reason.LEAD  # IDLE now records the refusal
      else:
        assert recs[0]['state'] == State.CONFIRM, recs[0]['state']
        assert states(recs) == [State.CONFIRM, State.APPROACH, State.FINAL, State.HOLD], states(recs)
        assert EVENT in ev.events
        assert 70.0 - 1.0 <= sim.x <= 70.0 + 0.3, sim.x

  def test_a_car_driving_through_that_then_stops_ramps_out(self):
    sa, _ev, _ = new_sa(offset_ft=0, more=True)
    sim = Sim(sa, v0=16.6, stop_at=80.0)
    k_app = None
    x_lead, v_lead, recs = 60.0, 14.3, []
    for k in range(400):  # the car ahead brakes at 6 m/s^2 from the first APPROACH frame and stops short of the point + 10 m
      sim.lead = (x_lead - sim.x, v_lead - sim.v)
      rec = sim.step()
      recs.append(rec)
      if k_app is None and rec['state'] == State.APPROACH:
        k_app = k
      if k_app is not None:
        v_lead = max(v_lead - 6.0 * 0.05, 0.0)
      x_lead += v_lead * 0.05
      if rec['state'] == State.IDLE and k_app is not None and k > k_app + 40:
        break
    assert k_app is not None
    ramp = [r for r in recs if r['state'] == State.RAMP_OUT]
    assert ramp and ramp[0]['reason'] == Reason.LEAD, states(recs)
    assert x_lead < 80.0 + C.LEAD_MARGIN_M
    a = [r['entries'][0][0] for r in ramp]
    assert all(b - c <= C.RAMP_OUT_JERK * 0.05 + EPS for c, b in itertools.pairwise(a))  # a ramp, never a step
    assert recs[-1]['state'] == State.IDLE and recs[-1]['reason'] == Reason.LEAD

  def test_a_queue_car_rolling_up_to_the_light_still_blocks(self):
    # the light 55 m ahead, a car 25 m ahead at 10 m/s braking at 2 m/s^2 to stop about 50 m ahead
    sa, _ev, _ = new_sa(more=True)
    sim = Sim(sa, v0=12.0, stop_at=55.0)
    recs = drive_with_lead(sim, 25.0, 10.0, 80, decel_from=0, decel=2.0)
    assert all(r['state'] == State.IDLE and r['entries'] == [] for r in recs), states(recs)
    assert recs[-1]['reason'] == Reason.LEAD

  def test_a_stop_needing_slightly_firmer_braking_arms_only_with_the_switch_on(self):
    need = 0.5 * (C.MAX_ARM_NEED + C.MAX_ARM_NEED_MORE)
    v0, eof = 12.0, 0.055
    stop_at = v0 * v0 / (2 * need) + C.LAT_S * v0 + C.RESERVE_M - v0 * eof
    assert math.isclose(required_decel(v0, stop_at + v0 * eof), need)
    for more in (False, True):
      sa, _ev, _ = new_sa(offset_ft=0, more=more)
      sim = Sim(sa, v0=v0, stop_at=stop_at, model_scale=1.05)
      sim.a = -need  # the car already brakes about as hard as the stop needs
      rec = sim.step()
      if not more:
        assert rec['state'] == State.IDLE and rec['reason'] == Reason.TOO_LATE, rec['state']
      else:
        assert rec['state'] == State.CONFIRM, rec['state']
        sim.run_until(lambda r: r['state'] == State.HOLD, 400)
        assert stop_at - 1.0 <= sim.x <= stop_at + 0.3, sim.x
        assert min(r['out_a'] for r in sim.records) >= -C.A_CAP - EPS

  def _moved_point(self, more, move_m, ramp_within=None):
    """APPROACH toward a light 80 m ahead at 12 m/s (0 ft); 5 frames in, the model's stop point moves move_m further out and stays
    there (far_stop_plan keeps it inside the 10 s plan). Returns (target at the move, records after it, sim)."""
    sa, _ev, _ = new_sa(offset_ft=0, more=more)
    sim = Sim(sa, v0=12.0, stop_at=80.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH)
    for _ in range(5):
      sim.step()
    t0 = sa._tracker.target
    sim.stop_at += move_m
    recs = []
    for _ in range(1000):
      cam_x = sim.x - sim.v * sim.eof_age_s
      d = sim.stop_at - cam_x
      sim.plan_override = far_stop_plan(sim.v, d) if (sim.v > 0.05 and d > 0.05) else None
      rec = sim.step()
      recs.append(rec)
      if rec['state'] in (State.HOLD, State.IDLE):
        break
    return t0, recs, sim

  def test_a_point_moving_out_less_than_the_new_distance_keeps_the_first_point(self):
    move = 0.5 * (C.NEW_STOP_M + C.NEW_STOP_M_MORE)
    t0, recs, sim = self._moved_point(False, move)  # off (r86): a different stop, ramped out
    k = next(i for i, r in enumerate(recs) if r['state'] == State.RAMP_OUT)
    assert recs[k]['reason'] == Reason.NEW_STOP and (k + 1) * 0.05 <= C.NEW_STOP_S + 0.05 + EPS, k
    t0, recs, sim = self._moved_point(True, move)
    assert recs[-1]['state'] == State.HOLD and not any(r['state'] == State.RAMP_OUT for r in recs), states(recs)
    # the target follows outward only at FAR_FWD_RATE while far, then at most NEAR_FWD past the anchor: about where it was
    far_s = sum(r['dt'] for r in recs if r['state'] == State.APPROACH)
    assert t0 - 1.0 <= sim.x <= t0 + C.FAR_FWD_RATE * far_s + C.NEAR_FWD + 0.3, (sim.x, t0, far_s)
    assert sim.x < sim.stop_at - (move - 5.0)  # short of the model's new point

  def test_a_point_moving_out_beyond_the_new_distance_still_ramps_out(self):
    _t0, recs, _sim = self._moved_point(True, C.NEW_STOP_M_MORE + 5.0)
    k = next(i for i, r in enumerate(recs) if r['state'] == State.RAMP_OUT)
    assert recs[k]['reason'] == Reason.NEW_STOP and (k + 1) * 0.05 <= C.NEW_STOP_S + 0.05 + EPS, k

  def test_a_flip_mid_episode_keeps_the_rules_it_armed_with(self):
    for armed_with in (True, False):
      sa, _ev, params = new_sa(offset_ft=0, more=armed_with)
      sim = Sim(sa, v0=12.0, stop_at=80.0)
      sim.run_until(lambda r: r['state'] == State.APPROACH)
      params.d["StopAssistLightsMoreStops"] = not armed_with
      for _ in range(PARAMS_EVERY_FRAMES + 1):  # past the next settings read
        assert sim.step()['state'] == State.APPROACH
      assert sa._more_setting == (not armed_with) and sa._lead_through == armed_with
      assert sa._new_stop_m == (C.NEW_STOP_M_MORE if armed_with else C.NEW_STOP_M)
      sim.stop_at += 0.5 * (C.NEW_STOP_M + C.NEW_STOP_M_MORE)  # kept with the rules it armed with, ramped out with r86's
      recs = []
      for _ in range(1000):
        cam_x = sim.x - sim.v * sim.eof_age_s
        sim.plan_override = far_stop_plan(sim.v, sim.stop_at - cam_x) if sim.v > 0.05 else None
        recs.append(sim.step())
        if recs[-1]['state'] in (State.HOLD, State.IDLE):
          break
      assert any(r['state'] == State.RAMP_OUT and r['reason'] == Reason.NEW_STOP for r in recs) == (not armed_with)
      sim.plan_override = None
      sim.stop_at, sim.green = None, True  # the light turns green and nothing else is ahead: the next IDLE frame takes the new setting
      for _ in range(600):
        if sim.step()['state'] == State.IDLE:
          break
      sim.step()
      assert sa._lead_through == (not armed_with)

  def test_the_switch_changes_nothing_but_the_three_rules(self):
    # with the three r87 values set back to r86's, switch on and switch off agree on every frame of random driving
    with mock.patch.object(C, "MAX_ARM_NEED_MORE", C.MAX_ARM_NEED), mock.patch.object(C, "NEW_STOP_M_MORE", C.NEW_STOP_M), \
         mock.patch.object(SP, "LEAD_THROUGH_DECEL", math.inf):
      rng = random.Random(870)
      for _episode in range(20):
        pair = [new_sa(offset_ft=3, more=m) for m in (False, True)]
        t, v = 10 ** 9, rng.uniform(0.0, 22.0)
        for _ in range(200):
          t += rng.choice([DT_NS, DT_NS, DT_NS, 300_000_000])
          kind = rng.random()
          if kind < 0.6:
            x, vv = plan_stop(max(v, 0.1), rng.uniform(1.0, 120.0))
          elif kind < 0.85:
            x, vv = plan_cruise(v)
          else:
            x, vv = plan_standstill_go(rng.uniform(0.0, 40.0))
          a_model = rng.uniform(-3.0, 1.0)
          stop = v < 0.3 and a_model < 0.1
          lead = (rng.uniform(1.0, 90.0), rng.uniform(-15.0, 5.0)) if rng.random() < 0.4 else None
          sm = make_sm(t, v, x, vv, a_model, stop, standstill=v < 1e-3, gas=rng.random() < 0.01, lead=lead)
          cands = stock_candidates(v, a_model, stop, mpc_accel=rng.uniform(-3.5, 2.0), cruise_accel=rng.uniform(-0.5, 2.0))
          outs = [sa.update(sm, list(cands)) for sa, _ev, _ in pair]
          assert outs[0] == outs[1], (outs, [sa.state for sa, _, _ in pair])
          assert pair[0][0].state == pair[1][0].state and pair[0][0].reason == pair[1][0].reason
          v = max(0.0, v + rng.uniform(-0.15, 0.1))
        assert not pair[1][0]._faulted


class TestGreenDuringApproachMore(TestGreenDuringApproach):
  """The same greens and lost stops with Take More Stops on: a vanished stop still ramps out."""

  def setUp(self):
    self.sa, self.ev, self.params = new_sa(more=True)
    self.sim = Sim(self.sa, v0=12.0, stop_at=55.0)


class TestInterleavedPlansMore(TestInterleavedPlans):
  """The same next-light plans with Take More Stops on: the next light (40 m beyond ours) is still a new stop."""

  def setUp(self):
    self.sa, self.ev, self.params = new_sa(more=True)
    self.sim = Sim(self.sa, v0=12.0, stop_at=55.0)


class TestSettingOff(_Base):
  def test_a_kept_hold_logs_how_it_ended(self):
    self.to_hold()
    self.params.d["StopAssistLights"] = False
    for _ in range(80):  # past the next settings read
      assert self.step()['state'] == State.HOLD
    self.sim.green = True
    rec = self.until_state(State.OFF, 40)
    assert rec['reason'] == Reason.GREEN and rec['entries'] == [], rec['reason']
    for _ in range(100):  # and keeps it while off
      rec = self.step()
      assert rec['state'] == State.OFF and rec['reason'] == Reason.GREEN

  def test_gas_on_a_kept_hold_logs_gas(self):
    self.to_hold()
    self.params.d["StopAssistLights"] = False
    for _ in range(80):
      self.step()
    self.sim.gas = True
    rec = self.step()
    assert rec['state'] == State.OFF and rec['reason'] == Reason.GAS and rec['entries'] == []

  def test_off_reads_nothing_and_turns_on_afresh(self):
    class Raising:
      def __getitem__(self, key):
        raise AssertionError("sm read while off")

      def __getattr__(self, name):
        raise AssertionError("sm read while off")
    sa, ev, params = new_sa(lights=False)
    for _ in range(130):  # past two settings reads
      assert sa.update(Raising(), stock_candidates(12.0, -1.0, False)) == []
    assert sa.state == State.OFF and sa.reason == Reason.SETTING_OFF and not sa._faulted and ev.events == []
    msg = custom.LongitudinalPlanSP.new_message()
    sa.fill(msg.stopAssist)
    assert msg.stopAssist.state == 'off' and msg.stopAssist.planStopM == -1.0 and not msg.stopAssist.active
    params.d["StopAssistLights"] = True
    sim = Sim(sa, v0=12.0, stop_at=150.0)  # its clock starts over: the first frame after the turn-on is no gap
    rec = sim.run_until(lambda r: r['state'] not in (State.OFF, State.IDLE), 1500)
    assert rec['state'] == State.CONFIRM and not sa._faulted


class TestInvariantsRandom(unittest.TestCase):
  def test_random_frames_never_raise_and_entries_are_valid(self):
    rng = random.Random(1126)
    for _episode in range(30):
      sa, _ev, params = new_sa(lights=rng.random() < 0.8, offset_ft=rng.choice([0, 3, 10, 20]))
      t = 10 ** 9
      v = rng.uniform(0.0, 22.0)
      for _ in range(200):
        t += rng.choice([DT_NS, DT_NS, DT_NS, DT_NS + 7_000_000, 40_000_000, 300_000_000])
        kind = rng.random()
        if kind < 0.5:
          x, vv = plan_stop(max(v, 0.1), rng.uniform(1.0, 120.0))
        elif kind < 0.8:
          x, vv = plan_cruise(v)
        else:
          x, vv = plan_standstill_go(rng.uniform(0.0, 40.0))
        a_model = rng.uniform(-3.0, 1.5)
        stop = v < 0.3 and a_model < 0.1
        lead = (rng.uniform(1.0, 80.0), rng.uniform(-5.0, 5.0)) if rng.random() < 0.2 else None
        sm = make_sm(t, v, x, vv, a_model, stop, big=rng.random() < 0.02, standstill=v < 1e-3,
                     gas=rng.random() < 0.03, brake=rng.random() < 0.03, long_active=rng.random() < 0.97,
                     enabled=rng.random() < 0.99, force_decel=rng.random() < 0.02, lead=lead)
        cands = stock_candidates(v, a_model, stop, mpc_accel=rng.uniform(-3.5, 2.0), cruise_accel=rng.uniform(-0.5, 2.0),
                                 with_e2e=rng.random() < 0.97)
        out = sa.update(sm, cands)
        assert isinstance(out, list) and len(out) <= 1
        for a, src, s in out:
          assert type(a) is float and type(src) is int and type(s) is bool
          assert src == SOURCE_E2E and -C.A_CAP - EPS <= a <= C.A_MAX + EPS
        if rng.random() < 0.01:
          params.d["StopAssistLights"] = not params.d["StopAssistLights"]
        v = max(0.0, v + rng.uniform(-0.15, 0.1))
      assert not sa._faulted, "random but well-formed inputs must not fault"

  def test_random_frames_with_take_more_stops_flipping(self):
    rng = random.Random(871)
    for _episode in range(30):
      sa, _ev, params = new_sa(offset_ft=rng.choice([0, 3, 10, 20]), more=rng.random() < 0.7)
      t, v = 10 ** 9, rng.uniform(0.0, 22.0)
      for _ in range(200):
        t += rng.choice([DT_NS, DT_NS, DT_NS, DT_NS + 7_000_000, 300_000_000])
        x, vv = plan_stop(max(v, 0.1), rng.uniform(1.0, 120.0)) if rng.random() < 0.6 else plan_cruise(v)
        a_model = rng.uniform(-3.0, 1.5)
        stop = v < 0.3 and a_model < 0.1
        lead = (rng.uniform(1.0, 90.0), rng.uniform(-15.0, 5.0)) if rng.random() < 0.4 else None
        sm = make_sm(t, v, x, vv, a_model, stop, standstill=v < 1e-3, gas=rng.random() < 0.02, brake=rng.random() < 0.02,
                     lead=lead)
        out = sa.update(sm, stock_candidates(v, a_model, stop, mpc_accel=rng.uniform(-3.5, 2.0)))
        assert isinstance(out, list) and len(out) <= 1
        for a, src, s in out:
          assert type(a) is float and type(src) is int and type(s) is bool
          assert src == SOURCE_E2E and -C.A_CAP - EPS <= a <= C.A_MAX + EPS
        if rng.random() < 0.02:
          params.d["StopAssistLightsMoreStops"] = not params.d["StopAssistLightsMoreStops"]
        v = max(0.0, v + rng.uniform(-0.15, 0.1))
      assert not sa._faulted, "random but well-formed inputs must not fault"


if __name__ == "__main__":
  unittest.main()
