"""
HL-FEAT(stop-sign): go after the accelerator at a stop sign (StopSign.go): one press at a standstill at a sign lets the
car pull away although the model keeps its stop flag up; the brake, a disengage and a timeout end it; a car ahead
still limits it; nothing happens without a sign, while moving or with the setting off. Fake params only; no pytest
fixtures (the on-device unittest shim imports this module too).
"""
import itertools
import math
import os
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import custom, log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import SOURCE_E2E
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import SOURCE_CRUISE, Reason, State, StopSign
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import CRUISE, FakeEvents, plan_parked, quiet_faults
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_planner_integration import FakePM, make_frame, new_planner
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_stop_sign import Cam, Params, SignSim, filled

SOLVER_ACCEL = 1.0   # what the fake solver of test_planner_integration asks with no car ahead (its FakeMpc.MPC_ACCEL)

HERE = os.path.dirname(os.path.abspath(__file__))
OPENPILOT = os.path.abspath(os.path.join(HERE, *[os.pardir] * 6))


class GoCam(Cam):
  """The planner's two calls: update(), then go() on the full list. The Sim reads `cands` after this returns, so the
  stock part of go()'s result is written back into it. use_go False = the planner before this change. The planner is
  in reset while the foot is down (longcontrol is off under the driver's foot); use_reset False = go() as it was
  called up to r108."""

  def __init__(self, ss):
    super().__init__(ss)
    self.use_go = True
    self.use_reset = True
    self.changed: list[tuple] = []   # (stock list before, list after) of every frame go() changed

  def update(self, sm, cands):
    entries = super().update(sm, cands)
    if self.use_go:
      full = cands + list(entries)
      out = self.ss.go(full, bool(sm['carState'].gasPressed)) if self.use_reset else self.ss.go(full)
      if out is not full:
        self.changed.append((list(full), list(out)))
      cands[:] = out[:len(cands)]
    return entries


class StuckSim(SignSim):
  """As logged: standing at the sign the model keeps asking to stop; once the car rolls it asks to go."""

  def model(self):
    x, v, a_model, stop = super().model()
    if self.v < C.STOP_V:
      a_model, stop = -0.05, True
    if self.a_model_override is not None:
      a_model = self.a_model_override
    return x, v, a_model, stop


def held(on=True, **kw):
  """A car held at a sign by the feature."""
  p = Params(on, False)
  ss = StopSign(NS(openpilotLongitudinalControl=True), FakeEvents(), p)
  cam = GoCam(ss)
  sim = StuckSim(cam, v0=8.0, stop_at=45.0, **kw)
  if on:
    sim.run_until(lambda r: r['state'] == State.HOLD)
    sim.run(20)
  return sim, cam, ss


def tap(sim, frames=4):
  sim.gas = True
  sim.run(frames)
  sim.gas = False


class TestGo(unittest.TestCase):
  def test_before_this_change_one_tap_did_not_get_the_car_going(self):
    sim, cam, _ = held()
    cam.use_go = False
    x0 = sim.x
    tap(sim)
    recs = sim.run(100)
    self.assertTrue(all(r['out_stop'] for r in recs[5:]))   # the model's stop flag has the car again
    self.assertLess(sim.x - x0, 0.3)
    self.assertLess(sim.v, 0.01)

  def test_one_tap_and_the_car_pulls_away(self):
    sim, cam, ss = held()
    x0 = sim.x
    tap(sim)
    self.assertEqual((ss.state, ss.reason), (State.RELEASED, Reason.GAS))
    r = sim.step()
    self.assertFalse(r['out_stop'])
    self.assertTrue(filled(ss).go)
    recs = sim.run(200)
    self.assertFalse(any(r['out_stop'] for r in recs))
    self.assertFalse(any(r['entries'] for r in recs))        # this sign is not taken again
    self.assertGreater(sim.x - x0, 10.0)
    self.assertFalse(ss._go_on)
    self.assertFalse(filled(ss).go)
    # every changed frame: only the model's entry, never lowered, stop flag off, at most SIGN_GO_ACCEL added
    self.assertTrue(cam.changed)
    for before, after in cam.changed:
      self.assertEqual(before[:2] + before[3:], after[:2] + after[3:])
      a0, a1 = float(before[2][0]), after[2][0]
      self.assertEqual((type(a1), after[2][1], after[2][2]), (float, SOURCE_E2E, False))
      self.assertGreaterEqual(a1, a0)
      self.assertLessEqual(a1, max(a0, C.SIGN_GO_ACCEL) + 1e-9)
    # while the foot was down only the stop flag was cleared; the first frame after it lifted asks the whole go accel
    # (eased in from the go threshold, the car's PCM put the brake back on for 0.4 s: 2026-12-23)
    self.assertEqual([a[2][0] for _, a in cam.changed[:5]], [float(b[2][0]) for b, _ in cam.changed[:4]] + [C.SIGN_GO_ACCEL])
    self.assertLess(max(float(b[2][0]) for b, _ in cam.changed[:5]), 0.0)   # the model itself asked for none of it
    # it ended by travel: the last changed frame is within a few metres
    self.assertLess(len(cam.changed), int(C.SIGN_GO_MAX_S / 0.05))

  def test_brake_ends_it(self):
    sim, cam, ss = held()
    tap(sim)
    sim.run(10)
    self.assertTrue(ss._go_on)
    n = len(cam.changed)
    sim.brake = True
    sim.step()
    sim.brake = False
    sim.run(40)
    self.assertFalse(ss._go_on)
    self.assertEqual(len(cam.changed), n)

  def test_disengage_ends_it(self):
    sim, cam, ss = held()
    tap(sim)
    sim.run(5)
    n = len(cam.changed)
    sim.enabled = False
    sim.run(5)
    sim.enabled = True
    sim.run(40)
    self.assertFalse(ss._go_on)
    self.assertEqual(len(cam.changed), n)

  def test_a_car_ahead_still_holds_and_the_go_is_given_up(self):
    sim, cam, ss = held()
    sim.mpc_accel = -1.0          # the lead planner wants a stop: its own entry and stop flag are untouched
    x0 = sim.x
    tap(sim, frames=2)
    recs = sim.run(int(C.SIGN_GO_MAX_S / 0.05) + 5)
    self.assertTrue(all(r['out_stop'] for r in recs[5:]))
    self.assertTrue(all(r['out_a'] <= -1.0 for r in recs))
    self.assertLess(sim.x - x0, 0.3)
    self.assertFalse(ss._go_on)
    n = len(cam.changed)
    sim.run(40)
    self.assertEqual(len(cam.changed), n)

  def test_after_a_brake_tap_the_camera_sign_is_enough(self):
    sim, _, ss = held()
    sim.brake = True
    sim.step()
    sim.brake = False
    sim.run(20)
    self.assertEqual(ss.state, State.IDLE)
    x0 = sim.x
    tap(sim)
    self.assertEqual(ss.state, State.IDLE)        # a go on the camera alone leaves the state machine alone ...
    recs = sim.run(200)
    self.assertGreater(sim.x - x0, 10.0)
    self.assertFalse(any(r['entries'] for r in recs))   # ... and the sign at the line is not taken again

  def test_a_tap_far_short_of_the_sign_does_not_lose_the_sign(self):
    p = Params(True, False)
    ss = StopSign(NS(openpilotLongitudinalControl=True), FakeEvents(), p)
    cam = GoCam(ss)
    sim = StuckSim(cam, v0=0.0, stop_at=60.0)   # standing 60 m short, the camera already reports the sign
    sim.run(10)
    tap(sim, frames=100)                         # the driver drives up to speed
    self.assertFalse(ss._go_on)
    self.assertGreater(sim.v, C.ARM_V_MIN)
    self.assertLess(sim.x, 30.0)
    r = sim.run_until(lambda r: r['state'] == State.HOLD, max_frames=1200)
    self.assertLess(r['v'], 0.05)
    self.assertLess(sim.x, 60.0)
    self.assertGreater(sim.x, 55.0)

  def test_a_foot_held_down_at_a_crawl_keeps_no_go_alive(self):
    sim, cam, ss = held()
    sim.gas = True
    for _ in range(int(C.SIGN_GO_END_M / 0.05) + 40):
      sim.v = min(sim.v, 1.0)                    # crawling below SIGN_GO_V with the foot down
      sim.step()
    self.assertFalse(ss._go_on)
    n = len(cam.changed)
    sim.gas = False
    sim.a_model_override = -0.2
    sim.run(40)
    self.assertEqual(len(cam.changed), n)

  def test_no_sign_no_go(self):
    sim, cam, ss = held()
    sim.brake = True
    sim.step()
    sim.brake = False
    cam.cam = False
    sim.run(20)
    tap(sim)
    sim.run(60)
    self.assertFalse(cam.changed)
    self.assertFalse(ss._go_on)

  def test_never_starts_while_moving(self):
    p = Params(True, False)
    ss = StopSign(NS(openpilotLongitudinalControl=True), FakeEvents(), p)
    cam = GoCam(ss)
    sim = StuckSim(cam, v0=4.0, stop_at=None)
    sim.run(10)
    tap(sim, frames=10)
    sim.run(40)
    self.assertFalse(cam.changed)
    self.assertFalse(ss._go_on)

  def test_setting_off_changes_nothing(self):
    sim, cam, ss = held(on=False, model_scale=3.0)
    sim.stop_at = None
    sim.v = 0.0
    sim.run(5)
    tap(sim)
    sim.run(40)
    self.assertFalse(cam.changed)
    self.assertFalse(filled(ss).go)

  def test_pressing_longer_is_the_driver_driving(self):
    sim, cam, ss = held()
    tap(sim, frames=120)          # the foot stays down until well past the end condition
    self.assertTrue(cam.changed)
    for before, after in cam.changed:   # the stop flag only: the model's accel is never raised under the driver's foot
      self.assertEqual((after[2][0], after[2][2]), (float(before[2][0]), False))
    self.assertFalse(ss._go_on)

  def test_go_never_raises(self):
    sim, cam, ss = held()
    cands = [(0.5, 1, False), (0.4, 0, False), (-0.05, SOURCE_E2E, True)]
    self.assertIs(ss.go(cands), cands)      # no frame was read since the last go()
    self.assertIsNone(ss.go(None))
    tap(sim)
    ss._f = object()                        # a frame it cannot read: the feature turns itself off
    with quiet_faults() as log:
      self.assertIs(ss.go(cands), cands)
    self.assertEqual(log.exceptions, 1)
    self.assertFalse(ss._go_on)
    self.assertEqual(ss.state, State.FAULTED)
    sim.run(3)
    n = len(cam.changed)
    tap(sim)
    sim.run(20)
    self.assertEqual(len(cam.changed), n)   # faulted: no go


class TestGoOnlyAtTheSign(unittest.TestCase):
  def _stuck_stop_later(self, sim, cam):
    """After a completed go: crawl on with the camera silent, then stand again (a model stop flag holds the car)."""
    cam.cam = False
    sim.stop_at = None
    sim.gas = True
    sim.run(40)
    sim.gas = False
    sim.brake = False
    sim.a_model_override = -0.4      # the model eases the car to a stop somewhere else
    sim.run_until(lambda r: r['v'] < 1e-3, max_frames=4000)
    sim.a_model_override = None
    sim.run(20)

  def test_a_leftover_release_away_from_the_sign_is_no_go(self):
    sim, cam, ss = held()
    x0 = sim.x
    tap(sim)
    sim.run(200)
    self.assertFalse(ss._go_on)
    n = len(cam.changed)
    self._stuck_stop_later(sim, cam)
    self.assertGreater(sim.x - x0, 5.0)
    self.assertIsNone(ss._go_held_s)
    x1 = sim.x
    tap(sim, frames=2)
    recs = sim.run(100)
    self.assertEqual(len(cam.changed), n)          # no sign here: the tap is no go
    self.assertFalse(ss._go_on)
    self.assertTrue(all(r['out_stop'] for r in recs[5:]))
    self.assertLess(sim.x - x1, 0.3)

  def test_gas_on_a_hold_while_disengaged_leaves_nothing_behind(self):
    sim, cam, ss = held()
    sim.enabled = False
    tap(sim)
    self.assertIsNone(ss._go_held_s)
    sim.enabled = True
    cam.cam = False
    sim.run(5)
    tap(sim)
    sim.run(40)
    self.assertFalse(cam.changed)

  def test_brake_after_the_tap_cancels_the_held_spot(self):
    sim, cam, _ = held()
    tap(sim)
    sim.brake = True
    sim.run(3)
    sim.brake = False
    cam.cam = False
    n = len(cam.changed)
    sim.run(5)
    tap(sim)
    sim.run(40)
    self.assertEqual(len(cam.changed), n)

  def test_camera_alone_with_a_car_standing_close_ahead_is_no_go_and_no_release(self):
    sim, cam, ss = held()
    sim.brake = True
    sim.step()
    sim.brake = False
    sim.lead = (4.0, 0.0)            # a car standing 4 m ahead at the sign: the queue's / the follow planner's
    sim.mpc_accel = -1.0
    sim.run(20)
    self.assertEqual(ss.state, State.IDLE)
    tap(sim, frames=2)
    sim.run(40)
    self.assertFalse(cam.changed)
    self.assertFalse(ss._go_on)
    self.assertEqual(ss.state, State.IDLE)

  def test_the_model_braking_hard_ends_it(self):
    sim, cam, ss = held()
    tap(sim)
    sim.run(6)
    self.assertTrue(ss._go_on)
    n = len(cam.changed)
    sim.a_model_override = -(C.SIGN_GO_MODEL_BRAKE + 0.1)
    recs = sim.run(20)
    self.assertFalse(ss._go_on)
    self.assertEqual(len(cam.changed), n)
    self.assertTrue(all(r['out_a'] <= -C.SIGN_GO_MODEL_BRAKE for r in recs))

  def test_given_up_after_the_timeout_and_the_stop_flag_is_back(self):
    sim, cam, ss = held()
    sim.cruise_accel = 0.12          # the car only creeps (nothing asks for a stop): it does not get there in time
    sim.mpc_accel = 0.12
    x0 = sim.x
    tap(sim, frames=1)
    self.assertTrue(ss._go_on)
    sim.run(int(C.SIGN_GO_MAX_S / 0.05) - 2)
    self.assertTrue(ss._go_on)
    self.assertLess(sim.x - x0, C.SIGN_GO_TRAVEL_M)
    sim.run(4)
    self.assertFalse(ss._go_on)
    n = len(cam.changed)
    sim.run(20)
    self.assertEqual(len(cam.changed), n)


class TestGoEnd(unittest.TestCase):
  def test_the_floor_eases_out_when_the_model_wants_less(self):
    sim, cam, ss = held()
    tap(sim)
    sim.run_until(lambda r: r['v'] > 0.5)
    sim.a_model_override = 0.0       # once rolling the model only wants to coast: the floor is what moves the car
    sim.run_until(lambda r: not ss._go_on, max_frames=400)
    self.assertIsNotNone(ss._go_fade)
    n = len(cam.changed)
    recs = sim.run(40)
    self.assertIsNone(ss._go_fade)
    fade = [after[2] for before, after in cam.changed[n - 1:]]
    self.assertGreaterEqual(len(fade), 6)                       # 1.2 -> 0 at 1.5 m/s^3 = 0.8 s = 16 frames
    self.assertAlmostEqual(fade[0][0], C.SIGN_GO_ACCEL, delta=1e-6)
    for a, b in itertools.pairwise(fade):
      self.assertAlmostEqual(a[0] - b[0], C.SIGN_GO_FADE_JERK * 0.05, delta=1e-6)   # no step
    self.assertLess(fade[-1][0], C.SIGN_GO_FADE_JERK * 0.05 + 1e-6)
    self.assertTrue(all(r['out_a'] >= -1e-9 for r in recs))

  def test_no_fade_when_the_model_already_asks_for_more(self):
    sim, _, ss = held()
    tap(sim)
    sim.run_until(lambda r: r['v'] > 0.5)
    sim.a_model_override = C.SIGN_GO_ACCEL + 0.4
    sim.run_until(lambda r: not ss._go_on, max_frames=400)
    self.assertIsNone(ss._go_fade)

  def test_brake_ends_the_fade_at_once(self):
    sim, cam, ss = held()
    tap(sim)
    sim.run_until(lambda r: r['v'] > 0.5)
    sim.a_model_override = 0.0
    sim.run_until(lambda r: not ss._go_on, max_frames=400)
    n = len(cam.changed)
    sim.brake = True
    sim.run(5)
    self.assertIsNone(ss._go_fade)
    self.assertEqual(len(cam.changed), n)

  def test_the_camera_still_reporting_the_sign_just_left_starts_no_new_go_behind_a_car(self):
    sim, cam, ss = held()
    sim.brake = True
    sim.step()
    sim.brake = False
    sim.run(5)
    x0 = sim.x
    tap(sim)                         # a go on the camera alone
    sim.run_until(lambda r: not ss._go_on and ss._go_fade is None, max_frames=400)
    self.assertIsNotNone(ss._go_done_s)
    sim.stop_at = None
    sim.a_model_override = -0.25     # stopping again a few metres on, e.g. a light right after; the camera still says sign
    sim.run_until(lambda r: r['v'] < 1e-3, max_frames=2000)
    sim.a_model_override = None
    sim.lead = (20.0, 0.0)           # a car ahead, beyond the queue distance
    sim.run(10)
    self.assertLess(sim.x - x0, C.SIGN_GO_CAM_PAST_M)
    self.assertTrue(cam.cam)
    n = len(cam.changed)
    x1 = sim.x
    tap(sim, frames=2)
    recs = sim.run(60)
    self.assertEqual(len(cam.changed), n)
    self.assertFalse(ss._go_on)
    self.assertTrue(all(r['out_stop'] for r in recs[5:]))
    self.assertLess(sim.x - x1, 0.3)

  def test_with_nobody_ahead_a_second_tap_after_creeping_up_is_a_go(self):
    sim, _, ss = held()
    x0 = sim.x
    tap(sim)                         # the first go, from the hold
    sim.run_until(lambda r: not ss._go_on and ss._go_fade is None, max_frames=400)
    self.assertIsNotNone(ss._go_done_s)
    sim.stop_at = None
    sim.a_model_override = -0.25     # the driver's view was blocked: the car stops again a few metres on
    sim.run_until(lambda r: r['v'] < 1e-3, max_frames=2000)
    sim.a_model_override = None
    sim.run(10)
    self.assertGreater(sim.x - x0, C.SIGN_GO_HELD_M)
    self.assertLess(sim.x - x0, C.SIGN_GO_CAM_PAST_M)
    x1 = sim.x
    tap(sim)
    sim.run(200)
    self.assertGreater(sim.x - x1, 10.0)

  def test_far_enough_past_the_camera_counts_again(self):
    sim, cam, ss = held()
    sim.brake = True
    sim.step()
    sim.brake = False
    sim.run(5)
    tap(sim)
    sim.run_until(lambda r: not ss._go_on and ss._go_fade is None, max_frames=400)
    sim.stop_at = None
    cam.cam = False
    sim.gas = True
    sim.run_until(lambda r: ss._go_done_s is None, max_frames=2000)
    sim.gas = False
    sim.a_model_override = -0.25
    sim.run_until(lambda r: r['v'] < 1e-3, max_frames=2000)
    sim.a_model_override = None
    cam.cam = True                   # another sign
    sim.run(10)
    n = len(cam.changed)
    tap(sim)
    sim.run(20)
    self.assertGreater(len(cam.changed), n)

  def test_a_go_that_timed_out_can_be_tapped_again(self):
    sim, _, ss = held()
    sim.brake = True
    sim.step()
    sim.brake = False
    sim.cruise_accel = 0.12
    sim.mpc_accel = 0.12
    tap(sim, frames=1)
    sim.run(int(C.SIGN_GO_MAX_S / 0.05) + 5)
    self.assertFalse(ss._go_on)
    self.assertIsNone(ss._go_done_s)
    sim.cruise_accel = -1.0          # the creep is stopped again (a car ahead), then the way is clear
    sim.run_until(lambda r: r['v'] < 1e-3, max_frames=400)
    sim.cruise_accel = 0.4
    sim.mpc_accel = 0.6
    sim.run(3)
    x1 = sim.x
    tap(sim)
    sim.run(200)
    self.assertGreater(sim.x - x1, 10.0)


def frame(**kw):
  """One frame for _go_step: rolling at 2 m/s, 4 m on, foot off, the model coasting."""
  d = {'t': 10 ** 10, 'dt': 0.05, 'gap': False, 'v': 2.0, 's': 4.0, 'standstill': False, 'gas': False, 'brake': False,
       'enabled': True, 'a_model': 0.0, 'lead_present': False, 'lead_drel': 0.0}
  d.update(kw)
  return NS(**d)


def fresh(cam=True):
  ss = StopSign(NS(openpilotLongitudinalControl=True), FakeEvents(), Params(True, False))
  ss._setting_on = True
  ss._state = State.IDLE
  ss._cam = cam
  return ss


class TestGoStepRules(unittest.TestCase):
  def _latched(self, a=0.6):
    ss = fresh()
    ss._go_on, ss._go_s0, ss._go_t_rel, ss._go_a = True, 0.0, 10 ** 10 - 10 ** 9, a
    return ss

  def test_the_ease_out_leaves_the_stop_flag_and_ends_on_gas_gap_and_model_brake(self):
    for kw, ends in (({}, False), ({'gas': True}, True), ({'gap': True}, True), ({'dt': None}, True),
                     ({'a_model': -C.SIGN_GO_MODEL_BRAKE - 0.01}, True)):
      ss = fresh()
      ss._go_fade = 0.5
      step = ss._go_step(frame(**kw), 0.0)
      if ends:
        self.assertIsNone(step, kw)
        self.assertIsNone(ss._go_fade, kw)
      else:
        self.assertEqual(step, (0.5 - C.SIGN_GO_FADE_JERK * 0.05, False))   # False: the flag is the model's
    # through go(): a model entry with its stop flag up keeps it during the ease-out
    ss = fresh()
    ss._go_fade = 0.5
    ss._f = frame()
    out = ss.go([(0.5, 1, False), (0.4, 0, False), (0.0, SOURCE_E2E, True)])
    self.assertEqual(out[2], (0.5 - C.SIGN_GO_FADE_JERK * 0.05, SOURCE_E2E, True))

  def test_the_ease_out_stops_at_zero_and_at_the_entry_not_the_raw_model(self):
    ss = fresh()
    ss._go_fade = 0.05
    self.assertIsNone(ss._go_step(frame(a_model=-0.2), -0.2))    # the next value would be below 0: over
    ss = fresh()
    ss._go_fade = 0.5
    self.assertIsNone(ss._go_step(frame(a_model=0.0), 0.45))     # the entry (model + offsets) already has it
    ss = fresh()
    ss._go_fade = 0.5
    self.assertIsNotNone(ss._go_step(frame(a_model=0.45), 0.1))  # the raw model does, the entry does not: goes on

  def test_end_by_travel_eases_out_only_with_the_foot_off_and_the_floor_above(self):
    ss = self._latched()
    self.assertEqual(ss._go_step(frame(), 0.0), (0.6, False))    # the same floor as the frame before: no step
    self.assertEqual((ss._go_on, ss._go_done_s), (False, 4.0))
    ss = self._latched()
    self.assertIsNone(ss._go_step(frame(gas=True), 0.0))         # the foot is down on the end frame
    self.assertIsNone(ss._go_fade)
    ss = self._latched(a=-math.inf)
    self.assertIsNone(ss._go_step(frame(), 0.0))                 # it was down until this frame
    self.assertIsNone(ss._go_fade)
    ss = self._latched()
    self.assertIsNone(ss._go_step(frame(), 0.8))                 # the entry already asks for more
    self.assertIsNone(ss._go_fade)

  def test_an_end_by_model_braking_or_timeout_is_not_a_sign_left(self):
    ss = self._latched()
    self.assertIsNone(ss._go_step(frame(a_model=-0.4, s=1.0, v=0.5), -0.4))
    self.assertEqual((ss._go_on, ss._go_done_s, ss._go_fade), (False, None, None))
    ss = self._latched()
    ss._go_t_rel = 10 ** 10 - int(C.SIGN_GO_MAX_S * 1e9)
    self.assertIsNone(ss._go_step(frame(s=1.0, v=0.5), 0.0))
    self.assertEqual((ss._go_on, ss._go_done_s, ss._go_fade), (False, None, None))

  def test_the_sign_just_left_blocks_the_camera_start_only_and_only_behind_a_car(self):
    stand = {'v': 0.0, 'standstill': True, 'gas': True, 's': 12.0}
    near = {'lead_present': True, 'lead_drel': C.SIGN_GO_PAST_LEAD_M - 1.0}
    for lead in (near, {'lead_present': True, 'lead_drel': math.nan}):
      ss = fresh()
      ss._go_done_s = 4.0
      self.assertIsNone(ss._go_step(frame(**stand, **lead), 0.0), lead)   # the camera alone, a car ahead: no
      self.assertFalse(ss._go_on)
    for lead in ({}, {'lead_present': True, 'lead_drel': C.SIGN_GO_PAST_LEAD_M + 1.0}):
      ss = fresh()
      ss._go_done_s = 4.0
      self.assertEqual(ss._go_step(frame(**stand, **lead), 0.0), (-math.inf, True), lead)   # nobody ahead: yes
    ss = fresh()
    ss._go_done_s = 4.0
    ss._go_held_s = 11.5                                         # the feature held the car here: yes, car ahead or not
    self.assertEqual(ss._go_step(frame(**stand, **near), 0.0), (-math.inf, True))
    self.assertIsNone(ss._go_arm_block_s)
    ss = fresh(cam=False)                                        # the report dropped once: the next report is another sign
    ss._go_done_s = 4.0
    ss._go_step(frame(), 0.0)
    self.assertIsNone(ss._go_done_s)
    ss._cam = True
    self.assertEqual(ss._go_step(frame(**stand, **near), 0.0), (-math.inf, True))
    self.assertEqual(ss._go_arm_block_s, 12.0 + C.SIGN_GO_ARM_BLOCK_M)

  def test_a_model_accel_that_is_not_a_number_stays_so(self):
    for gas in (True, False):
      ss = self._latched()
      ss._f = frame(s=1.0, v=0.0, gas=gas, a_model=math.nan)
      out = ss.go([(0.5, 1, False), (0.4, 0, False), (math.nan, SOURCE_E2E, True)])
      self.assertTrue(math.isnan(out[2][0]), gas)
      self.assertEqual(min(out, key=lambda c: c[0])[0], 0.4)     # as stock: never selected


# as logged 2026-12-23 at the sign, foot down, car standing: the solver, the cruise entry in reset, the model
STANDING = [(1.83, 1, False), (0.08, CRUISE, True), (0.07, SOURCE_E2E, True)]


def foot_down(**kw):
  """A go on its first frame: held at the sign by the feature, the accelerator pressed, the car still standing."""
  ss = fresh()
  ss._go_held_s = 4.0
  ss._f = frame(v=0.0, standstill=True, gas=True, s=4.0, **{'force_decel': False, **kw})
  return ss


class TestGoHandBack(unittest.TestCase):
  """2026-12-23 (and both taps of 12-22): the tap released the brake, the foot lifted onto a stop flag (the cruise
  entry's, in reset) and then onto a request that climbed from the go threshold, and the car's PCM put the brake back
  on for 0.4 s. The foot lifts onto no stop flag and onto the whole go accel."""

  def test_in_reset_the_cruise_entry_loses_its_stop_flag_and_keeps_its_accel(self):
    ss = foot_down()
    cands = list(STANDING)
    out = ss.go(cands, True)
    self.assertEqual(out, [STANDING[0], (0.08, CRUISE, False), (0.07, SOURCE_E2E, False)])
    self.assertIs(out[0], cands[0])
    self.assertFalse(any(c[2] for c in out))                     # the planner's OR over every entry: no stop
    self.assertEqual(cands, STANDING)                            # the planner's own list is not written to
    self.assertEqual(min(out, key=lambda c: c[0])[0], 0.07)      # no accel was raised under the driver's foot
    self.assertTrue(filled(ss).go)

  def test_outside_reset_the_cruise_entry_is_the_planners_request_and_stays(self):
    for args in ((False,), ()):                                  # () = the call as it was up to r108
      ss = foot_down()
      out = ss.go(list(STANDING), *args)
      self.assertEqual(out, [STANDING[0], STANDING[1], (0.07, SOURCE_E2E, False)])
      self.assertTrue(any(c[2] for c in out))
      self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_never_under_force_decel(self):
    ss = foot_down(force_decel=True)
    out = ss.go(list(STANDING), True)
    self.assertEqual(out[1], STANDING[1])                        # the planner's forced stop keeps its flag
    self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_a_car_ahead_keeps_its_stop_flag(self):
    ss = foot_down()
    lead = (-0.4, 1, True)
    out = ss.go([lead, STANDING[1], STANDING[2]], True)
    self.assertIs(out[0], lead)
    self.assertTrue(any(c[2] for c in out))
    self.assertEqual(min(out, key=lambda c: c[0]), lead)

  def test_every_entry_after_the_stock_three_keeps_its_stop_flag(self):
    # Stop Assist's and this feature's own entries (index 3 on): never touched, in reset or not
    ss = foot_down()
    light, sign = (-0.6, 5, True), (-0.3, 6, True)
    cands = [*STANDING, light, sign]
    out = ss.go(cands, True)
    self.assertEqual(out[:3], [STANDING[0], (0.08, CRUISE, False), (0.07, SOURCE_E2E, False)])
    self.assertIs(out[3], light)
    self.assertIs(out[4], sign)
    self.assertEqual(len(out), 5)
    self.assertTrue(any(c[2] for c in out))                      # a light's stop still stops

  def test_the_ease_out_leaves_the_cruise_entry_alone_in_reset(self):
    # the go is over and only eases out (the model's flag is the model's again): no flag cleared, no cruise start
    ss = fresh()
    ss._go_fade = 0.5
    ss._f = frame(force_decel=False)
    cruise = (0.08, CRUISE, True)
    out = ss.go([STANDING[0], cruise, (0.0, SOURCE_E2E, True)], True)
    self.assertEqual(out[2], (0.5 - C.SIGN_GO_FADE_JERK * 0.05, SOURCE_E2E, True))
    self.assertIs(out[1], cruise)
    self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_an_entry_at_index_one_that_is_not_the_cruise_entry_is_left_alone(self):
    ss = foot_down()
    other = (0.08, 5, True)
    out = ss.go([STANDING[0], other, STANDING[2]], True)
    self.assertIs(out[1], other)
    self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_no_go_changes_nothing(self):
    ss = fresh(cam=False)                                        # no sign: the accelerator at a standstill is no go
    ss._f = frame(v=0.0, standstill=True, gas=True, force_decel=False)
    cands = list(STANDING)
    self.assertIs(ss.go(cands, True), cands)
    self.assertEqual(ss.go_cruise(0.08), 0.08)
    ss = foot_down()
    ss._setting_on = False                                       # the switch off
    self.assertIs(ss.go(cands, True), cands)
    self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_the_cruise_law_starts_the_next_frame_from_the_go_accel(self):
    ss = foot_down()
    ss.go(list(STANDING), True)
    self.assertEqual(ss.go_cruise(0.08), C.SIGN_GO_ACCEL)
    self.assertEqual(type(ss.go_cruise(0.08)), float)
    self.assertEqual(ss.go_cruise(-0.3), C.SIGN_GO_ACCEL)
    self.assertEqual(ss.go_cruise(C.SIGN_GO_ACCEL + 0.3), C.SIGN_GO_ACCEL + 0.3)   # never lowered
    self.assertTrue(math.isnan(ss.go_cruise(math.nan)))          # not a number stays so
    # it lasts one frame: a frame that is not a reset frame of a go gives nothing
    ss._f = frame(v=0.0, standstill=True, gas=False, s=4.0, t=10 ** 10 + 50_000_000)
    out = ss.go([(1.5, 1, False), (0.68, CRUISE, False), (0.1, SOURCE_E2E, True)], False)
    self.assertEqual(ss.go_cruise(0.08), 0.08)
    self.assertEqual(out[2], (C.SIGN_GO_ACCEL, SOURCE_E2E, False))   # ... and that frame asks the whole go accel
    self.assertEqual(ss.go([1], True), [1])                      # no frame read since: nothing
    self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_the_foot_up_in_a_frame_that_is_still_a_reset_frame(self):
    # carState shows the foot off one planner frame before controlsState shows longcontrol on again
    ss = foot_down()
    ss.go(list(STANDING), True)
    ss._f = frame(v=0.0, standstill=True, gas=False, s=4.0, t=10 ** 10 + 50_000_000, force_decel=False)
    out = ss.go(list(STANDING), True)
    self.assertEqual(out, [STANDING[0], (0.08, CRUISE, False), (C.SIGN_GO_ACCEL, SOURCE_E2E, False)])
    self.assertEqual(ss.go_cruise(0.08), C.SIGN_GO_ACCEL)

  def test_go_cruise_never_raises_and_a_fault_ends_it(self):
    ss = foot_down()
    ss.go(list(STANDING), True)
    for bad in (None, "0.1", [0.1], object()):
      self.assertIs(ss.go_cruise(bad), bad)
    ss._f = object()                                             # a frame it cannot read
    with quiet_faults() as log:
      cands = list(STANDING)
      self.assertIs(ss.go(cands, True), cands)
    self.assertEqual(log.exceptions, 1)
    self.assertEqual(ss.go_cruise(0.08), 0.08)

  def test_the_tap_in_the_closed_loop_leaves_no_stop_flag_at_any_frame(self):
    for use_reset in (True, False):
      sim, cam, ss = held()
      cam.use_reset = use_reset
      sim.cruise_accel = 0.08          # the planner in reset under the foot: the standing car's own accel
      sim.mpc_accel = C.SIGN_GO_ACCEL + 0.3   # the solver asks more than the go accel: the go is what the car gets
      sim.gas = True
      down = sim.run(6)
      sim.gas = False
      sim.cruise_accel = C.SIGN_GO_ACCEL + 0.08   # the law's first frame from the go accel
      up = sim.run(10)
      if use_reset:
        self.assertFalse(any(r['out_stop'] for r in down + up))
        self.assertTrue(all(r['out_a'] == C.SIGN_GO_ACCEL for r in up))
      else:
        self.assertTrue(all(r['out_stop'] for r in down))        # up to r108: the foot lifted onto a stop flag


def sign_frame(t, v, gas=False, force_decel=False, v_cruise_kph=60.0):
  """The real planner's inputs standing at a sign the camera reports: the model keeps asking to stop."""
  sm = make_frame(t, v, plan_parked(), -0.05, v < C.STOP_V, gas=gas, v_cruise_kph=v_cruise_kph)
  sm['carStateSP'].stopSignCam = True
  sm.logMonoTime['carStateSP'] = t - 10_000_000
  sm['controlsState'].forceDecel = bool(force_decel)
  return sm


class TapAtASign:
  """The REAL planner (only the solver is a fake) through the 12-23 sequence: standing at the sign with longcontrol
  on, the accelerator for `down` frames with the car still reading 0 (the tap is over before the wheels count), then
  the foot off. as_r108 True = go() without the planner's reset state and no cruise start (the calls up to r108)."""

  def __init__(self, as_r108=False, force_decel=False, down=6, up=12, up_kph=60.0):
    self.p = new_planner(lights=False)
    self.p.stop_sign.params = Params(True, False)
    if as_r108:
      real = self.p.stop_sign.go
      self.p.stop_sign.go = lambda candidates, reset=False: real(candidates)
      self.p.stop_sign.go_cruise = lambda a_cruise: a_cruise
    pm, t, v = FakePM(), 10 ** 9, 0.0
    self.standing, self.down, self.up, self.a_cruise_at_lift = [], [], [], None
    for phase, n, gas in ((self.standing, 20, False), (self.down, down, True), (self.up, up, False)):
      for _ in range(n):
        t += 50_000_000
        sm = sign_frame(t, v, gas=gas, force_decel=force_decel, v_cruise_kph=60.0 if phase is not self.up else up_kph)
        self.p.update(sm)
        self.p.publish(sm, pm)
        a_target, should_stop = pm.plan()[:2]
        phase.append((a_target, should_stop))
        if not gas and not should_stop:
          v = max(v + a_target * 0.05, 0.0)
      if gas:
        self.a_cruise_at_lift = float(self.p.a_cruise)


class TestGoHandBackInThePlanner(unittest.TestCase):
  def test_the_foot_lifts_onto_the_go_accel_and_no_stop_flag(self):
    with OpenpilotPrefix():
      run = TapAtASign()
    self.assertTrue(all(stop for _, stop in run.standing))                 # held: the model's stop flag
    # the planner's own release debounce (stop_hold.py) keeps the flag for the first frame of the press, no longer:
    # it has run out long before a foot can lift (the taps logged lasted 0.28 s and more, 5 frames)
    self.assertEqual([stop for _, stop in run.down], [True] + [False] * (len(run.down) - 1))
    self.assertFalse(any(stop for _, stop in run.up))
    self.assertEqual(run.a_cruise_at_lift, C.SIGN_GO_ACCEL)
    # the first plan after the foot lifted: the go accel, or the solver's own request when that is lower (the fake
    # solver here asks SOLVER_ACCEL; the go only raises the model's entry and starts the cruise law, it lifts no other)
    self.assertAlmostEqual(run.up[0][0], min(C.SIGN_GO_ACCEL, SOLVER_ACCEL), places=5)
    self.assertTrue(all(a >= min(C.SIGN_GO_ACCEL, SOLVER_ACCEL) - 1e-5 for a, _ in run.up))
    self.assertFalse(run.p.stop_sign._faulted)

  def test_as_called_up_to_r108_it_lifted_onto_a_stop_flag_and_a_climb_from_zero(self):
    with OpenpilotPrefix():
      run = TapAtASign(as_r108=True)
    self.assertTrue(all(stop for _, stop in run.down))                     # the cruise entry's flag, in reset
    self.assertLess(run.a_cruise_at_lift, 0.1)
    self.assertLess(run.up[0][0], 0.3)                                     # under the PERMIT_BRAKING line: the PCM brakes
    self.assertGreater(sum(1 for a, _ in run.up if a < C.SIGN_GO_ACCEL - 1e-5), 3)

  def test_the_planners_own_cruise_stop_survives_once_the_foot_is_up(self):
    # outside reset the cruise entry is the planner's request: a set speed of 0 asks the standing car to stand, and
    # the go (still running: it raises the model's entry) does not clear that stop
    with OpenpilotPrefix():
      run = TapAtASign(up_kph=0.0)
    self.assertFalse(any(stop for _, stop in run.down[1:]))                # in reset, under the foot: cleared
    self.assertTrue(run.p.stop_sign._go_on)
    self.assertTrue(all(stop for _, stop in run.up[2:]))                   # past the frame that is still a reset frame
    self.assertTrue(all(a <= 0.0 for a, _ in run.up[2:]))
    self.assertFalse(run.p.stop_sign._faulted)

  def test_a_forced_stop_keeps_the_car_where_it_is(self):
    with OpenpilotPrefix():
      run = TapAtASign(force_decel=True)
    self.assertTrue(all(stop for _, stop in run.down))
    self.assertTrue(all(stop or a <= 0.0 for a, stop in run.up))
    self.assertLess(run.a_cruise_at_lift, 0.1)


class TestGoFault(unittest.TestCase):
  def test_a_fault_in_go_during_a_hold_keeps_the_car_held(self):
    sim, _, ss = held()
    x0 = sim.x
    ss._go_step = None                # go() raises on its next frame
    with quiet_faults() as log:
      recs = sim.run(60)
    self.assertEqual(log.exceptions, 1)
    self.assertEqual(ss.state, State.FAULTED)
    self.assertTrue(all(r['out_stop'] for r in recs))
    self.assertEqual(sim.x, x0)


class TestGoWiring(unittest.TestCase):
  def test_planner_calls_go_after_both_updates_and_before_the_minimum(self):
    with open(os.path.join(OPENPILOT, "selfdrive/controls/lib/longitudinal_planner.py")) as f:
      stock = f.read()
    a = stock.index("candidates += self.stop_sign.update(sm, candidates)")
    b = stock.index("candidates = self.stop_sign.go(candidates, reset_state)")
    c = stock.index("min(candidates, key=")
    self.assertLess(a, b)
    self.assertLess(b, c)
    self.assertLess(b, stock.index("self.output_should_stop = any("))
    self.assertEqual(stock.count("self.stop_sign.go("), 1)

  def test_planner_hands_its_reset_state_over_and_takes_the_cruise_start_back(self):
    with open(os.path.join(OPENPILOT, "selfdrive/controls/lib/longitudinal_planner.py")) as f:
      stock = f.read()
    # the same name the planner resets its own state on, bound before the list is built
    self.assertLess(stock.index("reset_state = reset_state or not v_cruise_initialized"), stock.index("candidates = ["))
    go = stock.index("candidates = self.stop_sign.go(candidates, reset_state)")
    seed = stock.index("self.a_cruise = self.stop_sign.go_cruise(self.a_cruise)")
    self.assertEqual(stock.count("self.stop_sign.go_cruise("), 1)
    self.assertLess(go, seed)                                    # go() decides, then the start of the next frame
    # this frame's cruise entry and its stop flag were computed before: the new start is next frame's
    self.assertLess(stock.index("cruise_should_stop = should_stop(v_ego, self.a_cruise)"), seed)
    self.assertLess(stock.index("(self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)"), seed)
    # and in reset the planner overwrites it with the car's own accel before the law runs: a start given in one reset
    # frame reaches the law only in the first frame that is none
    reset = stock.index("self.a_cruise = self.output_a_target")
    self.assertLess(stock.index("if reset_state:"), reset)
    self.assertLess(reset, stock.index("self.a_cruise = get_cruise_accel("))

  def test_cruise_entry_is_index_one(self):
    with open(os.path.join(OPENPILOT, "selfdrive/controls/lib/longitudinal_planner.py")) as f:
      stock = f.read()
    i = stock.index("candidates = [(output_a_target_mpc")
    block = stock[i:stock.index("candidates += self.stop_assist.update")]
    self.assertEqual(block.count("\n"), 3)
    self.assertIn("(self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)", block.split("\n")[1])
    self.assertEqual((SOURCE_CRUISE, CRUISE), (int(log.LongitudinalPlan.LongitudinalPlanSource.cruise),) * 2)

  def test_model_entry_is_index_two(self):
    with open(os.path.join(OPENPILOT, "selfdrive/controls/lib/longitudinal_planner.py")) as f:
      stock = f.read()
    i = stock.index("candidates = [(output_a_target_mpc")
    block = stock[i:stock.index("candidates += self.stop_assist.update")]
    self.assertEqual(block.count("LongitudinalPlanSource."), 2)
    self.assertLess(block.index("LongitudinalPlanSource.cruise"), block.index("LongitudinalPlanSource.e2e"))

  def test_telemetry_field(self):
    self.assertIn('go', custom.LongitudinalPlanSP.StopSign.schema.fields)

  def test_constants(self):
    self.assertEqual((C.SIGN_GO_ACCEL, C.SIGN_GO_TRAVEL_M, C.SIGN_GO_V, C.SIGN_GO_MAX_S), (1.2, 3.0, 1.34, 5.0))
    self.assertFalse(hasattr(C, 'SIGN_GO_A0') or hasattr(C, 'SIGN_GO_JERK'))   # no ramp up to the go accel
    self.assertGreater(C.SIGN_GO_ACCEL, 0.3)   # above the car controller's PERMIT_BRAKING line (opendbc toyota carcontroller)
    self.assertEqual((C.SIGN_GO_HELD_M, C.SIGN_GO_MODEL_BRAKE, C.SIGN_GO_END_M, C.SIGN_GO_ARM_BLOCK_M), (1.5, 0.3, 6.0, 10.0))
    self.assertGreater(C.SIGN_GO_END_M, C.SIGN_GO_TRAVEL_M)
    self.assertEqual((C.SIGN_GO_FADE_JERK, C.SIGN_GO_CAM_PAST_M, C.SIGN_GO_PAST_LEAD_M), (1.5, 40.0, 30.0))
    self.assertGreater(C.SIGN_GO_PAST_LEAD_M, C.SIGN_Q_LEAD_MAX)
    self.assertLess(C.SIGN_GO_HELD_M, C.SIGN_GO_TRAVEL_M)
    self.assertLess(C.SIGN_GO_TRAVEL_M, C.RELEASED_TRAVEL_M)


if __name__ == "__main__":
  unittest.main()
