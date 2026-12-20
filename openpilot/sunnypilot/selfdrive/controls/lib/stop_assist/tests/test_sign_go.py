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

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import SOURCE_E2E
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import Reason, State, StopSign
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import FakeEvents, quiet_faults
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_stop_sign import Cam, Params, SignSim, filled

HERE = os.path.dirname(os.path.abspath(__file__))
OPENPILOT = os.path.abspath(os.path.join(HERE, *[os.pardir] * 6))


class GoCam(Cam):
  """The planner's two calls: update(), then go() on the full list. The Sim reads `cands` after this returns, so the
  stock part of go()'s result is written back into it. use_go False = the planner before this change."""

  def __init__(self, ss):
    super().__init__(ss)
    self.use_go = True
    self.changed: list[tuple] = []   # (stock list before, list after) of every frame go() changed

  def update(self, sm, cands):
    entries = super().update(sm, cands)
    if self.use_go:
      full = cands + list(entries)
      out = self.ss.go(full)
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
    # while the foot was down only the stop flag was cleared; then eased in from the go threshold, not the full go accel
    raised = [(b, a) for b, a in cam.changed if a[2][0] != float(b[2][0])]
    self.assertEqual(cam.changed[0][1][2][0], float(cam.changed[0][0][2][0]))
    self.assertAlmostEqual(raised[0][1][2][0], C.SIGN_GO_A0, delta=0.06)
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
    self.assertGreaterEqual(len(fade), 6)                       # 0.6 -> 0 at 1.5 m/s^3 = 0.4 s = 8 frames
    self.assertAlmostEqual(fade[0][0], C.SIGN_GO_ACCEL, delta=1e-6)
    for a, b in itertools.pairwise(fade):
      self.assertAlmostEqual(a[0] - b[0], C.SIGN_GO_FADE_JERK * 0.05, delta=1e-6)   # no step
    self.assertLess(fade[-1][0], C.SIGN_GO_FADE_JERK * 0.05 + 1e-6)
    self.assertTrue(all(r['out_a'] >= -1e-9 for r in recs))

  def test_no_fade_when_the_model_already_asks_for_more(self):
    sim, _, ss = held()
    tap(sim)
    sim.run_until(lambda r: r['v'] > 0.5)
    sim.a_model_override = 1.0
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
    b = stock.index("candidates = self.stop_sign.go(candidates)")
    c = stock.index("min(candidates, key=")
    self.assertLess(a, b)
    self.assertLess(b, c)
    self.assertLess(b, stock.index("self.output_should_stop = any("))
    self.assertEqual(stock.count("self.stop_sign.go("), 1)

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
    self.assertEqual((C.SIGN_GO_ACCEL, C.SIGN_GO_A0, C.SIGN_GO_JERK, C.SIGN_GO_TRAVEL_M, C.SIGN_GO_V, C.SIGN_GO_MAX_S),
                     (0.6, 0.1, 1.0, 3.0, 1.34, 5.0))
    self.assertEqual((C.SIGN_GO_HELD_M, C.SIGN_GO_MODEL_BRAKE, C.SIGN_GO_END_M, C.SIGN_GO_ARM_BLOCK_M), (1.5, 0.3, 6.0, 10.0))
    self.assertGreater(C.SIGN_GO_END_M, C.SIGN_GO_TRAVEL_M)
    self.assertEqual((C.SIGN_GO_FADE_JERK, C.SIGN_GO_CAM_PAST_M, C.SIGN_GO_PAST_LEAD_M), (1.5, 40.0, 30.0))
    self.assertGreater(C.SIGN_GO_PAST_LEAD_M, C.SIGN_Q_LEAD_MAX)
    self.assertLess(C.SIGN_GO_HELD_M, C.SIGN_GO_TRAVEL_M)
    self.assertEqual(C.SIGN_GO_A0, C.GO_ACCEL)
    self.assertLess(C.SIGN_GO_TRAVEL_M, C.RELEASED_TRAVEL_M)


if __name__ == "__main__":
  unittest.main()
