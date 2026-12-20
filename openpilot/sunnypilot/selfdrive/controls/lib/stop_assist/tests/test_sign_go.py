"""
HL-FEAT(stop-sign): go after the accelerator at a stop sign (StopSign.go): one press at a standstill at a sign lets the
car pull away although the model keeps its stop flag up; the brake, a disengage and a timeout end it; a car ahead
still limits it; nothing happens without a sign, while moving or with the setting off. Fake params only; no pytest
fixtures (the on-device unittest shim imports this module too).
"""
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
    self.assertLess(C.SIGN_GO_HELD_M, C.SIGN_GO_TRAVEL_M)
    self.assertEqual(C.SIGN_GO_A0, C.GO_ACCEL)
    self.assertLess(C.SIGN_GO_TRAVEL_M, C.RELEASED_TRAVEL_M)


if __name__ == "__main__":
  unittest.main()
