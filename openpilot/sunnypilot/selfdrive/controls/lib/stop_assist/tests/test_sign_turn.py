"""
HL-FEAT(stop-sign): two additions to "Stop Sign: Full Stop" (stop_sign.py), measured on the owner's logs 2026-12-25:
an armed stop is carried through the turn mode of a turn signal (ToyotaStopSignStopTurn), and the stop after a car
ahead left is also taken when we were still rolling up as it left (ToyotaStopSignStopQueue). Fake params only; no pytest
fixtures (the on-device unittest shim imports this module too).
"""
import os
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import required_decel
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import Reason, State, StopSign, sign_planned_stop
import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import DT_NS, T_IDXS, FakeEvents
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_stop_sign import Cam, Params, SignSim, filled, plan_roll

HERE = os.path.dirname(os.path.abspath(__file__))
OPENPILOT = os.path.abspath(os.path.join(HERE, *[os.pardir] * 6))
TURN_V = 4.5      # the speed the model plans to take the turn at (logged: 4.4-5.2 m/s)
NONE, LEFT, RIGHT = 0, 1, 2


class TurnCam(Cam):
  """Cam, plus modelDataV2SP in the Sim's sm: the turn the model was given, with its own message time."""

  def __init__(self, ss):
    super().__init__(ss)
    self.turn = NONE
    self.md_age_ns = 0
    self.md_missing = False
    self.curv = 0.0          # controlsState.curvature, 1/m: the road wheels' own

  def update(self, sm, cands):
    sm['controlsState'].curvature = self.curv
    if not self.md_missing:
      sm['modelDataV2SP'] = NS(laneTurnDirection=self.turn)
      sm.logMonoTime['modelDataV2SP'] = sm.logMonoTime['modelV2'] - self.md_age_ns
    return super().update(sm, cands)


class TurnSim(SignSim):
  """SignSim whose model action can be set (a_model_override): in the turn mode it is the turn's, not the sign's."""

  def model(self):
    x, v, a_model, stop = super().model()
    if self.a_model_override is not None:
      a_model = self.a_model_override
    return x, v, a_model, stop


def make(turn=True, queue=False, on=True, **kw):
  ev = FakeEvents()
  p = Params(on, queue, turn)
  ss = StopSign(NS(openpilotLongitudinalControl=True), ev, p)
  cam = TurnCam(ss)
  return TurnSim(cam, **kw), cam, ss, ev, p


def plan_far(v: float, d: float):
  """A plan that keeps the speed except for one slow point d metres on (a stop that is not ours, further along)."""
  x = np.linspace(0.0, 60.0, len(T_IDXS)).astype(np.float32)
  vv = np.full(len(T_IDXS), max(v, 3.0), dtype=np.float32)
  vv[int(np.argmin(np.abs(x - d)))] = 1.5
  return x, vv


def given_up(case, r, reason, msg=None):
  """The approach ended by easing out for that reason (the ease-out is over in the same frame when the stock planner
  already brakes harder than our entry did)."""
  case.assertIn(r['state'], (State.RAMP_OUT, State.IDLE), msg)
  case.assertEqual(r['reason'], reason, msg)


def armed(turn=True, **kw):
  """An approach that armed the usual way (camera AND plan), 20 mph, the sign 58 m ahead at the start."""
  sim, cam, ss, ev, p = make(turn=turn, v0=9.0, stop_at=58.0, **kw)
  sim.run_until(lambda r: r['state'] == State.APPROACH and r['entries'])
  return sim, cam, ss


def turn_begins(sim, cam, a_model=-0.3, direction=LEFT):
  """The signal takes the speed below the lane turn speed: the model is given the turn and plans it, not the stop.
  a_model: its action from then on (it slows for the turn, more gently than a stop needs)."""
  cam.turn = direction
  sim.plan_override = plan_roll(max(sim.v, TURN_V + 0.5), 25.0, v_roll=TURN_V)   # slowest point: the turn speed
  sim.a_model_override = a_model


class TestTurnModeCarriesTheStop(unittest.TestCase):
  def test_the_logged_case_is_lost_without_the_switch_and_stopped_with_it(self):
    # 2026-12-25 11:55: armed 31 m out, the turn mode came on, the plan showed no stop any more, 2.5 s later it let go
    sim, cam, ss = armed(turn=False)
    turn_begins(sim, cam)
    r = sim.run_until(lambda r: r['state'] in (State.RAMP_OUT, State.IDLE, State.HOLD), 400)
    given_up(self, r, Reason.STOP_LOST)
    self.assertFalse(filled(ss).turnEnabled)

    sim, cam, ss = armed()
    target = ss._tracker.target
    turn_begins(sim, cam)
    kept = sim.step()
    self.assertTrue(filled(ss).turnKept and filled(ss).turnEnabled)
    self.assertEqual(kept['state'], State.APPROACH)
    r = sim.run_until(lambda r: r['state'] not in (State.APPROACH, State.FINAL), 600)
    self.assertEqual(r['state'], State.HOLD)
    self.assertTrue(all(rec['state'] != State.RAMP_OUT for rec in sim.records))
    self.assertLess(sim.x, target + 0.3)                       # never beyond the point last seen ...
    self.assertGreater(sim.x, target - C.SIGN_TURN_PULLBACK_MAX - 1.0)   # ... and not more than the pull-back short
    self.assertFalse(filled(ss).turnKept)                       # a hold is not "kept by the turn rule"
    sim.gas = True
    self.assertEqual(sim.step()['state'], State.RELEASED)       # the accelerator, as at every sign

  def test_right_turn_too(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam, direction=RIGHT)
    self.assertEqual(sim.run_until(lambda r: r['state'] not in (State.APPROACH, State.FINAL), 600)['state'], State.HOLD)

  def test_the_model_easing_off_for_the_turn_is_no_green(self):
    # in the turn mode the model's action is about the turn: it stops braking once the car is at the turn speed
    sim, cam, ss = armed(turn=False)
    turn_begins(sim, cam, a_model=0.3)
    r = sim.run_until(lambda r: r['state'] in (State.RAMP_OUT, State.IDLE, State.HOLD), 400)
    self.assertEqual(r['reason'], Reason.GREEN)                 # without the switch: released as a green
    sim, cam, ss = armed()
    turn_begins(sim, cam, a_model=0.3)
    r = sim.run_until(lambda r: r['state'] not in (State.APPROACH, State.FINAL), 600)
    self.assertEqual(r['state'], State.HOLD)

  def test_the_law_is_not_clamped_to_the_models_action(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam, a_model=0.0)                          # the model wants no braking at all
    recs = sim.run(40)
    self.assertTrue(all(not rec['dropout'] for rec in recs))    # not a dropout frame: no clamp
    self.assertLess(min(rec['out_a'] for rec in recs), -0.6)    # the car goes on braking for the sign
    self.assertTrue(all(rec['entries'] for rec in recs))

  def test_the_target_is_pulled_back_once(self):
    sim, cam, ss = armed()
    t0, s0 = ss._tracker.target, sim.x
    turn_begins(sim, cam)
    sim.step()
    rem = t0 - s0
    self.assertGreater(rem, 20.0)
    pulled = t0 - ss._tracker.target
    self.assertAlmostEqual(pulled, min(C.SIGN_TURN_PULLBACK * rem, C.SIGN_TURN_PULLBACK_MAX), delta=0.15)
    t1 = ss._tracker.target
    sim.run(20)
    self.assertEqual(ss._tracker.target, t1)                    # once per stop, and the target stays put
    self.assertEqual((C.SIGN_TURN_PULLBACK, C.SIGN_TURN_PULLBACK_MAX, C.SIGN_TURN_AGE_S), (0.07, 3.0, 0.5))

  def test_the_pull_back_never_asks_for_more_than_the_arm_rule_allows(self):
    sim, cam, ss = armed()
    sim.run_until(lambda r: ss._tracker.target - r['x'] < 24.0, 400)   # nearer: the stop already needs about 1.5
    turn_begins(sim, cam)
    x0, v0, t0 = sim.x, sim.v, ss._tracker.target
    sim.step()
    self.assertLess(ss._tracker.target, t0)                                       # it was pulled ...
    self.assertLessEqual(required_decel(v0, ss._tracker.target - x0), C.SIGN_MAX_NEED + 1e-6)   # ... to the arm rule's limit at most
    sim, cam, ss = armed()
    ss._tracker.target = sim.x + sim.v * sim.v / (2.0 * 1.9) + C.LAT_S * sim.v + C.RESERVE_M   # a stop that needs 1.9 already
    x0, v0, t0 = sim.x, sim.v, ss._tracker.target
    turn_begins(sim, cam)
    sim.step()
    self.assertLess(t0 - ss._tracker.target, 0.07 * (t0 - x0) - 0.3)              # little room left: less than the 7 %
    self.assertLessEqual(required_decel(v0, ss._tracker.target - x0), max(required_decel(v0, t0 - x0), C.SIGN_MAX_NEED) + 1e-6)
    sim, cam, ss = armed()
    ss._tracker.target = sim.x + sim.v * sim.v / (2.0 * C.SIGN_MAX_NEED) - 0.5   # already past that line: no pull at all
    t0 = ss._tracker.target
    turn_begins(sim, cam)
    sim.step()
    self.assertEqual(ss._tracker.target, t0)

  def test_final_was_committed_before_and_is_untouched(self):
    sim, cam, ss = armed()
    sim.run_until(lambda r: r['state'] == State.FINAL, 400)
    t1 = ss._tracker.target
    turn_begins(sim, cam)
    r = sim.run_until(lambda r: r['state'] != State.FINAL, 400)
    self.assertEqual((r['state'], ss._tracker.target), (State.HOLD, t1))   # FINAL was committed before, nothing changes

  def test_a_stop_far_beyond_ours_in_the_plan_does_not_end_it(self):
    for turn in (False, True):
      sim, cam, ss = armed(turn=turn)
      sim.run_until(lambda r: ss._tracker.target - r['x'] < 26.0, 400)
      cam.turn = LEFT
      sim.a_model_override = -0.3
      sim.plan_override = plan_far(sim.v, 52.0)                 # a slow point 52 m on: 26 m past ours, the next junction
      self.assertIsNotNone(sign_planned_stop(*sim.plan_override))
      recs = sim.run(int((C.NEW_STOP_S + 0.5) / 0.05))
      if turn:
        self.assertTrue(all(rec['state'] in (State.APPROACH, State.FINAL) for rec in recs))
        self.assertEqual(sim.run_until(lambda r: r['state'] not in (State.APPROACH, State.FINAL), 600)['state'], State.HOLD)
      else:
        self.assertTrue(any(rec['reason'] == Reason.NEW_STOP for rec in recs))   # without the switch: a different stop, let go


class TestTurnModeStillEnds(unittest.TestCase):
  def test_the_camera_silent_ends_it(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(5)
    cam.cam = False
    r = sim.run_until(lambda r: r['state'] != State.APPROACH, int(C.SIGN_CAM_LOST_S / 0.05) + 5)
    given_up(self, r, Reason.CAMERA_LOST)

  def test_a_car_ahead_takes_the_stop(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(5)
    sim.lead = (8.0, -1.0)
    r = sim.step()
    given_up(self, r, Reason.LEAD)

  def test_the_pedals_and_a_disengage(self):
    for what, state, reason in (("gas", State.RELEASED, Reason.GAS), ("brake", State.IDLE, Reason.BRAKE),
                                ("long_active", State.IDLE, Reason.DISENGAGED), ("enabled", State.IDLE, Reason.DISENGAGED)):
      sim, cam, ss = armed()
      turn_begins(sim, cam)
      sim.run(5)
      setattr(sim, what, what in ("gas", "brake"))
      r = sim.step()
      self.assertEqual((r['state'], r['reason'], r['entries']), (state, reason, []), what)

  def test_the_switch_going_off_gives_the_old_rule_back(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(10)
    ss.params.d["ToyotaStopSignStopTurn"] = False
    ss._read_settings()
    r = sim.run_until(lambda r: r['state'] != State.APPROACH, int(C.DROP_MAX_S / 0.05) + 10)
    given_up(self, r, Reason.STOP_LOST)

  def test_the_main_switch_off_turns_it_off(self):
    sim, cam, ss, ev, p = make(on=False, turn=True, v0=9.0, stop_at=58.0)
    cam.turn = LEFT
    self.assertFalse(any(rec['entries'] for rec in sim.run(200)))
    self.assertFalse(filled(ss).turnEnabled)

  def test_the_signal_cancelled_restarts_the_clock(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(30)                                                 # 1.5 s kept
    cam.turn = NONE                                             # no turn mode any more, the plan still shows no stop
    n = 0
    while sim.step()['state'] == State.APPROACH:
      n += 1
    self.assertEqual(sim.records[-1]['reason'], Reason.STOP_LOST)
    self.assertGreaterEqual(n, int(C.DROP_MAX_S / 0.05) - 1)     # the full dropout time from the frame it ended


  def test_the_car_having_turned_gives_the_stop_up(self):
    # the signal was for a driveway short of the sign: the car turns in while the kept stop is still ahead
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(4)
    cam.curv = 0.12                                             # a tight turn: about 1 rad/s at this speed
    n = 0
    while sim.step()['state'] == State.APPROACH:
      n += 1
    given_up(self, sim.records[-1], Reason.TURNED)
    self.assertLess(n * 0.05, 1.2)                               # within about a second of turning in
    sim.run_until(lambda r: r['state'] == State.IDLE, 100)
    self.assertEqual(ss._turn_yaw, 0.0)                          # and nothing of it is left for the next sign
    # the bend of a road on the way to the sign is not a turn
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    cam.curv = 0.004
    self.assertEqual(sim.run_until(lambda r: r['state'] not in (State.APPROACH, State.FINAL), 600)['state'], State.HOLD)
    self.assertEqual((C.SIGN_TURN_YAW_MAX, int(Reason.TURNED)), (0.6, 17))

  def test_a_model_gap_and_the_main_switch_end_a_kept_approach(self):
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(5)
    r = sim.step(DT_NS * 10)                                    # 0.5 s without a model frame
    self.assertEqual((r['state'], r['reason'], r['entries']), (State.IDLE, Reason.MODEL_GAP, []))
    sim, cam, ss = armed()
    turn_begins(sim, cam)
    sim.run(5)
    ss.params.d["ToyotaStopSignStop"] = False
    ss._read_settings()
    sim.step()
    self.assertEqual(sim.records[-1]['reason'], Reason.SETTING_OFF)
    self.assertFalse(ss._turn_on)

  def test_nothing_is_left_over_for_the_next_stop(self):
    sim, cam, ss = armed()
    sim.run_until(lambda r: ss._tracker.anchor is not None, 400)
    self.assertGreater(ss._tracker.target - sim.x, C.FREEZE_M + 1.0)
    t0, a0 = ss._tracker.target, ss._tracker.anchor
    turn_begins(sim, cam)
    sim.step()
    self.assertGreater(t0 - ss._tracker.target, 0.3)
    self.assertAlmostEqual(a0 - ss._tracker.anchor, t0 - ss._tracker.target, places=6)   # the near-phase anchor moves with it
    self.assertTrue(ss._turn_pulled)
    sim.brake = True
    sim.step()
    self.assertEqual((ss._turn_pulled, ss._turn_yaw, ss._turn_kept), (False, 0.0, False))
    ss._turn, ss._turn_kept = True, True
    ss._off()
    self.assertEqual((ss._turn, ss._turn_kept), (False, False))
    with_fault = filled(ss)
    ss._turn_kept, ss._faulted = True, True
    self.assertFalse(filled(ss).turnKept)                        # a fault is not "kept"
    self.assertFalse(with_fault.turnKept)


class TestTurnModeInput(unittest.TestCase):
  def test_an_old_or_missing_message_is_no_turn_mode(self):
    for upset in ("old", "missing"):
      sim, cam, ss = armed()
      turn_begins(sim, cam)
      if upset == "old":
        cam.md_age_ns = int((C.SIGN_TURN_AGE_S + 0.1) * 1e9)
      else:
        cam.md_missing = True
      r = sim.run_until(lambda r: r['state'] != State.APPROACH, 200)
      given_up(self, r, Reason.STOP_LOST, upset)

  def test_the_real_message(self):
    for name, want in (("none", False), ("turnLeft", True), ("turnRight", True)):
      m = custom.ModelDataV2SP.new_message(laneTurnDirection=name)
      sm = {'modelDataV2SP': m.as_reader()}
      sm = type("SM", (dict,), {})(sm)
      sm.logMonoTime = {'modelDataV2SP': 10 ** 9}
      self.assertEqual(StopSign._read_turn(sm, 10 ** 9 + DT_NS), want, name)
    self.assertFalse(StopSign._read_turn(sm, 10 ** 9 + int(0.6e9)))
    self.assertFalse(StopSign._read_turn({}, 10 ** 9))             # reads nothing it cannot find
    self.assertEqual(list(custom.ModelDataV2SP.TurnDirection.schema.enumerants), ['none', 'turnLeft', 'turnRight'])

  def test_arming_is_unchanged(self):
    # the turn mode already on when the camera shows the sign: the plan never shows the stop, nothing is taken
    sim, cam, ss, ev, p = make(v0=7.0, stop_at=40.0)
    cam.turn = LEFT
    sim.plan_override = plan_roll(7.0, 25.0, v_roll=TURN_V)
    sim.a_model_override = -0.8
    self.assertTrue(all(rec['state'] == State.IDLE and not rec['entries'] for rec in sim.run(120)))
    # and a plan that does show it arms as always, turn mode or not
    sim, cam, ss, ev, p = make(v0=9.0, stop_at=58.0)
    cam.turn = LEFT
    sim.run_until(lambda r: r['state'] == State.APPROACH, 200)
    self.assertFalse(any(filled(ss).turnKept for _ in [sim.step() for _ in range(10)]))   # the plan shows our stop: the usual path

  def test_telemetry_and_wiring(self):
    S = custom.LongitudinalPlanSP.StopSign.schema.fields
    self.assertEqual((S['turnKept'].proto.slot.type.which(), S['turnEnabled'].proto.slot.type.which()), ('bool', 'bool'))
    read = lambda rel: open(os.path.join(OPENPILOT, rel)).read()
    self.assertIn('{"ToyotaStopSignStopTurn", {PERSISTENT | BACKUP, BOOL, "0"}}', read("common/params_keys.h"))
    plannerd = read("selfdrive/controls/plannerd.py")
    sub = plannerd[plannerd.index("sm = messaging.SubMaster("):plannerd.index("poll='modelV2'")]
    self.assertIn("'modelDataV2SP'", sub)
    ignore = plannerd[plannerd.index("ignore_services = ["):plannerd.index("ldw = LaneDepartureWarning()")]
    self.assertIn('"modelDataV2SP"', ignore)                   # a missing one never makes the plan invalid
    item_at = read("sunnypilot/sunnylink/settings_ui_src/pages/vehicle.yaml").index("key: ToyotaStopSignStopTurn\n")
    row = read("sunnypilot/sunnylink/settings_ui_src/pages/vehicle.yaml")[item_at:item_at + 1500]
    self.assertIn("widget: toggle", row)
    self.assertIn("Default off.", row)
    self.assertIn("key: ToyotaStopSignStop\n      equals: true", row)
    self.assertNotIn("needs_onroad_cycle", row[:row.index("enablement:")])


def rolling(queue=True, v=2.5, d_lead=8.0, cam=True, stood_s=1.5):
  """Rolling up at v behind a car standing d_lead ahead, the camera showing the sign; returns after stood_s."""
  sim, c, ss, ev, p = make(turn=False, queue=queue, v0=v, stop_at=None)
  sim.checker = NS(check=lambda rec: None)   # the creep has its own slew (SIGN_Q_JERK), not Stop Assist's braking jerk
  c.cam = cam
  sim.mpc_accel, sim.cruise_accel = 0.0, 0.4   # the follow planner keeps the speed for now
  sim.a_model_override, sim.model_stop_override = 0.3, False
  lead_x = d_lead
  for _ in range(int(stood_s / 0.05)):
    sim.lead = (lead_x - sim.x, -sim.v)        # it stands: its speed is ours, reversed
    sim.step()
  return sim, c, ss, lead_x


def leaves(sim, lead_x):
  sim.lead = (lead_x + 14.0 - sim.x, 4.0)
  sim.mpc_accel = sim.cruise_accel = sim.a_model_override = 1.2   # every stock entry now wants to follow it off


class TestQueueWhileRolling(unittest.TestCase):
  def test_it_stood_we_rolled_and_the_car_stops_where_its_front_stood(self):
    # 2026-12-25 11:44: the car ahead stood at the sign, we were still rolling at 4-7 mph when it left
    sim, c, ss, lead_x = rolling()
    self.assertEqual(ss.state, State.IDLE)
    x0 = sim.x
    leaves(sim, lead_x)
    r = sim.run_until(lambda r: r['state'] == State.QUEUE, int(C.SIGN_Q_LEFT_S / 0.05) + 3)
    self.assertGreaterEqual((r['x'] - x0) / 2.5, C.SIGN_Q_LEFT_S - 0.11)                    # not before it has left
    r = sim.run_until(lambda r: r['state'] == State.HOLD, 600)
    self.assertAlmostEqual(sim.x, lead_x + C.SIGN_Q_LEAD_LEN - C.SIGN_OFFSET_M, delta=0.8)
    self.assertTrue(filled(ss).queue)
    self.assertLess(max(rec['v'] for rec in sim.records), 2.5 + 0.3)        # it never speeds up above the roll
    self.assertGreater(min(rec['out_a'] for rec in sim.records), -1.5)      # a gentle stop from the roll
    self.assertTrue(all(rec['out_stop'] for rec in sim.run(100)))           # held until the accelerator
    sim.gas = True
    self.assertEqual(sim.step()['state'], State.RELEASED)

  def test_having_slowed_it_does_not_speed_up_again(self):
    # the car ahead leaves, the follow planner slows us further before it launches: the creep then stays at the creep speed
    sim, c, ss, lead_x = rolling(v=3.0, d_lead=12.0, stood_s=1.6)
    leaves(sim, lead_x)
    sim.run_until(lambda r: r['state'] == State.QUEUE, 20)
    sim.mpc_accel = -1.0
    sim.run_until(lambda r: r['v'] < 1.2, 100)
    sim.mpc_accel = 1.2                                   # now it wants to chase the car that left
    recs = [sim.step() for _ in range(40)]
    self.assertLess(max(r['v'] for r in recs), C.SIGN_Q_V_MAX + 0.25)
    self.assertEqual(sim.run_until(lambda r: r['state'] != State.QUEUE, 600)['state'], State.HOLD)

  def test_needs_its_switch_and_the_camera(self):
    for kw in ({'queue': False}, {'cam': False}):
      sim, c, ss, lead_x = rolling(**kw)
      leaves(sim, lead_x)
      self.assertFalse(any(rec['entries'] for rec in sim.run(100)), kw)

  def test_a_car_that_never_stood_gives_no_stop(self):
    sim, c, ss, ev, p = make(turn=False, queue=True, v0=2.5, stop_at=None)
    sim.mpc_accel, sim.a_model_override, sim.model_stop_override = 0.0, 0.3, False
    for _ in range(40):
      sim.lead = (8.0, 1.0 - sim.v)             # it rolls at 1 m/s, never under SIGN_Q_LEAD_STILL
      sim.step()
    sim.lead = (22.0, 4.0)
    self.assertFalse(any(rec['entries'] for rec in sim.run(100)))

  def test_a_radar_blink_is_not_the_car_leaving(self):
    sim, c, ss, lead_x = rolling()
    sim.lead = None
    for _ in range(int(C.SIGN_Q_LEFT_S / 0.05) - 2):
      self.assertEqual(sim.step()['state'], State.IDLE)
    sim.lead = (lead_x - sim.x, -sim.v)          # it is still there
    self.assertEqual(sim.step()['state'], State.IDLE)
    leaves(sim, lead_x)
    self.assertEqual(sim.run_until(lambda r: r['state'] != State.IDLE, 20)['state'], State.QUEUE)

  def test_too_fast_too_few_samples_or_too_late_starts_nothing(self):
    need = C.SIGN_Q_ROLL_NEED
    try:
      C.SIGN_Q_ROLL_NEED = 99.0                                                # the need rule out of the way: the speed alone
      for v, starts in ((C.SIGN_Q_ROLL_V + 0.3, False), (C.SIGN_Q_ROLL_V - 0.3, True)):
        sim, c, ss, ev, p = make(turn=False, queue=True, v0=v, stop_at=None)
        sim.checker = NS(check=lambda rec: None)
        sim.mpc_accel, sim.a_model_override, sim.model_stop_override = 0.0, 0.3, False
        for _ in range(24):
          sim.lead = (9.0, -sim.v)                                             # a car reading as standing 9 m ahead
          sim.step()
        sim.lead = (25.0, 4.0)
        self.assertEqual(any(rec['state'] == State.QUEUE for rec in sim.run(12)), starts, v)
    finally:
      C.SIGN_Q_ROLL_NEED = need
    sim, c, ss, lead_x = rolling(stood_s=0.3)                                  # it stood for under 10 frames
    leaves(sim, lead_x)
    self.assertFalse(any(rec['entries'] for rec in sim.run(60)))
    sim, c, ss, lead_x = rolling(v=3.6, d_lead=7.0, stood_s=1.2)              # its spot is too near to stop at gently
    leaves(sim, lead_x)
    self.assertFalse(any(rec['entries'] for rec in sim.run(60)))
    sim, c, ss, lead_x = rolling()
    sim.force_decel = True                                                    # an unresponsive driver: nothing new starts
    leaves(sim, lead_x)
    self.assertFalse(any(rec['state'] == State.QUEUE for rec in sim.run(40)))
    sim, c, ss, lead_x = rolling()
    ss._arm_block_until = sim.t + 10 ** 10                                    # the block after a model switch covers it too
    leaves(sim, lead_x)
    self.assertFalse(any(rec['state'] == State.QUEUE for rec in sim.run(40)))
    self.assertEqual((C.SIGN_Q_ROLL_V, C.SIGN_Q_LEFT_S, C.SIGN_Q_ROLL_NEED, C.SIGN_Q_ROLL_SLEW_S), (4.5, 0.3, 1.0, 0.5))

  def test_one_stop_per_sign(self):
    # after the hold at the sign the camera goes on reporting it: a car standing just past it starts no second stop
    sim, c, ss, lead_x = rolling()
    leaves(sim, lead_x)
    sim.run_until(lambda r: r['state'] == State.HOLD, 600)
    sim.gas = True
    sim.run(20)
    sim.gas = False
    ss._state, x_hold = State.IDLE, sim.x       # the go is over; rolling on slowly behind a car standing just ahead
    lead_x = sim.x + 9.0
    for _ in range(40):
      sim.lead = (lead_x - sim.x, -sim.v)
      sim.mpc_accel = 0.0
      sim.step()
    leaves(sim, lead_x)
    self.assertFalse(any(rec['state'] == State.QUEUE for rec in sim.run(40)))
    self.assertLess(sim.x - x_hold, C.SIGN_GO_CAM_PAST_M)
    c.cam = False                               # the report drops once: the next sign counts again
    sim.step()
    self.assertIsNone(ss._q_hold_left_s)

  def test_a_stop_of_the_drivers_own_at_the_sign_counts_too(self):
    # he stops at the sign himself and drives on; the camera still shows the sign; a car stands just past the line
    sim, c, ss, ev, p = make(turn=False, queue=True, v0=0.0, stop_at=None)
    sim.checker = NS(check=lambda rec: None)
    sim.a_model_override, sim.model_stop_override, sim.mpc_accel = 0.3, False, 0.6
    sim.brake = True
    sim.run(20)
    sim.brake = False
    sim.run_until(lambda r: r['v'] > 2.0, 200)                  # it moves off from a standstill with the report up
    self.assertIsNotNone(ss._q_hold_left_s)
    lead_x = sim.x + 9.0
    sim.mpc_accel = 0.0
    for _ in range(30):
      sim.lead = (lead_x - sim.x, -sim.v)
      sim.step()
    leaves(sim, lead_x)
    self.assertFalse(any(rec['state'] == State.QUEUE for rec in sim.run(40)))
    # 40 m on, or the report dropped once, the next sign counts again
    ss._q_hold_left_s = sim.x - C.SIGN_GO_CAM_PAST_M - 1.0
    sim.v, sim.a = 2.5, 0.0                                     # rolling slowly again, further on
    lead_x = sim.x + 9.0
    sim.mpc_accel, sim.cruise_accel, sim.a_model_override = 0.0, 0.4, 0.3
    for _ in range(30):
      sim.lead = (lead_x - sim.x, -sim.v)
      sim.step()
    self.assertIsNone(ss._q_hold_left_s)
    leaves(sim, lead_x)
    self.assertTrue(any(rec['state'] == State.QUEUE for rec in sim.run(40)))
    # standing behind a car that still stands close ahead and moving up to it is not "our stop at the sign"
    sim, c, ss, ev, p = make(turn=False, queue=True, v0=0.0, stop_at=None)
    sim.lead, sim.mpc_accel, sim.a_model_override, sim.model_stop_override = (6.0, 0.0), 0.5, 0.5, False
    sim.run(10)
    self.assertIsNone(ss._q_hold_left_s)

  def test_driving_up_standing_and_moving_off_is_the_standing_start(self):
    sim, c, ss, ev, p = make(turn=False, queue=True, v0=3.0, stop_at=None)
    sim.checker = NS(check=lambda rec: None)
    sim.a_model_override, sim.model_stop_override = 0.3, False
    lead_x = 14.0
    while sim.v > 0.0 or len(sim.records) < 5:                   # the follow planner stops us about 4 m behind it
      sim.lead = (lead_x - sim.x, -sim.v)
      sim.mpc_accel = -1.2 if lead_x - sim.x < 4.0 + sim.v * sim.v / 2.0 else 0.0
      sim.step()
    for _ in range(30):
      sim.lead = (lead_x - sim.x, 0.0)
      sim.model_stop_override, sim.mpc_accel = True, -0.5
      sim.step()
    self.assertEqual(ss.state, State.IDLE)
    sim.model_stop_override = False
    leaves(sim, lead_x)
    r = sim.run_until(lambda r: r['state'] != State.IDLE, 60)
    self.assertEqual(r['state'], State.QUEUE)
    self.assertEqual(ss._q_v_cap, C.SIGN_Q_V_MAX)                # the standing start: the creep speed, whatever the roll-in was
    n0 = len(sim.records)
    sim.run_until(lambda r: r['state'] == State.HOLD, 600)
    self.assertAlmostEqual(sim.x, lead_x + C.SIGN_Q_LEAD_LEN - C.SIGN_OFFSET_M, delta=0.8)
    self.assertLess(max(rec['v'] for rec in sim.records[n0:]), C.SIGN_Q_V_MAX + 0.3)

  def test_the_standing_case_is_as_before(self):
    sim, c, ss, ev, p = make(turn=False, queue=True, v0=0.0, stop_at=None)
    sim.checker = NS(check=lambda rec: None)
    sim.lead, sim.mpc_accel, sim.model_stop_override = (4.0, 0.0), -0.5, True
    sim.run(40)
    sim.lead, sim.mpc_accel, sim.model_stop_override = (16.0, 4.0), 1.2, False
    sim.run_until(lambda r: r['state'] == State.HOLD, 600)
    self.assertAlmostEqual(sim.x, 4.0 + C.SIGN_Q_LEAD_LEN - C.SIGN_OFFSET_M, delta=0.8)
    self.assertLess(max(rec['v'] for rec in sim.records), C.SIGN_Q_V_MAX + 0.3)


if __name__ == "__main__":
  unittest.main()
