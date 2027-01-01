"""
HL-FEAT(sign-line): a stop at a stop sign ends just before the painted line (ToyotaStopSignStopLine), and HL-FIX(sign-rearm): one
stop per sign, also after a brake tap or a cancel while pulling away. The car of the other sign tests, closed loop. Fake params only;
no pytest fixtures (the on-device unittest shim imports this module too).
"""
import json
import os
import re
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import stop_sign as SS
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import Reason, State, StopSign, line_gap_m_from_ft
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import FakeEvents, plan_cruise
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_sign_turn import LEFT, TurnCam, TurnSim, turn_begins
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.test_stop_sign import Params, filled
from openpilot.sunnypilot.stop_line import line_track

HERE = os.path.dirname(os.path.abspath(__file__))
OPENPILOT = os.path.abspath(os.path.join(HERE, *[os.pardir] * 6))
LINE = 2


class LineCam(TurnCam):
  """TurnCam, plus stopLineSP in the Sim's sm. at: where the car would come to rest 1 ft before the line (road metres), None: no line."""

  def __init__(self, ss):
    super().__init__(ss)
    self.at = None
    self.line_state, self.looks, self.age_ns = LINE, 3, 20_000_000
    self.missing_line = False
    self.wrong = None                # another wouldStopIn, as it stands
    self.sim = None

  def update(self, sm, cands):
    if not self.missing_line:
      # what the program worked out when it sent the message: from where the car was then
      rem = 0.0 if self.at is None else self.at - self.sim.x + self.sim.v * self.age_ns / 1e9
      sm['stopLineSP'] = NS(lineState=self.line_state if self.at is not None else 0, lineLooks=self.looks if self.at is not None else 0,
                            wouldStopIn=rem if self.wrong is None else self.wrong)
      sm.logMonoTime['stopLineSP'] = sm.logMonoTime['modelV2'] - self.age_ns
    return super().update(sm, cands)


def make(line=True, ft=1, turn=False, queue=False, v0=8.0, stop_at=45.0, **kw):
  p = Params(True, queue, turn)
  p.d["ToyotaStopSignStopLine"], p.d["ToyotaStopSignStopLineFt"] = line, ft
  ss = StopSign(NS(openpilotLongitudinalControl=True), FakeEvents(), p)
  cam = LineCam(ss)
  sim = cam.sim = TurnSim(cam, v0=v0, stop_at=stop_at, **kw)
  return sim, cam, ss, p


def stopped(sim, frames=600):
  return sim.run_until(lambda r: r['state'] == State.HOLD, frames)


def rest_without_a_line(**kw):
  sim, *_ = make(line=False, **kw)
  stopped(sim)
  return sim.x


class TestTheLineSaysWhere(unittest.TestCase):
  def test_the_car_stops_at_the_line_nearer_or_a_little_farther_than_the_plan(self):
    plain = rest_without_a_line()
    for off in (-4.0, -2.0, -0.8, 0.0, 0.8, 1.6):
      sim, cam, ss, _ = make()
      cam.at = plain + off
      stopped(sim)
      self.assertAlmostEqual(sim.x, cam.at, delta=0.2, msg=off)
      self.assertTrue(filled(ss).lineUsed and filled(ss).lineEnabled, off)

  def test_a_line_farther_on_moves_the_stop_by_no_more_than_the_limit(self):
    plain = rest_without_a_line()
    sim, cam, ss, _ = make()
    cam.at = plain + 4.0
    stopped(sim)
    self.assertLess(sim.x, plain + C.SIGN_LINE_FWD_M + 0.4)
    self.assertGreater(sim.x, plain + 0.8)

  def test_a_line_that_does_not_fit_the_plan_changes_nothing(self):
    plain = rest_without_a_line()
    for off in (-8.0, 7.5):
      sim, cam, ss, _ = make()
      cam.at = plain + off
      stopped(sim)
      self.assertAlmostEqual(sim.x, plain, delta=0.02, msg=off)
      self.assertFalse(filled(ss).lineUsed, off)

  def test_the_setting_moves_the_stop(self):
    plain = rest_without_a_line()
    got = {}
    for ft in (0, 1, 4, 6):
      sim, cam, *_ = make(ft=ft)
      cam.at = plain
      stopped(sim)
      got[ft] = sim.x
    self.assertAlmostEqual(got[1] - got[0], -C.FT_TO_M, delta=0.15)
    self.assertAlmostEqual(got[4] - got[1], -3 * C.FT_TO_M, delta=0.15)
    self.assertAlmostEqual(got[6] - got[1], -5 * C.FT_TO_M, delta=0.15)

  def test_the_setting_is_read_safely(self):
    for raw, ft in ((0, 0), (1, 1), (6, 6), (9, 6), (-2, 0), (None, 1), ("x", 1), (float("nan"), 1), ("3", 3)):
      self.assertAlmostEqual(line_gap_m_from_ft(raw), ft * C.FT_TO_M, msg=raw)

  def test_a_nearer_line_seen_late_is_never_a_hard_stop(self):
    for v0 in (6.0, 9.0, 12.0):
      stop_at = 30.0 + 3.0 * v0
      plain = rest_without_a_line(v0=v0, stop_at=stop_at)
      base = make(line=False, v0=v0, stop_at=stop_at)[0]
      stopped(base)
      limit = max(C.SIGN_MAX_NEED, -min(r['out_a'] for r in base.records)) + 0.15
      for seen_at in (18.0, 14.0, 10.0, 8.0):
        sim, cam, ss, _ = make(v0=v0, stop_at=stop_at)
        for _ in range(900):
          if cam.at is None and plain - sim.x < seen_at:
            cam.at = plain - 4.5
          if sim.step()['state'] == State.HOLD:
            break
        self.assertEqual(ss.state, State.HOLD, (v0, seen_at))
        self.assertGreaterEqual(min(r['out_a'] for r in sim.records), -limit, (v0, seen_at))
        self.assertLess(sim.x, plain + 0.3, (v0, seen_at))            # nor ever farther on than without the line

  def test_a_plan_that_loses_the_stop_does_not_leave_the_braking_to_the_last_metres(self):
    # while the plan shows no stop the law may not brake harder than the model; a nearer line's point then gives way
    plain = rest_without_a_line()
    for off, lost_at, gone in ((o, d, g) for o in (-1.5, -3.0, -4.5) for d in (16.0, 12.0, 9.0) for g in (False, True)):
      sim, cam, ss, _ = make()
      cam.at = plain + off
      for _ in range(900):
        if plain - sim.x < lost_at and ss.state == State.APPROACH and sim.v > 3.0:
          sim.a_model_override = -0.4                           # it goes on braking a little ...
          x, v = plan_cruise(sim.v)
          sim.plan_override = (x, v)                            # ... and plans no stop, up to 2 s
          cam.at = None if gone else cam.at                     # the line may be out of sight as well
        else:
          sim.a_model_override = sim.plan_override = None
        r = sim.step()
        if r['state'] == State.HOLD or r['state'] == State.IDLE and r['reason'] != Reason.NONE:
          break
      self.assertGreaterEqual(min(q['out_a'] for q in sim.records), -(C.SIGN_LINE_NEED + 0.1), (off, lost_at, gone))

  def test_the_command_has_no_step_when_the_line_is_taken(self):
    plain = rest_without_a_line()
    sim, cam, *_ = make()
    cam.at = plain - 4.0
    stopped(sim)
    a = [r['out_a'] for r in sim.records if r['state'] in (State.APPROACH, State.FINAL)]
    self.assertLess(max(abs(y - x) for x, y in zip(a, a[1:], strict=False)), 2 * C.JERK_OUT * 0.05 + 0.02)

  def test_once_taken_the_plan_does_not_move_it_and_a_lost_line_keeps_it(self):
    plain = rest_without_a_line()
    sim, cam, ss, _ = make()
    cam.at = plain - 3.0
    sim.run_until(lambda r: filled(ss).lineUsed)
    sim.run(3)
    self.assertAlmostEqual(ss._law_target(), plain - 3.0 + C.SIGN_LINE_REST_M, delta=0.1)
    cam.at = None
    stopped(sim)
    self.assertAlmostEqual(sim.x, plain - 3.0, delta=0.2)

  def test_it_never_aims_farther_past_the_plans_own_point_than_the_limit(self):
    # the plan's point steps nearer after the line was taken: the law's point comes back with it
    sim, cam, ss, _ = make()
    plain = rest_without_a_line()
    cam.at = plain + 1.8
    sim.run_until(lambda r: filled(ss).lineUsed)
    sim.stop_at -= 2.5
    for _ in range(600):
      if sim.step()['state'] == State.HOLD:
        break
      if ss._line_at is not None:
        self.assertLessEqual(ss._line_at, ss._tracker.target + C.SIGN_LINE_FWD_M + 1e-6)
        self.assertGreaterEqual(ss._line_at, ss._tracker.target - C.SIGN_LINE_NEAR_M - 1e-6)
    self.assertLess(sim.x, plain + C.SIGN_LINE_FWD_M)

  def test_the_limit_holds_in_the_frame_final_begins(self):
    # review, 2026-12-28: the plan's point steps nearer with 8 m to go, the tracker freezes there in the same frame
    plain = rest_without_a_line()
    for step in (1.5, 2.5, 3.5):
      for go in (7.0, 8.0, 9.0):
        sim, cam, ss, _ = make()
        cam.at = plain + 1.8
        sim.run_until(lambda r, go=go, ss=ss, sim=sim: ss._line_at is not None and ss._tracker.target - sim.x < go)
        sim.stop_at -= step
        for _ in range(400):
          r = sim.step()
          if ss._line_at is not None:
            self.assertLessEqual(ss._line_at, ss._tracker.target + C.SIGN_LINE_FWD_M + 1e-6, (step, go, r['state']))
          if r['state'] == State.HOLD:
            break

  def test_switched_off_in_an_approach_the_point_stays_within_the_limit(self):
    plain = rest_without_a_line()
    sim, cam, ss, p = make()
    cam.at = plain + 1.8
    sim.run_until(lambda r: ss._line_at is not None and ss._line_at - ss._tracker.target > 1.4)
    p.d["ToyotaStopSignStopLine"] = False
    ss._read_settings()
    sim.stop_at -= 2.5
    for _ in range(400):
      r = sim.step()
      if r['state'] in (State.APPROACH, State.FINAL):
        self.assertLessEqual(ss._law_target(), ss._tracker.target + C.SIGN_LINE_FWD_M + 1e-6)
      if r['state'] == State.HOLD:
        break

  def test_it_goes_farther_slowly_and_nearer_at_once(self):
    plain = rest_without_a_line()
    for off, slow in ((1.8, True), (-3.0, False)):
      sim, cam, ss, _ = make()
      cam.at = plain + off
      sim.run_until(lambda r: filled(ss).lineUsed)
      first = ss._line_at - ss._tracker.target
      if slow:
        self.assertLessEqual(first, C.SIGN_LINE_FWD_RATE * 0.05 + 0.05)
        at = [ss._line_at] + [(sim.step(), ss._line_at)[1] for _ in range(10)]
        self.assertLessEqual(max(b - a for a, b in zip(at, at[1:], strict=False)), C.SIGN_LINE_FWD_RATE * 0.05 + 1e-6)
      else:
        self.assertLess(first, -2.0)

  def test_final_keeps_the_point(self):
    plain = rest_without_a_line()
    sim, cam, ss, _ = make()
    cam.at = plain - 1.0
    sim.run_until(lambda r: r['state'] == State.FINAL)
    at = ss._line_at
    cam.at = plain + 1.5
    stopped(sim)
    self.assertEqual(ss._line_at, at)

  def test_the_setting_is_taken_at_arm(self):
    plain = rest_without_a_line()
    sim, cam, ss, p = make(ft=1)
    cam.at = plain
    sim.run_until(lambda r: filled(ss).lineUsed)
    p.d["ToyotaStopSignStopLineFt"] = 6
    sim.run(int(3.5 / 0.05) if ss.state == State.IDLE else 0)
    ss._read_settings()
    stopped(sim)
    self.assertAlmostEqual(sim.x, plain, delta=0.25)

  def test_it_corrects_as_the_reading_gets_better(self):
    plain = rest_without_a_line()
    sim, cam, ss, _ = make()
    cam.at = plain - 3.5
    sim.run_until(lambda r: filled(ss).lineUsed)
    cam.at = plain - 2.5
    stopped(sim)
    self.assertAlmostEqual(sim.x, plain - 2.5, delta=0.2)


class TestTheLineNeverSaysWhether(unittest.TestCase):
  def test_a_line_alone_starts_nothing(self):
    sim, cam, ss, _ = make()
    cam.cam, cam.at = False, 44.0
    self.assertTrue(all(r['state'] in (State.IDLE, State.OFF) and not r['entries'] for r in sim.run(200)))
    sim, cam, ss, _ = make(stop_at=None)         # the camera reports a sign, the plan keeps its speed
    cam.at = 44.0
    self.assertTrue(all(not r['entries'] for r in sim.run(200)))

  def test_what_ends_an_approach_still_ends_it(self):
    def on_the_line(**kw):
      sim, cam, ss, _ = make(**kw)
      cam.at = 42.0
      sim.run_until(lambda r: filled(ss).lineUsed)
      return sim, cam, ss
    sim, cam, ss = on_the_line()
    sim.brake = True
    self.assertEqual((sim.step()['entries'], ss.reason), ([], Reason.BRAKE))
    self.assertFalse(filled(ss).lineUsed)
    sim, cam, ss = on_the_line()
    sim.gas = True
    self.assertEqual((sim.step()['state'], ss.reason), (State.RELEASED, Reason.GAS))
    sim, cam, ss = on_the_line()
    ss._cam_t -= int(C.SIGN_CAM_LOST_S * 1e9)
    cam.cam = False
    self.assertGreater(ss._tracker.target - sim.x, C.FREEZE_M + 1.0)
    sim.step()
    self.assertEqual(ss.reason, Reason.CAMERA_LOST)

  def test_the_camera_rule_counts_from_the_plans_target(self):
    plain = rest_without_a_line()
    sim, cam, ss, _ = make()
    cam.at = plain - 2.5                                 # 7 m to go to the plan's target are 5 m to the line's
    sim.run_until(lambda r: r['state'] == State.APPROACH and ss._tracker.target - sim.x < C.FREEZE_M + 1.2)
    self.assertLess(ss._law_target() - sim.x, C.FREEZE_M - 0.5)
    ss._cam_t -= int(C.SIGN_CAM_LOST_S * 1e9)
    cam.cam = False
    sim.step()
    self.assertEqual(ss.reason, Reason.CAMERA_LOST)

  def test_a_car_across_the_junction_ends_the_same_approaches_with_and_without_the_line(self):
    # review, 2026-12-28: judged from the line's point, a car standing 10 to 12 m past the plan's ended a stop that would have been made
    plain = rest_without_a_line()
    def outcome(beyond, off):
      sim, cam, ss, _ = make(line=off is not None)
      cam.at = plain + off if off is not None else None
      for _ in range(900):
        d = 45.0 + beyond - sim.x
        sim.lead = (d, -sim.v) if d < 40.0 else None
        r = sim.step()
        if r['state'] == State.HOLD:
          return "hold"
        if r['state'] in (State.RAMP_OUT, State.IDLE) and any(q['state'] == State.APPROACH for q in sim.records):
          return r['reason']
      return None
    seen = set()
    for beyond in (6.0, 8.0, 9.5, 10.7, 11.3, 12.0, 14.0):       # its own limit is at 10
      want = outcome(beyond, None)
      seen.add(want)
      for off in (-4.0, -1.5, 1.6, 3.0):
        self.assertEqual(outcome(beyond, off), want, (beyond, off))
    self.assertGreater(len(seen), 1)                    # both kinds were among them

  def test_every_other_rule_reads_the_plans_own_target(self):
    src = open(SS.__file__).read()
    self.assertEqual(sorted(set(re.findall(r"def (\w+)\((?:(?!\n  def ).)*?_line_at", src, re.S))),
                     ["__init__", "_aim_at_line", "_confirm", "_end", "_law", "_law_target", "fill"])

  def test_with_the_switch_off_the_message_changes_nothing_at_all(self):
    runs = []
    for at in (None, 41.0):
      sim, cam, ss, _ = make(line=False)
      cam.at = at
      runs.append([(r['out_a'], r['out_stop'], r['state'], r['x'] if 'x' in r else sim.x) for r in sim.run(300)])
      self.assertFalse(filled(ss).lineUsed or filled(ss).lineEnabled)
    self.assertEqual(*runs)

  def test_with_the_switch_on_and_no_line_it_is_today(self):
    out = []
    for line in (False, True):
      sim, *_ = make(line=line)
      out.append([(r['out_a'], r['out_stop'], r['state']) for r in sim.run(300)])
    self.assertEqual(*out)

  def test_messages_that_say_nothing(self):
    plain = rest_without_a_line()
    def rest(**kw):
      sim, cam, ss, _ = make()
      cam.at = plain - 3.0
      for k, v in kw.items():
        setattr(cam, k, v)
      stopped(sim)
      self.assertFalse(ss._faulted, kw)
      return sim.x
    for kw in ({'line_state': 0}, {'line_state': 1}, {'line_state': 3}, {'line_state': 4}, {'looks': 1}, {'age_ns': 600_000_000}, {'missing_line': True},
               {'wrong': float('nan')}, {'wrong': float('inf')}, {'wrong': "x"}, {'wrong': C.SIGN_LINE_FAR_M + 3.0}):
      self.assertAlmostEqual(rest(**kw), plain, delta=0.02, msg=kw)
    self.assertAlmostEqual(rest(), plain - 3.0, delta=0.2)

  def test_a_single_reading_is_not_enough(self):
    plain = rest_without_a_line()
    sim, cam, ss, _ = make()
    for i in range(600):
      cam.at = plain - 3.0 if i % C.SIGN_LINE_FRAMES else None      # one frame in four without it
      if sim.step()['state'] == State.HOLD:
        break
    self.assertAlmostEqual(sim.x, plain, delta=0.02)


class TestWithTheOtherSwitches(unittest.TestCase):
  def test_the_turn_mode_keeps_the_line_and_makes_no_pull_back(self):
    plain = rest_without_a_line(v0=9.0, stop_at=58.0)
    sim, cam, ss, _ = make(turn=True, v0=9.0, stop_at=58.0)
    cam.at = plain - 1.0
    sim.run_until(lambda r: filled(ss).lineUsed)
    turn_begins(sim, cam, direction=LEFT)
    stopped(sim)
    self.assertAlmostEqual(sim.x, plain - 1.0, delta=0.2)

  def test_a_line_first_seen_in_the_turn_mode_is_taken_too(self):
    plain = rest_without_a_line(v0=9.0, stop_at=58.0)
    sim, cam, ss, _ = make(turn=True, v0=9.0, stop_at=58.0)
    sim.run_until(lambda r: r['state'] == State.APPROACH and r['entries'])
    turn_begins(sim, cam)
    sim.run(5)
    cam.at = plain - 1.0
    stopped(sim)
    self.assertAlmostEqual(sim.x, plain - 1.0, delta=0.2)

  def test_after_the_turn_mode_its_pull_back_no_longer_widens_the_limit(self):
    plain = rest_without_a_line(v0=9.0, stop_at=58.0)
    sim, cam, ss, _ = make(turn=True, v0=9.0, stop_at=58.0)
    cam.at = plain + 1.9
    sim.run_until(lambda r: r['state'] == State.APPROACH and ss._tracker.target - sim.x < 30.0)
    turn_begins(sim, cam)
    sim.run_until(lambda r: ss._tracker.target - sim.x < 14.0)
    self.assertGreater(ss._turn_pull_m, 0.5)
    cam.turn, sim.plan_override, sim.a_model_override = 0, None, None
    sim.stop_at -= 2.0
    for _ in range(400):
      r = sim.step()
      if r['state'] == State.APPROACH and not ss._turn_kept and ss._line_at is not None:
        self.assertLessEqual(ss._line_at, ss._tracker.target + C.SIGN_LINE_FWD_M + 1e-6)
      if r['state'] in (State.HOLD, State.IDLE):
        break
    self.assertLess(sim.x, plain + C.SIGN_LINE_FWD_M + 0.3)

  def test_the_stop_after_a_car_ahead_left_does_not_use_it(self):
    rests = []
    for at in (None, 5.0):
      sim, cam, ss, _ = make(queue=True, v0=0.0, stop_at=None)
      sim.checker = NS(check=lambda rec: None)             # as TestQueue: the creep has its own slew
      sim.lead, sim.mpc_accel, sim.model_stop_override = (4.0, 0.0), -0.5, True
      sim.run(40)
      cam.at = at
      sim.lead, sim.mpc_accel, sim.model_stop_override = (16.0, 4.0), 1.2, False
      stopped(sim)
      self.assertTrue(filled(ss).queue and not filled(ss).lineUsed)
      rests.append(sim.x)
    self.assertEqual(*rests)


class TestOneStopPerSign(unittest.TestCase):
  """HL-FIX(sign-rearm)"""

  def _left(self, how, report_m, second_m=None, new_report_at=None, gone_m=30.0):
    """held at the sign, tapped off, then `how` 1.5 m on; the plan shows a slow point second_m on. True when it was taken as a stop."""
    sim, cam, ss, _ = make(line=False)
    stopped(sim)
    sim.run(20)
    x0 = sim.x
    sim.stop_at = x0 + (second_m or 40.0)
    sim.gas = True
    sim.run(8)
    sim.gas = False
    done = False
    while sim.x - x0 < gone_m:
      d = sim.x - x0
      cam.cam = d < report_m or (new_report_at is not None and d >= new_report_at)
      if d > 1.5 and not done:
        done = True
        if how == 'brake':
          sim.brake = True
          sim.run(3)
          sim.brake = False
        elif how == 'cancel':
          sim.long_active = sim.enabled = False
          sim.run(3)
          sim.long_active = sim.enabled = True
      sim.v = max(sim.v, 3.5) if d > 1.5 else max(sim.v, 1.0)         # the driver rolls on
      if sim.step()['state'] in (State.APPROACH, State.FINAL, State.HOLD) and d > 1.6:
        return round(d, 1)
    return False

  def test_the_same_sign_is_not_taken_again(self):
    for how in ('brake', 'cancel', 'none'):
      for report in (5.0, 10.0, 16.0):
        self.assertFalse(self._left(how, report), (how, report))

  def test_the_next_sign_is(self):
    # a railway stop and the junction after it (logged: the first report ended 2 m on, the next began 3 m on, that sign 25 m on)
    for begins in (3.0, 5.0, 12.0):
      got = self._left('brake', 2.0, second_m=25.0, new_report_at=begins)
      self.assertTrue(got and got < C.SIGN_SAME_END_M - 1.0, (begins, got))          # by its own report, not by the distance
    # one report that never ends: believed again after SIGN_SAME_END_M
    got = self._left('brake', 99.0, second_m=45.0, gone_m=40.0)
    self.assertTrue(got and got >= C.SIGN_SAME_END_M, got)

  def test_a_stop_the_driver_finished_counts_too(self):
    sim, cam, ss, _ = make(line=False)
    sim.run_until(lambda r: r['state'] == State.FINAL)
    sim.brake = True
    sim.step()
    self.assertAlmostEqual(ss._taken_s, ss._s, delta=0.5)

  def test_switched_off_it_forgets(self):
    sim, cam, ss, p = make(line=False)
    stopped(sim)
    sim.gas = True
    sim.run(3)
    sim.gas = False
    self.assertIsNotNone(ss._taken_s)
    p.d["ToyotaStopSignStop"] = False
    sim.run(200)
    self.assertIsNone(ss._taken_s)


class TestPins(unittest.TestCase):
  def _read(self, *path):
    with open(os.path.join(OPENPILOT, *path)) as f:
      return f.read()

  def test_the_two_programs_agree_on_the_numbers(self):
    self.assertEqual(SS.LINE_STATE_LINE, line_track.LINE)
    self.assertEqual(SS.LINE_STATE_LINE, custom.StopLineSP.LineState.schema.enumerants["line"])
    self.assertEqual(C.SIGN_LINE_GAP_M, line_track.GAP_M)

  def test_the_planner_gets_the_message_and_never_waits_for_it(self):
    src = self._read("selfdrive", "controls", "plannerd.py")
    self.assertEqual(src.count('"stopLineSP"]'), 1)          # the ignore list (alive, frequency, valid)
    self.assertEqual(src.count("'stopLineSP']"), 1)          # the subscription
    self.assertNotIn("stopLineSP", self._read("selfdrive", "selfdrived", "selfdrived.py"))

  def test_the_settings_exist_and_ship_off(self):
    keys = self._read("common", "params_keys.h")
    self.assertEqual(keys.count('{"ToyotaStopSignStopLine", {PERSISTENT | BACKUP, BOOL, "0"}},'), 1)
    self.assertEqual(keys.count('{"ToyotaStopSignStopLineFt", {PERSISTENT | BACKUP, INT, "%d"}},' % C.SIGN_LINE_FT_DEFAULT), 1)

  def test_the_rows_state_the_numbers_in_force(self):
    items = {i["key"]: i for i in json.loads(self._read("sunnypilot", "sunnylink", "settings_ui.json"))["vehicle_settings"]["toyota"]["items"]}
    row, ft = items["ToyotaStopSignStopLine"], items["ToyotaStopSignStopLineFt"]
    self.assertEqual(row["enablement"], [{"type": "param", "key": "ToyotaStopSignStop", "equals": True}])
    self.assertIn(f"never aims more than {C.SIGN_LINE_FWD_M / C.FT_TO_M:.0f} ft past openpilot's own point", row["description"])
    self.assertTrue(row["description"].endswith("Default off."))
    self.assertEqual((ft["min"], ft["max"], ft["step"], ft["unit"]), (C.SIGN_LINE_FT_MIN, C.SIGN_LINE_FT_MAX, 1, "ft"))
    self.assertEqual(ft["enablement"], [{"type": "any", "conditions": [{"type": "param", "key": k, "equals": True}   # HL-FEAT(light-line)
                                                                       for k in ("ToyotaStopSignStopLine", "RedLightStopLine")]}])
    self.assertTrue(ft["description"].endswith(f"Default {C.SIGN_LINE_FT_DEFAULT} ft."))


if __name__ == "__main__":
  unittest.main()
