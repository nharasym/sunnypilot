"""
HL-FEAT(light-line): a red-light stop that would end past the painted line ends before it (RedLightStopLine). Closed loop with the car
of the Stop Assist tests, its model braking as the real one does at lights (strongest request 1.7 to 1.8 m/s^2, 2026-12; LATE: a model that
leaves it to the last metres). Fake params only; no
pytest fixtures (the on-device unittest shim imports this module too).
"""
import json
import os
import re
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import light_line as LL
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.light_line import LightLine, Reason, State
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import FakeEvents, Sim, make_sm, plan_cruise, plan_stop, quiet_faults, \
  stock_candidates

HERE = os.path.dirname(os.path.abspath(__file__))
OPENPILOT = os.path.abspath(os.path.join(HERE, *[os.pardir] * 6))
LINE = 2
LATE = 0.8


class Params:
  def __init__(self, on=True, ft=1):
    self.d = {"RedLightStopLine": on, "ToyotaStopSignStopLineFt": ft}
    self.reads = []

  def get_bool(self, key, block=False):
    self.reads.append(key)
    return bool(self.d[key])

  def get(self, key, block=False, return_default=False):
    self.reads.append(key)
    return self.d[key]


class Cam:
  """Puts stopLineSP into the Sim's sm. at: where the car comes to rest at the set distance of 1 ft (road metres), None: no line."""

  def __init__(self, ll):
    self.ll, self.sim = ll, None
    self.at = None
    self.seen_from = 22.0            # the finder holds a line from about here
    self.line_state, self.looks, self.age_ns = LINE, 3, 20_000_000

  def __getattr__(self, name):
    return getattr(self.__dict__['ll'], name)

  def update(self, sm, cands):
    seen = self.at is not None and self.at - self.sim.x <= self.seen_from
    sm['stopLineSP'] = NS(lineState=self.line_state if seen else 0, lineLooks=self.looks if seen else 0,
                          wouldStopIn=self.at - self.sim.x + self.sim.v * self.age_ns / 1e9 if seen else 0.0)
    sm.logMonoTime['stopLineSP'] = sm.logMonoTime['modelV2'] - self.age_ns
    return self.ll.update(sm, cands)


def make(on=True, ft=1, **kw):
  p = Params(on, ft)
  ll = LightLine(NS(openpilotLongitudinalControl=True), FakeEvents(), p)
  cam = Cam(ll)
  sim = cam.sim = Sim(cam, **dict(dict(v0=11.0, stop_at=55.0, model_scale=1.0), **kw))
  return sim, cam, ll, p


def run(sim, n=500):
  return [(r['out_a'], r['out_stop'], r['x'], r['v']) for r in sim.run(n)]


def first_difference(a, b):
  """None when two runs are the same. Not assertEqual: its report on two long lists of floats takes minutes."""
  return next(((i, x, y) for i, (x, y) in enumerate(zip(a, b, strict=True)) if x != y), None)


def rest_alone(**kw):
  sim, *_ = make(on=False, **kw)
  sim.run(500)
  assert sim.v == 0.0
  return sim.x


def filled(ll):
  m = custom.LongitudinalPlanSP.new_message()
  ll.fill(m.lightLine)
  return m.lightLine


class TestItStopsBeforeTheLine(unittest.TestCase):
  def test_a_stop_that_would_end_past_the_line_ends_at_it(self):
    for v0, stop_at in ((8.0, 40.0), (11.0, 55.0), (15.0, 85.0)):
      alone = rest_alone(v0=v0, stop_at=stop_at)
      for past in (0.5, 1.0, 2.0):
        sim, cam, ll, _ = make(v0=v0, stop_at=stop_at)
        cam.at = alone - past
        if stop_at - cam.at > C.LIGHT_LINE_BACK_M - 0.3:
          continue
        sim.run_until(lambda r: r['state'] == State.HOLD, 700)
        if v0 < 15.0 or past < 2.0:
          self.assertAlmostEqual(sim.x, cam.at, delta=0.3, msg=(v0, past))
        else:                                # seen 20 m out at 21 mph the line is too near for SIGN_LINE_NEED: as near as comfort allows
          self.assertLess(sim.x, alone - 0.5, (v0, past))
        self.assertTrue(filled(ll).acted and filled(ll).lineTaken, (v0, past))

  def test_the_setting_moves_the_stop(self):
    alone, got = rest_alone(), {}
    for ft in (0, 1, 3):
      sim, cam, *_ = make(ft=ft)
      cam.at = alone - 0.6
      sim.run_until(lambda r: r['state'] == State.HOLD, 700)
      got[ft] = sim.x
    self.assertAlmostEqual(got[0] - got[1], C.FT_TO_M, delta=0.15)
    self.assertAlmostEqual(got[1] - got[3], 2 * C.FT_TO_M, delta=0.15)

  def test_never_a_hard_stop_however_late_the_line_is_seen(self):
    for v0, stop_at, scale in ((v, s, k) for v, s in ((8.0, 40.0), (11.0, 55.0), (15.0, 85.0)) for k in (1.0, LATE)):
      base, *_ = make(on=False, v0=v0, stop_at=stop_at, model_scale=scale)
      base.run(500)
      limit = C.SIGN_MAX_NEED + 0.25
      for seen in (22.0, 14.0, 10.0, 8.0):
        for off in (-2.9, -1.5, 0.0, 1.0):
          sim, cam, *_ = make(v0=v0, stop_at=stop_at, model_scale=scale)
          cam.at, cam.seen_from = stop_at + off, seen
          sim.run(500)
          ours = [r['entries'][0][0] for r in sim.records if r['entries']]
          self.assertGreaterEqual(min(ours, default=0.0), -limit, (v0, scale, seen, off))
          self.assertLessEqual(sim.x, base.x + 0.05, (v0, scale, seen, off))      # and never farther on than without it


  def test_a_line_seen_too_late_for_a_gentle_stop_is_left_alone(self):
    sim, *_ = make(on=False, v0=13.0, stop_at=55.0)
    want = run(sim)
    sim, cam, ll, _ = make(v0=13.0, stop_at=55.0)
    cam.at, cam.seen_from = 53.0, 7.0
    self.assertIsNone(first_difference(run(sim), want))


  def test_it_never_starts_at_walking_pace(self):
    sim, cam, ll, _ = make()
    cam.at = 54.0
    cam.line_state = 1                       # no line until the car is nearly there
    sim.run_until(lambda r: sim.v < C.LOW_V_GO)
    cam.line_state = LINE
    sim.run(200)
    self.assertFalse(any(r['entries'] for r in sim.records))


class TestItOnlyAddsBraking(unittest.TestCase):
  def test_a_stop_that_is_short_of_the_line_is_exactly_openpilots_own(self):
    alone = rest_alone()
    sim, *_ = make(on=False)
    want = run(sim)
    for off in (0.6, 1.5, 3.0, 6.0, None):
      sim, cam, ll, _ = make()
      cam.at = None if off is None else alone + off
      self.assertIsNone(first_difference(run(sim), want), off)
      self.assertFalse(any(r['entries'] for r in sim.records), off)

  def test_a_line_that_cannot_be_ours_changes_nothing(self):
    sim, *_ = make(on=False)
    want = run(sim)
    for change in (dict(at=55.0 - C.LIGHT_LINE_BACK_M - 0.6), dict(line_state=1), dict(line_state=3), dict(looks=1), dict(age_ns=700_000_000)):
      sim, cam, *_ = make()
      cam.at = 54.0
      for k, v in change.items():
        setattr(cam, k, v)
      self.assertIsNone(first_difference(run(sim), want), change)

  def test_a_line_alone_never_brakes(self):
    for stop_at in (None, 400.0):        # no stop planned, or one far beyond
      sim, cam, ll, _ = make(stop_at=stop_at)
      cam.at = 40.0
      sim.a_model_override = 0.0
      sim.run(200)
      self.assertFalse(any(r['entries'] for r in sim.records))

  def test_a_car_ahead_keeps_the_stop(self):
    sim, cam, ll, _ = make()
    cam.at = 54.0
    for _ in range(150):
      sim.lead = (53.0 - sim.x, -sim.v)         # standing at the light
      sim.step()
    self.assertFalse(any(r['entries'] for r in sim.records))

  def test_switched_off_it_reads_nothing(self):
    ll = LightLine(NS(openpilotLongitudinalControl=True), FakeEvents(), Params(False))
    self.assertEqual([ll.update(None, None) for _ in range(5)], [[]] * 5)       # sm None: a read would fault
    self.assertEqual(ll.state, State.OFF)
    ll = LightLine(NS(openpilotLongitudinalControl=False), FakeEvents(), Params(True))
    self.assertEqual(ll.update(None, None), [])


class TestGreen(unittest.TestCase):
  def test_green_before_it_acted_is_openpilots_go(self):
    for t in (20, 40, 60, 70):
      def drive(on, t=t):
        sim, cam, *_ = make(on=on)
        cam.at = 54.0
        sim.run(t)
        acted = any(r['entries'] for r in sim.records)
        sim.green = True
        return acted, run(sim, 100)
      acted, got = drive(True)
      if not acted:
        self.assertIsNone(first_difference(got, drive(False)[1]), t)

  def test_green_while_it_brakes_lets_go_within_a_second(self):
    sim, cam, ll, _ = make()
    cam.at = rest_alone() - 1.0
    sim.run_until(lambda r: filled(ll).acted and sim.v > 2.0)
    sim.green = True
    sim.run(20)
    self.assertFalse(sim.records[-1]['entries'])
    self.assertEqual(ll.reason, Reason.GREEN)

  def test_held_until_green_and_then_it_goes(self):
    sim, cam, ll, _ = make()
    cam.at = rest_alone() - 1.0
    sim.run_until(lambda r: r['state'] == State.HOLD, 700)
    at = sim.x
    sim.run(200)
    self.assertEqual(sim.x, at)
    # the model asks to roll up to its own point: no go
    sim.plan_override, sim.a_model_override, sim.model_stop_override = plan_stop(0.3, 2.0), 0.3, False
    sim.run(60)
    self.assertEqual(sim.x, at)
    sim.plan_override = sim.a_model_override = sim.model_stop_override = None
    sim.green = True
    sim.run(40)
    self.assertGreater(sim.x, at)
    self.assertEqual(ll.reason, Reason.GREEN)

  def test_a_stop_it_did_not_make_is_not_held(self):
    sim, cam, ll, _ = make()
    cam.at = rest_alone() + 1.5
    sim.run(500)
    self.assertEqual(sim.v, 0.0)
    self.assertFalse(filled(ll).active)
    self.assertNotEqual(ll.state, State.HOLD)


class TestTheDriverAndFaults(unittest.TestCase):
  def _braking(self):
    sim, cam, ll, p = make()
    cam.at = rest_alone() - 1.0
    sim.run_until(lambda r: filled(ll).acted and sim.v > 2.0)
    return sim, cam, ll, p

  def test_the_pedals_and_a_disengage_end_it_at_once(self):
    for what in ("gas", "brake", "long_active", "enabled"):
      sim, _, ll, _ = self._braking()
      setattr(sim, what, what in ("gas", "brake"))
      self.assertEqual(sim.step()['entries'], [], what)
      self.assertFalse(filled(ll).acted, what)

  def test_a_tap_before_it_acted_does_not_give_the_light_away(self):
    sim, cam, ll, _ = make()
    cam.at = rest_alone() - 1.0
    sim.run(15)
    sim.gas = True
    sim.run(3)
    sim.gas = False
    sim.run_until(lambda r: r['state'] == State.HOLD, 700)
    self.assertAlmostEqual(sim.x, cam.at, delta=0.3)

  def test_switching_it_off_while_it_brakes_eases_out_and_while_it_holds_keeps_the_stop(self):
    sim, _, ll, p = self._braking()
    p.d["RedLightStopLine"] = False
    sim.run(100)
    self.assertFalse(sim.records[-1]['entries'])
    sim, cam, ll, p = make()
    cam.at = rest_alone() - 1.0
    sim.run_until(lambda r: r['state'] == State.HOLD, 700)
    p.d["RedLightStopLine"] = False
    sim.run(100)
    self.assertTrue(sim.records[-1]['entries'])

  def test_an_error_turns_it_off_says_so_and_changes_nothing_else(self):
    ll = LightLine(NS(openpilotLongitudinalControl=True), FakeEvents(), Params())
    with quiet_faults() as log:
      self.assertEqual(ll.update({}, stock_candidates(10.0, -1.0, False)), [])
      self.assertEqual(log.exceptions, 1)
      x, v = plan_cruise(10.0)
      self.assertEqual(ll.update(make_sm(10 ** 9, 10.0, x, v, 0.0, False), stock_candidates(10.0, 0.0, False)), [])
    self.assertEqual(ll.events_sp.events, [int(custom.OnroadEventSP.EventName.lightLine)])
    self.assertEqual(str(filled(ll).state), "faulted")

  def test_a_finder_that_dies_leaves_the_stop_as_it_was(self):
    sim, cam, *_ = make()
    sim.run(1)
    inner = cam.ll.update
    cam.update = lambda sm, c: inner(sm, c)          # no stopLineSP in sm at all
    sim.run(500)
    self.assertEqual(sim.x, rest_alone())


class TestWiring(unittest.TestCase):
  def _read(self, *path):
    with open(os.path.join(OPENPILOT, *path)) as f:
      return f.read()

  def test_the_planner_asks_it_last_and_logs_it(self):
    src = self._read("selfdrive", "controls", "lib", "longitudinal_planner.py")
    order = [src.index(f"candidates += self.{n}.update(sm, candidates)") for n in ("stop_assist", "stop_sign", "light_line")]
    self.assertEqual(order, sorted(order))
    self.assertLess(order[-1], src.index("output_a_target, self.mpc.source, _ = min(candidates"))
    sp = self._read("sunnypilot", "selfdrive", "controls", "lib", "longitudinal_planner.py")
    self.assertEqual(sp.count("self.light_line = LightLine(CP, self.events_sp)"), 1)
    self.assertEqual(sp.count("self.light_line.fill(longitudinalPlanSP.lightLine)"), 1)

  def test_every_end_of_the_law_is_gated(self):
    src = open(LL.__file__).read()
    for name in ("_law", "_hold", "_ramp_out", "_release"):
      body = re.search(r"  def %s\(.*?(?=\n  def |\Z)" % name, src, re.S).group(0)
      self.assertIn("self._acted", body, name)

  def test_the_alert_exists(self):
    from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
    self.assertIn(int(custom.OnroadEventSP.EventName.lightLine), EVENTS_SP)

  def test_the_switch_ships_off_and_its_row_states_the_numbers(self):
    self.assertEqual(self._read("common", "params_keys.h").count('{"RedLightStopLine", {PERSISTENT | BACKUP, BOOL, "0"}},'), 1)
    items = {i["key"]: i for i in json.loads(self._read("sunnypilot", "sunnylink", "settings_ui.json"))["vehicle_settings"]["toyota"]["items"]}
    row = items["RedLightStopLine"]
    self.assertIn(f"more than {C.LIGHT_LINE_BACK_M / C.FT_TO_M:.0f} ft before openpilot's own stop point", row["description"])
    self.assertTrue(row["description"].endswith("Default off."))
    self.assertNotIn("StopAssistLights", json.dumps(row["enablement"]))


if __name__ == "__main__":
  unittest.main()
