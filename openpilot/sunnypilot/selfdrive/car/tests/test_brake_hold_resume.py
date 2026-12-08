"""
HL-FEAT(brake-hold): openpilot's side of the Toyota standstill brake hold (brake_hold_resume.py), the event table entries
and ordinals, the car-start structs, and LongControl's start at stopAccel.

A small selfdrived stand-in runs the real hook (through CarSpecificEventsSP), the real Events and the real StateMachine,
with selfdrived's own pedalPressed rule and a scripted panda that revokes on a brake press and grants on the hold exit,
reporting at 10 Hz like pandad. unittest.TestCase with setUp only (runs under the on-device shim too); no Params writes:
CarSpecificEventsSP gets a fake params object.
"""
import importlib
import sys
import types
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

try:  # on-device / CI the compiled libparams_c exists; locally, stub params before importing
  from openpilot.common.params import Params  # noqa: F401
except (ImportError, OSError):  # OSError: ctypes dlopen of libparams_c fails on an unbuilt tree
  def _stub_native(name):
    mod = types.ModuleType(name)
    mod.__getattr__ = lambda attr: type(attr, (), {"__init__": lambda self, *a, **k: None})
    sys.modules[name] = mod
    return mod

  params_stub = _stub_native("openpilot.common.params")
  params_stub.Params = type("Params", (), {"get": lambda *a, **k: None, "get_bool": lambda *a, **k: False})
  params_stub.UnknownKeyName = type("UnknownKeyName", (Exception,), {})
  _stub_native("msgq.ipc_pyx")
  _stub_native("msgq._ipc")

from opendbc.car import structs
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP
from openpilot.cereal import custom, log
from openpilot.common.hardware import HARDWARE
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.selfdrive.car import brake_hold_resume as bhr
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
State = log.SelfdriveState.OpenpilotState
AudibleAlert = log.SelfdriveState.AudibleAlert
GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel
HOLD_FLAGS = ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES
SEC = int(1 / DT_CTRL)


class FakeParams:
  def get_bool(self, key):
    return False


class FakeSM:
  def __init__(self):
    self.frame = 0
    self.recv_frame = {'pandaStates': 0}
    self.data = {'pandaStates': []}

  def __getitem__(self, key):
    return self.data[key]


class Panda:
  """controls_allowed the way the panda moves it here: revoked on a brake press, granted on the hold exit (or by the
  test), reported every 10 frames with `latency` frames of delay."""

  def __init__(self, allowed=True, latency=3, model=SafetyModel.toyota):
    self.allowed = allowed
    self.latency = latency
    self.model = model
    self.inflight: list[tuple[int, bool]] = []


class Drive:
  def __init__(self, flags_sp=HOLD_FLAGS, panda: Panda | None = None):
    CP = structs.CarParams(brand="toyota", openpilotLongitudinalControl=True)
    CP_SP = structs.CarParamsSP(flags=int(flags_sp))
    self.ces = CarSpecificEventsSP(CP, CP_SP, params=FakeParams())
    self.sm = FakeSM()
    self.sd = NS(enabled=False, disengage_on_accelerator=False, events_prev=[], sm=self.sm)
    self.ces.attach_selfdrived(self.sd)
    self.hook = self.ces.brake_hold
    self.state_machine = StateMachine()
    self.panda = panda or Panda()

    self.cs = structs.CarState()
    self.cs.gearShifter = GearShifter.drive
    self.cs.cruiseState.enabled = True
    self.cs.cruiseState.available = True
    self.cs_sp = NS(brakeHoldExitGrant=False, leftBlindspotApproaching=False, rightBlindspotApproaching=False)
    self.grant_frames = 0
    self.extra_events: list[int] = []
    self.cs_prev = NS(brakePressed=False, cruise=True)
    self.log: list[dict] = []

  # --- one selfdrived frame ---------------------------------------------------------------------------------------
  def step(self, **cs):
    for k, v in cs.items():
      if k == "pcm":
        self.cs.cruiseState.standstill = v == 7
        self.cs.cruiseState.enabled = v != 0
      else:
        setattr(self.cs, k, v)
    self.sm.frame += 1
    f = self.sm.frame

    # pandad at 10 Hz, delivered `latency` frames after the sample
    if f % 10 == 0:
      self.panda.inflight.append((f + self.panda.latency, self.panda.allowed))
    for item in [i for i in self.panda.inflight if i[0] <= f]:
      self.panda.inflight.remove(item)
      self.sm.data['pandaStates'] = [NS(safetyModel=self.panda.model, controlsAllowed=item[1])]
      self.sm.recv_frame['pandaStates'] = f

    # carstate publishes the grant for 10 updates, withdrawn by a brake press
    if self.cs.brakePressed:
      self.grant_frames = 0
    self.cs_sp.brakeHoldExitGrant = self.grant_frames > 0
    self.grant_frames = max(self.grant_frames - 1, 0)

    events = Events()
    # car_events: the hybrid's resumeRequired, the gas override, the cruise edges, the standstill pre-enable
    if self.cs.cruiseState.standstill and not self.cs.brakePressed:
      events.add(EventName.resumeRequired)
    if self.cs.gasPressed:
      events.add(EventName.gasPressedOverride)
    if self.cs.brakePressed and self.cs.standstill:
      events.add(EventName.preEnableStandstill)
    if self.cs.cruiseState.enabled and not self.cs_prev.cruise:
      events.add(EventName.pcmEnable)
    if not self.cs.cruiseState.enabled and self.cs_prev.cruise:
      events.add(EventName.pcmDisable)
    for e in self.extra_events:
      events.add(e)

    events_sp = self.ces.update(self.cs, self.cs_sp, events)
    hook_pcm_enable = events.has(EventName.pcmEnable) and self.cs.cruiseState.enabled and self.cs_prev.cruise

    # selfdrived: disengage on the brake's rising edge, or the brake while moving
    if self.cs.brakePressed and (not self.cs_prev.brakePressed or not self.cs.standstill):
      events.add(EventName.pedalPressed)
    self.sd.enabled, _ = self.state_machine.update(events)
    self.sd.events_prev = events.names.copy()
    self.cs_prev = NS(brakePressed=self.cs.brakePressed, cruise=self.cs.cruiseState.enabled)

    rec = {"frame": f, "events": list(events.names), "sp": list(events_sp.names), "state": self.state_machine.state,
           "enabled": self.sd.enabled, "hook_pcm_enable": hook_pcm_enable, "recv": self.sm.recv_frame['pandaStates'],
           "standstill": self.cs.standstill}
    self.log.append(rec)
    return rec

  def run(self, n, **cs):
    return [self.step(**cs) for _ in range(n)]

  # --- scenario pieces --------------------------------------------------------------------------------------------
  def engaged_stop(self, seconds=3.0):
    """openpilot engages while moving, stops the car and holds it in PCM 8"""
    self.cs.cruiseState.enabled = False
    self.cs_prev.cruise = False
    self.step(vEgo=5.0, standstill=False, pcm=8)
    assert self.sd.enabled
    self.run(SEC, vEgo=1.0)
    self.run(int(seconds * SEC), vEgo=0.0, standstill=True, pcm=8)

  def brake_into_hold(self, hold_s=2.0):
    """the driver brakes: openpilot off, PCM 8 -> 11 -> 7, panda revokes; then the foot comes off"""
    self.panda.allowed = False
    self.step(brakePressed=True)
    self.run(3, pcm=11)
    self.run(50, pcm=7)
    self.run(int(hold_s * SEC), brakePressed=False, pcm=7)

  def exit_hold(self, gas=False, grant=True, panda_grants=True, grant_lag=0):
    """RES (gas=False) or the accelerator: the PCM leaves the hold, the panda and carstate grant"""
    if panda_grants:
      self.panda.allowed = True
    rec = self.step(pcm=11, gasPressed=gas)
    exit_frame = rec["frame"]
    if grant:
      self.grant_frames = 10
      if grant_lag:
        self.grant_frames = 0
        self.run(grant_lag, pcm=11, gasPressed=gas)
        self.grant_frames = 10
    return exit_frame

  def events_named(self, name, key="events"):
    return [r["frame"] for r in self.log if name in r[key]]


class HookTest(unittest.TestCase):
  def setUp(self):
    self.cloudlog = patch.object(bhr, "cloudlog").start()
    self.addCleanup(patch.stopall)

  def actions(self):
    return [c.kwargs.get("action") + (":" + c.kwargs["reason"] if "reason" in c.kwargs else "")
            for c in self.cloudlog.event.call_args_list]


class TestHandBack(HookTest):
  def test_accelerator_hand_back_engages_overriding_after_a_fresh_panda_report(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(5.0)
    self.assertFalse(d.sd.enabled)
    self.assertTrue(EventNameSP.brakeHoldWaiting in d.log[-1]["sp"])
    self.assertNotIn(EventName.resumeRequired, d.log[-1]["events"])
    exit_frame = d.exit_hold(gas=True)
    d.run(60, pcm=8, gasPressed=True)
    sent = [r for r in d.log if r["hook_pcm_enable"]]
    self.assertTrue(sent, "hand-back")
    first = sent[0]
    self.assertGreater(first["recv"], exit_frame, "confirmation newer than the grant")
    self.assertLessEqual(first["frame"] - exit_frame, bhr.WINDOW_FRAMES)
    self.assertEqual(State.overriding, d.state_machine.state, "pcmEnable + gasPressedOverride -> overriding")
    self.assertTrue("resumed" in self.actions())

  def test_res_hand_back_engages(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(5.0)
    d.exit_hold(gas=False)
    d.run(60, pcm=8)
    self.assertTrue(d.sd.enabled)
    self.assertEqual(State.enabled, d.state_machine.state)

  def test_resumed_cue_once_for_two_seconds(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(5.0)
    d.exit_hold(gas=False)
    d.run(5 * SEC, pcm=8)
    frames = d.events_named(EventNameSP.brakeHoldResumed, "sp")
    self.assertEqual(bhr.RESUMED_FRAMES, len(frames))
    self.assertEqual(frames, list(range(frames[0], frames[0] + len(frames))), "one contiguous cue")
    self.assertFalse([f for f in d.events_named(EventNameSP.brakeHoldWaiting, "sp") if f >= frames[0]])

  def test_grant_lagging_carstate_still_hands_back(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.exit_hold(gas=False, grant_lag=bhr.GRANT_WAIT_FRAMES - 3)
    d.run(60, pcm=8)
    self.assertTrue(d.sd.enabled)

  def test_second_stop_hands_back_again(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.exit_hold(gas=True)
    d.run(60, pcm=8, gasPressed=True)
    d.run(SEC, gasPressed=False, vEgo=3.0, standstill=False)
    d.run(3 * SEC, vEgo=0.0, standstill=True)
    self.assertTrue(d.sd.enabled)
    d.brake_into_hold(3.0)
    d.exit_hold(gas=False)
    d.run(60, pcm=8)
    self.assertTrue(d.sd.enabled)
    self.assertEqual(2, self.actions().count("resumed"))


class TestNoHandBack(HookTest):
  def assert_never_engaged_after_brake(self, d):
    brake_frame = next(r["frame"] for r in d.log if EventName.pedalPressed in r["events"])
    self.assertFalse(any(r["enabled"] for r in d.log if r["frame"] > brake_frame + 1))
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))

  def test_flag_off_is_inert(self):
    d = Drive(flags_sp=0)
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.exit_hold(gas=True)
    d.run(60, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)
    self.assertEqual([], [r for r in d.log if r["sp"]])
    self.assertTrue(EventName.resumeRequired in d.log[-70]["events"])
    self.assertEqual([], self.actions())

  def test_panda_never_confirms(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.exit_hold(gas=True, panda_grants=False)
    d.run(2 * SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)
    self.assertTrue("end:window_timeout" in self.actions())

  def test_panda_that_never_revoked_is_not_a_confirmation(self):
    # a stale or stuck 'allowed' (never seen false since the brake) must not count
    d = Drive()
    d.engaged_stop()
    d.step(brakePressed=True)  # the panda keeps reporting allowed
    d.run(3, pcm=11)
    d.run(50, pcm=7)
    d.run(2 * SEC, brakePressed=False, pcm=7)
    d.exit_hold(gas=True)
    d.run(2 * SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)
    self.assertTrue("end:window_timeout_no_panda_revoke" in self.actions())

  def test_brake_tap_after_the_grant_with_a_stale_true_report(self):
    # an 80 ms tap right after the exit: the panda revokes, but the report already in flight still says allowed
    d = Drive(panda=Panda(latency=9))
    d.engaged_stop()
    d.brake_into_hold(3.0)
    while (d.sm.frame + 1) % 10 != 9:  # exit just before pandad samples
      d.step()
    d.exit_hold(gas=False)
    d.step()  # pandad samples 'allowed' now, delivered 9 frames later
    d.panda.allowed = False
    d.run(8, brakePressed=True)
    d.run(2 * SEC, brakePressed=False, pcm=7)
    self.assert_never_engaged_after_brake(d)
    self.assertTrue("end:brake" in self.actions())

  def test_confirmation_must_be_newer_than_the_grant(self):
    # an 'allowed' report that arrived before the grant (here: the panda let go of its revoke early) is not the
    # panda's confirmation of this exit; with no newer report in the window, openpilot stays off
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.panda.allowed = True
    d.run(20, pcm=7)
    d.panda.inflight.clear()
    d.panda.latency = 10 ** 9
    d.exit_hold(gas=True)
    d.run(2 * SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)

  def test_all_silent_pandas(self):
    # the panda reported the revoke, then only silent pandas report (e.g. a panda reset): no confirmation
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.panda.model = SafetyModel.silent
    d.run(20, pcm=7)
    d.exit_hold(gas=True)
    d.run(2 * SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)

  def test_no_panda_reports(self):
    d = Drive()
    d.engaged_stop()
    d.sm.data['pandaStates'] = []
    d.panda.inflight.clear()
    d.panda.latency = 10 ** 9
    d.brake_into_hold(3.0)
    d.exit_hold(gas=True)
    d.run(2 * SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)

  def test_disengage_on_accelerator_switched_on_mid_drive(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.sd.disengage_on_accelerator = True
    d.run(10, pcm=7)
    self.assertNotIn(EventNameSP.brakeHoldWaiting, d.log[-1]["sp"])
    d.exit_hold(gas=True)
    d.run(2 * SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)
    self.assertTrue("end:disengage_on_accelerator" in self.actions())

  def test_no_entry_present_blocks_the_hand_back(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.extra_events = [EventName.tooDistracted]  # NO_ENTRY only
    d.exit_hold(gas=False)
    d.run(2 * SEC, pcm=8)
    self.assert_never_engaged_after_brake(d)
    self.assertTrue("no_entry" in self.actions())

  def test_exit_without_grant(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.exit_hold(gas=True, grant=False)
    d.run(SEC, pcm=8, gasPressed=True)
    self.assert_never_engaged_after_brake(d)
    self.assertTrue("end:exit_without_grant" in self.actions())

  def test_cruise_off_during_the_window(self):
    d = Drive(panda=Panda(latency=9))
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.exit_hold(gas=False)
    d.run(SEC, pcm=0)
    self.assert_never_engaged_after_brake(d)


class TestArming(HookTest):
  def test_not_armed_when_openpilot_was_already_off(self):
    # a door/belt/fault ended openpilot first; a later brake press in the hold must not arm the hand-back
    d = Drive()
    d.engaged_stop()
    d.extra_events = [EventName.controlsMismatch]  # IMMEDIATE_DISABLE
    d.run(3)
    d.extra_events = []
    d.run(10)
    self.assertFalse(d.sd.enabled)
    d.brake_into_hold(3.0)
    self.assertEqual([], d.events_named(EventNameSP.brakeHoldWaiting, "sp"))
    d.exit_hold(gas=True)
    d.run(SEC, pcm=8, gasPressed=True)
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))

  def test_not_armed_while_moving(self):
    d = Drive()
    d.engaged_stop()
    d.run(SEC, vEgo=0.3, standstill=False)
    d.panda.allowed = False
    d.step(brakePressed=True)
    d.run(SEC, vEgo=0.0, standstill=True, pcm=7)
    d.run(SEC, brakePressed=False, pcm=7)
    self.assertEqual([], d.events_named(EventNameSP.brakeHoldWaiting, "sp"))

  def test_disarms(self):
    cases = {"door": {"doorOpen": True}, "belt": {"seatbeltUnlatched": True}, "park brake": {"parkingBrake": True},
             "gear": {"gearShifter": GearShifter.park}, "cruise off": {"pcm": 0}}
    for name, change in cases.items():
      with self.subTest(name=name):
        d = Drive()
        d.engaged_stop()
        d.brake_into_hold(2.0)
        self.assertTrue(d.hook.armed)
        d.step(**change)
        self.assertFalse(d.hook.armed)
        d.run(10)
        self.assertNotIn(EventNameSP.brakeHoldWaiting, d.log[-1]["sp"])

  def test_disable_event_disarms(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(2.0)
    d.extra_events = [EventName.commIssue]  # SOFT_DISABLE + NO_ENTRY
    d.run(2)
    d.extra_events = []
    self.assertFalse(d.hook.armed)
    self.assertTrue("end:disable_event" in self.actions())

  def test_no_hold_entry_disarms(self):
    d = Drive()
    d.engaged_stop()
    d.panda.allowed = False
    d.step(brakePressed=True)
    d.run(bhr.HOLD_ENTRY_FRAMES + 5, brakePressed=False, pcm=8)  # the PCM never went to 7
    self.assertFalse(d.hook.armed)
    self.assertTrue("end:no_hold_entry" in self.actions())


class TestPressBrakeWarning(HookTest):
  def warn_frames(self, d):
    return (d.events_named(EventNameSP.brakeHoldPressBrake, "sp"), d.events_named(EventNameSP.brakeHoldPressBrakeNow, "sp"))

  def test_anchor_is_the_first_standstill_frame_and_it_escalates(self):
    d = Drive()
    d.engaged_stop(seconds=100.0)  # openpilot held the stop 100 s before the brake
    stop_frame = d.hook.standstill_frame
    self.assertEqual(next(r["frame"] for r in d.log if r["standstill"]), stop_frame)
    d.brake_into_hold(1.0)
    d.run(int(70 * SEC), pcm=7)
    press, now = self.warn_frames(d)
    self.assertEqual(stop_frame + bhr.PRESS_BRAKE_FRAMES, press[0], "150 s from the first standstill frame")
    self.assertEqual(stop_frame + bhr.PRESS_BRAKE_NOW_FRAMES, now[0], "165 s: escalated")
    self.assertTrue(all(f < now[0] for f in press), "one level at a time")
    self.assertNotIn(EventNameSP.brakeHoldWaiting, d.log[-1]["sp"])

  def test_silent_with_the_brake_back_on_after_a_release(self):
    d = Drive()
    d.engaged_stop(seconds=10.0)
    d.brake_into_hold(1.0)
    d.run(int(150 * SEC), pcm=7)
    self.assertTrue(EventNameSP.brakeHoldPressBrake in d.log[-1]["sp"])
    d.run(SEC, brakePressed=True, pcm=7)
    self.assertNotIn(EventNameSP.brakeHoldPressBrake, d.log[-1]["sp"])
    self.assertNotIn(EventNameSP.brakeHoldPressBrakeNow, d.log[-1]["sp"])
    self.assertTrue(EventNameSP.brakeHoldWaiting in d.log[-1]["sp"])
    d.run(SEC, brakePressed=False, pcm=7)
    self.assertTrue(EventNameSP.brakeHoldPressBrake in d.log[-1]["sp"], "back as soon as the foot comes off")

  def test_ends_on_hand_back(self):
    d = Drive()
    d.engaged_stop(seconds=10.0)
    d.brake_into_hold(1.0)
    d.run(int(160 * SEC), pcm=7)
    self.assertTrue(EventNameSP.brakeHoldPressBrakeNow in d.log[-1]["sp"])
    d.exit_hold(gas=False)
    d.run(60, pcm=8)
    self.assertTrue(d.sd.enabled)
    tail = d.log[-50:]
    self.assertFalse(any(EventNameSP.brakeHoldPressBrakeNow in r["sp"] or EventNameSP.brakeHoldPressBrake in r["sp"] for r in tail))

  def test_creep_keeps_the_anchor_real_movement_resets_it(self):
    d = Drive()
    d.engaged_stop(seconds=5.0)
    anchor = d.hook.standstill_frame
    d.run(10, vEgo=0.2, standstill=False)
    d.run(10, vEgo=0.0, standstill=True)
    self.assertEqual(anchor, d.hook.standstill_frame)
    d.run(10, vEgo=2.0, standstill=False)
    self.assertIsNone(d.hook.standstill_frame)
    d.step(vEgo=0.0, standstill=True)
    self.assertEqual(d.sm.frame, d.hook.standstill_frame)


class TestTimings(unittest.TestCase):
  def test_owner_facing_numbers(self):
    self.assertEqual(int(150 / DT_CTRL), bhr.PRESS_BRAKE_FRAMES)       # D2: 2:30 from the first standstill frame
    self.assertEqual(int(165 / DT_CTRL), bhr.PRESS_BRAKE_NOW_FRAMES)
    self.assertEqual(int(0.5 / DT_CTRL), bhr.WINDOW_FRAMES)            # C2: 0.5 s re-engage window
    self.assertEqual(int(2.0 / DT_CTRL), bhr.RESUMED_FRAMES)
    self.assertLess(bhr.GRANT_WAIT_FRAMES, 10 + 10)                    # inside carstate's 10-update grant publish


class TestEventsAndSchema(unittest.TestCase):
  def test_ordinals(self):
    names = {"brakeHoldWaiting": 29, "brakeHoldResumed": 30, "brakeHoldPressBrake": 31, "brakeHoldPressBrakeNow": 32}
    for name, value in names.items():
      self.assertEqual(value, int(getattr(EventNameSP, name)))
      self.assertEqual(name, ev_sp.EVENT_NAME_SP[value])
    self.assertEqual(3, custom.CarStateSP.schema.fields['brakeHoldExitGrant'].proto.ordinal.explicit)

  def test_entries_are_permanent_only_and_never_block(self):
    for name in ("brakeHoldWaiting", "brakeHoldResumed", "brakeHoldPressBrake", "brakeHoldPressBrakeNow"):
      entry = ev_sp.EVENTS_SP[getattr(EventNameSP, name)]
      self.assertEqual({ET.PERMANENT}, set(entry), name)
    sounds = {n: int(ev_sp.EVENTS_SP[getattr(EventNameSP, n)][ET.PERMANENT].audible_alert)
              for n in ("brakeHoldWaiting", "brakeHoldResumed", "brakeHoldPressBrake", "brakeHoldPressBrakeNow")}
    self.assertEqual({"brakeHoldWaiting": int(AudibleAlert.none), "brakeHoldResumed": int(AudibleAlert.none),
                      "brakeHoldPressBrake": int(AudibleAlert.promptRepeat),
                      "brakeHoldPressBrakeNow": int(AudibleAlert.warningSoft)}, sounds)

  def test_alerts_render_in_the_disabled_state(self):
    events = ev_sp.EventsSP()
    for name in ("brakeHoldWaiting", "brakeHoldResumed", "brakeHoldPressBrake", "brakeHoldPressBrakeNow"):
      events.add(getattr(EventNameSP, name))
    alerts = events.create_alerts([ET.PERMANENT])
    self.assertEqual(4, len(alerts))

  def test_mici_strings(self):
    with patch.object(HARDWARE, "get_device_type", return_value="mici"):
      mod = importlib.reload(ev_sp)
    try:
      t = {n: mod.EVENTS_SP[getattr(EventNameSP, n)][ET.PERMANENT]
           for n in ("brakeHoldWaiting", "brakeHoldResumed", "brakeHoldPressBrake", "brakeHoldPressBrakeNow")}
      self.assertEqual(("Holding: Resume or Gas", ""), (t["brakeHoldWaiting"].alert_text_1, t["brakeHoldWaiting"].alert_text_2))
      self.assertEqual("openpilot resumed", t["brakeHoldResumed"].alert_text_1)
      self.assertEqual(("Press Brake", "Hold may end soon"), (t["brakeHoldPressBrake"].alert_text_1, t["brakeHoldPressBrake"].alert_text_2))
      self.assertEqual(("Press Brake Now", "Car may creep"),
                       (t["brakeHoldPressBrakeNow"].alert_text_1, t["brakeHoldPressBrakeNow"].alert_text_2))
    finally:
      importlib.reload(ev_sp)

  def test_car_params_sp_with_both_flags_converts(self):
    CP_SP = structs.CarParamsSP()
    CP_SP.flags = int(HOLD_FLAGS)
    CP_SP.safetyParam = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES
    msg = convert_to_capnp(CP_SP)
    self.assertEqual(0x6000, msg.safetyParam)
    self.assertEqual(2 ** 20 | 2 ** 21, msg.flags)

  def test_car_state_sp_with_the_grant_converts(self):
    CS_SP = structs.CarStateSP()
    CS_SP.brakeHoldExitGrant = True
    self.assertTrue(convert_to_capnp(CS_SP).brakeHoldExitGrant)


class TestLongControlStart(unittest.TestCase):
  def make(self, flags_sp):
    CP = structs.CarParams(brand="toyota", openpilotLongitudinalControl=True)
    CP.stopAccel = -2.5
    CP.longitudinalTuning.kiBP = [0.]
    CP.longitudinalTuning.kiV = [0.]
    return LongControl(CP, structs.CarParamsSP(flags=int(flags_sp)))

  def cs(self, standstill):
    return NS(brakePressed=False, cruiseState=NS(standstill=False), standstill=standstill, vEgo=0.0, aEgo=0.0)

  def first_outputs(self, flags_sp, standstill, n=3):
    lc = self.make(flags_sp)
    lc.update(False, self.cs(standstill), 0.0, True, (-3.5, 2.0))
    out = [lc.update(True, self.cs(standstill), 0.0, True, (-3.5, 2.0)) for _ in range(n)]
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)
    return out

  def test_engage_at_standstill_starts_at_stop_accel(self):
    self.assertEqual([-2.5, -2.5, -2.5], self.first_outputs(HOLD_FLAGS, standstill=True))

  def test_flag_off_keeps_the_ramp(self):
    out = self.first_outputs(0, standstill=True)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_moving_keeps_the_ramp(self):
    out = self.first_outputs(HOLD_FLAGS, standstill=False)
    self.assertAlmostEqual(-DT_CTRL, out[0])


if __name__ == "__main__":
  unittest.main()
