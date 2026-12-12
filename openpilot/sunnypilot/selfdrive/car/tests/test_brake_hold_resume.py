"""
HL-FEAT(brake-hold): openpilot's side of the Toyota standstill brake hold (brake_hold_resume.py), the event table entries
and ordinals, the car-start structs, and LongControl's start at stopAccel.
HL-FIX(standstill-resnap): LongControl's snap back to stopAccel after a short go at a standstill, also on the wire.

A small selfdrived stand-in runs the real hook (through CarSpecificEventsSP), the real Events and the real StateMachine,
with selfdrived's own pedalPressed rule and a scripted panda that revokes on a brake press and grants on the hold exit,
reporting at 10 Hz like pandad. Its log can be replayed through the real Toyota CarController (car_controller_replay),
with selfdrived's carControl and brakeHoldReady arriving 1-3 frames late, to see the cancel the car would send.
unittest.TestCase with setUp only (runs under the on-device shim too); no Params writes: CarSpecificEventsSP gets a fake
params object.
"""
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
    mod.__getattr__ = lambda attr: type(attr, (), {"__init__": lambda self, *a, **k: None})  # ty: ignore[invalid-assignment]
    sys.modules[name] = mod
    return mod

  params_stub = _stub_native("openpilot.common.params")
  params_stub.Params = type("Params", (), {"get": lambda *a, **k: None, "get_bool": lambda *a, **k: False})
  params_stub.UnknownKeyName = type("UnknownKeyName", (Exception,), {})
  _stub_native("msgq.ipc_pyx")
  _stub_native("msgq._ipc")

from opendbc.car import structs
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import CRUISE_CANCEL_DELAY_FRAMES
from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_WAIT_FRAMES
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.selfdrive.car import brake_hold_resume as bhr
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.controls import controlsd_ext
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
State = log.SelfdriveState.OpenpilotState
AudibleAlert = log.SelfdriveState.AudibleAlert
GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel
HOLD_FLAGS = ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES
BRAKE_HOLD_EVENTS = ("brakeHoldWaiting", "brakeHoldResumed", "brakeHoldPressBrake", "brakeHoldPressBrakeNow", "brakeHoldUnavailable")
SEC = int(1 / DT_CTRL)
CAR = "TOYOTA_HIGHLANDER_TSS2"
ACC_CONTROL_ADDR = 0x343  # CANCEL_REQ = data[3] & 0x01
LKAS_HUD_ADDR = 0x412     # TWO_BEEPS = data[1] bit 4
LAGS = (1, 2, 3)          # selfdrived frame -> carControl / carControlSP in card: 1-3 frames
GRANT_LAG_MAX = 16        # the panda's latest RES grant: 5 PCM_CRUISE frames (<= 33 ms) after the exit, in 10 ms updates


def toyota_cp(extra_safety_param=0):
  """the capnp CarParams selfdrived passes to alert callbacks"""
  CP = car.CarParams.new_message(brand="toyota", openpilotLongitudinalControl=True)
  cfg = CP.init("safetyConfigs", 1)
  cfg[0].safetyModel = SafetyModel.toyota
  cfg[0].safetyParam = 73 | int(extra_safety_param)
  return CP


def alert(name, CP=None):
  """the PERMANENT alert of an EVENTS_SP entry, through its callback if it has one"""
  a = ev_sp.EVENTS_SP[name][ET.PERMANENT]
  if isinstance(a, ev_sp.Alert):
    return a
  return a(CP if CP is not None else toyota_cp(), None, None, False, 0, None)  # ty: ignore[invalid-argument-type]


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
    self.ces = CarSpecificEventsSP(CP, CP_SP, params=FakeParams())  # ty: ignore[invalid-argument-type]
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
    self.pcm = 0
    self.extra_events: list[int] = []  # added before the hook (car, DM, startup events)
    self.late_events: list[int] = []   # added after it (process, comm and other checks)
    self.cs_prev = NS(brakePressed=False, cruise=True)
    self.log: list[dict] = []

  # --- one selfdrived frame ---------------------------------------------------------------------------------------
  def step(self, **cs):
    for k, v in cs.items():
      if k == "pcm":
        self.pcm = v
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
    grant_new = self.grant_frames == 10  # carstate's raw grant was on the previous update (carStateSP trails carState)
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
    for e in self.late_events:
      events.add(e)
    self.sd.enabled, _ = self.state_machine.update(events)
    self.sd.events_prev = events.names.copy()
    self.cs_prev = NS(brakePressed=self.cs.brakePressed, cruise=self.cs.cruiseState.enabled)

    rec = {"frame": f, "events": list(events.names), "sp": list(events_sp.names), "state": self.state_machine.state,
           "enabled": self.sd.enabled, "hook_pcm_enable": hook_pcm_enable, "recv": self.sm.recv_frame['pandaStates'],
           "standstill": self.cs.standstill, "ready": self.hook.published_ready(f), "pcm": self.pcm,
           "brake": self.cs.brakePressed, "gas": self.cs.gasPressed, "cruise": self.cs.cruiseState.enabled, "grant_new": grant_new}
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

  def index(self, frame):
    return next(i for i, r in enumerate(self.log) if r["frame"] == frame)


def car_controller_replay(log, lag, car_name=CAR):
  """card's side of a stand-in drive: the real Toyota CarController (hybrid, both hold flags) gets each frame's CarState
  and carstate's raw grant (one update before carStateSP shows it), with carControl (enabled, cancel request) and
  carControlSP.brakeHoldReady from selfdrived `lag` frames earlier. Returns, per frame, whether it sent CANCEL_REQ or
  TWO_BEEPS."""
  CarInterface = interfaces[car_name]
  fingerprint = {i: {} for i in range(7)}
  CP = CarInterface.get_params(car_name, fingerprint, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
  CP_SP.flags |= int(HOLD_FLAGS)
  CI = CarInterface(CP, CP_SP)
  assert CI.CC.brake_hold
  CI.update([])
  out = CI.CS.out
  out.gearShifter = GearShifter.drive
  CC_SP = structs.CarControlSP()
  fired = []
  for i, r in enumerate(log):
    src = log[i - lag] if i >= lag else None
    enabled = bool(src and src["enabled"])
    CC_SP.brakeHoldReady = bool(src and src["ready"])
    CI.CS.pcm_acc_status = r["pcm"]
    out.cruiseState.enabled = r["cruise"]
    out.brakePressed = r["brake"]
    out.gasPressed = r["gas"]
    out.standstill = r["standstill"]
    CI.CS.brake_hold_grant = i + 1 < len(log) and log[i + 1]["grant_new"]
    CC = structs.CarControl()
    CC.enabled = enabled
    CC.cruiseControl.cancel = r["cruise"] and not enabled  # controlsd
    _, msgs = CI.apply(CC.as_reader(), CC_SP, i * 10_000_000)
    fired.append(any((a == ACC_CONTROL_ADDR and d[3] & 0x01) or (a == LKAS_HUD_ADDR and d[1] & 0x10) for a, d, _ in msgs))
  return fired


class HookTest(unittest.TestCase):
  def setUp(self):
    self.cloudlog = patch.object(bhr, "cloudlog").start()
    self.addCleanup(patch.stopall)

  def actions(self):
    return [c.kwargs.get("action") + (":" + c.kwargs["reason"] if "reason" in c.kwargs else "")
            for c in self.cloudlog.event.call_args_list]

  def first_cancels(self, d, start_frame=0):
    """per lag: the first frame (selfdrived numbering) at or after start_frame with CANCEL_REQ or TWO_BEEPS, else None"""
    out = {}
    for lag in LAGS:
      fired = car_controller_replay(d.log, lag)
      out[lag] = next((r["frame"] for r, f in zip(d.log, fired, strict=True) if f and r["frame"] >= start_frame), None)
    return out

  def stand_down_frame(self, d, after):
    """the first frame after `after` on which the hook stopped publishing ready"""
    return next(r["frame"] for r in d.log if r["frame"] > after and not r["ready"])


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
    assert stop_frame is not None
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


class TestReady(HookTest):
  """selfdriveStateSP.brakeHoldReady: armed, or the hand-back window open with nothing blocking the engage"""

  def test_ready_from_the_arming_press_to_the_hand_back(self):
    d = Drive()
    d.engaged_stop()
    self.assertFalse(any(r["ready"] for r in d.log))
    d.brake_into_hold(2.0)
    arm = next(r["frame"] for r in d.log if r["ready"])
    self.assertEqual(next(r["frame"] for r in d.log if r["brake"]), arm, "ready on the arming press")
    exit_frame = d.exit_hold(gas=False)
    d.run(60, pcm=8)
    self.assertTrue(d.sd.enabled)
    down = self.stand_down_frame(d, arm)
    self.assertGreater(down, exit_frame)
    self.assertTrue(d.log[d.index(down) - 1]["enabled"], "ready ends the frame after openpilot is back")
    self.assertTrue(all(r["ready"] for r in d.log if arm <= r["frame"] < down))
    self.assertFalse(any(r["ready"] for r in d.log if r["frame"] >= down))

  def test_flag_off_and_not_armed_never_ready(self):
    d = Drive(flags_sp=0)
    d.engaged_stop()
    d.brake_into_hold(2.0)
    self.assertFalse(any(r["ready"] for r in d.log))
    d = Drive()
    d.engaged_stop()
    d.extra_events = [EventName.controlsMismatch]
    d.run(3)
    d.extra_events = []
    d.brake_into_hold(2.0)
    self.assertFalse(any(r["ready"] for r in d.log))

  def test_a_frame_the_hook_skips_reads_not_ready(self):
    # selfdrived runs the car events (and this hook) only with valid CAN: a skipped frame publishes not ready
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(1.0)
    self.assertTrue(d.hook.published_ready(d.sm.frame))
    self.assertFalse(d.hook.published_ready(d.sm.frame + 1))

  def test_disarm_reasons_end_ready_the_same_frame(self):
    cases = {"door": {"doorOpen": True}, "belt": {"seatbeltUnlatched": True}, "gear": {"gearShifter": GearShifter.park},
             "cruise off": {"pcm": 0}}
    for name, change in cases.items():
      with self.subTest(name=name):
        d = Drive()
        d.engaged_stop()
        d.brake_into_hold(2.0)
        self.assertTrue(d.log[-1]["ready"])
        self.assertFalse(d.step(**change)["ready"])


class TestCarControllerAgrees(HookTest):
  """the stand-in's log replayed through the real Toyota car controller, selfdrived -> card 1-3 frames late: the cancel
  the car would send. 'Today's cancel' is CRUISE_CANCEL_DELAY_FRAMES after the car controller stops holding it back."""

  def sit_in_hold(self, d, seconds=3.0):
    d.engaged_stop()
    d.brake_into_hold(seconds)  # the foot off for > 1.5 s: the car controller's brake gate is open

  def test_hand_back_never_cancels_with_a_late_grant(self):
    # REVIEW FIXES item 1: the RES grant can come after the exit frame (0x361's pending path). Every alignment of the exit
    # with pandad's 10 Hz sample, 90 ms report latency: openpilot can be back well after exit + 20 frames (the race the
    # first car controller lost, 0.2 s budget); the grace must cover all of it
    latest = {}
    for gas in (False, True):
      for grant_lag in (0, 1, 2, 13, GRANT_LAG_MAX):
        for offset in range(10):
          with self.subTest(gas=gas, grant_lag=grant_lag, offset=offset):
            d = Drive(panda=Panda(latency=9))
            self.sit_in_hold(d)
            while (d.sm.frame + 1) % 10 != offset:
              d.step(pcm=7)
            x = d.exit_hold(gas=gas, grant_lag=grant_lag)
            d.run(2 * SEC, pcm=8, gasPressed=gas)
            self.assertTrue(d.sd.enabled)
            back = next(r["frame"] for r in d.log if r["frame"] > x and r["enabled"]) - x
            latest[grant_lag] = max(latest.get(grant_lag, 0), back)
            self.assertEqual(dict.fromkeys(LAGS), self.first_cancels(d))
    self.assertGreater(latest[13], CRUISE_CANCEL_DELAY_FRAMES + 3, "the scenario reaches past the old 0.2 s budget")

  def test_hold_never_cancels(self):
    d = Drive()
    self.sit_in_hold(d)
    d.run(60 * SEC, pcm=7)
    self.assertEqual(dict.fromkeys(LAGS), self.first_cancels(d))

  def test_exit_without_grant_cancels_on_r73s_frame(self):
    d = Drive()
    self.sit_in_hold(d)
    x = d.exit_hold(gas=True, grant=False)
    d.run(SEC, pcm=8, gasPressed=True)
    self.assertEqual(dict.fromkeys(LAGS, x + CRUISE_CANCEL_DELAY_FRAMES), self.first_cancels(d))

  def assert_todays_cancel(self, d, down):
    self.assertEqual({lag: down + lag + CRUISE_CANCEL_DELAY_FRAMES for lag in LAGS}, self.first_cancels(d))

  def test_one_frame_comm_issue_mid_hold(self):
    d = Drive()
    self.sit_in_hold(d)
    d.late_events = [EventName.commIssue]  # SOFT_DISABLE + NO_ENTRY, added after the hook like selfdrived's
    c = d.step(pcm=7)["frame"]
    d.late_events = []
    d.run(2 * SEC, pcm=7)
    self.assertTrue("end:disable_event" in self.actions())
    down = self.stand_down_frame(d, c - 1)
    self.assertEqual(c + 1, down, "seen in the last frame's events")
    self.assertNotIn(EventNameSP.brakeHoldWaiting, d.log[-1]["sp"])
    self.assert_todays_cancel(d, down)

  def test_disengage_on_accelerator_switched_on_mid_hold(self):
    d = Drive()
    self.sit_in_hold(d)
    d.sd.disengage_on_accelerator = True
    s = d.step(pcm=7)["frame"]
    d.run(SEC, pcm=7)
    self.assertEqual(s, self.stand_down_frame(d, s - 1))
    self.assert_todays_cancel(d, s)

  def test_no_entry_at_the_exit(self):
    # e.g. driver monitoring's lockout: the hold goes on, but the exit gets no grace. FINAL ROUND N1: the hook stands down
    # on the exit frame, so a grant arriving later (RES pending path) can no longer restart the grace: the cancel counts from
    # the exit as r73's does. Only a grant that reaches card before the stand-down does (within the selfdrived -> card lag
    # of the exit: the gas path, RES before the exit) still holds it back until then: exit + 20 + lag
    for gas in (False, True):
      for grant_lag in (0, 1, 5, 13, GRANT_LAG_MAX):
        with self.subTest(gas=gas, grant_lag=grant_lag):
          self.cloudlog.reset_mock()
          d = Drive()
          self.sit_in_hold(d)
          d.extra_events = [EventName.tooDistracted]
          d.run(10, pcm=7)
          self.assertTrue(d.log[-1]["ready"], "armed: the hold itself is not cut short")
          x = d.exit_hold(gas=gas, grant_lag=grant_lag)
          d.run(2 * SEC, pcm=8, gasPressed=gas)
          self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))
          self.assertTrue("end:no_entry_at_exit" in self.actions())
          self.assertEqual(x, self.stand_down_frame(d, x - 1), "on the exit frame")
          expected = {lag: x + CRUISE_CANCEL_DELAY_FRAMES + (lag if grant_lag < lag else 0) for lag in LAGS}
          self.assertEqual(expected, self.first_cancels(d))

  def test_no_entry_after_the_exit_before_a_late_grant(self):
    # the NO_ENTRY shows up while the hook waits for a RES grant: stand down then, the cancel still counts from the exit
    d = Drive()
    self.sit_in_hold(d)
    x = d.exit_hold(gas=False, grant=False)
    d.run(4, pcm=8)
    self.assertTrue(d.log[-1]["ready"], "waiting for the grant")
    d.extra_events = [EventName.tooDistracted]
    n = d.step(pcm=8)["frame"]
    d.run(7, pcm=8)
    d.grant_frames = 10  # carstate grants 12 updates after the exit (carStateSP shows it at 13)
    d.run(2 * SEC, pcm=8)
    self.assertTrue(any(r["grant_new"] for r in d.log if r["frame"] > n))
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))
    self.assertTrue("end:no_entry_at_exit" in self.actions())
    self.assertEqual(n, self.stand_down_frame(d, x))
    self.assertEqual(dict.fromkeys(LAGS, x + CRUISE_CANCEL_DELAY_FRAMES), self.first_cancels(d))

  def test_no_entry_arriving_with_the_grant(self):
    # a NO_ENTRY added before the hook on the very frame the grant shows: no window at all, same-frame stand-down
    d = Drive()
    self.sit_in_hold(d)
    x = d.exit_hold(gas=False)
    d.extra_events = [EventName.tooDistracted]
    rec = d.step(pcm=8)
    d.extra_events = []
    d.run(SEC, pcm=8)
    self.assertEqual(x + 1, rec["frame"])
    self.assertFalse(rec["ready"])
    self.assertTrue("end:no_entry_at_grant" in self.actions())
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))
    self.assert_todays_cancel(d, x + 1)

  def test_no_entry_inside_the_window(self):
    d = Drive(panda=Panda(latency=9))
    self.sit_in_hold(d)
    while (d.sm.frame + 1) % 10 != 1:  # exit just after pandad samples: the confirmation is ~18 frames out
      d.step(pcm=7)
    x = d.exit_hold(gas=False)
    d.run(3, pcm=8)
    d.extra_events = [EventName.tooDistracted]
    n = d.step(pcm=8)["frame"]
    d.extra_events = []
    d.run(2 * SEC, pcm=8)
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))
    self.assertTrue("end:no_entry" in self.actions())
    self.assertEqual(n, self.stand_down_frame(d, x))
    self.assert_todays_cancel(d, n)


class TestCues(HookTest):
  def test_unavailable_in_place_of_waiting_while_a_no_entry_blocks(self):
    # FINAL ROUND N2: the hold goes on, but RES or the accelerator would only resume the PCM briefly before the cancel
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(1.0)
    self.assertTrue(EventNameSP.brakeHoldWaiting in d.log[-1]["sp"])
    self.assertNotIn(EventNameSP.brakeHoldUnavailable, d.log[-1]["sp"])
    d.extra_events = [EventName.tooDistracted]
    d.run(5, pcm=7)
    self.assertEqual([EventNameSP.brakeHoldUnavailable], d.log[-1]["sp"])
    self.assertNotIn(EventName.resumeRequired, d.log[-1]["events"])
    self.assertTrue(d.hook.armed)
    d.extra_events = []
    d.run(2, pcm=7)
    self.assertEqual([EventNameSP.brakeHoldWaiting], d.log[-1]["sp"])
    d.late_events = [EventName.selfdriveInitializing]  # NO_ENTRY only, added after the hook: swapped from the next frame
    d.run(2, pcm=7)
    d.late_events = []
    self.assertEqual([EventNameSP.brakeHoldUnavailable], d.log[-1]["sp"])
    self.assertTrue(d.hook.armed)

  def test_unavailable_changes_nothing_but_the_cue(self):
    # a persistent NO_ENTRY through a 30 s hold: armed and ready every frame (the car controller keeps the hold), the
    # cue every frame, nothing else; the exit then stands down as before (no pcmEnable), and no NO_ENTRY in the entry
    self.assertNotIn(ET.NO_ENTRY, ev_sp.EVENTS_SP[EventNameSP.brakeHoldUnavailable])
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.extra_events = [EventName.tooDistracted]
    start = d.sm.frame + 1
    d.run(30 * SEC, pcm=7)
    hold = [r for r in d.log if r["frame"] >= start]
    self.assertTrue(all(r["ready"] for r in hold))
    self.assertTrue(all(r["sp"] == [EventNameSP.brakeHoldUnavailable] for r in hold))
    self.assertEqual(dict.fromkeys(LAGS), self.first_cancels(d))
    x = d.exit_hold(gas=False)
    d.run(SEC, pcm=8)
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))
    self.assertTrue("end:no_entry_at_exit" in self.actions())
    self.assertFalse([r for r in d.log if r["frame"] >= x and EventNameSP.brakeHoldUnavailable in r["sp"]])

  def test_press_brake_warnings_take_its_place(self):
    d = Drive()
    d.engaged_stop(seconds=10.0)
    d.brake_into_hold(1.0)
    d.extra_events = [EventName.tooDistracted]
    d.run(int(145 * SEC), pcm=7)
    self.assertEqual([EventNameSP.brakeHoldPressBrake], d.log[-1]["sp"])
    d.run(int(20 * SEC), pcm=7)
    self.assertEqual([EventNameSP.brakeHoldPressBrakeNow], d.log[-1]["sp"])

  def test_never_without_a_blocking_no_entry(self):
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(2.0)
    d.run(20, brakePressed=True, pcm=7)  # a re-press: pedalPressed is not blocking
    d.run(SEC, brakePressed=False, pcm=7)
    d.exit_hold(gas=True)
    d.run(60, pcm=8, gasPressed=True)
    self.assertTrue(d.sd.enabled)
    self.assertEqual([], d.events_named(EventNameSP.brakeHoldUnavailable, "sp"))

  def test_pedal_pressed_never_hides_or_blocks(self):
    # the brake press that started the hold, and any re-press, is a NO_ENTRY event: never counted as blocking
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(1.0)
    repress = d.run(20, brakePressed=True, pcm=7)
    self.assertTrue(EventName.pedalPressed in repress[0]["events"])
    self.assertTrue(all(EventNameSP.brakeHoldWaiting in r["sp"] for r in repress))
    self.assertEqual([], self.hook_blocking(d))

  def hook_blocking(self, d):
    return d.hook._blocking_no_entry({EventName.pedalPressed, EventName.preEnableStandstill, EventName.resumeRequired})

  def test_press_brake_warning_when_not_armed(self):
    # belt and braces: whenever the PCM holds with openpilot off and the brake up, e.g. openpilot ended by a fault at the
    # stop (the car controller then cancels; if the hold went on all the same, the warnings still come)
    d = Drive()
    d.engaged_stop(seconds=10.0)
    stop = d.hook.standstill_frame
    assert stop is not None
    d.extra_events = [EventName.controlsMismatch]
    d.run(3)
    d.extra_events = []
    d.brake_into_hold(1.0)
    self.assertFalse(d.hook.armed)
    d.run(int(160 * SEC), pcm=7)
    self.assertEqual(stop + bhr.PRESS_BRAKE_FRAMES, d.events_named(EventNameSP.brakeHoldPressBrake, "sp")[0])
    self.assertEqual(stop + bhr.PRESS_BRAKE_NOW_FRAMES, d.events_named(EventNameSP.brakeHoldPressBrakeNow, "sp")[0])
    self.assertEqual([], d.events_named(EventNameSP.brakeHoldWaiting, "sp"))

  def test_press_brake_warning_with_disengage_on_accelerator(self):
    d = Drive()
    d.sd.disengage_on_accelerator = True
    d.engaged_stop(seconds=10.0)
    stop = d.hook.standstill_frame
    assert stop is not None
    d.brake_into_hold(1.0)
    d.run(int(145 * SEC), pcm=7)
    self.assertEqual(stop + bhr.PRESS_BRAKE_FRAMES, d.events_named(EventNameSP.brakeHoldPressBrake, "sp")[0])
    self.assertFalse(any(r["ready"] for r in d.log))
    self.assertEqual([], d.events_named(EventNameSP.brakeHoldWaiting, "sp"))


class TestLastFrame(HookTest):
  def last_window_frame(self, d):
    d.engaged_stop()
    d.brake_into_hold(3.0)
    d.panda.latency = 10 ** 9  # no panda report until the test delivers one
    d.panda.inflight.clear()
    d.exit_hold(gas=False)
    while d.hook.window != 1:
      d.step(pcm=8)
    self.assertFalse(any(r["hook_pcm_enable"] for r in d.log))
    d.panda.inflight.append((d.sm.frame + 1, True))  # the panda's report lands on the window's last frame

  def test_hand_back_on_the_window_last_frame(self):
    # REVIEW FIXES item 6 (openpilot #4): the cue and the log line must not be lost
    d = Drive()
    self.last_window_frame(d)
    rec = d.step(pcm=8)
    self.assertTrue(rec["hook_pcm_enable"] and rec["enabled"])
    d.run(3 * SEC, pcm=8)
    self.assertTrue(d.sd.enabled)
    self.assertTrue("resumed" in self.actions())
    self.assertFalse([a for a in self.actions() if a.startswith("end:window_timeout")])
    self.assertEqual(bhr.RESUMED_FRAMES, len(d.events_named(EventNameSP.brakeHoldResumed, "sp")))
    self.assertEqual(dict.fromkeys(LAGS), self.first_cancels(d))

  def test_refused_on_the_last_frame_ends_the_next_frame(self):
    d = Drive()
    self.last_window_frame(d)
    with patch.object(d.state_machine, "update", return_value=(False, False)):  # refused: openpilot stays off
      rec = d.step(pcm=8)
    self.assertTrue(rec["hook_pcm_enable"])
    nxt = d.step(pcm=8)
    self.assertFalse(nxt["ready"])
    d.run(SEC, pcm=8)
    self.assertEqual(1, sum(r["hook_pcm_enable"] for r in d.log), "no second pcmEnable")
    self.assertEqual("end:window_timeout", self.actions()[-1])
    self.assertFalse(d.sd.enabled)


class TestBrakeRepress(HookTest):
  """REVIEW FIXES item 3: the logs (25 holds, 303 s) show 3 re-presses inside a hold, the PCM stays in 7 through each,
  and never a 7 -> x -> 7 bounce. A re-press keeps the hand-back armed; the hand-back after it works either way."""

  def test_repress_then_hand_back(self):
    for gas in (False, True):
      for press_s in (0.14, 1.63, 11.04):  # the logged re-press lengths
        with self.subTest(gas=gas, press_s=press_s):
          self.cloudlog.reset_mock()
          d = Drive()
          d.engaged_stop()
          d.brake_into_hold(2.0)
          d.run(int(press_s * SEC), brakePressed=True, pcm=7)
          d.run(2 * SEC, brakePressed=False, pcm=7)
          self.assertTrue(d.hook.armed)
          self.assertTrue(EventNameSP.brakeHoldWaiting in d.log[-1]["sp"])
          d.exit_hold(gas=gas)
          d.run(60, pcm=8, gasPressed=gas)
          self.assertTrue(d.sd.enabled)
          self.assertEqual(1, self.actions().count("armed"), "the re-press does not re-arm")
          self.assertEqual(dict.fromkeys(LAGS), self.first_cancels(d))

  def test_repress_right_before_the_exit(self):
    # foot off 0.3 s before RES: the grant needs the brake up at the exit, the panda's revoke from the re-press is
    # answered by its fresh grant
    d = Drive()
    d.engaged_stop()
    d.brake_into_hold(2.0)
    d.run(50, brakePressed=True, pcm=7)
    d.run(30, brakePressed=False, pcm=7)
    d.exit_hold(gas=False)
    d.run(60, pcm=8)
    self.assertTrue(d.sd.enabled)
    self.assertEqual(dict.fromkeys(LAGS), self.first_cancels(d))


class TestTimings(unittest.TestCase):
  def test_owner_facing_numbers(self):
    self.assertEqual(int(150 / DT_CTRL), bhr.PRESS_BRAKE_FRAMES)       # D2: 2:30 from the first standstill frame
    self.assertEqual(int(165 / DT_CTRL), bhr.PRESS_BRAKE_NOW_FRAMES)
    self.assertEqual(int(0.5 / DT_CTRL), bhr.WINDOW_FRAMES)            # C2: 0.5 s re-engage window
    self.assertEqual(int(2.0 / DT_CTRL), bhr.RESUMED_FRAMES)
    self.assertEqual(BRAKE_HOLD_GRANT_WAIT_FRAMES, bhr.GRANT_WAIT_FRAMES)  # the car controller waits as long
    self.assertLess(bhr.GRANT_WAIT_FRAMES, bhr.WINDOW_FRAMES)


class TestEventsAndSchema(unittest.TestCase):
  def test_ordinals(self):
    names = {"brakeHoldWaiting": 29, "brakeHoldResumed": 30, "brakeHoldPressBrake": 31, "brakeHoldPressBrakeNow": 32,
             "brakeHoldUnavailable": 33}
    for name, value in names.items():
      self.assertEqual(value, int(getattr(EventNameSP, name)))
      self.assertEqual(name, ev_sp.EVENT_NAME_SP[value])
    self.assertEqual(3, custom.CarStateSP.schema.fields['brakeHoldExitGrant'].proto.ordinal.explicit)
    self.assertEqual(4, custom.SelfdriveStateSP.schema.fields['brakeHoldReady'].proto.ordinal.explicit)
    self.assertEqual(5, custom.CarControlSP.schema.fields['brakeHoldReady'].proto.ordinal.explicit)

  def test_entries_are_permanent_only_and_never_block(self):
    for name in BRAKE_HOLD_EVENTS:
      entry = ev_sp.EVENTS_SP[getattr(EventNameSP, name)]
      self.assertEqual({ET.PERMANENT}, set(entry), name)
    sounds = {n: int(alert(getattr(EventNameSP, n)).audible_alert) for n in BRAKE_HOLD_EVENTS}
    self.assertEqual({"brakeHoldWaiting": int(AudibleAlert.none), "brakeHoldResumed": int(AudibleAlert.none),
                      "brakeHoldPressBrake": int(AudibleAlert.promptRepeat),
                      "brakeHoldPressBrakeNow": int(AudibleAlert.warningSoft),
                      "brakeHoldUnavailable": int(AudibleAlert.none)}, sounds)
    self.assertEqual(alert(EventNameSP.brakeHoldWaiting).priority, alert(EventNameSP.brakeHoldUnavailable).priority)

  def test_alerts_render_in_the_disabled_state(self):
    # through selfdrived's create_alerts with its callback arguments (the waiting cue is a callback)
    events = ev_sp.EventsSP()
    for name in BRAKE_HOLD_EVENTS:
      events.add(getattr(EventNameSP, name))
    alerts = events.create_alerts([ET.PERMANENT], [toyota_cp(), None, None, False, 0, None])
    self.assertEqual(len(BRAKE_HOLD_EVENTS), len(alerts))

  def test_mici_strings(self):
    # no module reload (it would leave other test modules holding a stale EVENTS_SP): the tables are keyed by IS_MICI
    t = ev_sp.BRAKE_HOLD_TEXT[True]
    self.assertEqual(("Holding: Resume or Gas",), t["waiting"])
    self.assertEqual(("Holding: Press Gas",), t["waiting_gas"])
    self.assertEqual(("Holding: drive manually",), t["unavailable"])
    self.assertEqual(("Holding: openpilot unavailable, drive manually",), ev_sp.BRAKE_HOLD_TEXT[False]["unavailable"])
    self.assertEqual(("Press Brake", "Hold may end soon"), t["press"])
    self.assertEqual(("Press Brake Now", "Car may creep"), t["press_now"])
    self.assertEqual(set(t), set(ev_sp.BRAKE_HOLD_TEXT[False]))
    # the static entries use this device's table, the waiting callback picks it at call time
    for key, name in (("press", "brakeHoldPressBrake"), ("press_now", "brakeHoldPressBrakeNow")):
      a = alert(getattr(EventNameSP, name))
      self.assertEqual(ev_sp.BRAKE_HOLD_TEXT[ev_sp.IS_MICI][key], (a.alert_text_1, a.alert_text_2))
    a = alert(EventNameSP.brakeHoldUnavailable)
    self.assertEqual((ev_sp.BRAKE_HOLD_TEXT[ev_sp.IS_MICI]["unavailable"][0], ""), (a.alert_text_1, a.alert_text_2))
    for mici in (True, False):
      with patch.object(ev_sp, "IS_MICI", mici):
        a = alert(EventNameSP.brakeHoldWaiting)
      self.assertEqual((ev_sp.BRAKE_HOLD_TEXT[mici]["waiting"][0], ""), (a.alert_text_1, a.alert_text_2))
    self.assertEqual("openpilot resumed", alert(EventNameSP.brakeHoldResumed).alert_text_1)

  def test_waiting_cue_without_the_res_hand_back_never_says_resume(self):
    # angle-control (LTA) cars get the accelerator path only (no STANDSTILL_BRAKE_HOLD_RES): the cue must not offer RES
    for mici in (True, False):
      with patch.object(ev_sp, "IS_MICI", mici):
        res = alert(EventNameSP.brakeHoldWaiting, toyota_cp())
        gas_only = alert(EventNameSP.brakeHoldWaiting, toyota_cp(ToyotaSafetyFlags.LTA))
        empty = alert(EventNameSP.brakeHoldWaiting, car.CarParams.new_message())
      self.assertTrue("Resume" in res.alert_text_1)
      self.assertEqual(ev_sp.BRAKE_HOLD_TEXT[mici]["waiting_gas"][0], gas_only.alert_text_1)
      self.assertNotIn("resume", gas_only.alert_text_1.lower())
      self.assertEqual(res.alert_text_1, empty.alert_text_1, "no safety config: the helper must not raise")

  def test_events_sp_is_never_reloaded(self):
    # the reload in an earlier version of test_mici_strings broke the MADS tests run after it in the same session
    import openpilot.sunnypilot.selfdrive.selfdrived.events as current
    self.assertIs(current, ev_sp)
    self.assertIs(current.EVENTS_SP, ev_sp.EVENTS_SP)

  def test_ready_crosses_controlsd_and_card(self):
    # selfdriveStateSP -> controlsd (one CarControlSP.new_message per 100 Hz frame since sunnypilot #2146, the leads cached per
    # radarState frame) -> card hands the capnp reader straight to CI.apply (convert_carControlSP is gone); an unpublished
    # message reads False
    class FakeSM(dict):
      recv_frame = {'radarState': 1}
    for ready in (True, False):
      ss = custom.SelfdriveStateSP.new_message(brakeHoldReady=ready)
      sm = FakeSM({'radarState': log.RadarState.new_message(), 'selfdriveStateSP': ss})
      ext = NS(get_lead_data=controlsd_ext.ControlsExt.get_lead_data, _lead_frame=-1, _leads=({}, {}))
      cc_sp = controlsd_ext.ControlsExt.state_control_ext(ext, sm)  # ty: ignore[invalid-argument-type]
      self.assertEqual(ready, cc_sp.brakeHoldReady)
      self.assertEqual(ready, cc_sp.as_reader().brakeHoldReady)
      self.assertEqual(1, ext._lead_frame)  # the lead cache took this radarState frame
    self.assertFalse(custom.CarControlSP.new_message().as_reader().brakeHoldReady)
    self.assertFalse(structs.CarControlSP().brakeHoldReady)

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
  def make(self, flags_sp, hybrid=False, cp_flags=None, brand="toyota", long=True, interceptor=False):
    CP = structs.CarParams(brand=brand, openpilotLongitudinalControl=long)
    CP.stopAccel = -2.5
    CP.longitudinalTuning.kiBP = [0.]
    CP.longitudinalTuning.kiV = [0.]
    if hybrid:  # HL-FIX(standstill-resnap): the hardware the resnap is gated on
      CP.flags = int(ToyotaFlags.TSS2 | ToyotaFlags.HYBRID)
    if cp_flags is not None:
      CP.flags = int(cp_flags)
    return LongControl(CP, structs.CarParamsSP(flags=int(flags_sp), enableGasInterceptor=interceptor))

  def cs(self, standstill):
    return NS(brakePressed=False, cruiseState=NS(standstill=False), standstill=standstill, vEgo=0.0, aEgo=0.0)

  def first_outputs(self, flags_sp, standstill, n=3, hybrid=False):
    lc = self.make(flags_sp, hybrid=hybrid)
    lc.update(False, self.cs(standstill), 0.0, True, (-3.5, 2.0))
    out = [lc.update(True, self.cs(standstill), 0.0, True, (-3.5, 2.0)) for _ in range(n)]
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)
    return out

  def blip_then_stop(self, flags_sp, go_frames, hybrid=True, **make_kw):
    """HL-FIX(standstill-resnap): engaged and stopped at a standstill, `go_frames` frames of "go" (pid), then stop again.
    Returns the first 2 outputs back in stopping; the LongControl stays in self.lc."""
    self.lc = lc = self.make(flags_sp, hybrid=hybrid, **make_kw)
    lc.update(False, self.cs(True), 0.0, True, (-3.5, 2.0))
    for _ in range(3):
      lc.update(True, self.cs(True), 0.0, True, (-3.5, 2.0))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)
    for _ in range(go_frames):
      lc.update(True, self.cs(True), 0.06, False, (-3.5, 2.0))
      self.assertEqual(LongCtrlState.pid, lc.long_control_state)
    out = [lc.update(True, self.cs(True), 0.0, True, (-3.5, 2.0)) for _ in range(2)]
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)
    return out

  def test_engage_at_standstill_starts_at_stop_accel(self):
    self.assertEqual([-2.5, -2.5, -2.5], self.first_outputs(HOLD_FLAGS, standstill=True))

  def test_flag_off_keeps_the_ramp(self):
    out = self.first_outputs(0, standstill=True)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_moving_keeps_the_ramp(self):
    out = self.first_outputs(HOLD_FLAGS, standstill=False, hybrid=True)  # HL-FIX(standstill-resnap): on its hardware too
    self.assertAlmostEqual(-DT_CTRL, out[0])

  # HL-FIX(standstill-resnap): the stop after a short go that began at a standstill, on a TSS2 hybrid
  def test_go_blip_at_standstill_snaps_back_to_stop_accel(self):
    self.assertEqual([-2.5, -2.5], self.blip_then_stop(HOLD_FLAGS, 25))

  def test_go_blip_snaps_back_with_brake_hold_off(self):
    self.assertEqual([-2.5, -2.5], self.blip_then_stop(0, 25))

  def test_engage_at_standstill_snaps_with_brake_hold_off(self):
    self.assertEqual([-2.5, -2.5, -2.5], self.first_outputs(0, standstill=True, hybrid=True))

  def test_engaged_going_then_stop_at_standstill_snaps(self):
    lc = self.make(0, hybrid=True)
    lc.update(False, self.cs(True), 0.0, False, (-3.5, 2.0))
    for _ in range(5):
      lc.update(True, self.cs(True), 0.1, False, (-3.5, 2.0))
    self.assertEqual(LongCtrlState.pid, lc.long_control_state)
    self.assertEqual(-2.5, lc.update(True, self.cs(True), 0.0, True, (-3.5, 2.0)))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)

  def test_blip_of_45_frames_snaps(self):
    self.assertEqual([-2.5, -2.5], self.blip_then_stop(HOLD_FLAGS, 45))

  def test_long_pid_excursion_at_standstill_keeps_the_ramp(self):
    out = self.blip_then_stop(HOLD_FLAGS, 46)
    self.assertAlmostEqual(min(0.06, 0.0) - DT_CTRL, out[0])
    self.assertAlmostEqual(min(0.06, 0.0) - 2 * DT_CTRL, out[1])

  def test_firm_stop_reaching_standstill_in_pid_keeps_the_ramp(self):
    lc = self.make(HOLD_FLAGS, hybrid=True)
    lc.update(False, self.cs(False), 0.0, False, (-3.5, 2.0))
    for _ in range(3):
      lc.update(True, self.cs(False), -0.4, False, (-3.5, 2.0))
    for _ in range(2):
      lc.update(True, self.cs(True), -0.4, False, (-3.5, 2.0))
    self.assertEqual(LongCtrlState.pid, lc.long_control_state)
    self.assertAlmostEqual(-0.4 - DT_CTRL, lc.update(True, self.cs(True), 0.0, True, (-3.5, 2.0)))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)

  def test_stop_entered_while_moving_keeps_the_ramp(self):
    lc = self.make(HOLD_FLAGS, hybrid=True)
    lc.update(False, self.cs(False), 0.0, False, (-3.5, 2.0))
    for _ in range(3):
      lc.update(True, self.cs(False), -0.4, False, (-3.5, 2.0))
    self.assertAlmostEqual(-0.4 - DT_CTRL, lc.update(True, self.cs(False), -0.4, True, (-3.5, 2.0)))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)

  def test_standstill_reached_inside_stopping_keeps_the_ramp(self):
    lc = self.make(HOLD_FLAGS, hybrid=True)
    lc.update(False, self.cs(False), 0.0, False, (-3.5, 2.0))
    for _ in range(3):
      lc.update(True, self.cs(False), -0.4, False, (-3.5, 2.0))
    lc.update(True, self.cs(False), -0.4, True, (-3.5, 2.0))
    self.assertAlmostEqual(-0.4 - 2 * DT_CTRL, lc.update(True, self.cs(True), -0.4, True, (-3.5, 2.0)))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)

  def test_go_after_resnap_leaves_stopping_on_the_first_frame(self):
    self.assertEqual([-2.5, -2.5], self.blip_then_stop(HOLD_FLAGS, 25))
    out = self.lc.update(True, self.cs(True), 0.3, False, (-3.5, 2.0))
    self.assertEqual(LongCtrlState.pid, self.lc.long_control_state)
    self.assertAlmostEqual(0.3, out)

  def test_not_hybrid_keeps_the_ramp(self):
    out = self.blip_then_stop(HOLD_FLAGS, 25, hybrid=False)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_non_tss2_hybrid_keeps_the_ramp(self):
    out = self.blip_then_stop(HOLD_FLAGS, 25, hybrid=False, cp_flags=ToyotaFlags.HYBRID)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_other_brand_with_flag_bit_0_keeps_the_ramp(self):
    # bit 0 is ToyotaFlags.HYBRID and bit 3 TSS2: on another brand these bits mean something else, so only the brand gates
    out = self.blip_then_stop(0, 25, hybrid=False, cp_flags=ToyotaFlags.TSS2 | ToyotaFlags.HYBRID, brand="honda")
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  # HL-FIX(standstill-resnap): the rest of Brake to Hold's hardware gate (no SecOC, openpilot long, no gas interceptor)
  def test_secoc_hybrid_keeps_the_ramp(self):
    out = self.blip_then_stop(0, 25, hybrid=False, cp_flags=ToyotaFlags.TSS2 | ToyotaFlags.HYBRID | ToyotaFlags.SECOC)
    self.assertFalse(self.lc.standstill_resnap)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_stock_long_keeps_the_ramp(self):
    out = self.blip_then_stop(0, 25, long=False)
    self.assertFalse(self.lc.standstill_resnap)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_gas_interceptor_keeps_the_ramp(self):
    out = self.blip_then_stop(0, 25, interceptor=True)
    self.assertFalse(self.lc.standstill_resnap)
    self.assertAlmostEqual(-DT_CTRL, out[0])
    self.assertAlmostEqual(-2 * DT_CTRL, out[1])

  def test_go_blip_rolling_at_reentry_keeps_the_ramp(self):
    # HL-FIX(standstill-resnap): a go begun at a standstill whose wheels read speed before the stop comes back stays on
    # the ramp: the snap needs CS.standstill on the stopping frame too, so -2.5 never lands while the car rolls
    lc = self.make(HOLD_FLAGS, hybrid=True)
    lc.update(False, self.cs(True), 0.0, True, (-3.5, 2.0))
    for _ in range(3):
      lc.update(True, self.cs(True), 0.0, True, (-3.5, 2.0))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)
    for standstill in [True] * 20 + [False] * 5:
      lc.update(True, self.cs(standstill), 0.06, False, (-3.5, 2.0))
      self.assertEqual(LongCtrlState.pid, lc.long_control_state)
    self.assertAlmostEqual(min(0.06, 0.0) - DT_CTRL, lc.update(True, self.cs(False), 0.0, True, (-3.5, 2.0)))
    self.assertEqual(LongCtrlState.stopping, lc.long_control_state)


def go_blip_plan(blip, gap, go2):
  """HL-FIX(standstill-resnap): (should_stop, a_target) per 100 Hz frame: 60 stopping, `blip` go frames, `gap` stop frames,
  then `go2` go frames"""
  plan = [(True, -0.12)] * 60
  plan += [(False, -0.05 + 0.11 * i / max(blip - 1, 1)) for i in range(blip)]
  plan += [(True, -0.12)] * gap
  plan += [(False, 0.05 + 0.12 * min(i / 30, 1)) for i in range(go2)]
  return plan


def resnap_wire_replay(plan, car_name=CAR):
  """HL-FIX(standstill-resnap): the real LongControl feeding the real Toyota CarController (hybrid, both hold flags, PCM in
  state 8, wheels at a standstill), with the one-frame-stale longControlState controlsd sends. 3 disengaged frames, then
  `plan`. Returns [(frame, ACCEL_CMD)] for every 0x343 sent."""
  CarInterface = interfaces[car_name]
  fingerprint = {i: {} for i in range(7)}
  CP = CarInterface.get_params(car_name, fingerprint, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
  CP_SP.flags |= int(HOLD_FLAGS)
  CI = CarInterface(CP, CP_SP)
  assert CI.CC.brake_hold
  CI.update([])
  out = CI.CS.out
  out.gearShifter = GearShifter.drive
  out.cruiseState.enabled = True
  out.standstill = True
  CI.CS.pcm_acc_status = 8
  LoC = LongControl(CP, CP_SP)
  assert LoC.standstill_resnap
  CC_SP = structs.CarControlSP()
  CS = structs.CarState(standstill=True)
  cmds = []
  for i, (stop, a_target) in enumerate([(True, -0.12)] * 3 + plan):
    active = i >= 3
    CC = structs.CarControl()
    CC.enabled = active
    CC.longActive = active
    CC.actuators.longControlState = LoC.long_control_state  # stale by one frame, as controlsd sends it
    CC.actuators.accel = float(LoC.update(active, CS, a_target, stop, (-3.5, 2.0)))
    _, msgs = CI.apply(CC.as_reader(), CC_SP, i * 10_000_000)
    for addr, d, _ in msgs:
      if addr == ACC_CONTROL_ADDR:
        raw = (d[0] << 8) | d[1]
        cmds.append((i, (raw - 65536 if raw & 0x8000 else raw) * 0.001))
  return cmds


class TestStandstillResnapOnTheWire(unittest.TestCase):
  """HL-FIX(standstill-resnap): the E6 shape (route 000001a9, 08:11:26) on the wire. Stopped at a standstill under
  openpilot, a quarter-second "go" and back to stop: ACCEL_CMD must stay below the hybrid's ~-0.4..-0.5 release point.
  r82 rose to -0.349 here and settled at only -0.591."""

  def test_quarter_second_go_blip_keeps_accel_cmd_below_the_release_point(self):
    cmds = resnap_wire_replay(go_blip_plan(25, 45, 0))
    mid_blip = 3 + 60 + 25 // 2
    self.assertLessEqual(max(c for i, c in cmds if i >= mid_blip), -0.7)

  def test_go_blip_settles_back_at_stop_accel(self):
    cmds = resnap_wire_replay(go_blip_plan(25, 45, 0))
    self.assertLessEqual(cmds[-1][1], -2.0)

  def test_go_after_resnap_reaches_minus_0_45_within_50_frames(self):
    cmds = resnap_wire_replay(go_blip_plan(25, 45, 130))
    go2 = 3 + 60 + 25 + 45
    self.assertLessEqual(max(c for i, c in cmds if go2 - 10 <= i < go2), -2.0)  # resnapped and settled before the go
    cross = next((i - go2 for i, c in cmds if i >= go2 and c > -0.45), None)
    self.assertIsNotNone(cross)
    self.assertLessEqual(cross, 50)


if __name__ == "__main__":
  unittest.main()
