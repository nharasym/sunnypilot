"""
HL-FEAT(slip-pause): "Slip Pause" outside the car port.

The rule itself lives in opendbc (opendbc/sunnypilot/car/toyota/slip_pause.py, tested in
opendbc/car/toyota/tests/test_toyota_slip_pause.py). Here:
  the switch    card writes the SlipPause setting to the rule at its start and from its params thread
                (sunnypilot/selfdrive/car/interfaces.py set_slip_pause_switch), default on in params_keys.h
  steering      controlsd's _get_lat_active is False while carStateSP.slipPause (controlsd_ext.py)
  the alerts    "Slippery Road / Steering Paused" only while steering assist is engaged, "Slippery Road / Cruise
                Canceled" on a cancel; one chime each (car_specific.py, selfdrived/events.py)
  the messages  the five CarStateSP fields and the two events exist in the schema and pass through card's conversion
unittest.TestCase with setUp only (runs under the on-device shim too); FakeParams only, never a real Params write.
"""
import ast
import os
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
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.sunnypilot.car.toyota.slip_pause import SlipPause
from openpilot.cereal import custom, log
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, Events
from openpilot.sunnypilot.modeld_v2 import modeld_base
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.controls import controlsd_ext
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
AudibleAlert = log.SelfdriveState.AudibleAlert
ET = ev_sp.ET
PAUSED, CANCELED = EventNameSP.slipSteeringPaused, EventNameSP.slipCruiseCanceled
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
CARD = os.path.join(OP, "selfdrive", "car", "card.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")


def car_params(platform=HIGHLANDER):
  CarInterface = interfaces[platform]
  CP = CarInterface.get_params(platform, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if CP.brand == "toyota":
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, platform, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  return CP, CP_SP


class FakeParams:
  """Params over a dict, read only: it has no put, so a write would raise AttributeError."""

  def __init__(self, **stored):
    self.stored = stored
    self.keys: list[str] = []

  def get(self, key, return_default=False, block=False):
    self.keys.append(key)
    return self.stored.get(key)

  def get_bool(self, key):
    self.keys.append(key)
    return bool(self.stored.get(key, False))


class BrokenParams:
  def get_bool(self, key):
    raise RuntimeError("params are not readable")


class TestSlipPauseSwitch(unittest.TestCase):
  """card -> the car port's rule."""

  def setUp(self):
    self.rule = SlipPause()
    self.CI = NS(CS=NS(slip_pause=self.rule))

  def test_on(self):
    params = FakeParams(SlipPause=True)
    sp_interfaces.set_slip_pause_switch(self.CI, params)
    self.assertTrue(self.rule.enabled)
    self.assertEqual(["SlipPause"], params.keys)

  def test_off(self):
    self.rule.enabled = True
    sp_interfaces.set_slip_pause_switch(self.CI, FakeParams(SlipPause=False))
    self.assertFalse(self.rule.enabled)

  def test_follows_the_setting_while_driving(self):
    params = FakeParams(SlipPause=True)
    for value in (True, False, False, True, True):
      params.stored["SlipPause"] = value
      sp_interfaces.set_slip_pause_switch(self.CI, params)
      self.assertEqual(value, self.rule.enabled)

  def test_a_car_without_the_rule_reads_nothing(self):
    for CI in (NS(CS=NS(slip_pause=None)), NS(CS=NS()), NS(CS=None)):
      params = FakeParams(SlipPause=True)
      sp_interfaces.set_slip_pause_switch(CI, params)
      self.assertEqual([], params.keys)

  def test_an_unreadable_setting_leaves_the_rule_as_it_is(self):
    for before in (False, True):
      self.rule.enabled = before
      with patch.object(sp_interfaces, "cloudlog") as cloudlog:
        sp_interfaces.set_slip_pause_switch(self.CI, BrokenParams())
      self.assertEqual(before, self.rule.enabled)
      self.assertEqual(1, cloudlog.exception.call_count)

  def test_the_real_car_port_has_the_rule_and_starts_off(self):
    CP, CP_SP = car_params()
    CI = interfaces[HIGHLANDER](CP, CP_SP)
    self.assertIsInstance(CI.CS.slip_pause, SlipPause)
    self.assertFalse(CI.CS.slip_pause.enabled)
    sp_interfaces.set_slip_pause_switch(CI, FakeParams(SlipPause=True))
    self.assertTrue(CI.CS.slip_pause.enabled)

  def test_another_toyota_has_no_rule(self):
    CP, CP_SP = car_params("TOYOTA_RAV4_TSS2")
    CI = interfaces["TOYOTA_RAV4_TSS2"](CP, CP_SP)
    self.assertIsNone(CI.CS.slip_pause)
    params = FakeParams(SlipPause=True)
    sp_interfaces.set_slip_pause_switch(CI, params)
    self.assertEqual([], params.keys)

  def test_the_setting_is_declared_default_on(self):
    with open(PARAMS_KEYS) as f:
      lines = [line.strip() for line in f if '"SlipPause"' in line]
    self.assertEqual(['{"SlipPause", {PERSISTENT | BACKUP, BOOL, "1"}},'], lines)

  def test_card_writes_it_at_start_and_from_its_params_thread(self):
    with open(CARD) as f:
      tree = ast.parse(f.read())
    car = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "Car")
    calls = {}
    for fn in (node for node in car.body if isinstance(node, ast.FunctionDef)):
      calls[fn.name] = sum(1 for node in ast.walk(fn) if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                           and node.func.attr == "set_slip_pause_switch")
    self.assertEqual({"__init__": 1, "params_thread": 1}, {name: n for name, n in calls.items() if n})


class FakeSM(dict):
  """controlsd's SubMaster as _get_lat_active reads it."""

  def __init__(self, slip_pause=False, mads_available=True, mads_active=True, active=True, left_blinker=False):
    cs_sp = custom.CarStateSP.new_message()
    cs_sp.slipPause = slip_pause
    ss_sp = custom.SelfdriveStateSP.new_message()
    ss_sp.mads.available, ss_sp.mads.active = mads_available, mads_active
    ss = log.SelfdriveState.new_message()
    ss.active = active
    cs = structs.CarState()
    cs.leftBlinker = left_blinker
    super().__init__(carStateSP=cs_sp.as_reader(), selfdriveStateSP=ss_sp.as_reader(), selfdriveState=ss.as_reader(), carState=cs)


class NoCarStateSP(FakeSM):
  def __getitem__(self, key):
    if key == "carStateSP":
      raise AssertionError("read sm['carStateSP']")
    return super().__getitem__(key)


class FakeBlinkerPause:
  def __init__(self, paused=False):
    self.paused = paused
    self.updates = 0

  def update(self, CS):
    self.updates += 1
    return self.paused


def controls_ext(slip_pause=True, blinker_paused=False):
  """A ControlsExt with only what _get_lat_active reads (its __init__ waits for CarParamsSP)."""
  ext = ControlsExt.__new__(ControlsExt)
  ext.blinker_pause_lateral = FakeBlinkerPause(blinker_paused)
  ext.slip_pause = slip_pause
  ext.lat_active = False
  return ext


class TestSlipPauseSteering(unittest.TestCase):
  """controlsd: no steering while the rule says pause; steering assist itself stays engaged."""

  def test_steers_without_a_pause(self):
    self.assertTrue(controls_ext().get_lat_active(FakeSM(slip_pause=False)))

  def test_paused(self):
    ext = controls_ext()
    self.assertFalse(ext.get_lat_active(FakeSM(slip_pause=True)))
    self.assertFalse(ext.lat_active)

  def test_comes_back_when_the_pause_ends(self):
    ext = controls_ext()
    seen = [ext.get_lat_active(FakeSM(slip_pause=p)) for p in (False, True, True, False, False)]
    self.assertEqual([True, False, False, True, True], seen)

  def test_paused_without_mads_too(self):
    ext = controls_ext()
    self.assertTrue(ext.get_lat_active(FakeSM(mads_available=False, active=True)))
    self.assertFalse(ext.get_lat_active(FakeSM(slip_pause=True, mads_available=False, active=True)))

  def test_a_pause_never_turns_steering_on(self):
    ext = controls_ext()
    self.assertFalse(ext.get_lat_active(FakeSM(slip_pause=False, mads_active=False)))
    self.assertFalse(ext.get_lat_active(FakeSM(slip_pause=True, mads_active=False)))

  def test_the_blinker_pause_still_runs_every_frame(self):
    ext = controls_ext()
    for paused in (True, False, True):
      ext.get_lat_active(FakeSM(slip_pause=paused))
    self.assertEqual(3, ext.blinker_pause_lateral.updates)
    self.assertFalse(controls_ext(blinker_paused=True).get_lat_active(FakeSM()))

  def test_a_car_without_the_rule_never_reads_carstatesp(self):
    ext = controls_ext(slip_pause=False)
    self.assertTrue(ext.get_lat_active(NoCarStateSP(slip_pause=True)))

  def _built(self, platform):
    CP, CP_SP = car_params(platform)
    params = FakeParams(CarParamsSP=convert_to_capnp(CP_SP).to_bytes())
    with patch.object(controlsd_ext, "BlinkerPauseLateral", FakeBlinkerPause), patch.object(modeld_base, "Params", FakeParams):
      return ControlsExt(CP.as_reader(), params)

  def test_controlsd_subscribes_carstatesp_on_the_measured_car(self):
    ext = self._built(HIGHLANDER)
    self.assertTrue(ext.slip_pause)
    self.assertEqual(1, ext.sm_services_ext.count("carStateSP"))

  def test_and_on_no_other_car(self):
    ext = self._built("TOYOTA_RAV4_TSS2")
    self.assertFalse(ext.slip_pause)
    self.assertNotIn("carStateSP", ext.sm_services_ext)


class FakeEvents:
  def has(self, name):
    return False

  def add(self, name):
    pass

  def remove(self, name):
    pass


def cs_sp(pause=False, cancel=False):
  msg = custom.CarStateSP.new_message()
  msg.slipPause, msg.slipCancel = pause, cancel
  return msg.as_reader()


def selfdrived(mads_on=True, mads_active=True, active=False):
  """What the alerts read of selfdrived: MADS (steering assist) and openpilot's own active."""
  return NS(enabled=active, active=active, disengage_on_accelerator=False, events_prev=[], sm={},
            mads=NS(enabled_toggle=mads_on, active=mads_active))


class TestSlipPauseAlerts(unittest.TestCase):
  def setUp(self):
    self.CP, self.CP_SP = car_params()
    self.ces = CarSpecificEventsSP(self.CP, self.CP_SP, params=FakeParams())  # ty: ignore[invalid-argument-type]
    self.ces.attach_selfdrived(selfdrived())
    self.CS = structs.CarState()
    self.CS.vEgo = 20.

  def _events(self, pause=False, cancel=False, message=None):
    message = cs_sp(pause, cancel) if message is None else message
    return list(self.ces.update(self.CS, message, FakeEvents()).events)

  def test_nothing_without_a_slip(self):
    self.assertEqual([], self._events())

  def test_steering_paused(self):
    self.assertEqual([PAUSED], self._events(pause=True))

  def test_cruise_canceled(self):
    self.assertEqual([CANCELED], self._events(cancel=True))

  def test_both(self):
    self.assertEqual(sorted([PAUSED, CANCELED]), sorted(self._events(pause=True, cancel=True)))

  def test_for_as_long_as_the_pause_lasts(self):
    seen = [PAUSED in self._events(pause=p) for p in (False, True, True, True, False)]
    self.assertEqual([False, True, True, True, False], seen)

  def test_paused_only_while_steering_assist_is_engaged(self):
    self.ces.attach_selfdrived(selfdrived(mads_on=True, mads_active=False, active=True))
    self.assertEqual([], self._events(pause=True))
    self.ces.attach_selfdrived(selfdrived(mads_on=False, mads_active=False, active=False))
    self.assertEqual([], self._events(pause=True))
    self.ces.attach_selfdrived(selfdrived(mads_on=False, mads_active=False, active=True))
    self.assertEqual([PAUSED], self._events(pause=True))

  def test_canceled_does_not_need_steering_assist(self):
    self.ces.attach_selfdrived(selfdrived(mads_on=True, mads_active=False))
    self.assertEqual([CANCELED], self._events(pause=True, cancel=True))

  def test_no_selfdrived_no_paused_alert(self):
    ces = CarSpecificEventsSP(self.CP, self.CP_SP, params=FakeParams())  # ty: ignore[invalid-argument-type]
    self.assertEqual([], list(ces.update(self.CS, cs_sp(pause=True), FakeEvents()).events))

  def test_a_message_without_the_fields_raises_nothing(self):
    for message in (None, NS(leftBlindspotApproaching=False, rightBlindspotApproaching=False, brakeHoldExitGrant=False)):
      ces = CarSpecificEventsSP(self.CP, self.CP_SP, params=FakeParams())  # ty: ignore[invalid-argument-type]
      events_sp = ev_sp.EventsSP()
      ces.update_slip_pause_alerts(message, events_sp)
      self.assertEqual([], list(events_sp.events))

  def test_only_on_a_toyota(self):
    CP, CP_SP = car_params("HONDA_CIVIC")
    ces = CarSpecificEventsSP(CP, CP_SP, params=FakeParams())  # ty: ignore[invalid-argument-type]
    ces.attach_selfdrived(selfdrived())
    self.assertEqual([], list(ces.update(self.CS, cs_sp(True, True), FakeEvents()).events))


class TestSlipPauseAlertTexts(unittest.TestCase):
  def setUp(self):
    self.paused = ev_sp.EVENTS_SP[PAUSED]
    self.canceled = ev_sp.EVENTS_SP[CANCELED]

  def test_the_texts(self):
    self.assertEqual(("Slippery Road", "Steering Paused"), (self.paused[ET.PERMANENT].alert_text_1, self.paused[ET.PERMANENT].alert_text_2))
    self.assertEqual(("Slippery Road", "Cruise Canceled"), (self.canceled[ET.PERMANENT].alert_text_1, self.canceled[ET.PERMANENT].alert_text_2))

  def test_one_chime_each(self):
    # prompt is one play of the chime; the repeating one is promptRepeat
    self.assertEqual(AudibleAlert.prompt, self.paused[ET.PERMANENT].audible_alert)
    self.assertEqual(AudibleAlert.prompt, self.canceled[ET.PERMANENT].audible_alert)

  def test_they_block_nothing(self):
    self.assertEqual([ET.PERMANENT], list(self.paused))
    self.assertEqual([ET.PERMANENT], list(self.canceled))

  def test_event_numbers(self):
    self.assertEqual((38, 39), (int(PAUSED), int(CANCELED)))

  def _alerts(self, events_sp, events, types):
    return events.create_alerts(types) + events_sp.create_alerts(types)

  def test_the_cancel_shows_3_s_with_one_alert_and_hides_the_disengage_chime(self):
    # the rule asks for the cancel, the car's cruise goes off 0.25 s later and selfdrived raises its disengage alert
    am = AlertManager()
    sounds = []
    for frame in range(400):
      events, events_sp = Events(), ev_sp.EventsSP()
      types = [ET.PERMANENT]
      if frame < 30:
        events_sp.add(CANCELED)
      if frame == 25:
        events.add(EventName.pcmDisable)
        types.append(ET.USER_DISABLE)
      am.add_many(frame, self._alerts(events_sp, events, types))
      am.process_alerts(frame, set())
      sounds.append((am.current_alert.alert_text_2, am.current_alert.audible_alert))
    self.assertEqual({("Cruise Canceled", AudibleAlert.prompt)}, set(sounds[:300]))  # never the disengage chime
    self.assertEqual({("", AudibleAlert.none)}, set(sounds[301:]))
    self.assertGreater(self.canceled[ET.PERMANENT].priority, EVENTS[EventName.pcmDisable][ET.USER_DISABLE].priority)

  def test_the_pause_alert_ends_with_the_pause(self):
    am = AlertManager()
    shown = []
    for frame in range(300):
      events_sp = ev_sp.EventsSP()
      if frame < 200:
        events_sp.add(PAUSED)
      am.add_many(frame, events_sp.create_alerts([ET.PERMANENT]))
      am.process_alerts(frame, set())
      shown.append(am.current_alert.alert_text_2 == "Steering Paused")
    self.assertTrue(all(shown[:200]))
    self.assertFalse(any(shown[201:]))


class TestSlipPauseMessages(unittest.TestCase):
  def test_carstatesp_fields(self):
    fields = custom.CarStateSP.schema.fields
    self.assertEqual([13, 14, 15, 16, 17], [fields[name].proto.ordinal.explicit for name in
                                            ("slipLamp", "slipVscBit", "slipAbsBit", "slipPause", "slipCancel")])

  def test_default_is_no_slip(self):
    msg = custom.CarStateSP.new_message()
    self.assertEqual((0, False, False, False, False), (msg.slipLamp, msg.slipVscBit, msg.slipAbsBit, msg.slipPause, msg.slipCancel))

  def test_the_car_ports_struct_converts(self):
    out = structs.CarStateSP()
    out.slipLamp, out.slipVscBit, out.slipAbsBit, out.slipPause, out.slipCancel = 4, True, True, True, True
    msg = convert_to_capnp(out)
    self.assertEqual((4, True, True, True, True), (msg.slipLamp, msg.slipVscBit, msg.slipAbsBit, msg.slipPause, msg.slipCancel))
    for value in range(8):
      out.slipLamp = value
      self.assertEqual(value, convert_to_capnp(out).slipLamp)


if __name__ == "__main__":
  unittest.main()
