"""
HL-FEAT(torque-cap): the steering torque limit's start and end notices.

CarSpecificEventsSP (sunnypilot/selfdrive/car/car_specific.py) decides when each is due; the texts come from the
EVENTS_SP entries (sunnypilot/selfdrive/selfdrived/events.py):
  armed  the first ~6 s once cap 1 publishes the latched L: "Steering limit <L> armed", plus " (untested)" above
         TORQUE_CAP_VALIDATED
  held   the first ~6 s of a start that latched 1500 while the setting asks for a raise, or with cap 1 held for the
         steering tune: "Steering limit held at 1500" with "panda not updated", "not this car" or "steering tune"
         (on the comma four the reason is the second line)
  ended  5 s from the first frame cap 1 reports an ended state: "Steering limit set back to 1500"
All three are silent (no chime, answer 1), LOWER and PERMANENT only, so they never block engagement. With the setting at
1500 nothing is raised and selfdrived's sm is never read. Source contracts: selfdrived subscribes carControlSP and keeps
it out of its comm checks; pandad re-reads CarParamsSP after an offroad edge (panda_safety.cc), which is what makes an
Always Offroad cycle re-latch the setting.
A real Highlander CarInterface and the real start latch build the car params, a stand-in selfdrived carries cap 1's
carControlSP, and the alerts are made through create_alerts with selfdrived's callback arguments.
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
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.torque_cap import (TORQUE_CAP_BASE, TORQUE_CAP_SHIFT, TORQUE_CAP_VALIDATED,
                                                      torque_cap_from_safety_param, torque_cap_supported)
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.car import car_specific
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp

EventNameSP = custom.OnroadEventSP.EventName
AudibleAlert = log.SelfdriveState.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert
ET = ev_sp.ET
ARMED, HELD, ENDED = EventNameSP.torqueCapArmed, EventNameSP.torqueCapHeld, EventNameSP.torqueCapEnded
NOTICES = (ARMED, HELD, ENDED)
ENDED_STATES = ("endedFault", "endedStandby", "endedCollapse")
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
KEY = "ToyotaSteerTorqueMax"
START = car_specific.TORQUE_CAP_START_FRAMES
END = car_specific.TORQUE_CAP_ENDED_FRAMES

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
SELFDRIVED = os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")
PANDA_SAFETY = os.path.join(OP, "selfdrive", "pandad", "panda_safety.cc")
PANDAD_CC = os.path.join(OP, "selfdrive", "pandad", "pandad.cc")


def car_params(platform=HIGHLANDER, stored=None):
  """CarParams and CarParamsSP as card builds them at car start (a real CarInterface; a Toyota is the owner's hybrid),
  with `stored` through the real start latch (opendbc setup_interfaces) when given"""
  CarInterface = interfaces[platform]
  CP = CarInterface.get_params(platform, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if CP.brand == "toyota":
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, platform, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  if stored is not None:
    setup_interfaces(CarInterface, CP, CP_SP, [{KEY: stored}])
  return CP, CP_SP


class FakeParams:
  """CarSpecificEventsSP's reads: the BSM toggle (get_bool) and the stored limit (get). It has no put: a write would raise
  AttributeError"""

  def __init__(self, stored=TORQUE_CAP_BASE):
    self.stored = stored
    self.keys: list[str] = []

  def get(self, key, return_default=False):
    self.keys.append(key)
    return self.stored

  def get_bool(self, key):
    return False


class FakeSM(dict):
  """selfdrived's SubMaster as the notices and their callbacks read it: cap 1's carControlSP, a default message (inert,
  limit 0) until the first publish"""

  def __init__(self):
    super().__init__(carControlSP=custom.CarControlSP.new_message().as_reader())

  def publish(self, state, limit):
    msg = custom.CarControlSP.new_message()
    msg.torqueCap.state = state
    msg.torqueCap.limit = limit
    self['carControlSP'] = msg.as_reader()


class UnreadSM:
  """a SubMaster that fails on any read: with no notice due, the notices must not look at selfdrived at all"""

  def __getitem__(self, key):
    raise AssertionError(f"read sm[{key!r}]")


class Start:
  """One car start as selfdrived runs it: CarSpecificEventsSP on the latched params, attached to a stand-in selfdrived
  whose sm carries cap 1's message, stepped once per selfdrived frame through update() (the Toyota branch)."""

  def __init__(self, CP, CP_SP, stored=TORQUE_CAP_BASE, sm=None):
    self.CP = CP
    self.params = FakeParams(stored)
    self.sm = sm if sm is not None else FakeSM()
    self.ces = CarSpecificEventsSP(CP, CP_SP, params=self.params)  # ty: ignore[invalid-argument-type]
    self.ces.attach_selfdrived(NS(enabled=False, disengage_on_accelerator=False, events_prev=[], sm=self.sm))
    self.CS = structs.CarState()

  def step(self):
    """one frame: the EventsSP CarSpecificEventsSP returned"""
    return self.ces.update(self.CS, None, Events())

  def run(self, frames, offset=0):
    """per notice, the frames it was raised on, numbered from `offset`"""
    seen: dict[int, list[int]] = {name: [] for name in NOTICES}
    for i in range(frames):
      for name in self.step().names:
        seen[name].append(offset + i)
    return seen

  def texts(self, events_sp, mici):
    """(text 1, text 2) of each alert of one frame, as selfdrived makes them on the comma four or the big UI"""
    with patch.object(ev_sp, "IS_MICI", mici):
      alerts = events_sp.create_alerts([ET.PERMANENT], [self.CP, self.CS, self.sm, False, 0, None])
    return [(a.alert_text_1, a.alert_text_2) for a in alerts]


def notice_alerts(mici):
  """every alert the three entries can make, through their callbacks, on the comma four or the big UI"""
  CP, _ = car_params()
  other, _ = car_params("TOYOTA_RAV4_TSS2")
  out = []
  with patch.object(ev_sp, "IS_MICI", mici):
    for state, limit in (("raised", 1550), ("eased", 2100), ("raised", 3800)):
      sm = FakeSM()
      sm.publish(state, limit)
      out.append(ev_sp.EVENTS_SP[ARMED][ET.PERMANENT](CP, None, sm, False, 0, None))
    # cap 1 publishes inert with 1500 when nothing was latched, heldTune with the latched L
    for cp, state, limit in ((CP, "inert", TORQUE_CAP_BASE), (other, "inert", TORQUE_CAP_BASE), (CP, "heldTune", 2100)):
      sm = FakeSM()
      sm.publish(state, limit)
      out.append(ev_sp.EVENTS_SP[HELD][ET.PERMANENT](cp, None, sm, False, 0, None))
  # HL-FEAT(wheel-limit), changed on purpose: a callback as well, for the wheel limit of an angle drive (lib/tests/test_wheel_limit.py)
  sm = FakeSM()
  sm.publish("endedFault", 2100)
  out.append(ev_sp.EVENTS_SP[ENDED][ET.PERMANENT](CP, None, sm, False, 0, None))
  return out


class TestNoticeTable(unittest.TestCase):
  def test_ordinals(self):
    for name, value in (("torqueCapArmed", 34), ("torqueCapHeld", 35), ("torqueCapEnded", 36)):
      self.assertEqual(value, int(getattr(EventNameSP, name)))
      self.assertEqual(name, ev_sp.EVENT_NAME_SP[value])

  def test_entries_are_permanent_only_and_never_block(self):
    for name in NOTICES:
      self.assertEqual({ET.PERMANENT}, set(ev_sp.EVENTS_SP[name]), name)

  def test_all_three_are_silent(self):
    for mici in (True, False):
      alerts = notice_alerts(mici)
      self.assertEqual(7, len(alerts))
      for a in alerts:
        self.assertEqual(AudibleAlert.none, a.audible_alert, a.alert_text_1)
        self.assertEqual(log.SelfdriveState.AlertStatus.normal, a.alert_status, a.alert_text_1)
        self.assertEqual(VisualAlert.none, a.visual_alert, a.alert_text_1)
        # LOWER, like the brake-hold cues: never in front of a steering or driver warning
        self.assertEqual(ev_sp.Priority.LOWER, a.priority, a.alert_text_1)

  def test_sizes_match_the_texts(self):
    AlertSize = log.SelfdriveState.AlertSize
    for mici in (True, False):
      for a in notice_alerts(mici):
        self.assertEqual(AlertSize.mid if a.alert_text_2 else AlertSize.small, a.alert_size, a.alert_text_1)

  def test_texts_on_the_comma_four(self):
    # measured with the mici renderer's own font data at its width: every title fits two lines, like the brake-hold
    # notices; as one title the held text took three, so its reason is the second line
    self.assertEqual([("Steering limit 1550 armed (untested)", ""),
                      ("Steering limit 2100 armed (untested)", ""),
                      ("Steering limit 3800 armed (untested)", ""),
                      ("Steering limit held at 1500", "panda not updated"),
                      ("Steering limit held at 1500", "not this car"),
                      ("Steering limit held at 1500", "steering tune"),
                      ("Steering limit set back to 1500", "")],
                     [(a.alert_text_1, a.alert_text_2) for a in notice_alerts(True)])

  def test_texts_on_the_big_ui(self):
    self.assertEqual([("Steering limit 1550 armed (untested)", ""),
                      ("Steering limit 2100 armed (untested)", ""),
                      ("Steering limit 3800 armed (untested)", ""),
                      ("Steering limit held at 1500: panda not updated", ""),
                      ("Steering limit held at 1500: not this car", ""),
                      ("Steering limit held at 1500: steering tune", ""),
                      ("Steering limit set back to 1500", "")],
                     [(a.alert_text_1, a.alert_text_2) for a in notice_alerts(False)])

  def test_the_notices_cross_selfdrived_as_messages(self):
    # selfdrived turns CarSpecificEventsSP's events into messages and back (to_msg, add_from_msg) before its alerts
    events = ev_sp.EventsSP()
    for name in NOTICES:
      events.add(name)
    back = ev_sp.EventsSP()
    back.add_from_msg(events.to_msg())
    self.assertEqual(sorted(NOTICES), back.names)
    for msg in events.to_msg():
      self.assertTrue(msg.permanent)
      self.assertFalse(msg.noEntry or msg.softDisable or msg.immediateDisable or msg.warning)

  def test_frame_counts(self):
    self.assertEqual(int(6. / DT_CTRL), START)
    self.assertEqual(int(5. / DT_CTRL), END)
    self.assertEqual((600, 500), (START, END))


class TestArmed(unittest.TestCase):
  def test_names_the_latched_value(self):
    for value in (1550, 2100, 3800):
      CP, CP_SP = car_params(stored=value)
      self.assertEqual(value, torque_cap_from_safety_param(CP_SP.safetyParam))
      start = Start(CP, CP_SP, stored=value)
      start.sm.publish("raised", value)
      events_sp = start.step()
      self.assertEqual([ARMED], events_sp.names, value)
      for mici in (True, False):
        self.assertEqual([(f"Steering limit {value} armed (untested)", "")], start.texts(events_sp, mici), value)

  def test_untested_only_above_the_validated_value(self):
    self.assertEqual(TORQUE_CAP_BASE, TORQUE_CAP_VALIDATED)  # no value above 1500 has been proved yet
    for validated, untested in ((TORQUE_CAP_VALIDATED, (1550, 2100, 2150, 3800)), (2100, (2150, 3800)), (3800, ())):
      with patch.object(ev_sp, "TORQUE_CAP_VALIDATED", validated):
        for value in (1550, 2100, 2150, 3800):
          sm = FakeSM()
          sm.publish("raised", value)
          a = ev_sp.EVENTS_SP[ARMED][ET.PERMANENT](car_params()[0], None, sm, False, 0, None)
          suffix = " (untested)" if value in untested else ""
          self.assertEqual(f"Steering limit {value} armed{suffix}", a.alert_text_1, (validated, value))

  def test_six_seconds_from_cap_1s_first_message(self):
    CP, CP_SP = car_params(stored=2100)
    start = Start(CP, CP_SP, stored=2100)
    self.assertEqual({ARMED: [], HELD: [], ENDED: []}, start.run(50))  # cap 1 not published yet: nothing
    start.sm.publish("raised", 2100)
    seen = start.run(START + 400, offset=50)
    self.assertEqual(list(range(50, 50 + START)), seen[ARMED])
    self.assertEqual(([], []), (seen[HELD], seen[ENDED]))
    self.assertEqual([], start.params.keys)  # a raised latch: the stored setting is not read

  def test_an_eased_side_counts_as_raised(self):
    CP, CP_SP = car_params(stored=2100)
    start = Start(CP, CP_SP, stored=2100)
    start.sm.publish("eased", 2100)
    self.assertEqual(list(range(START)), start.run(START + 100)[ARMED])

  def test_only_the_latched_value_arms(self):
    # any other state or number from cap 1 shows nothing: no notice means no test
    CP, CP_SP = car_params(stored=2100)
    start = Start(CP, CP_SP, stored=2100)
    for state, limit in (("raised", 1550), ("raised", 0), ("inert", 2100), ("inert", TORQUE_CAP_BASE), ("eased", 3800)):
      start.sm.publish(state, limit)
      self.assertEqual({ARMED: [], HELD: [], ENDED: []}, start.run(100), (state, limit))
    start.sm.publish("raised", 2100)
    self.assertEqual(list(range(START)), start.run(START + 10)[ARMED])


class TestHeld(unittest.TestCase):
  def test_panda_not_updated(self):
    # the old-panda guard handed the latch 1500 (test_torque_cap_guard): this car, code 0, the setting at 2100
    CP, CP_SP = car_params(stored=TORQUE_CAP_BASE)
    self.assertTrue(torque_cap_supported(CP))
    start = Start(CP, CP_SP, stored=2100)
    events_sp = start.step()
    self.assertEqual([HELD], events_sp.names)
    self.assertEqual([("Steering limit held at 1500", "panda not updated")], start.texts(events_sp, True))
    self.assertEqual([("Steering limit held at 1500: panda not updated", "")], start.texts(events_sp, False))
    self.assertEqual(list(range(1, START)), start.run(START + 200, offset=1)[HELD])
    self.assertEqual([KEY], start.params.keys)  # read once, at the start

  def test_not_this_car(self):
    # the latch acts on the torque-steered Highlander only: another Toyota, or one steered by angle (LTA)
    for platform in ("TOYOTA_RAV4_TSS2", "TOYOTA_RAV4_TSS2_2023", "TOYOTA_CAMRY_TSS2"):
      CP, CP_SP = car_params(platform, stored=2100)
      self.assertFalse(torque_cap_supported(CP), platform)
      self.assertEqual(TORQUE_CAP_BASE, torque_cap_from_safety_param(CP_SP.safetyParam), platform)
      start = Start(CP, CP_SP, stored=2100)
      events_sp = start.step()
      self.assertEqual([HELD], events_sp.names, platform)
      self.assertEqual([("Steering limit held at 1500", "not this car")], start.texts(events_sp, True), platform)
      self.assertEqual([("Steering limit held at 1500: not this car", "")], start.texts(events_sp, False), platform)

  def test_steering_tune(self):
    # caps 2 and 3 latched 2100 but cap 1 stays at 1.0 (NNLC on, or a tune other than v0)
    CP, CP_SP = car_params(stored=2100)
    start = Start(CP, CP_SP, stored=2100)
    start.sm.publish("heldTune", 2100)  # cap 1 keeps the latched L in the message, its limits at 1.0
    events_sp = start.step()
    self.assertEqual([HELD], events_sp.names)
    self.assertEqual([("Steering limit held at 1500", "steering tune")], start.texts(events_sp, True))
    self.assertEqual([("Steering limit held at 1500: steering tune", "")], start.texts(events_sp, False))
    self.assertEqual(list(range(1, START)), start.run(START + 200, offset=1)[HELD])

  def test_a_stored_value_the_latch_never_raises_to(self):
    # off the grid of 50, above 3800 or not a number: the latch holds 1500 on any panda, so no reason would be true
    CP, CP_SP = car_params(stored=TORQUE_CAP_BASE)
    for stored in (1525, 3850, 4000, 1450, 0, -2100, True, "abc", None, 2100.0):
      start = Start(CP, CP_SP, stored=stored, sm=UnreadSM())
      self.assertEqual({ARMED: [], HELD: [], ENDED: []}, start.run(START + 10), repr(stored))


class TestEnded(unittest.TestCase):
  def test_five_seconds_from_the_first_ended_frame(self):
    for state in ENDED_STATES:
      CP, CP_SP = car_params(stored=2100)
      start = Start(CP, CP_SP, stored=2100)
      start.sm.publish("raised", 2100)
      self.assertEqual(list(range(300)), start.run(300)[ARMED], state)
      start.sm.publish(state, 2100)  # cap 1 keeps the latched L in the message after a trip
      events_sp = start.step()
      self.assertEqual([ENDED], events_sp.names, state)
      for mici in (True, False):
        self.assertEqual([("Steering limit set back to 1500", "")], start.texts(events_sp, mici), state)
      seen = start.run(END + 1000, offset=301)
      self.assertEqual(list(range(301, 300 + END)), seen[ENDED], state)
      self.assertEqual(([], []), (seen[ARMED], seen[HELD]), state)  # the rest of the armed notice never shows

  def test_after_the_start_notice(self):
    CP, CP_SP = car_params(stored=3800)
    start = Start(CP, CP_SP, stored=3800)
    start.sm.publish("eased", 3800)
    self.assertEqual(list(range(START)), start.run(1000)[ARMED])
    start.sm.publish("endedCollapse", 3800)
    seen = start.run(END + 100, offset=1000)
    self.assertEqual(list(range(1000, 1000 + END)), seen[ENDED])
    self.assertEqual(([], []), (seen[ARMED], seen[HELD]))


class TestSettingAt1500(unittest.TestCase):
  def test_no_notice_and_nothing_read_from_selfdrived(self):
    CP, CP_SP = car_params(stored=TORQUE_CAP_BASE)
    _, before = car_params()  # no setting at all, as before r86
    self.assertEqual((before.safetyParam, before.flags), (CP_SP.safetyParam, CP_SP.flags))
    start = Start(CP, CP_SP, sm=UnreadSM())
    self.assertFalse(start.ces.torque_cap_due)
    self.assertEqual({ARMED: [], HELD: [], ENDED: []}, start.run(START + END + 100))
    self.assertEqual([KEY], start.params.keys)  # one read at the start, never again

  def test_other_brands_read_nothing(self):
    # bits 7-12 are the limit in Toyota's safetyParam layout alone: another brand's bits there mean nothing here
    CP, CP_SP = car_params("HONDA_CIVIC")
    CP_SP.safetyParam |= 12 << TORQUE_CAP_SHIFT
    start = Start(CP, CP_SP, stored=2100, sm=UnreadSM())
    self.assertFalse(start.ces.torque_cap_due)
    self.assertEqual({ARMED: [], HELD: [], ENDED: []}, start.run(START + 10))
    self.assertEqual([], start.params.keys)

  def test_before_attach_and_with_existing_fakes(self):
    # selfdrived attaches right after building CarSpecificEventsSP; before that, and with a params object that only has
    # get_bool (the brake-hold and BSM tests' fakes), nothing raises and nothing is raised
    CP, CP_SP = car_params(stored=2100)
    ces = CarSpecificEventsSP(CP, CP_SP, params=NS(get_bool=lambda key: False))  # ty: ignore[invalid-argument-type]
    self.assertTrue(ces.torque_cap_due)  # latched raised
    self.assertEqual([], ces.update(structs.CarState(), None, Events()).names)  # no sm yet: wait
    CP, CP_SP = car_params(stored=TORQUE_CAP_BASE)
    ces = CarSpecificEventsSP(CP, CP_SP, params=NS(get_bool=lambda key: False))  # ty: ignore[invalid-argument-type]
    self.assertFalse(ces.torque_cap_due)  # an unreadable stored setting means no notice


def _cc_body(src, signature):
  """the body of the C++ function whose definition starts with `signature`, braces matched, whitespace collapsed"""
  start = src.index(signature)
  i = src.index("{", start)
  depth = 0
  for j in range(i, len(src)):
    if src[j] == "{":
      depth += 1
    elif src[j] == "}":
      depth -= 1
      if depth == 0:
        return " ".join(src[i + 1:j].split())
  raise AssertionError(f"unbalanced braces after {signature}")


class TestSourceContracts(unittest.TestCase):
  def test_selfdrived_subscribes_carControlSP_and_ignores_it(self):
    with open(SELFDRIVED) as f:
      tree = ast.parse(f.read())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SelfdriveD")
    init = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "__init__")

    def names(node):
      return {n.value for n in ast.walk(node) if isinstance(n, ast.Constant) and isinstance(n.value, str)}

    def target(stmt):
      return ast.unparse(stmt.target if isinstance(stmt, ast.AugAssign) else stmt.targets[0])

    # ignored unconditionally: a statement of __init__ itself (not under SIMULATION or REPLAY) adds it to `ignore`
    adds = [s for s in init.body if isinstance(s, (ast.Assign, ast.AugAssign)) and target(s) == "ignore" and
            "carControlSP" in names(s.value)]
    self.assertEqual(1, len(adds))

    subs = [c for c in ast.walk(init) if isinstance(c, ast.Call) and ast.unparse(c.func) == "messaging.SubMaster"]
    self.assertEqual(1, len(subs))
    self.assertIn("carControlSP", names(subs[0].args[0]))
    kwargs = {k.arg: ast.unparse(k.value) for k in subs[0].keywords}
    for key in ("ignore_alive", "ignore_avg_freq", "ignore_valid"):
      self.assertEqual("ignore", kwargs[key], key)
    self.assertLess(adds[0].lineno, subs[0].lineno)

  def test_pandad_rereads_car_params_sp_after_an_offroad_edge(self):
    with open(PANDA_SAFETY) as f:
      src = f.read()
    configure = _cc_body(src, "void PandaSafety::configureSafetyMode(bool is_onroad)")
    self.assertTrue(configure.startswith("if (is_onroad && !safety_configured_) {"), configure)
    self.assertIn("auto car_params = fetchCarParams();", configure)
    self.assertIn("setSafetyMode(car_params); safety_configured_ = true;", configure)
    offroad = configure[configure.index("} else if (!is_onroad) {"):]
    self.assertIn("safety_configured_ = false;", offroad[:offroad.index("}", 1)])

    fetch = _cc_body(src, "std::vector<std::string> PandaSafety::fetchCarParams()")
    self.assertIn('std::string car_params_sp = params_.get("CarParamsSP");', fetch)
    self.assertIn("return {car_params, car_params_sp};", fetch)

    set_mode = _cc_body(src, "void PandaSafety::setSafetyMode(const std::vector<std::string> &params_string)")
    self.assertIn("uint16_t safety_param_sp = car_params_sp.getSafetyParam();", set_mode)
    self.assertIn("panda_->set_alternative_experience(alternative_experience, safety_param_sp);", set_mode)

    with open(PANDAD_CC) as f:
      pandad = " ".join(f.read().split())
    self.assertIn('is_onroad = sm["deviceState"].getDeviceState().getStarted();', pandad)
    self.assertIn("panda_safety.configureSafetyMode(is_onroad);", pandad)


if __name__ == "__main__":
  unittest.main()
