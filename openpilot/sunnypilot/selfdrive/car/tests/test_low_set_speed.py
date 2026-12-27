"""
HL-FEAT(low-set-speed): openpilot's side of "Cruise Below 18", the comma's own cruise ceiling below the car's lowest set speed.

The Toyota car port decides when a low speed is held and publishes it (carStateSP.cruiseLowSpeed, m/s, 0 = none). What
this side adds is checked here, each part where it lives:
  the hook     VCruiseHelperSP.update_low_set_speed (sunnypilot/selfdrive/car/cruise_ext.py) lowers the planner's ceiling
               (carState.vCruise) to that speed: never up, never when the ceiling is unset (255) or has no value (-1), not
               below upstream's lowest ceiling, and never the cluster value. With the feature off the port publishes 0 and
               the hook changes nothing, for any car.
  card         one call, straight after update_v_cruise and before carState.vCruise is written (read from the source).
  the params   the three keys in params_keys.h with their flags, types and defaults (the experiment key is in no backup),
               and initialize_params handing them to the car port's start latch, typed, ToyotaSteerTorqueMax still last.
  settings     the three sunnylink items in vehicle.yaml and in the committed settings_ui.json.
The helper is card's real VCruiseHelper on capnp messages; its Params is a fake (a context-manager patch), so nothing reads
or writes a real param. card.py and the settings are read as source (ast and text): no raylib, no PyYAML (not on the device).
unittest.TestCase with instance setUp only (runs under the on-device shim too).
"""
import ast
import json
import math
import os
import re
import sys
import types
import unittest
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
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.selfdrive.car import cruise
from openpilot.selfdrive.car.cruise import V_CRUISE_MIN, V_CRUISE_UNSET, VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.sunnypilot.selfdrive.car import cruise_ext
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type

MARKER = "HL-FEAT(low-set-speed)"
SWITCH, FLOOR, EXPERIMENT = "ToyotaLowSetSpeed", "ToyotaLowSetSpeedFloor", "ToyotaLowSetSpeedDash"
KEYS = (SWITCH, FLOOR, EXPERIMENT)
TORQUE_MAX = "ToyotaSteerTorqueMax"
# the three declarations, as written in params_keys.h: (flags, type, default)
DECLARED = {
  SWITCH: ("PERSISTENT | BACKUP", "BOOL", "0"),
  FLOOR: ("PERSISTENT | BACKUP", "INT", "5"),
  EXPERIMENT: ("PERSISTENT", "BOOL", "0"),
}
TITLES = {
  SWITCH: "Cruise Below 18",
  FLOOR: "Cruise Below 18: Lowest Speed",
  EXPERIMENT: "Cruise Below 18: Show The Comma's Number On The Dash (Experiment)",
}

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
CARD = os.path.join(OP, "selfdrive", "car", "card.py")
CAR_INTERFACES = os.path.join(OP, "sunnypilot", "selfdrive", "car", "interfaces.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
BACKUP_MANAGER = os.path.join(OP, "sunnypilot", "sunnylink", "backups", "manager.py")
VEHICLE_YAML = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "vehicle.yaml")
SETTINGS_JSON = os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")

# the car's own cruise at its lowest set speed: 18 on the dash, which the cruise computer holds as 28 km/h of true speed
CAR_SPEED = 28 * CV.KPH_TO_MS
CAR_CLUSTER = 18 * CV.MPH_TO_MS
# card's statements in Car.state_update, as ast.unparse writes them
UPDATE_V_CRUISE = "self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)"
HOOK = "self.v_cruise_helper.update_low_set_speed(CS_SP)"
INITIALIZE = "self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)"
WRITES = ("CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)", "CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)")
# every item's rules as compiled: the car off, openpilot longitudinal, a TSS2 Toyota. The two settings also need the switch on
SHARED_RULES = [
  {"type": "offroad_only"},
  {"type": "capability", "field": "has_longitudinal_control", "equals": True},
  {"type": "param", "key": "ToyotaEnforceStockLongitudinal", "equals": False},
  {"type": "capability", "field": "toyota_tss2", "equals": True},
]
SWITCH_ON = {"type": "param", "key": SWITCH, "equals": True}
SHARED_YAML_RULES = ["- $ref: '#/macros/offroad'", "- $ref: '#/macros/longitudinal'", "- type: param", "key: ToyotaEnforceStockLongitudinal",
                     "equals: false", "- type: capability", "field: toyota_tss2", "equals: true"]
SWITCH_ON_YAML = ["- type: param", f"key: {SWITCH}", "equals: true"]

DECLARATION = re.compile(r'\{"(\w+)", \{([A-Z_ |]+), ([A-Z]+), "([^"]*)"\}\},')


def _read(path: str) -> str:
  with open(path, encoding="utf-8") as f:
    return f.read()


def declared() -> dict[str, tuple[str, str, str]]:
  """params_keys.h as {key: (flags, type, default)}, for every key declared with a default"""
  return {m.group(1): (m.group(2), m.group(3), m.group(4)) for m in DECLARATION.finditer(_read(PARAMS_KEYS))}


def typed(kind: str, default: str) -> bool | int:
  """a declared default as Params.get(key, return_default=True) returns it (common/params.py CPP_2_PYTHON); the car-start
  keys are BOOL or INT"""
  return default == "1" if kind == "BOOL" else int(default)


def declaration_line(key: str) -> str:
  """the key's line in params_keys.h, as DECLARED says it is written"""
  flags, kind, default = DECLARED[key]
  return '{"' + key + '", {' + ", ".join((flags, kind, '"' + default + '"')) + "}},"


class FakeParams:
  """Params as initialize_params and VCruiseHelperSP read it: get (a stored value, else with return_default the default
  params_keys.h declares, typed, else None) and get_bool. It has no put: a write would raise AttributeError"""

  def __init__(self, **stored):
    self.stored = stored
    self.declared = declared()
    self.default_reads: list[str] = []  # the keys read with return_default=True, in order

  def get(self, key, block=False, return_default=False):
    if return_default:
      self.default_reads.append(key)
    if key in self.stored:
      return self.stored[key]
    if return_default and key in self.declared:
      _, kind, default = self.declared[key]
      return typed(kind, default)
    return None

  def get_bool(self, key, block=False):
    return bool(self.stored.get(key, False))


def make_helper(pcm_cruise: bool = True, pcm_cruise_speed: bool = True) -> VCruiseHelper:
  """card's helper for a car (the default is the Highlander: the car's own cruise holds the set speed). Its Params is the
  fake, and it gets its own copy of the timers dict the module shares between helpers, so no test leaves a trace there"""
  CP = structs.CarParams(pcmCruise=pcm_cruise, openpilotLongitudinalControl=True)
  CP_SP = structs.CarParamsSP(pcmCruiseSpeed=pcm_cruise_speed)
  with patch.object(cruise_ext, "Params", FakeParams), patch.object(cruise_ext, "CRUISE_BUTTON_TIMER", {**cruise_ext.CRUISE_BUTTON_TIMER}):
    return VCruiseHelper(CP, CP_SP)


def car_state(speed: float = CAR_SPEED, cluster: float = CAR_CLUSTER, available: bool = True, events=()) -> car.CarState:
  """carState as a car port reports the cruise: the set speed as true speed and as the dash's number (m/s), lever events"""
  CS = structs.CarState()
  CS.cruiseState.available = available
  CS.cruiseState.speed = speed
  CS.cruiseState.speedCluster = cluster
  CS.buttonEvents = [ButtonEvent(type=button, pressed=pressed) for button, pressed in events]
  return CS


def low_speed(speed: float = 0., cluster: float = 0.) -> custom.CarStateSP:
  """carStateSP with the port's low speed (m/s; 0 = none): the capnp message card passes to the hook"""
  return custom.CarStateSP.new_message(cruiseLowSpeed=speed, cruiseLowSpeedCluster=cluster)


def card_frames(helper: VCruiseHelper, frames, hook: bool) -> list[tuple]:
  """card's cruise statements over carState frames [(carState, carControl.enabled)], with or without the hook (given the
  message of a port that holds no low speed): what card would publish each frame, and the helper's own memory"""
  out = []
  enabled_prev, cs_prev = False, structs.CarState()
  for CS, enabled in frames:
    helper.update_v_cruise(CS, enabled, False)
    if hook:
      helper.update_low_set_speed(low_speed())
    if enabled and not enabled_prev:
      helper.initialize_v_cruise(cs_prev, 40)
    out.append((float(helper.v_cruise_kph), float(helper.v_cruise_cluster_kph), float(helper.v_cruise_kph_last)))
    enabled_prev, cs_prev = enabled, CS
  return out


def drive_frames() -> list[tuple]:
  """a short drive as card sees it: cruise off, main on, an engage on SET, short and held lever presses, the car's own set
  speed at several values (unset 0 and the -1 "no value" case too), a disengage, cruise off"""
  cruising = 40 * CV.KPH_TO_MS
  frames = [(car_state(0., 0., available=False), False), (car_state(0., 0.), False)]
  frames += [(car_state(0., 0., events=[(ButtonType.decelCruise, True)]), False)]
  frames += [(car_state(cruising, cruising, events=[(ButtonType.decelCruise, False)]), True)]
  frames += [(car_state(cruising, cruising), True)] * 3
  frames += [(car_state(cruising, cruising, events=[(ButtonType.accelCruise, True)]), True)]
  frames += [(car_state(cruising, cruising, events=[(ButtonType.accelCruise, False)]), True)]
  frames += [(car_state(cruising, cruising, events=[(ButtonType.decelCruise, True)]), True)]
  frames += [(car_state(cruising, cruising), True)] * 55
  frames += [(car_state(cruising, cruising, events=[(ButtonType.decelCruise, False)]), True)]
  frames += [(car_state(-1., -1.), True), (car_state(0., 0.), True), (car_state(CAR_SPEED, CAR_CLUSTER), True)]
  frames += [(car_state(CAR_SPEED, CAR_CLUSTER), False), (car_state(0., 0., available=False), False)]
  return frames


class TestLowSetSpeedHook(unittest.TestCase):
  def setUp(self):
    self.helper = make_helper()

  def frame(self, CS: car.CarState, CS_SP: custom.CarStateSP) -> tuple:
    """card's two calls for one carState frame: (the ceiling the hook was given, the ceiling after it, the cluster value)"""
    self.helper.update_v_cruise(CS, True, False)
    given, cluster = self.helper.v_cruise_kph, self.helper.v_cruise_cluster_kph
    self.helper.update_low_set_speed(CS_SP)
    self.assertIs(cluster, self.helper.v_cruise_cluster_kph)  # the hook never writes the cluster value
    return given, self.helper.v_cruise_kph, self.helper.v_cruise_cluster_kph

  def test_lowers_the_ceiling_to_the_low_speed(self):
    for low_kph in (27., 20., 12.5, V_CRUISE_MIN + 0.5):
      CS_SP = low_speed(low_kph * CV.KPH_TO_MS)
      given, ceiling, _ = self.frame(car_state(), CS_SP)
      self.assertAlmostEqual(28., given, places=4)
      self.assertEqual(CS_SP.cruiseLowSpeed * CV.MS_TO_KPH, ceiling, low_kph)  # exactly the port's speed, in km/h
      self.assertAlmostEqual(low_kph, ceiling, places=4)

  def test_never_raises_the_ceiling(self):
    for low_kph in (28., 28.5, 60., 255., 300., math.inf):
      given, ceiling, _ = self.frame(car_state(), low_speed(low_kph * CV.KPH_TO_MS))
      self.assertEqual(given, ceiling, low_kph)
    # nor does the floor: a ceiling already below upstream's lowest stays where the car has it
    given, ceiling, _ = self.frame(car_state(speed=5 * CV.KPH_TO_MS), low_speed(1.))
    self.assertAlmostEqual(5., given, places=4)
    self.assertEqual(given, ceiling)

  def test_zero_changes_nothing(self):
    for CS_SP in (custom.CarStateSP.new_message(), low_speed(0.), low_speed(0., CAR_CLUSTER)):
      self.assertEqual(0., CS_SP.cruiseLowSpeed)
      for CS in (car_state(), car_state(100 * CV.KPH_TO_MS, 104 * CV.KPH_TO_MS), car_state(0., 0.), car_state(-1., -1.),
                 car_state(available=False)):
        given, ceiling, _ = self.frame(CS, CS_SP)
        self.assertIs(given, ceiling)  # not even rewritten

  def test_negative_changes_nothing(self):
    for low in (-0.01, -1., -7.5, -math.inf):
      given, ceiling, _ = self.frame(car_state(), low_speed(low))
      self.assertIs(given, ceiling, low)

  def test_not_a_number_changes_nothing(self):
    CS_SP = low_speed(math.nan)
    self.assertTrue(math.isnan(CS_SP.cruiseLowSpeed))  # the message does carry it
    for CS in (car_state(), car_state(0., 0.), car_state(-1., -1.)):
      given, ceiling, _ = self.frame(CS, CS_SP)
      self.assertIs(given, ceiling)

  def test_unset_ceiling_stays_unset(self):
    # cruise main off, and main on with no set speed yet: 255 means "no ceiling", never a speed to lower
    for CS in (car_state(available=False), car_state(0., 0.)):
      given, ceiling, cluster = self.frame(CS, low_speed(17 * CV.MPH_TO_MS, 17 * CV.MPH_TO_MS))
      self.assertEqual((V_CRUISE_UNSET, V_CRUISE_UNSET, V_CRUISE_UNSET), (given, ceiling, cluster))

  def test_no_value_ceiling_stays(self):
    given, ceiling, cluster = self.frame(car_state(-1., -1.), low_speed(17 * CV.MPH_TO_MS, 17 * CV.MPH_TO_MS))
    self.assertEqual((-1, -1, -1), (given, ceiling, cluster))

  def test_floor_is_upstreams_lowest_ceiling(self):
    self.assertEqual((8, 8), (cruise_ext.V_CRUISE_MIN, cruise.V_CRUISE_MIN))
    for low_kph in (0.5, 3.6, 7.99):
      _, ceiling, _ = self.frame(car_state(), low_speed(low_kph * CV.KPH_TO_MS))
      self.assertEqual(V_CRUISE_MIN, ceiling, low_kph)
    _, ceiling, _ = self.frame(car_state(), low_speed(8 * CV.KPH_TO_MS))
    self.assertAlmostEqual(8., ceiling, places=4)
    _, ceiling, _ = self.frame(car_state(), low_speed(8.5 * CV.KPH_TO_MS))
    self.assertAlmostEqual(8.5, ceiling, places=4)

  def test_cluster_value_stays_the_cars_number(self):
    # the dash keeps the car's 18 while the comma holds 17: carState.vCruiseCluster must keep saying what the dash says
    CS = car_state()
    _, ceiling, cluster = self.frame(CS, low_speed(27 * CV.KPH_TO_MS, 17 * CV.MPH_TO_MS))
    self.assertAlmostEqual(27., ceiling, places=4)
    self.assertEqual(CS.cruiseState.speedCluster * CV.MS_TO_KPH, cluster)
    self.assertAlmostEqual(18 * CV.MPH_TO_KPH, cluster, places=4)

  def test_reads_the_message_card_passes(self):
    # card converts the car port's CarStateSP to capnp before the hook: a Float32 field of that builder reads as a float
    CS_SP = convert_to_capnp(structs.CarStateSP(cruiseLowSpeed=20 * CV.KPH_TO_MS, cruiseLowSpeedCluster=13 * CV.MPH_TO_MS))
    self.assertIs(type(custom.CarStateSP.new_message()), type(CS_SP))
    self.assertIs(float, type(CS_SP.cruiseLowSpeed))
    _, ceiling, _ = self.frame(car_state(), CS_SP)
    self.assertAlmostEqual(20., ceiling, places=4)
    # a port that holds nothing (every other car, and this one with the switch off) leaves the fields at 0
    idle = convert_to_capnp(structs.CarStateSP())
    self.assertEqual((0., 0., 0), (idle.cruiseLowSpeed, idle.cruiseLowSpeedCluster, idle.cruiseLowDash))
    given, ceiling, _ = self.frame(car_state(), idle)
    self.assertIs(given, ceiling)

  def test_follows_the_port_frame_by_frame(self):
    # nothing is remembered here: each frame starts from the car's own number, so the frame the port lets go of the low
    # speed ("+" back to 18, cruise off) the ceiling is the car's again
    CS = car_state()
    self.assertAlmostEqual(26., self.frame(CS, low_speed(26 * CV.KPH_TO_MS))[1], places=4)
    self.assertAlmostEqual(25., self.frame(CS, low_speed(25 * CV.KPH_TO_MS))[1], places=4)
    self.assertAlmostEqual(28., self.frame(CS, low_speed())[1], places=4)
    self.assertAlmostEqual(26., self.frame(CS, low_speed(26 * CV.KPH_TO_MS))[1], places=4)
    self.assertEqual(V_CRUISE_UNSET, self.frame(car_state(available=False), low_speed())[1])

  def test_engage_frame_keeps_the_low_ceiling(self):
    # on the frame selfdrived engages, card runs upstream's initialize_v_cruise between the hook and its write: with the
    # car's own cruise it leaves the helper alone (the Highlander's case, RES back to a low speed)
    _, ceiling, cluster = self.frame(car_state(), low_speed(22 * CV.KPH_TO_MS))
    self.helper.initialize_v_cruise(car_state(), 40)
    self.assertIs(ceiling, self.helper.v_cruise_kph)
    self.assertIs(cluster, self.helper.v_cruise_cluster_kph)
    self.assertAlmostEqual(22., self.helper.v_cruise_kph, places=4)

  def test_feature_off_is_the_same_drive_for_every_car(self):
    # the car's own cruise (the Highlander), openpilot's own set speed, and the car's cruise driven through its buttons
    for pcm_cruise, pcm_cruise_speed in ((True, True), (False, True), (True, False)):
      plain = card_frames(make_helper(pcm_cruise, pcm_cruise_speed), drive_frames(), hook=False)
      hooked = card_frames(make_helper(pcm_cruise, pcm_cruise_speed), drive_frames(), hook=True)
      self.assertEqual(plain, hooked, (pcm_cruise, pcm_cruise_speed))
      self.assertGreater(len({ceiling for ceiling, _, _ in plain}), 2, (pcm_cruise, pcm_cruise_speed))  # the drive does move it


class TestCardCall(unittest.TestCase):
  def setUp(self):
    self.src = _read(CARD)
    self.tree = ast.parse(self.src)
    car_class = next(n for n in self.tree.body if isinstance(n, ast.ClassDef) and n.name == "Car")
    self.stmts = next(n for n in car_class.body if isinstance(n, ast.FunctionDef) and n.name == "state_update").body
    self.body = [ast.unparse(s) for s in self.stmts]

  def test_one_call_every_frame(self):
    calls = [n for n in ast.walk(self.tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "update_low_set_speed"]
    self.assertEqual([HOOK], [ast.unparse(c) for c in calls])
    self.assertEqual(1, self.src.count("update_low_set_speed"))
    self.assertEqual(1, self.body.count(HOOK))  # a statement of state_update itself: under no condition
    self.assertIn(MARKER, self.src.splitlines()[calls[0].lineno - 1])

  def test_call_follows_update_v_cruise_directly(self):
    i = self.body.index(UPDATE_V_CRUISE)
    self.assertEqual(HOOK, self.body[i + 1])
    self.assertEqual(self.stmts[i].lineno + 1, self.stmts[i + 1].lineno)  # the very next line
    self.assertEqual(1, self.body.count(UPDATE_V_CRUISE))

  def test_call_reads_capnp_and_comes_before_the_write(self):
    hook = self.body.index(HOOK)
    self.assertLess(self.body.index("CS_SP = convert_to_capnp(CS_SP)"), hook)  # what it reads is the capnp message
    first_write = self.body.index(WRITES[0])
    self.assertEqual(list(WRITES), self.body[first_write:first_write + 2])
    self.assertLess(hook, first_write)
    # only upstream's engage-frame initialise sits in between (test_engage_frame_keeps_the_low_ceiling)
    between = self.stmts[hook + 1:first_write]
    self.assertEqual(["If"], [type(s).__name__ for s in between])
    self.assertEqual([INITIALIZE], [ast.unparse(s) for s in between[0].body])
    self.assertEqual([], between[0].orelse)


class TestParamsKeys(unittest.TestCase):
  def setUp(self):
    self.text = _read(PARAMS_KEYS)
    self.lines = [line.strip() for line in self.text.splitlines()]
    self.declared = declared()

  def test_three_keys_declared_once_with_flags_type_and_default(self):
    for key in KEYS:
      self.assertEqual(1, self.lines.count(declaration_line(key)), key)
      self.assertEqual(1, self.text.count('{"' + key + '",'), key)
    # a key with no declared default would reach the car port's start latch as None
    self.assertEqual(DECLARED, {key: self.declared.get(key) for key in KEYS})

  def test_declared_defaults_are_off_and_five(self):
    defaults = {key: typed(*self.declared[key][1:]) for key in KEYS}
    self.assertEqual({SWITCH: False, FLOOR: 5, EXPERIMENT: False}, defaults)
    self.assertEqual([bool, int, bool], [type(defaults[key]) for key in KEYS])

  def test_experiment_key_is_in_no_backup(self):
    # it makes the comma transmit a frame: a restored backup must never switch it on
    self.assertEqual("PERSISTENT", self.declared[EXPERIMENT][0])
    named = [line for line in self.lines if f'"{EXPERIMENT}"' in line]
    self.assertEqual([declaration_line(EXPERIMENT)], named)  # the one line that names it, and BACKUP is not on it
    for key in (SWITCH, FLOOR):
      self.assertEqual(["PERSISTENT", "BACKUP"], self.declared[key][0].split(" | "), key)
    # and the BACKUP flag is all a restore goes by (sunnylink/backups/manager.py)
    manager = ast.parse(_read(BACKUP_MANAGER))
    apply_config = next(n for n in ast.walk(manager) if isinstance(n, ast.FunctionDef) and n.name == "_apply_config")
    self.assertIn("self.params.all_keys(ParamKeyFlag.BACKUP)", ast.unparse(apply_config))

  def test_marker_above_each_block(self):
    switch, floor, experiment = (self.lines.index(declaration_line(key)) for key in KEYS)
    self.assertEqual(switch + 1, floor)  # the switch and its floor share one comment
    for i in (switch, experiment):
      top = i
      while self.lines[top - 1].startswith("//"):
        top -= 1
      self.assertLess(top, i)
      self.assertTrue(self.lines[top].startswith(f"// {MARKER}"), self.lines[top])


class TestInitializeParams(unittest.TestCase):
  def initialize(self, **stored) -> tuple[dict, FakeParams]:
    """initialize_params over a FakeParams, its cloudlog patched (the torque limit's guard logs there): the values card
    hands the car port's start latch, as one dict in the list's order"""
    params = FakeParams(**stored)
    with patch.object(sp_interfaces, "cloudlog"):
      params_list = sp_interfaces.initialize_params(params)
    self.assertTrue(all(len(d) == 1 for d in params_list), "card hands the latch a list of single-key dicts")
    return {k: v for d in params_list for k, v in d.items()}, params

  def test_three_keys_with_their_typed_defaults(self):
    values, _ = self.initialize()
    self.assertEqual({SWITCH: False, FLOOR: 5, EXPERIMENT: False}, {key: values[key] for key in KEYS})
    self.assertEqual([bool, int, bool], [type(values[key]) for key in KEYS])  # the latch does int(value): never None, never a string

  def test_stored_values_reach_the_latch_as_stored(self):
    stored = {SWITCH: True, FLOOR: 12, EXPERIMENT: True}
    values, _ = self.initialize(**stored)
    self.assertEqual(stored, {key: values[key] for key in KEYS})
    # with or without this build's panda: the torque limit's guard changes its own key only
    values, _ = self.initialize(PandaFwVersion="DEV-1a2b3c4d-DEBUG", GitCommit="1a2b3c4d5e6f708192a3b4c5d6e7f8091a2b3c4d", **stored)
    self.assertEqual(stored, {key: values[key] for key in KEYS})

  def test_each_key_is_read_on_its_own(self):
    # the experiment is the one setting that makes the comma send a frame: it never rides on the switch, nor the switch on it
    values, _ = self.initialize(**{SWITCH: True})
    self.assertEqual({SWITCH: True, FLOOR: 5, EXPERIMENT: False}, {key: values[key] for key in KEYS})
    values, _ = self.initialize(**{EXPERIMENT: True})
    self.assertEqual({SWITCH: False, FLOOR: 5, EXPERIMENT: True}, {key: values[key] for key in KEYS})
    values, _ = self.initialize(**{FLOOR: 9})
    self.assertEqual({SWITCH: False, FLOOR: 9, EXPERIMENT: False}, {key: values[key] for key in KEYS})

  def test_the_six_fields_keep_their_places_and_types(self):
    # a port that lands an upstream field on one of these numbers must renumber ours, not silently collide: the drive
    # logs are read by number
    fields = custom.CarStateSP.schema.fields
    self.assertEqual({"cruiseLeverMinus": (5, "bool"), "cruiseLeverPlus": (6, "bool"), "cruiseLowSpeed": (7, "float32"),
                      "cruiseLowSpeedCluster": (8, "float32"), "cruiseLowMinusPressDEPRECATED": (9, "uint8"),
                      "cruiseLowDash": (10, "uint8")},
                     {name: (fields[name].proto.ordinal.explicit, fields[name].proto.slot.type.which())
                      for name in fields if name.startswith(("cruiseLever", "cruiseLow"))})

  def test_they_sit_before_the_torque_limit_which_stays_last(self):
    values, _ = self.initialize()
    # HL-FIX(handback-permit), changed on purpose: one key was added between them and the torque limit
    # HL-FEAT(angle-steer), changed on purpose: two more keys were added there
    # HL-FEAT(angle-limit), changed on purpose: and a third; HL-FEAT(wheel-limit): and a fourth
    self.assertEqual(["DisengageOnAccelerator", *KEYS, "ToyotaGasReleaseNoBrake", "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel",
                      "ToyotaAngleSteeringForce", "ToyotaAngleSteeringWheel", TORQUE_MAX], list(values)[-10:])
    self.assertEqual(len(values), len(set(values)))

  def test_every_car_start_key_is_declared_with_a_default(self):
    # Params raises on a key params_keys.h does not declare and returns None for one declared without a default: either
    # would stop card at the car start
    values, params = self.initialize()
    self.assertEqual(list(values), params.default_reads)
    for key in values:
      self.assertIn(key, params.declared, key)
      self.assertIn(params.declared[key][1], ("BOOL", "INT"), key)
      self.assertIsNotNone(values[key], key)

  def test_each_key_line_carries_the_marker(self):
    lines = _read(CAR_INTERFACES).splitlines()
    for key in KEYS:
      holders = [line for line in lines if f'"{key}"' in line]
      self.assertEqual(1, len(holders), key)
      self.assertIn(MARKER, holders[0], key)


def yaml_toyota_items(text: str) -> list[tuple[str, list[str]]]:
  """(key, the item's lines after the key line) for every item of the toyota section, in file order (stdlib only)"""
  start = text.index("\n- id: toyota\n")
  end = text.find("\n- id: ", start + 1)
  parts = re.split(r"\n  - key: ", text[start:end if end != -1 else len(text)])
  return [(part.split("\n", 1)[0].strip(), part.split("\n")[1:]) for part in parts[1:]]


def yaml_fields(lines: list[str]) -> dict[str, str]:
  """An item's own scalar fields (4-space keys), in file order. A scalar's continuation lines (deeper indent) fold into
  it with single spaces, as YAML folds them, and a single-quoted scalar is unquoted ('' is one apostrophe). A key with no
  inline value (a rule list) keeps "" and its lines are left out."""
  fields: dict[str, str] = {}
  last = None
  for line in lines:
    if line.strip().startswith("#"):
      continue
    m = re.match(r"^    (\w+):(?: (.*))?$", line)
    if m:
      last = m.group(1)
      fields[last] = m.group(2) or ""
    elif last is not None and fields[last] and line.startswith("      "):
      fields[last] += " " + line.strip()
  return {k: v[1:-1].replace("''", "'") if len(v) > 1 and v[0] == v[-1] == "'" else v for k, v in fields.items()}


def yaml_rules(lines: list[str]) -> list[str]:
  """the stripped lines of an item's enablement list"""
  out = []
  for line in lines[lines.index("    enablement:") + 1:]:
    if not line.startswith(("    - ", "      ")):
      break
    out.append(line.strip())
  return out


def json_items(node):
  """every item (a dict with "key" and "widget") anywhere in settings_ui.json"""
  if isinstance(node, dict):
    if isinstance(node.get("key"), str) and "widget" in node:
      yield node
    for v in node.values():
      yield from json_items(v)
  elif isinstance(node, list):
    for v in node:
      yield from json_items(v)


class TestSettings(unittest.TestCase):
  def setUp(self):
    self.yaml_text = _read(VEHICLE_YAML)
    self.yaml_items = yaml_toyota_items(self.yaml_text)
    self.blocks = dict(self.yaml_items)
    self.schema = json.loads(_read(SETTINGS_JSON))
    self.toyota = self.schema["vehicle_settings"]["toyota"]["items"]
    self.items = {item["key"]: item for item in self.toyota}

  def test_yaml_three_items_follow_the_torque_limit(self):
    keys = [key for key, _ in self.yaml_items]
    i = keys.index(TORQUE_MAX)
    self.assertEqual(list(KEYS), keys[i + 1:i + 4])
    for key in KEYS:
      self.assertEqual(1, self.yaml_text.count(f"- key: {key}\n"), key)

  def test_yaml_fields(self):
    switch, floor, experiment = (yaml_fields(self.blocks[key]) for key in KEYS)
    self.assertEqual(["widget", "needs_onroad_cycle", "title", "description", "enablement"], list(switch))
    self.assertEqual(["widget", "needs_onroad_cycle", "title", "description", "min", "max", "step", "unit", "enablement"], list(floor))
    self.assertEqual(list(switch), list(experiment))
    self.assertEqual(("toggle", "option", "toggle"), (switch["widget"], floor["widget"], experiment["widget"]))
    self.assertEqual(("5", "17", "1", "mph"), (floor["min"], floor["max"], floor["step"], floor["unit"]))
    for key, fields in zip(KEYS, (switch, floor, experiment), strict=True):
      self.assertEqual("true", fields["needs_onroad_cycle"], key)  # read at car start: the web shows the restart badge
      self.assertEqual(TITLES[key], fields["title"], key)
      self.assertNotIn("requires_attestation", "\n".join(self.blocks[key]), key)
      self.assertIn(MARKER, self.blocks[key][0], key)  # the comment under the key line

  def test_yaml_rules(self):
    self.assertEqual(SHARED_YAML_RULES, yaml_rules(self.blocks[SWITCH]))
    for key in (FLOOR, EXPERIMENT):
      self.assertEqual(SHARED_YAML_RULES + SWITCH_ON_YAML, yaml_rules(self.blocks[key]), key)
    for key in KEYS:
      block = "\n".join(self.blocks[key])
      self.assertNotIn("    visibility:", block, key)
      self.assertNotIn("DisengageOnAccelerator", block, key)  # unlike Brake to Hold, the feature does not need it off

  def test_compiled_three_items_follow_the_torque_limit(self):
    keys = [item["key"] for item in self.toyota]
    i = keys.index(TORQUE_MAX)
    self.assertEqual(list(KEYS), keys[i + 1:i + 4])
    holders = [item["key"] for item in json_items(self.schema)]
    for key in KEYS:
      self.assertEqual(1, holders.count(key), key)  # on no other page or brand list

  def test_compiled_fields(self):
    switch, floor, experiment = (self.items[key] for key in KEYS)
    # compile_settings_ui.py's key order: any other field or order means a hand edit
    self.assertEqual(["key", "widget", "needs_onroad_cycle", "title", "description", "enablement"], list(switch))
    self.assertEqual(["key", "widget", "needs_onroad_cycle", "title", "description", "min", "max", "step", "unit", "enablement"], list(floor))
    self.assertEqual(list(switch), list(experiment))
    self.assertEqual(("toggle", "option", "toggle"), (switch["widget"], floor["widget"], experiment["widget"]))
    self.assertEqual((5, 17, 1, "mph"), (floor["min"], floor["max"], floor["step"], floor["unit"]))
    for field in ("min", "max", "step"):
      self.assertIs(int, type(floor[field]), field)
    for key in KEYS:
      self.assertIs(True, self.items[key]["needs_onroad_cycle"], key)
      self.assertNotIn("requires_attestation", self.items[key], key)
      self.assertEqual(TITLES[key], self.items[key]["title"], key)

  def test_compiled_rules(self):
    self.assertEqual(SHARED_RULES, self.items[SWITCH]["enablement"])
    for key in (FLOOR, EXPERIMENT):
      self.assertEqual([*SHARED_RULES, SWITCH_ON], self.items[key]["enablement"], key)  # enabled only with the switch on
    for key in KEYS:
      self.assertNotIn("visibility", self.items[key], key)
      self.assertNotIn("DisengageOnAccelerator", json.dumps(self.items[key]), key)

  def test_compiled_text_is_the_yaml_text(self):
    for key in KEYS:
      fields = yaml_fields(self.blocks[key])
      self.assertEqual(fields["title"], self.items[key]["title"], key)
      self.assertEqual(fields["description"], self.items[key]["description"], key)
      self.assertTrue(self.items[key]["description"].endswith("Takes effect at the next car start."), key)
    self.assertIn("below 18 mph", self.items[SWITCH]["description"])
    # what the driver has to know before the first "+": the car's own number goes up with it, and there is no jump at 18
    self.assertIn("each \"+\" also raises the car's own number", self.items[SWITCH]["description"])
    self.assertIn("the speed never jumps at 18", self.items[SWITCH]["description"])
    self.assertIn("brake or cancel, then press SET while driving at 18 mph or more", self.items[SWITCH]["description"])
    self.assertIn("Highlander Hybrid only.", self.items[SWITCH]["description"])  # the car start latches it on no other car
    self.assertTrue(self.items[EXPERIMENT]["description"].startswith("Experiment, it may do nothing on this car."))

  def test_floor_default_is_inside_the_range(self):
    # the default params_keys.h declares is a value the setting can show, or an untouched setting and the car start disagree
    floor = self.items[FLOOR]
    default = typed(*declared()[FLOOR][1:])
    self.assertTrue(floor["min"] <= default <= floor["max"], default)
    self.assertEqual(0, (default - floor["min"]) % floor["step"])


if __name__ == "__main__":
  unittest.main()
