"""
HL-FEAT(torque-cap): the steering torque limit's old-panda guard, from the params to the notice.

The first boot after a deploy can run the OLD panda firmware, which enforces today's 1500 and nothing else, and the
safety-param echo cannot show it. initialize_params (sunnypilot/selfdrive/car/interfaces.py) therefore hands the car-start
latch the stored ToyotaSteerTorqueMax only when the version pandad read from the panda after its flash (PandaFwVersion,
DEV-<hash>-DEBUG) has a middle field of 8 or more lowercase hex characters that starts this build's GitCommit. Anything
else gives 1500, and the start shows "Steering limit held at 1500: panda not updated". The car start runs the real latch
(opendbc setup_interfaces on a real Highlander CarInterface), the real CarSpecificEventsSP and the real alert callback.
Source contracts pin pandad.py's write (after flash_panda() returns, before ./pandad starts, read from the panda after
the flash through its own handle, never stopping pandad) and the key's declaration in params_keys.h.
unittest.TestCase with setUp only (runs under the on-device shim too); FakeParams only, never a real Params write; the
guard's cloudlog is patched (a context manager), so a test run sends nothing to the device's log.
"""
import ast
import os
import sys
import types
import unittest
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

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
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_BASE, torque_cap_from_safety_param, torque_cap_supported
from openpilot.cereal import custom
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.car.interfaces import panda_runs_this_build
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp

EventNameSP = custom.OnroadEventSP.EventName
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
KEY = "ToyotaSteerTorqueMax"
COMMIT = "1a2b3c4d5e6f708192a3b4c5d6e7f8091a2b3c4d"  # a made-up 40-character GitCommit (git rev-parse HEAD)
MATCHING = "DEV-1a2b3c4d-DEBUG"  # the panda build of COMMIT, as panda/SConscript names it (git rev-parse --short=8 HEAD)
HELD_TEXT = "Steering limit held at 1500: panda not updated"  # the big-UI form: one title line

# versions that are not this build's panda: another build, the build-time fallback, the bootstub, nothing read, and every
# near miss of the DEV-<8+ lowercase hex>-DEBUG form
NOT_THIS_BUILD = (
  "DEV-deadbeef-DEBUG",
  "DEV-unknown-DEBUG",
  "unknown",
  "bootstub",
  "",
  "DEV-1a2b3c4-DEBUG",  # 7 characters: too short to name a build
  "DEV-1A2B3C4D-DEBUG",  # uppercase: never git's output
  "DEV-1a2b3c4d-RELEASE",
  "CI-1a2b3c4d-DEBUG",
  " DEV-1a2b3c4d-DEBUG",
  "DEV-1a2b3c4d-DEBUG\n",
  "DEV-1a2b3c4d-DEBUG\x00",
  "DEV-1a2b3c4dz-DEBUG",
  "DEV--DEBUG",
  "DEV-" + COMMIT + "00-DEBUG",  # longer than the commit
  "DEV-2a2b3c4d-DEBUG",  # one character off
)

# the declared defaults of initialize_params' keys (params_keys.h), as Params.get(key, return_default=True) returns them
DEFAULTS = {
  "HyundaiLongitudinalTuning": 0,
  "SubaruStopAndGo": False,
  "SubaruStopAndGoManualParkingBrake": False,
  "TeslaCoopSteering": False,
  "TeslaMadsScreenButton": 0,
  "ToyotaEnforceStockLongitudinal": False,
  "ToyotaStopAndGoHack": False,
  "ToyotaEnhancedBsm": False,
  "ToyotaTSS2Smooth": False,
  "ToyotaStockHudLatOff": True,
  "ToyotaStandstillBrakeHold": False,
  "DisengageOnAccelerator": False,
  "ToyotaLowSetSpeed": False,  # HL-FEAT(low-set-speed): r90's three keys, in the list before the guarded one
  "ToyotaLowSetSpeedFloor": 5,
  "ToyotaLowSetSpeedDash": False,
  "ToyotaGasReleaseNoBrake": False,  # HL-FIX(handback-permit): one key, in the list before the guarded one
  "ToyotaAngleSteering": False,  # HL-FEAT(angle-steer): two keys, in the list before the guarded one
  "ToyotaAngleSteeringTorqueFeel": False,
  "ToyotaAngleSteeringForce": 1500,  # HL-FEAT(angle-limit)
  "ToyotaAngleSteeringWheel": 95,  # HL-FEAT(wheel-limit)
  KEY: TORQUE_CAP_BASE,
}

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
PANDAD = os.path.join(OP, "selfdrive", "pandad", "pandad.py")
PARAMS_KEYS = os.path.join(OP, "common", "params_keys.h")
MANAGER = os.path.join(OP, "system", "manager", "manager.py")


class FakeParams:
  """Params as initialize_params and CarSpecificEventsSP read it, over a dict: get (typed, the declared default with
  return_default, else None for a key never written) and get_bool. It has no put: a write would raise AttributeError"""

  def __init__(self, **stored):
    self.stored = stored

  def get(self, key, return_default=False):
    if key in self.stored:
      return self.stored[key]
    return DEFAULTS.get(key) if return_default else None

  def get_bool(self, key):
    return bool(self.stored.get(key, False))


def initialize(params):
  """initialize_params with its cloudlog patched: (the values card hands the latch, as one dict; the cloudlog mock)"""
  with patch.object(sp_interfaces, "cloudlog") as log:
    params_list = sp_interfaces.initialize_params(params)
  assert all(len(d) == 1 for d in params_list), "card hands the latch a list of single-key dicts"
  return {k: v for d in params_list for k, v in d.items()}, log


def car_start(params, keep_key=True):
  """One car start the way card and selfdrived run it: initialize_params, the latch on a real Highlander CarInterface (the
  owner's hybrid), then selfdrived's first frame through CarSpecificEventsSP, with cap 1 not yet published (the held
  notice never needs it). Returns (CP_SP, the latched L, the notice names of the first frame, their big-UI texts)."""
  values, _ = initialize(params)
  if not keep_key:
    values.pop(KEY)
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in values.items()])
  assert torque_cap_supported(CP)

  sm = {'carControlSP': custom.CarControlSP.new_message().as_reader()}  # cap 1 before its first message: inert, 0
  ces = CarSpecificEventsSP(CP, CP_SP, params=params)  # ty: ignore[invalid-argument-type]
  ces.attach_selfdrived(NS(enabled=False, disengage_on_accelerator=False, events_prev=[], sm=sm))
  CS = structs.CarState()
  events_sp = ces.update(CS, None, Events())
  with patch.object(ev_sp, "IS_MICI", False):
    alerts = events_sp.create_alerts([ev_sp.ET.PERMANENT], [CP, CS, sm, False, 0, None])
  return CP_SP, torque_cap_from_safety_param(CP_SP.safetyParam), list(events_sp.names), [a.alert_text_1 for a in alerts]


class TestGuardRule(unittest.TestCase):
  def test_this_builds_panda(self):
    self.assertTrue(panda_runs_this_build(MATCHING, COMMIT))
    self.assertTrue(panda_runs_this_build("DEV-1a2b3c4d5e-DEBUG", COMMIT))  # git lengthens a short hash that is ambiguous
    self.assertTrue(panda_runs_this_build("DEV-" + COMMIT + "-DEBUG", COMMIT))

  def test_every_other_version_is_not_this_build(self):
    for version in (*NOT_THIS_BUILD, None, b"DEV-1a2b3c4d-DEBUG", 0):
      self.assertFalse(panda_runs_this_build(version, COMMIT), repr(version))

  def test_git_commit_must_name_the_same_build(self):
    for commit in (None, "", "unknown", COMMIT.upper(), COMMIT.encode(), "deadbeef" + COMMIT[8:], COMMIT[:7]):
      self.assertFalse(panda_runs_this_build(MATCHING, commit), repr(commit))


class TestInitializeParams(unittest.TestCase):
  def setUp(self):
    self.r85_keys = ["HyundaiLongitudinalTuning", "SubaruStopAndGo", "SubaruStopAndGoManualParkingBrake", "TeslaCoopSteering",
                     "TeslaMadsScreenButton", "ToyotaEnforceStockLongitudinal", "ToyotaStopAndGoHack", "ToyotaEnhancedBsm",
                     "ToyotaTSS2Smooth", "ToyotaStockHudLatOff", "ToyotaStandstillBrakeHold", "DisengageOnAccelerator"]
    # HL-FEAT(low-set-speed): r90's three keys follow r85's; the guarded key stays last
    self.r90_keys = ["ToyotaLowSetSpeed", "ToyotaLowSetSpeedFloor", "ToyotaLowSetSpeedDash"]
    # HL-FIX(handback-permit): r108's one key follows r90's; the guarded key stays last
    self.r108_keys = ["ToyotaGasReleaseNoBrake"]
    # HL-FEAT(angle-steer): the Angle Steering switch and its sub-setting follow r108's; the guarded key stays last. The
    # same old-panda guard hands them over as off (selfdrive/car/tests/test_angle_steer_guard.py); both are off here
    self.angle_keys = ["ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel", "ToyotaAngleSteeringForce",
                       "ToyotaAngleSteeringWheel"]

  def test_matching_version_passes_the_value(self):
    for value in (1550, 2100, 3800):
      values, log = initialize(FakeParams(ToyotaSteerTorqueMax=value, PandaFwVersion=MATCHING, GitCommit=COMMIT))
      self.assertEqual(value, values[KEY])
      log.event.assert_not_called()

  def test_any_other_version_gives_1500_and_logs_it(self):
    for version in NOT_THIS_BUILD:
      values, log = initialize(FakeParams(ToyotaSteerTorqueMax=2100, PandaFwVersion=version, GitCommit=COMMIT))
      self.assertEqual(TORQUE_CAP_BASE, values[KEY], repr(version))
      log.event.assert_called_once_with("torque_cap_guard", stored=2100, panda_version=version, git_commit=COMMIT)

  def test_missing_version_or_git_commit_gives_1500(self):
    for stored in ({"GitCommit": COMMIT}, {"PandaFwVersion": MATCHING}, {}):
      values, log = initialize(FakeParams(ToyotaSteerTorqueMax=2100, **stored))
      self.assertEqual(TORQUE_CAP_BASE, values[KEY], stored)
      log.event.assert_called_once()

  def test_the_setting_at_1500_logs_nothing(self):
    for stored in ({"PandaFwVersion": "bootstub", "GitCommit": COMMIT}, {}, {KEY: TORQUE_CAP_BASE}):
      values, log = initialize(FakeParams(**stored))
      self.assertEqual(TORQUE_CAP_BASE, values[KEY])
      log.event.assert_not_called()

  def test_the_guard_touches_only_its_own_key(self):
    stored = {"ToyotaEnhancedBsm": True, "ToyotaStandstillBrakeHold": True, "HyundaiLongitudinalTuning": 2, KEY: 2100}
    with_panda, _ = initialize(FakeParams(PandaFwVersion=MATCHING, GitCommit=COMMIT, **stored))
    old_panda, _ = initialize(FakeParams(PandaFwVersion="DEV-deadbeef-DEBUG", GitCommit=COMMIT, **stored))
    others = [*self.r85_keys, *self.r90_keys, *self.r108_keys, *self.angle_keys]
    # r85's keys in r85's order, r90's three, r108's one, Angle Steering's four (HL-FEAT(angle-limit), HL-FEAT(wheel-limit): its
    # two limits are guarded too, but stored at their defaults here), the guarded one last
    self.assertEqual([*others, KEY], list(with_panda))
    self.assertEqual([*others, KEY], list(old_panda))
    for key in others:
      self.assertEqual(with_panda[key], old_panda[key], key)
      self.assertEqual(stored.get(key, DEFAULTS[key]), old_panda[key], key)
    self.assertEqual((2100, TORQUE_CAP_BASE), (with_panda[KEY], old_panda[KEY]))


class TestCarStart(unittest.TestCase):
  def test_matching_panda_latches_the_value(self):
    for value in (1550, 2100, 3800):
      _, limit, names, _ = car_start(FakeParams(ToyotaSteerTorqueMax=value, PandaFwVersion=MATCHING, GitCommit=COMMIT))
      self.assertEqual(value, limit)
      self.assertEqual([], names)  # armed waits for cap 1's first message (test_torque_cap_notices)

  def test_old_panda_holds_1500_with_the_held_notice(self):
    for version in NOT_THIS_BUILD:
      _, limit, names, texts = car_start(FakeParams(ToyotaSteerTorqueMax=2100, PandaFwVersion=version, GitCommit=COMMIT))
      self.assertEqual(TORQUE_CAP_BASE, limit, repr(version))
      self.assertEqual([EventNameSP.torqueCapHeld], names, repr(version))
      self.assertEqual([HELD_TEXT], texts, repr(version))

  def test_missing_version_or_git_commit_holds_1500_with_the_held_notice(self):
    for stored in ({"GitCommit": COMMIT}, {"PandaFwVersion": MATCHING}, {"PandaFwVersion": MATCHING, "GitCommit": ""}, {}):
      _, limit, names, texts = car_start(FakeParams(ToyotaSteerTorqueMax=2100, **stored))
      self.assertEqual(TORQUE_CAP_BASE, limit, stored)
      self.assertEqual([EventNameSP.torqueCapHeld], names, stored)
      self.assertEqual([HELD_TEXT], texts, stored)

  def test_the_setting_at_1500_starts_as_before(self):
    # r85 had no such key at all: the latch must leave CarParamsSP exactly as it was then, with or without this build's panda
    before, _, _, _ = car_start(FakeParams(PandaFwVersion=MATCHING, GitCommit=COMMIT), keep_key=False)
    for stored in ({"PandaFwVersion": MATCHING, "GitCommit": COMMIT}, {"PandaFwVersion": "bootstub"}, {}):
      CP_SP, limit, names, texts = car_start(FakeParams(**stored))
      self.assertEqual((before.safetyParam, before.flags), (CP_SP.safetyParam, CP_SP.flags), stored)
      self.assertEqual((TORQUE_CAP_BASE, [], []), (limit, names, texts), stored)


def _calls(node, name):
  """every call under node to `name`, as a plain name or an attribute"""
  found = []
  for n in ast.walk(node):
    if isinstance(n, ast.Call):
      f = n.func
      if (isinstance(f, ast.Name) and f.id == name) or (isinstance(f, ast.Attribute) and f.attr == name):
        found.append(n)
  return found


def _block_of(node, name):
  """(the statement list, the index) of the statement under node that is a bare call to `name`"""
  for n in ast.walk(node):
    for field in ("body", "orelse", "finalbody"):
      block = getattr(n, field, None)
      if not isinstance(block, list):
        continue
      for i, stmt in enumerate(block):
        if isinstance(stmt, ast.Expr) and _calls(stmt, name) and _calls(stmt, name)[0] is stmt.value:
          return block, i
  raise AssertionError(f"no call statement {name}()")


def fake_pandad(fail=None):
  """stand-ins for the panda handle and Params as write_panda_fw_version uses them, failing at `fail` ("open",
  "get_version" or "put"); every step lands in the returned trace"""
  trace = []

  class Panda:
    def __init__(self, serial):
      if fail == "open":
        raise OSError("no panda")
      trace.append(("open", serial))

    def __enter__(self):
      return self

    def __exit__(self, *exc):
      trace.append(("close",))
      return False

    def get_version(self):
      if fail == "get_version":
        raise RuntimeError("no answer")
      trace.append(("get_version",))
      return MATCHING

  class Params:
    def put(self, key, value, block=False):
      if fail == "put":
        raise RuntimeError("params")
      trace.append(("put", key, value, block))

  return Panda, Params, trace


class TestPandadWrite(unittest.TestCase):
  def setUp(self):
    with open(PANDAD) as f:
      self.src = f.read()
    self.tree = ast.parse(self.src)
    self.fns = {n.name: n for n in ast.walk(self.tree) if isinstance(n, ast.FunctionDef)}

  def helper(self, Panda, Params, cloudlog):
    """pandad.py's write_panda_fw_version, compiled from the source with stand-ins for its three names"""
    ns = {"Panda": Panda, "Params": Params, "cloudlog": cloudlog}
    exec(compile(ast.Module(body=[self.fns["write_panda_fw_version"]], type_ignores=[]), PANDAD, "exec"), ns)
    return ns["write_panda_fw_version"]

  def test_written_after_the_flash_and_before_pandad_starts(self):
    main = self.fns["main"]
    block, i = _block_of(main, "flash_panda")
    write = block[i + 1]
    self.assertTrue(isinstance(write, ast.Expr) and _calls(write, "write_panda_fw_version"), "the write follows flash_panda()")
    self.assertEqual(ast.unparse(block[i].value), ast.unparse(write.value).replace("write_panda_fw_version", "flash_panda"))
    popen = _calls(main, "Popen")
    self.assertEqual(1, len(popen))
    self.assertIn("'./pandad'", ast.unparse(popen[0]))
    later = [j for j, stmt in enumerate(block) if popen[0] in list(ast.walk(stmt))]
    self.assertEqual(1, len(later), "./pandad starts in the same block as the flash")
    self.assertGreater(later[0], i + 1)
    for stmt in block[i + 2:later[0]]:  # only plain assignments in between: nothing can return or skip ahead
      self.assertIsInstance(stmt, ast.Assign, ast.unparse(stmt))
    self.assertEqual(1, len(_calls(main, "write_panda_fw_version")))

  def test_reads_the_panda_after_the_flash_through_its_own_handle(self):
    fn = self.fns["write_panda_fw_version"]
    serial = fn.args.args[0].arg
    opens = _calls(fn, "Panda")
    self.assertEqual(1, len(opens))
    self.assertEqual(serial, ast.unparse(opens[0].args[0]))
    self.assertEqual(1, len(_calls(fn, "get_version")))
    puts = _calls(fn, "put")
    self.assertEqual(1, len(puts))
    self.assertEqual("PandaFwVersion", puts[0].args[0].value)
    self.assertEqual(["block"], [k.arg for k in puts[0].keywords])
    self.assertNotIn("panda_version", {n.id for n in ast.walk(fn) if isinstance(n, ast.Name)})
    # flash_panda keeps its pre-flash version to itself: it writes no key and returns nothing
    flash = self.fns["flash_panda"]
    self.assertNotIn("PandaFwVersion", ast.unparse(flash))
    self.assertEqual([], [r for r in ast.walk(flash) if isinstance(r, ast.Return) and r.value is not None])
    self.assertEqual(1, self.src.count('"PandaFwVersion"'), "one write, in write_panda_fw_version")

  def test_a_failed_read_never_stops_pandad(self):
    fn = self.fns["write_panda_fw_version"]
    body = [s for s in fn.body if not (isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant))]
    self.assertEqual(1, len(body))
    self.assertIsInstance(body[0], ast.Try)
    handlers = body[0].handlers
    self.assertEqual(["Exception"], [ast.unparse(h.type) for h in handlers])
    self.assertEqual([], [n for h in handlers for n in ast.walk(h) if isinstance(n, ast.Raise)])
    self.assertEqual(1, len(_calls(body[0], "put")) - sum(len(_calls(h, "put")) for h in handlers))  # the write is in the try

  def test_the_version_the_panda_reports_is_written(self):
    Panda, Params, trace = fake_pandad()
    log = MagicMock()
    self.assertIsNone(self.helper(Panda, Params, log)("serial-1"))
    self.assertEqual([("open", "serial-1"), ("get_version",), ("close",), ("put", "PandaFwVersion", MATCHING, True)], trace)
    log.exception.assert_not_called()

  def test_a_panda_that_cannot_be_opened_or_read_writes_nothing(self):
    for fail in ("open", "get_version", "put"):
      Panda, Params, trace = fake_pandad(fail)
      log = MagicMock()
      self.helper(Panda, Params, log)("serial-1")  # never raises: pandad goes on to start ./pandad
      self.assertEqual([], [t for t in trace if t[0] == "put"], fail)
      self.assertEqual(fail != "open", ("close",) in trace, fail)  # an opened handle is always closed
      log.exception.assert_called_once_with("pandad.panda_fw_version")


class TestParamsKey(unittest.TestCase):
  def setUp(self):
    with open(PARAMS_KEYS) as f:
      self.lines = [line.strip() for line in f.read().splitlines()]

  def test_cleared_on_manager_start(self):
    self.assertEqual(1, self.lines.count('{"PandaFwVersion", {CLEAR_ON_MANAGER_START, STRING}},'))
    self.assertEqual(1, sum('"PandaFwVersion"' in line for line in self.lines))
    self.assertEqual(1, self.lines.count('{"ToyotaSteerTorqueMax", {PERSISTENT, INT, "1500"}},'))
    # manager_init clears every CLEAR_ON_MANAGER_START key, so a version read on an earlier boot never reaches a start
    with open(MANAGER) as f:
      self.assertIn("params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)", f.read())


if __name__ == "__main__":
  unittest.main()
