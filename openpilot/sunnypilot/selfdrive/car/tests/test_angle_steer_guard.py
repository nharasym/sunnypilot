"""
HL-FEAT(angle-steer): the Angle Steering switch at the car start, on the openpilot side
(sunnypilot/selfdrive/car/interfaces.py).

Two things card does with the switch before the car's own code sees it and after:
- initialize_params hands ToyotaAngleSteering and ToyotaAngleSteeringTorqueFeel to the start latch, and hands both over as
  off unless the panda runs this build (the old-panda guard the steering torque limit uses): an older panda does not know
  the angle rules and would refuse the angle frames. The stored settings are not changed.
- _cleanup_unsupported_params deletes the three torque controller settings on every car that is not torque-steered. Not on
  the car that steers by angle because the switch is latched: there they wait for the switch to go off again.

The latch itself and what goes on the wire are tested in opendbc. TestCarStart runs the real latch on the owner's car class
through the values card hands it, and is skipped while opendbc's latch is not in the tree.
unittest.TestCase with setUp only; FakeParams only, never a real Params; every cloudlog is patched.
"""
import os
import re
import unittest
from unittest.mock import patch

import openpilot

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.sunnypilot.car import interfaces as odbc_sp_interfaces
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP
from opendbc.car.toyota.values import ToyotaSafetyFlags
from openpilot.sunnypilot.angle_steer import rules
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
INTERFACES = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "car", "interfaces.py")
MARKER = "HL-FEAT(angle-steer)"

KEY, FEEL, TORQUE_MAX = "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel", "ToyotaSteerTorqueMax"
FORCE = "ToyotaAngleSteeringForce"  # HL-FEAT(angle-limit)
WHEEL = "ToyotaAngleSteeringWheel"  # HL-FEAT(wheel-limit)
TORQUE_SETTINGS = ["NeuralNetworkLateralControl", "EnforceTorqueControl", "LateralJerkTorqueController"]  # in the order they are removed
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
COMMIT = "1a2b3c4d5e6f708192a3b4c5d6e7f8091a2b3c4d"  # a made-up 40-character GitCommit
MATCHING = "DEV-1a2b3c4d-DEBUG"  # the panda build of COMMIT
THIS_PANDA = {"PandaFwVersion": MATCHING, "GitCommit": COMMIT}
NOT_THIS_BUILD = ("DEV-deadbeef-DEBUG", "DEV-unknown-DEBUG", "unknown", "bootstub", "", "DEV-1a2b3c4-DEBUG", "DEV-2a2b3c4d-DEBUG")


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _declared() -> dict[str, tuple[str, str, str]]:
  """params_keys.h as {key: (flags, type, default)}, for every key declared with a default"""
  found = re.findall(r'\{"(\w+)",\s*\{([^,}]+),\s*(\w+),\s*"([^"]*)"\}\}', _read(PARAMS_KEYS_H))
  return {key: (flags.strip(), typ, default) for key, flags, typ, default in found}


class FakeParams:
  """Params as initialize_params reads it, over a dict and params_keys.h: a stored value, else the declared default with
  return_default (typed as Params returns it), else None. It has no put: a write would raise AttributeError."""

  def __init__(self, **stored):
    self.stored = stored
    self.declared = _declared()

  def get(self, key, return_default=False):
    if key in self.stored:
      return self.stored[key]
    if return_default and key in self.declared:
      _, typ, default = self.declared[key]
      return default == "1" if typ == "BOOL" else int(default) if typ == "INT" else default
    return None


def initialize(**stored):
  """initialize_params with its cloudlog patched: (the values card hands the latch, as one dict; the cloudlog mock)"""
  with patch.object(sp_interfaces, "cloudlog") as log:
    params_list = sp_interfaces.initialize_params(FakeParams(**stored))
  assert all(len(d) == 1 for d in params_list), "card hands the latch a list of single-key dicts"
  return {k: v for d in params_list for k, v in d.items()}, log


def guard_events(log) -> list:
  return [c for c in log.event.call_args_list if c.args[0] == "angle_steer_guard"]


def car_start(drop=(), **stored):
  """One car start the way card runs it: initialize_params, then the real latch on a real Highlander CarInterface.
  `drop` takes keys out of the list first: the list as it was before this feature."""
  values, _ = initialize(**stored)
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  odbc_sp_interfaces.setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in values.items() if k not in drop])
  return CP, CP_SP


class TestInitializeParams(unittest.TestCase):
  def test_both_keys_reach_the_latch_once_before_the_torque_limit(self):
    values, _ = initialize()
    keys = list(values)
    self.assertEqual((1, 1), (keys.count(KEY), keys.count(FEEL)))
    self.assertEqual(["ToyotaGasReleaseNoBrake", KEY, FEEL, FORCE, WHEEL, TORQUE_MAX], keys[-6:])  # HL-FEAT(wheel-limit): WHEEL is new
    self.assertIs(False, values[KEY])   # the declared default, not None: the latch does int(value) == 1
    self.assertIs(False, values[FEEL])

  def test_this_builds_panda_passes_the_stored_switches(self):
    for switch, feel in ((True, False), (True, True), (False, True), (False, False)):
      values, log = initialize(**{KEY: switch, FEEL: feel}, **THIS_PANDA)
      self.assertEqual((switch, feel), (values[KEY], values[FEEL]))
      self.assertEqual([], guard_events(log))

  def test_any_other_panda_hands_both_over_as_off_and_logs_it(self):
    for version in NOT_THIS_BUILD:
      for feel in (False, True):
        values, log = initialize(**{KEY: True, FEEL: feel}, PandaFwVersion=version, GitCommit=COMMIT)
        self.assertEqual((False, False), (values[KEY], values[FEEL]), repr(version))
        log.event.assert_called_once_with("angle_steer_guard", stored=True, torque_feel=feel, panda_version=version, git_commit=COMMIT)

  def test_a_missing_version_or_git_commit_hands_both_over_as_off(self):
    for stored in ({"GitCommit": COMMIT}, {"PandaFwVersion": MATCHING}, {"PandaFwVersion": MATCHING, "GitCommit": ""}, {}):
      values, log = initialize(**{KEY: True, FEEL: True}, **stored)
      self.assertEqual((False, False), (values[KEY], values[FEEL]), stored)
      self.assertEqual(1, len(guard_events(log)), stored)

  def test_the_switch_off_logs_nothing(self):
    for stored in ({"PandaFwVersion": "bootstub", "GitCommit": COMMIT}, {}, {KEY: False}, {FEEL: True}):
      values, log = initialize(**stored)
      self.assertEqual((False, False), (values[KEY], values[FEEL]), stored)
      log.event.assert_not_called()

  def test_the_guard_touches_only_the_switch_and_the_torque_limit(self):
    stored = {"ToyotaEnhancedBsm": True, "ToyotaStandstillBrakeHold": True, "ToyotaGasReleaseNoBrake": True, KEY: True, FEEL: True}
    with_panda, _ = initialize(**stored, **THIS_PANDA)
    old_panda, _ = initialize(**stored, PandaFwVersion="DEV-deadbeef-DEBUG", GitCommit=COMMIT)
    self.assertEqual(list(with_panda), list(old_panda))
    differ = [key for key in with_panda if with_panda[key] != old_panda[key]]
    self.assertEqual([KEY, FEEL], differ)

  def test_both_guards_log_their_own_event(self):
    _, log = initialize(**{KEY: True, TORQUE_MAX: 2100}, PandaFwVersion="bootstub", GitCommit=COMMIT)
    self.assertEqual(["torque_cap_guard", "angle_steer_guard"], [c.args[0] for c in log.event.call_args_list])

  def test_nothing_in_openpilot_switches_it_on(self):
    # the only writers are the two rows of the comma 4 screen (BigParamControl, on a tap) and sunnylink
    writers = []
    for root, dirs, files in os.walk(OPENPILOT):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "third_party", ".git")]
      for name in files:
        if name.endswith(".py") and re.search(r"put(_bool)?(_nonblocking)?\(\s*['\"]" + KEY, _read(os.path.join(root, name))):
          writers.append(name)
    self.assertEqual([], writers)

  def test_marked(self):
    src = _read(INTERFACES)
    self.assertIn(f"  # {MARKER}: a car that steers by angle only because", src)   # the cleanup's exception
    self.assertIn(f"    # {MARKER}: the same guard for Angle Steering.", src)
    self.assertIn(f'    "{KEY}",  # {MARKER}', src)
    self.assertIn(f'    "{FEEL}",  # {MARKER}', src)
    self.assertIn(f"from openpilot.sunnypilot.angle_steer.rules import keeps_torque_settings  # {MARKER}", src)


class TestCarStart(unittest.TestCase):
  def setUp(self):
    if not hasattr(odbc_sp_interfaces, "_initialize_toyota_angle_steer"):
      self.skipTest("opendbc's Angle Steering latch is not in this tree yet")

  def summary(self, CP, CP_SP):
    return CP.to_dict(), CP_SP.flags, CP_SP.safetyParam

  def test_default_is_torque_steering(self):
    CP, CP_SP = car_start(**THIS_PANDA)
    self.assertEqual("torque", str(CP.steerControlType))
    self.assertEqual(0, CP_SP.flags & (ToyotaFlagsSP.ANGLE_STEERING | ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
    self.assertFalse(rules.angle_steer_by_switch(CP, CP_SP))

  def test_the_switch_off_is_the_start_from_before_the_switch_existed(self):
    before = self.summary(*car_start(drop=(KEY, FEEL), **THIS_PANDA))
    for stored in ({}, {KEY: False}, {KEY: False, FEEL: True}):
      self.assertEqual(before, self.summary(*car_start(**stored, **THIS_PANDA)), stored)

  def test_on_with_this_builds_panda_is_an_angle_car(self):
    CP, CP_SP = car_start(**{KEY: True}, **THIS_PANDA)
    self.assertEqual(("angle", "pid"), (str(CP.steerControlType), CP.lateralTuning.which()))
    self.assertTrue(CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)
    self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.ANGLE_STEERING)
    self.assertEqual(ToyotaFlagsSP.ANGLE_STEERING, CP_SP.flags & (ToyotaFlagsSP.ANGLE_STEERING | ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
    self.assertTrue(rules.angle_steer_by_switch(CP, CP_SP))
    self.assertTrue(rules.angle_steer_route(CP))

  def test_the_sub_setting_rides_on_the_switch(self):
    _, CP_SP = car_start(**{KEY: True, FEEL: True}, **THIS_PANDA)
    both = ToyotaFlagsSP.ANGLE_STEERING | ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL
    self.assertEqual(both, CP_SP.flags & both)
    self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL)

  def test_on_with_an_older_panda_is_the_start_with_the_switch_off(self):
    off = self.summary(*car_start(**THIS_PANDA))
    for version in NOT_THIS_BUILD:
      for feel in (False, True):
        CP, CP_SP = car_start(**{KEY: True, FEEL: feel}, PandaFwVersion=version, GitCommit=COMMIT)
        self.assertEqual(off, self.summary(CP, CP_SP), repr(version))
        self.assertFalse(rules.angle_steer_by_switch(CP, CP_SP))
    self.assertEqual(off, self.summary(*car_start(**{KEY: True, FEEL: True})))  # no version, no GitCommit


class RecordingParams:
  """Params as _cleanup_unsupported_params uses it: bools over a dict, every write recorded."""

  def __init__(self, **stored):
    self.stored = stored
    self.removed: list[str] = []
    self.put_keys: list[str] = []

  def get_bool(self, key, block=False):
    return bool(self.stored.get(key, False))

  def get(self, key, block=False, return_default=False):
    return self.stored.get(key)

  def put_bool(self, key, value, block=False):
    self.put_keys.append(key)
    self.stored[key] = value

  put = put_bool

  def remove(self, key):
    self.removed.append(key)
    self.stored.pop(key, None)


def real_car(name, angle_by_switch=False, flags=0):
  """(CarParams, CarParamsSP) of a real car class, as card holds them when it cleans up"""
  CarInterface = interfaces[name]
  CP = CarInterface.get_params(name, FINGERPRINT, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, name, FINGERPRINT, [], alpha_long=False, is_release_sp=False, docs=False)
  CP_SP.flags |= flags
  if angle_by_switch:
    CP.steerControlType = structs.CarParams.SteerControlType.angle
    CP.lateralTuning.init('pid')
    CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING.value
  return CP, CP_SP


def cleanup(CP, CP_SP, **stored):
  """_cleanup_unsupported_params on recording params: (the keys it removed, the params)"""
  params = RecordingParams(**stored)
  with patch.object(sp_interfaces, "cloudlog"):
    sp_interfaces._cleanup_unsupported_params(CP, CP_SP, params)
  return params.removed, params


OWNER = {"EnforceTorqueControl": True, "LateralJerkTorqueController": True, "NeuralNetworkLateralControl": False, "TorqueControlTune": 0.0}


class TestCleanup(unittest.TestCase):
  def test_the_owners_car_on_torque_steering_loses_nothing(self):
    removed, params = cleanup(*real_car(HIGHLANDER), **OWNER)
    self.assertEqual([], [key for key in removed if key in TORQUE_SETTINGS])
    self.assertEqual(OWNER, {key: params.stored.get(key) for key in OWNER})

  def test_the_owners_car_on_angle_steering_keeps_the_three_settings(self):
    torque_removed, _ = cleanup(*real_car(HIGHLANDER), **OWNER)
    removed, params = cleanup(*real_car(HIGHLANDER, angle_by_switch=True), **OWNER)
    self.assertEqual(torque_removed, removed)  # the cleanup removes exactly what it removes on torque steering
    self.assertEqual(OWNER, {key: params.stored.get(key) for key in OWNER})
    self.assertEqual([], params.put_keys)

  def test_every_other_car_that_is_not_torque_steered_still_loses_them(self):
    cars = (real_car("TOYOTA_RAV4_TSS2_2023"),      # Toyota's own angle car: the brand, but no latch
            real_car("TESLA_MODEL_3"), real_car("NISSAN_LEAF"), real_car("FORD_BRONCO_SPORT_MK1"),
            # another brand's angle car whose own flags use the latch's bit
            real_car("TESLA_MODEL_3", flags=ToyotaFlagsSP.ANGLE_STEERING.value))
    for CP, CP_SP in cars:
      self.assertNotEqual("torque", str(CP.steerControlType), CP.carFingerprint)
      removed, params = cleanup(CP, CP_SP, **OWNER)
      self.assertEqual(TORQUE_SETTINGS, removed[:3], CP.carFingerprint)
      self.assertEqual([], [key for key in TORQUE_SETTINGS if key in params.stored], CP.carFingerprint)

  def test_a_curvature_car_still_loses_them(self):
    CP, CP_SP = real_car(HIGHLANDER, flags=ToyotaFlagsSP.ANGLE_STEERING.value)
    CP.steerControlType = structs.CarParams.SteerControlType.curvature  # the flag alone, without angle steering, is not the mode
    removed, _ = cleanup(CP, CP_SP, **OWNER)
    self.assertEqual(TORQUE_SETTINGS, removed[:3])

  def test_the_rule_for_two_settings_that_exclude_each_other_is_unchanged(self):
    both = {"LateralJerkTorqueController": True, "NeuralNetworkLateralControl": True, "EnforceTorqueControl": True}
    for car_now in (real_car(HIGHLANDER), real_car(HIGHLANDER, angle_by_switch=True)):
      _, params = cleanup(*car_now, **both)
      self.assertEqual(["LateralJerkTorqueController", "NeuralNetworkLateralControl"], params.put_keys)
      self.assertEqual({"LateralJerkTorqueController": False, "NeuralNetworkLateralControl": False, "EnforceTorqueControl": True}, params.stored)

  def test_nothing_reads_the_torque_settings_to_steer_on_an_angle_start(self):
    # what makes keeping them safe: with the settings stored on, the two readers at the car start still answer "off"
    CP, CP_SP = real_car(HIGHLANDER, angle_by_switch=True)
    params = RecordingParams(**{**OWNER, "NeuralNetworkLateralControl": True})
    self.assertFalse(sp_interfaces._enforce_torque_lateral_control(CP, params))
    with patch.object(sp_interfaces, "cloudlog"):
      self.assertFalse(sp_interfaces._initialize_neural_network_lateral_control(CP, CP_SP, params))
    self.assertEqual("pid", CP.lateralTuning.which())


class TestRules(unittest.TestCase):
  """sunnypilot/angle_steer/rules.py on what card holds (a CarParams builder and the CarParamsSP dataclass)"""

  def test_by_switch_needs_the_brand_the_control_type_and_the_flag(self):
    self.assertTrue(rules.angle_steer_by_switch(*real_car(HIGHLANDER, angle_by_switch=True)))
    self.assertFalse(rules.angle_steer_by_switch(*real_car(HIGHLANDER)))
    CP, CP_SP = real_car(HIGHLANDER, flags=ToyotaFlagsSP.ANGLE_STEERING.value)     # the flag on a torque start
    self.assertFalse(rules.angle_steer_by_switch(CP, CP_SP))
    CP, CP_SP = real_car(HIGHLANDER, angle_by_switch=True)
    CP_SP.flags &= ~ToyotaFlagsSP.ANGLE_STEERING.value                             # angle without the flag
    self.assertFalse(rules.angle_steer_by_switch(CP, CP_SP))
    self.assertFalse(rules.angle_steer_by_switch(*real_car("TESLA_MODEL_3", flags=ToyotaFlagsSP.ANGLE_STEERING.value)))
    self.assertFalse(rules.angle_steer_by_switch(*real_car("TOYOTA_RAV4_TSS2_2023")))

  def test_both_deleters_follow_the_latchs_flag_on_any_toyota(self):
    # if the latch is ever widened to another Toyota, the settings are kept there too without a change in the rule
    CP, CP_SP = real_car("TOYOTA_RAV4_TSS2", angle_by_switch=True)
    self.assertFalse(rules.angle_steer_route(CP))
    self.assertTrue(rules.keeps_torque_settings(CP, CP_SP))
    removed, _ = cleanup(CP, CP_SP, **OWNER)
    self.assertEqual([], [key for key in removed if key in TORQUE_SETTINGS])

  def test_missing_car_params_are_false(self):
    CP, CP_SP = real_car(HIGHLANDER, angle_by_switch=True)
    self.assertFalse(rules.angle_steer_by_switch(None, CP_SP))
    self.assertFalse(rules.angle_steer_by_switch(CP, None))
    self.assertFalse(rules.keeps_torque_settings(None, None))
    self.assertFalse(rules.keeps_torque_settings(None, CP_SP))

  def test_the_platform_is_the_one_the_latch_acts_on(self):
    self.assertEqual(HIGHLANDER, rules.PLATFORM)
    self.assertEqual("toyota", rules.BRAND)
    CP = car.CarParams.new_message(carFingerprint=HIGHLANDER, brand="toyota")
    self.assertFalse(rules.angle_steer_route(CP))
    CP.steerControlType = structs.CarParams.SteerControlType.angle
    self.assertTrue(rules.angle_steer_route(CP))
    self.assertTrue(rules.angle_steer_route(CP.as_reader()))


if __name__ == "__main__":
  unittest.main()
