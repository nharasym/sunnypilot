"""
HL-FEAT(angle-steer): the UI never deletes the owner's torque controller settings while the car is on Angle Steering.

ui_state.py's _enforce_constraints runs five times a second on the UI's params thread and removes EnforceTorqueControl,
NeuralNetworkLateralControl and LateralJerkTorqueController whenever the last CarParams are not torque-steered. With the
Angle Steering switch latched the car is such a car until the switch goes off again, and the settings must still be there
then. ui_state.py imports raylib, which the gate cannot load, so the two methods are compiled from its source and run on
the capnp readers the UI holds, with recording params; the rule itself (sunnypilot/angle_steer/rules.py) is imported.

Covered: the owner's car on torque and on angle steering, the moment at a car start when the UI holds the new CarParams
next to the old CarParamsSP, every other car that is not torque-steered (same removes as before, compared with the method
as it was), no CarParams at all, and a rule that raises (the params thread has no guard of its own).
unittest.TestCase with setUp only; no raylib, no real Params.
"""
import ast
import os
import textwrap
import unittest

import openpilot

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.sunnypilot.car.interfaces import has_bsm
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
from openpilot.cereal import custom, messaging
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.sunnypilot.angle_steer import rules

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
UI_STATE_SP = os.path.join(OPENPILOT, "selfdrive", "ui", "sunnypilot", "ui_state.py")
MARKER = "HL-FEAT(angle-steer)"
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
TORQUE_SETTINGS = ["EnforceTorqueControl", "NeuralNetworkLateralControl", "LateralJerkTorqueController"]  # in the UI's order
OWNER = {"EnforceTorqueControl": True, "LateralJerkTorqueController": True, "NeuralNetworkLateralControl": False}
EXCEPTION = " and (not self._keeps_torque_settings(CP))"


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _methods(names) -> list[ast.FunctionDef]:
  cls = next(n for n in ast.parse(_read(UI_STATE_SP)).body if isinstance(n, ast.ClassDef) and n.name == "UIStateSP")
  found = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
  return [found[name] for name in names]


def _holder(source: str, rule=rules.keeps_torque_settings):
  """A class with ui_state.py's two methods, compiled from `source`, next to the names they use"""
  namespace = {"car": car, "has_bsm": has_bsm, "keeps_torque_settings": rule}
  exec(compile("class Holder:\n" + textwrap.indent(source, "  "), UI_STATE_SP, "exec"), namespace)
  return namespace["Holder"]


SOURCE = "\n\n".join(ast.unparse(m) for m in _methods(("_keeps_torque_settings", "_enforce_constraints")))
BEFORE = SOURCE.replace(EXCEPTION, "")  # _enforce_constraints as it was before this feature


class RecordingParams:
  def __init__(self, **stored):
    self.stored = dict(stored)
    self.removed: list[str] = []

  def get_bool(self, key, block=False):
    return bool(self.stored.get(key, False))

  def put_bool(self, key, value, block=False):
    self.stored[key] = value

  def remove(self, key):
    self.removed.append(key)
    self.stored.pop(key, None)


def readers(name, angle_by_switch=False, flags=0):
  """(CarParams, CarParamsSP) of a real car class the way the UI holds them: capnp readers parsed from the stored bytes"""
  CarInterface = interfaces[name]
  CP = CarInterface.get_params(name, FINGERPRINT, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, name, FINGERPRINT, [], alpha_long=False, is_release_sp=False, docs=False)
  CP_SP.flags |= flags
  if angle_by_switch:
    CP.steerControlType = structs.CarParams.SteerControlType.angle
    CP.lateralTuning.init('pid')
    CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING.value
  return (messaging.log_from_bytes(CP.to_bytes(), car.CarParams),
          messaging.log_from_bytes(convert_to_capnp(CP_SP).to_bytes(), custom.CarParamsSP))


def enforce(CP, CP_SP, source=SOURCE, rule=rules.keeps_torque_settings, **stored):
  """one pass of _enforce_constraints: the keys it removed"""
  ui = _holder(source, rule)()
  ui.params = RecordingParams(**{**OWNER, **stored})
  ui.CP, ui.CP_SP = CP, CP_SP
  ui.has_longitudinal_control = bool(CP.openpilotLongitudinalControl) if CP is not None else False
  ui.has_icbm = False
  ui._enforce_constraints()
  return ui.params.removed


class TestEnforceConstraints(unittest.TestCase):
  def setUp(self):
    self.torque = readers(HIGHLANDER)
    self.angle = readers(HIGHLANDER, angle_by_switch=True)

  def kept(self, removed):
    return [key for key in TORQUE_SETTINGS if key not in removed]

  def test_the_method_before_this_feature_is_the_one_condition_shorter(self):
    self.assertEqual(1, SOURCE.count(EXCEPTION))
    self.assertNotIn("_keeps_torque_settings(CP)", BEFORE.split("def _enforce_constraints")[1])

  def test_torque_steering_keeps_the_three_settings(self):
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(*self.torque)))

  def test_angle_steering_by_the_switch_keeps_them(self):
    self.assertEqual("angle", str(self.angle[0].steerControlType))
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(*self.angle)))
    self.assertEqual(TORQUE_SETTINGS, enforce(*self.angle, source=BEFORE)[:3])  # what happened before: all three deleted

  def test_the_moment_the_ui_holds_the_new_car_params_next_to_the_old_car_params_sp(self):
    # card writes CarParamsPersistent, then CarParamsSPPersistent; the UI can read between the two
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(self.angle[0], self.torque[1])))
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(self.angle[0], None)))
    # and at the first start with the switch off again: torque CarParams next to the angle CarParamsSP
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(self.torque[0], self.angle[1])))

  def test_every_other_car_that_is_not_torque_steered_loses_them_as_before(self):
    cars = (readers("TOYOTA_RAV4_TSS2_2023"), readers("TESLA_MODEL_3"), readers("NISSAN_LEAF"), readers("FORD_BRONCO_SPORT_MK1"),
            readers("TESLA_MODEL_3", flags=ToyotaFlagsSP.ANGLE_STEERING.value),
            (readers("TOYOTA_RAV4_TSS2_2023")[0], None))
    for CP, CP_SP in cars:
      removed = enforce(CP, CP_SP)
      self.assertEqual(TORQUE_SETTINGS, removed[:3], CP.carFingerprint)
      self.assertEqual(enforce(CP, CP_SP, source=BEFORE), removed, CP.carFingerprint)

  def test_every_car_but_the_switchs_gets_the_same_removes_as_before(self):
    for CP, CP_SP in (self.torque, readers("TOYOTA_RAV4_TSS2"), readers("HONDA_CIVIC"), readers("TESLA_MODEL_3"), (None, None),
                      (None, self.angle[1]), (self.torque[0], None)):
      for stored in ({}, {"NeuralNetworkLateralControl": True}, {"AlphaLongitudinalEnabled": True, "IntelligentCruiseButtonManagement": True}):
        name = CP.carFingerprint if CP is not None else None
        self.assertEqual(enforce(CP, CP_SP, source=BEFORE, **stored), enforce(CP, CP_SP, **stored), (name, stored))

  def test_no_car_params_still_clears_them(self):
    self.assertEqual(TORQUE_SETTINGS, enforce(None, None)[:3])

  def test_a_rule_that_raises_keeps_the_settings_and_the_params_thread(self):
    def broken(CP, CP_SP):
      raise RuntimeError("rule")
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(*self.angle, rule=broken)))
    self.assertEqual(TORQUE_SETTINGS, self.kept(enforce(*readers("TESLA_MODEL_3"), rule=broken)))  # nothing is deleted on an error


class TestRuleOnReaders(unittest.TestCase):
  def test_keeps_for_the_switch_only(self):
    torque, angle = readers(HIGHLANDER), readers(HIGHLANDER, angle_by_switch=True)
    self.assertTrue(rules.keeps_torque_settings(*angle))
    self.assertTrue(rules.keeps_torque_settings(angle[0], torque[1]))
    self.assertTrue(rules.keeps_torque_settings(angle[0], None))
    self.assertFalse(rules.keeps_torque_settings(*torque))
    self.assertFalse(rules.keeps_torque_settings(torque[0], angle[1]))
    self.assertFalse(rules.keeps_torque_settings(*readers("TOYOTA_RAV4_TSS2_2023")))  # Toyota's own angle car: no latch
    for name in ("TESLA_MODEL_3", "NISSAN_LEAF"):  # another brand's flags may use the latch's bit for something else
      self.assertFalse(rules.keeps_torque_settings(*readers(name, flags=ToyotaFlagsSP.ANGLE_STEERING.value)), name)

  def test_by_switch_reads_the_flag_from_the_reader(self):
    self.assertTrue(rules.angle_steer_by_switch(*readers(HIGHLANDER, angle_by_switch=True)))
    self.assertFalse(rules.angle_steer_by_switch(*readers(HIGHLANDER)))


class TestSource(unittest.TestCase):
  def setUp(self):
    self.src = _read(UI_STATE_SP)
    self.keeps, self.enforce = _methods(("_keeps_torque_settings", "_enforce_constraints"))

  def test_the_exception_is_in_the_one_place_that_deletes_for_the_control_type(self):
    line = "      if CP.steerControlType != car.CarParams.SteerControlType.torque and not self._keeps_torque_settings(CP):\n"
    self.assertEqual(1, self.src.count(line))
    block = self.src[self.src.index(line):]
    self.assertTrue(block.startswith(line + '        self.params.remove("EnforceTorqueControl")\n'))
    self.assertEqual(1, self.src.count("_keeps_torque_settings(CP)"))
    self.assertEqual(1, self.src.count("steerControlType != car.CarParams.SteerControlType.torque"))

  def test_the_rule_is_asked_with_the_car_params_sp_the_ui_holds_and_cannot_raise(self):
    body = [s for s in self.keeps.body if not (isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant))]
    self.assertEqual(1, len(body))
    self.assertIsInstance(body[0], ast.Try)
    self.assertEqual(["return keeps_torque_settings(CP, self.CP_SP)"], [ast.unparse(s) for s in body[0].body])
    self.assertEqual(["Exception"], [ast.unparse(h.type) for h in body[0].handlers])
    self.assertEqual(["return True"], [ast.unparse(s) for s in body[0].handlers[0].body])

  def test_car_params_sp_is_read_before_the_constraints_run(self):
    update = ast.unparse(_methods(("update_params",))[0])
    self.assertLess(update.index("self.CP_SP = messaging.log_from_bytes(CP_SP_bytes, custom.CarParamsSP)"),
                    update.index("self._enforce_constraints()"))

  def test_imported_and_marked(self):
    self.assertIn(f"from openpilot.sunnypilot.angle_steer.rules import keeps_torque_settings  # {MARKER}", self.src)
    self.assertEqual(3, self.src.count(MARKER))  # the import, the method, the condition


if __name__ == "__main__":
  unittest.main()
