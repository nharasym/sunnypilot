"""
HL-FEAT(angle-steer): a car steered by angle never gets a torque controller, whatever torque settings are stored.

controlsd picks the lateral controller from CarParams (angle -> LatControlAngle) and then lets sunnypilot swap it:
ControlsExt.initialize_lateral_control puts the torque v0 controller in for a torque tune with a stored TorqueControlTune
0.0, which is what the owner's car stores. That swap looked at the tune alone. With the Angle Steering switch the owner's
torque settings stay stored while the car steers by angle, so the swap now tests the control type first.

The selection is run the way controlsd runs it: its own statements (the if/elif chain and the ControlsExt call) are compiled
from controlsd.py and executed on real CarParams readers with the owner's stored settings. The method as it was before
this feature is rebuilt from the source (the new test removed) to show what it did on such a car and that a torque-steered
car gets exactly the controller it got.
Like test_torque_selection.py: every Params() is the FakeParams below (writes are recorded and must be none),
ControlsExt.__init__ is not called (it blocks on CarParamsSP). Plain unittest.
"""
import ast
import os
import types
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import openpilot

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls import controlsd_ext
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib import latcontrol_torque_ext, latcontrol_torque_ext_override, latcontrol_torque_jerk_aware
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc import nnlc as nnlc_mod

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
CONTROLSD = os.path.join(OPENPILOT, "selfdrive", "controls", "controlsd.py")
CONTROLSD_EXT = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")
MARKER = "HL-FEAT(angle-steer)"
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
# the owner's settings, as the device stores them, and as they stay stored through an angle period
OWNER = {"EnforceTorqueControl": True, "TorqueControlTune": 0.0, "LateralJerkTorqueController": True, "NeuralNetworkLateralControl": False}


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


class FakeParams:
  """dict-backed stand-in for every Params() in the controllers and in controlsd_ext; records writes"""
  writes: list = []

  def __init__(self, values):
    self.values = values

  def get_bool(self, key, *a, **k):
    return bool(self.values.get(key, False))

  def get(self, key, *a, **k):
    return self.values.get(key)

  def put_bool(self, key, value, *a, **k):
    FakeParams.writes.append(key)

  put = put_bool

  def remove(self, key):
    FakeParams.writes.append(key)


def _controlsd_selection():
  """controlsd's own selection: the chain that builds self.LaC from CarParams and the ControlsExt call after it"""
  cls = next(n for n in ast.parse(_read(CONTROLSD)).body if isinstance(n, ast.ClassDef) and n.name == "Controls")
  init = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "__init__")
  stmts = [ast.unparse(s) for s in init.body]
  last = stmts.index("self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)")
  assert stmts[last - 1].startswith("if self.CP.steerControlType == car.CarParams.SteerControlType.angle:\n    self.LaC = LatControlAngle("), stmts[last - 1]
  return stmts[last - 1:last + 1], compile(ast.Module(body=init.body[last - 1:last + 1], type_ignores=[]), CONTROLSD, "exec")


def _method():
  cls = next(n for n in ast.parse(_read(CONTROLSD_EXT)).body if isinstance(n, ast.ClassDef) and n.name == "ControlsExt")
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "initialize_lateral_control")


def _method_before():
  """initialize_lateral_control as it was before this feature: the same method without its first statement"""
  fn = _method()
  old = ast.FunctionDef(name=fn.name, args=fn.args, body=fn.body[1:], decorator_list=[], returns=None, type_params=[])
  namespace = dict(vars(controlsd_ext))
  exec(compile(ast.fix_missing_locations(ast.Module(body=[old], type_ignores=[])), CONTROLSD_EXT, "exec"), namespace)
  return namespace["initialize_lateral_control"]


SELECTION_STMTS, SELECTION = _controlsd_selection()


def highlander(angle=False, keep_torque_tune=False):
  """(CarParams, CarParamsSP, CarInterface) of the owner's car class; the angle start as the latch leaves it, or (the case
  the new test closes) an angle start that still carries its torque tune"""
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_non_essential_params(HIGHLANDER)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, HIGHLANDER)
  CI = CarInterface(CP, CP_SP)  # the torque car's interface: the torque controllers read its torque functions
  if angle:
    CP.steerControlType = structs.CarParams.SteerControlType.angle
    CP.steerActuatorDelay, CP.steerLimitTimer = 0.18, 0.8
    CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING.value
    if not keep_torque_tune:
      CP.lateralTuning.init('pid')
  return CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI


def select(CP, CP_SP, CI, values, method=None):
  """controlsd's selection on these CarParams with these stored settings: (the controller it ends with, the one it built)"""
  built = {}

  class Ext:
    @staticmethod
    def initialize_lateral_control(controls, lac, CI, dt):
      built["lac"] = lac
      return (method or ControlsExt.initialize_lateral_control)(controls, lac, CI, dt)

  controls = types.SimpleNamespace(params=FakeParams(values), CP=CP, CP_SP=CP_SP, CI=CI)
  namespace = {"self": controls, "car": car, "DT_CTRL": DT_CTRL, "ControlsExt": Ext, "LatControlAngle": LatControlAngle,
               "LatControlCurvature": LatControlCurvature, "LatControlPID": LatControlPID, "LatControlTorque": LatControlTorque}
  with ExitStack() as stack:
    for mod in (latcontrol_torque_jerk_aware, nnlc_mod, latcontrol_torque_ext_override, latcontrol_torque_ext):
      if hasattr(mod, "Params"):
        stack.enter_context(patch.object(mod, "Params", lambda *a, **k: FakeParams(values)))
    exec(SELECTION, namespace)
  return controls.LaC, built["lac"]


class TestAngleSteerSelection(unittest.TestCase):
  def setUp(self):
    FakeParams.writes = []

  def test_the_selection_run_here_is_controlsds(self):
    self.assertEqual(2, len(SELECTION_STMTS))
    for controller in ("LatControlAngle(", "LatControlCurvature(", "LatControlPID(", "LatControlTorque("):
      self.assertIn(controller, SELECTION_STMTS[0])

  def test_angle_start_with_the_owners_torque_settings_gets_the_angle_controller(self):
    chosen, built = select(*highlander(angle=True), dict(OWNER))
    self.assertIs(type(chosen), LatControlAngle)
    self.assertIs(chosen, built)
    self.assertEqual(0.8, round(chosen.sat_limit, 6))

  def test_angle_start_that_still_carries_a_torque_tune_gets_the_angle_controller(self):
    CP, CP_SP, CI = highlander(angle=True, keep_torque_tune=True)
    self.assertEqual(("angle", "torque"), (str(CP.steerControlType), CP.lateralTuning.which()))
    chosen, built = select(CP, CP_SP, CI, dict(OWNER))
    self.assertIs(type(chosen), LatControlAngle)
    self.assertIs(chosen, built)

  def test_before_this_feature_that_car_got_the_torque_controller(self):
    # the hole: a torque tune and the stored 0.0 were enough, the control type was never asked
    chosen, built = select(*highlander(angle=True, keep_torque_tune=True), dict(OWNER), method=_method_before())
    self.assertIs(type(built), LatControlAngle)
    self.assertIs(type(chosen), LatControlTorqueV0)

  def test_every_stored_tune_leaves_the_angle_controller(self):
    for values in (dict(OWNER), {**OWNER, "TorqueControlTune": 1.0}, {**OWNER, "NeuralNetworkLateralControl": True}, {}):
      for keep in (False, True):
        chosen, built = select(*highlander(angle=True, keep_torque_tune=keep), values)
        self.assertIs(chosen, built, (values, keep))
        self.assertIs(type(chosen), LatControlAngle, (values, keep))

  def test_a_curvature_car_with_a_torque_tune_keeps_its_controller(self):
    CarInterface = interfaces[HIGHLANDER]
    CP = CarInterface.get_non_essential_params(HIGHLANDER)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HIGHLANDER)
    CI = CarInterface(CP, CP_SP)
    CP.steerControlType = structs.CarParams.SteerControlType.curvature
    chosen, built = select(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, dict(OWNER))
    self.assertIs(chosen, built)
    self.assertIs(type(chosen), LatControlCurvature)

  def test_torque_steering_selects_what_it_selected_before(self):
    before = _method_before()
    for values, expected in ((dict(OWNER), LatControlTorqueV0), ({**OWNER, "TorqueControlTune": 1.0}, LatControlTorque),
                             ({k: v for k, v in OWNER.items() if k != "TorqueControlTune"}, LatControlTorque), ({}, LatControlTorque)):
      now, built = select(*highlander(), values)
      then, _ = select(*highlander(), values, method=before)
      self.assertIs(type(now), expected, values)
      self.assertIs(type(then), expected, values)
      self.assertEqual(now is built, expected is LatControlTorque, values)

  def test_device_params_untouched(self):
    for car_now in (highlander(), highlander(angle=True), highlander(angle=True, keep_torque_tune=True)):
      select(*car_now, dict(OWNER))
    self.assertEqual(FakeParams.writes, [])


class TestSource(unittest.TestCase):
  def test_the_control_type_is_asked_first(self):
    body = [ast.unparse(s) for s in _method().body]
    self.assertEqual(["if self.CP.steerControlType != structs.CarParams.SteerControlType.torque:\n    return lac",
                      "if self.CP.lateralTuning.which() == 'torque' and self.params.get('TorqueControlTune') == 0.0:\n" +
                      "    return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)",
                      "return lac"], body)

  def test_marked(self):
    src = _read(CONTROLSD_EXT)
    i = src.index("    if self.CP.steerControlType != structs.CarParams.SteerControlType.torque:")
    self.assertIn(f"# {MARKER}", src[src.rindex("  def initialize_lateral_control", 0, i):i])
    self.assertEqual(1, src.count(MARKER))


if __name__ == "__main__":
  unittest.main()
