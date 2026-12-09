"""
HL-TEST(torque-selection): the owner's steering stack is selected on r75 exactly as on r74.

Seeds the owner's lateral params (EnforceTorqueControl=1, TorqueControlTune=0.0, LateralJerkTorqueController=1,
NeuralNetworkLateralControl=0) into a dict-backed FakeParams and runs ControlsExt.initialize_lateral_control, the one
selection controlsd makes (controlsd.py: `self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)`),
on the real TOYOTA_HIGHLANDER_TSS2 CarInterface. Asserts: the class is sunnypilot's torque v0 (LatControlTorqueV0, which wraps
LatControlTorqueExt), LJTC on, NNLC off, and after one frame the HL-FIX(ljtc-speed-gain) branch has run (extension._pid is the
v0 PID). sunnypilot #2169 (r75) made v0 depend on a STORED TorqueControlTune 0.0 instead of EnforceTorqueControl: the device
stores "0.0" (raw 302e30), so the result is the same; this test pins that.

Never touches the device's params: every Params() the controllers build is the FakeParams below (writes are recorded and must
be none), ControlsExt.__init__ is NOT called (it blocks on CarParamsSP) and setup_interfaces() is NOT called (it removes params
on the device). Plain unittest, no pytest fixtures, so the on-device gate can run it.

Draft written by the r75 torque investigation (2026-12-08); smoke-tested read-only against the r74 tree. The port drops it into
openpilot/sunnypilot/selfdrive/controls/lib/tests/test_torque_selection.py and runs it on the r75 worktree (needs the
openpilot/sunnypilot/neural_network_data submodule checked out, like test_latcontrol_torque_ext.py).
"""
import math
import types
import unittest
from contextlib import ExitStack
from unittest.mock import patch

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque as LatControlTorqueV1
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib import latcontrol_torque_ext, latcontrol_torque_ext_override, latcontrol_torque_jerk_aware
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext import LatControlTorqueExt
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import INTERP_SPEEDS, KP_INTERP, VERSION as V0_VERSION
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc import nnlc as nnlc_mod

CAR = TOYOTA.TOYOTA_HIGHLANDER_TSS2
LAT_DELAY = 0.3
# the owner's settings, as the device stores them (~/rlogs/deploy_r73_chain.log, "owner params before the deploy")
OWNER = {"EnforceTorqueControl": True, "TorqueControlTune": 0.0, "LateralJerkTorqueController": True, "NeuralNetworkLateralControl": False}


class FakeParams:
  """dict-backed stand-in for every Params() in the controllers and in controlsd_ext; records writes so the test can prove there are none"""
  writes: list = []

  def __init__(self, values):
    self.values = values

  def get_bool(self, key, *a, **k):
    return bool(self.values.get(key, False))

  def get(self, key, *a, **k):
    return self.values.get(key)  # like the real Params.get without return_default: None when the key is absent

  def put_bool(self, key, value, *a, **k):
    FakeParams.writes.append(key)

  put = put_nonblocking = put_bool_nonblocking = put_bool

  def remove(self, key):
    FakeParams.writes.append(key)


def _model_v2():
  m = messaging.new_message('modelV2').modelV2
  n = len(ModelConstants.T_IDXS)
  for name in ("position", "orientation", "velocity", "acceleration"):
    xyz = log.XYZTData.new_message()
    xyz.x = [0.0] * n
    xyz.y = [0.0] * n
    setattr(m, name, xyz)
  return m


def select(values):
  """what controlsd does at start: build the stock torque controller, then let controlsd_ext pick the final one"""
  CarInterface = interfaces[CAR]
  CP = CarInterface.get_non_essential_params(CAR)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR)
  CI = CarInterface(CP, CP_SP)
  CP_r, CP_SP_r = CP.as_reader(), convert_to_capnp(CP_SP).as_reader()
  with ExitStack() as stack:
    for mod in (latcontrol_torque_jerk_aware, nnlc_mod, latcontrol_torque_ext_override, latcontrol_torque_ext):
      if hasattr(mod, "Params"):
        stack.enter_context(patch.object(mod, "Params", lambda *a, **k: FakeParams(values)))
    lac = LatControlTorqueV1(CP_r, CP_SP_r, CI, DT_CTRL)
    # ControlsExt.__init__ blocks on CarParamsSP: give the method only the three attributes it reads
    ext = types.SimpleNamespace(params=FakeParams(values), CP=CP_r, CP_SP=CP_SP_r)
    chosen = ControlsExt.initialize_lateral_control(ext, lac, CI, DT_CTRL)
  return chosen, lac, VehicleModel(CP)


def one_frame(c, VM, v=10.0, e_la=0.1):
  c.extension.update_model_v2(_model_v2())
  c.extension.update_lateral_lag(LAT_DELAY)
  CS = car.CarState.new_message()
  CS.vEgo = v
  CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(e_la / v ** 2, v, 0.0))
  params = log.VehicleParameters.new_message()
  return c.update(True, CS, VM, params, True, 0.0, None, False, LAT_DELAY)


class TestTorqueSelection(unittest.TestCase):
  def setUp(self):
    FakeParams.writes = []

  def test_owner_params_select_v0_with_ljtc(self):
    c, lac, VM = select(dict(OWNER))
    self.assertIs(type(c), LatControlTorqueV0, "the owner's car must keep sunnypilot's torque v0 controller")
    self.assertIsNot(c, lac)
    self.assertIs(type(c.extension), LatControlTorqueExt)
    self.assertTrue(c.extension._jerk_aware_enabled)  # LJTC on
    self.assertFalse(c.extension.enabled)  # NNLC off
    self.assertEqual(c.pid._k_p, [INTERP_SPEEDS, KP_INTERP])  # v0's speed-scheduled P gain
    _, _, pid_log = one_frame(c, VM)
    self.assertEqual(pid_log.version, V0_VERSION)
    # HL-FIX(ljtc-speed-gain) reached: LJTC runs on the base v0 PID again (NNLC would keep its own)
    self.assertIs(c.extension._pid, c.pid)

  def test_v1_choice_is_still_v1(self):
    c, lac, _ = select({**OWNER, "TorqueControlTune": 1.0})
    self.assertIs(c, lac)
    self.assertIs(type(c), LatControlTorqueV1)

  def test_absent_tune_is_v1_with_enforce_on(self):
    # r74 and r75 agree here too: Params.get returns None for an absent key, and None != 0.0
    values = dict(OWNER)
    del values["TorqueControlTune"]
    c, lac, _ = select(values)
    self.assertIs(c, lac)

  def test_device_params_untouched(self):
    for values in (dict(OWNER), {**OWNER, "TorqueControlTune": 1.0}):
      c, _, VM = select(values)
      one_frame(c, VM)
    self.assertEqual(FakeParams.writes, [])


if __name__ == "__main__":
  unittest.main()
