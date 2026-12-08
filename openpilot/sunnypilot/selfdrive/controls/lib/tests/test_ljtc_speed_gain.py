"""
HL-FIX(ljtc-speed-gain): with the Lateral Jerk Torque Controller (LJTC) on and NNLC off, the steering feedback follows the
torque v0 controller's speed-scheduled gain again, as it did up to r70 (KP_INTERP: 11.5 at 5 m/s, 3.5 at 10, 2.0 at 15,
1.0 from 30 m/s), with r68's integral strength. sunnypilot #2125 (r71) gave LJTC a flat KP 1.0 PID, which on this car cut the
feedback to 0.35-0.47x r68 at 11-22 mph and 0.7-0.9x at 22-56 mph. NNLC keeps upstream's own PID (#2125's target, #2019).

Runs the REAL torque v0 controller (the one this car uses: TorqueControlTune 0.0) on the real TOYOTA_HIGHLANDER_TSS2
CarInterface. Never touches the device's params: every Params() the controller builds is a dict-backed fake, and
setup_interfaces() is NOT called (it removes params on the device). Plain unittest, no pytest fixtures, so the on-device
gate can run it.
"""
import math
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import numpy as np

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib import latcontrol_torque_ext_override, latcontrol_torque_jerk_aware
from openpilot.sunnypilot.selfdrive.controls.lib import latcontrol_torque_ext
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc import nnlc as nnlc_mod
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.helpers import get_nn_model_path
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import INTERP_SPEEDS, KP_INTERP, KI as V0_KI
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0

CAR = TOYOTA.TOYOTA_HIGHLANDER_TSS2
LAT_DELAY = 0.3  # s, this car's learned lateral delay is ~0.30
DEFAULTS = {"EnforceTorqueControl": True}  # the car runs the torque controller (EnforceTorqueControl=1)


class FakeParams:
  """dict-backed stand-in for every Params() the controller builds; records writes so the test can prove there are none."""
  writes: list = []

  def __init__(self, values):
    self.values = values

  def get_bool(self, key, *a, **k):
    return bool(self.values.get(key, DEFAULTS.get(key, False)))

  def get(self, key, *a, **k):
    return self.values.get(key)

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


def make(ljtc=True, nnlc=False, friction=0.0, **settings):
  """the car's lateral controller as controlsd builds it (controlsd_ext.py: TorqueControlTune 0.0 -> LatControlTorqueV0)"""
  CarInterface = interfaces[CAR]
  CP = CarInterface.get_non_essential_params(CAR)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR)
  CI = CarInterface(CP, CP_SP)
  CP.lateralTuning.torque.friction = friction  # 0 by default: the gain checks need the friction feedforward out of the way
  if nnlc:
    path, name, _ = get_nn_model_path(CP)
    CP_SP.neuralNetworkLateralControl.model.path = path
    CP_SP.neuralNetworkLateralControl.model.name = name
  values = {"LateralJerkTorqueController": ljtc, "NeuralNetworkLateralControl": nnlc, **settings}
  with ExitStack() as stack:
    for mod in (latcontrol_torque_jerk_aware, nnlc_mod, latcontrol_torque_ext_override, latcontrol_torque_ext):
      if hasattr(mod, "Params"):
        stack.enter_context(patch.object(mod, "Params", lambda *a, **k: FakeParams(values)))
    c = LatControlTorqueV0(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL)
  c.extension.update_model_v2(_model_v2())
  c.extension.update_lateral_lag(LAT_DELAY)
  return c, VehicleModel(CP)


def step(c, VM, v, e_la, steer_limited=False):
  """one 10 ms frame driving straight (desired curvature 0) with the wheel turned so the lateral-accel error is e_la"""
  # what controlsd.py state_control() does every frame before LaC.update() once lateralTorqueParameters is valid (useParams)
  tp = c.torque_params
  c.update_torque_parameters(tp.latAccelFactor, tp.latAccelOffset, tp.friction)
  c.extension.update_limits()
  c.extension.update_lateral_lag(LAT_DELAY)
  CS = car.CarState.new_message()
  CS.vEgo = v
  CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(e_la / v ** 2, v, 0.0))  # measured = -e_la
  params = log.VehicleParameters.new_message()
  torque, _, pid_log = c.update(True, CS, VM, params, steer_limited, 0.0, None, False, LAT_DELAY)
  return -torque, pid_log  # +: the torque command that reduces a + error


def kp_v0(v):
  return float(np.interp(v, INTERP_SPEEDS, KP_INTERP))


class TestLjtcSpeedGain(unittest.TestCase):
  def setUp(self):
    FakeParams.writes = []

  def test_p_gain_follows_v0_schedule(self):
    # steer_limited freezes both integrators, so d(torque)/d(error) is the P gain alone
    for v in (5.0, 6.0, 7.5, 10.0, 12.5, 15.0, 20.0, 25.0, 30.0, 35.0):
      (c1, VM), (c2, _) = make(), make()
      o1, l1 = step(c1, VM, v, 0.02, steer_limited=True)
      o2, l2 = step(c2, VM, v, 0.04, steer_limited=True)
      gain = (o2 - o1) / (l2.error - l1.error)
      self.assertAlmostEqual(gain, kp_v0(v), delta=1e-4 * kp_v0(v), msg=f"v={v} m/s")

  def test_integral_has_r68_strength(self):
    # r68 stepped one integrator twice per frame: KI*e_la (v0) + KI*e_tq (LJTC); the torque model is linear (e_la = LAF*e_tq)
    c, VM = make()
    laf = float(c.torque_params.latAccelFactor)
    outs, errs = [], []
    for _ in range(30):
      o, l = step(c, VM, 20.0, 0.1)
      outs.append(o)
      errs.append(l.error)
    per_frame = np.diff(outs)[5:]
    expected = V0_KI * DT_CTRL * (1.0 + laf) * errs[-1]
    self.assertGreater(per_frame.min(), 0.0)
    np.testing.assert_allclose(per_frame, expected, rtol=1e-3)

  def test_torque_error_is_lat_accel_error_over_laf(self):
    # the integral equivalence above relies on Toyota's linear torque model
    c, VM = make()
    _, l = step(c, VM, 15.0, 0.1, steer_limited=True)
    self.assertAlmostEqual(l.error, 0.1 / float(c.torque_params.latAccelFactor), places=4)

  def test_command_stays_within_steer_max(self):
    for v in (5.0, 10.0, 20.0):
      c, VM = make()
      for _ in range(50):
        o, _ = step(c, VM, v, 3.0)
      self.assertLessEqual(abs(o), 1.0 + 1e-9)

  def test_nnlc_keeps_upstream_pid(self):
    c, VM = make(ljtc=False, nnlc=True)
    self.assertTrue(c.extension._nnlc_enabled)
    step(c, VM, 10.0, 0.1)
    self.assertIsNot(c.extension._pid, c.pid)
    self.assertEqual(float(c.extension._pid.k_p), 1.0)  # #2125's flat KP for NNLC, at every speed

  def test_ljtc_off_is_plain_v0(self):
    c, VM = make(ljtc=False)
    o, l = step(c, VM, 10.0, 0.1, steer_limited=True)
    self.assertAlmostEqual(l.error, 0.1, places=4)  # lat-accel error: the extension did not run
    self.assertAlmostEqual(o, float(c.pid.control) / float(c.torque_params.latAccelFactor), places=6)

  def test_logged_terms_are_the_sent_torque(self):
    # torqueState p/i/f/error describe the torque actually sent again (as on r68; r71/r72 logged the unused lat-accel step),
    # so the first drive can be checked from the rlog alone: p / error == KP_INTERP(v), output == -(p + i + f)
    c, VM = make()
    for v, e_la in ((7.5, 0.05), (12.0, -0.08), (20.0, 0.1), (28.0, 0.05)):
      for _ in range(20):
        o, l = step(c, VM, v, e_la)
      self.assertAlmostEqual(o, float(np.clip(l.p + l.i + l.f, -1.0, 1.0)), places=6)  # torqueState fields are float32
      self.assertAlmostEqual(l.output, -o, places=6)
      self.assertAlmostEqual(l.p / l.error, kp_v0(v), delta=1e-6 * kp_v0(v))

  def test_device_params_untouched(self):
    for kw in ({}, {"ljtc": False}, {"ljtc": False, "nnlc": True}):
      c, VM = make(**kw)
      step(c, VM, 10.0, 0.1)
    self.assertEqual(FakeParams.writes, [])


if __name__ == "__main__":
  unittest.main()
