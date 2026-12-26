"""
HL-FEAT(torque-cap): cap 1, controlsd's side of the steering torque limit setting (sunnypilot/selfdrive/controls/lib/
torque_cap.py).

Runs the REAL torque v0 controller (TorqueControlTune 0.0) on the real TOYOTA_HIGHLANDER_TSS2 CarInterface, built the way
test_ljtc_speed_gain.py builds it (LJTC on and NNLC off, the owner's set-up, and again with LJTC off), and drives cap 1 in
controlsd's order: the torque-params refresh, cap 1's frame, LaC.update, the final clip, then the limited-by-safety judgment.
It pins:
  - the state for each code, tune and car, and that code 0 leaves the lateral path byte-identical to r85;
  - both sides at L / 1500, LEFT as the PID's negative limit, the opposing ease per side, the integral clip, the final clip,
    the limited-by-safety rule (the car controller's climb at 1500 or more is limited, never saturation) and the saturation
    test at the pushed side's limit;
  - a logged override onset, copied in as plain numbers: the side the driver opposed drops, the other never does;
  - the fault latch with its cut exception at 5, 15, 30 and 60 mph, the standby latch, and the collapse latch through its
    class and module constants (models of the EPS reactions, not road data); every trip stores 1500 once;
  - cap 1 never above cap 2 (the car controller's ease ceilings) on either side, for every code.
Never touches the device's params: every Params is a dict-backed fake that, like the real one, has no put_nonblocking, and
setup_interfaces() is not called. Plain unittest with instance setUp only and patches as context managers, so the device
gate's shim (cls(), setUp(), each test) can run it.
"""
import ast
import copy
import itertools
import math
import os
import unittest
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from openpilot.cereal import custom, log, messaging
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.structs import car
from opendbc.car.toyota.carcontroller import MAX_STEER_RATE, MAX_STEER_RATE_FRAMES, MAX_USER_TORQUE
from opendbc.car.toyota.values import CAR as TOYOTA, STEER_THRESHOLD, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.toyota.torque_cap import EASE_OFF_FRAMES, EASE_ON_FRAMES, EASE_ON_TORQUE, TORQUE_CAP_BASE, \
  TORQUE_CAP_CODE_MAX, TORQUE_CAP_SHIFT, TORQUE_CAP_STEP, OpposingEase
from opendbc.sunnypilot.car.toyota.values import ToyotaSafetyFlagsSP
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque as LatControlTorqueUpstream
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib import latcontrol_torque_ext, latcontrol_torque_ext_override, latcontrol_torque_jerk_aware
from openpilot.sunnypilot.selfdrive.controls.lib import torque_cap as torque_cap_mod
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc import nnlc as nnlc_mod
from openpilot.sunnypilot.selfdrive.controls.lib.torque_cap import COLLAPSE_DRIVER_MAX, COLLAPSE_OPPOSE_FRAMES, COLLAPSE_OPPOSE_TORQUE, \
  COLLAPSE_REQUEST_FRAMES, FAULT_EXCUSE_FRAMES, STANDBY_FRAMES, TORQUE_CAP_PARAM, CollapseDetector, TorqueCap, TorqueCapState

CAR = TOYOTA.TOYOTA_HIGHLANDER_TSS2
LAT_DELAY = 0.3  # s, this car's learned lateral delay is ~0.30
HOLD_BITS = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES  # the owner's latched bits
EPS_LKA_ACTIVE = 5
EPS_LKA_STANDBY = 1
MOTOR_RATIO = 1.16  # a free wheel: the motor reading over the command sent
PARAMS = log.VehicleParameters.new_message()  # no roll, no angle offset
SPEEDS_MPH = (5, 15, 30, 60)
OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", ".."))  # the openpilot package
FAST_WHEEL = MAX_STEER_RATE + 50  # deg/s

# The EPS models of the road study for the collapse latch (models, not road data): the motor follows MOTOR_GAIN x the
# command sent `delay` frames earlier through a first-order lag `tau`, and the car controller reads it every 2 frames (50 Hz)
MOTOR_GAIN = 1.1574
FITTED_MOTOR = (2, 0.030)  # (delay frames, tau s): the fitted motor; the ignore saw-tooth runs above 1500 for 5 frames
SLOWER_MOTOR = (4, 0.030)  # a 40 ms delay: 9 frames
SLOWEST_MOTOR = (10, 0.200)  # 100 ms + 200 ms: 19-20 frames

# A logged override onset, as plain numbers, one value per frame (100 Hz): the driver torque (carState.steeringTorque) and
# the command sent (raw counts). The request was -1500 on every frame. The command is to the right (negative) and the push to
# the left (positive): the push the EPS yielded to has the sign opposite to the command. The 350 rule pulled the command
# under the request from EPISODE_ONSET on.
EPISODE_ONSET = 80
EPISODE_DRIVER = [
  15, 15, 21, 21, 25, 25, 23, 23, 19, 19, 8, 8, 10, 10, 0, 0, -9, -9, -7, -7, 8, 8, 19, 19, 16, 16, 17, 17, 10, 10,
  -1, -1, -6, -6, -10, -10, 0, 0, 1, 1, -2, -2, -19, -19, -37, -37, -39, -39, -43, -43, -41, -41, -39, -39, -39, -39, -27, -27,
  -16, -16, -10, -10, 10, 10, 37, 37, 75, 75, 91, 91, 96, 96, 116, 116, 131, 131, 150, 150, 161, 161, 171, 171, 183, 183,
  189, 189, 207, 207, 229, 229, 237, 237, 238, 238, 242, 242, 252, 252, 244, 244, 244, 244, 228, 228, 216, 216, 199, 199,
  191, 191, 187, 187, 159, 159, 133, 133, 130, 130, 141, 141,
]
EPISODE_SENT = [-1500] * EPISODE_ONSET + [
  -1475, -1450, -1447, -1447, -1422, -1397, -1372, -1347, -1322, -1297, -1272, -1247, -1222, -1197, -1172, -1147, -1122,
  -1097, -1072, -1047, -1022, -997, -972, -947, -922, -897, -872, -847, -822, -797, -772, -747, -762, -768, -783, -798,
  -797, -797, -793, -793,
]


class FakeParams:
  """dict-backed stand-in for Params: records every read and write. Like the real Params it has no put_nonblocking, so a
  call to one fails here as it would on the car (put() without block=True is the non-blocking write)."""

  def __init__(self, values):
    self.values = values
    self.reads = []
    self.writes = []

  def get(self, key, *a, **k):
    self.reads.append(key)
    return self.values.get(key)

  def get_bool(self, key, *a, **k):
    self.reads.append(key)
    return bool(self.values.get(key, False))

  def put(self, key, value, *a, **k):
    self.writes.append((key, value))

  def put_bool(self, key, value, *a, **k):
    self.writes.append((key, value))

  def remove(self, key):
    self.writes.append((key, None))


def _model_v2():
  m = messaging.new_message('modelV2').modelV2
  n = len(ModelConstants.T_IDXS)
  for name in ("position", "orientation", "velocity", "acceleration"):
    xyz = log.XYZTData.new_message()
    xyz.x = [0.0] * n
    xyz.y = [0.0] * n
    setattr(m, name, xyz)
  return m


def messages(driver=0.0, rate=0.0, motor=0.0, sent=0.0, fault=False, permanent=False, lka=EPS_LKA_ACTIVE, v=20.0, angle=0.0):
  """carState, carStateSP and carOutput as controlsd's SubMaster holds them; `sent` in raw counts, as on the bus"""
  CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=angle, steeringTorque=driver, steeringPressed=abs(driver) > STEER_THRESHOLD,
                                steeringRateDeg=rate, steeringTorqueEps=motor, steerFaultTemporary=fault, steerFaultPermanent=permanent)
  CO = car.CarOutput.new_message()
  CO.actuatorsOutput.torque = sent / TORQUE_CAP_BASE
  return {'carState': CS, 'carStateSP': custom.CarStateSP.new_message(epsLkaState=lka), 'carOutput': CO}


def car_params(code, platform=CAR, friction=0.0):
  """CarParams and CarParamsSP as card latches them: the code in safetyParam bits 7-12 beside the owner's brake-hold bits"""
  CarInterface = interfaces[platform]
  CP = CarInterface.get_non_essential_params(platform)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, platform)
  CI = CarInterface(CP, CP_SP)
  if friction is not None:
    CP.lateralTuning.torque.friction = friction  # 0: the friction feedforward out of the way, as in test_ljtc_speed_gain
  CP_SP.safetyParam = HOLD_BITS | (code << TORQUE_CAP_SHIFT)
  return CP, CP_SP, CI


class Rig:
  """The owner's lateral controller as controlsd builds it (controlsd_ext.py: TorqueControlTune 0.0 -> LatControlTorqueV0),
  cap 1 built by controlsd_ext and attached by controlsd, and controlsd's per-frame order around them."""

  def __init__(self, code=12, ljtc=True, nnlc=False, tune=0.0, platform=CAR, friction=0.0, with_cap=True):
    CP, CP_SP, CI = car_params(code, platform, friction)
    values = {"EnforceTorqueControl": True, "LateralJerkTorqueController": ljtc, "NeuralNetworkLateralControl": nnlc,
              "TorqueControlTune": tune}
    self.params = FakeParams(values)
    self.CP, self.CP_SP = CP.as_reader(), convert_to_capnp(CP_SP).as_reader()
    with ExitStack() as stack:
      for mod in (latcontrol_torque_jerk_aware, nnlc_mod, latcontrol_torque_ext_override, latcontrol_torque_ext):
        if hasattr(mod, "Params"):
          stack.enter_context(patch.object(mod, "Params", lambda *a, **k: FakeParams(values)))
      self.lac = LatControlTorqueV0(self.CP, self.CP_SP, CI, DT_CTRL)
    self.lac.extension.update_model_v2(_model_v2())
    self.lac.extension.update_lateral_lag(LAT_DELAY)
    self.VM = VehicleModel(CP)
    self.cap = None
    if with_cap:
      self.cap = TorqueCap(self.CP, self.CP_SP, self.params)  # controlsd_ext.__init__
      self.cap.attach(self.lac)  # controlsd.__init__, right after initialize_lateral_control
    # cap 2's limiter: the car controller's params with STEER_MAX = L
    self.limits = copy.copy(CarControllerParams(CP))
    self.limits.STEER_MAX = self.cap.limit if with_cap else TORQUE_CAP_BASE
    self.steer_limited = False
    self.sent = 0.0  # carOutput.actuatorsOutput.torque: the car controller's last command, in units of 1500

  def steer_angle(self, v, e_la):
    """the wheel angle that makes the lateral-acceleration error e_la while the plan is straight (+: a command to the right)"""
    return math.degrees(self.VM.get_steer_from_curvature(e_la / v ** 2, v, 0.0))

  def frame(self, active=True, v=20.0, e_la=0.0, driver=0.0, follow=True, r85=False):
    """controlsd's lateral path for one frame (controlsd.py state_control and publish): the torque-params refresh, cap 1's
    frame, LaC.reset when not active, LaC.update, the final clip, then the limited-by-safety judgment against the car
    controller's last command. follow: the car controller's next command goes through its limiter (opendbc
    apply_meas_steer_torque_limits at cap 2's L, a free wheel); else it equals the request. r85: the same path without cap
    1's hooks. Returns actuators.torque and the pid log."""
    tp = self.lac.torque_params
    self.lac.update_torque_parameters(tp.latAccelFactor, tp.latAccelOffset, tp.friction)
    self.lac.extension.update_limits()
    self.lac.extension.update_lateral_lag(LAT_DELAY)
    sent = self.sent * TORQUE_CAP_BASE
    sm = messages(driver=driver, v=v, sent=sent, motor=MOTOR_RATIO * sent, angle=self.steer_angle(v, e_la))
    if not r85:
      self.cap.update(sm, active)
    if not active:
      self.lac.reset()
    steer, _, pid_log = self.lac.update(active, sm['carState'], self.VM, PARAMS, self.steer_limited, 0.0, None, False, LAT_DELAY)
    torque = float(steer) if r85 else self.cap.clip(float(steer))
    if active:
      if r85 or self.cap.inert:
        self.steer_limited = abs(torque - self.sent) > 1e-2
      else:
        self.steer_limited = self.cap.limited_by_safety(torque, self.sent)
    if not active:
      self.sent = 0.0
    elif follow:
      raw = apply_meas_steer_torque_limits(int(round(torque * TORQUE_CAP_BASE)), int(round(sent)), MOTOR_RATIO * sent, self.limits)
      self.sent = raw / TORQUE_CAP_BASE
    else:
      self.sent = torque
    return torque, pid_log

  def latch_frame(self, active=True, driver=0.0, rate=0.0, fault=False, permanent=False, lka=EPS_LKA_ACTIVE, sent=0.0, motor=0.0,
                  v=20.0):
    """cap 1's frame alone (its ease and latches need nothing from the controller), with CC.latActive as controlsd sets it:
    off while the EPS flags a fault. Returns the state after the frame."""
    self.cap.update(messages(driver=driver, rate=rate, motor=motor, sent=sent, fault=fault, permanent=permanent, lka=lka, v=v),
                    active and not fault and not permanent)
    return self.cap.state


def eps_model(L, mode, motor_variant, n=600, collapse_at=None):
  """The car controller's limiter (opendbc apply_meas_steer_torque_limits at STEER_MAX = L) holding a request of L to the
  left, against an EPS model: 'ignore' gives nothing for a command above 1500, 'silent' clips it at 1500, 'accept' takes it
  all; from frame collapse_at on the motor goes to 0. Returns the command sent and the motor reading of each frame."""
  delay, tau = motor_variant
  CP, _, _ = car_params(0)
  limits = copy.copy(CarControllerParams(CP))
  limits.STEER_MAX = L
  alpha = 1 - math.exp(-DT_CTRL / tau)
  motor = reading = MOTOR_GAIN * TORQUE_CAP_BASE
  last = TORQUE_CAP_BASE
  history = [float(TORQUE_CAP_BASE)] * (delay + 1)
  sent, seen = [], []
  for i in range(n):
    if i % 2 == 1:
      reading = motor
    cmd = apply_meas_steer_torque_limits(L, last, reading, limits)
    sent.append(cmd)
    seen.append(reading)
    last = cmd
    history.append(cmd)
    applied = history[-1 - delay]
    if collapse_at is not None and i >= collapse_at:
      target = 0.0
    elif mode == 'ignore':
      target = 0.0 if abs(applied) > TORQUE_CAP_BASE else MOTOR_GAIN * applied
    elif mode == 'silent':
      target = MOTOR_GAIN * min(max(applied, -TORQUE_CAP_BASE), TORQUE_CAP_BASE)
    else:
      target = MOTOR_GAIN * applied
    motor += alpha * (target - motor)
  return sent, seen


def runs_above_base(sent):
  """the lengths of the runs of frames with the command above 1500"""
  runs, run = [], 0
  for s in sent:
    if abs(s) > TORQUE_CAP_BASE:
      run += 1
    elif run:
      runs.append(run)
      run = 0
  return runs


def detector_trip(sent, seen, detector=None):
  """Steps the collapse detector the way cap 1 sees the model: on frame i carOutput holds the command sent on frame i - 1 and
  carState the motor reading of frame i; the driver's hands off and the request on, after 60 steady frames at 1500 (a long
  engagement). Returns the frame of the trip, or None."""
  d = CollapseDetector() if detector is None else detector
  for _ in range(60):
    assert not d.update(TORQUE_CAP_BASE, MOTOR_GAIN * TORQUE_CAP_BASE, 0.0, False)
  previous = TORQUE_CAP_BASE
  for i in range(len(sent)):
    if d.update(previous, seen[i], 0.0, False):
      return i
    previous = sent[i]
  return None


def collapse_frames(sent=2000.0, driver=0.0, oppose_at=None, request_off_at=None, drop_at=60, n=120):
  """(sent, motor, driver, request_off) frames for the collapse detector: the motor follows a steady command (nothing
  counts) until drop_at, then reads 0 under it, with the hand at `driver` from then on. oppose_at: one push over 100
  against the command on that frame; request_off_at: a request-0 frame there."""
  frames = []
  for i in range(n):
    motor = MOTOR_RATIO * sent if i < drop_at else 0.0
    hand = driver if i >= drop_at else 0.0
    if i == oppose_at:
      hand = -math.copysign(COLLAPSE_OPPOSE_TORQUE + 1, sent)
    frames.append((sent, motor, hand, i == request_off_at))
  return frames


def first_count(frames):
  """the first frame a collapse detector counts, through one that trips on its first counted frame (k = 1; the exclusions
  do not depend on k or w), or None"""
  d = CollapseDetector(k=1)
  for i, f in enumerate(frames):
    if d.update(*f):
      return i
  return None


def published_message(cap):
  """what controlsd_ext.run_ext hands to publish_ext, run on a stand-in for ControlsExt (whose __init__ waits for
  CarParamsSP): state_control_ext's message with cap 1's limit state filled in"""
  out = []
  ext = SimpleNamespace(torque_cap=cap, state_control_ext=lambda sm: custom.CarControlSP.new_message(brakeHoldReady=True),
                        publish_ext=lambda CC_SP, sm, pm: out.append(CC_SP.as_reader()))
  ControlsExt.run_ext(ext, {}, None)  # ty: ignore[invalid-argument-type]
  return out[0]


def lat_accel(rig, torque):
  """the torque v0 controller's lateral-acceleration value of a torque (its PID's limits without LJTC)"""
  return rig.lac.lateral_accel_from_torque(torque, rig.lac.torque_params)


class TestTorqueCapStates(unittest.TestCase):
  def setUp(self):
    self.base = TORQUE_CAP_BASE

  def test_code_0_is_inert_and_reads_nothing(self):
    rig = Rig(code=0)
    self.assertEqual(TorqueCapState.inert, rig.cap.state)
    self.assertTrue(rig.cap.inert)
    self.assertFalse(rig.cap.active)
    self.assertEqual({'state': TorqueCapState.inert, 'limit': 1500, 'left': 1.0, 'right': 1.0}, rig.cap.published())
    self.assertIsNone(rig.lac.torque_cap)  # attach() set nothing in the controller
    self.assertEqual([], rig.cap.params.reads)  # no tune or NNLC read at 1500
    self.assertEqual(2.5, rig.cap.clip(2.5))  # the final clip is the identity
    rig.cap.update(None, True)  # reads nothing per frame: not even the SubMaster
    self.assertEqual([], rig.cap.params.writes)

  def test_raised_codes(self):
    for code in (1, 12, TORQUE_CAP_CODE_MAX):
      rig = Rig(code=code)
      L = self.base + code * TORQUE_CAP_STEP
      self.assertEqual(TorqueCapState.raised, rig.cap.state, msg=f"code {code}")
      self.assertTrue(rig.cap.active)
      self.assertEqual({'state': TorqueCapState.raised, 'limit': L, 'left': L / 1500, 'right': L / 1500}, rig.cap.published())
      self.assertIs(rig.cap, rig.lac.torque_cap)
    self.assertEqual(2100, Rig(code=12).cap.limit)
    self.assertEqual(3800, Rig(code=46).cap.limit)

  def test_codes_above_46_are_inert(self):
    for code in range(TORQUE_CAP_CODE_MAX + 1, 64):
      rig = Rig(code=code)
      self.assertEqual(TorqueCapState.inert, rig.cap.state, msg=f"code {code}")
      self.assertEqual(1500, rig.cap.limit)
      self.assertEqual([], rig.cap.params.reads)

  def test_nnlc_holds_the_tune(self):
    rig = Rig(code=12, nnlc=True)
    self.assertEqual({'state': TorqueCapState.heldTune, 'limit': 2100, 'left': 1.0, 'right': 1.0}, rig.cap.published())
    self.assertFalse(rig.cap.active)
    self.assertIsNone(rig.lac.torque_cap)
    self.assertEqual(1.0, rig.cap.clip(1.4))  # caps 2 and 3 sit at L: cap 1 holds the command at 1.0
    self.assertEqual(-1.0, rig.cap.clip(-1.4))

  def test_other_tunes_hold_the_tune(self):
    for tune in (1.0, None):
      rig = Rig(code=12, tune=tune)
      self.assertEqual(TorqueCapState.heldTune, rig.cap.state, msg=f"tune {tune}")
      self.assertEqual((1.0, 1.0), rig.cap.limits)
      self.assertIsNone(rig.lac.torque_cap)

  def test_other_car_is_inert(self):
    rig = Rig(code=12, platform=TOYOTA.TOYOTA_RAV4_TSS2)
    self.assertEqual(TorqueCapState.inert, rig.cap.state)
    self.assertEqual(1500, rig.cap.limit)
    self.assertEqual(1.4, rig.cap.clip(1.4))

  def test_a_controller_other_than_v0_holds_the_tune(self):
    # the tune read at start rules this out (controlsd_ext builds v0 for TorqueControlTune 0.0); attach() still refuses
    # anything else, and the jerk-aware limits of the upstream controller, which never has a torque_cap, stay +-steer_max
    CP, CP_SP, CI = car_params(12)
    values = {"EnforceTorqueControl": True, "LateralJerkTorqueController": True, "TorqueControlTune": 0.0}
    CP_r, CP_SP_r = CP.as_reader(), convert_to_capnp(CP_SP).as_reader()
    with ExitStack() as stack:
      for mod in (latcontrol_torque_jerk_aware, nnlc_mod, latcontrol_torque_ext_override, latcontrol_torque_ext):
        if hasattr(mod, "Params"):
          stack.enter_context(patch.object(mod, "Params", lambda *a, **k: FakeParams(values)))
      lac = LatControlTorqueUpstream(CP_r, CP_SP_r, CI, DT_CTRL)
    cap = TorqueCap(CP_r, CP_SP_r, FakeParams(values))
    self.assertTrue(cap.active)
    cap.attach(lac)
    self.assertEqual(TorqueCapState.heldTune, cap.state)
    self.assertFalse(cap.active)
    self.assertEqual((1.0, 1.0), cap.limits)
    self.assertFalse(hasattr(lac, "torque_cap"))
    lac.extension.update_limits()
    self.assertEqual((1.0, -1.0), (lac.extension._pid.pos_limit, lac.extension._pid.neg_limit))

  def test_published_into_car_control_sp(self):
    # controlsd_ext.run_ext fills CarControlSP.torqueCap every frame, after state_control_ext, before publish_ext
    for code, state, limit, side in ((0, 'inert', 1500, 1.0), (12, 'raised', 2100, 1.4), (46, 'raised', 3800, 3800 / 1500)):
      msg = published_message(Rig(code=code).cap)
      self.assertEqual(state, msg.torqueCap.state)
      self.assertEqual(limit, msg.torqueCap.limit)
      self.assertAlmostEqual(side, msg.torqueCap.left, places=6)
      self.assertAlmostEqual(side, msg.torqueCap.right, places=6)
      self.assertTrue(msg.brakeHoldReady)  # the rest of the message is untouched

  def test_hooks_in_controlsd(self):
    # the wiring that cannot run without the messaging stack, read from the source: attach after the controller is chosen,
    # cap 1's frame after CC.latActive (and the refresh) and before LaC.update, the final clip, the limited-by-safety branch
    # (only while not inert), the subscription and the publication
    with open(os.path.join(OP, "selfdrive", "controls", "controlsd.py")) as f:
      src = f.read()
    order = ["self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)", "self.torque_cap.attach(self.LaC)",
             "self.LaC.extension.update_limits()", "CC.latActive = ", "self.torque_cap.update(self.sm, CC.latActive)",
             "self.LaC.update(CC.latActive", "actuators.torque = self.torque_cap.clip(float(steer))",
             "self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg", "elif not self.torque_cap.inert:",
             "self.steer_limited_by_safety = self.torque_cap.limited_by_safety(CC.actuators.torque, CO.actuatorsOutput.torque)",
             "self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2"]
    positions = [src.find(s) for s in order]
    self.assertNotIn(-1, positions, msg=str(list(zip(order, positions, strict=True))))
    self.assertEqual(sorted(positions), positions)
    self.assertEqual(1, src.count("self.torque_cap.update("))
    with open(os.path.join(OP, "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")) as f:
      ext = f.read()
    # HL-FEAT(angle-limit), changed on purpose: on a drive steered by angle the angle force limit's side takes this place
    order = ["self.torque_cap = AngleLimit(self.CP_SP, params) if angle_steer_by_switch(CP, self.CP_SP) else TorqueCap(CP, self.CP_SP, params)",
             "if self.torque_cap.active:",
             "self.sm_services_ext.append('carStateSP')", "CC_SP = self.state_control_ext(sm)",
             "CC_SP.torqueCap = self.torque_cap.published()", "self.publish_ext(CC_SP, sm, pm)"]
    positions = [ext.find(s) for s in order]
    self.assertNotIn(-1, positions, msg=str(list(zip(order, positions, strict=True))))
    self.assertEqual(sorted(positions), positions)

  def test_no_speed_place_or_turn_signal_input(self):
    # the selected value applies on every road and at every speed: the module reads no speed, position or turn signal
    with open(torque_cap_mod.__file__) as f:
      tree = ast.parse(f.read())
    names = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)} | {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
    for forbidden in ("vEgo", "vEgoRaw", "leftBlinker", "rightBlinker", "latitude", "longitude", "gpsLocation", "liveLocationKalman"):
      self.assertNotIn(forbidden, names)


class TestTorqueCapCode0IsR85(unittest.TestCase):
  def setUp(self):
    # a scripted sequence (generated here): an engagement at a walking pace, holds that pin the command at the limit on
    # each side long enough for the saturation alert, a lat-inactive gap, a driver's hand, a slow swing, and the car
    # controller's command lagging the request (limited by safety)
    self.sequence = []
    for i in range(800):
      active = not (300 <= i < 330)
      v = 3.0 if i < 60 else (12.0 if i < 400 else 30.0)
      if i < 140:
        e_la = 0.8
      elif i < 300:
        e_la = 3.0
      elif i < 400:
        e_la = -1.0
      elif i < 560:
        e_la = -3.5
      else:
        e_la = 1.5 * math.sin(2 * math.pi * (i - 560) / 400.0)
      driver = 150.0 if 500 <= i < 520 else 0.0
      self.sequence.append((active, v, e_la, driver))

  def run_pair(self, ljtc):
    r85 = Rig(code=0, ljtc=ljtc, friction=None, with_cap=False)
    r86 = Rig(code=0, ljtc=ljtc, friction=None)
    a, b = [], []
    for active, v, e_la, driver in self.sequence:
      t85, log85 = r85.frame(active, v, e_la, driver, r85=True)
      t86, log86 = r86.frame(active, v, e_la, driver)
      a.append((t85, log85.to_bytes(), r85.steer_limited, log85.saturated))
      b.append((t86, log86.to_bytes(), r86.steer_limited, log86.saturated))
    return r85, r86, a, b

  def assert_same(self, r85, r86, a, b):
    self.assertEqual(len(a), len(b))
    for i, (x, y) in enumerate(zip(a, b, strict=True)):
      self.assertEqual(x, y, msg=f"frame {i}")
    for name in ("p", "i", "d", "f", "pos_limit", "neg_limit"):
      self.assertEqual(getattr(r85.lac.pid, name), getattr(r86.lac.pid, name), msg=name)
    self.assertEqual(r85.lac.sat_time, r86.lac.sat_time)
    # the sequence did what it is for: saturation, limited-by-safety frames and the command at the limit
    self.assertTrue(any(x[3] for x in a))
    self.assertTrue(any(x[2] for x in a))
    self.assertGreaterEqual(max(abs(x[0]) for x in a), 1.0)

  def test_ljtc_on_byte_identical(self):
    r85, r86, a, b = self.run_pair(ljtc=True)
    self.assert_same(r85, r86, a, b)
    self.assertEqual((1.0, -1.0), (r86.lac.pid.pos_limit, r86.lac.pid.neg_limit))  # r85: +-steer_max in torque space

  def test_ljtc_off_byte_identical(self):
    r85, r86, a, b = self.run_pair(ljtc=False)
    self.assert_same(r85, r86, a, b)
    self.assertEqual((lat_accel(r86, 1.0), lat_accel(r86, -1.0)), (r86.lac.pid.pos_limit, r86.lac.pid.neg_limit))  # r85: lat-accel space


class TestTorqueCapLimits(unittest.TestCase):
  def setUp(self):
    self.push = EASE_ON_TORQUE + 50

  def test_pid_limits_per_side_ljtc_on(self):
    for code in (12, TORQUE_CAP_CODE_MAX):
      rig = Rig(code=code)
      raised = rig.cap.limit / 1500
      rig.frame(e_la=0.5)  # the extension adopts the base PID on its first active frame (HL-FIX(ljtc-speed-gain))
      rig.latch_frame()
      self.assertIs(rig.lac.pid, rig.lac.extension._pid)
      self.assertEqual((raised, -raised), (rig.lac.pid.pos_limit, rig.lac.pid.neg_limit))
      for _ in range(EASE_ON_FRAMES):
        rig.latch_frame(driver=self.push)  # a push to the left lowers RIGHT: the PID's positive limit (v0 returns -output)
      self.assertEqual((1.0, -raised), (rig.lac.pid.pos_limit, rig.lac.pid.neg_limit))
      rig = Rig(code=code)
      rig.frame(e_la=0.5)
      for _ in range(EASE_ON_FRAMES):
        rig.latch_frame(driver=-self.push)  # a push to the right lowers LEFT: the PID's negative limit
      self.assertEqual((raised, -1.0), (rig.lac.pid.pos_limit, rig.lac.pid.neg_limit))

  def test_pid_limits_per_side_ljtc_off(self):
    rig = Rig(code=12, ljtc=False)
    self.assertEqual((lat_accel(rig, 1.4), lat_accel(rig, -1.4)), (rig.lac.pid.pos_limit, rig.lac.pid.neg_limit))  # by attach()
    for _ in range(EASE_ON_FRAMES):
      rig.latch_frame(driver=self.push)
    self.assertEqual((lat_accel(rig, 1.0), lat_accel(rig, -1.4)), (rig.lac.pid.pos_limit, rig.lac.pid.neg_limit))
    rig = Rig(code=12, ljtc=False)
    for _ in range(EASE_ON_FRAMES):
      rig.latch_frame(driver=-self.push)
    self.assertEqual((lat_accel(rig, 1.4), lat_accel(rig, -1.0)), (rig.lac.pid.pos_limit, rig.lac.pid.neg_limit))

  def test_command_reaches_each_side_limit(self):
    # e_la > 0 asks for the right (negative actuators.torque), e_la < 0 for the left; both sides are raised
    for ljtc in (True, False):
      for code in (12, TORQUE_CAP_CODE_MAX):
        for e_la, sign in ((4.0, -1.0), (-4.0, 1.0)):
          rig = Rig(code=code, ljtc=ljtc)
          torques = [rig.frame(v=25.0, e_la=e_la)[0] for _ in range(50)]
          self.assertAlmostEqual(sign * rig.cap.limit / 1500, torques[-1], places=9, msg=f"ljtc {ljtc} code {code} e_la {e_la}")
          self.assertTrue(all(abs(t) <= rig.cap.limit / 1500 for t in torques))

  def test_limits_refreshed_after_controlsd_refresh(self):
    # controlsd's refresh (update_torque_parameters, then the extension) applies the limits of the frame before; cap 1's
    # frame applies this frame's after it, so a drop holds from the frame it happens on
    rig = Rig(code=12, ljtc=False)
    for _ in range(EASE_ON_FRAMES - 1):
      rig.frame(driver=self.push)
    self.assertEqual(lat_accel(rig, 1.4), rig.lac.pid.pos_limit)
    rig.frame(driver=self.push)
    self.assertEqual(lat_accel(rig, 1.0), rig.lac.pid.pos_limit)
    rig.frame(driver=self.push)  # the next refresh keeps it
    self.assertEqual(lat_accel(rig, 1.0), rig.lac.pid.pos_limit)

  def test_integral_clipped_on_a_drop(self):
    for ljtc in (True, False):
      rig = Rig(code=12, ljtc=ljtc)
      rig.frame(e_la=0.5)
      rig.latch_frame()
      top = rig.lac.pid.pos_limit
      rig.lac.pid.i = 0.95 * top  # wound up inside the raised limit
      for _ in range(EASE_ON_FRAMES - 1):
        rig.latch_frame(driver=self.push)
      self.assertEqual(0.95 * top, rig.lac.pid.i)  # no drop yet, nothing clipped
      rig.latch_frame(driver=self.push)  # the right side drops to 1.0
      self.assertLess(rig.lac.pid.pos_limit, 0.95 * top)
      self.assertEqual(rig.lac.pid.pos_limit, rig.lac.pid.i, msg=f"ljtc {ljtc}")
      # a latch drop clips the other side too
      rig.lac.pid.i = 0.95 * rig.lac.pid.neg_limit
      bottom = rig.lac.pid.neg_limit
      for _ in range(FAULT_EXCUSE_FRAMES + 1):
        rig.latch_frame(driver=self.push, fault=True)
      self.assertEqual(TorqueCapState.endedFault, rig.cap.state)
      self.assertGreater(rig.lac.pid.neg_limit, bottom)
      self.assertEqual(rig.lac.pid.neg_limit, rig.lac.pid.i)

  def test_integral_clipped_on_the_lat_inactive_edge(self):
    for ljtc in (True, False):
      rig = Rig(code=12, ljtc=ljtc)
      rig.frame(e_la=0.5)
      rig.latch_frame()
      rig.lac.pid.i = 10 * rig.lac.pid.pos_limit  # outside the active limits (set_limits never touches the integral)
      rig.latch_frame(active=False)
      self.assertEqual(rig.lac.pid.pos_limit, rig.lac.pid.i, msg=f"ljtc {ljtc}")

  def test_final_clip(self):
    cap = Rig(code=12).cap
    self.assertEqual(1.4, cap.clip(2.0))
    self.assertEqual(-1.4, cap.clip(-2.0))
    self.assertEqual(0.3, cap.clip(0.3))
    rig = Rig(code=12)
    for _ in range(EASE_ON_FRAMES):
      rig.latch_frame(driver=self.push)  # right eased
    self.assertEqual(-1.0, rig.cap.clip(-1.3))
    self.assertEqual(1.3, rig.cap.clip(1.3))
    for _ in range(FAULT_EXCUSE_FRAMES + 1):
      rig.latch_frame(fault=True)
    self.assertEqual(TorqueCapState.endedFault, rig.cap.state)
    self.assertEqual((1.0, -1.0), (rig.cap.clip(1.3), rig.cap.clip(-1.3)))
    self.assertEqual((1.0, -1.0), (Rig(code=12, nnlc=True).cap.clip(1.3), Rig(code=12, nnlc=True).cap.clip(-1.3)))
    inert = Rig(code=0).cap
    for x in (3.0, -3.0, 1.0000001, 0.0):
      self.assertIs(x, inert.clip(x))

  def test_final_clip_removes_the_first_frame_overshoot(self):
    # with LJTC the extension adopts the base PID inside the first active frame, which then still has its lateral-accel
    # limits: today that frame can ask for up to LAF x 1.0 (1.96), which the car controller clips at 1500. With the raise
    # the final clip keeps it inside the side limit
    r85 = Rig(code=0, with_cap=False)
    torque, _ = r85.frame(v=20.0, e_la=4.0, r85=True)
    self.assertAlmostEqual(-lat_accel(r85, 1.0), torque, places=6)
    for code in (12, TORQUE_CAP_CODE_MAX):
      rig = Rig(code=code)
      torque, _ = rig.frame(v=20.0, e_la=4.0)
      self.assertEqual(-rig.cap.limit / 1500, torque)

  def test_final_clip_holds_actuators_inside_the_side_limits(self):
    rig = Rig(code=12)
    for i in range(1500):
      driver = 160.0 * math.sin(2 * math.pi * i / 700.0) if (i // 350) % 2 else 0.0
      e_la = 5.0 * math.sin(2 * math.pi * i / 300.0)
      torque, _ = rig.frame(v=20.0, e_la=e_la, driver=driver)
      self.assertLessEqual(torque, rig.cap.left)
      self.assertGreaterEqual(torque, -rig.cap.right)

  def test_limited_by_safety_is_judged_up_to_1500(self):
    cap = Rig(code=TORQUE_CAP_CODE_MAX).cap
    self.assertTrue(cap.limited_by_safety(0.8, 0.7))  # below 1500 exactly as today
    self.assertFalse(cap.limited_by_safety(0.8, 0.795))
    self.assertTrue(cap.limited_by_safety(1.3, 0.9))  # the part up to 1500 differs
    self.assertTrue(cap.limited_by_safety(1.2, -0.5))
    # the clip model (review F6): the car controller sends the request while the EPS clips at 1500 and the motor stays flat,
    # so the command is parked, not climbing: the frame before sent the same value
    flat_motor = MOTOR_GAIN * TORQUE_CAP_BASE
    for request in (1.1, 1.4, 2.0, 2.5):
      sent = min(request * 1500, flat_motor + CarControllerParams.STEER_ERROR_MAX) / 1500  # the 350 rule on the flat motor
      cap.limited_by_safety(request, sent)  # the frame before
      self.assertFalse(cap.limited_by_safety(request, sent), msg=f"request {request}")
      self.assertEqual(request > sent + 0.01, cap.saturated(0.0), msg=f"request {request}")  # a clip above 1500 is saturation
    cap.limited_by_safety(1.4, 1.4)  # the frame before: the command held at 2100
    self.assertFalse(cap.limited_by_safety(1.4, 1.4))
    self.assertFalse(cap.saturated(0.0))

  def test_limited_by_safety_while_held_equals_today(self):
    cap = Rig(code=12, nnlc=True).cap
    rng = np.random.default_rng(7)
    for request, sent in rng.uniform(-1.0, 1.0, size=(2000, 2)):
      request = cap.clip(float(request))
      self.assertEqual(abs(request - sent) > 1e-2, cap.limited_by_safety(request, float(sent)))

  def test_saturation_at_the_side_limit(self):
    cap = Rig(code=12).cap
    self.assertTrue(cap.saturated(1.4))
    self.assertTrue(cap.saturated(-1.4))
    self.assertTrue(cap.saturated(1.3995))
    self.assertFalse(cap.saturated(1.39))
    self.assertFalse(cap.saturated(1.0))  # today's limit is no longer saturation
    self.assertFalse(cap.saturated(-1.2))

  def test_no_saturation_between_1_and_the_side_limit(self):
    # a request to the right that climbs slowly through the band above 1.0 and then pins at the raised limit; the car
    # controller follows exactly, so nothing is limited by safety
    timer_frames = int(Rig(code=12).lac.sat_limit / DT_CTRL)
    for ljtc in (True, False):
      rig = Rig(code=12, ljtc=ljtc)
      frames = [rig.frame(v=30.0, e_la=min(2.0 + 0.005 * i, 3.5), follow=False) for i in range(500)]
      band = [i for i, (t, _) in enumerate(frames) if 1.0 + 1e-3 < -t < 1.4 - 1e-3]
      pinned = [i for i, (t, _) in enumerate(frames) if -t > 1.4 - 1e-3]
      self.assertGreater(len(band), timer_frames, msg=f"ljtc {ljtc}: long enough in the band to have alerted at 1.0")
      self.assertGreater(len(pinned), 2 * timer_frames, msg=f"ljtc {ljtc}")
      for i, (t, pid_log) in enumerate(frames):
        if pid_log.saturated:
          self.assertGreater(-t, 1.4 - 1e-3, msg=f"ljtc {ljtc} frame {i}")
      self.assertTrue(frames[-1][1].saturated)  # pinned at the raised limit long enough: "Turn Exceeds"

  def test_saturation_at_1_on_an_eased_side(self):
    rig = Rig(code=12, ljtc=False)
    for _ in range(50):
      rig.frame(v=30.0, e_la=4.0, follow=False)  # pinned at -1.4
    for _ in range(EASE_ON_FRAMES + 2):
      rig.frame(v=30.0, e_la=4.0, driver=self.push, follow=False)  # the right side eased (the hand counts no saturation)
    frames = [rig.frame(v=30.0, e_la=4.0, follow=False) for _ in range(EASE_OFF_FRAMES - 10)]  # hands off, still eased
    self.assertEqual(1.0, rig.cap.right)
    self.assertTrue(all(t == -1.0 for t, _ in frames))
    self.assertTrue(frames[-1][1].saturated)

  def judge(self, cap, request, sent):
    """controlsd's judgment of one frame on cap 1 (`sent` in raw counts, with the request's sign): whether it is limited by
    safety, and whether it counts toward the "Turn Exceeds" timer. The timer counts a saturated frame (the pushed side's
    limit, or a request beyond a sent command at 1500 or more) that is not limited (latcontrol.py _check_saturation, above
    its minimum speed with no hand on the wheel)."""
    limited = cap.limited_by_safety(request, sent / TORQUE_CAP_BASE)
    return limited, cap.saturated(request) and not limited

  def test_climb_above_1500_is_limited_then_the_hold_counts(self):
    # the car controller's climb from 1500 to 2100 at its rate-up step (15 per frame, 40 frames) with the request at 1.4, to
    # the left and to the right: every frame is limited by safety and none counts, like a rate-limited climb below 1500.
    # Then the command held at 2100 counts on every frame: the request at the side limit (L 2100), or beyond it (L 3800)
    up = Rig(code=12).limits.STEER_DELTA_UP
    self.assertEqual(15, up)
    climb = [TORQUE_CAP_BASE + up * (k + 1) for k in range(40)]
    self.assertEqual(2100, climb[-1])
    for code, held_request in ((12, 1.4), (TORQUE_CAP_CODE_MAX, 1.5)):
      for sign in (1.0, -1.0):
        cap = Rig(code=code).cap
        self.judge(cap, sign * 1.4, sign * TORQUE_CAP_BASE)  # the frame before: the command at 1500
        for s in climb:
          self.assertEqual((True, False), self.judge(cap, sign * 1.4, sign * s), msg=f"code {code} sign {sign} sent {s}")
          self.assertFalse(cap.saturated(0.0))  # a climbing frame never sets the clip saturation
        for i in range(50):
          self.assertEqual((False, True), self.judge(cap, sign * held_request, sign * 2100), msg=f"code {code} sign {sign} hold {i}")
    # through the real torque controller (LJTC on and off): a fast curve entry at 30 m/s with no hand on the wheel, the request
    # pinned at the right side limit (-1.4) and the car controller's limiter (cap 2 at 2100, a free wheel) climbing from 0.
    # The climb above 1500 lasts as long as the "Turn Exceeds" timer (0.4 s) and counts nothing; the alert fires 0.4 s after
    # the command holds at 2100 (controlsd judges a frame after LaC.update, so the controller sees it one frame later)
    for ljtc in (True, False):
      rig = Rig(code=12, ljtc=ljtc)
      timer = round(rig.lac.sat_limit / DT_CTRL)
      seen, torques, limited, sat_time, alerts = [], [], [], [], []
      for _ in range(260):
        seen.append(round(-rig.sent * TORQUE_CAP_BASE))  # carOutput on this frame, raw counts to the right
        torque, pid_log = rig.frame(v=30.0, e_la=4.0)
        torques.append(torque)
        limited.append(rig.steer_limited)
        sat_time.append(rig.lac.sat_time)
        alerts.append(pid_log.saturated)
      climb = [i for i in range(1, len(seen)) if seen[i] > TORQUE_CAP_BASE and seen[i] > seen[i - 1]]
      hold = next(i for i in range(1, len(seen)) if seen[i] == seen[i - 1] == 2100)
      self.assertEqual(40, timer)
      self.assertEqual(list(range(climb[0], climb[0] + timer)), climb, msg=f"ljtc {ljtc}")  # one climb, as long as the timer
      self.assertEqual(climb[-1] + 1, hold)
      for i in climb:
        self.assertAlmostEqual(-1.4, torques[i], places=6, msg=f"ljtc {ljtc} frame {i}")  # at the side limit, so saturated ...
        self.assertTrue(limited[i], msg=f"ljtc {ljtc} frame {i}")  # ... but limited
        self.assertEqual(0.0, sat_time[i], msg=f"ljtc {ljtc} frame {i}")
      self.assertNotIn(True, alerts[:hold + timer], msg=f"ljtc {ljtc}")
      self.assertTrue(alerts[hold + timer], msg=f"ljtc {ljtc}")  # 0.4 s after the hold starts

  def test_command_parked_below_the_limit_counts(self):
    # when the motor clips, the 350 motor-error rule parks the command below L: at 2094 under L 2100, with the request at the
    # side limit (1.4), every parked frame counts as saturation. The climb up to it (the last step 9) was limited
    for sign in (1.0, -1.0):
      rig = Rig(code=12)
      up = rig.limits.STEER_DELTA_UP
      self.judge(rig.cap, sign * 1.4, sign * TORQUE_CAP_BASE)  # the frame before: the command at 1500
      for s in [TORQUE_CAP_BASE + up * (k + 1) for k in range(39)] + [2094]:  # 1515 to 2085, then 2094
        self.assertEqual((True, False), self.judge(rig.cap, sign * 1.4, sign * s), msg=f"sign {sign} sent {s}")
      for i in range(50):
        self.assertEqual((False, True), self.judge(rig.cap, sign * 1.4, sign * 2094), msg=f"sign {sign} parked {i}")

  def test_command_creeping_up_counts(self):
    # a command that creeps up by less than half the car controller's rate-up step per frame (7 of 15: the 350 rule on a
    # motor that follows slowly) is not a climb: with the request beyond it, every frame counts as saturation (L 3800).
    # Just over half a step (8 per frame) is a climb
    for sign in (1.0, -1.0):
      rig = Rig(code=TORQUE_CAP_CODE_MAX)
      half = rig.limits.STEER_DELTA_UP // 2
      self.assertEqual(7, half)
      self.judge(rig.cap, sign * 1.6, sign * 1800)  # the frame before
      for k in range(1, 30):
        self.assertEqual((False, True), self.judge(rig.cap, sign * 1.6, sign * (1800 + half * k)), msg=f"sign {sign} frame {k}")
      cap = Rig(code=TORQUE_CAP_CODE_MAX).cap
      self.judge(cap, sign * 1.6, sign * 1800)
      for k in range(1, 30):
        self.assertEqual((True, False), self.judge(cap, sign * 1.6, sign * (1800 + (half + 1) * k)), msg=f"sign {sign} frame {k}")

  def test_no_climb_from_before_a_lat_inactive_frame(self):
    # the climb test compares with the command of the previous call; cap 1's frame with CC.latActive off forgets it, so the
    # first active frame after a gap is judged without it: no climb from a stale value. Without the gap the same frame climbs
    for gap in (0, 1, 30):
      for sign in (1.0, -1.0):
        rig = Rig(code=TORQUE_CAP_CODE_MAX)
        rig.latch_frame()
        self.judge(rig.cap, sign * 1.6, sign * 1800)  # remembered: 1800
        for _ in range(gap):
          rig.latch_frame(active=False)
        rig.latch_frame()  # active again
        expected = (True, False) if gap == 0 else (False, True)  # a climb from 1800, else the request beyond 1815 counts
        self.assertEqual(expected, self.judge(rig.cap, sign * 1.6, sign * 1815), msg=f"gap {gap} sign {sign}")
    # held by the tune, cap 1's frame returns at once but still forgets it: today's rule, |1.0 - 1.0|
    rig = Rig(code=12, nnlc=True)
    self.judge(rig.cap, 1.0, 1485)
    rig.latch_frame(active=False)
    self.assertFalse(rig.cap.limited_by_safety(1.0, 1.0))
    # a remembered command on the other side is never the start of a climb either
    cap = Rig(code=TORQUE_CAP_CODE_MAX).cap
    self.judge(cap, -1.6, -1800)
    self.assertEqual((False, True), self.judge(cap, 1.6, 1815))

  def test_one_stale_car_output_frame_in_a_climb(self):
    # carOutput not updated on one frame in the middle of the climb from 1500 to 2100 (the same command twice): at most that
    # frame counts; the next one, a step above it, is a climb again
    for code in (12, TORQUE_CAP_CODE_MAX):
      for sign in (1.0, -1.0):
        rig = Rig(code=code)
        up = rig.limits.STEER_DELTA_UP
        sent = [TORQUE_CAP_BASE + up * (k + 1) for k in range(40)]  # 1515 to 2100
        stale = 20
        sent.insert(stale, sent[stale - 1])  # 1800 twice
        self.judge(rig.cap, sign * 1.4, sign * TORQUE_CAP_BASE)  # the frame before: the command at 1500
        counted = []
        for i, s in enumerate(sent):
          limited, counts = self.judge(rig.cap, sign * 1.4, sign * s)
          if counts:
            counted.append(i)
          if i != stale:
            self.assertTrue(limited, msg=f"code {code} sign {sign} frame {i}")
        self.assertLessEqual(set(counted), {stale}, msg=f"code {code} sign {sign}")


class TestTorqueCapEase(unittest.TestCase):
  def setUp(self):
    self.push = EASE_ON_TORQUE + 50

  def test_three_frames_in_one_second_out(self):
    for mph in SPEEDS_MPH:
      v = mph * CV.MPH_TO_MS
      rig = Rig(code=12)
      for k in range(EASE_ON_FRAMES):
        state = rig.latch_frame(driver=self.push, v=v)
        expected = 1.0 if k == EASE_ON_FRAMES - 1 else 1.4
        self.assertEqual((1.4, expected), rig.cap.limits, msg=f"{mph} mph push frame {k + 1}")
      self.assertEqual(TorqueCapState.eased, state)
      for k in range(1, EASE_OFF_FRAMES + 1):
        state = rig.latch_frame(driver=0.0, v=v)
        expected = 1.4 if k == EASE_OFF_FRAMES else 1.0
        self.assertEqual((1.4, expected), rig.cap.limits, msg=f"{mph} mph release frame {k}")
      self.assertEqual(TorqueCapState.raised, state)

  def test_exactly_100_never_eases(self):
    rig = Rig(code=12)
    for _ in range(300):
      rig.latch_frame(driver=EASE_ON_TORQUE)
      rig.latch_frame(driver=-EASE_ON_TORQUE)
    self.assertEqual((1.4, 1.4), rig.cap.limits)
    self.assertEqual(TorqueCapState.raised, rig.cap.state)

  def test_helping_never_lowers_the_command(self):
    # a right command pinned at the raised limit and the driver pushing right with it: only LEFT, the side the command is
    # not using, is lowered, and the command stays at -1.4
    rig = Rig(code=12)
    for _ in range(50):
      rig.frame(v=25.0, e_la=4.0)
    torques = [rig.frame(v=25.0, e_la=4.0, driver=-300.0)[0] for _ in range(200)]
    self.assertTrue(all(t == -1.4 for t in torques))
    self.assertEqual((1.0, 1.4), rig.cap.limits)

  def test_no_flicker_with_a_hand_at_90_to_110(self):
    rig = Rig(code=12)
    hand = [90, 104, 96, 110, 101, 102, 95, 108, 109, 103, 92, 100, 105, 99]
    right = []
    for i in range(1400):
      rig.latch_frame(driver=float(hand[i % len(hand)]))
      right.append(rig.cap.right)
      self.assertEqual(1.4, rig.cap.left)
    changes = sum(1 for a, b in itertools.pairwise(right) if a != b)
    self.assertLessEqual(changes, 1)

  def test_logged_override_onset(self):
    # a logged override onset: the driver pushed left against a command held at the right limit, until the EPS yielded
    self.assertEqual(len(EPISODE_DRIVER), len(EPISODE_SENT))
    self.assertTrue(all(s < 0 for s in EPISODE_SENT))
    self.assertTrue(all(abs(d) < MAX_USER_TORQUE for d in EPISODE_DRIVER))
    on = next(i for i in range(EASE_ON_FRAMES - 1, len(EPISODE_DRIVER))
              if all(EPISODE_DRIVER[j] > EASE_ON_TORQUE for j in range(i - EASE_ON_FRAMES + 1, i + 1)))
    self.assertEqual(74, on)
    self.assertLessEqual(on, EPISODE_ONSET)  # the ease starts before the 350 rule pulled the command
    for ljtc in (True, False):
      for code in (12, TORQUE_CAP_CODE_MAX):
        rig = Rig(code=code, ljtc=ljtc)
        raised = rig.cap.limit / 1500
        for _ in range(60):
          rig.frame(v=14.0, e_la=4.0)  # the request at the right limit
        cap2 = OpposingEase()  # the car controller's ease, fed the same driver torque
        for i, d in enumerate(EPISODE_DRIVER):
          torque, _ = rig.frame(v=14.0, e_la=4.0, driver=float(d))
          left, right = rig.cap.limits
          self.assertEqual(raised, left, msg=f"ljtc {ljtc} code {code} frame {i}: the unopposed side never drops")
          self.assertEqual(1.0 if i >= on else raised, right, msg=f"ljtc {ljtc} code {code} frame {i}")
          self.assertAlmostEqual(-right, torque, places=9, msg=f"ljtc {ljtc} code {code} frame {i}")
          cap2.update(float(d))
          ceilings = cap2.ceilings(rig.cap.limit)
          self.assertLessEqual(left * 1500, ceilings[0] + 1e-6)
          self.assertLessEqual(right * 1500, ceilings[1] + 1e-6)

  def test_cap1_never_above_cap2_for_every_code(self):
    rig = Rig(code=12)
    pattern = [0.0] * 20 + [150.0] * 40 + [30.0] * 120 + [-180.0] * 30 + [0.0] * 10 + [95.0, 105.0] * 20 + [-250.0] * 5 + [0.0] * 130
    frames = [messages(driver=d, sent=0.0, motor=0.0) for d in pattern]
    for code in range(1, TORQUE_CAP_CODE_MAX + 1):
      CP, CP_SP, _ = car_params(code)
      cap = TorqueCap(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), FakeParams({"TorqueControlTune": 0.0}))
      cap.attach(rig.lac)
      cap2 = OpposingEase()
      for d, sm in zip(pattern, frames, strict=True):
        cap.update(sm, True)
        cap2.update(d)
        ceil_left, ceil_right = cap2.ceilings(cap.limit)
        self.assertLessEqual(cap.left * 1500, ceil_left + 1e-6, msg=f"code {code}")
        self.assertLessEqual(cap.right * 1500, ceil_right + 1e-6, msg=f"code {code}")


class TestTorqueCapFaultLatch(unittest.TestCase):
  def setUp(self):
    self.rig = None

  def after_cut(self, v, start, flag_frames, permanent=False, rate_frames=MAX_STEER_RATE_FRAMES + 1):
    """armed and requesting, one fast-wheel cut (the request bit off on the 18th fast frame), then a fault flag that starts
    `start` frames after the cut frame and lasts `flag_frames`. Returns the state after each flag frame."""
    rig = self.rig = Rig(code=12)
    for _ in range(30):
      rig.latch_frame(v=v)
    for _ in range(rate_frames):
      rig.latch_frame(v=v, rate=FAST_WHEEL)
    for _ in range(start - 1):
      rig.latch_frame(v=v)
    states = [rig.latch_frame(v=v, fault=not permanent, permanent=permanent) for _ in range(flag_frames)]
    for _ in range(30):
      rig.latch_frame(v=v)
    return states

  def test_cut_exception(self):
    outcomes = {}
    for mph in SPEEDS_MPH:
      v = mph * CV.MPH_TO_MS
      results = []
      for start in (1, 5, FAULT_EXCUSE_FRAMES):
        for flag_frames in (1, 4, FAULT_EXCUSE_FRAMES):
          states = self.after_cut(v, start, flag_frames)
          self.assertEqual(TorqueCapState.raised, self.rig.cap.state, msg=f"{mph} mph start {start} frames {flag_frames}")
          self.assertEqual([], self.rig.cap.params.writes)
          results.append(states)
      # a flag 11 frames after the cut was not caused by it: it trips at once
      states = self.after_cut(v, FAULT_EXCUSE_FRAMES + 1, 1)
      self.assertEqual([TorqueCapState.endedFault], states, msg=f"{mph} mph")
      results.append(states)
      # a real fault after a cut (~2 s) trips at its 11th frame
      states = self.after_cut(v, 5, 200)
      self.assertEqual(FAULT_EXCUSE_FRAMES, states.index(TorqueCapState.endedFault), msg=f"{mph} mph")
      self.assertEqual([(TORQUE_CAP_PARAM, 1500)], self.rig.cap.params.writes)
      results.append(states)
      # the permanent flag the same way
      self.assertEqual(TorqueCapState.raised, self.after_cut(v, 3, 4, permanent=True)[-1])
      self.assertEqual(FAULT_EXCUSE_FRAMES, self.after_cut(v, 3, 50, permanent=True).index(TorqueCapState.endedFault))
      outcomes[mph] = results
    # no speed term: the same outcome at every speed
    self.assertEqual(1, len({repr(r) for r in outcomes.values()}))

  def test_a_flag_on_the_cut_frame_trips(self):
    # the flag in carState came before the car controller sent the cut frame, so the cut cannot excuse it
    rig = Rig(code=12)
    for _ in range(30):
      rig.latch_frame()
    for _ in range(MAX_STEER_RATE_FRAMES):
      rig.latch_frame(rate=FAST_WHEEL)
    self.assertEqual(TorqueCapState.endedFault, rig.latch_frame(rate=FAST_WHEEL, fault=True))

  def test_release_excuses_a_short_flag(self):
    # the 500 driver-torque release (carcontroller.py lat_active) is a request-0 frame like a cut
    rig = Rig(code=12)
    for _ in range(30):
      rig.latch_frame()
    rig.latch_frame(driver=MAX_USER_TORQUE)
    for _ in range(3):
      rig.latch_frame()
    for _ in range(4):
      rig.latch_frame(fault=True)
    for _ in range(30):
      rig.latch_frame()
    self.assertEqual(TorqueCapState.raised, rig.cap.state)

  def test_flag_while_requesting_trips_at_once(self):
    for mph in SPEEDS_MPH:
      rig = Rig(code=12)
      for _ in range(30):
        rig.latch_frame(v=mph * CV.MPH_TO_MS)
      with patch.object(torque_cap_mod, "cloudlog") as cl:
        state = rig.latch_frame(v=mph * CV.MPH_TO_MS, fault=True)
      self.assertEqual(TorqueCapState.endedFault, state)
      self.assertEqual((1.0, 1.0), rig.cap.limits)
      self.assertEqual("torque_cap_ended", cl.event.call_args.args[0])
      self.assertEqual("endedFault", cl.event.call_args.kwargs["state"])
      self.assertEqual(2100, cl.event.call_args.kwargs["limit"])
      self.assertEqual([(TORQUE_CAP_PARAM, 1500)], rig.cap.params.writes)
      self.assertIs(int, type(rig.cap.params.writes[0][1]))  # the real Params takes a plain int for an INT key

  def test_not_armed_before_the_first_active_frame(self):
    rig = Rig(code=12)
    for _ in range(200):
      rig.latch_frame(active=False, fault=True)
    for _ in range(50):
      rig.latch_frame(active=False, lka=EPS_LKA_STANDBY)
    for _ in range(30):
      rig.latch_frame()
    self.assertEqual(TorqueCapState.raised, rig.cap.state)
    self.assertEqual([], rig.cap.params.writes)

  def test_flickering_flag_is_one_episode(self):
    # short flags that come back within 10 frames continue one episode: they cannot excuse each other through the releases
    # they cause, and trip on the 11th flag frame
    rig = Rig(code=12)
    for _ in range(30):
      rig.latch_frame()
    for _ in range(MAX_STEER_RATE_FRAMES + 1):
      rig.latch_frame(rate=FAST_WHEEL)
    rig.latch_frame()
    states = []
    for _ in range(3):
      states += [rig.latch_frame(fault=True) for _ in range(4)]
      states += [rig.latch_frame() for _ in range(5)]
    flag_states = [s for k, s in enumerate(states) if k % 9 < 4]
    self.assertEqual(FAULT_EXCUSE_FRAMES, flag_states.index(TorqueCapState.endedFault))

  def flag_bursts(self, first, flag_frames, clear_frames, bursts=40):
    """armed and requesting, one request-0 frame that excuses the first burst (first: 'cut', a fast-wheel cut, or 'release',
    the 500 driver release), then from 2 frames after it `bursts` bursts of `flag_frames` fault flags, each followed by
    `clear_frames` clear frames. Returns the state after each flag frame."""
    rig = self.rig = Rig(code=12)
    for _ in range(30):
      rig.latch_frame()
    if first == "cut":
      for _ in range(MAX_STEER_RATE_FRAMES + 1):
        rig.latch_frame(rate=FAST_WHEEL)
    else:
      rig.latch_frame(driver=MAX_USER_TORQUE)
    rig.latch_frame()
    states = []
    for _ in range(bursts):
      states += [rig.latch_frame(fault=True) for _ in range(flag_frames)]
      for _ in range(clear_frames):
        rig.latch_frame()
    return states

  def test_flag_back_after_10_clear_frames_continues_the_episode(self):
    # each flag frame drops the request on the next frame. A flag back after 10 clear frames is 10 frames after that
    # request-0 frame, so it continues the episode instead of being excused by it: the bursts trip at the 11th flag frame
    # with one write of 1500, whatever their length and whichever release excused the first burst
    for first in ("cut", "release"):
      for flag_frames in (1, 2, 4, FAULT_EXCUSE_FRAMES):
        states = self.flag_bursts(first, flag_frames, FAULT_EXCUSE_FRAMES)
        self.assertEqual(FAULT_EXCUSE_FRAMES, states.index(TorqueCapState.endedFault), msg=f"{first}, bursts of {flag_frames}")
        self.assertEqual([(TORQUE_CAP_PARAM, 1500)], self.rig.cap.params.writes, msg=f"{first}, bursts of {flag_frames}")

  def test_flag_back_after_11_clear_frames_trips_at_once(self):
    # after 11 clear frames a flag starts a new episode, and the request-0 frame the previous flag caused is 11 frames back,
    # beyond the excuse: the first flag of the second burst trips
    for first in ("cut", "release"):
      for flag_frames in (1, 2, 4, FAULT_EXCUSE_FRAMES):
        states = self.flag_bursts(first, flag_frames, FAULT_EXCUSE_FRAMES + 1)
        self.assertEqual(flag_frames, states.index(TorqueCapState.endedFault), msg=f"{first}, bursts of {flag_frames}")
        self.assertEqual([(TORQUE_CAP_PARAM, 1500)], self.rig.cap.params.writes, msg=f"{first}, bursts of {flag_frames}")

  def test_separate_short_flags_after_separate_cuts(self):
    rig = Rig(code=12)
    for _ in range(30):
      rig.latch_frame()
    for _ in range(5):
      for _ in range(MAX_STEER_RATE_FRAMES + 1):
        rig.latch_frame(rate=FAST_WHEEL)
      for _ in range(2):
        rig.latch_frame()
      for _ in range(4):
        rig.latch_frame(fault=True)
      for _ in range(40):
        rig.latch_frame()
    self.assertEqual(TorqueCapState.raised, rig.cap.state)

  def test_one_write_and_1_for_the_rest_of_the_drive(self):
    rig = Rig(code=TORQUE_CAP_CODE_MAX)
    for _ in range(30):
      rig.latch_frame()
    rig.latch_frame(fault=True)
    for _ in range(300):
      rig.latch_frame(fault=True)
      rig.latch_frame(lka=EPS_LKA_STANDBY)
      rig.latch_frame()
    self.assertEqual(TorqueCapState.endedFault, rig.cap.state)  # the first trip names the drive's end
    self.assertEqual([(TORQUE_CAP_PARAM, 1500)], rig.cap.params.writes)
    self.assertEqual((1.0, 1.0), rig.cap.limits)
    self.assertEqual({'state': TorqueCapState.endedFault, 'limit': 3800, 'left': 1.0, 'right': 1.0}, rig.cap.published())

  def test_a_failed_write_does_not_stop_controlsd(self):
    rig = Rig(code=12)

    def fail(*a, **k):
      raise OSError("read-only")

    rig.cap.params.put = fail
    for _ in range(30):
      rig.latch_frame()
    with patch.object(torque_cap_mod, "cloudlog") as cl:
      self.assertEqual(TorqueCapState.endedFault, rig.latch_frame(fault=True))
    self.assertTrue(cl.exception.called)
    self.assertEqual((1.0, 1.0), rig.cap.limits)


class TestTorqueCapStandbyLatch(unittest.TestCase):
  def setUp(self):
    self.rig = Rig(code=12)
    for _ in range(30):
      self.rig.latch_frame()

  def test_standby_while_requesting_trips_after_10_frames(self):
    states = [self.rig.latch_frame(lka=EPS_LKA_STANDBY) for _ in range(30)]
    self.assertEqual(STANDBY_FRAMES, states.index(TorqueCapState.endedStandby))
    self.assertEqual([(TORQUE_CAP_PARAM, 1500)], self.rig.cap.params.writes)
    self.assertEqual((1.0, 1.0), self.rig.cap.limits)

  def test_short_standby_does_not_trip(self):
    for _ in range(20):
      for _ in range(STANDBY_FRAMES):
        self.rig.latch_frame(lka=EPS_LKA_STANDBY)
      self.rig.latch_frame()
    self.assertEqual(TorqueCapState.raised, self.rig.cap.state)

  def test_standby_after_a_cut_does_not_trip(self):
    # one standby sample after a cut is normal: the request is off on the cut frame and the run stays short
    for _ in range(MAX_STEER_RATE_FRAMES + 1):
      self.rig.latch_frame(rate=FAST_WHEEL)
    for _ in range(4):
      self.rig.latch_frame(lka=EPS_LKA_STANDBY)
    for _ in range(30):
      self.rig.latch_frame()
    self.assertEqual(TorqueCapState.raised, self.rig.cap.state)

  def test_standby_without_the_request_does_not_trip(self):
    for _ in range(100):
      self.rig.latch_frame(active=False, lka=EPS_LKA_STANDBY)
    for _ in range(100):
      self.rig.latch_frame(driver=MAX_USER_TORQUE + 10, lka=EPS_LKA_STANDBY)  # the driver's release: the request is off
    self.assertFalse(self.rig.cap.ended)
    self.assertEqual(TorqueCapState.eased, self.rig.cap.state)  # the hand eased the right side, nothing more
    self.assertEqual([], self.rig.cap.params.writes)


class TestTorqueCapCollapseLatch(unittest.TestCase):
  def setUp(self):
    self.variants = (FITTED_MOTOR, SLOWER_MOTOR, SLOWEST_MOTOR)

  def test_ignore_saw_tooth_runs(self):
    # the modelled "ignore" reaction: the 350 rule pulls the command back under 1500 and it saw-tooths; the runs above 1500
    # are 5, 9 and 19-20 frames for the three motors (the road study's 4b variants)
    sent, _ = eps_model(2100, 'ignore', FITTED_MOTOR)
    self.assertEqual((1397, 1547), (min(sent[100:]), max(sent[100:])))
    longest = []
    for variant in self.variants:
      for L in (2100, 3800):
        sent, _ = eps_model(L, 'ignore', variant)
        longest.append(max(runs_above_base(sent[100:])))
      self.assertEqual(1, len(set(longest[-2:])))
    self.assertEqual([5, 5, 9, 9, 20, 20], longest)
    self.assertIn(19, runs_above_base(eps_model(2100, 'ignore', SLOWEST_MOTOR)[0][100:]))
    self.assertEqual(19, max(runs_above_base(eps_model(1650, 'ignore', SLOWEST_MOTOR)[0][100:])))

  def test_ignore_trips_within_half_a_second(self):
    for variant in self.variants:
      for L in (2100, 3800):
        sent, seen = eps_model(L, 'ignore', variant)
        first = next(i for i, s in enumerate(sent) if abs(s) > TORQUE_CAP_BASE)
        trip = detector_trip(sent, seen)
        self.assertIsNotNone(trip, msg=f"{variant} L {L}")
        self.assertLessEqual(trip - first, 50, msg=f"{variant} L {L}")

  def test_collapse_to_0_trips_within_9_frames(self):
    for L in (2100, 3800):
      sent, seen = eps_model(L, 'accept', FITTED_MOTOR, n=500, collapse_at=300)
      self.assertEqual(L, sent[299])  # at the raised limit with the motor following
      trip = detector_trip(sent, seen)
      self.assertIsNotNone(trip, msg=f"L {L}")
      self.assertGreaterEqual(trip, 300)
      self.assertLessEqual(trip - 300, 9, msg=f"L {L}")

  def test_silent_clip_and_accept_never_trip(self):
    for mode in ('silent', 'accept'):
      for variant in self.variants:
        for L in (2100, 3800):
          sent, seen = eps_model(L, mode, variant)
          self.assertIsNone(detector_trip(sent, seen), msg=f"{mode} {variant} L {L}")

  def test_exclusion_driver_hand(self):
    # from frame 60 the motor drops to 0 under a steady 2000: every frame would count, unless the hand is above 100
    self.assertIsNone(first_count(collapse_frames(driver=COLLAPSE_DRIVER_MAX + 1)))
    self.assertIsNone(first_count(collapse_frames(driver=-(COLLAPSE_DRIVER_MAX + 1))))
    self.assertEqual(60, first_count(collapse_frames(driver=COLLAPSE_DRIVER_MAX)))  # helping at 100
    self.assertEqual(60, first_count(collapse_frames(driver=-COLLAPSE_DRIVER_MAX)))  # opposing at 100 is not over 100
    self.assertEqual(60, first_count(collapse_frames()))

  def test_exclusion_opposing_push(self):
    # one push over 100 against the command excludes its own frame and the next 29 (0.3 s)
    self.assertEqual(40 + COLLAPSE_OPPOSE_FRAMES, first_count(collapse_frames(oppose_at=40)))
    self.assertEqual(50 + COLLAPSE_OPPOSE_FRAMES, first_count(collapse_frames(oppose_at=50)))
    self.assertEqual(60, first_count(collapse_frames(oppose_at=60 - COLLAPSE_OPPOSE_FRAMES)))

  def test_exclusion_after_a_request_0_frame(self):
    # a cut or a release lets the motor go on purpose: the request-0 frame and the 9 after it never count
    self.assertEqual(55 + COLLAPSE_REQUEST_FRAMES, first_count(collapse_frames(request_off_at=55)))
    self.assertEqual(60 + COLLAPSE_REQUEST_FRAMES, first_count(collapse_frames(request_off_at=60)))
    self.assertEqual(60, first_count(collapse_frames(request_off_at=60 - COLLAPSE_REQUEST_FRAMES)))

  def test_counts_only_above_1500(self):
    self.assertIsNone(first_count(collapse_frames(sent=TORQUE_CAP_BASE)))
    self.assertEqual(60, first_count(collapse_frames(sent=TORQUE_CAP_BASE + 1)))
    self.assertEqual(60, first_count(collapse_frames(sent=-2000.0)))  # either direction

  def test_collapse_trips_cap1(self):
    for L, code in ((2100, 12), (3800, TORQUE_CAP_CODE_MAX)):
      rig = Rig(code=code)
      for _ in range(60):
        rig.latch_frame(sent=TORQUE_CAP_BASE, motor=MOTOR_GAIN * TORQUE_CAP_BASE)  # a long engagement at 1500
      sent, seen = eps_model(L, 'ignore', FITTED_MOTOR, n=100)
      previous = TORQUE_CAP_BASE
      states = []
      with patch.object(torque_cap_mod, "cloudlog") as cl:
        for i in range(len(sent)):
          states.append(rig.latch_frame(sent=previous, motor=seen[i]))
          previous = sent[i]
      trip = states.index(TorqueCapState.endedCollapse)
      self.assertLessEqual(trip, 50)
      self.assertEqual("endedCollapse", cl.event.call_args.kwargs["state"])
      self.assertEqual([(TORQUE_CAP_PARAM, 1500)], rig.cap.params.writes)
      self.assertEqual((1.0, 1.0), rig.cap.limits)


if __name__ == "__main__":
  unittest.main()
