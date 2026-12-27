"""
HL-FEAT(angle-limit): the angle force limit (ToyotaAngleSteeringForce) from the car start to the end of a raise, on the
openpilot side.

- the car start (sunnypilot/selfdrive/car/interfaces.py): the stored value reaches the latch, and 1500 does on any panda but
  this build's;
- controlsd's side (sunnypilot/selfdrive/controls/lib/angle_limit.py): what it publishes, and that an EPS fault while
  steering ends the raise for the drive and stores 1500, once, without ever taking controlsd down;
- which of the two limits controlsd builds (controlsd_ext.py), and that the angle one leaves controlsd's torque hooks alone;
- the notices at the start and at the end of a raise (car_specific.py, events.py);
- when a wheel that stops short of openpilot's angle counts for the "turn exceeds limit" alert (latcontrol_angle.py).
A real Highlander CarInterface and the real latch build the car params. FakeParams only, never a real Params; every cloudlog is
patched. unittest.TestCase with setUp only.
"""
import ast
import math
import os
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarControlSP
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.angle_limit import latched_angle_limit
from opendbc.sunnypilot.car.toyota.angle_steer import RAISE_ENDED_CONTROLSD, RAISE_ENDED_FAULT, RAISE_ENDED_STANDBY
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.sunnypilot.angle_steer.rules import angle_steer_by_switch, turn_falls_short
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces
from openpilot.sunnypilot.selfdrive.car.tests import test_torque_cap_notices as notices
from openpilot.sunnypilot.selfdrive.controls.lib import angle_limit
from openpilot.sunnypilot.selfdrive.controls.lib.angle_limit import STEERED_FRAMES, AngleLimit

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
KEY, ANGLE, FEEL, TORQUE_MAX = "ToyotaAngleSteeringForce", "ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel", "ToyotaSteerTorqueMax"
COMMIT = "1a2b3c4d5e6f708192a3b4c5d6e7f8091a2b3c4d"  # a made-up GitCommit
THIS_PANDA = {"PandaFwVersion": "DEV-1a2b3c4d-DEBUG", "GitCommit": COMMIT}
State = CarControlSP.TorqueCapState
WHEEL_95 = {'wheel': 95, 'wheelEnded': False}  # HL-FEAT(wheel-limit): its two fields on a drive at 95
EXT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "controlsd_ext.py"))
SELFDRIVED = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 5, "selfdrive", "selfdrived", "selfdrived.py"))


def car_params(platform=HIGHLANDER, **stored):
  CarInterface = interfaces[platform]
  CP = CarInterface.get_params(platform, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if CP.brand == "toyota":
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, platform, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in stored.items()])
  return CP, CP_SP


class FakeParams:
  def __init__(self, fail=False, **stored):
    self.stored, self.fail = stored, fail
    self.writes: list[tuple] = []

  def get(self, key, block=False, return_default=False):
    return self.stored.get(key)

  def get_bool(self, key):
    return bool(self.stored.get(key, False))

  def put(self, key, value):  # not blocking: controlsd never waits for the disk
    if self.fail:
      raise OSError("no space")
    self.writes.append((key, value))


class Drive:
  """AngleLimit as controlsd steps it: one frame at a time, latActive off on the frames with a fault flag."""

  def __init__(self, limit=1750, fail=False, feel=0):
    _, CP_SP = car_params(**{ANGLE: 1, FEEL: feel, KEY: limit})
    self.params = FakeParams(fail)
    self.cap = AngleLimit(CP_SP, self.params)

  def run(self, n, lat=True, temporary=False, permanent=False, car=0):
    """car: carStateSP.angleLimitEnded, the car controller's own end of the raise"""
    sm = {'carState': NS(steerFaultTemporary=temporary, steerFaultPermanent=permanent), 'carStateSP': NS(angleLimitEnded=car)}
    with patch.object(angle_limit, "cloudlog") as log:
      for _ in range(n):
        self.cap.update(sm, lat and not temporary and not permanent)
    return log


class TestCarStart(unittest.TestCase):
  def start(self, **stored):
    with patch.object(sp_interfaces, "cloudlog"):
      values = sp_interfaces.initialize_params(FakeParams(**stored))
    return {k: v for d in values for k, v in d.items()}

  def test_this_builds_panda_gets_the_stored_limit(self):
    values = self.start(**{ANGLE: True, FEEL: False, KEY: 1750}, **THIS_PANDA)
    self.assertEqual(1750, values[KEY])
    _, CP_SP = car_params(**{k: values[k] for k in (ANGLE, FEEL, KEY)})
    self.assertEqual(1750, latched_angle_limit(CP_SP))

  def test_any_other_panda_gets_1500(self):
    for version in ("DEV-deadbeef-DEBUG", "bootstub", "", None):
      values = self.start(**{ANGLE: True, KEY: 2250, "PandaFwVersion": version, "GitCommit": COMMIT})
      self.assertEqual((False, 1500), (values[ANGLE], values[KEY]), version)


class TestControlsdSide(unittest.TestCase):
  def test_published(self):
    self.assertEqual({'state': State.inert, 'limit': 1500, 'left': 1.0, 'right': 1.0, **WHEEL_95}, Drive(1500).cap.published())
    self.assertEqual({'state': State.inert, 'limit': 1500, 'left': 1.0, 'right': 1.0, **WHEEL_95}, Drive(1750, feel=1).cap.published())
    self.assertEqual({'state': State.raised, 'limit': 1800, 'left': 1.2, 'right': 1.2, **WHEEL_95}, Drive(1800).cap.published())
    d = Drive(2250)
    d.run(10)
    d.run(1, temporary=True)
    self.assertEqual({'state': State.endedFault, 'limit': 2250, 'left': 1.0, 'right': 1.0, **WHEEL_95}, d.cap.published())
    # and the message takes each of them
    for cap in (Drive(1500).cap, Drive(1800).cap, d.cap):
      msg = custom.CarControlSP.new_message()
      msg.torqueCap = cap.published()
      self.assertEqual(str(cap.published()['state']), str(msg.torqueCap.state))

  def test_a_fault_while_steering_ends_the_raise_and_stores_1500_once(self):
    for kind in ("temporary", "permanent"):
      d = Drive(2000)
      d.run(500)
      self.assertIsNone(d.cap.ended)
      log = d.run(3, **{kind: True})
      self.assertEqual(State.endedFault, d.cap.ended)
      log.event.assert_called_once_with("angle_limit_ended", state="endedFault", limit=2000)
      d.run(200)
      d.run(3, **{kind: True})
      self.assertEqual([(KEY, 1500)], d.params.writes)

  def test_only_a_fault_that_begins_while_steering_or_within_a_second(self):
    for off, ends in ((0, True), (STEERED_FRAMES - 1, True), (STEERED_FRAMES, True), (STEERED_FRAMES + 1, False), (1000, False)):
      d = Drive()
      d.run(50)
      d.run(off, lat=False)
      d.run(5, lat=False, temporary=True)
      self.assertEqual(ends, d.cap.ended is not None, off)
    # the EPS's fault states while it starts up: openpilot has not steered yet
    d = Drive()
    d.run(20, lat=False, temporary=True)
    d.run(20, lat=False)
    d.run(200)
    self.assertIsNone(d.cap.ended)
    # a flag that was already there when steering began did not begin while steering
    d = Drive()
    d.run(200, lat=False, temporary=True)
    d.run(50, temporary=True)
    self.assertIsNone(d.cap.ended)

  def test_the_car_controller_ends_it(self):
    # an EPS that quits without a fault is seen by the car controller's watchdog only; a fault may reach it first
    for why, state in ((RAISE_ENDED_STANDBY, State.endedStandby), (RAISE_ENDED_FAULT, State.endedFault), (RAISE_ENDED_CONTROLSD, State.endedFault)):
      d = Drive(2000)
      d.run(50)
      d.run(5, car=why)
      self.assertEqual(state, d.cap.published()['state'])
      d.run(50, temporary=True, car=why)
      self.assertEqual(state, d.cap.published()['state'])  # the first reason stays
      self.assertEqual([(KEY, 1500)], d.params.writes)

  def test_a_failed_write_does_not_stop_controlsd(self):
    d = Drive(2000, fail=True)
    d.run(10)
    log = d.run(1, temporary=True)
    self.assertEqual(1, log.exception.call_count)
    self.assertEqual(State.endedFault, d.cap.published()['state'])

  def test_at_1500_nothing_is_read_or_written(self):
    d = Drive(1500)
    for _ in range(10):
      d.cap.update({}, True)  # an empty sm: any read would raise
    self.assertEqual([], d.params.writes)

  def test_controlsds_torque_hooks_are_todays(self):
    cap = Drive(2250).cap
    self.assertTrue(cap.inert)
    # active only makes controlsd_ext subscribe carStateSP, which it reads for the car controller's end of the raise
    self.assertEqual((True, False), (cap.active, Drive(1500).cap.active))
    self.assertIsNone(cap.attach(object()))
    for torque in (-3., -1., 0., 0.4, 2.):
      self.assertEqual(torque, cap.clip(torque))

  def test_controlsd_ext_builds_it_on_angle_drives_only(self):
    with open(EXT) as f:
      src = f.read()
    self.assertIn("self.torque_cap = AngleLimit(self.CP_SP, params) if angle_steer_by_switch(CP, self.CP_SP) else TorqueCap(CP, self.CP_SP, params)", src)
    ast.parse(src)
    for stored, angle in (({ANGLE: 1, KEY: 1750}, True), ({ANGLE: 0, KEY: 1750}, False), ({TORQUE_MAX: 2100}, False)):
      self.assertEqual(angle, angle_steer_by_switch(*car_params(**stored)))


class TestTurnExceedsLimit(unittest.TestCase):
  """LatControlAngle's saturation ("take control, turn exceeds limit" needs it) on the car the switch steers by angle"""

  def flags(self, stored, v, short_deg, seconds=2.0, platform=HIGHLANDER):
    """per controlsd frame, whether the wheel this many degrees short of the asked angle counts as saturated"""
    CP, CP_SP = car_params(platform, **stored)
    lac = LatControlAngle(CP, CP_SP, None, DT_CTRL)
    VM = VehicleModel(CP)
    curvature = 1.5 / v ** 2
    want = math.degrees(VM.get_steer_from_curvature(-curvature, v, 0.))
    CS = NS(vEgo=v, steeringAngleDeg=want + math.copysign(short_deg, -want), steeringPressed=False)
    params = NS(roll=0., angleOffsetDeg=0.)
    return [lac.update(True, CS, VM, params, False, curvature, None, False, 0.)[2].saturated for _ in range(int(seconds / DT_CTRL))]

  def degrees(self, v, lat_accel):
    CP, _ = car_params(**{ANGLE: 1})
    return math.degrees(VehicleModel(CP).get_steer_from_curvature(lat_accel / v ** 2, v, 0.))

  def test_at_highway_speed_a_quarter_of_a_m_s2_is_enough(self):
    for mph in (50, 69, 80):
      v = mph / 2.237
      limit = self.degrees(v, 0.25)
      self.assertLess(limit, 2.5)
      flags = self.flags({ANGLE: 1}, v, limit + 0.05)
      self.assertFalse(any(flags[:75]))          # after 0.8 s, the car's limit timer
      self.assertTrue(all(flags[-100:]), mph)
      self.assertFalse(any(self.flags({ANGLE: 1}, v, limit - 0.05)), mph)

  def test_in_town_it_is_todays_2_5_degrees(self):
    for mph in (15, 25, 35):
      v = mph / 2.237
      self.assertGreater(self.degrees(v, 0.25), 2.5)
      self.assertFalse(any(self.flags({ANGLE: 1}, v, 2.45)), mph)
      self.assertTrue(self.flags({ANGLE: 1}, v, 2.55)[-1], mph)

  def test_the_alerts_second_test_in_selfdrived(self):
    # selfdrived shows the alert only when the car also turns clearly less than the model asks: stock, by a fifth of what it
    # delivers, which at a high force limit lets half a m/s2 pass. On this car TURN_SHORT_LAT_ACCEL is enough too, both ways
    for side in (1., -1.):
      for asked, got, short in ((2.05, 1.75, True), (3.10, 2.60, True), (1.50, 1.26, False), (1.50, 1.24, True), (1.2, 1.3, False), (1.2, -0.2, True)):
        self.assertEqual(short, turn_falls_short(side * asked, side * got), (asked, got))
    with open(SELFDRIVED) as f:
      src = f.read()
    stock = "undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2\n"
    i = src.index(stock) + len(stock)
    lines = [line.strip().split("  #")[0] for line in src[i:].splitlines()[:6]]
    self.assertEqual(["if self.angle_steer:", "undershooting = undershooting or turn_falls_short(desired_lateral_accel, actual_lateral_accel)",
                      "turning = abs(desired_lateral_accel) > 1.0"], lines[:3])
    self.assertIn("if undershooting and turning and lac.saturated:", lines)
    self.assertIn("    self.angle_steer = angle_steer_by_switch(self.CP, self.CP_SP)", src)

  def test_every_other_angle_car_keeps_2_5_degrees_at_every_speed(self):
    for mph in (25, 69):
      self.assertFalse(any(self.flags({}, mph / 2.237, 2.45, platform="TOYOTA_RAV4_TSS2_2023")), mph)
      self.assertTrue(self.flags({}, mph / 2.237, 2.55, platform="TOYOTA_RAV4_TSS2_2023")[-1], mph)


class TestNotices(unittest.TestCase):
  """the steering torque limit's three notices, on an angle drive with this limit's numbers (its own tests' stand-ins)"""

  def start(self, state=None, limit=0, **stored):
    CP, CP_SP = car_params(**stored)
    sm = notices.FakeSM()
    if state is not None:
      sm.publish(state, limit)
    s = notices.Start(CP, CP_SP, sm=sm)
    s.params.get = lambda key, return_default=False: stored.get(key, 1500)
    # what __init__ reads, read again from these settings
    s.ces = notices.CarSpecificEventsSP(CP, CP_SP, params=s.params)
    s.ces.attach_selfdrived(NS(enabled=False, disengage_on_accelerator=False, events_prev=[], sm=sm))
    return s

  def test_armed_and_ended(self):
    s = self.start("raised", 1750, **{ANGLE: 1, KEY: 1750})
    self.assertEqual([("Steering limit 1750 armed (untested)", "")], s.texts(s.step(), True))
    seen = s.run(notices.START + 100, 1)
    self.assertEqual(notices.START - 1, len(seen[notices.ARMED]))
    s.sm.publish("endedFault", 1750)
    self.assertEqual([("Steering limit set back to 1500", "")], s.texts(s.step(), True))
    self.assertEqual(notices.END - 1, len(s.run(notices.END + 50)[notices.ENDED]))

  def test_held_by_the_torque_like_feel(self):
    s = self.start("inert", 1500, **{ANGLE: 1, FEEL: 1, KEY: 1750})
    self.assertEqual([("Angle limits held", "torque-like feel is on")], s.texts(s.step(), True))
    self.assertEqual([("Angle limits held: torque-like feel is on", "")], s.texts(s.step(), False))

  def test_each_mode_speaks_of_its_own_limit_only(self):
    # steered by angle: a stored torque limit says nothing. Steered by torque: a stored angle limit says nothing
    for stored in ({ANGLE: 1, TORQUE_MAX: 2100}, {KEY: 1750}, {ANGLE: 1}, {ANGLE: 1, FEEL: 1}):
      s = self.start("inert", 1500, **stored)
      self.assertEqual({n: [] for n in notices.NOTICES}, s.run(50), stored)
    # both raised: each drive its own
    s = self.start("raised", 1750, **{ANGLE: 1, KEY: 1750, TORQUE_MAX: 2100})
    self.assertEqual([("Steering limit 1750 armed (untested)", "")], s.texts(s.step(), True))
    s = self.start("raised", 2100, **{KEY: 1750, TORQUE_MAX: 2100})
    self.assertEqual([("Steering limit 2100 armed (untested)", "")], s.texts(s.step(), True))


if __name__ == "__main__":
  unittest.main()
