"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(wheel-limit): the wheel limit of Angle Steering (ToyotaAngleSteeringWheel) on openpilot's side:
- the setting: its declaration, the row on sunnylink's Vehicle page and the numbers in it, the old-panda guard;
- controlsd: what it publishes, and 95 stored when the car controller ended the raise;
- the notices at the start and at the end of a raise, alone and together with the force limit's.
The rules themselves are opendbc's (opendbc/car/toyota/tests/test_toyota_wheel_limit.py and its safety tests).
"""
import json
import os
import re
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.cereal import custom
from opendbc.sunnypilot.car.toyota import angle_steer, wheel_limit
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces
from openpilot.sunnypilot.selfdrive.car.tests import test_torque_cap_notices as notices
from openpilot.sunnypilot.selfdrive.controls.lib import angle_limit
from openpilot.sunnypilot.selfdrive.controls.lib.angle_limit import AngleLimit
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_angle_limit import ANGLE, COMMIT, FEEL, KEY as FORCE, THIS_PANDA, TORQUE_MAX, FakeParams, State, car_params

WHEEL = "ToyotaAngleSteeringWheel"
OP = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 5))


def read(*path):
  with open(os.path.join(OP, *path), encoding="utf-8") as f:
    return f.read()


def start(**stored):
  """what card hands to the start latch"""
  with patch.object(sp_interfaces, "cloudlog"):
    return {k: v for d in sp_interfaces.initialize_params(FakeParams(**stored)) for k, v in d.items()}


class TestSetting(unittest.TestCase):
  def setUp(self):
    items = json.loads(read("sunnypilot", "sunnylink", "settings_ui.json"))["vehicle_settings"]["toyota"]["items"]
    self.items = {item["key"]: item for item in items}
    self.keys = [item["key"] for item in items]

  def test_declared_at_95_and_never_in_a_backup(self):
    self.assertEqual(['{"ToyotaAngleSteeringWheel", {PERSISTENT, INT, "95"}},'],
                     re.findall(r'\{"ToyotaAngleSteeringWheel".*', read("common", "params_keys.h")))

  def test_the_row_offers_what_the_car_takes(self):
    row, force = self.items[WHEEL], self.items[FORCE]
    self.assertEqual(FORCE, self.keys[self.keys.index(WHEEL) - 1])
    self.assertEqual(("option", "Angle Wheel Limit", True, True),
                     (row["widget"], row["title"], row["needs_onroad_cycle"], row["requires_attestation"]))
    offered = range(row["min"], row["max"] + 1, row["step"])
    self.assertEqual((wheel_limit.WHEEL_LIMIT_BASE, wheel_limit.WHEEL_LIMIT_MAX), (offered[0], offered[-1]))
    self.assertEqual(list(range(wheel_limit.WHEEL_LIMIT_CODE_MAX + 1)), [wheel_limit.wheel_limit_code(v) for v in offered])
    # with the car off, Angle Steering on and Torque-Like Feel off: the force limit's own conditions
    self.assertEqual(force["enablement"], row["enablement"])
    self.assertIn(f"Values above {wheel_limit.WHEEL_LIMIT_VALIDATED} are untested", row["description"])

  def test_the_old_panda_guard(self):
    self.assertEqual(135, start(**{ANGLE: True, FEEL: False, WHEEL: 135}, **THIS_PANDA)[WHEEL])
    for version in ("DEV-deadbeef-DEBUG", "bootstub", "", None):
      self.assertEqual(95, start(**{ANGLE: True, WHEEL: 135, "PandaFwVersion": version, "GitCommit": COMMIT})[WHEEL], version)

  def test_the_latch_takes_it(self):
    self.assertEqual(135, wheel_limit.latched_wheel_limit(car_params(**{ANGLE: 1, WHEEL: 135})[1]))


class Drive:
  def __init__(self, wheel=135, force=1500, feel=0, fail=False):
    self.params = FakeParams(fail)
    self.cap = AngleLimit(car_params(**{ANGLE: 1, FEEL: feel, FORCE: force, WHEEL: wheel})[1], self.params)

  def run(self, n=1, fault=False, force_ended=0, wheel_ended=0):
    sm = {'carState': NS(steerFaultTemporary=fault, steerFaultPermanent=False),
          'carStateSP': NS(angleLimitEnded=force_ended, angleWheelEnded=wheel_ended)}
    with patch.object(angle_limit, "cloudlog") as log:
      for _ in range(n):
        self.cap.update(sm, not fault)
    return log

  def said(self):
    p = self.cap.published()
    msg = custom.CarControlSP.new_message()
    msg.torqueCap = p
    assert (msg.torqueCap.wheel, msg.torqueCap.wheelEnded) == (p['wheel'], p['wheelEnded'])
    return str(p['state']), p['limit'], p['wheel'], p['wheelEnded']


class TestControlsd(unittest.TestCase):
  def test_published(self):
    self.assertEqual(("inert", 1500, 95, False), Drive(95).said())
    self.assertEqual(("inert", 1500, 95, False), Drive(135, feel=1).said())
    self.assertEqual(("inert", 1500, 135, False), Drive(135).said())
    self.assertEqual(("raised", 2000, 165, False), Drive(165, 2000).said())

  def test_the_car_controller_ends_it_and_95_is_stored_once(self):
    for why in (angle_steer.RAISE_ENDED_FAULT, angle_steer.RAISE_ENDED_STANDBY, angle_steer.RAISE_ENDED_PCS):
      d = Drive(135)
      d.run(50)
      self.assertEqual([], d.params.writes)
      log = d.run(5, wheel_ended=why)
      log.event.assert_called_once_with("wheel_limit_ended", why=why, limit=135)
      d.run(50)
      self.assertEqual(("inert", 1500, 135, True), d.said())  # for the drive, whatever the car says later
      self.assertEqual([(WHEEL, 95)], d.params.writes)

  def test_the_two_raises_end_apart_and_together(self):
    d = Drive(135, 2000)
    d.run(50)
    d.run(3, wheel_ended=angle_steer.RAISE_ENDED_PCS)
    self.assertEqual(("raised", 2000, 135, True), d.said())
    self.assertEqual([(WHEEL, 95)], d.params.writes)
    d.run(3, fault=True)
    self.assertEqual(("endedFault", 2000, 135, True), d.said())
    self.assertEqual([(WHEEL, 95), (FORCE, 1500)], d.params.writes)
    d = Drive(135, 2000)
    d.run(3, force_ended=angle_steer.RAISE_ENDED_FAULT)
    self.assertEqual(("endedFault", 2000, 135, False), d.said())

  def test_a_steering_fault_alone_does_not_end_the_wheel_raise_here(self):
    # whether it came from beyond 95 deg is the car controller's to say
    d = Drive(135)
    d.run(50)
    d.run(5, fault=True)
    self.assertEqual(("inert", 1500, 135, False), d.said())
    self.assertEqual([], d.params.writes)

  def test_a_failed_write_does_not_stop_controlsd(self):
    d = Drive(135, fail=True)
    self.assertEqual(1, d.run(3, wheel_ended=1).exception.call_count)
    self.assertTrue(d.cap.published()['wheelEnded'])

  def test_reads_the_car_only_when_something_is_raised(self):
    self.assertEqual((False, True, True), (Drive(95).cap.active, Drive(135).cap.active, Drive(95, 2000).cap.active))
    d = Drive(95)
    d.cap.update({}, True)  # an empty sm: any read would raise


class TestNotices(unittest.TestCase):
  def start(self, published=None, **stored):
    CP, CP_SP = car_params(**stored)
    sm = notices.FakeSM()
    s = notices.Start(CP, CP_SP, sm=sm)
    s.params.get = lambda key, return_default=False: stored.get(key, 95 if key == WHEEL else 1500)
    s.ces = notices.CarSpecificEventsSP(CP, CP_SP, params=s.params)
    s.ces.attach_selfdrived(NS(enabled=False, disengage_on_accelerator=False, events_prev=[], sm=sm))
    if published is not None:
      self.publish(s, *published)
    return s

  def publish(self, s, state, limit, wheel, ended=False):
    msg = custom.CarControlSP.new_message()
    msg.torqueCap = {'state': state, 'limit': limit, 'wheel': wheel, 'wheelEnded': ended}
    s.sm['carControlSP'] = msg.as_reader()

  def test_armed(self):
    for stored, published, text in (
      ({WHEEL: 105}, (State.inert, 1500, 105), "Wheel limit 105° armed (untested)"),
      ({WHEEL: 105, FORCE: 2000}, (State.raised, 2000, 105), "Limits 2000, 105° armed (untested)"),
      ({FORCE: 2000}, (State.raised, 2000, 95), "Steering limit 2000 armed (untested)")):
      s = self.start(published, **{ANGLE: 1}, **stored)
      self.assertEqual([(text, "")], s.texts(s.step(), True))
      self.assertEqual(notices.START - 1, len(s.run(notices.START + 100, 1)[notices.ARMED]))

  def test_armed_only_when_controlsd_says_the_same(self):
    for published in (None, (State.inert, 1500, 95), (State.inert, 1500, 115), (State.raised, 1750, 105)):
      s = self.start(published, **{ANGLE: 1, WHEEL: 105})
      self.assertEqual({n: [] for n in notices.NOTICES}, s.run(50), published)

  def test_ended(self):
    s = self.start((State.raised, 2000, 105), **{ANGLE: 1, WHEEL: 105, FORCE: 2000})
    s.run(100)
    self.publish(s, State.raised, 2000, 105, True)
    self.assertEqual([("Wheel limit set back to 95°", "")], s.texts(s.step(), True))
    self.assertEqual(notices.END - 1, len(s.run(notices.END + 50)[notices.ENDED]))
    # the force raise ends later: said as well, for its own five seconds
    self.publish(s, State.endedFault, 2000, 105, True)
    self.assertEqual([("Limits set back to 1500, 95°", "")], s.texts(s.step(), True))
    self.assertEqual(notices.END - 1, len(s.run(notices.END + 50)[notices.ENDED]))
    s = self.start((State.endedFault, 2000, 95), **{ANGLE: 1, FORCE: 2000})
    self.assertEqual([("Steering limit set back to 1500", "")], s.texts(s.step(), True))

  def test_held_and_silent(self):
    s = self.start((State.inert, 1500, 95), **{ANGLE: 1, FEEL: 1, WHEEL: 105})
    self.assertEqual([("Angle limits held", "torque-like feel is on")], s.texts(s.step(), True))
    # steered by torque, or at 95: nothing about it
    for stored in ({WHEEL: 105}, {ANGLE: 1, WHEEL: 95}, {WHEEL: 105, TORQUE_MAX: 1500}):
      s = self.start((State.inert, 1500, 0), **stored)
      self.assertEqual({n: [] for n in notices.NOTICES}, s.run(50), stored)


if __name__ == "__main__":
  unittest.main()
