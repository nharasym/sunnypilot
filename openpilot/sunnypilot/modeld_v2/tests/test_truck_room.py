"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(truck-room): when there is a band and which one (truck_room.py), what Blendful does with it, a drive past a semi with the steering
# closed around both, and the wiring: the param, the sunnylink entry, the runner (read as text, never imported) and the log message.
# Synthetic frames only: no Params, no messaging sockets: runs under the on-device gate shim (unittest.TestCase).
import ast
import json
import os
import re
import unittest
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np

import openpilot.sunnypilot.modeld_v2.truck_room as truck_room_module
from openpilot.cereal import custom
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.long_vehicle import BUSY, LEFT, RIGHT, STEADY
from openpilot.sunnypilot.modeld_v2.truck_room import (AGAINST_FRAMES, FAR, HALF_WIDTH, MIN_GAP, MIN_ROOM, NEAR, NO_BAND, RADAR_MAX_AGE, SPEED_OFF, SPEED_ON, START, TRUCK_GONE,
                                                       START_CAMERA, STAY_CAMERA, Reason, TruckRoom, camera_trucks, radar_points,
                                                       REAR_HOLD, REAR_LIGHT, REAR_LIT_MAX, REAR_MAX_AGE, REAR_NEW, START_BEHIND, rear_trucks)

X = np.array(ModelConstants.X_IDXS)
T = np.array(ModelConstants.T_IDXS)
DT = 0.05
V = 31.0
LANE = 3.5
INCH = 0.0254
KEY = "TruckRoom"
ROOT = os.path.abspath(os.path.join(os.path.dirname(truck_room_module.__file__), *[".."] * 3))
RUNNER = os.path.join(ROOT, "openpilot", "sunnypilot", "modeld_v2", "modeld.py")
PARAMS_KEYS = os.path.join(ROOT, "openpilot", "common", "params_keys.h")
SETTINGS_JSON = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui.json")
STEERING_YAML = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui_src", "pages", "steering.yaml")


def _read(path):
  with open(path) as f:
    return f.read()


def frame(car=0.0, plan=0.0, width=LANE, k=0.0, heading=0.0, plan_xy=None):
  """The model's output on a road bending at k: the car `car` m right of the lane middle, the plan `plan` m right of the middle, both along
  the lane, or the plan as given."""
  bend = k * X ** 2 / 2 - heading * X
  lines = np.zeros((1, 4, 33, 2), dtype=np.float32)
  stds = np.ones((1, 4, 33, 2), dtype=np.float32) * 0.1
  for i, off in enumerate((-1.5, -0.5, 0.5, 1.5)):
    lines[0, i, :, 0] = off * width - car + bend
  probs = np.zeros((1, 8), dtype=np.float32)
  probs[0, 3] = probs[0, 5] = 0.95
  path = np.zeros((1, 33, 15), dtype=np.float32)
  path[0, :, 0], path[0, :, 1] = (X, plan - car + bend) if plan_xy is None else plan_xy
  return {'lane_lines': lines, 'lane_lines_stds': stds, 'lane_lines_prob': probs, 'plan': path}


def semi(side, tail, closing, car=0.0):
  parts = ((0.0, 0.0), (4.0, -0.9), (11.0, -0.9), (16.0, -0.9), (19.0, -0.9))
  points = [(tail + a, -(side * (LANE + s) - car), closing) for a, s in parts if 8.0 < tail + a < 60.0]
  return np.array(points, dtype=np.float64).reshape(-1, 3)


class Pass:
  """One TruckRoom and a semi: every input an attribute a test changes between steps."""

  def __init__(self, side=RIGHT, tail=40.0, closing=-3.5):
    self.room, self.side, self.tail, self.closing = TruckRoom(), side, tail, closing
    self.room.enabled = True
    self.t, self.v, self.lat, self.lane_change, self.both_lines, self.curvature = 100.0, V, True, False, True, 0.0
    self.lights, self.radar, self.extra, self.out, self.car = {LEFT: False, RIGHT: False}, True, [], frame(), 0.0
    self.camera = False  # HL-FEAT(truck-cam): the camera program knows it

  def step(self, seconds=DT):
    for _ in range(max(1, round(seconds / DT))):
      self.t += DT
      self.tail += self.closing * DT
      points = np.vstack([semi(self.side, self.tail, self.closing, self.car), np.array(self.extra, dtype=np.float64).reshape(-1, 3)]) if self.radar else None
      says = None if not self.camera else ((self.side, self.tail, self.v + self.closing, True),) if self.tail > 8.0 else ()
      band = self.room.update(self.t, points, self.v, self.lat, self.lane_change, self.lights, self.out, self.both_lines, self.curvature, says)
    return band

  def beside(self):
    while self.tail > 5.0:
      self.step()
    assert self.room.reason == Reason.active and self.room.share == 1.0, (self.room.reason, self.room.share)
    return self


class TestTheCamera(unittest.TestCase):  # HL-FEAT(truck-cam)
  def test_the_move_starts_sooner_and_is_done_before_the_truck(self):
    for side in (LEFT, RIGHT):
      starts, done = {}, {}
      for camera in (False, True):
        p = Pass(side, tail=45.0)
        p.camera = camera
        while p.room.share < 1.0:
          p.step()
          starts.setdefault(camera, p.tail if p.room.share > 0.0 else None) if p.room.share > 0.0 else None
        done[camera] = p.tail
      self.assertAlmostEqual(starts[False], START, delta=0.5)
      self.assertAlmostEqual(starts[True], START_CAMERA, delta=0.5)
      self.assertGreater(done[True], 15.0)         # m still to go to its tail

  def test_switched_off_beside_a_van_the_car_goes_back(self):
    p = Pass(tail=22.0, closing=0.0)
    p.out, p.camera = frame(), True
    with mock.patch.object(truck_room_module, "START", 0.0):        # no semi by radar in this test: the camera's word alone
      p.step(3.0)
      self.assertEqual(p.room.share, 1.0)
      p.camera = False
      p.step(3.5)
      self.assertEqual(p.room.share, 0.0)

  def test_following_a_truck_at_the_line_does_not_go_to_and_fro(self):
    p, rng, starts, last = Pass(tail=START_CAMERA + 0.3, closing=0.0), np.random.default_rng(4), 0, 0.0
    p.camera = True
    place = p.tail
    for _ in range(round(60 / DT)):
      p.tail = place - 0.3 + rng.normal(0.0, 0.15)
      p.step()
      starts, last = starts + (last == 0.0 < p.room.share), p.room.share
    self.assertLessEqual(starts, 1)
    self.assertEqual(p.room.share, 1.0)
    p.tail, p.closing = place, 1.0
    while p.tail < STAY_CAMERA - 0.5:
      p.step()
    self.assertEqual(p.room.share, 1.0)
    p.step(4.5)                                      # past the farther line: back in 3 s
    self.assertEqual(p.room.share, 0.0)

  def test_the_other_side_is_the_mirror_image(self):
    a, b = Pass(LEFT, tail=45.0), Pass(RIGHT, tail=45.0)
    a.camera = b.camera = True
    while a.tail > -45.0:
      left, right = a.step(), b.step()
      self.assertAlmostEqual(left[0], -right[1], places=9)
      self.assertAlmostEqual(left[1], -right[0], places=9)
      self.assertEqual(a.room.reason, b.room.reason)
    self.assertEqual(a.room.share, 0.0)

  def test_the_limits_are_the_same(self):
    for change in ({"lane_change": True}, {"v": SPEED_OFF - 1.0}, {"lights": {LEFT: True, RIGHT: False}}, {"both_lines": False}, {"radar": False}, {"lat": False}):
      p = Pass(tail=20.0, closing=0.0)
      p.camera = True
      for k, v in change.items():
        setattr(p, k, v)
      p.step(4.0)
      self.assertEqual(p.room.share, 0.0, change)
    p = Pass(tail=20.0)
    p.camera = True
    self.assertGreaterEqual(p.step(2.5)[0], -FAR)

  def test_a_plan_toward_the_truck_far_from_it_is_a_pause_and_near_it_the_end(self):
    for tail, again in ((START_CAMERA - 2.0, True), (START - 3.0, False)):
      p = Pass(tail=tail, closing=0.0)
      p.camera = True
      p.step(3.0)
      self.assertEqual(p.room.share, 1.0)
      p.out = frame(plan=0.4)                      # past something on our other side, or the end of a lane change
      p.step(1.5)
      self.assertEqual((p.room.reason, p.room.share), (Reason.modelAgainst, 0.0))
      p.out = frame()
      p.step(0.5)
      self.assertEqual(p.room.share, 0.0)          # not at the first calm frame
      p.step(3.0)
      self.assertEqual(p.room.share, 1.0 if again else 0.0, tail)

  def test_a_pause_begun_just_short_of_the_line_ends_all_the_same(self):
    p = Pass(tail=START + 4.0)
    p.camera = True
    p.out = frame(plan=0.4)
    p.step(0.2)
    self.assertEqual(p.room.reason, Reason.modelAgainst)
    p.out = frame()
    while p.tail > 5.0:
      p.step()
    self.assertEqual((p.room.reason, p.room.share), (Reason.active, 1.0))

  def test_still_against_it_when_we_get_near_is_the_end_too(self):
    p = Pass(tail=START + 2.0, closing=-2.0)
    p.camera = True
    p.out = frame(plan=0.4)
    while p.tail > START - 1.0:
      p.step()
    p.out = frame()
    p.step(3.0)
    self.assertEqual((p.room.reason, p.room.share), (Reason.modelAgainst, 0.0))

  def test_no_answer_when_in_doubt(self):
    def ask(age=0.1, seen=True, valid=True, **vehicle):
      v = NS(**{"right": True, "ahead": 30.0, "speed": 28.0, "looks": 6, "truck": True, **vehicle})
      sm = type("SM", (), {"__getitem__": lambda s, k: NS(vehicles=[v])})()
      sm.seen, sm.valid, sm.logMonoTime = {"truckCamSP": seen}, {"truckCamSP": valid}, {"truckCamSP": (100.0 - age) * 1e9}
      return camera_trucks(sm, 100.0)
    self.assertEqual(ask(), ((RIGHT, 30.0, 28.0, True),))
    self.assertEqual(ask(right=False, truck=False), ((LEFT, 30.0, 28.0, False),))
    for bad in ({"age": 0.6}, {"seen": False}, {"valid": False}, {"looks": 3}, {"ahead": float("nan")}, {"speed": None}):
      self.assertEqual(ask(**bad), (), bad)
    self.assertEqual(camera_trucks(None, 0.0), ())


class FromBehind:  # HL-FEAT(rear-truck)
  """a truck coming up from behind that the radar does not see: behind = what the rear camera program says, None = nothing"""

  def __init__(self, side=LEFT, behind=40.0):
    self.p, self.side, self.behind, self.on = Pass(), side, behind, True

  def step(self, seconds=DT):
    p = self.p
    for _ in range(max(1, round(seconds / DT))):
      p.t += DT
      says = None if not self.on else {} if self.behind is None else {self.side: self.behind}
      band = p.room.update(p.t, np.array(p.extra, dtype=np.float64).reshape(-1, 3) if p.radar else None, p.v, p.lat, p.lane_change, p.lights, p.out, p.both_lines,
                           p.curvature, None, says)
    return band


class TestFromBehind(unittest.TestCase):  # HL-FEAT(rear-truck)
  def over(self, side=LEFT):
    f = FromBehind(side, START_BEHIND - 5.0)
    f.step(3.0)
    self.assertEqual((f.p.room.share, f.p.room.reason, f.p.room.side), (1.0, Reason.active, side))
    return f

  def test_away_from_it_once_it_is_near_enough(self):
    for side in (LEFT, RIGHT):
      f = FromBehind(side, START_BEHIND + 1.0)
      self.assertEqual(f.step(3.0), NO_BAND)
      f.behind = START_BEHIND - 1.0
      band = f.step(3.0)
      self.assertTrue(all(b * side < 0.0 for b in band))
      self.assertAlmostEqual(max(abs(b) for b in band), FAR, places=5)

  def test_stays_over_while_nothing_sees_it_and_goes_back_after(self):
    f = self.over()
    f.behind = None
    f.step(REAR_HOLD - 0.5)
    self.assertEqual(f.p.room.share, 1.0)
    f.step(4.5)
    self.assertEqual(f.p.room.share, 0.0)

  def test_the_light_keeps_it_but_not_for_ever(self):
    f = self.over()
    f.behind, f.p.lights = None, {LEFT: True, RIGHT: False}
    f.step(30.0)
    self.assertEqual(f.p.room.share, 1.0)
    f.p.lights = {LEFT: False, RIGHT: False}
    f.step(REAR_LIGHT - 0.5)
    self.assertEqual(f.p.room.share, 1.0)
    f.step(4.0)
    self.assertEqual(f.p.room.share, 0.0)
    f = self.over()
    f.behind, f.p.lights = None, {LEFT: True, RIGHT: False}
    f.step(REAR_LIT_MAX + 8.0)
    self.assertEqual(f.p.room.share, 0.0)

  def test_the_light_alone_starts_nothing(self):
    f = FromBehind(behind=None)
    f.p.lights = {LEFT: True, RIGHT: False}
    self.assertEqual(f.step(10.0), NO_BAND)

  def test_switched_off_it_is_not_listened_to_and_lets_go(self):
    f = FromBehind(behind=10.0)
    f.on = False
    self.assertEqual(f.step(5.0), NO_BAND)
    f = self.over()
    f.on = False
    f.step(3.5)
    self.assertEqual(f.p.room.share, 0.0)

  def test_every_other_limit_holds(self):
    for name, value, reason in (("lat", False, Reason.notSteering), ("lane_change", True, Reason.laneChange), ("v", SPEED_OFF - 1.0, Reason.tooSlow),
                                ("both_lines", False, Reason.laneLines), ("curvature", 0.01, Reason.curve), ("radar", False, Reason.noRadar),
                                ("lights", {LEFT: False, RIGHT: True}, Reason.otherSide)):
      f = self.over()
      setattr(f.p, name, value)
      f.step(0.1)
      self.assertEqual(f.p.room.reason, reason, name)
      f.step(3.5)
      self.assertEqual(f.p.room.share, 0.0, name)

  def test_never_toward_one_coming_up_on_the_other_side(self):
    p = Pass(RIGHT).beside()
    p.closing = 0.0
    p.room.coming[LEFT].update(0.0, True, False)
    p.step()                                                        # (Pass itself says "switched off": it lets go of it)
    self.assertFalse(p.room.coming[LEFT].here)
    points = semi(RIGHT, p.tail, 0.0)
    for _ in range(40):
      p.t += DT
      p.room.update(p.t, points, V, True, False, p.lights, p.out, True, 0.0, None, {LEFT: 15.0})
    self.assertEqual((p.room.reason, p.room.share), (Reason.otherSide, 0.0))

  def test_our_lane_change_forgets_it(self):
    f = self.over()
    f.behind, f.p.out = None, frame(car=2.0)
    f.step()
    self.assertFalse(f.p.room.coming[LEFT].here)

  def test_the_last_word_from_before_our_lane_change_moves_nothing(self):
    """it is repeated until the rear camera program has noticed too"""
    f = self.over()
    f.p.out = frame(car=2.0)
    f.step()
    f.p.out = frame()
    f.step()                                                        # the lines are the new lane's
    f.step(REAR_MAX_AGE - 0.2)
    self.assertFalse(f.p.room.coming[LEFT].here)
    f.behind = None
    f.step(3.0)
    self.assertEqual((f.p.room.share, f.p.room.reason), (0.0, Reason.noTruck))
    f.behind = 20.0                                                 # and one in the new lane counts again
    f.step(3.0)
    self.assertEqual(f.p.room.share, 1.0)

  def test_no_move_begins_on_an_old_word(self):
    f = FromBehind(behind=20.0)
    f.p.both_lines, f.p.lights = False, {LEFT: True, RIGHT: False}
    f.step(2.0)
    f.behind = None
    f.step(REAR_NEW + 1.0)
    f.p.both_lines = True
    self.assertEqual(f.step(5.0), NO_BAND)

  def test_a_plan_toward_it_is_a_pause(self):
    f = self.over()
    f.p.out = frame(plan=-0.5)
    f.step(0.3)
    self.assertEqual(f.p.room.reason, Reason.modelAgainst)
    f.p.out = frame()
    f.step(1.5)
    self.assertEqual(f.p.room.reason, Reason.active)

  def test_no_word_when_in_doubt(self):
    def ask(age=0.5, seen=True, valid=True, **side):
      say = NS(**{"truck": True, "coming": True, "behind": 20.0, **side})
      none = NS(truck=False, coming=False, behind=0.0)
      sm = mock.MagicMock()
      sm.seen, sm.valid, sm.logMonoTime = {"rearTruckSP": seen}, {"rearTruckSP": valid}, {"rearTruckSP": int((10.0 - age) * 1e9)}
      sm.__getitem__.side_effect = {"rearTruckSP": NS(left=say, right=none)}.__getitem__
      return rear_trucks(sm, 10.0)
    self.assertEqual(ask(), {LEFT: 20.0})
    for doubt in ({"age": REAR_MAX_AGE + 0.1}, {"seen": False}, {"valid": False}, {"truck": False}, {"coming": False}, {"behind": float("nan")}, {"behind": None}):
      self.assertEqual(ask(**doubt), {}, doubt)

  def test_the_log_says_so(self):
    msg = custom.ModelDataV2SP.new_message()
    self.over().p.room.fill(msg.truckRoomLog)
    self.assertTrue(msg.truckRoomLog.left.behind and not msg.truckRoomLog.right.behind)


class TestBand(unittest.TestCase):
  def test_away_from_the_truck_on_either_side(self):
    left, right = Pass(RIGHT).beside().step()
    self.assertAlmostEqual(left, -FAR)
    self.assertAlmostEqual(right, -NEAR)
    left, right = Pass(LEFT).beside().step()
    self.assertAlmostEqual(left, NEAR)
    self.assertAlmostEqual(right, FAR)

  def test_eases_in_and_out(self):
    p, shares = Pass(), []
    while p.tail > -30.0:
      p.step()
      shares.append(p.room.share)
      if p.room.share > 0.0:
        self.assertLess(p.tail, START + 1.0)
    d = np.diff(shares) / DT
    self.assertLessEqual(d.max(), 0.5 + 1e-6)
    self.assertGreaterEqual(d.min(), -1 / 3 - 1e-6)
    self.assertEqual(max(shares), 1.0)
    self.assertEqual(p.step(4.0), NO_BAND)
    self.assertEqual(p.room.reason, Reason.noTruck)

  def test_nothing_without_a_truck(self):
    p = Pass()
    p.radar = True
    p.tail = 1e6
    for _ in range(100):
      self.assertEqual(p.step(), NO_BAND)

  def test_the_body_keeps_its_gap_to_the_far_line(self):
    for width in np.arange(2.6, 4.2, 0.05):
      p = Pass()
      p.out = frame(width=width)
      worst = 0.0
      while p.tail > -10.0:
        worst = max(worst, max(abs(x) for x in p.step()))
      room = width / 2 - HALF_WIDTH - MIN_GAP
      self.assertLessEqual(worst, max(0.0, min(FAR, room)) + 1e-6, width)
      if room < MIN_ROOM - 1e-3:
        self.assertEqual(worst, 0.0)
        self.assertEqual(p.room.reason, Reason.narrowLane)

  def test_never_both_ways_at_once_and_never_wider_than_far(self):
    rng = np.random.default_rng(3)
    for _ in range(60):
      p = Pass(int(rng.choice((LEFT, RIGHT))), closing=float(rng.uniform(-8, -1)))
      for _ in range(300):
        p.lane_change, p.lat, p.both_lines, p.radar = rng.random() < .05, rng.random() > .05, rng.random() > .05, rng.random() > .05
        p.lights = {LEFT: rng.random() < .05, RIGHT: rng.random() < .05}
        p.v, p.curvature = float(rng.uniform(17, 36)), float(rng.normal(0, 8e-4))
        left, right = p.step()
        self.assertLessEqual(left, right)
        self.assertLessEqual(max(abs(left), abs(right)), FAR + 1e-9)
        self.assertGreaterEqual(left * right, 0.0)
        self.assertTrue(left == right == 0.0 or np.sign(left + right) == -p.room.side)
      self.assertFalse(p.room.fault)


class TestReasons(unittest.TestCase):
  def lets_go(self, p, reason, seconds):
    p.step()
    self.assertEqual(p.room.reason, reason)
    self.assertLess(p.room.share, 1.0)
    p.step(seconds)
    self.assertEqual(p.room.band, NO_BAND)

  def test_each_one(self):
    slow, soon = 3.2, 1.1
    for name, value, reason, seconds in (("lat", False, Reason.notSteering, slow), ("lane_change", True, Reason.laneChange, soon),
                                         ("both_lines", False, Reason.laneLines, slow), ("curvature", 2.0 / V ** 2, Reason.curve, slow),
                                         ("radar", False, Reason.noRadar, slow), ("lights", {LEFT: True, RIGHT: False}, Reason.otherSide, soon),
                                         ("extra", [(15.0, LANE, 0.0)], Reason.otherSide, soon)):
      with self.subTest(name):
        p = Pass(closing=-1.0, tail=25.0)
        while p.tail > 8.5:
          p.step()
        self.assertEqual(p.room.share, 1.0)
        setattr(p, name, value)
        if name == "extra":
          p.step((STEADY - 1) * DT)
          self.assertEqual(p.room.reason, Reason.active)
        self.lets_go(p, reason, seconds)

  def test_the_blind_spot_light_on_the_truck_side_is_the_truck(self):
    p = Pass().beside()
    p.lights = {LEFT: False, RIGHT: True}
    p.step()
    self.assertEqual(p.room.reason, Reason.active)

  def test_too_slow_has_two_speeds(self):
    p = Pass()
    p.v = (SPEED_ON + SPEED_OFF) / 2
    while p.tail > 5.0:
      self.assertEqual(p.step(), NO_BAND)
    self.assertEqual(p.room.reason, Reason.tooSlow)
    p = Pass().beside()
    p.v = (SPEED_ON + SPEED_OFF) / 2
    p.step()
    self.assertEqual(p.room.reason, Reason.active)
    p.v = SPEED_OFF - 0.1
    p.step()
    self.assertEqual(p.room.reason, Reason.tooSlow)

  def test_a_truck_on_both_sides(self):
    p = Pass(closing=-1.0, tail=25.0)
    while p.tail > 5.0:
      p.extra = [tuple(row) for row in semi(LEFT, p.tail, p.closing)]
      self.assertEqual(p.step(), NO_BAND)
    self.assertEqual(p.room.reason, Reason.otherSide)

  def test_the_model_goes_toward_the_truck(self):
    p = Pass(closing=-1.0, tail=25.0)
    while p.tail > 10.0:
      p.step()
    p.out = frame(car=-0.2, plan=0.4)  # around something on our left
    for _ in range(AGAINST_FRAMES - 1):
      p.step()
      self.assertEqual(p.room.reason, Reason.active)
    self.lets_go(p, Reason.modelAgainst, 1.1)
    p.out = frame()
    p.step(1.0)
    self.assertEqual(p.room.band, NO_BAND)  # for the rest of this truck
    p.tail = 1e6
    p.room.finder.reset()
    p.step(TRUCK_GONE - 0.2)
    self.assertTrue(p.room.given_up[RIGHT])  # losing it for a moment does not make it another truck
    p.step(0.4)
    self.assertFalse(p.room.given_up[RIGHT])

  def test_toward_the_truck_over_the_lane_or_from_where_we_are(self):
    for car, plan in ((0.0, 0.25), (-0.45, -0.05)):
      p = Pass(closing=-1.0, tail=25.0)
      while p.tail > 10.0:
        p.step()
      p.out = frame(car=car, plan=plan)
      p.step(AGAINST_FRAMES * DT)
      self.assertEqual(p.room.reason, Reason.modelAgainst, (car, plan))

  def test_the_drivers_own_steering_is_not_the_models(self):
    p = Pass(closing=-1.0, tail=25.0)
    p.lat, p.out = False, frame(car=-0.45, plan=0.3)
    while p.tail > 10.0:
      p.step()
    p.lat, p.out = True, frame()
    p.step()
    self.assertEqual(p.room.reason, Reason.active)

  def test_our_own_lane_change_starts_over(self):
    p = Pass(closing=-1.0, tail=25.0)
    p.car, p.out = -1.6, frame(car=-1.6)
    while p.tail > 10.0:
      p.step()
    self.assertTrue(p.room.finder.sides[RIGHT].found)
    p.tail, p.out = 1e6, frame(car=LANE - 1.6)
    p.step()
    self.assertFalse(p.room.finder.sides[RIGHT].found)

  def test_the_next_truck_on_the_other_side_waits_for_the_middle(self):
    p = Pass().beside()
    sides = {s: NS(found=s == LEFT, rear=0.0, length=18.0, speed=V, camera=False) for s in (LEFT, RIGHT)}
    p.room.finder = NS(sides=sides, occupied={LEFT: True, RIGHT: False}, update=lambda *a: None, reset=lambda: None)
    before, seen, middle = p.room.share, False, False
    for _ in range(round(6.0 / DT)):
      left, right = p.step()
      if left < 0.0:  # still over for the first one
        self.assertLess(p.room.share, before)
        self.assertEqual(p.room.side, RIGHT)
      middle = middle or p.room.share < 0.05
      self.assertTrue(middle or right <= 0.0)
      seen = seen or right > 0.0
      before = p.room.share
    self.assertTrue(seen)
    self.assertEqual((p.room.side, p.room.share), (LEFT, 1.0))

  def test_the_model_going_home_or_further_away_is_not_that(self):
    for plan in (-0.6, -0.2, 0.0, 0.1):
      p = Pass(closing=-1.0, tail=25.0)
      p.out = frame(car=-0.2, plan=plan)
      while p.tail > 6.0:
        p.step()
      self.assertEqual(p.room.reason, Reason.active, plan)


class TestSwitch(unittest.TestCase):
  def test_off_does_nothing_at_all(self):
    p = Pass()
    p.room.enabled = False
    p.room.finder.update = mock.Mock(side_effect=AssertionError("the finder ran"))
    p.step()
    p.room.finder.update = mock.Mock(side_effect=AssertionError("the finder ran"))
    while p.tail > 0.0:
      self.assertEqual(p.step(), NO_BAND)
    self.assertEqual(p.room.reason, Reason.switchedOff)
    self.assertFalse(p.room.fault)

  def test_flipped_off_beside_a_truck_eases_out(self):
    p = Pass().beside()
    p.room.enabled = False
    p.step()
    self.assertEqual(p.room.reason, Reason.switchedOff)
    self.assertGreater(p.room.share, 0.9)
    p.step(3.2)
    self.assertEqual(p.room.band, NO_BAND)

  def test_on_from_the_start(self):
    self.assertFalse(TruckRoom().enabled)


class TestFaults(unittest.TestCase):
  def test_any_error_ends_it_until_the_next_start(self):
    p = Pass().beside()
    with mock.patch.object(p.room.finder, "update", side_effect=ValueError("x")), mock.patch.object(truck_room_module.cloudlog, "exception") as log:
      self.assertEqual(p.step(), NO_BAND)
      self.assertEqual(log.call_count, 1)
    self.assertEqual(p.step(1.0), NO_BAND)
    self.assertEqual((p.room.fault, p.room.reason, p.room.share), (True, Reason.fault, 0.0))

  def test_a_gap_in_the_pictures_starts_over(self):
    p = Pass().beside()
    p.t += 2.0
    self.assertEqual(p.step(), NO_BAND)
    self.assertFalse(p.room.fault)

  def test_not_a_number(self):
    p = Pass().beside()
    p.out = frame()
    p.out['lane_lines'][:] = np.nan
    band = p.step()
    self.assertTrue(np.isfinite(band).all())


class TestRadarPoints(unittest.TestCase):
  def sm(self, points=((20.0, -3.5, -2.0),), seen=True, valid=True, at=10.0, **errors):
    names = ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")
    msg = NS(points=[NS(dRel=a, yRel=b, vRel=c) for a, b, c in points], errors=NS(**{n: errors.get(n, False) for n in names}))
    sm = mock.MagicMock()
    sm.seen, sm.valid, sm.logMonoTime = {'radarTracks': seen}, {'radarTracks': valid}, {'radarTracks': int(at * 1e9)}
    sm.__getitem__.side_effect = lambda k: msg
    return sm

  def test_fresh(self):
    # sent right after carState by the same loop: a little ahead of it
    for at in (10.001, 10.0, 10.0 - RADAR_MAX_AGE + 0.01):
      np.testing.assert_array_equal(radar_points(self.sm(at=at), 10.0), [[20.0, -3.5, -2.0]])
    self.assertEqual(radar_points(self.sm(points=()), 10.0).shape, (0, 3))

  def test_not_usable(self):
    for kw in (dict(seen=False), dict(valid=False), dict(at=10.0 - RADAR_MAX_AGE - 0.01), dict(at=10.0 + RADAR_MAX_AGE + 0.01), dict(canError=True), dict(radarFault=True),
               dict(wrongConfig=True), dict(radarUnavailableTemporary=True)):
      self.assertIsNone(radar_points(self.sm(**kw), 10.0), kw)

  def test_drops_broken_points(self):
    self.assertEqual(len(radar_points(self.sm(points=((float('nan'), 0.0, 0.0), (20.0, 1.0, 0.0))), 10.0)), 1)


class TestBlendful(unittest.TestCase):
  """What Blendful does with a band. Steady frames; v^2 times its curvature is m/s^2, + = right."""

  def push(self, car=0.0, plan=0.0, band=NO_BAND, seconds=6.0, b=None):
    b = b or Blendful()
    b.band = band
    for _ in range(round(seconds / DT)):
      b.update(frame(car=car, plan=plan), V, True, 0.0)
    return b.curvature * V ** 2, b

  def test_the_centre_without_a_band(self):
    self.assertEqual(Blendful.band, NO_BAND)
    self.assertLess(self.push(car=0.2, plan=0.2)[0], -0.01)

  def test_pushes_out_to_the_band_leaves_it_alone_and_eases_back(self):
    band = (-0.25, -0.18)
    self.assertLess(self.push(0.0, 0.0, band)[0], -0.02)
    self.assertAlmostEqual(self.push(-0.21, -0.21, band)[0], 0.0, delta=1e-4)
    self.assertGreater(self.push(-0.40, -0.40, band)[0], 0.01)
    self.assertGreater(self.push(0.0, 0.0, (0.18, 0.25))[0], 0.02)

  def test_the_spot_beside_a_truck_is_not_learned(self):
    b = Blendful()
    self.push(0.02, 0.02, b=b, seconds=30.0)
    usual = b.usual_offset.x
    self.push(-0.2, -0.2, (-0.25, -0.18), b=b, seconds=30.0)
    self.assertEqual(b.usual_offset.x, usual)

  def test_a_first_frame_beside_a_truck_takes_the_middle_as_usual(self):
    _, b = self.push(-0.2, -0.2, (-0.25, -0.18), seconds=1.0)
    self.assertEqual((b.usual_offset.x, b.usual_offset.initialized), (0.0, True))

  def test_still_lets_go_when_the_model_goes_around(self):
    b = Blendful()
    self.push(b=b)
    push, _ = self.push(-0.2, -1.0, (-0.25, -0.18), b=b, seconds=3.0)
    self.assertTrue(b.going_around)
    self.assertLess(b.trust, 0.05)
    self.assertLess(abs(push), 0.01)

  def test_a_reset_keeps_the_runners_band(self):
    b = Blendful()
    b.band = (-0.25, -0.18)
    b.__init__()
    self.assertEqual(b.band, (-0.25, -0.18))


class TestDrive(unittest.TestCase):
  """Past a semi with the steering closed around the shipped code. The stand-in model steers back to its own spot as hard as the real one
  did on the logged highway drives (3.15e-4 1/m per metre at 31 m/s); 0.3 s of steering delay."""

  def drive(self, want, on=True, side=RIGHT, v=V, closing=-3.5, seconds=30.0, start=60.0, passer=None):
    # passer: a car on our other side comes past at this speed. The blind spot light sees its tail from 16 to 3 m behind our bumper, the
    # radar from 10 m ahead of it (as logged)
    car = -22.0
    b, room = Blendful(), TruckRoom()
    room.enabled = on
    y = h = act = 0.0
    delay, tail, out = [0.0] * 6, start, []
    for i in range(round((6.0 + seconds) / DT)):
      tail += closing * DT if i * DT > 6.0 else 0.0
      spot = -side * want if -20.0 < tail < 15.0 else 0.0
      yy, hh, ys = y, h, []
      for _ in range(101):  # the model's plan: its own steering, 10 s ahead
        ys.append(yy)
        hh -= (3.15e-4 * (yy - spot) + 1.6e-2 * hh) * v * 0.1
        yy += hh * v * 0.1
      at = np.arange(101) * 0.1
      mo = frame(car=y, heading=h, plan_xy=(T * v, np.interp(T, at, np.array(ys) - y - h * at * v)))
      model = -3.15e-4 * (y - spot) - 1.6e-2 * h
      points = semi(side, tail, closing, car=y)
      lights = {LEFT: False, RIGHT: False}
      if passer is not None:
        car += passer * DT if tail < 2.0 else 0.0
        lights[-side] = -16.0 < car < -2.6
        if 10.0 < car < 60.0:
          points = np.vstack([points, (car, side * LANE + y, passer)])
      b.band = room.update(i * DT, points, v, True, False, lights, mo, b.l_prob * b.r_prob > 0.5, b.model_curvature)
      delay.append(model + b.update(mo, v, True, model))
      act += (delay.pop(0) - act) * DT / (DT + 0.1)
      h += act * v * DT
      y += h * v * DT
      out.append((tail, -side * y / INCH, room.share, h * v / INCH, car))
    return np.array(out)

  def test_floats_between_6_and_10_inches(self):
    seen = []
    for want in (0.0, 0.1, 0.15, 0.2, 0.26, 0.4):
      d = self.drive(want)
      beside = d[(d[:, 2] == 1.0) & (d[:, 0] < -1.0)]
      self.assertGreater(len(beside), 60)
      seen.append(beside[len(beside) // 2:, 1].mean())
      self.assertGreaterEqual(beside[:, 1].min(), 5.5, want)
      self.assertLessEqual(d[:, 1].max(), 11.0, want)
      self.assertLess(np.abs(d[:, 3]).max(), 5.0)  # in/s sideways
      self.assertLess(abs(d[-1, 1]), 1.0)  # back in the middle
    self.assertGreater(seen[-1] - seen[0], 2.0)  # the model picks the spot
    self.assertTrue(np.all(np.diff(seen) > -0.3), seen)

  def test_the_same_on_the_left(self):
    np.testing.assert_allclose(self.drive(0.1)[:, 1], self.drive(0.1, side=LEFT)[:, 1], atol=0.2)

  def test_switched_off_stays_near_the_middle(self):
    self.assertLess(self.drive(0.1, on=False)[:, 1].max(), 3.0)

  def test_not_toward_a_car_passing_on_the_other_side(self):
    for passer in (1.0, 2.0, 3.4):
      d = self.drive(0.1, closing=-0.6, seconds=85.0, start=25.0, passer=passer)
      alongside = d[(d[:, 4] > -5.0) & (d[:, 4] < 5.0)]
      self.assertGreater(len(alongside), 50)
      self.assertLess(alongside[:, 1].max(), 2.5, passer)
      self.assertGreater(d[(d[:, 0] < 10.0) & (d[:, 4] < -17.0)][:, 1].max(), 5.0)  # it was over for the truck before that
    self.assertGreater(BUSY, 8.0)

  def test_no_weaving_in_the_band(self):
    d = self.drive(0.21, closing=-1.0, seconds=75.0)
    beside = d[(d[:, 2] == 1.0) & (d[:, 0] < 0.0) & (d[:, 0] > -15.0)][100:, 1]
    self.assertGreater(len(beside), 150)
    self.assertLess(np.ptp(beside), 1.5)


class TestWiring(unittest.TestCase):
  def test_runner(self):
    src = _read(RUNNER)
    tree = ast.parse(src)
    blocks = [n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == "sm.frame % 60 == 0"]
    self.assertEqual(len(blocks), 1)
    body = [ast.unparse(s) for s in blocks[0].body]
    line = "truck_room.enabled = blendful_enabled and params.get_bool('TruckRoom')"
    self.assertGreater(body.index(line), body.index("blendful_enabled = params.get_bool('Blendful')"))
    self.assertEqual(src.count("TruckRoom()"), 2)          # HL-FEAT(rear-truck): the second one is for the log (rear_truck/tests/test_rear_wiring.py)
    self.assertEqual(src.count("blendful.band = truck_room.update("), 1)
    self.assertLess(src.index("blendful.band = truck_room.update("), src.index("partial(blendful.update"))
    self.assertEqual(src.count("truck_room.fill(mdv2sp_send.modelDataV2SP.truckRoom)"), 1)
    self.assertRegex(src, r'SubMaster\(\[[^\]]*"radarTracks",\s*"truckCamSP", "rearTruckSP"\]\)')
    # HL-FEAT(truck-cam): its own switch, nothing without Truck Room, and never waited for
    camera = "truck_room_camera = truck_room.enabled and params.get_bool('TruckRoomCamera')"
    self.assertGreater(body.index(camera), body.index(line))
    self.assertEqual(src.count("camera_trucks(sm, cs_t) if truck_room_camera else None"), 1)
    self.assertEqual(src.count("truckCamSP"), 1)

  def test_param_declared_once_default_off(self):
    keys = _read(PARAMS_KEYS)
    self.assertEqual(len(re.findall(rf'\{{"{KEY}",', keys)), 1)
    self.assertRegex(keys, rf'\{{"{KEY}", \{{PERSISTENT \| BACKUP, BOOL, "0"\}}\}}')

  def test_sunnylink_entry(self):
    panels = json.loads(_read(SETTINGS_JSON))["panels"]
    holders = [(p, s, i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == KEY]
    self.assertEqual(len(holders), 1)
    self.assertEqual(len(re.findall(rf'"key": "{KEY}"', _read(SETTINGS_JSON))), 1)
    panel, section, item = holders[0]
    self.assertEqual((panel["id"], section["id"], item["widget"]), ("steering", "blendful_low_speed", "toggle"))
    self.assertEqual(item["enablement"], [{"type": "param", "key": "Blendful", "equals": True}])
    self.assertFalse(item.get("needs_onroad_cycle", False))
    for words in ("6 to 10 inches", "45 mph", "Default off."):
      self.assertIn(words, item["description"])
    self.assertEqual(round(SPEED_ON * 2.23694), 45)
    self.assertRegex(_read(STEERING_YAML), r"HL-FEAT\(truck-room\)[^\n]*\n  - key: TruckRoom\n")

  def test_log_message(self):
    schema = custom.ModelDataV2SP.TruckRoom.Reason.schema.enumerants
    self.assertEqual(dict(schema), {r.name: int(r) for r in Reason})
    p = Pass().beside()
    msg = custom.ModelDataV2SP.new_message()
    p.room.fill(msg.truckRoom)
    out = msg.truckRoom
    self.assertEqual(str(out.reason), "active")
    self.assertAlmostEqual(out.bandLeft, -FAR, places=5)
    self.assertAlmostEqual(out.bandRight, -NEAR, places=5)
    self.assertTrue(out.right.found and out.right.occupied and not out.left.found)
    self.assertAlmostEqual(out.right.tail, p.tail, delta=1.0)
    self.assertEqual(out.left.tail, 255.0)
    TruckRoom().fill(msg.truckRoom)
    self.assertEqual(str(msg.truckRoom.reason), "noTruck")


if __name__ == "__main__":
  unittest.main()
