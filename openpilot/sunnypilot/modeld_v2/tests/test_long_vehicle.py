"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(truck-room): the finder of long vehicles in the next lane (long_vehicle.py), on made-up radar returns shaped like the logged ones:
# a tail that leaves the radar's view about 8 m ahead of our bumper, the truck's front part seen for longer, nothing beside the cab.
# No Params, no messaging: runs under the on-device gate shim (unittest.TestCase).
import unittest

import numpy as np

from openpilot.sunnypilot.modeld_v2.long_vehicle import (ALONE, BESIDE, BODY, BUSY, CONFIRM_RANGE, FORGET_BESIDE, FORGET_LIT, FORGET_LONG, LEFT, LIGHT_GAP, MAX_HOLE, MAX_HOLE_SIDE,
                                                         MAX_RANGE, MIN_BODY, MIN_SPAN, NEXT_LANE, OUR_LENGTH, RADAR_TO_CAMERA, RIGHT, STEADY,
                                                         STEADY_REFLECTION, TAIL_VIEW, X_IDXS, LongVehicleFinder)
from openpilot.sunnypilot.modeld_v2.long_vehicle import CAMERA_NEAR, CAMERA_PLACE, CAMERA_SILENT, REFLECTS, SIDE_RANGE

DT = 0.05
V = 31.0  # m/s, 70 mph
LANE = 3.5
VIEW = 8.0  # m: nearer than this to the bumper the radar sees nothing
SEMI = ((0.0, 0.0), (4.0, -0.9), (11.0, -0.9), (16.0, -0.9), (19.0, -0.9))  # metres ahead of the tail, lateral place against the tail's
TAIL_AND_CAB = ((0.0, 0.0), (12.0, -0.9))
CAR = ((0.0, 0.0),)


def pair(gap, shift=0.0):
  return ((0.0, 0.0), (gap, shift))


class Road:
  """One finder and the vehicles around it. Each vehicle: side, tail (m ahead of our bumper), speed over the ground, its parts."""

  def __init__(self, v=V, k=0.0):
    self.finder, self.v, self.k = LongVehicleFinder(), v, k
    self.vehicles, self.lights = [], {LEFT: False, RIGHT: False}
    bend = k * X_IDXS ** 2 / 2
    self.left, self.right = bend - LANE / 2, bend + LANE / 2

  def add(self, side, tail, speed, parts=SEMI):
    self.vehicles.append([side, tail, speed, parts])
    return self.vehicles[-1]

  def points(self):
    out = []
    for side, tail, speed, parts in self.vehicles:
      for along, inward in parts:
        x = tail + along
        if VIEW < x < 60.0:
          out.append((x, -(side * (LANE + inward) + self.k * (x + RADAR_TO_CAMERA) ** 2 / 2), speed - self.v))
    return np.array(out, dtype=np.float64).reshape(-1, 3)

  def step(self, seconds=DT):
    for _ in range(max(1, round(seconds / DT))):
      for vehicle in self.vehicles:
        vehicle[1] += (vehicle[2] - self.v) * DT
      self.finder.update(DT, self.points(), self.v, self.left, self.right, self.lights)
    return self.finder

  def found(self, side):
    return self.finder.sides[side].found

  def ever(self, side, seconds):
    return any(self.step() and self.found(side) for _ in range(round(seconds / DT)))


class TestFinds(unittest.TestCase):
  def test_a_semi_we_pass_on_either_side(self):
    for side in (LEFT, RIGHT):
      road = Road()
      truck = road.add(side, 45.0, V - 3.5)
      while truck[1] > 15.0:
        road.step()
      self.assertTrue(road.found(side))
      self.assertFalse(road.found(-side))
      self.assertAlmostEqual(road.finder.sides[side].rear, truck[1], delta=1.0)

  def test_a_semi_that_shows_only_its_tail_and_its_cab(self):
    self.assertGreater(TAIL_AND_CAB[1][0], MAX_HOLE)
    road = Road()
    road.add(RIGHT, 40.0, V - 3.5, TAIL_AND_CAB)
    self.assertTrue(road.ever(RIGHT, 9.0))

  def test_not_before_its_tail_is_near_enough(self):
    road = Road()
    truck = road.add(RIGHT, 44.0, V - 2.0)
    while not road.found(RIGHT):
      road.step()
      self.assertGreater(truck[1], 20.0)
    self.assertLess(truck[1], CONFIRM_RANGE + 0.5)

  def test_a_far_tail_does_not_blur_the_side_view(self):
    road = Road()
    truck = road.add(RIGHT, 44.0, V - 1.0, ((0.0, -0.9), TAIL_AND_CAB[1]))  # far out the lane's bend is misjudged: the tail looks nearer
    while truck[1] > TAIL_VIEW[1]:
      road.step()
    self.assertFalse(road.found(RIGHT))
    truck[3] = TAIL_AND_CAB
    self.assertTrue(road.ever(RIGHT, 1.0))

  def test_in_a_bend(self):
    for k in (1 / 900, -1 / 900):
      road = Road(k=k)
      road.add(RIGHT, 45.0, V - 3.5)
      self.assertTrue(road.ever(RIGHT, 9.0))
      self.assertFalse(road.found(LEFT))


class TestLeavesAlone(unittest.TestCase):
  def test_a_car(self):
    for speed in (V - 4.0, V + 3.0):
      road = Road()
      road.add(RIGHT, 40.0 if speed < V else 9.0, speed, CAR)
      self.assertFalse(road.ever(RIGHT, 12.0))

  def test_two_cars_in_a_row(self):
    # tail to tail further apart than a hole in a body may be, or lined up: the second tail is as far out as the first
    for gap, shift in ((MAX_HOLE + 2.0, 0.0), (MAX_HOLE_SIDE - 1.0, 0.1), (MAX_HOLE_SIDE + 3.0, -0.9), (BODY + 4.0, 0.0)):
      road = Road()
      road.add(RIGHT, 40.0, V - 3.0, pair(gap, shift))
      self.assertFalse(road.ever(RIGHT, 16.0), (gap, shift))

  def test_two_cars_at_different_speeds(self):
    road = Road()
    road.add(RIGHT, 30.0, V - 2.0, CAR)
    road.add(RIGHT, 40.0, V + 1.0, CAR)
    self.assertFalse(road.ever(RIGHT, 12.0))

  def test_barriers(self):
    road = Road()
    road.add(LEFT, 45.0, 0.0, SEMI)
    self.assertFalse(road.ever(LEFT, 3.0))
    self.assertFalse(road.finder.occupied[LEFT])

  def test_oncoming_traffic_is_no_truck_but_it_is_there(self):
    road = Road()
    road.add(LEFT, 55.0, -V, SEMI)
    self.assertFalse(road.ever(LEFT, 1.0))
    self.assertTrue(road.finder.occupied[LEFT])

  def test_a_semi_in_our_lane_or_two_lanes_over(self):
    for place in (0.0, 2 * LANE):
      road = Road()
      points = np.array([(20.0 + a, -place, -1.0) for a, _ in SEMI])
      for _ in range(60):
        road.finder.update(DT, points, V, road.left, road.right, road.lights)
      self.assertFalse(road.found(RIGHT) or road.found(LEFT))


class TestHolds(unittest.TestCase):
  def beside(self, speed=V - 3.5):
    road = Road()
    truck = road.add(RIGHT, 40.0, speed)
    while truck[1] > 2.0:
      road.step()
    self.assertTrue(road.found(RIGHT))
    return road, truck

  def speed_up(self, road, truck, to):
    while truck[2] < to:
      truck[2] = min(to, truck[2] + 0.6 * DT)  # m/s^2, what a loaded truck can do
      road.step()
      self.assertTrue(road.found(RIGHT))

  def test_until_its_front_is_behind_us(self):
    road, truck = self.beside()
    while truck[1] + SEMI[-1][0] > -OUR_LENGTH + 2.0:
      road.step()
      self.assertTrue(road.found(RIGHT), truck[1])
      self.assertAlmostEqual(road.finder.sides[RIGHT].rear, truck[1], delta=1.5)
    road.step(2.5)
    self.assertFalse(road.found(RIGHT))
    road.step(BUSY)
    self.assertFalse(road.finder.occupied[RIGHT])

  def test_while_we_sit_beside_it(self):
    road, truck = self.beside()
    self.speed_up(road, truck, V)  # same speed from here: only its front is in view
    self.assertLess(truck[1], VIEW)
    for _ in range(round(60 / DT)):
      road.step()
      self.assertTrue(road.found(RIGHT))

  def test_the_carried_tail_follows_our_own_braking(self):
    road, truck = self.beside()
    while truck[1] > -12.0:  # nothing of it in view any more
      road.step()
    self.assertEqual(len(road.points()), 0)
    road.v = truck[2]
    road.step(2.0)
    self.assertAlmostEqual(road.finder.sides[RIGHT].rear, truck[1], delta=1.0)

  def test_the_blind_spot_light_keeps_it(self):
    road = self.beside_the_cab()
    road.lights[RIGHT] = True
    road.step(FORGET_BESIDE + 0.5)
    self.assertTrue(road.found(RIGHT))
    road.lights[RIGHT] = False
    road.step(LIGHT_GAP - 0.5)  # a blink
    self.assertTrue(road.found(RIGHT))

  def test_without_the_light_it_is_kept_a_while_beside_us(self):  # most trucks we pass never set the light off
    self.assertLess(FORGET_LONG, FORGET_BESIDE)
    self.assertLess(FORGET_BESIDE, FORGET_LIT)
    road = self.beside_the_cab()
    unseen = road.finder.sides[RIGHT].unseen
    self.assertLess(unseen, 3.0)
    road.step(FORGET_BESIDE - unseen - 0.5)
    self.assertTrue(road.found(RIGHT))
    road.step(1.0)
    self.assertFalse(road.found(RIGHT))

  def test_the_light_going_out_ends_it(self):
    road = self.beside_the_cab()
    road.lights[RIGHT] = True
    road.step(FORGET_LONG + 1.0)
    road.lights[RIGHT] = False
    road.step(LIGHT_GAP - 0.2)
    self.assertTrue(road.found(RIGHT))
    road.step(0.4)
    self.assertFalse(road.found(RIGHT))

  def test_a_light_from_before_its_last_return_says_nothing(self):  # a car behind the truck, gone before the truck left the radar's view
    road, truck = self.beside()
    road.lights[RIGHT] = True
    road.step(0.5)
    road.lights[RIGHT] = False
    while truck[1] > -14.0:
      road.step()
    self.assertGreater(road.finder.sides[RIGHT].unlit, road.finder.sides[RIGHT].unseen)
    road.v = truck[2]
    road.step(FORGET_LONG + 1.0)
    self.assertTrue(road.found(RIGHT))

  def test_one_the_radar_should_see_is_not_kept_longer(self):  # it took an exit ahead of us
    for tail, kept in ((BESIDE - 0.5, True), (BESIDE + 0.5, False)):
      road, truck = self.beside()
      road.v = truck[2]
      truck[3] = ()
      track = road.finder.sides[RIGHT]
      track.rear, track.speed, track.unseen = tail, road.v, 0.0
      road.step(FORGET_LONG + 1.0)
      self.assertEqual(road.found(RIGHT), kept, tail)

  def beside_the_cab(self):
    road, truck = self.beside()
    while truck[1] > -14.0:
      road.step()
    road.v = truck[2]  # one speed, no return at all
    self.assertEqual(len(road.points()), 0)
    return road

  def test_the_light_alone_does_not_keep_it_for_good(self):  # the truck took an exit, a car is in our blind spot
    road = self.beside_the_cab()
    road.lights[RIGHT] = True
    road.step(FORGET_LIT + 1.0)
    self.assertFalse(road.found(RIGHT))

  def test_the_light_does_not_keep_one_that_is_ahead_of_us(self):  # the light looks back
    road, truck = self.beside(V - 1.0)
    truck[1] = road.finder.sides[RIGHT].rear = 6.0
    truck[2] = road.v
    truck[3] = ()
    road.lights[RIGHT] = True
    road.step(1.0)
    self.assertTrue(road.found(RIGHT))
    road.finder.sides[RIGHT].speed = road.v
    road.step(FORGET_LONG)
    self.assertFalse(road.found(RIGHT))

  def test_one_that_drives_off_is_dropped(self):
    road, truck = self.beside()
    self.speed_up(road, truck, V)
    while truck[1] < MAX_RANGE - 25.0:
      truck[2] = V + 5.0 if truck[2] > V + 4.9 else truck[2] + 0.6 * DT
      road.step()
    self.assertTrue(road.found(RIGHT))
    while truck[1] < MAX_RANGE + 4.0:
      road.step()
    self.assertIsNone(road.finder.sides[RIGHT].rear)

  def test_a_tail_that_slipped_back_is_put_right(self):
    road, truck = self.beside()
    self.speed_up(road, truck, V)
    self.assertGreater(truck[1] + SEMI[-1][0], VIEW)
    road.finder.sides[RIGHT].rear = truck[1] - 5.0
    road.step(1.0)
    self.assertGreaterEqual(road.finder.sides[RIGHT].rear, truck[1] + SEMI[-1][0] - BODY - 0.5)

  def test_the_tail_does_not_jump_to_the_next_part(self):
    track = LongVehicleFinder().sides[RIGHT]
    for x in (10.0, 12.0):  # the tail, then only the axle just ahead of it
      track.update(DT, V, np.array([x]), np.array([V]), np.array([LANE]), False)
    self.assertAlmostEqual(track.rear, 10.3)

  def test_a_car_gone_from_view_is_dropped_before_the_next_one(self):
    road = Road()
    first = road.add(RIGHT, 12.0, V - 4.0, CAR)
    road.step(1.5)
    self.assertLess(first[1], VIEW)
    road.step(1.2)
    self.assertIsNone(road.finder.sides[RIGHT].rear)

  def test_a_car_close_behind_it_is_not_the_truck(self):
    road, truck = self.beside(V - 1.0)
    truck[1] = 40.0
    road.finder.reset()
    while truck[1] > 24.0:
      road.step()
    self.assertTrue(road.found(RIGHT))
    truck[3] = CAR  # what the radar has of the truck from here on: only its tail
    car = road.add(RIGHT, truck[1] - MAX_HOLE_SIDE, V - 1.0, CAR)
    road.step()
    self.assertAlmostEqual(road.finder.sides[RIGHT].rear, car[1], delta=1.0)
    self.assertFalse(road.found(RIGHT))
    self.assertFalse(road.ever(RIGHT, 5.0))

  def test_the_car_that_stays_when_the_truck_leaves(self):
    road = Road()
    truck = road.add(RIGHT, 24.0, V)
    road.add(RIGHT, 14.0, V, CAR)
    road.step(2.0)
    self.assertTrue(road.found(RIGHT))  # a car right behind a truck passes as part of it
    road.vehicles.remove(truck)
    road.step(ALONE + 0.5)
    self.assertFalse(road.found(RIGHT))
    self.assertFalse(road.ever(RIGHT, 20.0))

  def test_a_truck_that_shows_only_its_tail_for_a_while_is_kept(self):
    road = Road()
    truck = road.add(RIGHT, 20.0, V)
    road.step(1.0)
    truck[3] = CAR
    road.step(ALONE - 0.5)
    truck[3] = SEMI
    road.step(1.0)
    truck[3] = CAR
    road.step(ALONE - 0.5)
    self.assertTrue(road.found(RIGHT))


class TestOccupied(unittest.TestCase):
  """Is there anything on the side we are about to move toward."""

  def test_by_a_car_near_our_nose(self):
    road = Road()
    road.add(LEFT, 20.0, V, CAR)
    road.step((STEADY - 1) * DT)
    self.assertFalse(road.finder.occupied[LEFT])  # a stray return
    road.step()
    self.assertEqual(road.finder.occupied, {LEFT: True, RIGHT: False})

  def test_remembered_while_nothing_sees_it(self):
    for seen_by_radar in (True, False):
      road = Road()
      if seen_by_radar:
        road.add(LEFT, 10.0, V, CAR)
      else:
        road.lights[LEFT] = True
      road.step(0.5)
      road.vehicles.clear()
      road.lights[LEFT] = False
      road.step(BUSY - 0.5)
      self.assertTrue(road.finder.occupied[LEFT])
      road.step(1.0)
      self.assertFalse(road.finder.occupied[LEFT])

  def test_not_by_a_car_far_ahead(self):
    road = Road()
    road.add(LEFT, 35.0, V, CAR)
    road.step(1.0)
    self.assertFalse(road.finder.occupied[LEFT])

  def test_by_a_truck_ahead(self):
    road = Road()
    truck = road.add(LEFT, 44.0, V - 2.0)
    while not road.found(LEFT):
      road.step()
    self.assertGreater(truck[1], 25.0)
    self.assertTrue(road.finder.occupied[LEFT])

  def with_a_truck(self, x, speed, frames):
    road = Road()
    truck = road.add(RIGHT, 20.0, V)
    road.step(1.0)
    self.assertTrue(road.found(RIGHT))
    truck[2] = V
    other = road.add(LEFT, x, speed, CAR)
    for _ in range(frames):
      points = np.vstack([p for p in (road.points(), [(x, LANE, speed - V)]) if len(p)])
      road.finder.update(DT, points if x < VIEW else road.points(), V, road.left, road.right, road.lights)
    self.assertIs(road.vehicles[-1], other)
    return road.finder.occupied[LEFT]

  def test_the_trucks_reflection_off_a_barrier(self):
    self.assertFalse(self.with_a_truck(4.0, V, 17))  # the longest one logged
    self.assertTrue(self.with_a_truck(4.0, V, STEADY_REFLECTION))  # it stays: something is there
    self.assertTrue(self.with_a_truck(4.0, V + 3.0, STEADY))  # not at the truck's speed
    self.assertTrue(self.with_a_truck(15.0, V, STEADY))  # not beside our nose

  def test_the_lane_is_measured_from_the_bumper(self):
    k, x = 1 / 200, 20.0
    road = Road(k=k)
    lateral = NEXT_LANE[1] - 0.08 + k * (x + RADAR_TO_CAMERA) ** 2 / 2  # just inside the next lane's far side in a sharp bend
    for _ in range(STEADY):
      road.finder.update(DT, np.array([(x, -lateral, 0.0)]), V, road.left, road.right, road.lights)
    self.assertTrue(road.finder.occupied[RIGHT])


class TestTheCamera(unittest.TestCase):  # HL-FEAT(truck-cam)
  def road(self, side=RIGHT, tail=40.0, speed=V - 3.0, parts=CAR, truck=True):
    road = Road()
    road.add(side, tail, speed, parts)
    road.says = lambda: tuple((side, q[1], q[2], truck) for q in road.vehicles if q[1] > VIEW)
    return road

  def step(self, road, seconds=DT, says=None):
    for _ in range(max(1, round(seconds / DT))):
      for q in road.vehicles:
        q[1] += (q[2] - road.v) * DT
      road.finder.update(DT, road.points(), road.v, road.left, road.right, road.lights, road.says() if says is None else says)

  def test_its_word_is_enough_on_either_side(self):
    for side in (LEFT, RIGHT):
      road = self.road(side)
      self.step(road)
      self.assertTrue(road.found(side) and road.finder.sides[side].camera)
      self.assertFalse(road.found(-side))

  def test_a_car_it_calls_a_car(self):
    road = self.road(truck=False)
    self.step(road, 6.0)
    self.assertFalse(road.found(RIGHT))

  def test_a_word_about_another_vehicle_changes_nothing(self):
    for word in ((RIGHT, 52.0, V - 3.0, True), (RIGHT, 40.0, V + 3.0, True), (LEFT, 40.0, V - 3.0, True)):
      road = self.road(tail=40.0)
      self.step(road, says=(word,))
      self.assertFalse(road.found(RIGHT), word)

  def test_seen_from_behind_for_long_it_stays_a_truck(self):  # by radar alone a lone tail in view is a car after ALONE
    road = self.road(tail=20.0, speed=V)
    self.step(road, ALONE + 3.0)
    self.assertTrue(road.found(RIGHT))

  def test_out_of_its_view_the_truck_is_kept_until_we_are_past(self):
    road = self.road(parts=SEMI)
    while road.vehicles[0][1] > -8.0:
      self.step(road)
      self.assertTrue(road.found(RIGHT))
    while road.vehicles[0][1] + MIN_BODY > -OUR_LENGTH - 6.0:
      self.step(road)
    self.assertFalse(road.found(RIGHT))

  def test_it_takes_its_word_back(self):
    road = self.road()
    self.step(road, 1.0)
    self.step(road, says=((RIGHT, road.vehicles[0][1], V - 3.0, False),))
    self.assertFalse(road.found(RIGHT))

  def test_its_answer_ends_with_the_switch(self):
    for tail in (22.0, 12.0, 4.0):
      road = self.road(tail=22.0, speed=V)
      self.step(road, 1.0)
      track = road.finder.sides[RIGHT]
      road.vehicles[0][1] = track.rear = tail
      self.assertTrue(track.found)
      road.finder.update(DT, road.points(), road.v, road.left, road.right, road.lights, None)
      self.assertFalse(track.found or track.camera, tail)

  def test_its_silence_ends_it_too_but_not_beside_us(self):  # the program died, or hangs
    for tail, kept in ((22.0, False), (CAMERA_NEAR + 1.0, False), (CAMERA_NEAR - 2.0, True)):
      road = self.road(tail=22.0, speed=V)
      self.step(road, 1.0)
      track = road.finder.sides[RIGHT]
      road.vehicles[0][1] = track.rear = tail
      self.step(road, CAMERA_SILENT - 0.2, says=())
      self.assertTrue(track.found, tail)
      self.step(road, 0.4, says=())
      self.assertEqual(track.found, kept, tail)

  def test_beside_us_at_the_edge_of_its_view_the_silence_does_not_count(self):
    road = self.road(tail=20.0)
    while road.vehicles[0][1] > CAMERA_NEAR - 1.5:   # the radar still sees the tail here, the camera program has stopped speaking of it
      self.step(road)
    road.vehicles[0][2] = V
    self.step(road, CAMERA_SILENT + 2.0, says=())
    self.assertTrue(road.found(RIGHT))
    road.vehicles[0][2] = V + 1.5                    # it pulls ahead again: the program needs a moment to say so
    self.step(road, CAMERA_SILENT - 0.2, says=())
    self.assertTrue(road.found(RIGHT))
    self.step(road, 2.0)
    self.assertTrue(road.found(RIGHT))

  def test_the_radars_own_truck_outlives_the_camera(self):
    road = self.road(tail=28.0, parts=SEMI)
    self.step(road, 2.0)
    self.step(road, CAMERA_SILENT + 0.5, says=())
    self.assertTrue(road.found(RIGHT))
    road.finder.update(DT, road.points(), road.v, road.left, road.right, road.lights, None)
    self.assertTrue(road.found(RIGHT))
    self.step(road, 0.5)
    self.step(road, says=((RIGHT, road.vehicles[0][1], V - 3.0, False),))   # nor does a no undo it
    self.assertTrue(road.found(RIGHT))

  def test_as_near_as_a_word_must_be(self):
    self.assertLess(CAMERA_PLACE, 6.0)               # m: two cars in a queue are further apart than that, tail to tail
    for off, taken in ((CAMERA_PLACE - 0.5, True), (CAMERA_PLACE + 0.5, False)):
      road = self.road(tail=30.0, speed=V)
      self.step(road, says=((RIGHT, 30.0 + off, V, True),))
      self.assertEqual(road.found(RIGHT), taken, off)

  def test_a_truck_far_ahead_does_not_fill_the_lane(self):
    for tail, filled in ((SIDE_RANGE + 8.0, False), (SIDE_RANGE - 3.0, True)):
      road = self.road(LEFT, tail=tail, speed=V)
      self.step(road, 1.0)
      self.assertTrue(road.found(LEFT))
      self.assertEqual(road.finder.occupied[LEFT], filled, tail)

  def test_a_far_truck_has_no_reflection_beside_us(self):
    for tail, frames in ((SIDE_RANGE + 8.0, STEADY), (REFLECTS + 2.0, STEADY), (REFLECTS - 2.0, STEADY_REFLECTION)):
      road = self.road(RIGHT, tail=tail, speed=V)
      self.step(road, 1.0)
      word = road.says()
      road.vehicles.append([LEFT, 8.5, V, CAR])
      for n in range(1, STEADY_REFLECTION + 1):
        self.step(road, says=word)
        self.assertEqual(road.finder.occupied[LEFT], n >= frames, (tail, n))

  def test_it_does_not_overrule_the_radar(self):
    road = self.road(tail=28.0, parts=SEMI, truck=False)
    self.step(road, 2.0)
    self.assertTrue(road.found(RIGHT))
    self.assertFalse(road.finder.sides[RIGHT].camera)

  def test_a_missed_word_does_not_make_a_lone_tail_a_car(self):
    road = self.road(tail=20.0, speed=V)
    self.step(road, ALONE - 0.5)
    self.step(road, 1.0, says=())
    self.assertTrue(road.found(RIGHT))

  def test_a_vehicle_that_cuts_in_starts_without_an_answer(self):
    road = self.road(tail=40.0)
    self.step(road, 0.5)
    word = road.says()
    road.vehicles.append([RIGHT, 20.0, V - 3.0, CAR])
    self.step(road, says=word)
    self.assertFalse(road.found(RIGHT))

  def test_a_car_in_front_of_the_truck_is_not_the_truck(self):
    road = self.road(tail=40.0)
    self.step(road, 0.5)
    road.vehicles.append([RIGHT, 20.0, V - 3.0, CAR])
    self.step(road, says=((RIGHT, 20.0, V - 3.0, False), (RIGHT, road.vehicles[0][1], V - 3.0, True)))
    self.assertFalse(road.found(RIGHT))


class TestNumbers(unittest.TestCase):
  def test_no_car_is_that_long_and_a_semi_is(self):
    self.assertGreater(MIN_SPAN, 7.0)
    self.assertLess(MIN_SPAN, MIN_BODY)
    self.assertLess(MIN_BODY, BODY)

  def test_empty_and_reset(self):
    road = Road()
    road.add(RIGHT, 20.0, V - 1.0)
    road.step(1.0)
    self.assertTrue(road.found(RIGHT))
    road.finder.reset()
    self.assertFalse(road.found(RIGHT))
    road.vehicles.clear()
    road.step(1.0)
    self.assertIsNone(road.finder.sides[RIGHT].rear)


if __name__ == "__main__":
  unittest.main()
