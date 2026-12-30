"""HL-FEAT(truck-cam): the program's decisions and its following of vehicles, with a made-up radar, camera and model."""
import unittest
from types import SimpleNamespace as NS

import numpy as np

from openpilot.cereal import custom
from openpilot.sunnypilot.modeld_v2.long_vehicle import X_IDXS
from openpilot.sunnypilot.modeld_v2.truck_room import CAMERA_LOOKS, camera_trucks
from openpilot.sunnypilot.stop_line.finder import Camera
from openpilot.sunnypilot.stop_line.stop_lined import NO_STREAM, Frame
from openpilot.sunnypilot.truck_cam import truck_camd as D
from openpilot.sunnypilot.truck_cam import truck_model as M
from openpilot.sunnypilot.truck_cam import vehicle_watch as W

DT, V = 0.05, 31.0
CAM = Camera.from_sensor(1344, 760, 1141.5)
LINES = (np.full(33, -1.75), np.full(33, 1.75))
PICTURE = np.full((760, 1344), 90, dtype=np.uint8)


class Road:
  """one program, vehicles as [side, distance, speed, score its look gives]"""

  def __init__(self, *vehicles, v=V):
    self.vehicles, self.v, self.t, self.frame_id, self.clock, self.asked = [list(q) for q in vehicles], v, 100.0, 5, 0.0, []
    self.cost, self.camera, self.angles, self.radar, self.stream = 0.002, CAM, (0.0, 0.04, 0.0), True, "frame"
    self.cam = D.TruckCam(self.get_frame, NS(score=self.score), clock=lambda: self.clock)

  def get_frame(self, want):
    self.asked.append(want)
    self.clock += self.cost
    return {"frame": Frame(PICTURE, 1344, 760, want, 0), "none": None, "gone": NO_STREAM, "small": Frame(PICTURE, 640, 480, want, 0)}[self.stream]

  def score(self, picture):
    q = self.cam.watch.due()
    return min(self.vehicles, key=lambda z: abs(z[1] - q.ahead) + 100 * (z[0] != q.side))[3]

  def step(self, seconds=DT):
    out = None
    for _ in range(max(1, round(seconds / DT))):
      self.t += DT
      self.frame_id += 1
      for q in self.vehicles:
        q[1] += (q[2] - self.v) * DT
      points = np.array([(d, -side * 3.5, s - self.v) for side, d, s, _ in self.vehicles if d > 5.0]).reshape(-1, 3) if self.radar else None
      out = self.cam.step(D.Inputs(self.t, self.frame_id, self.v, points, *LINES, self.angles, 1.37, self.camera)) or out
    return out

  def trucks(self):
    return [(q.side, q.truck) for q in self.cam.watch.vehicles]


class TestAnswers(unittest.TestCase):
  def test_a_truck_and_a_car_on_either_side(self):
    for side in (-1, 1):
      road = Road([side, 60.0, V - 3.0, 4.0], [-side, 50.0, V - 1.0, -4.0])
      road.step(3.0)
      self.assertEqual(sorted(road.trucks()), sorted([(side, True), (-side, False)]))

  def test_nothing_is_said_before_enough_looks(self):
    road = Road([1, 60.0, V - 3.0, 9.0])
    for _ in range(round((W.LOOKS_MIN - 1) * W.LOOK_EVERY / DT)):
      road.step()
      self.assertEqual(road.trucks(), [(1, False)])
    road.step(1.0)
    self.assertEqual(road.trucks(), [(1, True)])
    self.assertEqual(W.LOOKS_MIN, CAMERA_LOOKS)

  def test_one_wrong_look_does_not_change_the_answer(self):
    for usual, odd in ((3.0, -3.0), (-3.0, 3.0)):
      road = Road([1, 60.0, V - 1.0, usual])
      road.step(3.0)
      road.vehicles[0][3] = odd
      road.step(W.LOOK_EVERY)
      road.vehicles[0][3] = usual
      road.step(W.LOOK_EVERY)
      self.assertEqual(road.trucks(), [(1, usual > 0)])

  def test_near_the_cut_it_stays_what_it_was(self):
    road = Road([1, 60.0, V - 1.0, M.CUT + 0.5])
    road.step(3.0)
    road.vehicles[0][3] = M.CUT - 0.5
    road.step(3.0)
    self.assertEqual(road.trucks(), [(1, True)])
    road.vehicles[0][3] = M.CUT - W.MARGIN - 0.5
    road.step(3.0)
    self.assertEqual(road.trucks(), [(1, False)])


class TestFollowing(unittest.TestCase):
  def test_the_answer_stays_with_its_vehicle(self):
    road = Road([1, 60.0, V - 6.0, 4.0], [1, 40.0, V - 1.0, -4.0])   # the truck is caught up by nobody: it falls back past the car
    road.step(2.5)
    number = {q.number: q.truck for q in road.cam.watch.vehicles}
    self.assertEqual(sorted(number.values()), [False, True])
    road.step(1.0)
    self.assertEqual({q.number: q.truck for q in road.cam.watch.vehicles}, number)

  def test_the_nearest_three_on_a_side(self):
    road = Road(*[[1, d, V, 0.0] for d in (12.0, 22.0, 32.0, 42.0, 52.0)], [-1, 60.0, V, 0.0])
    road.step(0.5)
    self.assertEqual([(q.side, round(q.ahead)) for q in road.cam.watch.vehicles], [(-1, 60), (1, 12), (1, 22), (1, 32)])

  def test_our_lane_two_lanes_over_barriers_and_oncoming_are_not_followed(self):
    watch = W.VehicleWatch(1.0)
    points = np.array([(30.0, 0.0, 0.0), (30.0, -7.0, 0.0), (30.0, 3.5, -V), (30.0, 3.5, -2 * V), (6.0, 3.5, 0.0), (75.0, 3.5, 0.0)])
    watch.follow(DT, points, V, *LINES)
    self.assertEqual(watch.vehicles, [])

  def test_a_bend(self):
    watch, k = W.VehicleWatch(1.0), 1 / 800
    bend = k * X_IDXS ** 2 / 2
    watch.follow(DT, np.array([(50.0, -(3.5 + k * 51.52 ** 2 / 2), 0.0)]), V, LINES[0] + bend, LINES[1] + bend)
    self.assertEqual([q.side for q in watch.vehicles], [1])

  def test_out_of_the_radars_view_for_a_moment(self):
    road = Road([1, 40.0, V - 3.0, 4.0])
    road.step(2.5)
    number = road.cam.watch.vehicles[0].number
    road.vehicles, kept = [], road.vehicles
    road.step(W.FORGET - 0.2)
    road.vehicles = [[1, kept[0][1] - 3.0 * (W.FORGET - 0.2), V - 3.0, 4.0]]
    road.step()
    self.assertEqual([q.number for q in road.cam.watch.vehicles], [number])
    road.vehicles = []
    road.step(W.FORGET + 0.1)
    self.assertEqual(road.cam.watch.vehicles, [])

  def test_several_returns_of_one_tail_are_one_vehicle(self):
    watch = W.VehicleWatch(1.0)
    for _ in range(5):
      watch.follow(DT, np.array([(30.0, -3.0, 0.0), (30.8, -3.9, 0.3), (31.5, -3.4, -0.2), (45.0, -3.5, 0.0)]), V, *LINES)
    self.assertEqual([round(q.ahead) for q in watch.vehicles], [30, 45])

  def test_side_and_speed_tell_vehicles_apart(self):
    watch = W.VehicleWatch(1.0)
    watch.follow(DT, np.array([(30.0, -3.5, 0.0), (30.0, 3.5, 0.0), (30.5, -3.5, -5.0)]), V, *LINES)
    self.assertEqual(sorted((q.side, round(q.speed - V)) for q in watch.vehicles), [(-1, 0), (1, -5), (1, 0)])
    numbers = {(q.side, round(q.speed - V)): q.number for q in watch.vehicles}
    watch.follow(DT, np.array([(30.0, 3.5, 0.0)]), V, *LINES)      # only the left one is seen: the others keep their own places
    self.assertEqual({(q.side, round(q.speed - V)): q.number for q in watch.vehicles}, numbers)
    self.assertEqual([q.unseen == 0.0 for q in watch.vehicles if q.side < 0], [True])
    self.assertEqual([q.unseen == 0.0 for q in watch.vehicles if q.side > 0], [False, False])

  def test_only_what_the_radar_sees_now_is_looked_at(self):
    watch = W.VehicleWatch(1.0)
    watch.follow(DT, np.array([(30.0, -3.5, 0.0)]), V, *LINES)
    self.assertIsNotNone(watch.due())
    watch.follow(DT, np.zeros((0, 3)), V, *LINES)
    self.assertIsNone(watch.due())


class SM:
  """what a SubMaster holds after one message of each kind"""

  def __init__(self, age=0.05):
    from openpilot.cereal import messaging
    self.m = {s: messaging.new_message(s) for s in D.SUBSCRIPTIONS if s != "radarTracks"} | {"radarTracks": messaging.new_message("radarTracks")}
    self.recv_frame, self.valid = dict.fromkeys(D.SUBSCRIPTIONS, 1), dict.fromkeys(D.SUBSCRIPTIONS, True)
    self.logMonoTime = {s: int((100.0 - (0.0 if s == "modelV2" else age)) * 1e9) for s in D.SUBSCRIPTIONS}
    md = self["modelV2"]
    md.frameId = 77
    for line, y in zip(md.init("laneLines", 4), (-5.0, -1.6, 1.9, 5.5), strict=True):
      line.y = [y] * 33
    self["carState"].vEgo = 30.0
    for p, (d, y, v) in zip(self["radarTracks"].init("points", 2), ((40.0, -3.5, -2.0), (55.0, 3.4, 1.0)), strict=True):
      p.dRel, p.yRel, p.vRel = d, y, v
    cal = self["extrinsicsCalibration"]
    cal.calStatus, cal.rpyCalib, cal.height = "calibrated", [0.01, 0.05, -0.02], [1.37]
    self["deviceState"].deviceType, self["narrowRoadCameraState"].sensor = "mici", "os04c10"

  def __getitem__(self, service):
    return getattr(self.m[service], service)


class TestInputs(unittest.TestCase):
  def read(self, sm):
    return D.read_inputs(sm, lambda device, sensor: (device, sensor))

  def test_everything_lands_where_it_belongs(self):
    inp = self.read(SM())
    self.assertEqual((inp.now, inp.frame_id, inp.v_ego, inp.camera), (100.0, 77, 30.0, ("mici", "os04c10")))
    np.testing.assert_allclose(inp.points, [(40.0, -3.5, -2.0), (55.0, 3.4, 1.0)], atol=1e-5)        # distance, lateral place (+ = left), speed
    np.testing.assert_allclose((inp.left_line[0], inp.right_line[0]), (-1.6, 1.9), atol=1e-5)         # our own lane's lines, + = right
    np.testing.assert_allclose((*inp.angles, inp.height), (0.01, 0.05, -0.02, 1.37), atol=1e-5)       # roll, pitch, yaw

  def test_a_truck_on_our_right_ends_up_on_our_right(self):
    watch, inp = W.VehicleWatch(1.0), self.read(SM())
    watch.follow(0.0, inp.points, inp.v_ego, inp.left_line, inp.right_line)
    self.assertEqual([(q.side, round(q.ahead)) for q in watch.vehicles], [(-1, 55), (1, 40)])

  def test_old_missing_or_invalid_is_nothing(self):
    for service, field, nothing in (("radarTracks", "points", None), ("carState", "v_ego", 0.0)):
      for how in ("old", "never", "invalid"):
        sm = SM()
        if how == "old":
          sm.logMonoTime[service] -= int((D.FRESH_S + 0.1) * 1e9)
        elif how == "never":
          sm.recv_frame[service] = 0
        else:
          sm.valid[service] = False
        self.assertEqual(getattr(self.read(sm), field), nothing, (service, how))

  def test_a_radar_that_reports_a_fault(self):
    for error in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"):
      sm = SM()
      setattr(sm["radarTracks"].errors, error, True)
      self.assertIsNone(self.read(sm).points, error)

  def test_calibration_and_lines_that_cannot_be_used(self):
    for status, angles, height in (("uncalibrated", [0.0] * 3, [1.4]), ("calibrated", [0.0] * 2, [1.4]), ("calibrated", [0.0, float("nan"), 0.0], [1.4]),
                                   ("calibrated", [0.0] * 3, []), ("calibrated", [0.0] * 3, [0.0])):
      sm = SM()
      cal = sm["extrinsicsCalibration"]
      cal.calStatus, cal.rpyCalib, cal.height = status, angles, height
      self.assertIsNone(self.read(sm).angles, (status, angles, height))
    sm = SM()
    sm["modelV2"].laneLines[1].y = [float("nan")] * 33
    self.assertIsNone(self.read(sm).left_line)
    sm = SM()
    sm["radarTracks"].points[0].yRel = float("nan")
    self.assertEqual(len(self.read(sm).points), 1)


class TestLooking(unittest.TestCase):
  def test_never_more_than_half_of_one_core_and_every_vehicle_gets_its_turn(self):
    road = Road(*[[s, d, V, 1.0] for s in (-1, 1) for d in (20.0, 35.0, 50.0)])
    road.cost = 0.060
    road.step(6.0)
    self.assertLess(len(road.asked) * road.cost, 6.0 * 0.5 + 0.1)
    self.assertGreaterEqual(min(len(q.scores) for q in road.cam.watch.vehicles), W.LOOKS_MIN)

  def test_no_two_looks_at_one_vehicle_in_quick_succession(self):
    road = Road([1, 50.0, V, 1.0])
    road.step(5.0)
    self.assertLessEqual(len(road.asked), 5.0 / W.LOOK_EVERY + 1)

  def test_a_frame_that_is_not_there_yet_is_no_look(self):
    road = Road([1, 50.0, V, 4.0])
    road.stream = "none"
    self.assertEqual(road.step(1.0)["state"], D.LOOKING)
    self.assertEqual(len(road.cam.watch.vehicles[0].scores), 0)
    road.stream = "frame"
    road.step(2.0)
    self.assertEqual(road.trucks(), [(1, True)])

  def test_outside_the_picture_is_no_answer(self):
    road = Road([1, 9.0, V, 9.0])
    road.angles = (0.0, 0.04, 0.6)                # a camera turned far away
    road.step(3.0)
    self.assertEqual((len(road.cam.watch.vehicles[0].scores), road.trucks()), (0, [(1, False)]))


class TestDoubt(unittest.TestCase):
  def test_every_missing_input_ends_what_was_known(self):
    for name, value, state in (("radar", False, D.IDLE), ("angles", None, D.NO_CALIBRATION), ("camera", None, D.NO_CAMERA), ("stream", "gone", D.NO_CAMERA),
                               ("stream", "small", D.NO_CAMERA), ("v", 10.0, D.IDLE)):
      road = Road([1, 50.0, V, 4.0])
      road.step(2.5)
      self.assertEqual(road.trucks(), [(1, True)])
      setattr(road, name, value)
      out = road.step(0.5)
      self.assertEqual((out["state"], out["vehicles"]), (state, []), (name, value))

  def test_a_gap_in_the_frames(self):
    road = Road([1, 50.0, V, 4.0])
    road.step(2.5)
    road.t += D.GAP_S
    road.step()
    self.assertEqual(road.trucks(), [(1, False)])

  def test_the_picture_is_taken_at_the_vehicles_own_place(self):
    boxes, real = [], M.view_box
    road = Road([1, 40.0, V, 1.0])
    M.view_box = lambda cam, rot, height, x, left: boxes.append((x, left)) or real(cam, rot, height, x, left)
    try:
      road.step(0.5)
    finally:
      M.view_box = real
    self.assertAlmostEqual(boxes[0][0], 40.0, delta=0.1)
    self.assertAlmostEqual(boxes[0][1], -3.5, places=5)              # + = left: it is on our right

  def test_messages(self):
    road = Road()
    sent = sum(road.cam.step(D.Inputs(road.t + k * DT, k, V, np.zeros((0, 3)), *LINES, (0.0, 0.0, 0.0), 1.37, CAM)) is not None for k in range(100))
    self.assertLessEqual(sent, 6)                  # an empty road: once a second
    road = Road([1, 60.0, V - 1.0, 4.0], [-1, 40.0, V, -4.0])
    road.step(3.0)
    out = road.step()
    self.assertIsNotNone(out)                      # with traffic: on every frame
    msg = custom.TruckCamSP.new_message()
    D.fill(msg, out)
    self.assertEqual([(q.right, q.truck, q.looks) for q in msg.vehicles], [(False, False, W.LOOKS), (True, True, W.LOOKS)])
    self.assertEqual((msg.version, str(msg.state)), (M.VERSION, "looking"))
    sm = NS(seen={'truckCamSP': True}, valid={'truckCamSP': True}, logMonoTime={'truckCamSP': 50e9})
    got = camera_trucks(type("SM", (), {**vars(sm), "__getitem__": lambda s, k: msg})(), 50.1)
    self.assertEqual([(s, t) for s, _, _, t in got], [(-1, False), (1, True)])


if __name__ == "__main__":
  unittest.main()
