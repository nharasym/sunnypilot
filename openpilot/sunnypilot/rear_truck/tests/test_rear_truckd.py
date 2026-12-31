"""HL-FEAT(rear-truck): the program's decisions, with made-up pictures, model and lanes; and the real weights once."""
from types import SimpleNamespace as NS

import numpy as np

from openpilot.cereal import custom
from openpilot.sunnypilot.rear_truck import rear_truckd as D
from openpilot.sunnypilot.rear_truck import rear_watch as W

V = 30.0


class Road:
  """a truck on one side at a spot (0 far .. 8 near)"""

  def __init__(self, spot=2, side=W.LEFT, v=V, lanes=(1.0, 1.0)):
    self.spot, self.side, self.v, self.lanes, self.middle, self.t = spot, side, v, lanes, 0.0, 100.0
    self.next, self.age, self.cost, self.readable, self.coming, self.looked = 100.0, 0.5, 0.0, True, True, []
    self.clock = 0.0
    self.rear = D.RearTruck(self.take, self.decode, NS(look=self.look), clock=lambda: self.t + self.clock)

  def decode(self, data):
    self.clock += self.cost
    return np.full((360, 640), 77, dtype=np.uint8) if self.readable else None

  def take(self):
    if not self.coming or self.t < self.next:
      return None
    self.next = self.t + 1.25
    return self.t - self.age, b"x"

  def look(self, picture, camera, boxes):
    side = W.LEFT if boxes == W.boxes(W.LEFT) else W.RIGHT
    self.looked.append(side)
    self.clock += self.cost
    s = np.full(9, -3.0)
    if side == self.side and self.spot is not None:
      s[self.spot] = 5.0
    return s

  def run(self, seconds):
    out = []
    for _ in range(round(seconds / 0.05)):
      self.t += 0.05
      m = self.rear.step(D.Inputs(self.t, self.v, *self.lanes, self.middle))
      if m is not None:
        out.append(m)
    return out


def test_a_truck_on_either_side():
  for side, name, other in ((W.LEFT, "left", "right"), (W.RIGHT, "right", "left")):
    r = Road(side=side)
    m = r.run(4.0)[-1]
    assert m[name]["truck"] and not m[other]["truck"] and m["state"] == D.LOOKING and m[name]["behind"] == W.distances()[2]
    assert not m[name]["coming"]
    r.spot = 6
    assert r.run(4.0)[-1][name]["coming"]


def test_a_side_without_a_lane_is_not_looked_at():
  r = Road(side=W.LEFT, lanes=(0.0, 1.0))
  out = r.run(5.0)
  assert set(r.looked) == {W.RIGHT} and not out[-1]["left"]["truck"] and not out[-1]["left"]["lane"] and out[-1]["right"]["lane"]
  r = Road(lanes=(0.0, 0.0))
  out = r.run(12.0)
  assert r.looked == [] and out[-1]["state"] == D.LOOKING      # the pictures come, there is only nowhere to look


def test_too_slow_has_two_speeds():
  r = Road(v=16.0)
  assert {m["state"] for m in r.run(3.0)} == {D.IDLE} and r.looked == []
  r.v = 17.5
  assert r.run(4.0)[-1]["left"]["truck"]
  r.v = 16.0
  assert r.run(1.5)[-1]["left"]["truck"]
  r.v = 14.0
  m = r.run(1.5)[-1]
  assert m["state"] == D.IDLE and not m["left"]["truck"]


def test_no_picture_for_a_while_and_nothing_is_known():
  r = Road()
  r.run(4.0)
  r.coming = False
  assert r.run(4.0)[-1]["left"]["truck"]
  m = r.run(4.0)[-1]
  assert m["state"] == D.NO_PICTURE and not m["left"]["truck"]
  r.coming = True
  assert r.run(4.0)[-1]["left"]["truck"]


def test_an_old_picture_is_not_looked_at():
  for age in (D.PICTURE_OLD_S + 0.2, -0.5):
    r = Road()
    r.age = age
    assert r.run(8.0)[-1]["state"] == D.NO_PICTURE and r.looked == []


def test_a_picture_that_cannot_be_read_is_as_if_it_had_not_come():
  r = Road()
  r.readable = False
  assert r.run(8.0)[-1]["state"] == D.NO_PICTURE and r.looked == []


def test_a_lane_change_or_a_gap_starts_over():
  r = Road()
  assert r.run(4.0)[-1]["left"]["truck"]
  r.middle = 2.0
  r.run(0.05)
  assert not r.rear.sides[W.LEFT].truck
  r.run(4.0)
  assert r.rear.sides[W.LEFT].truck
  r.t += 1.0
  r.run(0.05)
  assert not r.rear.sides[W.LEFT].truck
  r.run(4.0)
  r.middle = None                                       # no lane lines at all
  r.run(0.1)
  assert not r.rear.sides[W.LEFT].truck


def test_a_slow_look_is_no_gap():
  """the driving model goes on meanwhile: the frame after a look is as late as the look was long"""
  for cost in (0.05, 0.2, 0.3, 0.6):                    # s for the decoder and for each side
    r = Road()
    r.cost, seen = cost, 0
    for _ in range(400):
      before = r.clock
      out = r.run(0.05)
      r.t, r.clock = r.t + r.clock - before, before
      seen += bool(out and out[-1]["left"]["truck"])
    assert seen >= 5 and r.rear.sides[W.LEFT].looks >= 2, (cost, seen)
  r = Road()
  r.run(4.0)
  r.readable, r.cost, r.next = False, 1.0, r.t          # one that the decoder gives up on after a second
  before = r.clock
  r.run(0.05)
  r.t += r.clock - before
  r.run(0.05)
  assert r.rear.sides[W.LEFT].truck and r.rear.unreadable == 1


def test_a_picture_from_before_our_lane_change_is_not_looked_at():
  r = Road()
  r.run(4.0)
  n, r.middle, r.next = len(r.looked), 2.0, r.t + 0.3
  r.run(1.2)                                            # it comes 0.3 s after the change and arrived 0.5 s earlier
  assert len(r.looked) == n
  r.run(4.0)
  assert len(r.looked) > n


def test_it_rests_as_long_as_it_looked():
  r = Road()
  r.cost = 0.7                                          # the decoder and each side
  r.run(20.0)
  assert len(r.looked) / 2 <= 6


def test_messages():
  r = Road()
  out = r.run(10.0)
  assert 8 <= len(out) <= 22
  looks = [m for m in out if m["execTimeMs"] > 0]
  assert 7 <= len(looks) <= 9 and all(abs(m["pictureAge"] - 0.5) < 0.1 for m in looks)
  for m in out:
    D.fill(custom.RearTruckSP.new_message(), m)
  msg = custom.RearTruckSP.new_message()
  D.fill(msg, looks[-1])
  assert str(msg.state) == "looking" and msg.left.truck and msg.left.looks == 3 and msg.version == W.VERSION and msg.brightness == 77.0 and msg.unreadable == 0


def test_the_driving_models_message():
  def md(speed=(30.0,), probs=(0.9, 1.0, 1.0, 0.2), lines=4, y=(-1.8,)):
    return NS(velocity=NS(x=list(speed)), laneLineProbs=list(probs), laneLines=[NS(y=list(y)) for _ in range(lines)])

  def read(m):
    return D.read_inputs(type("SM", (), {"logMonoTime": {"modelV2": 5_000_000_000}, "__getitem__": lambda self, k: m})())
  i = read(md())
  assert (i.now, i.speed, i.left, i.right, i.middle) == (5.0, 30.0, 0.9, 0.2, -1.8)
  for m in (md(speed=()), md(speed=(float("nan"),)), md(probs=()), md(lines=3), md(y=()), None):
    i = read(m)
    assert i.now == 5.0 and i.speed == 0.0


def test_the_real_weights():
  model, camera = D.SpotModel(), D.RearTruck(None, None, None)._camera
  y = np.full((360, 640), 90, dtype=np.uint8)
  y[180:] = 60
  a, b = (model.look(y, camera, W.boxes(side)) for side in (W.LEFT, W.RIGHT))
  assert a.shape == (9,) and np.isfinite(a).all() and (a < W.CUT).all()
  assert np.allclose(a, model.look(y[:, ::-1], camera, W.boxes(W.LEFT)), atol=1e-3) and (b < W.CUT).all()


def empty_road():
  yy, xx = np.mgrid[:360, :640].astype(np.float32)
  road = np.where(yy < 105, 190 - 0.35 * yy, 70 + 0.12 * (yy - 105))                       # sky, trees on both sides, lane lines
  road = np.where((yy > 70) & (yy < 112) & ((xx < 250) | (xx > 380)), 45, road)
  for k in (-3.1, -1.05, 1.05, 3.1):
    road = np.where((yy > 112) & (np.abs(xx - 309 - k * (yy - 108)) < 1 + 0.02 * (yy - 108)), 170, road)
  return yy, xx, road


def test_the_real_weights_know_a_truck():
  """a semi drawn with a few boxes: weights that are dead, or in the wrong order, would pass every test that only wants "no truck\""""
  yy, xx, road = empty_road()
  model, camera = D.SpotModel(), D.RearTruck(None, None, None)._camera
  for side in (W.LEFT, W.RIGHT):
    for spot in (2, 4, 6):
      (x0, y0, x1, y1), h = W.boxes(side)[spot], W.HEIGHTS[spot]
      u, v, picture = (xx - (x0 + x1) / 2) / (0.62 * h), ((y0 + y1) / 2 + h / 2 - yy) / h, road.copy()
      for left, right, low, high, grey in ((-.5, .5, 0, .06, 15), (-.5, .5, .06, 1, 200), (-.44, .44, .06, .78, 90), (-.38, .38, .5, .7, 25),
                                           (-.2, .2, .14, .45, 40), (-.44, -.26, .16, .26, 235), (.26, .44, .16, .26, 235)):
        picture[(u >= left) & (u < right) & (v > low) & (v <= high)] = grey
      assert model.look(picture.astype(np.float32), camera, W.boxes(side)).max() > W.CUT + 0.5, (side, spot)


def test_a_water_drop_on_the_rear_window_is_no_truck():
  yy, xx, road = empty_road()
  model, camera = D.SpotModel(), D.RearTruck(None, None, None)._camera
  assert (model.look(road, camera, W.boxes(W.RIGHT)) < W.CUT).all()
  for x, y, r in ((258, 115, 20), (270, 105, 16), (234, 115, 24), (258, 105, 24), (246, 115, 24)):     # the first weights gave these 2.6 to 2.9
    m = np.clip((1.15 - np.hypot(xx - x, yy - y) / r) / 0.3, 0, 1) * 0.92
    assert (model.look((road * (1 - m) + 205 * m).astype(np.float32), camera, W.boxes(W.RIGHT)) < 2.0).all(), (x, y, r)
