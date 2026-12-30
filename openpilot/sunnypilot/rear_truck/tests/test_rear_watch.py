"""HL-FEAT(rear-truck): where it looks, and what it makes of the answers."""
import math

import numpy as np

from openpilot.sunnypilot.rear_truck import rear_watch as W


def scores(spot, value=4.0):
  s = np.full(9, -4.0)
  if spot is not None:
    s[spot] = value
  return s


def watch(*spots, step=1.25, side=None, t=0.0):
  s = side or W.SideWatch()
  out = []
  for i, spot in enumerate(spots):
    s.update(t + i * step, scores(*spot) if isinstance(spot, tuple) else scores(spot))
    out.append("coming" if s.coming else "truck" if s.truck else ".")
  return s, out


def test_the_spots_lie_in_the_picture_and_mirror_each_other():
  left, right = W.boxes(W.LEFT), W.boxes(W.RIGHT)
  assert len(left) == len(right) == 9
  for (a, b, c, d), (e, f, g, h) in zip(left, right, strict=True):
    assert 0 < a < c < 640 and 0 < b < d < 360 and 0 < e < g < 640
    assert math.isclose(a + g, 618) and math.isclose(c + e, 618) and (b, d) == (f, h)
    assert (a + c) / 2 > 309 > (e + g) / 2              # not mirrored: our left lane is on the right of the picture
  m = W.distances()
  assert all(np.diff(m) < 0) and 40 < m[0] < 43 and 6 < m[-1] < 8


def test_one_look_is_no_look():
  assert watch(3, None, None, 3, 3, None, None)[1] == [".", ".", ".", ".", "truck", "truck", "."]


def test_just_under_the_line_is_not_a_truck():
  assert "truck" not in watch((3, W.CUT), (3, W.CUT), (3, W.CUT))[1] and watch((3, W.CUT + 0.1), (3, W.CUT + 0.1))[1][-1] == "truck"


def test_one_that_comes_up_on_us():
  s, out = watch(0, 0, 1, 1, 2, 3, 3, 4, 5, 6, 7, 8)
  assert out[1:4] == ["truck"] * 3 and out[-6:] == ["coming"] * 6 and "coming" in out
  assert s.behind == W.distances()[7]                   # the middle one of three looks


def test_one_we_have_passed_is_not_coming_however_its_size_jumps():
  assert "coming" not in watch(8, 8, 6, 5, 5, 4, 4, 1, 3, 4, 3, 0, 2, 3, 0, 0)[1]


def test_one_that_stays_where_it_is_is_not_coming():
  assert "coming" not in watch(3, 3, 4, 3, 2, 3, 4, 3, 3)[1]


def test_one_that_falls_back_is_no_longer_coming():
  assert watch(3, 3, 3, 5, 5, 5, 4, 3, 3, 3, 1, 1, 1)[1][5:] == ["coming"] * 6 + ["truck"] * 2


def test_no_lane_no_answer():
  s, _ = watch(0, 0, 3, 3, 3)
  assert s.coming
  s.update(10.0, None)
  assert not s.truck and not s.coming and s.looks == 0


def test_old_looks_do_not_count():
  assert "truck" not in watch(3, 3, 3, step=6.5)[1]


def test_not_a_number():
  s, _ = watch(3, 3)
  s.update(5.0, np.full(9, np.nan))
  assert not s.truck and s.looks == 0


def test_a_lane_is_there_when_the_driving_model_has_seen_it_for_a_while():
  lanes = W.Lanes()
  assert not lanes.there(W.LEFT)
  for i in range(60):
    lanes.update(i * 0.05, 0.9, 0.0)
  assert lanes.there(W.LEFT) and not lanes.there(W.RIGHT)
  for i in range(60, 100):
    lanes.update(i * 0.05, 0.0, float("nan"))
  assert not lanes.there(W.LEFT) and not lanes.there(W.RIGHT)
