"""HL-FEAT(sign-watch) and HL-FEAT(faint-line): the two logged-only additions to the finder's program. No pytest fixtures."""
import math
import unittest

import numpy as np

from openpilot.cereal import custom
from openpilot.sunnypilot.stop_line import finder, line_model, line_track, sign_watch as W

DT = 0.05


class Drive:
  """a car that rolls up to a sign with the plan the driving model makes there (a crawl of 1.5 m/s at the line)"""

  def __init__(self, v=8.0, line_at=40.0):
    self.w = W.SignWatch()
    self.t, self.s, self.v, self.line_at = 100.0, 0.0, v, line_at
    self.camera = self.signal = False
    self.car = None
    self.line = True
    self.looks = 3
    self.plan = "crawl"
    self.seen = []

  def step(self):
    self.t += DT
    self.s += self.v * DT
    d = self.line_at - self.s
    if self.plan == "crawl":
      p = W.Plan(1.5, max(d + 1.0, 0.5), d < 1.0)
    elif self.plan == "stop":
      p = W.Plan(0.1, max(d + 1.0, 0.5), False)
    elif self.plan == "turn":
      p = W.Plan(4.2, 20.0, False)
    else:
      p = W.Plan(self.v, 0.0, True)
    self.v = max(self.v - (0.9 if d < 32.0 else 0.0) * DT, 1.5)
    self.w.step(self.t, self.v, self.camera, self.signal, p, self.car, d if self.line and d < 24.0 else None, self.looks)
    f = self.w.fields()
    self.seen.append(f)
    return f

  def until(self, cond, n=400):
    for _ in range(n):
      if cond(self.step()):
        return self.seen[-1]
    raise AssertionError("condition not reached")

  def run(self, n=400):
    return [self.step() for _ in range(n)]


class TestASignTheCameraMissed(unittest.TestCase):
  def test_it_would_have_stopped_at_the_line(self):
    d = Drive()
    f = d.until(lambda f: f["missKind"] == W.SIGNAL_OFF)
    self.assertAlmostEqual(f["missStopIn"], d.line_at - d.s, delta=0.5)
    self.assertTrue(0.3 < f["missNeed"] <= W.NEED_MAX)
    f = d.until(lambda f: f["missEnd"])
    self.assertEqual(f["missEnd"], W.END_STOP)
    f = d.until(lambda f: not f["missKind"])
    self.assertEqual((f["missEnd"], f["missCount"], f["missStopIn"]), (W.END_STOP, 1, 0.0))   # how the last one ended stays readable

  def test_with_the_signal_on_only_after_a_crawl_was_planned(self):
    d = Drive()
    d.line = False
    d.run(30)
    d.signal, d.plan, d.line = True, "turn", True
    self.assertEqual(d.until(lambda f: f["missKind"])["missKind"], W.SIGNAL_ON)
    d = Drive()
    d.signal, d.plan = True, "turn"
    self.assertFalse(any(f["missKind"] for f in d.run(120)))

  def test_a_reported_sign_is_not_a_missed_one(self):
    d = Drive()
    d.camera = True
    self.assertFalse(any(f["missKind"] for f in d.run(120)))
    d = Drive()
    d.camera = True
    d.run(5)
    d.camera = False                            # a report is good for CAM_QUIET_S
    self.assertFalse(any(f["missKind"] for f in d.run(int(W.CAM_QUIET_S / DT) - 1)))

  def test_what_it_needs(self):
    def none(**kw):
      d = Drive(**{k: v for k, v in kw.items() if k in ("v", "line_at")})
      for k, v in kw.items():
        if k not in ("v", "line_at"):
          setattr(d, k, v)
      return not any(f["missKind"] for f in d.run(150))
    self.assertTrue(none(line=False))
    self.assertTrue(none(looks=1))
    self.assertTrue(none(plan="stop"))          # a red light
    self.assertTrue(none(plan="drive"))
    self.assertTrue(none(v=4.0))                # a car park
    self.assertTrue(none(car=(10.0, 1.0)))      # somebody is there
    self.assertFalse(none(car=(80.0, 8.0)))
    self.assertFalse(none())

  def test_it_lets_go(self):
    for change, end in ((lambda d: setattr(d, "plan", "stop"), W.END_RED), (lambda d: setattr(d, "plan", "drive"), W.END_GONE),
                        (lambda d: setattr(d, "car", (6.0, 0.0)), W.END_CAR), (lambda d: setattr(d, "v", d.v + 4.0), W.END_FASTER)):
      d = Drive(v=9.0)
      d.until(lambda f: f["missKind"])
      change(d)
      f = d.until(lambda f: f["missEnd"], 20)
      self.assertEqual((f["missEnd"], f["missKind"]), (end, W.NONE))

  def test_a_gap_starts_it_afresh_and_keeps_the_count(self):
    d = Drive()
    d.until(lambda f: f["missKind"])
    d.t += 2.0
    self.assertEqual((d.step()["missKind"], d.w.fields()["missCount"]), (W.NONE, 1))

  def test_the_plans_slowest_point(self):
    p = W.plan_of([0.0, 5.0, 12.0, 20.0], [8.0, 4.0, 1.5, 6.0])
    self.assertEqual((p.v, p.x, p.first), (1.5, 12.0, False))
    self.assertTrue(W.plan_of([0.0, 5.0], [3.0, 4.0]).first)
    self.assertIsNone(W.plan_of([], []))
    self.assertIsNone(W.plan_of([0.0, 1.0], [1.0, float("nan")]))

  def test_the_messages_names(self):
    kinds, ends = custom.StopLineSP.MissKind.schema.enumerants, custom.StopLineSP.MissEnd.schema.enumerants
    self.assertEqual(kinds, {"none": W.NONE, "signalOff": W.SIGNAL_OFF, "signalOn": W.SIGNAL_ON})
    self.assertEqual(ends, {"none": W.END_NONE, "stop": W.END_STOP, "red": W.END_RED, "gone": W.END_GONE, "car": W.END_CAR,
                            "faster": W.END_FASTER, "off": W.END_LOST})

  def test_an_error_switches_it_off_and_nothing_else(self):
    said = []

    class Bad(W.SignWatch):
      def step(self, *a):
        raise ValueError("x")
    s = W.SafeWatch(report=said.append, make=Bad)
    for _ in range(3):
      s.step(1.0, 5.0, False, False, None, None, None, 0)
    self.assertEqual((s.fields()["missEnd"], said), (W.END_LOST, ["stop_line: sign watch off ValueError"]))


class Model:
  def __init__(self, score=5.0):
    self.score_, self.asked = score, []

  def score(self, y, cam, hom, distance):
    self.asked.append(distance)
    return self.score_


CAM = finder.Camera.from_sensor(1344, 760, 1141.5)


def roll(scores, model=None, start=24.0, v=6.0, n=70):
  """bands of the given finder scores (one per line, 6 m apart) while the car rolls up to them -> the program's fields per frame"""
  watch = line_track.LineWatch(model=model or Model())
  out, t = [], 0.0
  for i in range(n):
    t += DT
    s = v * DT * (i + 1)
    watch.advance(t, v)
    found = [(start + 6.0 * k - s, 30.0, sc, 0.1, 0.0) for k, sc in enumerate(scores) if finder.X_MIN < start + 6.0 * k - s]
    watch.read(found, np.zeros((760, 1344), np.uint8), CAM, 0.0, 0.03, 0.0, 1.22)
    out.append(watch.fields())
  return out


class TestAFaintLine(unittest.TestCase):
  def test_it_is_found_and_leaves_the_line_alone(self):
    out = roll([2.4])
    self.assertTrue(any(f["faintState"] == line_track.LINE and f["faintScore"] >= line_model.CUT for f in out))
    self.assertTrue(all(f["lineState"] == line_track.NONE and f["wouldStopIn"] == 0.0 for f in out))

  def test_a_line_that_is_seen_well_reads_as_it_did(self):
    for scores in ([4.0], [4.0, 2.3], [2.3, 4.0]):
      model = Model()
      new = roll(scores, model)
      alone = Model()
      old = roll([s for s in scores if s >= finder.SCORE_LOCK], alone, start=24.0 + 6.0 * (scores[0] < finder.SCORE_LOCK))
      for a, b in zip(new, old, strict=True):
        for k in ("lineState", "lineDistance", "lineSlant", "lineScore", "lineLooks", "wouldStopIn"):
          self.assertTrue(math.isclose(a[k], b[k], abs_tol=1e-9), (scores, k, a[k], b[k]))

  def test_one_look_a_frame_at_most(self):
    class Counting(Model):
      def score(self, *a):
        self.n = getattr(self, "n", 0) + 1
        return super().score(*a)
    m = Counting()
    watch, t = line_track.LineWatch(model=m), 0.0
    for i in range(60):
      t, before = t + DT, getattr(m, "n", 0)
      watch.advance(t, 6.0)
      d = 24.0 - 0.3 * (i + 1)
      watch.read([(x, 30.0, sc, 0.1, 0.0) for x, sc in ((d, 2.2), (d + 5.0, 4.0)) if x > finder.X_MIN], np.zeros((760, 1344), np.uint8), CAM, 0.0, 0.03, 0.0, 1.22)
      self.assertLessEqual(getattr(m, "n", 0) - before, 1)

  def test_it_takes_no_time_while_the_first_tracker_follows_anything(self):
    # a look makes the program wait before the next frame: with any band of the first tracker about, none is spent on a faint one
    for scores in ([4.0, 2.3], [2.3, 4.0], [4.0]):
      asked, alone = Model(), Model()
      roll(scores, asked)
      roll([x for x in scores if x >= finder.SCORE_LOCK], alone, start=24.0 + 6.0 * (scores[0] < finder.SCORE_LOCK))
      near = [d for d in asked.asked if d not in alone.asked]
      if scores == [2.3, 4.0]:
        self.assertTrue(all(d <= line_track.FAINT_LOOK_MAX_M for d in near), near)
      else:
        self.assertEqual(asked.asked, alone.asked, scores)
    far = Model()
    roll([2.4], far)
    self.assertTrue(far.asked and max(far.asked) <= line_track.FAINT_LOOK_MAX_M + 0.5, far.asked)

  def test_an_error_in_it_switches_off_only_itself(self):
    said = []
    watch, t = line_track.LineWatch(model=Model(), report=said.append), 0.0

    class Bad:
      def advance(self, *a):
        raise ValueError("x")
    watch._faint = Bad()
    for i in range(60):
      t += DT
      watch.advance(t, 6.0)
      d = 24.0 - 0.3 * (i + 1)
      watch.read([(d, 30.0, 4.0, 0.1, 0.0)] if d > finder.X_MIN else [], np.zeros((760, 1344), np.uint8), CAM, 0.0, 0.03, 0.0, 1.22)
      if i == 40:
        self.assertEqual((watch.fields()["lineState"], watch.fields()["faintState"]), (line_track.LINE, line_track.OFF))
    self.assertEqual(said, ["stop_line: faint lines off ValueError"])

  def test_a_faint_band_the_model_rejects_is_none(self):
    self.assertFalse(any(f["faintState"] in (line_track.LINE, line_track.DONE) for f in roll([2.4], Model(-3.0))))


if __name__ == "__main__":
  unittest.main()
