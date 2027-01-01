"""HL-FEAT(line-model): follows the finder's bands along the road, asks the model about each, and works out where the car would stop.

It writes into the finder's message. The stop sign feature, with its own switch on, brakes to the line's stop point (HL-FEAT(sign-line),
stop_assist/stop_sign.py), and so does a red-light stop with its own (HL-FEAT(light-line)); the rest is for the log. It answers one question, where, and never whether: whether to stop stays with the
car's camera and openpilot's plan.

- A band is tied to a road position (the car's speed is summed up between frames; the picture is PICTURE_AGE_S old when it is
  read, which is taken out). HELD = read in HOLD_N of the last HOLD_OF frames. Two held bands within ONE_LINE_M are one line that
  was read in two places: the one read last, so from nearest, stays, with the model's looks at that one alone.
- The model looks at a held band when it is first held and again each LOOK_EVERY_M nearer, one look per frame at most. The mean of its looks decides.
- The line is the NEAREST held band the model takes for one. A nearer one that shows up later replaces it, a farther one never does.
- From X_MIN in, the finder cannot see the road any more: the line is carried on by the car's speed.
- wouldStopIn is how far the car would still roll to stop with its first front corner GAP_M before the MIDDLE of the line (what the
  finder measures; the paint starts 0.15 to 0.3 m earlier). A slanted line is reached by one corner first.
- Standing keeps everything, however long: at a red light the reason to look ends as soon as the car stands. What was read is
  forgotten after FORGET_M of driving without looking.
- Once the front has gone over the line, nothing is the line for DONE_M: what follows is the junction (the far line of the
  crosswalk, the lane lines and the kerb of the cross street). The distances then go on for the line that was passed, so a stop
  too far forward can be read as well.

HL-FEAT(faint-line), LOGGED ONLY: a worn line reads below the finder's SCORE_LOCK and the model above never sees it (2026-12-28: 2 of 28
signs with paint, both read steadily at 2.0 to 3.0 all the way in). A second tracker follows every band the finder reports. A look
of the model costs time, and the program then waits longer before the next frame, so it asks only where the first tracker has
nothing: no band followed, none in this frame at its lock, and at most FAINT_LOOK_MAX_M ahead, where a line that reads well has been
found long since. Its answer has fields of its own (faint...), and an error in it switches off only itself.
"""
from collections import deque
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.stop_line import finder, line_model

NONE, UNSURE, LINE, DONE, OFF = 0, 1, 2, 3, 4      # the message's LineState

HOLD_N, HOLD_OF = 6, 10
FAINT_HOLD_N = 7                   # HL-FEAT(faint-line): a faint band has to be there a little more often
FAINT_LOOK_MAX_M = 14.0
SAME_M, SAME_REL = 0.5, 0.04       # a reading this near a band's road position belongs to it (the larger of the two; REL: of the distance)
LOOK_EVERY_M = 1.5
LOOK_MAX_M = 28.0                  # farther out a band is a few picture rows high; the training had none beyond
UNSURE_MIN = 0.0                   # a mean score from here to the model's CUT, or no look yet: unsure. Below: not a line
PICTURE_AGE_S = 0.057              # from the end of a frame to the pass that reads it (median 57 ms on five logged drives, 5 to 95 %: 56 to 64)
ONE_LINE_M = 0.8
OUT_OF_SIGHT_M = 0.5
FORGET_M = 15.0
BUMPER_M = 2.0                     # camera to front bumper. ASSUMED, not measured: with GAP_M it is the 2.3 m from the camera to the
                                   # middle of the line at which the owner's own full stops end (median of 32)
HALF_CAR_M = 0.93                  # half the car's width: where the front corners are
GAP_M = 0.3                        # stop this far before the middle of the line
DONE_M = 25.0
GONE_M = -3.0                      # a band this far behind the camera is forgotten
DT_MAX = 0.5                       # s: after a longer pause the road positions are worth nothing


class Track:
  def __init__(self, at: float, hold_n: int = HOLD_N):
    self.at = at                   # road position, m
    self.hold_n = hold_n
    self.reads: deque = deque(maxlen=7)
    self.slants: deque = deque(maxlen=9)
    self.seen: deque = deque(maxlen=HOLD_OF)
    self.read_at = 0.0             # the car's road position at the last reading
    self.held = False
    self.looks = 0
    self.total = 0.0
    self.looked_at = float("inf")  # distance of the last look

  def read(self, at: float, slant: float, s: float) -> None:
    self.reads.append(at)
    self.read_at = s
    self.slants.append(slant)
    self.seen.append(True)
    self.at = float(np.median(self.reads))
    self.held = self.held or sum(self.seen) >= self.hold_n

  @property
  def score(self) -> float:
    return self.total / self.looks if self.looks else 0.0

  @property
  def slant(self) -> float:
    return float(np.median(self.slants)) if self.slants else 0.0


class LineTracker:
  """the bookkeeping alone: no pictures, no messages. lock: the finder's score from which a band is followed."""

  def __init__(self, lock: float = finder.SCORE_LOCK, hold_n: int = HOLD_N):
    self.lock, self.hold_n = lock, hold_n
    self.reset()

  def reset(self) -> None:
    self.s = 0.0
    self._v = 0.0
    self._then = None
    self._looked_until = 0.0       # road position up to which there was a reason to look
    self.tracks: list[Track] = []
    self._line = None
    self._passed = None            # the line the front went over last
    self._done_until = -1.0

  def advance(self, now: float, v_ego: float, looking: bool = True) -> None:
    dt = now - self._then if self._then is not None else 0.0
    if dt < 0.0 or dt > DT_MAX:
      self.reset()
      dt = 0.0
    self._then, self._v = now, max(0.0, v_ego)
    self.s += self._v * dt
    if looking:
      self._looked_until = self.s
    elif self.s - self._looked_until > FORGET_M:
      self.tracks = []
    self.tracks = [t for t in self.tracks if t.at - self.s > GONE_M]
    self._choose()

  def read(self, bands) -> list[Track | None]:
    """one frame's bands, (distance, score, slant) nearest first -> the track of each, None for one below the lock"""
    out: list[Track | None] = []
    taken: set = set()
    for distance, score, slant in bands:
      if score < self.lock:
        out.append(None)
        continue
      at = self.s + distance - self._v * PICTURE_AGE_S
      free = [t for t in self.tracks if id(t) not in taken]
      track = min(free, key=lambda t: abs(t.at - at), default=None)
      if track is None or abs(track.at - at) > max(SAME_M, SAME_REL * distance):
        track = Track(at, self.hold_n)
        self.tracks.append(track)
      taken.add(id(track))
      track.read(at, slant, self.s)
      out.append(track)
    for t in self.tracks:
      if id(t) not in taken:
        t.seen.append(False)
    self.tracks = [t for t in self.tracks if t.held or any(t.seen)]
    out = self._one_line_once(out)
    self._choose()
    return out

  def _one_line_once(self, out):
    held = sorted((t for t in self.tracks if t.held), key=lambda t: t.at)
    for a, b in pairwise(held):
      if b.at - a.at > ONE_LINE_M or a.read_at == b.read_at:     # both in the last frame: two bands
        continue
      keep, drop = (a, b) if a.read_at > b.read_at else (b, a)
      if not keep.looks or drop.at - self.s < finder.X_MIN + OUT_OF_SIGHT_M:   # not looked at itself yet, or the other one may
        continue                                                               # only be too near to be read
      self.tracks = [t for t in self.tracks if t is not drop]
      out = [keep if t is drop else t for t in out]
      return self._one_line_once(out)
    return out

  def to_look(self, tracks, far: float = LOOK_MAX_M) -> int | None:
    """which of this frame's bands the model should look at: the nearest one that is due"""
    for i, t in enumerate(tracks):
      if t is not None and t.held and t.looked_at - (t.at - self.s) >= LOOK_EVERY_M and t.at - self.s <= far:
        return i
    return None

  def looked(self, track: Track, score: float) -> None:
    track.looks += 1
    track.total += score
    track.looked_at = track.at - self.s
    self._choose()

  def _choose(self) -> None:
    line = self._line
    if line is not None and line.at - self.s <= BUMPER_M - 0.5:       # the front is over it
      self._done_until, self._passed = self.s + DONE_M, line
      self._line = line = None
    if self.s < self._done_until:
      self._line = None
      return
    lines = [t for t in self.tracks if t.held and t.looks and t.score >= line_model.CUT and t.at - self.s > BUMPER_M - 0.5]
    self._line = min(lines, key=lambda t: t.at, default=None)

  def result(self) -> dict:
    done = self.s < self._done_until
    t = self._passed if done else self._line
    if t is not None:
      distance = t.at - self.s
      return {"lineState": DONE if done else LINE, "lineDistance": distance, "lineSlant": t.slant, "lineScore": t.score, "lineLooks": min(t.looks, 255),
              "wouldStopIn": distance - abs(t.slant) * HALF_CAR_M - BUMPER_M - GAP_M}
    state = NONE
    if any(t.held and t.at - self.s > BUMPER_M and (not t.looks or t.score >= UNSURE_MIN) for t in self.tracks):
      state = UNSURE
    return dict(NOTHING, lineState=state)


NOTHING = {"lineState": NONE, "lineDistance": 0.0, "lineSlant": 0.0, "lineScore": 0.0, "lineLooks": 0, "wouldStopIn": 0.0}


class LineWatch:
  """model and tracker for stop_lined. It never raises: anything that goes wrong switches this part off until the next start
  (lineState off, the reason named once in the log) and leaves the finder's own readings as they are."""

  def __init__(self, model=None, load=line_model.LineModel, report=None):
    self._tracker = LineTracker()
    self._faint: LineTracker | None = LineTracker(finder.SCORE_MIN, FAINT_HOLD_N)   # HL-FEAT(faint-line); None: failed, off
    self._report = report
    self.version = 0
    self._model = None
    self.off = False
    try:
      self._model = model if model is not None else load()
      self.version = line_model.VERSION
    except Exception as e:
      self._fail(e)

  def _fail(self, e: Exception) -> None:
    self.off, self.version = True, 0
    if self._report is not None:
      self._report(f"stop_line: line model off {type(e).__name__}")

  def advance(self, now: float, v_ego: float, looking: bool = True) -> None:
    if self.off:
      return
    try:
      self._tracker.advance(now, v_ego if v_ego == v_ego else 0.0, looking)
    except Exception as e:
      self._fail(e)
      return
    if self._faint is not None:
      try:
        self._faint.advance(now, v_ego if v_ego == v_ego else 0.0, looking)
      except Exception as e:
        self._fail_faint(e)

  def _fail_faint(self, e: Exception) -> None:
    self._faint = None
    if self._report is not None:
      self._report(f"stop_line: faint lines off {type(e).__name__}")

  def read(self, found, y_plane, cam, roll: float, pitch: float, yaw: float, height: float) -> dict[int, float]:
    """one frame's bands (finder.find's rows) -> the model's score of the one it looked at, by row"""
    if self.off:
      return {}
    try:
      bands = [(float(b[0]), float(b[2]), float(b[4])) for b in found]
      tracks = self._tracker.read(bands)
      i = self._tracker.to_look(tracks)
      if i is not None:
        score = self._look(found[i], y_plane, cam, roll, pitch, yaw, height)
        self._tracker.looked(tracks[i], score)
    except Exception as e:
      self._fail(e)
      return {}
    if self._faint is not None:                  # HL-FEAT(faint-line)
      try:
        faint = self._faint.read(bands)
        if not self._tracker.tracks and self._tracker.result()["lineState"] == NONE:
          k = self._faint.to_look(faint, FAINT_LOOK_MAX_M)
          if k is not None:
            self._faint.looked(faint[k], self._look(found[k], y_plane, cam, roll, pitch, yaw, height))
      except Exception as e:
        self._fail_faint(e)
    return {i: score} if i is not None else {}

  def _look(self, band, y_plane, cam, roll: float, pitch: float, yaw: float, height: float) -> float:
    score = self._model.score(y_plane, cam, finder.homography(cam, roll, pitch, yaw, height), float(band[0]))
    if not np.isfinite(score):
      raise ValueError("score")
    return score

  def fields(self) -> dict:
    if self.off:
      return dict(NOTHING, lineState=OFF, modelVersion=0, faintState=OFF, faintDistance=0.0, faintScore=0.0, faintLooks=0)
    faint = self._faint.result() if self._faint is not None else dict(NOTHING, lineState=OFF)
    return dict(self._tracker.result(), modelVersion=self.version, faintState=faint["lineState"], faintDistance=faint["lineDistance"],
                faintScore=faint["lineScore"], faintLooks=faint["lineLooks"])
