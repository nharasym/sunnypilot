"""HL-FEAT(sign-watch): stop signs the car's camera does not report. LOGGED ONLY.

In low sun, and now and then for no visible reason, the camera reports no sign where there is one. The driving model often plans
to slow almost to a stop there all the same, and the painted line is there to be seen. This works out where a stop for such a sign
would have begun, whether it would have let go again, and how far it had to go. Nothing reads the result: it goes into the
finder's message, so that drives can be judged against their video before anything acts on it.

Two kinds, both only while the camera has reported nothing for CAM_QUIET_S:
- SIGNAL_OFF: no turn signal, and for CONFIRM passes the plan shows a crawl (CRAWL_MIN to CRAWL_V) within PLAN_FAR_M. A plan
  that goes all the way down to a stop is a red light or a car, not a sign;
- SIGNAL_ON: such a crawl was planned within the last BEFORE_M, then the turn signal came on (the plan is the turn's from there).
Both need a line the trained model stands behind, near the planned point when there is one, no car short of it, and a stop
that needs no more than NEED_MAX.

It lets go when the plan goes all the way to a stop (a red light), when the plan's crawl is gone (a green light, nothing there), when
a car takes the place, or when the car speeds up. Inside COMMIT_M, or below COMMIT_V, it counts as a stop. The rules and
numbers are those of the count of 2026-12-27 over 93 drives, with the trained model's line in place of the finder's bands.
"""
from dataclasses import dataclass

NONE, SIGNAL_OFF, SIGNAL_ON = 0, 1, 2                                                             # the message's MissKind
END_NONE, END_STOP, END_RED, END_GONE, END_CAR, END_FASTER, END_LOST = 0, 1, 2, 3, 4, 5, 6        # the message's MissEnd

V_MIN, V_MAX = 4.47, 20.0          # m/s, the speed it may begin at
CRAWL_MIN, CRAWL_V = 0.5, 2.0      # m/s, the plan's slowest point at a sign
PLAN_FAR_M = 60.0
TURN_V = 4.5                       # with the signal on the plan's slowest point is the turn's: at most this
CONFIRM = 10                       # passes in a row (20 a second)
FULL_N = 5                         # passes with a planned full stop: a red light
GONE_V, GONE_N = 2.6, 8            # the crawl is gone: the slowest point is faster than this (or there is none), this many passes
CAM_QUIET_S = 2.6
BEFORE_M = 60.0
NEAR_M = 8.0                       # the line's stop point and the plan's slowest point
NEED_MAX = 2.0                     # m/s2
CAR_M = 3.0                        # a car nearer than the line plus this has the place ...
CAR_LEAVING_V = 2.0                # ... unless it pulls away by this much
COMMIT_M, COMMIT_V = 6.0, 2.5
FASTER_V = 2.0
QUIET_AFTER_S = 3.0                # after one has ended
PAST_M = -15.0
TOO_LONG_S = 25.0
LOOKS_MIN = 2
DT_MAX = 0.5


@dataclass
class Plan:
  """the driving model's plan in one frame: its slowest point"""
  v: float
  x: float
  first: bool                      # it is the plan's first point: the car's own speed, no slowing planned


def plan_of(x, v) -> Plan | None:
  n = min(len(x), len(v))
  if n < 2:
    return None
  speeds = [float(v[k]) for k in range(n)]
  if not all(s == s and abs(s) != float("inf") for s in speeds):
    return None
  i = min(range(n), key=speeds.__getitem__)
  return Plan(speeds[i], float(x[i]), i < 1)


class SignWatch:
  def __init__(self):
    self.count = 0                 # since the program started
    self._reset()

  def _reset(self) -> None:
    self.kind, self.end, self.need = NONE, END_NONE, 0.0
    self._then = None
    self._s = 0.0
    self._cam_at = -1e9
    self._quiet_until = -1e9
    self._crawl = self._full = self._gone = 0
    self._before = None            # road position where a crawl was last planned, signal off
    self._at = None                # road position of the running one's stop point
    self._t0 = self._v0 = 0.0
    self._signal = False

  def _blocked(self, car, to_go: float, v: float) -> bool:
    return car is not None and car[0] < to_go + CAR_M and not car[1] > v + CAR_LEAVING_V

  def step(self, now: float, v: float, camera: bool, signal: bool, plan: Plan | None, car, line_in: float | None, looks: int) -> None:
    """car: (distance, speed) of the car ahead or None; line_in: m still to roll to stop at the line, None without one"""
    dt = now - self._then if self._then is not None else 0.0
    if not (0.0 <= dt <= DT_MAX) or not v == v:
      count = self.count
      self._reset()
      self.count, self._then = count, now
      return
    self._then = now
    self._s += max(0.0, v) * dt
    if camera:
      self._cam_at = now
    first = plan is None or plan.first
    planned = plan.x if not first and plan.v <= CRAWL_V and 0.0 < plan.x <= PLAN_FAR_M else None
    self._full = self._full + 1 if not first and plan.v < CRAWL_MIN else 0
    self._gone = self._gone + 1 if first or plan.v > GONE_V or plan.x > PLAN_FAR_M else 0
    if self._full >= FULL_N or (self._before is not None and self._s - self._before > BEFORE_M):
      self._before = None
    if self.kind != NONE:
      self._follow(now, v, signal, car, line_in)
      return
    if now < self._quiet_until or not v <= V_MAX:
      self._crawl = 0
      return
    quiet = now - self._cam_at > CAM_QUIET_S
    crawling = planned is not None and plan.v >= CRAWL_MIN and not signal and quiet
    self._crawl = self._crawl + 1 if crawling else 0
    if self._crawl >= CONFIRM:
      self._before = self._s
    kind = NONE
    if self._crawl >= CONFIRM:
      kind = SIGNAL_OFF
    elif signal and quiet and self._before is not None and not first and plan.v <= TURN_V:
      kind = SIGNAL_ON
    if kind == NONE or line_in is None or looks < LOOKS_MIN or v < V_MIN or line_in < 1.0:
      return
    if kind == SIGNAL_OFF and abs(line_in - planned) > NEAR_M:
      return
    need = v * v / (2.0 * line_in)
    if need > NEED_MAX or self._blocked(car, line_in, v):
      return
    self.kind, self.end, self.need = kind, END_NONE, need
    self.count += 1
    self._at, self._t0, self._v0, self._signal = self._s + line_in, now, v, signal

  def _follow(self, now: float, v: float, signal: bool, car, line_in: float | None) -> None:
    if line_in is not None and self.end == END_NONE and abs(self._s + line_in - self._at) <= NEAR_M:
      self._at = self._s + line_in
    to_go = self._at - self._s
    self._signal = self._signal or signal
    if self.end == END_NONE:
      if to_go <= COMMIT_M or v < COMMIT_V:
        self.end = END_STOP
      elif self.kind == SIGNAL_OFF and self._full >= FULL_N and not signal:
        self.end = END_RED
      elif self.kind == SIGNAL_OFF and not self._signal and self._gone >= GONE_N:
        self.end = END_GONE
      elif self._blocked(car, to_go, v):
        self.end = END_CAR
      elif v > self._v0 + FASTER_V:
        self.end = END_FASTER
    if to_go < PAST_M or now - self._t0 > TOO_LONG_S or (self.end not in (END_NONE, END_STOP)):
      self._quiet_until = now + QUIET_AFTER_S
      self.kind, self._at, self._crawl, self._before = NONE, None, 0, None

  def fields(self) -> dict:
    """missEnd stays readable after the last one ended (kind none) until the next begins"""
    return {"missKind": self.kind, "missEnd": self.end, "missCount": min(self.count, 65535), "missNeed": self.need,
            "missStopIn": self._at - self._s if self.kind != NONE else 0.0}


class SafeWatch:
  """SignWatch for the program: never raises. An error switches it off until the next start, named once in the log."""

  def __init__(self, report=None, make=SignWatch):
    self._report, self._watch = report, None
    try:
      self._watch = make()
    except Exception as e:
      self._fail(e)

  def _fail(self, e: Exception) -> None:
    self._watch = None
    if self._report is not None:
      self._report(f"stop_line: sign watch off {type(e).__name__}")

  def step(self, *args) -> None:
    if self._watch is not None:
      try:
        self._watch.step(*args)
      except Exception as e:
        self._fail(e)

  def fields(self) -> dict:
    if self._watch is not None:
      try:
        return self._watch.fields()
      except Exception as e:
        self._fail(e)
    return {"missKind": NONE, "missEnd": END_LOST, "missCount": 0, "missNeed": 0.0, "missStopIn": 0.0}
