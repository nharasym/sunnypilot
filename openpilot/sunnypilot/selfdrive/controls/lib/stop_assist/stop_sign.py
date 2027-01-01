"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(stop-sign): "Stop Sign: Full Stop".

The owner's rule: brake for a stop sign only when the car's own camera AND the comma agree. The camera side is the
Toyota camera's sign report (carStateSP.stopSignCam: 0x36D byte 3 == 0x71, under 2.5 s old). The comma has no stop-sign
detector, so its side is its plan: the slowest planned point is at SIGN_STOP_V or less within SIGN_MAX_STOP_DIST (at
stop signs the model plans a roll of about 2 m/s, never a stop). When both hold in every model frame for SIGN_CONFIRM_S
the car brakes to a full stop SIGN_OFFSET_M before that point and holds it until the accelerator. It never sets off by
itself: the model's go is ignored (at a stop sign it asks to go almost at once).

It is a second Stop Assist: the same extra planner candidate (it can only add braking or hold a stop), the same stop
point tracker, braking law, ramp-out and fault handling, inherited from StopAssist. What differs:
  arm      camera AND plan, continuous; no "model already braking" test; fixed offset; need at most SIGN_MAX_NEED
  approach also ends (ramps out) when the camera has been silent SIGN_CAM_LOST_S with more than FREEZE_M to go
  final    committed: inside FREEZE_M / below FREEZE_V the stop is finished whatever the plan or the camera then say
           (the plan is the car's own speed down there). Only the accelerator, the brake or a disengage end it at
           once; the setting going off eases it out; a model gap longer than SIGN_FINAL_GAP_MAX_S ends it. A shorter
           gap, a big/small model switch and a planner frame without the model candidate do not
  hold     until the accelerator; a model gap, a model switch or a planner without the model candidate keep it; the
           setting going off keeps it too (a settings change never releases a stopped car)
FINAL and HOLD never go through StopAssist's guards (_committed): the driver's pedals are read first, always.
Stop Assist itself is untouched and independent; with both on the planner takes the firmer request.

The stop after a car ahead left (its own switch, ToyotaStopSignStopQueue). Stopped behind a car at a camera-confirmed
sign, the plan gives no stop point once that car leaves (below ~3 m/s it is the car's own speed). So the line is
taken to be where the car ahead's front bumper stood: its radar distance while both stood + SIGN_Q_LEAD_LEN, less the
offset. From there the entry is a speed envelope (creep at most SIGN_Q_V_MAX, down to 0 at the target) and then the
same hold. If the car ahead stops again close by, it only moved up a place: the episode ends and the follow planner
has the car, as stock. The same stop is taken when we were still rolling up (below SIGN_Q_ROLL_V) as that car, which
had stood, left: its spot is remembered in road coordinates, and it has left once it has not stood for SIGN_Q_LEFT_S.
A car that never stood gives no spot and no stop. Samples taken while rolling up also count for the standing start
(before, only those taken at a standstill did). One stop per sign: once the car has moved off from a standstill with
the camera's report up (its own stop, the driver's, a hold) no rolling start is taken until that report has dropped
or the car is SIGN_GO_CAM_PAST_M on. HERE THE COMMA DOES NOT AGREE WITH ANYTHING: this part acts on the camera and the radar alone.
Evidence is 6 logged cases with the true stop 1.5-7.5 m beyond the lead's rear bumper, so expect errors of a car's
half-length either way.

The turn mode (its own switch, ToyotaStopSignStopTurn). Below its speed a turn signal gives the model a turn
(modelDataV2SP.laneTurnDirection), and from that frame the plan is the turn's: its slowest point is the turn speed, the
comma side goes false and stays false, and the model's action says nothing about the sign. So an approach that was
armed (camera AND plan, as always) is carried through it: on a turn-mode frame without our stop the dropout clock does
not run, the green rule is not read and the law is not clamped to the model's action. The target stays the last one
seen, pulled back once by SIGN_TURN_PULLBACK of the distance to go (a stop point seen from far sits nearer in the end).
What still ends it: the camera silent SIGN_CAM_LOST_S with more than FREEZE_M to go, a car ahead taking the stop, the
pedals, a disengage, the setting, a model gap, and the car having turned SIGN_TURN_YAW_MAX since the turn mode began
(at a sign the stop comes before the turn: a car that has turned went somewhere short of it). When the turn mode ends
before the stop the dropout clock starts from that frame. Arming is unchanged (camera AND plan): with the turn mode
already on the plan rarely shows a stop, so such a sign is rarely taken; when it does arm, it is carried like any other.

The painted line (its own switch, ToyotaStopSignStopLine; HL-FEAT(sign-line)). The stop line finder (stop_line/, its own
program) says how far the car would still roll to stop just before the painted line (stopLineSP). The line decides WHERE the
law brakes to, never WHETHER there is a stop: the plan's target is tracked as always, and arming, the car ahead, the camera and
plan rules, FINAL and the hold are all judged against that one. The line only gives the law another point (_line_at,
_law_target). Usable: fresh, taken for a line by the trained model in at least SIGN_LINE_LOOKS_MIN looks, its stop point within
SIGN_LINE_FAR_M ahead and within SIGN_LINE_NEAR_M of the plan's, for SIGN_LINE_FRAMES frames in a row. The point then goes to it:
toward the car at once but never into a stop that needs more than SIGN_LINE_NEED, away from the car slowly. In every frame of the
approach it stays within SIGN_LINE_NEAR_M before and SIGN_LINE_FWD_M beyond the plan's target of that frame (without the turn
mode's pull-back, a guess the line does not need). If the line is lost the point stays. FINAL freezes it with the tracker. The
setting ToyotaStopSignStopLineFt, taken at arm, is how far before the line the front bumper stops (the bumper is taken to be
2.0 m ahead of the camera: an assumption, so the setting is also how that is corrected). The stop after a car ahead left does
not use it.

One stop per sign (HL-FIX(sign-rearm)). Where a HOLD ended, or the driver ended FINAL, is kept, and the sign is not armed again
while the camera's report is still that sign's: the report that was up then, until it drops or the car is SIGN_SAME_END_M on. A
report that begins after the car has moved off is another sign (the camera side is held 2.5 s, so a drop is no flicker).

Go after the accelerator (go(), no switch of its own). The hold ends on the accelerator, but stopped at the sign the
model keeps asking to stop, so the planner would brake again the moment the foot lifts. The accelerator pressed at a
standstill at a sign is the driver's go: until the car has rolled SIGN_GO_TRAVEL_M and reached SIGN_GO_V the model's
entry in the planner's list loses its stop flag and is raised to at least SIGN_GO_ACCEL, at once. "At a sign" is one of two
things, nothing else: the accelerator ended this feature's HOLD and the car is still within SIGN_GO_HELD_M of that spot
(no brake and no disengage since), or the camera reports the sign right now with no car standing close ahead (that
one is the queue's or the follow planner's). The lead and cruise entries and every Stop Assist entry are untouched, so
a car ahead still limits it. The brake, a disengage or the model braking harder than SIGN_GO_MODEL_BRAKE end it at
once; SIGN_GO_MAX_S after the foot lifted it is given up, and SIGN_GO_END_M of travel end it whatever the speed. While
the foot is down only stop flags are cleared, no accel is raised. The foot must lift onto a plan with no stop flag
that asks the go accel in its first frame (a stop flag there is longcontrol's stopping state, and a request below the
hybrid's creep is held by its PCM with the brake). So while the planner is in reset (the driver has the speed: its
cruise entry is then only the car's own accel, ~0 standing, a stop flag by the planner's rule) the cruise entry loses
its stop flag too, and go_cruise() starts the cruise law's next frame from the go accel, not from that ~0. Never
under forceDecel. A go
taken on the camera alone leaves the state machine alone: it only blocks arming for SIGN_GO_ARM_BLOCK_M of travel, so
the sign at the line is not taken again but one still ahead is. A go that ends by travel while its floor is still
above the entry's own accel eases out at SIGN_GO_FADE_JERK down to that accel, never below 0 (no step up, and it
holds off no braking); every other end is at once. The camera goes on reporting a sign for some seconds after the car
left it, so after a go ended by travel the camera alone starts no new one while a car is ahead within
SIGN_GO_PAST_LEAD_M, until that report has dropped once or the car is SIGN_GO_CAM_PAST_M on (with nobody ahead a
second press is the driver who crept up to see: a go). An error in it turns the feature off (fault).

Contract as StopAssist: update(sm, candidates) -> [] or [(float accel, SOURCE_E2E, bool should_stop)], fill(struct)
writes LongitudinalPlanSP.stopSign; neither raises; switch off and nothing kept = reads nothing.
"""
import math

from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_assist import (
  SOURCE_E2E, Reason as _Reason, State as _State, StopAssist, _clip, _ns,
)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import (
  blocking_lead, median, onset_stop_distance, points_agree, required_decel,
)


# the stock planner's cruise source as a plain int (as SOURCE_E2E: never long_mpc's enum object)
SOURCE_CRUISE = int(log.LongitudinalPlan.LongitudinalPlanSource.cruise)


# stopLineSP.lineState: the trained model takes a band for a painted line (pinned by test_sign_line)
LINE_STATE_LINE = 2


class State(_State):
  """Plain ints equal to custom.LongitudinalPlanSP.StopSign.State (pinned by test_stop_sign)."""
  QUEUE = 9


class Reason(_Reason):
  """Plain ints equal to custom.LongitudinalPlanSP.StopSign.Reason (pinned by test_stop_sign)."""
  CAMERA_LOST = 14
  QUEUE_TIMEOUT = 15
  QUEUE_STOPPED = 16
  TURNED = 17


def sign_planned_stop(x, v) -> float | None:
  """Distance (m) to the plan's slowest point if the comma side holds in this frame, else None: that point is at
  SIGN_STOP_V or less, is not the first point (the plan starts at the car's own speed) and lies within
  (0, SIGN_MAX_STOP_DIST]. A plan with a non-finite speed has none."""
  n = min(len(x), len(v))
  if n < 2:
    return None
  speeds = [float(v[k]) for k in range(n)]
  if not all(math.isfinite(s) for s in speeds):
    return None
  i = min(range(n), key=speeds.__getitem__)
  if i < 1 or not speeds[i] <= C.SIGN_STOP_V:
    return None
  d = float(x[i])
  if not (math.isfinite(d) and 0.0 < d <= C.SIGN_MAX_STOP_DIST):
    return None
  return d


def line_gap_m_from_ft(raw) -> float:
  """ToyotaStopSignStopLineFt as metres, clamped to its range; unreadable -> the default."""
  try:
    ft = float(raw)
  except (TypeError, ValueError):
    ft = float(C.SIGN_LINE_FT_DEFAULT)
  if not math.isfinite(ft):
    ft = float(C.SIGN_LINE_FT_DEFAULT)
  return min(max(ft, float(C.SIGN_LINE_FT_MIN)), float(C.SIGN_LINE_FT_MAX)) * C.FT_TO_M


def line_remaining(sm, t: int, v: float, gap_m: float) -> float | None:
  """How far ahead the car's stop point is by the painted line (m), or None: no line the trained model stands behind, an
  old message, a read error, a number that is not one, or too far out to be measured well. Two readers: HL-FEAT(sign-line) here and
  HL-FEAT(light-line) in light_line.py."""
  try:
    age_ns = t - int(sm.logMonoTime['stopLineSP'])
    if int(sm.logMonoTime['stopLineSP']) <= 0 or abs(age_ns) > _ns(C.SIGN_LINE_AGE_S):
      return None
    sl = sm['stopLineSP']
    state = sl.lineState
    if int(getattr(state, 'raw', state)) != LINE_STATE_LINE or int(sl.lineLooks) < C.SIGN_LINE_LOOKS_MIN:
      return None
    rem = float(sl.wouldStopIn) + C.SIGN_LINE_GAP_M - gap_m - v * max(age_ns, 0) / 1e9
    return rem + C.SIGN_LINE_REST_M if math.isfinite(rem) and rem <= C.SIGN_LINE_FAR_M else None
  except Exception:
    return None


class StopSign(StopAssist):
  def __init__(self, CP, events_sp, params=None):
    super().__init__(CP, events_sp, params)
    self._offset_setting_m = C.SIGN_OFFSET_M
    self._offset_m = C.SIGN_OFFSET_M
    self._set_rules(False)
    self._queue_on = False
    self._cam = False
    self._cam_t = 0            # last frame the camera side was true (approach, queue)
    # the stop after a car ahead left
    self._q_d: list[float] = []
    self._q_t_lead = 0
    self._q_cam_t: int | None = None
    self._q_t0 = 0
    self._q_requeue_t0: int | None = None
    self._q_episode = False
    self._q_moving = False             # the last IDLE frame was not a standstill
    self._q_v_cap = C.SIGN_Q_V_MAX     # the creep's speed cap: SIGN_Q_V_MAX, or the speed we rolled at when it began
    self._q_hold_left_s: float | None = None   # odometer where the last HOLD ended: no rolling start for that sign again
    self._stock_min = 0.0              # the planner's output without us, this frame
    # the turn mode
    self._turn_on = False              # the ToyotaStopSignStopTurn setting
    self._turn = False                 # the setting is on and the model was given a turn this frame
    self._turn_kept = False            # this frame's approach was kept by the turn-mode rule
    self._turn_pulled = False          # this episode's target was pulled back already
    self._turn_yaw = 0.0               # heading change over this episode's kept frames, rad
    self._yaw_rate = 0.0               # this frame's, from the speed and controlsd's curvature
    self._still_prev = False           # the last frame was a standstill
    # the painted line
    self._line_on = False              # the ToyotaStopSignStopLine setting
    self._line_gap_set_m = C.SIGN_LINE_FT_DEFAULT * C.FT_TO_M   # the setting as last read ...
    self._line_gap_m = self._line_gap_set_m                    # ... and as this episode took it
    self._line_rem: float | None = None   # this frame's stop point from the line, m ahead (None: no usable line)
    self._line_n = 0                   # frames in a row with one that fits the plan's point
    self._line_at: float | None = None # where the law brakes to by the line (road coordinates; None: not taken in this episode)
    self._turn_pull_m = 0.0            # how far this episode's target was pulled back in the turn mode
    self._aiming = False               # this frame's law belongs to an approach: the line may move its point
    # one stop per sign
    self._taken_s: float | None = None    # odometer where the last HOLD ended, or the driver ended FINAL
    self._cam_up_s = 0.0               # odometer where the camera's present report began
    # go after the accelerator
    self._f = None             # this frame's inputs (None: nothing was read)
    self._go_on = False
    self._go_held_s: float | None = None   # odometer where the accelerator ended a HOLD (None: not, or cancelled since)
    self._go_s0 = 0.0
    self._go_arm_block_s: float | None = None   # no arming before this odometer (a go taken on the camera alone)
    self._go_a = -math.inf                      # the floor of the last frame of the go
    self._go_fade: float | None = None          # the floor while a go that ended by travel eases out
    self._go_done_s: float | None = None        # odometer where the last go ended by travel (the car left that sign)
    self._go_t_rel: int | None = None   # when the foot lifted (None while it is down)
    self._go_out = False       # the model's entry was changed this frame
    self._go_seed = False      # this frame the planner was in reset during a go: go_cruise() gives the go accel

  # ---------------------------------------------------------------- settings, inputs

  def _read_settings(self) -> None:
    if self.params is None:
      self.params = Params()
    self._setting_on = bool(self.params.get_bool("ToyotaStopSignStop"))
    self._queue_on = self._setting_on and bool(self.params.get_bool("ToyotaStopSignStopQueue"))
    self._turn_on = self._setting_on and bool(self.params.get_bool("ToyotaStopSignStopTurn"))
    self._line_on = self._setting_on and bool(self.params.get_bool("ToyotaStopSignStopLine"))
    if self._line_on:
      self._line_gap_set_m = line_gap_m_from_ft(self.params.get("ToyotaStopSignStopLineFt", return_default=True))
    self._offset_setting_m = C.SIGN_OFFSET_M

  def _set_rules(self, more: bool) -> None:
    """Fixed rules (the ones the replay used): a through-going lead does not block, SIGN_MAX_NEED, SIGN_NEW_STOP_M."""
    self._lead_through = True
    self._arm_need = C.SIGN_MAX_NEED
    self._new_stop_m = C.SIGN_NEW_STOP_M

  def _off(self) -> list:
    self._cam = False
    self._turn = False
    self._turn_kept = False
    self._line_rem = None
    self._taken_s = None
    self._q_reset()
    return super()._off()

  def _step(self, sm, candidates) -> list:
    self._f = None
    return super()._step(sm, candidates)

  def _read_frame(self, sm):
    t_last = self._t_last_stop
    f = super()._read_frame(sm)
    # the comma side of this frame replaces Stop Assist's planned stop (plan minimum below 1 m/s)
    md = sm['modelV2']
    self._t_last_stop = t_last
    f.d_raw = sign_planned_stop(md.position.x, md.velocity.x)
    f.s_raw = None
    if f.d_raw is not None:
      age = _clip((f.t - int(md.timestampEof)) / 1e9, 0.0, C.EOF_AGE_MAX_S)
      s_raw = f.s - f.v * age + f.d_raw
      if math.isfinite(s_raw):
        f.s_raw = s_raw
        self._t_last_stop = f.t
      else:
        f.d_raw = None
    self._plan_stop_m = f.d_raw if f.d_raw is not None else -1.0
    cam_prev, self._cam = self._cam, self._read_camera(sm, f.t)
    if self._cam and not cam_prev:
      self._cam_up_s = f.s
    self._line_rem = self._read_line(sm, f.t, f.v) if self._line_on else None
    self._turn = self._turn_on and self._read_turn(sm, f.t)
    self._turn_kept = False
    try:
      curv = float(sm['controlsState'].curvature)
    except Exception:
      curv = 0.0
    self._yaw_rate = f.v * curv if math.isfinite(curv) and math.isfinite(f.v) else 0.0
    # one stop per sign for the rolling queue start: the car moves off from a standstill with the camera's report up
    # and nobody standing close ahead (its own stop at the sign, whoever made it)
    if self._still_prev and not f.standstill and self._cam and not self._lead_stands(f):
      self._q_hold_left_s = f.s
    self._still_prev = bool(f.standstill)
    # FINAL rides through a short model gap: the base odometer skips a gap, so advance it by the speed now (the car is
    # braking: this overstates the travel, which stops the car earlier, never later)
    if (self._state == State.FINAL and f.gap and f.dt is not None and 0.0 < f.dt <= C.SIGN_FINAL_GAP_MAX_S and
        math.isfinite(f.v)):
      self._s += max(f.v, 0.0) * f.dt
      f.s = self._s
    self._f = f
    return f

  @staticmethod
  def _read_camera(sm, t: int) -> bool:
    """The camera side: carStateSP.stopSignCam from a message no older than SIGN_CAM_AGE_S. Anything else (no message,
    an old one, a read error) is no sign."""
    try:
      t_cs = int(sm.logMonoTime['carStateSP'])
      return t_cs > 0 and abs(t - t_cs) <= _ns(C.SIGN_CAM_AGE_S) and bool(sm['carStateSP'].stopSignCam)
    except Exception:
      return False

  @staticmethod
  def _read_turn(sm, t: int) -> bool:
    """The turn mode: the model was given a turn (modelDataV2SP.laneTurnDirection is not none: a turn signal below the
    lane turn speed; modeld sends it after each model frame, so it is this frame's or the one before), from a message
    no older than SIGN_TURN_AGE_S.
    Anything else (no message, an old one, a read error) is no turn mode: the approach then runs as without the switch."""
    try:
      t_md = int(sm.logMonoTime['modelDataV2SP'])
      if not (t_md > 0 and abs(t - t_md) <= _ns(C.SIGN_TURN_AGE_S)):
        return False
      d = sm['modelDataV2SP'].laneTurnDirection
      return int(getattr(d, 'raw', d)) != 0
    except Exception:
      return False

  def _read_line(self, sm, t: int, v: float) -> float | None:
    return line_remaining(sm, t, v, self._line_gap_m)

  # ---------------------------------------------------------------- planner interface

  def fill(self, ss) -> None:
    try:
      out = self._out[0] if self._out else None
      ss.state = int(State.FAULTED if self._faulted else self._state)
      ss.enabled = bool(self._setting_on)
      ss.active = out is not None
      ss.camera = bool(self._cam)
      ss.planStopM = float(self._plan_stop_m)
      ss.remainingM = float(self._remaining)
      ss.aCandidate = float(out[0]) if out is not None else 0.0
      ss.aNeed = float(self._a_need)
      ss.shouldStop = bool(out[2]) if out is not None else False
      ss.holdS = float(self._hold_s)
      ss.reason = int(self._reason)
      ss.queue = bool(self._q_episode)
      ss.queueEnabled = bool(self._queue_on)
      ss.go = bool(self._go_out)
      ss.turnKept = bool(self._turn_kept and not self._faulted)
      ss.turnEnabled = bool(self._turn_on)
      ss.lineEnabled = bool(self._line_on)
      ss.lineUsed = bool(self._line_at is not None and not self._faulted)
      ss.lineM = float(self._line_rem) if self._line_rem is not None else 0.0
    except Exception:
      self._fault("fill")
      try:
        ss.state = int(State.FAULTED)
      except Exception:
        pass

  def go(self, candidates, reset: bool = False) -> list:
    """After update(), on the planner's full list: the list itself, or a copy whose model entry (index 2, source e2e:
    the stock planner's order) is raised to the go accel, with its stop flag cleared while the go runs (kept while it
    eases out). reset: the planner is in reset this frame (the driver has the speed); then, while the go runs, the
    cruise entry (index 1) loses its stop flag too, its accel untouched. Never raises."""
    try:
      self._go_out = False
      self._go_seed = False
      f, self._f = self._f, None
      if f is None or self._faulted or not self._setting_on:
        self._go_clear()
        return candidates
      has_model = len(candidates) >= 3 and candidates[2][1] == SOURCE_E2E
      a = float(candidates[2][0]) if has_model else f.a_model   # the entry itself: the model's action + curve offset + boost
      step = self._go_step(f, a)
      if step is None or not has_model:
        return candidates
      a_go, clear = step
      out = list(candidates)
      # a NaN accel stays NaN (never selected, as stock): only an accel that is below the floor is replaced
      out[2] = (a_go if a < a_go else a, SOURCE_E2E, False if clear else bool(candidates[2][2]))
      if clear and reset and not f.force_decel and candidates[1][1] == SOURCE_CRUISE:
        out[1] = (candidates[1][0], candidates[1][1], False)  # in reset this entry is the car's own accel, not a request
        self._go_seed = True
      self._go_out = True
      return out
    except Exception:
      self._go_clear()
      self._go_out = False
      self._go_seed = False
      try:
        self._fault("go")
      except Exception:
        pass
      return candidates

  def go_cruise(self, a_cruise):
    """After go(): the accel the planner's cruise law starts its next frame from. Its own value, or SIGN_GO_ACCEL when
    that is higher and this frame was a reset frame of a go: the law then starts at the go accel when the foot lifts
    instead of climbing from the standing car's ~0 (it still goes below at once when the set speed asks for less: its
    lower bound is untouched). This frame's list was built before, so nothing in this frame's plan changes; only the
    passAccel telemetry, which reads the planner's a_cruise after the update, logs the start value as cruiseRequest on
    those frames (standing at a sign, the driver's foot down). Never raises."""
    try:
      if self._go_seed and a_cruise < C.SIGN_GO_ACCEL:
        return C.SIGN_GO_ACCEL
    except Exception:
      pass
    return a_cruise

  def _go_clear(self) -> None:
    self._go_on = False
    self._go_held_s = None
    self._go_fade = None

  def _go_step(self, f, a_entry: float) -> tuple[float, bool] | None:
    """(the least accel of the model's entry in this frame, whether its stop flag is cleared), or None: nothing to do.
    The accel is -inf while the foot is down (the stop flag only) and the go accel from the frame it lifts. a_entry:
    the accel of the model's entry as the planner has it."""
    if f.brake or not f.enabled:
      self._go_clear()
      return None
    if self._go_held_s is not None and not (f.s - self._go_held_s <= C.SIGN_GO_HELD_M):
      self._go_held_s = None  # the car has left the spot it was held at
    if self._go_done_s is not None and (not self._cam or not (f.s - self._go_done_s < C.SIGN_GO_CAM_PAST_M)):
      self._go_done_s = None  # the report of the sign it left is over, or the car is far past it: the camera counts again
    if self._go_fade is not None:
      # a go that ended by travel eases out: the floor falls at SIGN_GO_FADE_JERK until the entry's own accel has it,
      # and never below 0 (it holds off no braking)
      if f.gas or f.gap or f.dt is None or f.a_model < -C.SIGN_GO_MODEL_BRAKE:
        self._go_fade = None
        return None
      self._go_fade -= C.SIGN_GO_FADE_JERK * f.dt
      if not self._go_fade > max(a_entry, 0.0):
        self._go_fade = None
        return None
      return self._go_fade, False
    if not self._go_on:
      if not (f.gas and f.standstill):
        return None
      lead_close = f.lead_present and not (f.lead_drel > C.SIGN_Q_LEAD_MAX)  # a distance that is not a number is close
      # the camera goes on reporting a sign for some seconds after the car left it. With nobody ahead a second press
      # is the driver who crept up for a better view: a go. With a car ahead within SIGN_GO_PAST_LEAD_M it is not
      # this sign again (a queue or a light just past it)
      lead_near = f.lead_present and not (f.lead_drel > C.SIGN_GO_PAST_LEAD_M)
      past = self._go_done_s is not None and lead_near
      by_camera = (self._cam and not lead_close and not past and
                   self._state in (State.IDLE, State.CONFIRM, State.RELEASED))
      if self._go_held_s is None and not by_camera:
        return None
      if self._go_held_s is None:
        self._go_arm_block_s = f.s + C.SIGN_GO_ARM_BLOCK_M  # the sign at the line is not taken again; one ahead is
      self._go_on = True
      self._go_s0 = f.s
      self._go_t_rel = None
      self._go_a = -math.inf
      return -math.inf, True
    if f.a_model < -C.SIGN_GO_MODEL_BRAKE:
      self._go_clear()
      return None
    travel = f.s - self._go_s0
    if (travel >= C.SIGN_GO_TRAVEL_M and f.v >= C.SIGN_GO_V) or not (travel < C.SIGN_GO_END_M):
      self._go_clear()
      self._go_done_s = f.s
      if not f.gas and self._go_a > max(a_entry, 0.0):   # the floor is still what moves the car: ease it out
        self._go_fade = self._go_a
        return self._go_fade, False
      return None
    if f.gas:
      self._go_t_rel = None
      self._go_a = -math.inf
      return -math.inf, True
    if self._go_t_rel is None:
      self._go_t_rel = f.t
    since = (f.t - self._go_t_rel) / 1e9
    if since >= C.SIGN_GO_MAX_S:
      self._go_clear()
      return None
    self._go_a = C.SIGN_GO_ACCEL   # at once: a ramp up from the go threshold left the brake to the PCM (constants.py)
    return self._go_a, True

  def _add_event(self) -> None:
    """Only the fault notice is an alert. A stop raises none: on the comma four any alert takes the top of the screen and
    hides the stop-sign icon and its hold caption, which are the display for a stop (longitudinalPlanSP.stopSign.state)."""
    if not self._faulted:
      return
    event = int(custom.OnroadEventSP.EventName.stopSign)
    if not self.events_sp.has(event):
      self.events_sp.add(event)

  def _run(self, f, candidates) -> list:
    self._aiming = False
    if self._state in (State.FINAL, State.HOLD):
      return self._committed(f, candidates)
    self._stock_min = min((float(c[0]) for c in candidates), default=0.0)
    out = super()._run(f, candidates)
    if self._state == State.QUEUE:  # the guards above did not end it (they change the state when they do)
      return self._queue(f, min(float(c[0]) for c in candidates))
    return out

  def _committed(self, f, candidates) -> list:
    """FINAL and HOLD. The pedals and a disengage first, whatever else is wrong with the frame; then nothing but the
    setting (FINAL eases out, a hold stays) and a long model gap in FINAL end the stop."""
    if self._state == State.HOLD and (f.gas or f.brake or not f.long_active or not f.enabled):
      self._q_hold_left_s = f.s  # this sign's stop is done: _queue_watch starts no rolling one for it
    if f.gas or f.brake or not f.long_active or not f.enabled:
      self._taken_s = f.s        # HL-FIX(sign-rearm): the driver has this sign now, _arm_check does not take it again
    if f.gas:
      if self._state == State.HOLD and f.standstill:
        self._go_held_s = f.s  # go(): the driver's go at this sign
      return self._release(f, Reason.GAS)
    if f.brake or not f.long_active or not f.enabled:
      return self._end(State.IDLE, Reason.BRAKE if f.brake else Reason.DISENGAGED)
    if self._state == State.HOLD:
      return self._hold(f)
    stock_min = min((float(c[0]) for c in candidates), default=0.0)
    if f.gap:
      if not (f.dt is not None and 0.0 < f.dt <= C.SIGN_FINAL_GAP_MAX_S):
        return self._end(State.IDLE, Reason.MODEL_GAP)
      f.dt = C.MODEL_GAP_S  # the law's slew for this frame: at most one gap limit's worth, not the whole gap
    if not self._setting_on:
      return self._ramp(Reason.SETTING_OFF, f, stock_min)
    return self._final(f, stock_min)

  def _end(self, state: int, reason: int) -> list:
    self._q_episode = False
    self._q_requeue_t0 = None
    self._q_v_cap = C.SIGN_Q_V_MAX
    self._turn_pulled = False
    self._turn_yaw = 0.0
    self._turn_pull_m = 0.0
    self._line_at = None
    self._line_n = 0
    self._q_reset()
    return super()._end(state, reason)

  # ---------------------------------------------------------------- states

  def _arm_check(self, f) -> tuple[bool, int]:
    if self._go_arm_block_s is not None:
      if f.s < self._go_arm_block_s:
        return False, Reason.NONE
      self._go_arm_block_s = None
    if not (C.ARM_V_MIN <= f.v <= C.ARM_V_MAX) or f.force_decel or f.t < self._arm_block_until:
      return False, Reason.NONE
    if f.d_raw is None or f.s_raw is None or not self._cam or self._same_sign(f):
      return False, Reason.NONE
    if blocking_lead(f.lead_present, f.lead_drel, f.lead_vrel, f.d_raw, f.v, self._lead_through):
      return False, Reason.LEAD
    if not required_decel(f.v, f.d_raw - C.SIGN_OFFSET_M) <= self._arm_need:
      return False, Reason.TOO_LATE
    return True, Reason.NONE

  def _same_sign(self, f) -> bool:
    """HL-FIX(sign-rearm): the camera's present report is of the sign the last stop was at."""
    if self._taken_s is None:
      return False
    if f.s - self._taken_s < C.SIGN_SAME_END_M and self._cam_up_s - self._taken_s < C.SIGN_SAME_START_M:
      return True
    self._taken_s = None
    return False

  def _idle(self, f) -> list:
    if self._queue_on and self._queue_watch(f):
      return []
    ok, why = self._arm_check(f)
    if not ok:
      if why in (Reason.TOO_LATE, Reason.LEAD):
        self._reason = why
      return []
    self._state = State.CONFIRM
    self._reason = Reason.NONE
    self._confirm_t0 = f.t
    self._window = [f.s_raw]
    return []

  def _confirm(self, f, stock_min: float) -> list:
    ok, why = self._arm_check(f)
    if not ok:  # one failing frame restarts the clock
      return self._end(State.IDLE, why)
    self._window.append(f.s_raw)
    del self._window[:-C.CONFIRM_FRAMES]
    if f.t - self._confirm_t0 < _ns(C.SIGN_CONFIRM_S) or len(self._window) < C.SIGN_CONFIRM_MIN or not points_agree(self._window):
      return []
    self._offset_m = C.SIGN_OFFSET_M
    self._turn_pulled = False
    self._turn_yaw = 0.0
    self._turn_pull_m = 0.0
    self._line_at = None
    self._line_n = 0
    self._line_gap_m = self._line_gap_set_m
    self._tracker.start(self._window, self._offset_m, f.s)
    self._a_cmd = _clip(stock_min, -C.A_CAP, C.A_MAX)  # start from the planner's current output: the first entry is no step
    self._t_our_stop = f.t
    self._cam_t = f.t
    self._state = State.APPROACH
    return self._approach(f, stock_min, seeded=True)

  def _approach(self, f, stock_min: float, seeded: bool = False) -> list:
    if self._cam:
      self._cam_t = f.t
    elif f.t - self._cam_t >= _ns(C.SIGN_CAM_LOST_S) and self._tracker.target - f.s > C.FREEZE_M:
      return self._ramp(Reason.CAMERA_LOST, f, stock_min)
    self._aiming = True          # also in the frame that goes on to FINAL: the point FINAL keeps is within its limits too
    if self._turn and not seeded and not self._ours(f):
      return self._approach_turn(f, stock_min)
    return super()._approach(f, stock_min, seeded)

  def _law(self, f, clamp: bool, deepen: bool = True) -> list:
    if self._aiming and (self._line_on or self._line_at is not None):
      self._aim_at_line(f)     # after this frame's tracker update
    self._aiming = False
    return super()._law(f, clamp, deepen)

  def _law_target(self) -> float:
    return self._line_at if self._line_at is not None else self._tracker.target

  def _aim_at_line(self, f) -> None:
    """HL-FEAT(sign-line): the point the law brakes to goes to the painted line's stop point. Nothing else reads it."""
    plan = self._tracker.target + (self._turn_pull_m if self._turn_kept else 0.0)   # after the turn mode the plan has the target again
    want = f.s + self._line_rem if self._line_rem is not None else None
    if want is not None and abs(want - plan) <= C.SIGN_LINE_NEAR_M:
      self._line_n += 1
    else:                      # no line, or some other one: a point the line gave stays (within the limits below)
      self._line_n, want = 0, None
    at = self._line_at if self._line_at is not None else self._tracker.target
    if self._line_n >= C.SIGN_LINE_FRAMES:
      at = min(want, at + C.SIGN_LINE_FWD_RATE * self._dt(f))     # nearer at once, farther slowly
    elif self._line_at is None:
      return
    # comfort before position: a point nearer than the plan's is never nearer than the shortest stop whose braking builds from this
    # frame's at JERK_IN and peaks at SIGN_LINE_NEED. In every frame: while the plan loses the stop the law may not brake harder than
    # the model, and a point that stayed would leave the rest to the last metres (2.5 m/s^2 in simulation)
    nearest = f.s + onset_stop_distance(f.v, -self._a_cmd, C.SIGN_LINE_NEED) + C.LAT_S * f.v + C.RESERVE_M
    at = max(at, min(self._tracker.target, nearest))
    self._line_at = min(max(at, plan - C.SIGN_LINE_NEAR_M), plan + C.SIGN_LINE_FWD_M)

  def _approach_turn(self, f, stock_min: float) -> list:
    """APPROACH on a turn-mode frame whose plan does not show our stop (none, or one well beyond it): the plan is the
    turn's, so this is no dropout. The armed stop is kept; the camera rule above, the car ahead, the pedals, a disengage
    and the setting (the guards in _run) still end it. The law is not clamped: the model's action is the turn's too."""
    tr = self._tracker
    if blocking_lead(f.lead_present, f.lead_drel, f.lead_vrel, tr.target + self._offset_m - f.s, f.v, self._lead_through):
      return self._ramp(Reason.LEAD, f, stock_min)
    self._turn_yaw += self._yaw_rate * self._dt(f)
    if not abs(self._turn_yaw) < C.SIGN_TURN_YAW_MAX:
      return self._ramp(Reason.TURNED, f, stock_min)  # the car has turned: the sign ahead was not its stop
    if not self._turn_pulled:
      # the target is now the last one seen: a stop point seen from far sits nearer in the end (constants.py)
      self._turn_pulled = True
      rem = tr.target - f.s
      if not tr.frozen and math.isfinite(rem) and rem > C.FREEZE_M:
        pull = min(C.SIGN_TURN_PULLBACK * rem, C.SIGN_TURN_PULLBACK_MAX)
        # comfort before position: never nearer than a stop the arm rule would still take (required_decel at
        # SIGN_MAX_NEED: its lag and reserve included)
        room = rem - (f.v * f.v / (2.0 * C.SIGN_MAX_NEED) + C.LAT_S * f.v + C.RESERVE_M)
        pull = max(min(pull, room), 0.0) if math.isfinite(room) else 0.0
        tr.target -= pull
        self._turn_pull_m = pull
        if tr.anchor is not None:
          tr.anchor -= pull
    # the clocks restart from here if the turn mode ends before the stop
    self._t_our_stop = f.t
    self._drop_a0 = None
    self._new_stop_t0 = None
    tr.update(None, f.s, f.dt)  # keeps the target; may record the anchor
    if tr.target - f.s <= C.FREEZE_M or f.v < C.FREEZE_V:
      self._state = State.FINAL
      tr.freeze()
    self._turn_kept = True
    return self._law(f, clamp=False)

  def _final(self, f, stock_min: float) -> list:
    if f.standstill:
      self._state = State.HOLD
      self._hold_t0 = f.t
      return self._hold(f)
    return self._law(f, clamp=False)

  def _hold(self, f) -> list:
    """Until the accelerator (the guards in _run), the brake or a disengage. The model's go is not read."""
    self._add_event()
    return [self._entry(0.0, True)]

  # ---------------------------------------------------------------- the stop after a car ahead left

  def _q_reset(self) -> None:
    self._q_d = []
    self._q_cam_t = None

  def _queue_watch(self, f) -> bool:
    """IDLE. Behind a standing car with the camera's stop sign: remember where it stands, in road coordinates (its rear
    bumper). Standing behind it: the frame we move off, start the creep to where its front bumper stood (True), if all
    of that is recent. Still rolling up below SIGN_Q_ROLL_V: the same, once it has not stood for SIGN_Q_LEFT_S."""
    if f.standstill:
      self._q_moving = False
      if self._cam:
        self._q_cam_t = f.t
      if self._lead_stands(f):
        self._q_d.append(f.s + f.lead_drel)
        del self._q_d[:-C.SIGN_Q_SAMPLES]
        self._q_t_lead = f.t
      elif self._q_d and f.t - self._q_t_lead > _ns(C.SIGN_Q_MEMORY_S):
        self._q_d = []
      return False
    recent = (len(self._q_d) >= C.SIGN_Q_SAMPLES_MIN and f.t - self._q_t_lead <= _ns(C.SIGN_Q_MEMORY_S) and
              self._q_cam_t is not None and f.t - self._q_cam_t <= _ns(C.SIGN_CAM_LOST_S) and
              not f.force_decel and f.t >= self._arm_block_until)
    if not self._q_moving:
      # the frame we move off
      self._q_moving = True
      ok = recent and f.v < C.ARM_V_MIN
      spot = median(self._q_d) if ok else 0.0
      self._q_reset()
      return ok and self._queue_start(f, spot, C.SIGN_Q_V_MAX, C.SIGN_Q_A_MAX)
    # rolling up behind it
    if self._q_hold_left_s is not None:
      if self._cam and f.s - self._q_hold_left_s < C.SIGN_GO_CAM_PAST_M:
        self._q_reset()
        return False  # the camera still reports the sign we stopped at: one stop per sign
      self._q_hold_left_s = None
    if not (math.isfinite(f.v) and f.v < C.SIGN_Q_ROLL_V):
      self._q_reset()
      return False
    if self._cam:
      self._q_cam_t = f.t
    if self._lead_stands(f):
      self._q_d.append(f.s + f.lead_drel)
      del self._q_d[:-C.SIGN_Q_SAMPLES]
      self._q_t_lead = f.t
      return False
    if not self._q_d:
      return False
    since = f.t - self._q_t_lead
    if since > _ns(C.SIGN_Q_MEMORY_S):
      self._q_reset()
      return False
    if since < _ns(C.SIGN_Q_LEFT_S):
      return False  # a radar blink is not the car leaving
    spot = median(self._q_d) if recent else 0.0
    rem = spot + C.SIGN_Q_LEAD_LEN - C.SIGN_OFFSET_M - f.s
    ok = recent and rem > C.RESERVE_M and required_decel(f.v, rem - C.SIGN_Q_ROLL_SLEW_S * f.v) <= C.SIGN_Q_ROLL_NEED
    self._q_reset()
    # the entry starts from the planner's output or 0, whichever is lower: at speed it has nothing to add
    return ok and self._queue_start(f, spot, max(C.SIGN_Q_V_MAX, f.v), _clip(self._stock_min, -C.A_CAP, 0.0))

  @staticmethod
  def _lead_stands(f) -> bool:
    return (f.lead_present and math.isfinite(f.lead_drel) and math.isfinite(f.lead_vrel) and
            0.0 < f.lead_drel <= C.SIGN_Q_LEAD_MAX and abs(f.v + f.lead_vrel) < C.SIGN_Q_LEAD_STILL)

  def _queue_start(self, f, spot: float, v_cap: float, a0: float) -> bool:
    """spot: where the car ahead's rear bumper stood (road coordinates). Always True."""
    self._tracker.reset()
    self._tracker.target = spot + C.SIGN_Q_LEAD_LEN - C.SIGN_OFFSET_M
    self._tracker.frozen = True
    self._offset_m = C.SIGN_OFFSET_M
    self._state = State.QUEUE
    self._reason = Reason.NONE
    self._q_episode = True
    self._q_t0 = f.t
    self._q_requeue_t0 = None
    self._q_v_cap = v_cap
    self._cam_t = f.t
    self._a_cmd = a0
    return True

  def _queue(self, f, stock_min: float) -> list:
    rem = self._tracker.target - f.s
    if not self._queue_on:
      return self._ramp(Reason.SETTING_OFF, f, stock_min)
    if f.t - self._q_t0 > _ns(C.SIGN_Q_MAX_S):
      return self._ramp(Reason.QUEUE_TIMEOUT, f, stock_min)
    # the car ahead standing again close by: it only moved up one place, the follow planner has this
    again = (f.lead_present and math.isfinite(f.lead_drel) and math.isfinite(f.lead_vrel) and
             f.lead_drel <= C.SIGN_Q_LEAD_MAX and f.v + f.lead_vrel < C.SIGN_Q_LEAD_STILL)
    if not again:
      self._q_requeue_t0 = None
    else:
      if self._q_requeue_t0 is None:
        self._q_requeue_t0 = f.t
      if f.t - self._q_requeue_t0 >= _ns(C.SIGN_Q_REQUEUE_S):
        return self._end(State.IDLE, Reason.LEAD)
    if self._cam:
      self._cam_t = f.t
    elif f.t - self._cam_t >= _ns(C.SIGN_CAM_LOST_S) and rem > C.FREEZE_M:
      return self._ramp(Reason.CAMERA_LOST, f, stock_min)
    if f.standstill and f.t - self._q_t0 >= _ns(C.HOLD_MIN_S):
      if rem <= C.SIGN_Q_HOLD_REM:
        self._state = State.HOLD
        self._hold_t0 = f.t
        return self._hold(f)
      return self._end(State.IDLE, Reason.QUEUE_STOPPED)

    v_env = math.sqrt(2.0 * C.SIGN_Q_DECEL * max(rem - C.RESERVE_M, 0.0))
    if math.isfinite(f.v):
      # a rolling start: the cap comes down with the car, to the creep speed and no lower (it never speeds up again)
      self._q_v_cap = max(C.SIGN_Q_V_MAX, min(self._q_v_cap, f.v))
    v_t = min(self._q_v_cap, v_env)
    a = C.SIGN_Q_K * (v_t - f.v)
    if self._q_v_cap > C.SIGN_Q_V_MAX and v_env < self._q_v_cap:
      # a rolling start meets the envelope at speed: its own deceleration is fed forward, or the car lags it and
      # then brakes twice as hard (a standing start creeps below it and never needed this)
      a -= C.SIGN_Q_DECEL
    a = _clip(a, -C.A_CAP, C.SIGN_Q_A_MAX)
    step = C.SIGN_Q_JERK * self._dt(f)
    a = _clip(a, self._a_cmd - step, self._a_cmd + step)
    self._a_cmd = a
    self._add_event()
    return [self._entry(a, f.v < C.STOP_V and v_t < C.STOP_V)]


__all__ = ["SOURCE_E2E", "Reason", "State", "StopSign", "line_gap_m_from_ft", "sign_planned_stop"]
