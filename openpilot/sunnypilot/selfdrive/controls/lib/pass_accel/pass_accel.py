"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(pass-accel): passing acceleration, design v4 (revision 4.1).

On a LEFT turn signal behind a car in its lane at 50 mph or more, with room below the set speed, the stock Toyota cruise
starts to pull within 0.1-0.2 s (about 0.3 m/s2 per second, up to about 0.5 m/s2). openpilot holds its following gap for
seconds instead. This feature builds one quantity, the pass request, with that Toyota shape, and while a pass is active
and its conditions hold it replaces the lead-follow request (the solver's) and the model's request by the pass request
WHEN THAT IS HIGHER. The planner still takes the lowest of all its candidates, so the set-speed request, Stop Assist,
Stop Sign and everything else still limit the result. It never lowers a request. A right signal runs the same state
machine in shadow: everything is computed and logged, nothing is applied.

Planner interface (openpilot/selfdrive/controls/lib/longitudinal_planner.py, three lines after accel_boost.update):
  update(sm, v_cruise, prev_out, reset_state, fcw, a_mpc, a_e2e, curve_offset, mpc, v_state)
      the ONE call per cycle that changes state and decides both lifts
  lift_lead(a_mpc) / lift_model(a_e2e)
      only apply what update() decided. Each returns its input (the same object) unless the decided value is finite,
      higher than the input and not above max(input, A_TOP)
  fill(plan_sp, planner)  writes LongitudinalPlanSP.passAccel, every field, every frame (plan_sp: the whole
      LongitudinalPlanSP builder; its passAccel field is read inside fill()'s own try)
None of them raises. Any exception latches `fault` for the life of the planner process: the lifts then return their
input and the planner is as today. With the switch off, or on with no pass active, both lifts return their input object.

States: off -> follow -> clear -> ending -> off (fault from anywhere).
  follow   the car ahead at the signal is still the car ahead: the lead lift may act (inside the envelope and the
           solver guards), and the model lift
  clear    the lead lift is off for good; the model lift may act (at most 2 s)
  ending   the pass request ramps down at 1 m/s2 per second, at most 0.8 s, and stays under the ceiling `follow` would
           give on the same frame while the lead lift is still allowed (else under the top)
One pass per signal: a blinker edge is checked as a start once, and an edge of the pass's own side during the pass is
not checked. An edge of the OTHER side during a pass ends that pass on the cycle (a hard end) and is then checked as a
start on the same cycle under the full start check, so a right-signal shadow pass cannot swallow a left signal.
Time base: sm.logMonoTime['modelV2'] (as Stop Assist); the radar dead-reckoning uses the radarState message time.

Never import long_mpc, either longitudinal planner or longcontrol here: the Mac cannot import the compiled solver.
The two LongitudinalPlanSource enums of this codebase share a name: "the target is the set speed" is a numeric test on
purpose, and the solver's source is compared as a plain int taken from the log schema.
"""
import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import plan_ahead
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import planned_stop

# plain ints from the log schema (never the planner files' enum objects: two different enums share that name)
SOURCE_LEAD1 = int(log.LongitudinalPlan.LongitudinalPlanSource.lead1)
LC_STARTING = int(log.LaneChangeState.laneChangeStarting)
LC_FINISHING = int(log.LaneChangeState.laneChangeFinishing)

PARAMS_EVERY_FRAMES = int(PARAMS_UPDATE_PERIOD / DT_MDL)


def _ns(seconds: float) -> int:
  return int(round(seconds * 1e9))


HOLD_NS = _ns(C.HOLD_S)
MAX_AGE_NS = _ns(C.MAX_AGE_S)


class State:
  """Plain ints equal to custom.LongitudinalPlanSP.PassAccel.State (pinned by test_pass_telemetry)."""
  OFF = 0
  FOLLOW = 1
  CLEAR = 2
  ENDING = 3
  FAULT = 4


class End:
  """Plain ints equal to custom.LongitudinalPlanSP.PassAccel.EndReason (pinned by test_pass_telemetry). Up to FAULT they
  are hard ends (lifts off on that cycle, state off); from SIGNAL_OFF on, soft ends (state ending)."""
  NONE = 0
  BRAKE = 1
  GAS = 2
  LONG_INACTIVE = 3
  FORCE_DECEL = 4
  RESET = 5
  FCW = 6
  CRUISE_UNSET = 7
  BOTH_BLINKERS = 8
  OPPOSITE_BLINKER = 9
  SPEED = 10
  ENV_GAP = 11
  ENV_A_LEAD = 12
  ENV_CLOSING = 13
  SOLVER_REQUEST = 14
  PLAN_BRAKING = 15
  PLAN_UNSOUND = 16
  BLIND_SPOT = 17
  NON_FINITE = 18
  STALE = 19
  MODEL_GAP = 20
  RADAR_ERROR = 21
  SETTING_OFF = 22
  FAULT = 23
  SIGNAL_OFF = 24
  TARGET = 25
  TARGET_NOT_SET = 26
  TIMEOUT = 27
  FOLLOW_CAP = 28
  CLEAR_CAP = 29
  MODEL_CONDITIONS = 30
  WEATHER_CAUTION = 31   # HL-FEAT(weather-caution): a caution level came into force during the pass


class Side:
  """passAccel.side"""
  NONE = 0
  LEFT = 1    # == log.LaneChangeDirection.left (pinned by test_pass_telemetry)
  RIGHT = 2   # == log.LaneChangeDirection.right


class Clear:
  """passAccel.clearReason: which follow -> clear rule ended the lead lift (v4 3.2)."""
  NONE = 0
  CONTINUITY = 1        # a lead is present but not the dead-reckoned one, for HOLD_S
  NO_LEAD = 2           # no lead present for HOLD_S
  OFF_CENTRE = 3        # |yRel| > LEAD_OUT_Y for HOLD_S after the latch
  RADAR_LOST = 4        # leadOne.radar false for HOLD_S
  LEAD_TWO = 5          # leadTwo nearer than leadOne by more than LEAD_TWO_NEARER_M for HOLD_S
  SOLVER_LEAD_TWO = 6   # mpc.source is the second lead for HOLD_S
  BUDGET = 7            # the gap budget is used up
  LANE_CHANGE_DONE = 8  # the lane change finished
  FOLLOW_CAP = 9        # FOLLOW_CAP_LATCH_S in follow with the latch set


class Block:
  """passAccel.startBlock bits: every start condition (v4 3.1) that failed on the last blinker edge."""
  SETTING = 1 << 0        # switch off, or feature inert (not openpilot longitudinal). Not set after a fault: a faulted
                          # feature runs nothing, so no edge is latched any more (state = fault says it)
  BLINKER = 1 << 1        # both blinkers, or a blinker in the previous BLINKER_QUIET_S (bounce, or history unknown)
  SPEED = 1 << 2
  LONG_INACTIVE = 1 << 3
  PEDAL = 1 << 4          # gas, brake or standstill
  FORCE_DECEL = 1 << 5
  RESET = 1 << 6          # the planner is in reset_state
  FCW = 1 << 7
  NO_RADAR_LEAD = 1 << 8  # leadOne not present or not a radar lead
  LEAD_Y = 1 << 9
  ROOM = 1 << 10
  TARGET_NOT_SET = 1 << 11
  BLIND_SPOT = 1 << 12
  PREV_OUTPUT = 1 << 13
  SOLVER_REQUEST = 1 << 14
  PLAN_BRAKING = 1 << 15
  PLAN_UNSOUND = 1 << 16
  ENV_GAP = 1 << 17
  ENV_A_LEAD = 1 << 18
  ENV_CLOSING = 1 << 19
  G_REF = 1 << 20
  NON_FINITE = 1 << 21
  STALE = 1 << 22         # a message not alive / valid / at frequency / fresh, a model frame gap, or radarErrors
  WEATHER_CAUTION = 1 << 23  # HL-FEAT(weather-caution): a caution level is in force (the planner's hold_off)


class Env:
  """passAccel.envelopeFail bits (v4 5.1 and 5.2), this frame."""
  GAP = 1 << 0
  A_LEAD = 1 << 1
  CLOSING = 1 << 2
  BUDGET = 1 << 3
  SOLVER_REQUEST = 1 << 4
  PLAN_BRAKING = 1 << 5
  PLAN_UNSOUND = 1 << 6
  LEAD_TWO = 1 << 7       # a line that leadOne passes fails on leadTwo
  MISMATCH = 1 << 8       # the sample did not pass the continuity test (inside the hold: only the three hard lines
                          # are read, on whatever lead is present, and a failing one counts as danger)
  DANGER = 1 << 9         # ... and the mismatch is toward danger (the lead lift is suspended at once)


class ModelFail:
  """passAccel.modelFail bits (v4 6), this frame."""
  RAW = 1 << 0
  SHOULD_STOP = 1 << 1
  PLANNED_STOP = 1 << 2
  PLAN_AHEAD = 1 << 3
  BRAKE_PROB = 1 << 4
  CURVE_OFFSET = 1 << 5
  LAT_ACCEL = 1 << 6


# ---------------------------------------------------------------- pure rules


def _raw(x) -> int:
  """A capnp enum value (or a plain int) as an int."""
  return int(getattr(x, 'raw', x))


def _finite(*values) -> bool:
  return all(math.isfinite(v) for v in values)


def _clip01(x: float) -> float:
  return 0.0 if x <= 0.0 else (1.0 if x >= 1.0 else x)


def checked_lift(own, new):
  """The post-condition of both lifts (v4 7), outside the feature logic: `own` itself unless `new` is finite, above
  `own` and not above max(own, A_TOP). Written without max()/min(): their result with NaN depends on argument order."""
  try:
    if new is None:
      return own
    o, n = float(own), float(new)
    if not (math.isfinite(o) and math.isfinite(n)):
      return own
    cap = o if o > C.A_TOP else C.A_TOP
    if n > o and n <= cap:
      return n
  except Exception:
    pass
  return own


def pass_top(v_target: float, v_ego: float) -> float:
  """The top of the pass request (v4 4): min(0.5, 0.3 x (target - vEgo)), not below 0. Finite inputs only."""
  top = C.TOP_GAIN * (v_target - v_ego)
  if not top > 0.0:
    return 0.0
  return C.A_TOP if top > C.A_TOP else top


def follow_ceiling(top: float, a_mpc: float, fade: float) -> float:
  """The ceiling of the pass request in follow on an accepted lead sample (v4 4): solver + fade x (top - solver) when
  the top is above the solver's unlifted request, else the top. A faded-out lift equals the solver's own request."""
  if top > a_mpc:
    return a_mpc + fade * (top - a_mpc)
  return top


def next_request(a_pass: float, dt: float, ceiling: float, clear: bool, rise: bool = True) -> float:
  """One cycle of the pass request outside `ending` (v4 4): rise at RISE_NEG below 0 and RISE_POS at or above 0
  (RISE_CLEAR in clear) toward the ceiling, and drop to the ceiling at once. rise False: only the drop."""
  if rise:
    rate = C.RISE_CLEAR if clear else (C.RISE_NEG if a_pass < 0.0 else C.RISE_POS)
    a_pass = a_pass + rate * dt
  return ceiling if a_pass > ceiling else a_pass


class Lead:
  """One present radarState lead as plain Python values."""
  __slots__ = ('a', 'd', 'radar', 'v', 'y')

  def __init__(self, d: float, v: float, a: float, y: float, radar: bool):
    self.d, self.v, self.a, self.y, self.radar = float(d), float(v), float(a), float(y), bool(radar)

  def finite(self) -> bool:
    return _finite(self.d, self.v, self.a, self.y)


def lead_envelope(lead: Lead, v_ego: float) -> tuple[float, float, float, int]:
  """(raw time gap s, closing speed m/s, braking-equivalent gap g_eq s, failing hard lines) of one lead (v4 5.1)."""
  closing = v_ego - lead.v
  if not closing > 0.0:
    closing = 0.0
  gap = lead.d / (v_ego if v_ego > 0.1 else 0.1)
  g_eq = gap - closing / C.GEQ_CLOSING_DIV
  fail = 0
  if not gap >= C.ENV_GAP_MIN:
    fail |= Env.GAP
  if not lead.a > C.ENV_A_LEAD_MIN:
    fail |= Env.A_LEAD
  if not closing <= C.ENV_CLOSING_MAX:
    fail |= Env.CLOSING
  return gap, closing, g_eq, fail


def envelope(l1: Lead, l2: Lead | None, v_ego: float) -> tuple[float, float, float, float, int]:
  """The envelope over leadOne and, when present, leadTwo: the worse of the two counts (v4 5.1).
  (raw gap, closing, g_eq, aLeadK, failing hard lines)."""
  gap, closing, g_eq, fail = lead_envelope(l1, v_ego)
  a_lead = l1.a
  if l2 is not None:
    gap2, closing2, g_eq2, fail2 = lead_envelope(l2, v_ego)
    if fail2 & ~fail:
      fail |= Env.LEAD_TWO
    fail |= fail2
    gap = gap2 if gap2 < gap else gap
    closing = closing2 if closing2 > closing else closing
    g_eq = g_eq2 if g_eq2 < g_eq else g_eq
    a_lead = l2.a if l2.a < a_lead else a_lead
  return gap, closing, g_eq, a_lead, fail


def hard_lines(l1: Lead | None, l2: Lead | None, v_ego: float) -> int:
  """The failing hard envelope lines (raw gap, aLeadK, closing speed) over whichever of the two leads is present: the
  worse counts. 0 with no lead present."""
  fail = 0
  for lead in (l1, l2):
    if lead is not None:
      fail |= lead_envelope(lead, v_ego)[3]
  return fail


def g_reference(g_eq0: float, t_follow: float, v0: float) -> float:
  """g_ref = min(g_eq at the signal, T + 6 / v0): T the personality's gap now, v0 the speed at the signal (v4 5.1)."""
  steady = t_follow + C.G_REF_STOP_M / (v0 if v0 > 0.1 else 0.1)
  return g_eq0 if g_eq0 < steady else steady


def fade_factor(g_eq: float, g_ref: float, closing: float) -> float:
  """The lower of the budget factor and the closing factor, each limited to 0..1 (v4 5.1)."""
  budget = _clip01((g_eq - (g_ref - C.BUDGET)) / C.FADE_W)
  close = _clip01((C.ENV_CLOSING_MAX - closing) / C.CLOSING_FADE_W)
  return close if close < budget else budget


def continuity(ref: tuple, lead: Lead, t_radar: int) -> tuple[bool, bool]:
  """(the sample is the dead-reckoned car, the mismatch is toward danger) (v4 3.2). ref: (radar time ns, dRel, vLead,
  yRel, vEgo) of the last accepted sample. Toward danger: nearer than dead-reckoned by more than the tolerance, or
  slower by more than the tolerance."""
  t_ref, d_ref, v_ref, y_ref, v_ego_ref = ref
  dt = (t_radar - t_ref) / 1e9
  if not dt > 0.0:
    dt = 0.0
  tol_d = C.CONT_RANGE_M + C.CONT_RANGE_RATE * dt
  tol_v = C.CONT_SPEED + C.CONT_SPEED_RATE * dt
  e_d = lead.d - (d_ref + (v_ref - v_ego_ref) * dt)
  e_v = lead.v - v_ref
  e_y = lead.y - y_ref
  match = abs(e_d) <= tol_d and abs(e_v) <= tol_v and abs(e_y) <= C.CONT_LATERAL_M
  danger = (not match) and (e_d < -tol_d or e_v < -tol_v)
  return match, danger


def plan_min_accel(a_solution) -> float:
  """The lowest planned acceleration over the first PLAN_MIN_T of the solver's plan (its grid points up to 2 s and the
  plan's value at 2 s itself), or NaN when the plan is not the solver's grid or holds a non-finite value (v4 5.2)."""
  n = len(C.MPC_T_IDXS)
  if len(a_solution) != n:
    return math.nan
  a = [float(x) for x in a_solution]
  if not _finite(*a):
    return math.nan
  lo = a[0]
  for k in range(1, n):
    t0, t1 = C.MPC_T_IDXS[k - 1], C.MPC_T_IDXS[k]
    if t1 <= C.PLAN_MIN_T:
      v = a[k]
    else:
      v = a[k - 1] + (a[k] - a[k - 1]) * (C.PLAN_MIN_T - t0) / (t1 - t0)
    if v < lo:
      lo = v
    if t1 >= C.PLAN_MIN_T:
      break
  return lo


def guard_mask(a_mpc: float, plan_min: float, plan_v0: float, v_state: float) -> int:
  """The solver guards (v4 5.2) as failing Env bits. Each is a positive test, false for a non-finite value."""
  fail = 0
  if not a_mpc >= C.SOLVER_MIN:
    fail |= Env.SOLVER_REQUEST
  if not math.isfinite(plan_min) or not abs(plan_v0 - v_state) <= C.PLAN_V0_TOL:
    fail |= Env.PLAN_UNSOUND
  elif not plan_min >= C.PLAN_MIN:
    fail |= Env.PLAN_BRAKING
  return fail


def model_fail_mask(raw: float, model_stop: bool, stop_planned: bool, plan_ok: bool, brake_prob: float | None,
                    curve_offset: float, curvature: float, v_ego: float) -> int:
  """The model lift's conditions (v4 6) as failing bits; 0 = allowed. Each is a positive test that is false for a
  missing or non-finite value."""
  fail = 0
  if not raw >= C.MODEL_RAW_MIN:
    fail |= ModelFail.RAW
  if model_stop is not False:
    fail |= ModelFail.SHOULD_STOP
  if stop_planned is not False:
    fail |= ModelFail.PLANNED_STOP
  if plan_ok is not True:
    fail |= ModelFail.PLAN_AHEAD
  if brake_prob is None or not brake_prob < C.MODEL_BRAKE_PROB:
    fail |= ModelFail.BRAKE_PROB
  if not curve_offset >= 0.0:
    fail |= ModelFail.CURVE_OFFSET
  if not abs(curvature) * v_ego * v_ego < C.MODEL_LAT_ACCEL:
    fail |= ModelFail.LAT_ACCEL
  return fail


class _Frame:
  """One cycle's inputs as plain Python values, gathered in one place (_read_frame)."""
  __slots__ = ('a_e2e', 'a_model', 'a_mpc', 'brake', 'brake_prob', 'bs_left', 'bs_right', 'curvature', 'curve_offset',
               'dt', 'fcw', 'force_decel', 'fresh', 'gap', 'gas', 'l1', 'l2', 'lc_dir', 'lc_state', 'left',
               'long_active', 'model_stop', 'mpc_lead1', 'plan_min', 'plan_ok', 'plan_v0', 'prev_out', 'radar_error',
               'reset', 'right', 'standstill', 'stop_planned', 't', 't_follow', 't_radar', 'v_cruise_kph', 'v_ego',
               'v_state', 'v_target')

  def finite(self) -> bool:
    """Every numeric input of this cycle is finite (v4 7). The model's plan arrays are not part of it: a bad plan
    closes the model lift's gate instead (v4 6); a brake-press list shorter than 2 likewise."""
    if not _finite(self.v_ego, self.v_cruise_kph, self.v_target, self.prev_out, self.a_mpc, self.a_e2e,
                   self.curve_offset, self.v_state, self.t_follow, self.a_model, self.curvature, self.plan_v0):
      return False
    if self.brake_prob is not None and not math.isfinite(self.brake_prob):
      return False
    return all(lead is None or lead.finite() for lead in (self.l1, self.l2))


# ---------------------------------------------------------------- the feature


class PassAccel:
  def __init__(self, CP, params=None):
    """Reads nothing and cannot raise. params: anything with get_bool() (tests); None -> Params(), made on the first
    settings read inside update()'s try."""
    self.params = params
    try:
      self._inert = not bool(CP.openpilotLongitudinalControl)
    except Exception:
      self._inert = True

    self._frame = -1
    self._faulted = False
    self._setting_on = False
    self._hold_off = False   # HL-FEAT(weather-caution): this cycle's hold_off; compared by identity, anything but False holds off
    self._state = State.OFF

    # tracked every cycle, also with the switch off or when inert: model timing and the blinker history
    self._t_prev: int | None = None
    self._left_prev = False
    self._right_prev = False
    self._blinker_t: int | None = None   # last frame with a blinker on, or where the history became unknown

    # the feature's own plan gate (v4 6): plan_ahead() through its own filter, fed every cycle while the switch is on
    self._plan_filter = FirstOrderFilter(0.0, C.MODEL_PLAN_RC, DT_MDL, initialized=False)

    # the pass
    self._shadow = False
    self._side = Side.NONE
    self._latch = False
    self._lc_idle = False   # this pass has seen a frame with no lane change in progress (the latch may set only after)
    self._t0 = 0
    self._v0 = 0.0
    self._g_eq0 = 0.0
    self._ref: tuple = (0, 0.0, 0.0, 0.0, 0.0)
    self._t_match = 0
    self._t_false: dict[str, int] = {}
    self._t_clear = 0
    self._t_end0 = 0
    self._t_model_ok = 0
    self._ending_from = State.OFF
    self._lead_dead = False
    self._a_pass = 0.0
    self._fade = 1.0

    # what update() decided for this cycle's two lift calls (None: return the input)
    self._lead_out: float | None = None
    self._model_out: float | None = None

    # telemetry
    self._end_reason = End.NONE
    self._clear_reason = Clear.NONE
    self._start_block = 0
    self._edge_side = Side.NONE
    self._pass_count = 0
    self._tm_solver = 0.0
    self._tm_boost = 0.0
    self._clear_frame_telemetry()

  @property
  def state(self) -> int:
    return self._state if self._faulted is False else State.FAULT

  @property
  def end_reason(self) -> int:
    return self._end_reason

  @property
  def shadow(self) -> bool:
    return self._shadow

  @property
  def a_pass(self) -> float:
    return self._a_pass

  # ---------------------------------------------------------------- planner interface
  # Each of the four has two layers: the inner except latches the fault, and an outer one catches anything the
  # handler itself could raise, so no path leaves these methods with an exception. `_faulted` is only ever compared
  # by identity (`is False` / `is True`): any other value reads as faulted, and no truth test can raise.

  def update(self, sm, v_cruise, prev_out, reset_state, fcw, a_mpc, a_e2e, curve_offset, mpc, v_state, hold_off=False) -> None:
    """Once per cycle, after accel_boost.update and before the candidate list. The only call that changes state.
    hold_off (HL-FEAT(weather-caution)): a caution level is in force: nothing starts, and a pass in progress ends softly.
    Never raises."""
    try:
      self._lead_out = None
      self._model_out = None
      self._hold_off = hold_off
      if self._faulted is False:
        try:
          self._step(sm, v_cruise, prev_out, reset_state, fcw, a_mpc, a_e2e, curve_offset, mpc, v_state)
        except Exception:
          self._fault("update")
      elif self._faulted is not True:
        self._fault("update: the fault latch holds a value that is neither True nor False")
    except Exception:
      pass

  def lift_lead(self, a_mpc):
    """The lead-follow (solver) request, lifted to what update() decided. Never raises."""
    try:
      try:
        new, self._lead_out = self._lead_out, None
        if new is None or self._faulted is not False:
          return a_mpc
        return checked_lift(a_mpc, new)
      except Exception:
        self._fault("lift_lead")
    except Exception:
      pass
    return a_mpc

  def lift_model(self, a_e2e):
    """The model's request after Acceleration Boost, lifted to what update() decided. Never raises."""
    try:
      try:
        new, self._model_out = self._model_out, None
        if new is None or self._faulted is not False:
          return a_e2e
        return checked_lift(a_e2e, new)
      except Exception:
        self._fault("lift_model")
    except Exception:
      pass
    return a_e2e

  def fill(self, plan_sp, planner=None) -> None:
    """Write LongitudinalPlanSP.passAccel (every field, every frame). plan_sp: the LongitudinalPlanSP builder; its
    passAccel field is read here, inside the try, so a schema without the field cannot raise in the planner. planner:
    the planner object, read here too for its set-speed request. Never raises: every value is cast, and an error
    turns the feature off and writes state=fault."""
    try:
      try:
        pa = plan_sp.passAccel
        faulted = self._faulted is not False
        a_cruise = float(getattr(planner, 'a_cruise', math.nan))
        lead_val, model_val = self._tm_lead_val, self._tm_model_val
        cand_mpc = self._tm_solver if lead_val is None else lead_val
        cand_e2e = self._tm_boost if model_val is None else model_val
        active = self._state != State.OFF and not faulted
        pa.state = int(State.FAULT if faulted else self._state)
        pa.shadow = bool(self._shadow)
        pa.endReason = int(self._end_reason)
        pa.startBlock = int(self._start_block)
        pa.side = int(self._side if active else self._edge_side)
        pa.passCount = int(self._pass_count)
        pa.timeS = float(self._tm_time_s)
        pa.laneChangeStarted = bool(self._latch) and active
        pa.aPass = float(self._a_pass)
        pa.top = float(self._tm_top)
        pa.fade = float(self._fade) if active else 0.0
        # "lift" = the value the lift gives is above the request (in shadow: would be); "won" = that value is also the
        # lowest of the planner's three stock candidates (the other lift's value and the set-speed request)
        pa.leadLift = lead_val is not None
        pa.leadLiftWon = lead_val is not None and bool(lead_val <= cand_e2e and lead_val <= a_cruise)
        pa.modelLift = model_val is not None
        pa.modelLiftWon = model_val is not None and bool(model_val <= cand_mpc and model_val <= a_cruise)
        pa.solverRequest = float(self._tm_solver)
        pa.cruiseRequest = a_cruise
        pa.modelRequestRaw = float(self._tm_raw)
        pa.modelRequestBoost = float(self._tm_boost)
        pa.timeGap = float(self._tm_gap)
        pa.gEq = float(self._tm_g_eq)
        pa.gRef = float(self._tm_g_ref)
        pa.closing = float(self._tm_closing)
        pa.aLeadK = float(self._tm_a_lead)
        pa.planMinAccel = float(self._tm_plan_min)
        pa.envelopeFail = int(self._tm_env_fail)
        pa.modelFail = int(self._tm_model_fail)
        pa.mismatchS = float(self._tm_mismatch_s)
        pa.enabled = bool(self._setting_on)
        pa.clearReason = int(self._clear_reason)
      except Exception:
        self._fault("fill")
        plan_sp.passAccel.state = int(State.FAULT)
    except Exception:
      pass

  # ---------------------------------------------------------------- one cycle

  def _clear_frame_telemetry(self) -> None:
    self._tm_lead_val: float | None = None
    self._tm_model_val: float | None = None
    self._tm_time_s = 0.0
    self._tm_top = 0.0
    self._tm_raw = 0.0
    self._tm_gap = 0.0
    self._tm_g_eq = 0.0
    self._tm_g_ref = 0.0
    self._tm_closing = 0.0
    self._tm_a_lead = 0.0
    self._tm_plan_min = 0.0
    self._tm_env_fail = 0
    self._tm_model_fail = 0
    self._tm_mismatch_s = 0.0

  def _step(self, sm, v_cruise, prev_out, reset_state, fcw, a_mpc, a_e2e, curve_offset, mpc, v_state) -> None:
    self._frame += 1
    self._clear_frame_telemetry()
    # the unlifted requests, kept every cycle (also with the switch off): neither is in any other log
    self._tm_solver = float(a_mpc)
    self._tm_boost = float(a_e2e)

    # model timing and the blinker history: every cycle, also with the switch off or when inert
    t = int(sm.logMonoTime['modelV2'])
    cs = sm['carState']
    left, right = bool(cs.leftBlinker), bool(cs.rightBlinker)
    t_prev = self._t_prev
    dt = None if t_prev is None else (t - t_prev) / 1e9
    gap = dt is None or not (0.0 < dt <= C.MODEL_GAP_S)
    self._t_prev = t
    edge, quiet = self._track_blinkers(t, gap, left, right)

    if self._inert:
      self._state = State.OFF
      if edge != Side.NONE:
        self._edge_side, self._start_block = edge, Block.SETTING
      return
    if self._frame % PARAMS_EVERY_FRAMES == 0:
      self._read_settings()
    if not self._setting_on:
      if self._state != State.OFF:
        self._end(End.SETTING_OFF)
      if edge != Side.NONE:
        self._edge_side, self._start_block = edge, Block.SETTING
      self._plan_filter.initialized = False
      return

    plan_ok = self._feed_plan(sm, bool(reset_state))
    if self._state == State.OFF and edge == Side.NONE:
      return  # switch on, no pass: nothing else is read and both lifts return their input

    f = self._read_frame(sm, t, dt, gap, left, right, v_cruise, prev_out, reset_state, fcw, a_mpc, a_e2e, curve_offset,
                         mpc, v_state)
    self._tm_raw = f.a_model + f.curve_offset
    self._tm_plan_min = f.plan_min
    starting = False
    if self._state != State.OFF and edge != Side.NONE and edge != self._side:
      # an edge of the other side during a pass: that pass ends here (a hard end: the opposite blinker, or whatever
      # hard end comes before it in the usual order), and the new edge is then checked as a start on this same cycle
      # under the full start check, the quiet rule included. So a right-signal shadow pass that is still alive
      # through its latch cannot swallow a real left signal. _end() clears the request, the latch and both
      # decisions; _start() sets every other per-pass value again: nothing of the ended pass reaches the new one
      why = self._hard_end(f)
      self._end(why if why != End.NONE else End.OPPOSITE_BLINKER)
    if self._state == State.OFF:
      self._edge_side = edge
      self._start_block = self._start_mask(f, edge, quiet)
      if self._start_block != 0:
        return  # one pass per signal: nothing starts until the next edge
      self._start(f, edge, t_prev)
      starting = True
    self._run(f, plan_ok, starting)

  def _read_settings(self) -> None:
    if self.params is None:
      self.params = Params()
    self._setting_on = bool(self.params.get_bool(C.PARAM))

  def _track_blinkers(self, t: int, gap: bool, left: bool, right: bool) -> tuple[int, bool]:
    """(the side whose blinker rose on this cycle, no blinker of either side was on during the previous
    BLINKER_QUIET_S). After the first frame or a model frame gap the history is unknown: no edge on that cycle, and
    the quiet time restarts."""
    edge = Side.NONE
    if gap or self._blinker_t is None:
      quiet = False
      self._blinker_t = t
    else:
      quiet = t - self._blinker_t >= _ns(C.BLINKER_QUIET_S)
      if left and not self._left_prev:
        edge = Side.LEFT
      elif right and not self._right_prev:
        edge = Side.RIGHT
    if left or right:
      self._blinker_t = t
    self._left_prev, self._right_prev = left, right
    return edge, quiet

  def _feed_plan(self, sm, reset: bool) -> bool:
    """The plan gate of the model lift (v4 6): the plan's average speed over 10 s along the path is not more than
    1 m/s below the current speed, through the feature's own 0.3 s filter, fed every cycle. An empty plan leaves the
    gate open, a bad plan closes it. A planner reset forgets the filter's history (as Acceleration Boost does)."""
    if reset:
      self._plan_filter.initialized = False
      return False
    md = sm['modelV2']
    ahead = plan_ahead(md.position, md.velocity, sm['carState'].vEgo)
    if ahead is None:
      return True
    ahead = float(ahead)
    if not math.isfinite(ahead):
      return False
    return bool(self._plan_filter.update(ahead) >= C.MODEL_PLAN_SLOW)

  @staticmethod
  def _lead(lead) -> Lead | None:
    if not bool(lead.present):
      return None
    return Lead(lead.dRel, lead.vLead, lead.aLeadK, lead.yRel, lead.radar)

  def _read_frame(self, sm, t, dt, gap, left, right, v_cruise, prev_out, reset_state, fcw, a_mpc, a_e2e, curve_offset,
                  mpc, v_state) -> _Frame:
    f = _Frame()
    cs = sm['carState']
    md = sm['modelV2']
    rs = sm['radarState']
    f.t, f.dt, f.gap, f.left, f.right = t, dt, bool(gap), left, right
    f.v_ego = float(cs.vEgo)
    f.gas = bool(cs.gasPressed)
    f.brake = bool(cs.brakePressed)
    f.standstill = bool(cs.standstill)
    f.bs_left = bool(cs.leftBlindspot)
    f.bs_right = bool(cs.rightBlindspot)
    f.v_cruise_kph = float(cs.vCruise)
    f.long_active = bool(sm['carControl'].longActive)
    f.force_decel = bool(sm['controlsState'].forceDecel)
    f.t_follow = float(C.T_FOLLOW.get(_raw(sm['selfdriveState'].personality), math.nan))

    # the planner's own values of this cycle
    f.reset = bool(reset_state)
    f.fcw = bool(fcw)
    f.v_target = float(v_cruise)
    f.prev_out = float(prev_out)
    f.a_mpc = float(a_mpc)
    f.a_e2e = float(a_e2e)
    f.curve_offset = float(curve_offset)
    f.v_state = float(v_state)

    # v4 3.1 item 10: alive, valid, at frequency and not older than MAX_AGE_S (against the model frame's time)
    f.fresh = all(bool(sm.alive[s]) and bool(sm.valid[s]) and bool(sm.freq_ok[s]) and
                  abs(t - int(sm.logMonoTime[s])) <= MAX_AGE_NS for s in C.SERVICES)
    err = rs.radarErrors
    f.radar_error = bool(err.canError) or bool(err.radarFault) or bool(err.wrongConfig) or bool(err.radarUnavailableTemporary)
    f.t_radar = int(sm.logMonoTime['radarState'])
    f.l1 = self._lead(rs.leadOne)
    f.l2 = self._lead(rs.leadTwo)

    # the solver's plan of this cycle
    f.plan_min = plan_min_accel(mpc.a_solution)
    f.plan_v0 = float(mpc.v_solution[0])
    if not all(math.isfinite(float(v)) for v in mpc.v_solution):
      f.plan_min = math.nan
    f.mpc_lead1 = _raw(mpc.source) == SOURCE_LEAD1

    # the model
    f.lc_state = _raw(md.meta.laneChangeState)
    f.lc_dir = _raw(md.meta.laneChangeDirection)
    f.a_model = float(md.action.desiredAcceleration)
    f.model_stop = bool(md.action.shouldStop)
    f.curvature = float(md.action.desiredCurvature)
    probs = md.meta.disengagePredictions.brakePressProbs
    f.brake_prob = float(probs[1]) if len(probs) >= 2 else None
    f.stop_planned = planned_stop(md.position.x, md.velocity.x) is not None
    return f

  # ---------------------------------------------------------------- start (v4 3.1)

  def _start_mask(self, f: _Frame, side: int, quiet: bool) -> int:
    """Every start condition that fails on the edge cycle, as Block bits (0 = start). Each test is a positive one,
    so a non-finite value blocks."""
    m = 0
    if self._hold_off is not False:
      m |= Block.WEATHER_CAUTION   # HL-FEAT(weather-caution)
    if (f.left and f.right) or not quiet:
      m |= Block.BLINKER
    if not f.finite():
      m |= Block.NON_FINITE
    if f.gap or not f.fresh or f.radar_error:
      m |= Block.STALE
    if not f.v_ego >= C.START_SPEED:
      m |= Block.SPEED
    if not f.long_active:
      m |= Block.LONG_INACTIVE
    if f.gas or f.brake or f.standstill:
      m |= Block.PEDAL
    if f.force_decel:
      m |= Block.FORCE_DECEL
    if f.reset:
      m |= Block.RESET
    if f.fcw:
      m |= Block.FCW
    if not f.v_target >= f.v_ego + C.ROOM:
      m |= Block.ROOM
    v_set = (f.v_cruise_kph if f.v_cruise_kph < V_CRUISE_MAX else V_CRUISE_MAX) * CV.KPH_TO_MS
    if not abs(f.v_target - v_set) < C.TARGET_SET_TOL:
      m |= Block.TARGET_NOT_SET
    if f.bs_left if side == Side.LEFT else f.bs_right:
      m |= Block.BLIND_SPOT
    if not f.prev_out >= C.START_PREV_OUT_MIN:
      m |= Block.PREV_OUTPUT
    guards = guard_mask(f.a_mpc, f.plan_min, f.plan_v0, f.v_state)
    if guards & Env.SOLVER_REQUEST:
      m |= Block.SOLVER_REQUEST
    if guards & Env.PLAN_BRAKING:
      m |= Block.PLAN_BRAKING
    if guards & Env.PLAN_UNSOUND:
      m |= Block.PLAN_UNSOUND

    l1 = f.l1
    if l1 is None or not l1.radar:
      m |= Block.NO_RADAR_LEAD
    if l1 is not None:
      if not abs(l1.y) <= C.START_LEAD_Y:
        m |= Block.LEAD_Y
      gap, closing, g_eq, a_lead, fail = envelope(l1, f.l2, f.v_ego)
      g_ref = g_reference(g_eq, f.t_follow, f.v_ego)
      if fail & Env.GAP:
        m |= Block.ENV_GAP
      if fail & Env.A_LEAD:
        m |= Block.ENV_A_LEAD
      if fail & Env.CLOSING:
        m |= Block.ENV_CLOSING
      if not g_ref >= C.G_REF_START_MIN:
        m |= Block.G_REF
      self._tm_gap, self._tm_closing, self._tm_g_eq, self._tm_a_lead, self._tm_g_ref = gap, closing, g_eq, a_lead, g_ref
    return m

  def _start(self, f: _Frame, side: int, t_prev: int | None) -> None:
    l1 = f.l1
    self._state = State.FOLLOW
    self._shadow = side != Side.LEFT   # v4 0: left only in the first build; a right signal runs in shadow
    self._side = side
    self._latch = False
    self._lc_idle = False
    self._t0 = f.t
    self._v0 = f.v_ego
    self._g_eq0 = envelope(l1, f.l2, f.v_ego)[2]   # the lower of the two leads' values at the signal
    self._ref = (f.t_radar, l1.d, l1.v, l1.y, f.v_ego)
    self._t_match = f.t
    t_before = f.t if t_prev is None else t_prev
    self._t_false = dict.fromkeys(('y', 'radar', 'l2', 'src'), t_before)
    self._t_clear = 0
    self._t_end0 = 0
    self._t_model_ok = f.t
    self._ending_from = State.OFF
    self._lead_dead = False
    self._fade = 1.0
    # start value: the planner's previous output, limited to [-0.3, top]
    top = pass_top(f.v_target, f.v_ego)
    a = f.prev_out
    a = C.A_START_MIN if a < C.A_START_MIN else a
    self._a_pass = top if a > top else a
    self._end_reason = End.NONE
    self._clear_reason = Clear.NONE
    self._pass_count += 1

  # ---------------------------------------------------------------- an active pass

  def _run(self, f: _Frame, plan_ok: bool, starting: bool) -> None:
    signalled_dir = self._side   # Side.LEFT / RIGHT equal log.LaneChangeDirection.left / right
    lc_active = f.lc_state in (LC_STARTING, LC_FINISHING)
    if not lc_active:
      self._lc_idle = True
    elif self._lc_idle and f.lc_dir == signalled_dir:
      # only a lane change that began during this pass: one already in progress on the pass's first frame (the
      # previous lane change) does not set it, so the blind-spot hard end stays armed. Never cleared within the pass
      self._latch = True
    self._tm_time_s = (f.t - self._t0) / 1e9

    # 1. hard ends that do not depend on the lead (v4 3.3)
    why = self._hard_end(f)
    if why != End.NONE:
      return self._end(why)

    # the model lift's conditions (v4 6): also the "failed for 1 s in clear" soft end
    raw = f.a_model + f.curve_offset
    m_fail = model_fail_mask(raw, f.model_stop, f.stop_planned, plan_ok, f.brake_prob, f.curve_offset, f.curvature, f.v_ego)
    self._tm_model_fail = m_fail
    if m_fail == 0:
      self._t_model_ok = f.t

    # 2. the lead: follow -> clear rules, then the envelope and the solver guards on an accepted sample (v4 3.2)
    lead_ok = False    # the lead lift is allowed on this cycle
    accepted = False   # an accepted sample: the request may move and follows the faded ceiling
    if self._state == State.FOLLOW:
      verdict, why = self._lead_step(f, lc_active)
      if verdict == 'hard':
        return self._end(why)
      if verdict == 'clear':
        self._state = State.CLEAR
        self._t_clear = f.t
        self._clear_reason = why
      elif verdict == 'ok':
        lead_ok = accepted = True
      else:  # 'hold' or 'danger': inside the 0.3 s hold; the lift keeps its last value unless the mismatch is toward
        lead_ok = verdict == 'hold'  # danger or a solver guard fails
    elif self._state == State.ENDING and self._ending_from == State.FOLLOW and not self._lead_dead:
      # the lead lift continues only while every one of its conditions holds; a failing one switches it off at once
      verdict, _ = self._lead_step(f, lc_active)
      if verdict == 'ok':
        lead_ok = True
      else:
        self._lead_dead = True

    # 3. soft ends (v4 3.4)
    if self._state in (State.FOLLOW, State.CLEAR):
      why = self._soft_end(f)
      if why != End.NONE:
        self._ending_from = self._state
        self._state = State.ENDING
        self._t_end0 = f.t
        self._end_reason = why

    # 4. the pass request (v4 4)
    top = pass_top(f.v_target, f.v_ego)
    self._tm_top = top
    dt = f.dt if f.dt is not None else DT_MDL
    if self._state == State.ENDING:
      # ramps down, and is never above what `follow` would allow on this frame: while the lead lift is still allowed
      # (entered from follow, every lead condition holds on this cycle) that is the faded follow ceiling, the fade
      # being this cycle's (or the frozen one on the cycle the ending begins inside a hold); in every other case the top
      a_pass = self._a_pass - C.END_RAMP * dt
      ceiling = follow_ceiling(top, f.a_mpc, self._fade) if lead_ok else top
      if a_pass > ceiling:
        a_pass = ceiling
    elif self._state == State.CLEAR:
      a_pass = next_request(self._a_pass, dt, top, clear=True)
    elif accepted:
      a_pass = next_request(self._a_pass, dt, follow_ceiling(top, f.a_mpc, self._fade), clear=False, rise=not starting)
    else:
      a_pass = next_request(self._a_pass, dt, top, clear=False, rise=False)   # frozen during a hold (it may only drop)
    if not math.isfinite(a_pass):
      return self._end(End.NON_FINITE)
    self._a_pass = a_pass

    # 5. ending is over when the request is at or below both unlifted requests, or after END_MAX_S
    if self._state == State.ENDING and ((a_pass <= f.a_mpc and a_pass <= f.a_e2e) or f.t - self._t_end0 >= _ns(C.END_MAX_S)):
      return self._end(self._end_reason)

    # 6. the two lifts: new if (finite and allowed and new > own) else own (v4 7)
    lead_val = model_val = None
    lead_state = self._state == State.FOLLOW or (self._state == State.ENDING and self._ending_from == State.FOLLOW)
    if lead_state and lead_ok and a_pass > f.a_mpc:
      lead_val = a_pass
    if m_fail == 0:
      limit = raw + C.MODEL_PLUS   # a model holding at 0.0 gives at most 0.3
      val = limit if limit < a_pass else a_pass
      if math.isfinite(val) and val > f.a_e2e:
        model_val = val
    self._tm_lead_val, self._tm_model_val = lead_val, model_val
    if not self._shadow:
      self._lead_out, self._model_out = lead_val, model_val

  def _hard_end(self, f: _Frame) -> int:
    if not f.finite():
      return End.NON_FINITE
    if f.gap:
      return End.MODEL_GAP
    if not f.fresh:
      return End.STALE
    if f.radar_error:
      return End.RADAR_ERROR
    if f.v_cruise_kph == V_CRUISE_UNSET:
      return End.CRUISE_UNSET
    if f.reset:
      return End.RESET
    if f.brake:
      return End.BRAKE
    if f.gas:
      return End.GAS
    if not f.long_active:
      return End.LONG_INACTIVE
    if f.force_decel:
      return End.FORCE_DECEL
    if f.fcw:
      return End.FCW
    if f.left and f.right:
      return End.BOTH_BLINKERS
    if f.right if self._side == Side.LEFT else f.left:
      return End.OPPOSITE_BLINKER
    if not f.v_ego >= C.END_SPEED:
      return End.SPEED
    if (f.bs_left if self._side == Side.LEFT else f.bs_right) and not self._latch:
      return End.BLIND_SPOT
    return End.NONE

  def _held(self, key: str, cond: bool, t: int) -> bool:
    """`cond` has been true on every cycle for HOLD_S."""
    if not cond:
      self._t_false[key] = t
      return False
    return t - self._t_false[key] >= HOLD_NS

  def _lead_step(self, f: _Frame, lc_active: bool) -> tuple[str, int]:
    """One cycle of the lead rules. ('ok', 0): an accepted sample inside the envelope and the solver guards;
    ('hold', 0) / ('danger', 0): a mismatching sample inside the hold (danger: toward danger, or a solver guard
    fails: no lead lift on this cycle); ('clear', Clear.x): the lead lift is off for good; ('hard', End.x)."""
    l1, l2 = f.l1, f.l2
    present = l1 is not None
    match = danger = False
    if present:
      match, danger = continuity(self._ref, l1, f.t_radar)
    if match:
      self._ref = (f.t_radar, l1.d, l1.v, l1.y, f.v_ego)
      self._t_match = f.t
    self._tm_mismatch_s = (f.t - self._t_match) / 1e9
    guards = guard_mask(f.a_mpc, f.plan_min, f.plan_v0, f.v_state)

    # follow -> clear
    y_out = self._held('y', present and self._latch and abs(l1.y) > C.LEAD_OUT_Y, f.t)
    no_radar = self._held('radar', present and not l1.radar, f.t)
    two_nearer = self._held('l2', present and l2 is not None and l2.d < l1.d - C.LEAD_TWO_NEARER_M, f.t)
    on_two = self._held('src', f.mpc_lead1, f.t)
    if not match and f.t - self._t_match >= HOLD_NS:
      return 'clear', (Clear.CONTINUITY if present else Clear.NO_LEAD)
    if y_out:
      return 'clear', Clear.OFF_CENTRE
    if no_radar:
      return 'clear', Clear.RADAR_LOST
    if two_nearer:
      return 'clear', Clear.LEAD_TWO
    if on_two:
      return 'clear', Clear.SOLVER_LEAD_TWO
    if self._latch and not lc_active:
      return 'clear', Clear.LANE_CHANGE_DONE
    if self._latch and f.t - self._t0 >= _ns(C.FOLLOW_CAP_LATCH_S):
      return 'clear', Clear.FOLLOW_CAP

    if not match:
      # inside the hold the request and the fade are frozen and the budget is not read. The three hard lines are read
      # on whatever lead is present (leadOne, leadTwo: the worse counts): a car that fails one is treated as a
      # mismatch toward danger, so the lead lift is suspended on this frame (not a hard end: the hold runs out to
      # `clear` as before). A car that differs only sideways but is too near, braking or closing fast is caught here
      hard = hard_lines(l1, l2, f.v_ego)
      if hard:
        danger = True
      self._tm_env_fail = guards | hard | Env.MISMATCH | (Env.DANGER if danger else 0)
      return ('danger' if (danger or guards) else 'hold'), 0

    # an accepted sample: the envelope (v4 5.1) and the solver guards (v4 5.2)
    gap, closing, g_eq, a_lead, fail = envelope(l1, l2, f.v_ego)
    g_ref = g_reference(self._g_eq0, f.t_follow, self._v0)
    budget_out = not g_eq >= g_ref - C.BUDGET - C.BUDGET_PAST
    self._tm_gap, self._tm_closing, self._tm_g_eq, self._tm_a_lead, self._tm_g_ref = gap, closing, g_eq, a_lead, g_ref
    self._tm_env_fail = fail | guards | (Env.BUDGET if budget_out else 0)
    if fail & Env.GAP:
      return 'hard', End.ENV_GAP
    if fail & Env.A_LEAD:
      return 'hard', End.ENV_A_LEAD
    if fail & Env.CLOSING:
      return 'hard', End.ENV_CLOSING
    if guards & Env.SOLVER_REQUEST:
      return 'hard', End.SOLVER_REQUEST
    if guards & Env.PLAN_UNSOUND:
      return 'hard', End.PLAN_UNSOUND
    if guards & Env.PLAN_BRAKING:
      return 'hard', End.PLAN_BRAKING
    if budget_out:
      return 'clear', Clear.BUDGET   # not a hard end: the lead lift is off for good
    fade = fade_factor(g_eq, g_ref, closing)
    if not math.isfinite(fade):
      return 'hard', End.NON_FINITE
    self._fade = fade
    return 'ok', 0

  def _soft_end(self, f: _Frame) -> int:
    if self._hold_off is not False:
      return End.WEATHER_CAUTION   # HL-FEAT(weather-caution): first, so the log names it whatever else also ends the pass
    signal = f.left if self._side == Side.LEFT else f.right
    if not signal and not self._latch:
      return End.SIGNAL_OFF
    if f.v_ego >= f.v_target - C.TARGET_END_ROOM:
      return End.TARGET
    v_set = (f.v_cruise_kph if f.v_cruise_kph < V_CRUISE_MAX else V_CRUISE_MAX) * CV.KPH_TO_MS
    if not abs(f.v_target - v_set) < C.TARGET_SET_TOL:
      return End.TARGET_NOT_SET
    if f.t - self._t0 >= _ns(C.PASS_MAX_S):
      return End.TIMEOUT
    if self._state == State.FOLLOW and not self._latch and f.t - self._t0 >= _ns(C.FOLLOW_CAP_S):
      return End.FOLLOW_CAP
    if self._state == State.CLEAR:
      if f.t - self._t_clear >= _ns(C.CLEAR_CAP_S):
        return End.CLEAR_CAP
      if f.t - self._t_model_ok >= _ns(C.MODEL_FAIL_S):
        return End.MODEL_CONDITIONS
    return End.NONE

  def _end(self, reason: int) -> None:
    """The pass is over on this cycle: state off, the pass request cleared, no lift. The fault latch and the blinker
    history are kept (a blinker already on is not a new signal)."""
    self._state = State.OFF
    self._end_reason = reason
    self._a_pass = 0.0
    self._fade = 1.0
    self._lead_out = None
    self._model_out = None
    self._tm_lead_val = None
    self._tm_model_val = None
    self._latch = False
    self._lead_dead = False

  # ---------------------------------------------------------------- faults

  def _fault(self, where: str) -> None:
    """Off for the life of the planner process. Called from an except block, so the traceback is logged (once)."""
    if self._faulted is True:
      return
    self._faulted = True
    self._state = State.OFF
    self._end_reason = End.FAULT
    self._a_pass = 0.0
    self._lead_out = None
    self._model_out = None
    self._tm_lead_val = None
    self._tm_model_val = None
    try:
      cloudlog.exception(f"pass_accel: {where} raised, passing acceleration is off for this drive")
    except Exception:
      pass
