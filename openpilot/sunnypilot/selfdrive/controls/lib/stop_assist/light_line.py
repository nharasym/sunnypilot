"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(light-line): "Red Light: Stop At The Painted Line" (RedLightStopLine).

At a red light openpilot's model stops the car by itself, mostly a little before the painted line and now and then on or past it
(2026-12-27: 9 stops, front corner 2.7 m before to 0.9 m past). This keeps the second kind before the line. It is a Stop Assist
that says nothing until it is needed: the same planned stop, point tracker, braking law, green, hold and ramp-out (stop_assist.py),
with the law aimed at the painted line's stop point (stopLineSP, as HL-FEAT(sign-line)) and no offset.

- WHETHER to stop stays with the model: an episode needs its planned full stop, its braking and no car ahead, as in Stop Assist (with the
  Take More Stops rules for a car ahead and the need, not its looser new-stop distance). A line alone never brakes.
- It can only stop the car EARLIER than openpilot would: the planner takes the lowest request. A stop short of the line stays short.
- No line, one not fit to use, or one more than LIGHT_LINE_BACK_M before the plan's own point (a turn arrow or a crosswalk before the
  line reads like one): nothing is returned, the stop is openpilot's.
- It ACTS (_acted) from the first frame in which the plan's own point lies past the line's and stopping at the line needs LIGHT_LINE_MARGIN more
  braking than the planner asks. More braking needed is not enough by itself: the model brakes late and still stops short. Needing more
  than SIGN_MAX_NEED it does not start: a line first seen that near is too late for a gentle stop, and the stop stays openpilot's (simulation:
  starting anyway ended at the 2.5 m/s^2 cap). Nor below LOW_V_GO, where the plan is only the car's own speed. And only in a frame whose plan shows the stop: a plan that has just lost it is a
  light turning green. Nor while the model is letting go of the brake (LIGHT_LINE_EASE): a green whose plan has not caught up. Until then no entry, no stop flag and no hold, so
  such a stop is exactly the one without this switch. Once acting it runs to its end like a Stop Assist stop: the hold ends at the
  model's go with a plan that drives well past its own stop point (the car rests before that point, and a request to roll up is no go), and the
  same rule holds in the last metres, rolling. A plan that moves its stop more than NEW_STOP_M on (green, with a queue beyond the junction) ends it.
- Comfort before position: a line seen late moves the point only as far as SIGN_LINE_NEED allows; the rest is openpilot's stop.

It is not told a light from a stop sign: where the model plans a full stop at a sign, and the stop sign feature is off or silent, it works there too.

The distance before the line is the stop sign feature's setting (ToyotaStopSignStopLineFt): it also corrects the assumed camera to
bumper distance, which is the same car at a light and at a sign. Independent of Stop Assist and of the stop sign feature; with more than
one on, the planner takes the firmest. Contract as StopAssist: neither update() nor fill() raises; switch off and nothing kept = reads nothing.
"""
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_assist import Reason, State, StopAssist, _clip, _ns
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import hold_go, onset_stop_distance, required_decel
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import line_gap_m_from_ft, line_remaining


class LightLine(StopAssist):
  def __init__(self, CP, events_sp, params=None):
    super().__init__(CP, events_sp, params)
    self._offset_setting_m = 0.0
    self._offset_m = 0.0
    self._set_rules(True)
    self._gap_set_m = C.SIGN_LINE_FT_DEFAULT * C.FT_TO_M   # the setting as last read ...
    self._gap_m = self._gap_set_m                          # ... and as this episode took it
    self._stock_min = 0.0              # the planner's output without us, this frame ...
    self._stock_prev = 0.0             # ... and the last one
    self._line_rem: float | None = None   # this frame's stop point from the line, m ahead (None: no usable line)
    self._line_n = 0                   # frames in a row with one that fits the plan's point
    self._line_at: float | None = None # where the law brakes to (road coordinates; None: no line taken in this episode)
    self._aiming = False               # this frame's law belongs to an approach: the point may move
    self._acted = False                # this episode has braked for the line
    self._model: list[tuple[int, float]] = []   # (time, the model's action) over the last LIGHT_LINE_EASE_S

  # ---------------------------------------------------------------- settings, inputs

  def _read_settings(self) -> None:
    if self.params is None:
      self.params = Params()
    self._setting_on = bool(self.params.get_bool("RedLightStopLine"))
    if self._setting_on:
      self._gap_set_m = line_gap_m_from_ft(self.params.get("ToyotaStopSignStopLineFt", return_default=True))

  def _set_rules(self, more: bool) -> None:
    """The Take More Stops rules for a car driving on through the light and for the need, but not its new-stop distance: that one keeps
    the first point while the plan moves up to 20 m on, and on green with a queue beyond the junction the car stopped at the line."""
    super()._set_rules(True)
    self._new_stop_m = C.NEW_STOP_M

  def _off(self) -> list:
    self._line_rem = None
    self._model = []
    return super()._off()

  def _read_frame(self, sm):
    f = super()._read_frame(sm)
    self._line_rem = line_remaining(sm, f.t, f.v, self._gap_m)
    self._model = [m for m in self._model if 0 <= f.t - m[0] <= _ns(C.LIGHT_LINE_EASE_S)] + [(f.t, f.a_model)]
    return f

  # ---------------------------------------------------------------- planner interface

  def fill(self, ll) -> None:
    """Write LongitudinalPlanSP.lightLine (every field, every frame). Never raises."""
    try:
      out = self._out[0] if self._out else None
      ll.state = int(State.FAULTED if self._faulted else self._state)
      ll.enabled = bool(self._setting_on)
      ll.active = out is not None
      ll.acted = bool(self._acted and not self._faulted)
      ll.planStopM = float(self._plan_stop_m)
      ll.remainingM = float(self._remaining)
      ll.lineM = float(self._line_rem) if self._line_rem is not None else 0.0
      ll.lineTaken = bool(self._line_at is not None and not self._faulted)
      ll.aCandidate = float(out[0]) if out is not None else 0.0
      ll.aNeed = float(self._a_need)
      ll.shouldStop = bool(out[2]) if out is not None else False
      ll.holdS = float(self._hold_s)
      ll.reason = int(self._reason)
    except Exception:
      self._fault("fill")
      try:
        ll.state = int(State.FAULTED)
      except Exception:
        pass

  def _add_event(self) -> None:
    """Only the fault notice is an alert, as for stop signs."""
    if not self._faulted:
      return
    event = int(custom.OnroadEventSP.EventName.lightLine)
    if not self.events_sp.has(event):
      self.events_sp.add(event)

  # ---------------------------------------------------------------- one frame

  def _run(self, f, candidates) -> list:
    self._aiming = False
    self._stock_prev, self._stock_min = self._stock_min, min((float(c[0]) for c in candidates), default=0.0)
    if self._state in (State.OFF, State.IDLE):
      self._gap_m = self._gap_set_m
    return super()._run(f, candidates)

  def _approach(self, f, stock_min: float, seeded: bool = False) -> list:
    self._aiming = True          # also in the frame that goes on to FINAL, which keeps the point
    return super()._approach(f, stock_min, seeded)

  def _law_target(self) -> float:
    return self._line_at if self._line_at is not None else self._tracker.target

  def _law(self, f, clamp: bool, deepen: bool = True) -> list:
    """The braking law, returned only once it is needed. Until then its command follows the planner's own output, so the first entry
    starts from what the car is doing and is no step; where openpilot braked harder than the line needs, from what the line needs."""
    if not self._acted:
      self._a_cmd = _clip(self._stock_prev, -C.A_CAP, C.A_MAX)
    if self._aiming:
      self._aim_at_line(f)
    self._aiming = False
    if self._line_at is None:
      self._a_need = 0.0
      return []
    if not self._acted:
      self._a_need = required_decel(f.v, self._law_target() - f.s)
      past = self._tracker.target >= self._line_at - C.SIGN_LINE_REST_M
      easing = f.a_model - min(a for _, a in self._model) > C.LIGHT_LINE_EASE
      if clamp or easing or not past or not f.v >= C.LOW_V_GO or not -self._stock_min + C.LIGHT_LINE_MARGIN < self._a_need <= C.SIGN_MAX_NEED:
        return []
      self._acted = True
      self._a_cmd = max(self._a_cmd, -self._a_need)
    return super()._law(f, clamp, deepen)

  def _aim_at_line(self, f) -> None:
    """The law's point goes to the painted line's stop point: toward the car at once but never into a stop that needs more than
    SIGN_LINE_NEED, away from it slowly. Never more than LIGHT_LINE_BACK_M before the plan's point of the same frame. If the line is lost
    the point stays."""
    plan = self._tracker.target
    want = f.s + self._line_rem if self._line_rem is not None else None
    if want is not None and -C.LIGHT_LINE_BACK_M <= want - plan <= C.SIGN_LINE_NEAR_M:
      self._line_n += 1
    else:
      self._line_n, want = 0, None
    at = self._line_at
    if self._line_n >= C.SIGN_LINE_FRAMES:
      at = want if at is None else min(want, at + C.SIGN_LINE_FWD_RATE * self._dt(f))
    if at is None:
      return
    nearest = f.s + onset_stop_distance(f.v, -self._a_cmd, C.SIGN_LINE_NEED) + C.LAT_S * f.v + C.RESERVE_M
    self._line_at = max(at, min(plan, nearest), plan - C.LIGHT_LINE_BACK_M)

  # ---------------------------------------------------------------- ends: an episode that never acted leaves no trace

  def _hold(self, f) -> list:
    if not self._acted:
      return self._end(State.IDLE, Reason.NONE)   # openpilot stopped the car by itself, and it goes by itself
    return super()._hold(f)

  def _low_go(self, f) -> bool:
    """As in the hold: a request to roll up to the model's own point, past the line, is no go."""
    return hold_go(f.model_stop, f.a_model, f.v, f.x_end, self._hold_offset(f))

  def _hold_offset(self, f) -> float:
    """How far short of the plan's own stop point the car rests."""
    return _clip(self._tracker.target - f.s, 0.0, C.LIGHT_LINE_BACK_M)

  def _ramp_out(self, f, stock_min: float) -> list:
    if not self._acted:
      return self._end(State.IDLE, self._reason)  # nothing to ease
    return super()._ramp_out(f, stock_min)

  def _release(self, f, reason: int) -> list:
    if not self._acted and self._state != State.RELEASED:
      return self._end(State.IDLE, reason)        # a tap before it acted does not give this light away
    return super()._release(f, reason)

  def _end(self, state: int, reason: int) -> list:
    self._line_at = None
    self._line_n = 0
    self._acted = False
    return super()._end(state, reason)
