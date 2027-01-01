"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from openpilot.cereal import custom

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL

TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
# HL-FEAT(lane-turn-pause): LaneTurnPauseWhileStopped (sunnylink Steering page, default off) pauses the turn hint once the car
# is stopped: latched below 0.3 m/s (~0.7 mph, the wheel-speed floor), released only above 1.0 m/s (~2.2 mph, twice the
# 0.5 m/s creep that a turn-hint "go" caused at a red light on route 000001a9). While paused the direction is none, so the
# model gets no turn desire and the "Turning Left/Right" notice is hidden; the first frame past 1.0 m/s is a fresh turn pulse
LANE_TURN_PAUSE_PARAM = "LaneTurnPauseWhileStopped"
LANE_TURN_PAUSE_STOPPED_SPEED = 0.3
LANE_TURN_PAUSE_RESUME_SPEED = 1.0
# HL-FEAT(lane-turn-wait): LaneTurnWaitForStops (default off). The turn hint replaces the model's plan with the turn's: in 17 h of drives a
# planned stop was gone one second after the hint started in 28 of 73 cases, against 5 of 422 without a hint (red light, left signal, route
# 00000232). With the switch on the hint starts only once the plan, made without it, has shown no stop for half a second and the car rolls.
# A hint given stays until the signal ends, the car is too fast for it, or it stands: then it is judged afresh.
LANE_TURN_WAIT_PARAM = "LaneTurnWaitForStops"
LANE_TURN_WAIT_SPEED = 5.0 * CV.MPH_TO_MS  # a plan that slows below this is a stop: stop signs show 3 to 4 mph, turns on green about 10
LANE_TURN_WAIT_DIP = 0.5  # m/s, slower than the car is now: a car pulling away is under 5 mph too, but its plan does not slow down
LANE_TURN_WAIT_CLEAR_FRAMES = round(0.5 / DT_MDL)  # the plan must show no stop for this long before the hint starts


def plan_stops(plan_v, v_ego: float) -> bool | None:
  """HL-FEAT(lane-turn-wait): does this plan (its speeds, m/s) slow to a stop? None = no plan to judge by"""
  if plan_v is None or len(plan_v) == 0:
    return None
  slowest, last = min(plan_v), plan_v[-1]
  if not (math.isfinite(sum(plan_v)) and math.isfinite(v_ego)):
    return None
  return slowest < LANE_TURN_WAIT_SPEED and (slowest < v_ego - LANE_TURN_WAIT_DIP or last < LANE_TURN_WAIT_SPEED)


class LaneTurnController:
  def __init__(self, desire_helper):
    self.DH = desire_helper
    self.turn_direction = TurnDirection.none
    self.params = Params()
    self.lane_turn_value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.param_read_counter = 0
    self.enabled = self.params.get_bool("LaneTurnDesire")
    self.pause_while_stopped = self.params.get_bool(LANE_TURN_PAUSE_PARAM)  # HL-FEAT(lane-turn-pause)
    self.stopped_pause = False
    self.wait_for_stops = self.params.get_bool(LANE_TURN_WAIT_PARAM)  # HL-FEAT(lane-turn-wait)
    self.hint_given = TurnDirection.none
    self.waiting = False
    self.wait_clear_frames = 0
    self.wait_hidden_frames = 0

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    self.pause_while_stopped = self.params.get_bool(LANE_TURN_PAUSE_PARAM)  # HL-FEAT(lane-turn-pause): every 50 calls (~2.5 s)
    self.wait_for_stops = self.params.get_bool(LANE_TURN_WAIT_PARAM)  # HL-FEAT(lane-turn-wait)
    value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.lane_turn_value = min(float(LANE_CHANGE_SPEED_MIN), value)

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def update_lane_turn(self, blindspot_left: bool, blindspot_right: bool, left_blinker: bool, right_blinker: bool, v_ego: float,
                       plan_v=None) -> None:
    if left_blinker and not right_blinker and v_ego < self.lane_turn_value and not blindspot_left:
      self.turn_direction = TurnDirection.turnLeft
    elif right_blinker and not left_blinker and v_ego < self.lane_turn_value and not blindspot_right:
      self.turn_direction = TurnDirection.turnRight
    else:
      self.turn_direction = TurnDirection.none

    self._update_wait(left_blinker, right_blinker, v_ego, plan_v)  # HL-FEAT(lane-turn-wait)
    if self.waiting:
      self.turn_direction = TurnDirection.none

    # HL-FEAT(lane-turn-pause): switch off clears the pause; stopped sets it; past the resume speed clears it
    if not self.pause_while_stopped or v_ego > LANE_TURN_PAUSE_RESUME_SPEED:
      self.stopped_pause = False
    elif v_ego < LANE_TURN_PAUSE_STOPPED_SPEED:
      self.stopped_pause = True
    if self.stopped_pause:
      self.turn_direction = TurnDirection.none

  def _update_wait(self, left_blinker: bool, right_blinker: bool, v_ego: float, plan_v) -> None:
    """HL-FEAT(lane-turn-wait): is the hint for this signal given (self.hint_given) or held back (self.waiting)?"""
    # counted in every frame without a hint, signal or not: a turn on green then gets its hint at once, one odd frame never starts
    # one, and a plan that is still the last turn's does not count
    clear = self.hint_given == TurnDirection.none and not plan_stops(plan_v, v_ego)
    self.wait_clear_frames = min(self.wait_clear_frames + 1, LANE_TURN_WAIT_CLEAR_FRAMES) if clear else 0
    side = TurnDirection.none
    if self.enabled and left_blinker != right_blinker and v_ego < self.lane_turn_value:
      side = TurnDirection.turnLeft if left_blinker else TurnDirection.turnRight
    hidden = self.turn_direction != side  # by a car in the blind spot
    self.wait_hidden_frames = self.wait_hidden_frames + 1 if hidden else 0
    if side == TurnDirection.none or not self.wait_for_stops:
      self.hint_given = side  # switched on in mid-turn: the hint stays
      self.waiting = False
      return
    # standing, or hidden for half a second: judged afresh (a queue before a red light, a car beside us on the way to it)
    if v_ego < LANE_TURN_PAUSE_STOPPED_SPEED or self.wait_hidden_frames >= LANE_TURN_WAIT_CLEAR_FRAMES:
      self.hint_given = TurnDirection.none
    if self.hint_given != side:
      # never while standing or creeping: a hint at standstill made the car creep at a red light (route 000001a9)
      starts = self.wait_clear_frames >= LANE_TURN_WAIT_CLEAR_FRAMES and v_ego > LANE_TURN_PAUSE_RESUME_SPEED and not hidden
      self.hint_given = side if starts else TurnDirection.none
    self.waiting = self.hint_given == TurnDirection.none

  def get_turn_direction(self):
    if not self.enabled:
      return TurnDirection.none
    return self.turn_direction
