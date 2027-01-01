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
# 00000232). With the switch on a hint that is about to start waits while the plan, made without it, slows to a stop. A hint already given
# is never taken back.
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
    self.hint_given = False
    self.waiting = False
    self.wait_clear_frames = 0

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

    self._update_wait(v_ego, plan_v)  # HL-FEAT(lane-turn-wait)
    if self.waiting:
      self.turn_direction = TurnDirection.none

    # HL-FEAT(lane-turn-pause): switch off clears the pause; stopped sets it; past the resume speed clears it
    if not self.pause_while_stopped or v_ego > LANE_TURN_PAUSE_RESUME_SPEED:
      self.stopped_pause = False
    elif v_ego < LANE_TURN_PAUSE_STOPPED_SPEED:
      self.stopped_pause = True
    if self.stopped_pause:
      self.turn_direction = TurnDirection.none

  def _update_wait(self, v_ego: float, plan_v) -> None:
    """HL-FEAT(lane-turn-wait): hold back a hint that is about to start while the plan slows to a stop"""
    if not self.wait_for_stops or self.turn_direction == TurnDirection.none:  # switch off, no signal, too fast, a car beside us
      self.hint_given = self.turn_direction != TurnDirection.none
      self.waiting = False
      self.wait_clear_frames = 0
      return
    if self.hint_given:
      return
    stops = plan_stops(plan_v, v_ego)
    if not self.waiting:
      self.waiting = bool(stops)
      self.wait_clear_frames = 0
    if self.waiting:
      self.wait_clear_frames = 0 if stops else self.wait_clear_frames + 1
      # never while standing or creeping: a hint at standstill made the car creep at a red light (route 000001a9)
      self.waiting = self.wait_clear_frames < LANE_TURN_WAIT_CLEAR_FRAMES or v_ego <= LANE_TURN_PAUSE_RESUME_SPEED
    self.hint_given = not self.waiting

  def get_turn_direction(self):
    if not self.enabled:
      return TurnDirection.none
    return self.turn_direction
