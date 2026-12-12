"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom

from openpilot.common.constants import CV
from openpilot.common.params import Params

TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
# HL-FEAT(lane-turn-pause): LaneTurnPauseWhileStopped (sunnylink Steering page, default off) pauses the turn hint once the car
# is stopped: latched below 0.3 m/s (~0.7 mph, the wheel-speed floor), released only above 1.0 m/s (~2.2 mph, twice the
# 0.5 m/s creep that a turn-hint "go" caused at a red light on route 000001a9). While paused the direction is none, so the
# model gets no turn desire and the "Turning Left/Right" notice is hidden; the first frame past 1.0 m/s is a fresh turn pulse
LANE_TURN_PAUSE_PARAM = "LaneTurnPauseWhileStopped"
LANE_TURN_PAUSE_STOPPED_SPEED = 0.3
LANE_TURN_PAUSE_RESUME_SPEED = 1.0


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

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    self.pause_while_stopped = self.params.get_bool(LANE_TURN_PAUSE_PARAM)  # HL-FEAT(lane-turn-pause): every 50 calls (~2.5 s)
    value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.lane_turn_value = min(float(LANE_CHANGE_SPEED_MIN), value)

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def update_lane_turn(self, blindspot_left: bool, blindspot_right: bool, left_blinker: bool, right_blinker: bool, v_ego: float) -> None:
    if left_blinker and not right_blinker and v_ego < self.lane_turn_value and not blindspot_left:
      self.turn_direction = TurnDirection.turnLeft
    elif right_blinker and not left_blinker and v_ego < self.lane_turn_value and not blindspot_right:
      self.turn_direction = TurnDirection.turnRight
    else:
      self.turn_direction = TurnDirection.none

    # HL-FEAT(lane-turn-pause): switch off clears the pause; stopped sets it; past the resume speed clears it
    if not self.pause_while_stopped or v_ego > LANE_TURN_PAUSE_RESUME_SPEED:
      self.stopped_pause = False
    elif v_ego < LANE_TURN_PAUSE_STOPPED_SPEED:
      self.stopped_pause = True
    if self.stopped_pause:
      self.turn_direction = TurnDirection.none

  def get_turn_direction(self):
    if not self.enabled:
      return TurnDirection.none
    return self.turn_direction
