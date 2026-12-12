import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
from opendbc.car.toyota.values import ToyotaFlags  # HL-FIX(standstill-resnap): the hybrid gate; RESNAP_MAX_GO_FRAMES = the longest go that still snaps back

RESNAP_MAX_GO_FRAMES = 45  # 0.45 s at 100 Hz
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    # HL-FEAT(brake-hold): engaging at a standstill (the RES or accelerator hand-back from Toyota's hold, or any engage
    # while stopped) goes straight to stopAccel instead of ramping down from 0 at 1 m/s^3: a hybrid creeps at
    # ACCEL_CMD ~0 once the PCM is back in state 8
    self.brake_hold = CP.brand == 'toyota' and bool(CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD)
    # HL-FIX(standstill-resnap): Brake to Hold's hardware (openpilot long on a TSS2 hybrid, no SecOC, no gas interceptor)
    # without its switch. That PCM lets the car roll once ACCEL_CMD rises past ~-0.4..-0.5 at a standstill, so a short "go"
    # that began at a standstill (counted in standstill_go_frames, disarmed above RESNAP_MAX_GO_FRAMES) re-enters stopping
    # at stopAccel instead of ramping down from the last pid output at 1 m/s^3, and so does every engage at a standstill
    self.standstill_resnap = (CP.brand == 'toyota' and CP.openpilotLongitudinalControl and
                              bool(CP.flags & ToyotaFlags.TSS2) and bool(CP.flags & ToyotaFlags.HYBRID) and
                              not CP.flags & ToyotaFlags.SECOC and not CP_SP.enableGasInterceptor)
    self.standstill_go_frames = RESNAP_MAX_GO_FRAMES + 1

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    long_control_state_prev = self.long_control_state
    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.pid:  # HL-FIX(standstill-resnap): pid frames of a go begun at a standstill
      if long_control_state_prev != LongCtrlState.pid:
        self.standstill_go_frames = 1 if CS.standstill else RESNAP_MAX_GO_FRAMES + 1
      else:
        self.standstill_go_frames = min(self.standstill_go_frames + 1, RESNAP_MAX_GO_FRAMES + 1)

    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if self.brake_hold and long_control_state_prev == LongCtrlState.off and CS.standstill:  # HL-FEAT(brake-hold)
        output_accel = self.CP.stopAccel
      if self.standstill_resnap and CS.standstill and (long_control_state_prev == LongCtrlState.off or  # HL-FIX(standstill-resnap)
         (long_control_state_prev == LongCtrlState.pid and self.standstill_go_frames <= RESNAP_MAX_GO_FRAMES)):
        output_accel = self.CP.stopAccel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
