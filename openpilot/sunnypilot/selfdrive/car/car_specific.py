"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import log, custom
from opendbc.car import structs

from opendbc.car.chrysler.values import RAM_DT
from opendbc.sunnypilot.car.toyota.angle_limit import angle_limit_code, latched_angle_limit  # HL-FEAT(angle-limit)
from opendbc.sunnypilot.car.toyota.torque_cap import (TORQUE_CAP_BASE, TORQUE_CAP_ENDED_STATES, torque_cap_code,  # HL-FEAT(torque-cap)
                                                      torque_cap_from_safety_param)
from opendbc.sunnypilot.car.toyota.wheel_limit import WHEEL_LIMIT_BASE, latched_wheel_limit, wheel_limit_code  # HL-FEAT(wheel-limit)
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.angle_steer.rules import angle_steer_by_switch  # HL-FEAT(angle-limit)
from openpilot.sunnypilot.selfdrive.car.brake_hold_resume import BrakeHoldResume
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter

# HL-FEAT(torque-cap): the steering torque limit's notices, in selfdrived frames (100 Hz)
TORQUE_CAP_START_FRAMES = int(6. / DT_CTRL)  # armed or held, at the start of a drive with the setting above 1500
TORQUE_CAP_ENDED_FRAMES = int(5. / DT_CTRL)  # "set back to 1500", from the first frame cap 1 reports an ended state

# HL-FEAT(bsm-approaching) tuning. Runs at selfdrived rate (100Hz).
BSM_APPROACHING_MIN_SPEED = 5.0   # m/s (~11 mph); the radar itself only reports above ~10 mph
BSM_REARM_FRAMES = 100            # a side must be clear this long (1s) before it can chime again
BSM_CHIME_HOLD_FRAMES = 150       # keep the alert up 1.5s per threat
BSM_RETRIGGER_GAP_FRAMES = 15     # drop the alert this long when a new threat lands mid-hold: soundd
                                  # replays only on alert identity change, so without the gap a second
                                  # approach during the hold would be visually merged and audibly silent
BSM_PARAM_READ_FRAMES = 100       # re-read the toggle every 1s


def stored_torque_cap_code(params) -> int:
  """HL-FEAT(torque-cap): the latch code of the stored ToyotaSteerTorqueMax (torque_cap_code: 1..46 for a value the start
  latch would raise to, else 0), for the held notice. A value the latch never raises to (1500, off the grid of 50, above
  3800) means no notice, like an unreadable one (a params object without get, a key the params library does not know):
  a notice never stops selfdrived starting"""
  try:
    return torque_cap_code(params.get("ToyotaSteerTorqueMax", return_default=True))
  except Exception:
    return 0


def stored_angle_limit_code(params) -> int:
  """HL-FEAT(angle-limit): the same for the stored ToyotaAngleSteeringForce, and for ToyotaAngleSteeringWheel
  (HL-FEAT(wheel-limit)): above 0 when either asks for more than the standard limit"""
  try:
    return max(angle_limit_code(params.get("ToyotaAngleSteeringForce", return_default=True)),
               wheel_limit_code(params.get("ToyotaAngleSteeringWheel", return_default=True)))
  except Exception:
    return 0


class CarSpecificEventsSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None):
    self.CP = CP
    self.CP_SP = CP_SP
    self.params = params or Params()

    self.low_speed_alert = False

    self.frame = 0
    self.bsm_alert_enabled = self.params.get_bool("BsmApproachingAlert")
    self.bsm_hold_frames = {"left": 0, "right": 0}
    self.bsm_gap_frames = 0
    self.bsm_cond_prev = {"left": False, "right": False}
    # start re-armed so the first approach of a drive chimes
    self.bsm_clear_frames = {"left": BSM_REARM_FRAMES, "right": BSM_REARM_FRAMES}

    # HL-FEAT(brake-hold): inert unless the car start latched ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD
    self.brake_hold = BrakeHoldResume(CP, CP_SP)

    # HL-FEAT(torque-cap): the steering torque limit's notices. Toyota only: bits 7-12 carry the limit in Toyota's
    # safetyParam layout alone. Due when this start latched a raised L, or when the stored setting (read once, only if
    # the start latched 1500) is one the latch raises to. Inert otherwise: nothing is raised
    self.sd = None
    self.torque_cap_limit = TORQUE_CAP_BASE
    self.wheel_limit = WHEEL_LIMIT_BASE  # HL-FEAT(wheel-limit): its notices are these too, on a drive steered by angle
    stored_limit_code = stored_torque_cap_code
    if CP.brand == 'toyota':
      self.torque_cap_limit = torque_cap_from_safety_param(CP_SP.safetyParam)
      # HL-FEAT(angle-limit): on a drive steered by angle those bits and these notices are the angle force limit's
      if angle_steer_by_switch(CP, CP_SP):
        self.torque_cap_limit = latched_angle_limit(CP_SP)
        self.wheel_limit = latched_wheel_limit(CP_SP)  # HL-FEAT(wheel-limit)
        stored_limit_code = stored_angle_limit_code
    self.torque_cap_due = CP.brand == 'toyota' and (self.torque_cap_limit > TORQUE_CAP_BASE or self.wheel_limit > WHEEL_LIMIT_BASE or
                                                    stored_limit_code(self.params) > 0)
    self.torque_cap_start_frames = 0
    self.torque_cap_ended_frames = 0
    self.torque_cap_ended = (False, False)  # HL-FEAT(wheel-limit): which of the two raises has ended, force and wheel

  def attach_selfdrived(self, selfdrived) -> None:
    """HL-FEAT(brake-hold): the hand-back reads selfdrived's state (enabled, pandaStates, events_prev, live
    DisengageOnAccelerator). HL-FEAT(torque-cap): the notices read cap 1's limit state from its sm (carControlSP)"""
    self.brake_hold.attach(selfdrived)
    self.sd = selfdrived

  def update_torque_cap_notices(self, events_sp: EventsSP) -> None:
    """HL-FEAT(torque-cap): armed or held for the first TORQUE_CAP_START_FRAMES frames they are due, then "set back to
    1500" for TORQUE_CAP_ENDED_FRAMES from the first frame cap 1 reports an ended state. The alerts' texts come from
    events.py (the number and the held reason from CP and cap 1's limit state)."""
    if not self.torque_cap_due:
      return
    if self.torque_cap_limit == TORQUE_CAP_BASE and self.wheel_limit == WHEEL_LIMIT_BASE:
      # the setting asks for a raise but this start latched 1500 (another car, or the old-panda guard): cap 1 is inert
      if self.torque_cap_start_frames < TORQUE_CAP_START_FRAMES:
        self.torque_cap_start_frames += 1
        events_sp.add(EventNameSP.torqueCapHeld)
      return
    if self.sd is None:
      return

    tc = self.sd.sm['carControlSP'].torqueCap
    ended = (tc.state in TORQUE_CAP_ENDED_STATES, bool(getattr(tc, 'wheelEnded', False)))
    if any(ended):
      self.torque_cap_start_frames = TORQUE_CAP_START_FRAMES  # the raise is over: no armed notice after this
      if ended != self.torque_cap_ended:  # HL-FEAT(wheel-limit): the other one ends later: said as well
        self.torque_cap_ended = ended
        self.torque_cap_ended_frames = 0
      if self.torque_cap_ended_frames < TORQUE_CAP_ENDED_FRAMES:
        self.torque_cap_ended_frames += 1
        events_sp.add(EventNameSP.torqueCapEnded)
    elif self.torque_cap_start_frames < TORQUE_CAP_START_FRAMES:
      # wait for cap 1's first published state: only it tells armed from held for the tune. Armed only when cap 1 raised
      # the same L the panda and the car controller latched; any other state shows nothing (no notice = no test)
      if tc.state == 'heldTune':
        self.torque_cap_start_frames += 1
        events_sp.add(EventNameSP.torqueCapHeld)
      elif (tc.limit == self.torque_cap_limit and (tc.state in ('raised', 'eased') or self.torque_cap_limit == TORQUE_CAP_BASE) and
            (self.wheel_limit == WHEEL_LIMIT_BASE or tc.wheel == self.wheel_limit)):  # HL-FEAT(wheel-limit): and the same wheel limit
        self.torque_cap_start_frames += 1
        events_sp.add(EventNameSP.torqueCapArmed)

  def steering_assist_engaged(self) -> bool:
    """HL-FEAT(slip-pause): what controlsd steers on: MADS where it is available, else openpilot itself. False before
    selfdrived is attached."""
    if self.sd is None:
      return False
    mads = self.sd.mads
    return bool(mads.active if mads.enabled_toggle else self.sd.active)

  def update_slip_pause_alerts(self, CS_SP, events_sp: EventsSP) -> None:
    """HL-FEAT(slip-pause): the two alerts of the car port's slip indicator rule (opendbc
    sunnypilot/car/toyota/slip_pause.py). Both results are False with the SlipPause setting off and on every car without
    the rule, so nothing is raised there. "Steering Paused" only while steering assist is engaged: with it off there is
    nothing to pause. A carStateSP without the two fields (None, or a stand-in) raises nothing."""
    if getattr(CS_SP, "slipCancel", False):
      events_sp.add(EventNameSP.slipCruiseCanceled)
    if getattr(CS_SP, "slipPause", False) and self.steering_assist_engaged():
      events_sp.add(EventNameSP.slipSteeringPaused)

  def update(self, CS: structs.CarState, CS_SP, events: Events):
    events_sp = EventsSP()

    self.frame += 1
    if self.frame % BSM_PARAM_READ_FRAMES == 0:
      self.bsm_alert_enabled = self.params.get_bool("BsmApproachingAlert")

    if self.CP.brand == 'chrysler':
      if self.CP.carFingerprint in RAM_DT:
        # remove belowSteerSpeed event from CarSpecificEvents as RAM_DT uses a different logic
        if events.has(EventName.belowSteerSpeed):
          events.remove(EventName.belowSteerSpeed)

        # TODO-SP: use if/elif to have the gear shifter condition takes precedence over the speed condition
        # TODO-SP: add 1 m/s hysteresis
        if CS.vEgo >= self.CP.minEnableSpeed:
          self.low_speed_alert = False
        if self.CP.minEnableSpeed >= 14.5 and CS.gearShifter != GearShifter.drive:
          self.low_speed_alert = True
      if self.low_speed_alert:
        events.add(EventName.belowSteerSpeed)

    elif self.CP.brand == 'toyota':
      if self.CP.openpilotLongitudinalControl:
        if CS.cruiseState.standstill and not CS.brakePressed and self.CP_SP.enableGasInterceptor:
          if events.has(EventName.resumeRequired):
            events.remove(EventName.resumeRequired)

      # HL-FEAT(brake-hold): hand-back from the PCM's standstill hold, see brake_hold_resume.py
      self.brake_hold.update(CS, CS_SP, events, events_sp)

      # HL-FEAT(torque-cap): the steering torque limit's start and end notices
      self.update_torque_cap_notices(events_sp)

      # HL-FEAT(slip-pause): "Slippery Road" while steering is paused, and when cruise is cancelled
      self.update_slip_pause_alerts(CS_SP, events_sp)

      # HL-FEAT(bsm-approaching): audible alert when the driver signals toward a side where the
      # factory BSM radar flags a fast-APPROACHING vehicle (closing from the rear quarter, not
      # yet adjacent). Upstream already folds APPROACHING into left/rightBlindspot for
      # lane-change blocking; this is the audible counterpart for driver-initiated merges,
      # keyed on APPROACHING alone so it stays quiet about visible adjacent traffic.
      # Edge-triggered per side with a re-arm dwell: one chime per approach, not a continuous
      # nag. A new threat landing while the alert is already up forces a short alert gap so
      # the sound replays (soundd keys on alert identity) — every threat gets its own chime.
      if self.bsm_alert_enabled and CS_SP is not None:
        for side, blinker, approaching in (("left", CS.leftBlinker, CS_SP.leftBlindspotApproaching),
                                           ("right", CS.rightBlinker, CS_SP.rightBlindspotApproaching)):
          cond = blinker and approaching and CS.vEgo > BSM_APPROACHING_MIN_SPEED
          if cond and not self.bsm_cond_prev[side] and self.bsm_clear_frames[side] >= BSM_REARM_FRAMES:
            if self.bsm_gap_frames > 0 or any(self.bsm_hold_frames.values()):
              self.bsm_gap_frames = BSM_RETRIGGER_GAP_FRAMES
            self.bsm_hold_frames[side] = BSM_CHIME_HOLD_FRAMES
          self.bsm_clear_frames[side] = 0 if cond else min(self.bsm_clear_frames[side] + 1, BSM_REARM_FRAMES)
          self.bsm_cond_prev[side] = cond

      if self.bsm_gap_frames > 0:
        self.bsm_gap_frames -= 1
      elif any(self.bsm_hold_frames.values()):
        for side in ("left", "right"):
          if self.bsm_hold_frames[side] > 0:
            self.bsm_hold_frames[side] -= 1
        events_sp.add(EventNameSP.bsmApproaching)

    return events_sp
