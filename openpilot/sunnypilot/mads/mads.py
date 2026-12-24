"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import log, custom

from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake, read_steering_mode_param, MADS_NO_ACC_MAIN_BUTTON
from openpilot.sunnypilot.mads.state import StateMachine, GEARS_ALLOW_PAUSED_SILENT

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
ButtonType = structs.CarState.ButtonEvent.Type
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel

SET_SPEED_BUTTONS = (ButtonType.accelCruise, ButtonType.resumeCruise, ButtonType.decelCruise, ButtonType.setCruise)
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)

# Consecutive 100Hz loops of panda/selfdrived lateral disagreement tolerated before disengaging.
# Anchored to SubMaster's 1.0s alive tolerance for the 10Hz pandaStates stream: any pure pipeline
# stall long enough to trip this guard independently raises commIssue, so a solo fire can only mean
# genuine fresh disagreement — while still leaving ~0.9s of margin before the Toyota EPS's measured
# ~2s message-dropout fault escalation.
LATERAL_MISMATCH_MAX_COUNT = 100

# HL-FIX(lkas-button): the steering-assist button during and right after startup, and while the car cannot be steered.
# The panda allows steering only on a press it saw itself. It reads no buttons before it has the car's safety mode
# (selfdrived's init sets that off), and the first camera status frame after that is only its baseline; the camera sends
# one a second. So a press counts once every panda has shown the car's mode for PANDA_SETTLE_S: two frame periods of
# 1.01 s (one frame may be lost) and a margin. The comma sees the mode up to 0.1 s late (pandaStates is 10 Hz), which only
# makes it wait longer. Two lost frames in a row defeat it: the lateral mismatch guard then ends the first steering, as it
# did before. Measured on ten starts: mode set 0.13 to 0.22 s after init, first camera frame 0.08 to 0.86 s after that.
# A press before then shows "Not Ready" and arms nothing. The wait is this camera's: for the other brands a press counts
# from the first frame the panda shows the car's mode.
PANDA_SETTLE_S = 2.2
PANDA_SETTLE_FRAMES = int(PANDA_SETTLE_S / DT_CTRL)
# the four notices are text only and stay up this long, or until they stop being true
NOTICE_S = 3.0
NOTICE_FRAMES = int(NOTICE_S / DT_CTRL)


class ModularAssistiveDrivingSystem:
  def __init__(self, selfdrive):
    self.CP = selfdrive.CP
    self.CP_SP = selfdrive.CP_SP
    self.params = selfdrive.params

    self.enabled = False
    self.active = False
    self.available = False
    self.lateral_mismatch_counter = 0
    self.allow_always = False
    self.no_main_cruise = False
    self.selfdrive = selfdrive
    self.selfdrive.enabled_prev = False
    self.state_machine = StateMachine(self)
    # HL-FIX(lkas-button)
    self.panda_frames = 0      # consecutive frames every panda has shown the car's safety mode
    self.panda_settle_frames = PANDA_SETTLE_FRAMES if self.CP.brand == "toyota" else 1
    self.early_press = False   # a press came before it could count: one "comma ready" notice is owed
    self.loading_prev = False  # the big model was loading on the frame before
    self.off_press = False     # this frame's press switches an armed steering assist off
    self.notice = None         # the notice on the screen (an EventNameSP), re-added every frame while it is due
    self.notice_frames = 0
    self.events = self.selfdrive.events
    self.events_sp = self.selfdrive.events_sp
    self.disengage_on_accelerator = Params().get_bool("DisengageOnAccelerator")
    if self.CP.brand == "hyundai":
      if self.CP.flags & (HyundaiFlags.HAS_LDA_BUTTON | HyundaiFlags.CANFD):
        self.allow_always = True
    if self.CP.brand == "tesla":
      self.allow_always = True
    if self.CP.brand == "toyota":
      # physical LDA button; stock LTA has no ACC-main requirement, so the press must not
      # be dropped by the cruiseState.available gate (else the drive's first press is
      # silently eaten). The panda LDA decode is unconditional to match — the two gates
      # must change together or the permission layers desync (EPS starvation).
      self.allow_always = True

    if self.CP.brand in MADS_NO_ACC_MAIN_BUTTON:
      self.no_main_cruise = True

    # read params on init
    self.enabled_toggle = self.params.get_bool("Mads")
    self.main_enabled_toggle = self.params.get_bool("MadsMainCruiseAllowed")
    self.steering_mode_on_brake = read_steering_mode_param(self.CP, self.CP_SP, self.params)
    self.unified_engagement_mode = self.params.get_bool("MadsUnifiedEngagementMode")
    self.main_cruise_keep_lateral = self.params.get_bool("MadsMainCruiseKeepLateral")

  def read_params(self):
    self.main_enabled_toggle = self.params.get_bool("MadsMainCruiseAllowed")
    self.unified_engagement_mode = self.params.get_bool("MadsUnifiedEngagementMode")
    self.main_cruise_keep_lateral = self.params.get_bool("MadsMainCruiseKeepLateral")

  def pedal_pressed_non_gas_pressed(self, CS: structs.CarState) -> bool:
    # ignore `pedalPressed` events caused by gas presses
    if self.events.has(EventName.pedalPressed) and not (CS.gasPressed and not self.selfdrive.CS_prev.gasPressed and self.disengage_on_accelerator):
      return True

    return False

  def paused_by_brake(self, CS: structs.CarState) -> bool:
    return bool(self.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE and
                (CS.brakePressed or CS.regenBraking or self.pedal_pressed_non_gas_pressed(CS)))

  def should_silent_lkas_enable(self, CS: structs.CarState) -> bool:
    if self.paused_by_brake(CS):
      return False

    if self.events_sp.contains_in_list(GEARS_ALLOW_PAUSED_SILENT):
      return False

    # HL-FIX(lkas-button): armed while the big model loads: no start attempt until the load ends (each one would be
    # refused with the "Big Model Loading" alert, every frame)
    if self.events.has(EventName.bigModelLoading):
      return False

    return True

  def button_ready(self) -> bool:
    # HL-FIX(lkas-button): the comma has finished starting and the panda reads the button (see PANDA_SETTLE_S)
    return bool(self.selfdrive.initialized) and self.panda_frames >= self.panda_settle_frames

  def sample_button_ready(self) -> None:
    # HL-FIX(lkas-button)
    pandas = [ps for ps in self.selfdrive.sm['pandaStates'] if ps.safetyModel not in IGNORED_SAFETY_MODES]
    car_mode = len(pandas) > 0 and all(ps.safetyModel != SafetyModel.elm327 for ps in pandas)
    self.panda_frames = min(self.panda_frames + 1, PANDA_SETTLE_FRAMES) if car_mode else 0

  def set_notice(self, name: int) -> None:
    # HL-FIX(lkas-button)
    self.notice = name
    self.notice_frames = NOTICE_FRAMES

  def update_notice(self, state_prev) -> None:
    # HL-FIX(lkas-button): once a frame, after the state machine. The two notices that describe a change of state start
    # from the change itself, so the screen never says more than what happened.
    state = self.state_machine.state
    if state_prev == State.disabled and state == State.paused and self.state_machine.armed:
      self.set_notice(EventNameSP.lkasArmed)
    elif state_prev == State.paused and state == State.disabled and self.off_press:
      self.set_notice(EventNameSP.lkasOff)

    if self.notice is None:
      return
    still_true = state == State.paused if self.notice == EventNameSP.lkasArmed else not self.enabled
    if self.notice_frames <= 0 or not still_true:
      self.notice = None
      return
    self.notice_frames -= 1
    self.events_sp.add(self.notice)

  def block_unified_engagement_mode(self) -> bool:
    # UEM disabled
    if not self.unified_engagement_mode:
      return True

    if self.enabled:
      return True

    if self.selfdrive.enabled and self.selfdrive.enabled_prev:
      return True

    return False

  def get_wrong_car_mode(self, alert_only: bool) -> None:
    if alert_only:
      if self.events.has(EventName.wrongCarMode):
        self.replace_event(EventName.wrongCarMode, EventNameSP.wrongCarModeAlertOnly)
    else:
      self.events.remove(EventName.wrongCarMode)

  def transition_paused_state(self):
    if self.state_machine.state != State.paused:
      self.events_sp.add(EventNameSP.silentLkasDisable)

  def replace_event(self, old_event: int, new_event: int):
    self.events.remove(old_event)
    self.events_sp.add(new_event)

  def data_sample(self):
    # When the safety and selfdrived do not agree on controls_allowed_lateral
    # we want to disengage sunnypilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we tolerate up to LATERAL_MISMATCH_MAX_COUNT loops (~1s, ~10 pandaStates
    # samples) of sustained disagreement before disengaging. While mismatched, the panda
    # blocks every nonzero-torque steering frame, which starves the EPS on some brands
    # (e.g. Toyota LKA_STATE dropout faults) — so this must stay well under 2s.
    if not self.active or self.selfdrive.enabled:
      self.lateral_mismatch_counter = 0
    elif any(not ps.controlsAllowedLateral for ps in self.selfdrive.sm['pandaStates']
             if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.lateral_mismatch_counter += 1
    else:
      # agreement decays the counter instead of clearing it: one-shot engagement
      # transients still drain to zero and can never accumulate into a disengagement,
      # but a persistent flickering desync (panda torque-blocking a large fraction of
      # frames with brief agreeing gaps) still trips the threshold
      self.lateral_mismatch_counter = max(0, self.lateral_mismatch_counter - 1)

  def update_events(self, CS: structs.CarState):
    if not self.selfdrive.enabled and self.enabled:
      if CS.standstill:
        if self.events.has(EventName.doorOpen):
          self.replace_event(EventName.doorOpen, EventNameSP.silentDoorOpen)
          self.transition_paused_state()
        if self.events.has(EventName.seatbeltNotLatched):
          self.replace_event(EventName.seatbeltNotLatched, EventNameSP.silentSeatbeltNotLatched)
          self.transition_paused_state()
      if self.events.has(EventName.wrongGear) and (CS.vEgo < 2.5 or CS.gearShifter == GearShifter.reverse):
        self.replace_event(EventName.wrongGear, EventNameSP.silentWrongGear)
        self.transition_paused_state()
      if self.events.has(EventName.reverseGear):
        self.replace_event(EventName.reverseGear, EventNameSP.silentReverseGear)
        self.transition_paused_state()
      if self.events.has(EventName.brakeHold):
        self.replace_event(EventName.brakeHold, EventNameSP.silentBrakeHold)
        self.transition_paused_state()
      if self.events.has(EventName.parkBrake):
        self.replace_event(EventName.parkBrake, EventNameSP.silentParkBrake)
        self.transition_paused_state()

      if self.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE:
        if CS.brakePressed or CS.regenBraking or self.pedal_pressed_non_gas_pressed(CS):
          self.transition_paused_state()

      self.events.remove(EventName.preEnableStandstill)
      self.events.remove(EventName.belowEngageSpeed)
      self.events.remove(EventName.speedTooLow)
      self.events.remove(EventName.cruiseDisabled)
      self.events.remove(EventName.manualRestart)
      self.events.remove(EventName.espActive)

    selfdrive_enable_events = self.events.has(EventName.pcmEnable) or self.events.has(EventName.buttonEnable)
    set_speed_btns_enable = any(be.type in SET_SPEED_BUTTONS for be in CS.buttonEvents)

    # wrongCarMode alert only or actively block control
    self.get_wrong_car_mode(selfdrive_enable_events or set_speed_btns_enable)

    if selfdrive_enable_events:
      if self.pedal_pressed_non_gas_pressed(CS):
        self.events_sp.add(EventNameSP.pedalPressedAlertOnly)

      if self.block_unified_engagement_mode():
        self.events.remove(EventName.pcmEnable)
        self.events.remove(EventName.buttonEnable)
    else:
      if self.main_enabled_toggle:
        if CS.cruiseState.available and not self.selfdrive.CS_prev.cruiseState.available:
          self.events_sp.add(EventNameSP.lkasEnable)

    for be in CS.buttonEvents:
      if be.type == ButtonType.cancel:
        if not self.selfdrive.enabled and self.selfdrive.enabled_prev:
          self.events_sp.add(EventNameSP.manualLongitudinalRequired)
      if be.type == ButtonType.lkas and be.pressed and (CS.cruiseState.available or self.allow_always):
        if not self.enabled and not self.button_ready():
          # HL-FIX(lkas-button): too early. Before, the enable event was raised and lost (the state machine does not
          # run before init) or, in the panda's blind second after init, armed here and not in the panda.
          if not self.CP.passive:
            self.early_press = True
            self.set_notice(EventNameSP.lkasNotReady)
        elif self.enabled:
          self.early_press = False  # HL-FIX(lkas-button): a press read once presses count: no "comma ready" is owed any more
          if self.selfdrive.enabled:
            self.events_sp.add(EventNameSP.manualSteeringRequired)
          elif not self.active and (self.state_machine.waiting() or not self.paused_by_brake(CS)):
            # HL-FIX(lkas-button): armed and not steering: the press is the off switch. Either the car cannot be steered
            # right now (Park, Reverse, parking brake, door, belt, brake hold, the big model loading), or it starts by
            # itself as soon as nothing refuses (this frame, or after a fault). Under the rule below the press asked to
            # start steering, was refused, and steering assist could not be switched off while parked.
            self.events_sp.add(EventNameSP.lkasDisable)
            self.off_press = True
          elif not self.active:
            # enabled but paused (e.g. after reverse gear): the driver's press means
            # "start steering", not "turn MADS off" — without this, re-engaging from a
            # pause takes two presses (the first silently disables, the second enables)
            # HL-FIX(lkas-button): left for the one pause a press can end, the driver's own brake in pause-on-brake mode
            self.events_sp.add(EventNameSP.lkasEnable)
          else:
            self.events_sp.add(EventNameSP.lkasDisable)
        else:
          self.early_press = False  # HL-FIX(lkas-button)
          self.events_sp.add(EventNameSP.lkasEnable)

    if not CS.cruiseState.available and not self.no_main_cruise:
      self.events.remove(EventName.buttonEnable)
      # main cruise going unavailable normally disables lateral (master off). With
      # main_cruise_keep_lateral, main cruise controls longitudinal only and lateral
      # stays engaged — the panda skips its acc_main-off revoke to match (helpers.py).
      if self.selfdrive.CS_prev.cruiseState.available and not self.main_cruise_keep_lateral:
        self.events_sp.add(EventNameSP.lkasDisable)

    if self.steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE:
      if self.pedal_pressed_non_gas_pressed(CS):
        if self.enabled:
          self.events_sp.add(EventNameSP.lkasDisable)
        else:
          # block lkasEnable if being sent, then send pedalPressedAlertOnly event
          if self.events_sp.contains(EventNameSP.lkasEnable):
            self.events_sp.remove(EventNameSP.lkasEnable)
            self.events_sp.add(EventNameSP.pedalPressedAlertOnly)

    # HL-FIX(lkas-button): the start right after the big model's load gets the "on" chime (the driver armed it seconds
    # ago, in Drive); every other start from paused stays silent, as before
    loading = self.events.has(EventName.bigModelLoading)
    if self.should_silent_lkas_enable(CS):
      if self.state_machine.state == State.paused:
        self.events_sp.add(EventNameSP.lkasEnable if self.loading_prev else EventNameSP.silentLkasEnable)
    self.loading_prev = loading

    # HL-FIX(lkas-button): after a press that came too early, say once when a press will count and steering can start
    if self.early_press and self.button_ready() and not loading:
      self.early_press = False
      if not self.enabled:
        self.set_notice(EventNameSP.lkasReady)

    if self.lateral_mismatch_counter >= LATERAL_MISMATCH_MAX_COUNT:
      self.events_sp.add(EventNameSP.controlsMismatchLateral)

    self.events.remove(EventName.pcmDisable)
    self.events.remove(EventName.buttonCancel)
    self.events.remove(EventName.pedalPressed)
    self.events.remove(EventName.wrongCruiseMode)

  def update(self, CS: structs.CarState):
    if not self.enabled_toggle:
      return

    self.data_sample()
    self.sample_button_ready()  # HL-FIX(lkas-button)

    self.off_press = False  # HL-FIX(lkas-button)
    self.update_events(CS)

    state_prev = self.state_machine.state
    if not self.CP.passive and self.selfdrive.initialized:
      self.enabled, self.active = self.state_machine.update()
    self.update_notice(state_prev)  # HL-FIX(lkas-button)

    # Copy of previous SelfdriveD states for MADS events handling
    self.selfdrive.enabled_prev = self.selfdrive.enabled
