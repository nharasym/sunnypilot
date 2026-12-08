"""
HL-FEAT(brake-hold): openpilot's side of the Toyota standstill brake hold.

When openpilot has stopped the car and the driver presses the brake, openpilot disengages as always and the PCM keeps
the car in its own hold (CRUISE_STATE 7, cruise still on); the car controller no longer cancels cruise during that hold.
The driver leaves it with RES or the accelerator. The panda grants controls_allowed on that exit under the rule in
opendbc/sunnypilot/car/toyota/brake_hold.py (its Python twin publishes CarStateSP.brakeHoldExitGrant), and this hook
then re-engages openpilot through stock pcmEnable, but only once the panda reports its own grant.

Per selfdrived frame, called from CarSpecificEventsSP (Toyota branch) before the state machine:
  ARM      on the driver's brake press at a standstill that ends an engaged openpilot with PCM cruise on. Nothing else
           arms it: a fault, door, belt or cruise-off disengagement keeps today's behavior.
  DISARM   on cruise off, door, belt, park brake, a gear out of D, any soft or immediate disable event (this frame's
           events so far or the last frame's), openpilot coming back some other way, the PCM leaving the hold without a
           grant within GRANT_WAIT_FRAMES, or no hold within 1 s of arming.
  WINDOW   a grant opens a 0.5 s window. Inside it, with the brake up and cruise on, pcmEnable is added only when a
           pandaStates received after the grant frame shows every non-silent panda allowed, at least one such panda
           exists, and a pandaStates since arming showed the panda NOT allowed (so the confirmation is the panda's fresh
           grant, not a stale true). Any brake press, cruise off or blocking NO_ENTRY closes the window. The PCM's exit
           from the hold with a blocking NO_ENTRY present ends the hand-back on that frame (no window, whenever the grant
           comes). Blocking NO_ENTRY: any NO_ENTRY event other than pedalPressed, in this frame's events so far or the
           last frame's (the stock state machine would refuse the engage anyway).
  READY    published as selfdriveStateSP.brakeHoldReady (-> CarControlSP.brakeHoldReady): true only while armed or while
           the window is open. The car controller holds the cancel back only while it is set (and its own checks agree),
           so any stand-down here (a disarm, DisengageOnAccelerator, a NO_ENTRY at the exit) gives today's cancel.
  CUES     brakeHoldWaiting (silent) replaces resumeRequired while armed in the hold, brakeHoldUnavailable ("drive
           manually", silent) in its place while a blocking NO_ENTRY is present; brakeHoldResumed once per hand-back;
           whenever the PCM holds in 7 with openpilot off and the brake up (armed or not), from 150 s after the stop's
           FIRST standstill frame brakeHoldPressBrake (repeating prompt), from 165 s brakeHoldPressBrakeNow (repeating
           critical). The car's own hold may time out (Toyota's manual: about 3 minutes, unmeasured here).
  INERT    whenever selfdrived's live DisengageOnAccelerator is on, except for the Press Brake warnings (the panda's
           grant is then the harmless side: with ready down the car controller's cancel ends cruise ~0.2 s after the
           exit).
Every attempt is logged with cloudlog.event("brake_hold", ...) and the reason it ended.
"""
from typing import Any

from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_WAIT_FRAMES
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = car.CarState.GearShifter
SafetyModel = car.CarParams.SafetyModel

IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)  # as selfdrived.py
DRIVE_GEARS = (GearShifter.drive, GearShifter.eco, GearShifter.sport, GearShifter.manumatic, GearShifter.low,
               GearShifter.brake)  # opendbc toyota carcontroller HUD_DRIVABLE_GEARS
DISARM_EVENT_TYPES = (ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE)

WINDOW_FRAMES = int(0.5 / DT_CTRL)          # re-engage window after a grant
HOLD_ENTRY_FRAMES = int(1.0 / DT_CTRL)      # the PCM enters 7 within 30-60 ms of the press (logged)
GRANT_WAIT_FRAMES = BRAKE_HOLD_GRANT_WAIT_FRAMES  # the RES grant can come this long after the exit (same as the car controller)
RESUMED_FRAMES = int(2.0 / DT_CTRL)         # "openpilot resumed" stays up this long
PRESS_BRAKE_FRAMES = int(150. / DT_CTRL)    # from the stop's first standstill frame
PRESS_BRAKE_NOW_FRAMES = int(165. / DT_CTRL)
STOP_END_SPEED = 0.5                        # m/s: a creep below this does not start a new stop (timer keeps running)


class BrakeHoldResume:
  def __init__(self, CP: car.CarParams, CP_SP: custom.CarParamsSP):
    self.enabled = (CP.brand == 'toyota' and CP.openpilotLongitudinalControl and
                    bool(CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD))
    self.sd: Any = None  # selfdrived, attached after it builds CarSpecificEventsSP

    self.armed = False
    self.arm_frame = 0
    self.hold_seen = False
    self.off_seen = False
    self.panda_off_seen = False
    self.exit_frame: int | None = None
    self.window = 0
    self.window_final = False  # the one extra frame after a pcmEnable on the window's last frame
    self.grant_frame = 0
    self.pcm_enable_sent = False
    self.resumed_frames = 0
    self.brake_prev = False
    self.standstill_frame: int | None = None
    self.warning = 0  # 0 none, 1 press brake, 2 press brake now (for the log)
    self.ready = False  # published (published_ready): selfdriveStateSP.brakeHoldReady -> CarControlSP.brakeHoldReady
    self.ready_frame = -1

  def attach(self, selfdrived) -> None:
    self.sd = selfdrived

  def published_ready(self, frame: int) -> bool:
    """selfdriveStateSP.brakeHoldReady: this frame's decision only. selfdrived skips the car events (and this hook) on a
    frame with invalid CAN; that frame then reads as not ready, and the next one disarms on canError."""
    return self.ready and self.ready_frame == frame

  # ---------------------------------------------------------------------------------------------------- helpers

  def _log(self, action: str, **kw) -> None:
    cloudlog.event("brake_hold", action=action, frame=self.sd.sm.frame if self.sd is not None else -1, **kw)

  def _end(self, reason: str, force_log: bool = False) -> None:
    if self.armed or self.window > 0 or force_log:
      self._log("end", reason=reason, armed=self.armed, window=self.window, pcm_enable_sent=self.pcm_enable_sent)
    self.armed = False
    self.window = 0
    self.window_final = False
    self.exit_frame = None
    self.pcm_enable_sent = False

  def _pandas_allowed(self) -> bool:
    """at least one non-silent panda, and every non-silent panda allows controls"""
    states = [ps for ps in self.sd.sm['pandaStates'] if ps.safetyModel not in IGNORED_SAFETY_MODES]
    return len(states) > 0 and all(ps.controlsAllowed for ps in states)

  def _panda_confirms(self) -> bool:
    # a brake press after the grant closes the window, so a report newer than the grant is newer than every press
    return self.panda_off_seen and self._pandas_allowed() and self.sd.sm.recv_frame['pandaStates'] > self.grant_frame

  def _present(self, events: Events) -> set[int]:
    """this frame's events so far (car, DM, startup: added before this hook) and the last frame's full list (the
    process, comm and other checks selfdrived adds after this hook)"""
    return set(events.names) | set(self.sd.events_prev)

  @staticmethod
  def _blocking_no_entry(present: set[int]) -> list[int]:
    """NO_ENTRY events that would refuse the engage; pedalPressed is the brake press that started all this"""
    return sorted(e for e in present if e != EventName.pedalPressed and ET.NO_ENTRY in EVENTS.get(e, {}))

  def _disarm_reason(self, CS, frame: int, present: set[int]) -> str | None:
    if not CS.cruiseState.enabled:
      return "cruise_off"
    if CS.doorOpen:
      return "door"
    if CS.seatbeltUnlatched:
      return "belt"
    if CS.parkingBrake:
      return "park_brake"
    if CS.gearShifter not in DRIVE_GEARS:
      return "gear"
    if any(any(et in EVENTS.get(e, {}) for et in DISARM_EVENT_TYPES) for e in present):
      return "disable_event"
    if self.off_seen and self.sd.enabled:
      return "reengaged_otherwise"
    if not self.hold_seen and frame - self.arm_frame > HOLD_ENTRY_FRAMES:
      return "no_hold_entry"
    if self.exit_frame is not None and frame - self.exit_frame > GRANT_WAIT_FRAMES:
      return "exit_without_grant"
    return None

  # ---------------------------------------------------------------------------------------------------- update

  def update(self, CS, CS_SP, events: Events, events_sp: EventsSP) -> None:
    if not self.enabled or self.sd is None:
      self.ready = False
      return
    sd = self.sd
    frame = sd.sm.frame
    self.ready_frame = frame

    brake_edge = CS.brakePressed and not self.brake_prev
    self.brake_prev = CS.brakePressed

    # D2: the 150 s warning counts from the first standstill frame of this stop, engaged or not
    if CS.vEgo > STOP_END_SPEED:
      self.standstill_frame = None
    elif CS.standstill and self.standstill_frame is None:
      self.standstill_frame = frame

    pcm_hold = CS.cruiseState.enabled and CS.cruiseState.standstill
    blocking: list[int] = []
    if sd.disengage_on_accelerator:
      self._end("disengage_on_accelerator")
      self.resumed_frames = 0
    else:
      present = self._present(events)
      blocking = self._blocking_no_entry(present)
      self._update_hand_back(CS, CS_SP, events, frame, brake_edge, pcm_hold, present, blocking)

    self._update_cues(CS, events, events_sp, frame, pcm_hold, blocking)
    self.ready = self.armed or self.window > 0

  def _update_hand_back(self, CS, CS_SP, events: Events, frame: int, brake_edge: bool, pcm_hold: bool,
                        present: set[int], blocking: list[int]) -> None:
    sd = self.sd
    grant = CS_SP is not None and CS_SP.brakeHoldExitGrant

    # ARM: the driver's own brake press ends an engaged openpilot at a standstill with PCM cruise on. sd.enabled is
    # still the previous frame's state here (the state machine runs after the events)
    if brake_edge and CS.standstill and CS.cruiseState.enabled and sd.enabled and not self.armed and self.window == 0:
      self.armed = True
      self.arm_frame = frame
      self.hold_seen = pcm_hold
      self.off_seen = False
      self.panda_off_seen = False
      self.exit_frame = None
      self.pcm_enable_sent = False
      self._log("armed", standstill_s=round((frame - (self.standstill_frame or frame)) * DT_CTRL, 2))

    if self.armed:
      self.hold_seen = self.hold_seen or pcm_hold
      self.off_seen = self.off_seen or not sd.enabled
      if sd.sm.recv_frame['pandaStates'] > self.arm_frame and not self._pandas_allowed():
        self.panda_off_seen = True
      if self.hold_seen and not pcm_hold and self.exit_frame is None:
        self.exit_frame = frame

      granted = grant and self.hold_seen and not CS.brakePressed
      if blocking and (self.exit_frame is not None or granted):
        # the PCM left its hold while the state machine would refuse the engage: stand down on the exit frame itself, before
        # any grant (the RES grant can trail the exit by up to GRANT_WAIT_FRAMES), so the car controller never starts its
        # grace and its cancel counts from the exit as today
        self._log("no_entry", events=[int(e) for e in blocking])
        self._end("no_entry_at_grant" if granted else "no_entry_at_exit")
      elif granted:
        self.armed = False
        self.exit_frame = None
        self.window = WINDOW_FRAMES
        self.window_final = False
        self.grant_frame = frame
        self._log("grant", gas=CS.gasPressed)
      else:
        reason = self._disarm_reason(CS, frame, present)
        if reason is not None:
          self._end(reason)

    if self.window > 0:
      if self.pcm_enable_sent and sd.enabled:
        self._log("resumed", wait_frames=frame - self.grant_frame)
        self.resumed_frames = RESUMED_FRAMES
        self.window = 0
        self.window_final = False
        self.pcm_enable_sent = False
      elif CS.brakePressed:
        self._end("brake")
      elif not CS.cruiseState.enabled:
        self._end("cruise_off")
      elif sd.enabled:
        self._end("reengaged_otherwise")
      elif blocking:
        self._log("no_entry", events=[int(e) for e in blocking])
        self._end("no_entry")
      elif self.window_final:
        self._end("window_timeout", force_log=True)  # the pcmEnable on the last frame did not engage
      else:
        added = False
        if self._panda_confirms():
          events.add(EventName.pcmEnable)
          self.pcm_enable_sent = True
          added = True
        self.window -= 1
        if self.window == 0:
          if added:
            self.window = 1  # one more frame to see the engage this pcmEnable starts (its cue, its log line)
            self.window_final = True
          else:
            self._end("window_timeout" if self.panda_off_seen else "window_timeout_no_panda_revoke", force_log=True)

  def _update_cues(self, CS, events: Events, events_sp: EventsSP, frame: int, pcm_hold: bool, blocking: list[int]) -> None:
    sd = self.sd
    # Press Brake: whenever the PCM holds with openpilot off and the brake up, armed or not (belt and braces: the hold
    # should only last while armed, but the car's own hold can time out whatever openpilot thinks)
    warning = 0
    if pcm_hold and not sd.enabled and not CS.brakePressed and self.standstill_frame is not None:
      stopped = frame - self.standstill_frame
      warning = 2 if stopped >= PRESS_BRAKE_NOW_FRAMES else 1 if stopped >= PRESS_BRAKE_FRAMES else 0
    if warning != self.warning:
      if warning > self.warning:
        self._log("press_brake_warning", level=warning, armed=self.armed)
      self.warning = warning

    in_armed_hold = self.armed and pcm_hold and not sd.enabled
    if in_armed_hold and events.has(EventName.resumeRequired):
      events.remove(EventName.resumeRequired)
    if warning == 2:
      events_sp.add(EventNameSP.brakeHoldPressBrakeNow)
    elif warning == 1:
      events_sp.add(EventNameSP.brakeHoldPressBrake)
    elif in_armed_hold:
      events_sp.add(EventNameSP.brakeHoldUnavailable if blocking else EventNameSP.brakeHoldWaiting)

    if self.resumed_frames > 0:
      if sd.enabled and not CS.brakePressed:
        events_sp.add(EventNameSP.brakeHoldResumed)
        self.resumed_frames -= 1
      else:
        self.resumed_frames = 0
