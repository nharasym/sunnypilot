"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EventsBase, Priority, ET, Alert, \
  NoEntryAlert, ImmediateDisableAlert, EngagementAlert, AlertCallbackType, wrong_car_mode_alert, NormalPermanentAlert
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import PCM_LONG_REQUIRED_MAX_SET_SPEED, CONFIRM_SPEED_THRESHOLD
from openpilot.common.hardware import HARDWARE
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.gap_lock import caution_label  # HL-FEAT(weather-caution)
from openpilot.sunnypilot.road_weather import notice as road_weather_notice  # HL-FEAT(road-weather)
from openpilot.sunnypilot.angle_steer.rules import angle_steer_route  # HL-FEAT(angle-limit)
from opendbc.sunnypilot.car.toyota.angle_limit import ANGLE_LIMIT_VALIDATED  # HL-FEAT(angle-limit)
from opendbc.sunnypilot.car.toyota.wheel_limit import WHEEL_LIMIT_BASE, WHEEL_LIMIT_VALIDATED  # HL-FEAT(wheel-limit)
from opendbc.sunnypilot.car.toyota.brake_hold import res_hand_back_supported  # HL-FEAT(brake-hold)
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_BASE, TORQUE_CAP_ENDED_STATES, TORQUE_CAP_VALIDATED, torque_cap_supported  # HL-FEAT(torque-cap)

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
EventNameSP = custom.OnroadEventSP.EventName


def weather_caution_alert(title: str) -> Alert:
  # HL-FEAT(weather-caution)
  return Alert(title, "Driving Cautiously", AlertStatus.userPrompt, AlertSize.mid, Priority.LOW, VisualAlert.none, AudibleAlert.prompt, .2)


def weather_gap_locked_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  # HL-FEAT(weather-caution): the second line names the level in force ("Slippery Roads"); without one it is left out
  return NormalPermanentAlert("Following Distance Locked", caution_label(sm), duration=2.0)


def road_weather_allowance_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  # HL-FEAT(road-weather): "Road Weather" (or "Road Weather Paused") over "2,960 Accesses Left"; silent, the lowest class
  title, left = road_weather_notice.lines(sm)
  return NormalPermanentAlert(title, left, duration=road_weather_notice.SHOW_S)


def lkas_button_notice(text: str, priority: Priority = Priority.LOW) -> Alert:
  # HL-FIX(lkas-button): one line, silent (where a chime belongs, the enable / disable event of the same press plays it).
  # MADS re-adds the event every frame for as long as the notice is due, so it ends the moment it stops being true.
  # LOW: above the startup text and "Audio Unavailable" (LOWER), under driver monitoring and every warning.
  return Alert(text, "", AlertStatus.normal, AlertSize.small, priority, VisualAlert.none, AudibleAlert.none, .2)


# get event name from enum
EVENT_NAME_SP = {v: k for k, v in EventNameSP.schema.enumerants.items()}

IS_MICI = HARDWARE.get_device_type() == 'mici'


def speed_limit_adjust_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  speedLimit = sm['longitudinalPlanSP'].speedLimit.resolver.speedLimit
  speed = round(speedLimit * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH))
  message = f'Adjusting to {speed} {"km/h" if metric else "mph"} speed limit'
  return Alert(
    message,
    "",
    AlertStatus.normal, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, 4.)


def big_model_ready_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  # HL-FEAT(ready-to-drive): the big model is live. Sound only: the visual moved to the onroad
  # startup rail, which turns green with "ready" and then names the loaded models (2026-10-05;
  # r25-r33 showed a 5 s "Ready To Drive" pop-up over the camera view with the model names).
  return Alert(
    "", "",
    AlertStatus.normal, AlertSize.none,
    Priority.LOW, VisualAlert.none, AudibleAlert.prompt, .2)


# HL-FEAT(stop-assist): plannerd re-adds stopAssist every frame while Stop Assist brakes for a planned stop and for 3 s
# after a fault; the text follows longitudinalPlanSP.stopAssist.state. Silent and small. Never raises. "Stopping" is
# LOWER so it never hides a LOW alert (DM prompts, the steer-required HUD, blind spot) for a whole approach.
def stop_assist_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  try:
    if sm['longitudinalPlanSP'].stopAssist.state == 'faulted':
      return Alert(
        "Stop Assist Off",
        "Turned off for this drive",
        AlertStatus.normal, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)
  except Exception:
    pass
  return Alert(
    "Stopping",
    "",
    AlertStatus.normal, AlertSize.small,
    Priority.LOWER, VisualAlert.none, AudibleAlert.none, .1)


# HL-FEAT(stop-sign): plannerd adds stopSign only for 3 s after "Stop Sign: Full Stop" faulted. A stop itself raises no
# alert: the stop-sign icon and its hold caption are its display (an alert would hide them on the comma four). Silent.
def stop_sign_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return Alert(
    "Stop Sign Stop Off",
    "Turned off for this drive",
    AlertStatus.normal, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)


def speed_limit_pre_active_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  speed_conv = CV.MS_TO_KPH if metric else CV.MS_TO_MPH
  v_cruise_cluster = CS.vCruiseCluster
  set_speed = sm['controlsState'].deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
  set_speed_conv = round(set_speed * speed_conv)

  speed_limit_final_last = sm['longitudinalPlanSP'].speedLimit.resolver.speedLimitFinalLast
  speed_limit_final_last_conv = round(speed_limit_final_last * speed_conv)
  alert_1_str = ""
  alert_size = AlertSize.small

  if CP.openpilotLongitudinalControl and CP.pcmCruise:
    # PCM long
    cst_low, cst_high = PCM_LONG_REQUIRED_MAX_SET_SPEED[metric]
    pcm_long_required_max = cst_low if speed_limit_final_last_conv < CONFIRM_SPEED_THRESHOLD[metric] else cst_high
    pcm_long_required_max_set_speed_conv = round(pcm_long_required_max * speed_conv)
    speed_unit = "km/h" if metric else "mph"

    alert_1_str = f"Speed Limit Assist: set to {pcm_long_required_max_set_speed_conv} {speed_unit} to engage"
  else:
    if IS_MICI:
      if set_speed_conv < speed_limit_final_last_conv:
        alert_1_str = "Press + to confirm speed limit"
      elif set_speed_conv > speed_limit_final_last_conv:
        alert_1_str = "Press - to confirm speed limit"
    else:
      alert_size = AlertSize.none

  return Alert(
    alert_1_str,
    "",
    AlertStatus.normal, alert_size,
    Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleLow, .1)


# HL-FEAT(brake-hold): keyed by IS_MICI, the comma four (mici) gets shorter strings. "waiting_gas": cars without the RES
# hand-back (angle-control LTA and the others res_hand_back_supported() rules out) must not be told to press Resume.
# "unavailable": the hold goes on but a NO_ENTRY event would refuse openpilot's return (e.g. driver monitoring's lockout)
BRAKE_HOLD_TEXT = {
  True: {
    "waiting": ("Holding: Resume or Gas",),
    "waiting_gas": ("Holding: Press Gas",),
    "unavailable": ("Holding: drive manually",),
    "press": ("Press Brake", "Hold may end soon"),
    "press_now": ("Press Brake Now", "Car may creep"),
  },
  False: {
    "waiting": ("Holding: press Resume or accelerator",),
    "waiting_gas": ("Holding: press the accelerator",),
    "unavailable": ("Holding: openpilot unavailable, drive manually",),
    "press": ("Press the Brake", "The car's hold may end soon"),
    "press_now": ("PRESS THE BRAKE NOW", "The car may stop holding and creep"),
  },
}


def brake_hold_waiting_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int,
                             personality) -> Alert:
  # HL-FEAT(brake-hold): silent and LOWER, it stays up for the whole hold
  key = "waiting" if res_hand_back_supported(CP) else "waiting_gas"
  return Alert(
    BRAKE_HOLD_TEXT[IS_MICI][key][0],
    "",
    AlertStatus.normal, AlertSize.small,
    Priority.LOWER, VisualAlert.none, AudibleAlert.none, .2)


# HL-FEAT(torque-cap): the steering torque limit's start and end notices, raised by CarSpecificEventsSP
# (sunnypilot/selfdrive/car/car_specific.py), which also decides when each is due. Silent (no chime, owner answer 1) and
# LOWER like the brake-hold cues, so they never hide a warning. On the comma four (mici) the held notice puts its reason
# on a second line: as one title, "...held at 1500: panda not updated" wraps to three lines there, where the brake-hold
# notices take two; every other text here fits two title lines on the mici
def torque_cap_alert(alert_text_1: str, alert_text_2: str = "") -> Alert:
  return Alert(
    alert_text_1,
    alert_text_2,
    AlertStatus.normal, AlertSize.mid if alert_text_2 else AlertSize.small,
    Priority.LOWER, VisualAlert.none, AudibleAlert.none, .2)


def torque_cap_armed_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int,
                           personality) -> Alert:
  # HL-FEAT(torque-cap): the L cap 1 latched at this start; CarSpecificEventsSP raises this only once cap 1 published it
  limit = sm['carControlSP'].torqueCap.limit
  validated = ANGLE_LIMIT_VALIDATED if angle_steer_route(CP) else TORQUE_CAP_VALIDATED  # HL-FEAT(angle-limit)
  untested = " (untested)" if limit > validated else ""
  wheel = sm['carControlSP'].torqueCap.wheel if angle_steer_route(CP) else 0  # HL-FEAT(wheel-limit)
  if wheel > WHEEL_LIMIT_BASE:
    untested = " (untested)" if wheel > WHEEL_LIMIT_VALIDATED else untested
    return torque_cap_alert(f"Limits {limit}, {wheel}° armed{untested}" if limit > TORQUE_CAP_BASE else f"Wheel limit {wheel}° armed{untested}")
  return torque_cap_alert(f"Steering limit {limit} armed{untested}")


def torque_cap_ended_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int,
                           personality) -> Alert:
  # HL-FEAT(wheel-limit): on a drive steered by angle the wheel limit may be the one that ended, or both
  tc = sm['carControlSP'].torqueCap
  if angle_steer_route(CP) and tc.wheelEnded:
    if tc.state in TORQUE_CAP_ENDED_STATES:
      return torque_cap_alert(f"Limits set back to {TORQUE_CAP_BASE}, {WHEEL_LIMIT_BASE}°")
    return torque_cap_alert(f"Wheel limit set back to {WHEEL_LIMIT_BASE}°")
  return torque_cap_alert(f"Steering limit set back to {TORQUE_CAP_BASE}")


def torque_cap_held_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int,
                          personality) -> Alert:
  # HL-FEAT(torque-cap): the setting is above 1500 but this start latched 1500 (the latch acts on one car only, and the
  # old-panda guard holds 1500), or it latched L while cap 1 stays at 1500 for the tune (NNLC on, or a tune other than v0)
  held = f"Steering limit held at {TORQUE_CAP_BASE}"
  if angle_steer_route(CP):
    reason = "torque-like feel is on"  # HL-FEAT(angle-limit): the one thing that holds the angle force limit on an angle drive
    held = "Angle limits held"         # HL-FEAT(wheel-limit): and the wheel limit; either may be the one that is set
  elif not torque_cap_supported(CP):
    reason = "not this car"
  elif sm['carControlSP'].torqueCap.state == 'heldTune':
    reason = "steering tune"
  else:
    reason = "panda not updated"
  if IS_MICI:
    return torque_cap_alert(held, reason)
  return torque_cap_alert(f"{held}: {reason}")


class EventsSP(EventsBase):
  def __init__(self):
    super().__init__()
    self.event_counters = dict.fromkeys(EVENTS_SP.keys(), 0)

  def get_events_mapping(self) -> dict[int, dict[str, Alert | AlertCallbackType]]:
    return EVENTS_SP

  def get_event_name(self, event: int):
    return EVENT_NAME_SP[event]

  def get_event_msg_type(self):
    return custom.OnroadEventSP.Event


EVENTS_SP: dict[int, dict[str, Alert | AlertCallbackType]] = {
  # sunnypilot
  EventNameSP.lkasEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.engage),
  },

  EventNameSP.lkasDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
  },

  EventNameSP.manualSteeringRequired: {
    ET.USER_DISABLE: Alert(
      "Automatic Lane Centering is OFF",
      "Manual Steering Required",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.disengage, 1.),
  },

  EventNameSP.manualLongitudinalRequired: {
    ET.WARNING: Alert(
      "Smart/Adaptive Cruise Control: OFF",
      "Manual Speed Control Required",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.),
  },

  EventNameSP.silentLkasEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.none),
  },

  EventNameSP.silentLkasDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.none),
  },

  EventNameSP.silentBrakeHold: {
    ET.WARNING: EngagementAlert(AudibleAlert.none),
    ET.NO_ENTRY: NoEntryAlert("Brake Hold Active"),
  },

  EventNameSP.silentWrongGear: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: Alert(
      "Gear not D",
      "openpilot Unavailable",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 0.),
  },

  EventNameSP.silentReverseGear: {
    ET.PERMANENT: Alert(
      "Reverse\nGear",
      "",
      AlertStatus.normal, AlertSize.full,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .2, creation_delay=0.5),
    ET.NO_ENTRY: NoEntryAlert("Reverse Gear"),
  },

  EventNameSP.silentDoorOpen: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert("Door Open"),
  },

  EventNameSP.silentSeatbeltNotLatched: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert("Seatbelt Unlatched"),
  },

  EventNameSP.silentParkBrake: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert("Parking Brake Engaged"),
  },

  EventNameSP.controlsMismatchLateral: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Controls Mismatch: Lateral"),
    ET.NO_ENTRY: NoEntryAlert("Controls Mismatch: Lateral"),
  },

  EventNameSP.wrongCarModeAlertOnly: {
    ET.WARNING: wrong_car_mode_alert,
  },

  EventNameSP.pedalPressedAlertOnly: {
    ET.WARNING: NoEntryAlert("Pedal Pressed")
  },

  EventNameSP.laneTurnLeft: {
    ET.WARNING: Alert(
      "Turning Left",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.),
  },

  EventNameSP.laneTurnRight: {
    ET.WARNING: Alert(
      "Turning Right",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.),
  },

  EventNameSP.speedLimitActive: {
    ET.WARNING: Alert(
      "Auto adjusting to speed limit",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 5.),
  },

  EventNameSP.speedLimitChanged: {
    ET.WARNING: Alert(
      "Set speed changed",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 5.),
  },

  EventNameSP.speedLimitPreActive: {
    ET.WARNING: speed_limit_pre_active_alert,
  },

  EventNameSP.speedLimitPending: {
    ET.WARNING: Alert(
      "Auto adjusting to last speed limit",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 5.),
  },

  EventNameSP.e2eChime: {
    ET.PERMANENT: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, 3.),
  },

  EventNameSP.laneChangeRoadEdge: {
    ET.WARNING: Alert(
      "Lane Change Unavailable: Road Edge",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 0.1),
  },

  EventNameSP.bigModelReady: {
    ET.PERMANENT: big_model_ready_alert,  # HL-FEAT(ready-to-drive)
  },

  # HL-FEAT(bsm-approaching): driver signaled toward a side where the factory BSM radar
  # flags a fast-approaching vehicle. promptSingleHigh plays once per alert activation.
  # ET.PERMANENT (e2eChime precedent), NOT ET.WARNING: warnings are suppressed unless
  # openpilot/MADS is actively engaged, and this alert must also cover fully-manual and
  # MADS-paused merges. Short duration so a deliberate re-trigger gap resets the alert
  # identity and replays the sound; the hold comes from re-adding the event each frame.
  EventNameSP.bsmApproaching: {
    ET.PERMANENT: Alert(
      "Vehicle Approaching Blind Spot",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 0.1),
  },

  # HL-FIX(audio-retry): soundd has not opened the speaker within upstream's 30 s budget and is still
  # retrying (it normally recovers seconds later: the comma four's audio comes up ~52 s into a boot
  # without the eGPU dock). Upstream exited at this point and "process not running" blocked engagement;
  # now engagement is allowed and the driver is told alerts are silent until the speaker opens.
  # ET.PERMANENT so it shows engaged or not; deliberately no NO_ENTRY.
  EventNameSP.audioUnavailable: {
    ET.PERMANENT: NormalPermanentAlert("Audio Unavailable", "Alerts are silent"),
  },

  # HL-FEAT(stop-assist): ET.WARNING only (shown while engaged), so it can never block or end engagement. This entry
  # must exist: selfdrived indexes EVENTS_SP by the raw event number, and a missing one is a KeyError there.
  EventNameSP.stopAssist: {
    ET.WARNING: stop_assist_alert,
  },

  # HL-FEAT(stop-sign): ET.WARNING only, like stopAssist above (and it must exist for the same reason)
  EventNameSP.stopSign: {
    ET.WARNING: stop_sign_alert,
  },

  # HL-FEAT(brake-hold): Toyota standstill hold after the driver's brake press at an openpilot stop
  # (openpilot/sunnypilot/selfdrive/car/brake_hold_resume.py). ET.PERMANENT: openpilot is disengaged during the hold, and
  # warnings only show while engaged. No NO_ENTRY on any of them: they must never block the hand-back they describe.
  # Waiting: silent and LOWER, it stays up for the whole hold; its text depends on the car's hand-back (RES or gas only).
  EventNameSP.brakeHoldWaiting: {
    ET.PERMANENT: brake_hold_waiting_alert,
  },

  # Unavailable: in place of Waiting while a NO_ENTRY event would refuse the hand-back (final round N2): RES or the
  # accelerator then only resumes the PCM briefly before today's cancel. Silent and LOWER like Waiting; it blocks nothing.
  EventNameSP.brakeHoldUnavailable: {
    ET.PERMANENT: Alert(
      BRAKE_HOLD_TEXT[IS_MICI]["unavailable"][0],
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWER, VisualAlert.none, AudibleAlert.none, .2),
  },

  # Resumed: text only (owner decision J2), re-added for 2 s by the hook, once per hand-back
  EventNameSP.brakeHoldResumed: {
    ET.PERMANENT: Alert(
      "openpilot resumed",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .2),
  },

  # From 150 s after the stop began, brake up: the car's own hold may time out. Repeats until the brake is pressed, the
  # hold ends or openpilot takes over (owner decision D2), escalating at 165 s like the driver-monitoring ladder.
  # promptRepeat and warningSoft both play in Quiet Mode (quiet_mode.ALERTS_ALWAYS_PLAY).
  EventNameSP.brakeHoldPressBrake: {
    ET.PERMANENT: Alert(
      *BRAKE_HOLD_TEXT[IS_MICI]["press"],
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, AudibleAlert.promptRepeat, .2),
  },

  EventNameSP.brakeHoldPressBrakeNow: {
    ET.PERMANENT: Alert(
      *BRAKE_HOLD_TEXT[IS_MICI]["press_now"],
      AlertStatus.critical, AlertSize.mid,
      Priority.HIGH, VisualAlert.none, AudibleAlert.warningSoft, .2),
  },

  # HL-FEAT(torque-cap): the steering torque limit's notices (see torque_cap_alert). Armed or held for the first ~6 s of a
  # drive with the setting above 1500, "set back to 1500" for 5 s once a latch ended the raise. ET.PERMANENT, so they show
  # engaged or not, and no NO_ENTRY: they never block engagement
  EventNameSP.torqueCapArmed: {
    ET.PERMANENT: torque_cap_armed_alert,
  },

  EventNameSP.torqueCapHeld: {
    ET.PERMANENT: torque_cap_held_alert,
  },

  EventNameSP.torqueCapEnded: {
    ET.PERMANENT: torque_cap_ended_alert,
  },

  # HL-FEAT(slip-pause): the car's slip indicator paused steering or cancelled cruise (opendbc
  # sunnypilot/car/toyota/slip_pause.py); CarSpecificEventsSP raises them. ET.PERMANENT with no NO_ENTRY: they block nothing.
  # One chime each: an alert sounds once for as long as it stays the current one.
  # Paused: for as long as the pause lasts, raised only while steering assist is engaged.
  EventNameSP.slipSteeringPaused: {
    ET.PERMANENT: Alert(
      "Slippery Road",
      "Steering Paused",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, .2),
  },

  # Canceled: 3 s from the cancel request. HIGH, above the disengage chime that follows when the car's cruise goes off
  # (MID), so that chime never takes the alert's place and the driver hears this one chime, not two.
  EventNameSP.slipCruiseCanceled: {
    ET.PERMANENT: Alert(
      "Slippery Road",
      "Cruise Canceled",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.HIGH, VisualAlert.none, AudibleAlert.prompt, 3.),
  },

  # HL-FEAT(weather-caution): a caution level came into force. The planner raises the event for 5 s in one go and the alert
  # is up for as long as the event is: 5 s on the screen, one chime. ET.PERMANENT: the planner itself waits for openpilot to
  # control the speed and for the slip light to have been off for 1.5 s. LOW, under the two Slip Pause alerts above (MID and
  # HIGH), so it never takes their place and does not chime while one is up.
  EventNameSP.weatherCautionWet: {
    ET.PERMANENT: weather_caution_alert("Wet Roads"),
  },
  EventNameSP.weatherCautionIcy: {
    ET.PERMANENT: weather_caution_alert("Icy Roads"),
  },
  EventNameSP.weatherCautionSlip: {
    ET.PERMANENT: weather_caution_alert("Slippery Roads"),
  },
  EventNameSP.weatherCautionHeavyWater: {
    ET.PERMANENT: weather_caution_alert("Heavy Rain"),
  },

  # HL-FEAT(weather-caution): the distance button was pressed while the gap is locked (selfdrived raises it for that frame).
  # Silent, in place of "Following Distance: <name>": the saved setting did not change.
  EventNameSP.weatherCautionGapLocked: {
    ET.PERMANENT: weather_gap_locked_alert,
  },

  # HL-FEAT(road-weather): the month's allowance of road weather accesses is at 12,000 or more: once at the start of a
  # drive (selfdrived raises it for one frame, the alert lasts 6 s). ET.PERMANENT only: never part of engaging or not.
  EventNameSP.roadWeatherAllowance: {
    ET.PERMANENT: road_weather_allowance_alert,
  },

  # HL-FIX(lkas-button): the steering-assist button's notices (sunnypilot/mads/mads.py raises them). ET.PERMANENT only:
  # the first one shows before selfdrived's init, when no other alert type is in force, and none of them is part of
  # engaging or not.
  # A press before the comma has finished starting or before the panda reads the button: nothing was armed.
  EventNameSP.lkasNotReady: {
    ET.PERMANENT: lkas_button_notice("Not Ready"),
  },
  # Once, after such a press: a press counts now and steering can start. It comes up on the frame the big model's load
  # ends, which is the frame of the ready chime (bigModelReady, LOW, 0.2 s): LOWER, so the chime's alert stays the
  # current one for its 0.2 s and the text follows it. At the same priority the alert manager's choice between two alerts
  # that start on one frame depends on which was seen first.
  EventNameSP.lkasReady: {
    ET.PERMANENT: lkas_button_notice("comma ready", Priority.LOWER),
  },
  # The press armed steering assist: it starts by itself when the car can be steered (Drive, parking brake off, door
  # shut, belt on, big model loaded). The "on" chime comes from lkasEnable.
  EventNameSP.lkasArmed: {
    ET.PERMANENT: lkas_button_notice("Steering Assist Armed"),
  },
  # The press switched an armed steering assist off. The "off" chime comes from lkasDisable.
  EventNameSP.lkasOff: {
    ET.PERMANENT: lkas_button_notice("Steering Assist Off"),
  },
}
