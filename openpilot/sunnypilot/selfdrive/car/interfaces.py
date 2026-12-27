"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import re
from typing import Any

from opendbc.car import structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.sunnypilot.car.toyota.angle_limit import ANGLE_LIMIT_BASE  # HL-FEAT(angle-limit)
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_BASE  # HL-FEAT(torque-cap)
from opendbc.sunnypilot.car.toyota.wheel_limit import WHEEL_LIMIT_BASE  # HL-FEAT(wheel-limit)
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.angle_steer.rules import keeps_torque_settings  # HL-FEAT(angle-steer)
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.helpers import get_nn_model_path
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import set_speed_limit_assist_availability

from openpilot.sunnypilot.sunnylink.statsd import STATSLOGSP

# HL-FEAT(torque-cap): the panda's version string as pandad writes it to PandaFwVersion after its flash (panda/SConscript)
PANDA_FW_VERSION = re.compile(r"DEV-([0-9a-f]{8,})-DEBUG")


def panda_runs_this_build(panda_version, git_commit) -> bool:
  """HL-FEAT(torque-cap): the steering torque limit's old-panda guard. The first boot after a deploy can run the OLD panda
  firmware, which enforces today's 1500 and nothing else, and the safety-param echo cannot show it. True only when the
  version pandad read from the panda after its flash (PandaFwVersion, DEV-<hash>-DEBUG) has a middle field of 8 or more
  lowercase hex characters that starts this build's GitCommit. Anything else (missing, bootstub, "unknown", another build,
  no GitCommit) is False, and initialize_params then hands the start latch 1500."""
  if not isinstance(panda_version, str) or not isinstance(git_commit, str):
    return False
  match = PANDA_FW_VERSION.fullmatch(panda_version)
  return match is not None and git_commit.startswith(match.group(1))


def set_slip_pause_switch(CI: CarInterfaceBase, params: Params) -> None:
  """HL-FEAT(slip-pause): the SlipPause setting, written to the car port's slip indicator rule (opendbc
  sunnypilot/car/toyota/slip_pause.py). card calls this at its start and from its params thread, so the switch works while
  driving. A car without the rule has nothing to write to; a setting that cannot be read leaves the rule as it is."""
  rule = getattr(CI.CS, "slip_pause", None)
  if rule is None:
    return
  try:
    rule.enabled = bool(params.get_bool("SlipPause"))
  except Exception:
    cloudlog.exception("slip pause: the SlipPause setting could not be read")


def _enforce_torque_lateral_control(CP: structs.CarParams, params: Params | None = None, enabled: bool = False) -> bool:
  if params is None:
    params = Params()

  if CP.steerControlType == structs.CarParams.SteerControlType.torque:
    enabled = params.get_bool("EnforceTorqueControl")

  return enabled


def _initialize_neural_network_lateral_control(CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                                               params: Params | None = None, enabled: bool = False) -> bool:
  if params is None:
    params = Params()

  nnlc_model_path, nnlc_model_name, exact_match = get_nn_model_path(CP)

  if nnlc_model_name == "MOCK":
    cloudlog.error({"nnlc event": "car doesn't match any Neural Network model"})

  if nnlc_model_name != "MOCK" and CP.steerControlType == structs.CarParams.SteerControlType.torque:
    enabled = params.get_bool("NeuralNetworkLateralControl")

  CP_SP.neuralNetworkLateralControl.model.path = nnlc_model_path
  CP_SP.neuralNetworkLateralControl.model.name = nnlc_model_name
  CP_SP.neuralNetworkLateralControl.fuzzyFingerprint = not exact_match

  return enabled


def _initialize_intelligent_cruise_button_management(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  icbm_enabled = params.get_bool("IntelligentCruiseButtonManagement")
  if icbm_enabled and CP_SP.intelligentCruiseButtonManagementAvailable and not CP.openpilotLongitudinalControl:
    CP_SP.pcmCruiseSpeed = False


def _initialize_torque_lateral_control(CI: CarInterfaceBase, CP: structs.CarParams, enforce_torque: bool, nnlc_enabled: bool) -> None:
  if nnlc_enabled or enforce_torque:
    CI.configure_torque_tune(CP.carFingerprint, CP.lateralTuning)


def _cleanup_unsupported_params(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  if params.get_bool("LateralJerkTorqueController") and params.get_bool("NeuralNetworkLateralControl"):
    cloudlog.warning("LateralJerkTorqueController and NeuralNetworkLateralControl both enabled, disabling both")
    params.put_bool("LateralJerkTorqueController", False, block=True)
    params.put_bool("NeuralNetworkLateralControl", False, block=True)

  # HL-FEAT(angle-steer): a car that steers by angle only because the owner's Angle Steering switch is latched for this drive
  # keeps the three torque settings. Nothing reads them to steer in angle mode (_enforce_torque_lateral_control and the NNLC
  # init above both test steerControlType), and they must be there, untouched, at the first start with the switch off again.
  # Every other car that is not torque-steered loses them as before
  if CP.steerControlType != structs.CarParams.SteerControlType.torque and not keeps_torque_settings(CP, CP_SP):
    cloudlog.warning("SteerControlType is not torque, cleaning up params")
    params.remove("NeuralNetworkLateralControl")
    params.remove("EnforceTorqueControl")
    params.remove("LateralJerkTorqueController")

  if not CP_SP.intelligentCruiseButtonManagementAvailable or CP.openpilotLongitudinalControl:
    cloudlog.warning("ICBM not available or openpilot Longitudinal Control enabled, cleaning up params")
    params.remove("IntelligentCruiseButtonManagement")

  if not CP.openpilotLongitudinalControl and CP_SP.pcmCruiseSpeed:
    cloudlog.warning("openpilot Longitudinal Control and ICBM not available, cleaning up params")
    params.remove("CustomAccIncrementsEnabled")
    params.remove("SmartCruiseControlVision")
    params.remove("SmartCruiseControlMap")

  set_speed_limit_assist_availability(CP, CP_SP, params)


def setup_interfaces(CI: CarInterfaceBase, params: Params | None = None) -> None:
  enforce_torque = _enforce_torque_lateral_control(CI.CP, params)
  nnlc_enabled = _initialize_neural_network_lateral_control(CI.CP, CI.CP_SP, params)
  _initialize_intelligent_cruise_button_management(CI.CP, CI.CP_SP, params)
  _initialize_torque_lateral_control(CI, CI.CP, enforce_torque, nnlc_enabled)
  _cleanup_unsupported_params(CI.CP, CI.CP_SP)

  try:
    STATSLOGSP.raw('sunnypilot.car_params', CI.CP.to_dict())
  except RuntimeError:
    pass  # to_dict fails on macOS due to library issues.
  # STATSLOGSP.raw('sunnypilot_params.car_params_sp', CP_SP.to_dict()) # https://github.com/sunnypilot/opendbc/pull/361


def initialize_params(params) -> list[dict[str, Any]]:
  keys: list = []

  # hyundai
  keys.extend([
    "HyundaiLongitudinalTuning",
  ])

  # subaru
  keys.extend([
    "SubaruStopAndGo",
    "SubaruStopAndGoManualParkingBrake",
  ])

  # tesla
  keys.extend([
    "TeslaCoopSteering",
    "TeslaMadsScreenButton",
  ])

  # toyota
  keys.extend([
    "ToyotaEnforceStockLongitudinal",
    "ToyotaStopAndGoHack",
    "ToyotaEnhancedBsm",
    "ToyotaTSS2Smooth",
    "ToyotaStockHudLatOff",  # HL-FEAT(stock-hud-lat-off)
    "ToyotaStandstillBrakeHold",  # HL-FEAT(brake-hold)
    "DisengageOnAccelerator",  # HL-FEAT(brake-hold): the hand-back is never set up with it on
    "ToyotaLowSetSpeed",  # HL-FEAT(low-set-speed): the comma's own cruise ceiling below the car's lowest set speed
    "ToyotaLowSetSpeedFloor",  # HL-FEAT(low-set-speed): the lowest speed it may hold, mph
    "ToyotaLowSetSpeedDash",  # HL-FEAT(low-set-speed): the experiment, the dash shows the comma's number
    "ToyotaGasReleaseNoBrake",  # HL-FIX(handback-permit): no brake permission at the hand-back after the accelerator
    "ToyotaAngleSteering",  # HL-FEAT(angle-steer): steer by angle; off instead unless the panda runs this build (below)
    "ToyotaAngleSteeringTorqueFeel",  # HL-FEAT(angle-steer): its sub-setting, the torque-like hand rule; off with it
    "ToyotaAngleSteeringForce",  # HL-FEAT(angle-limit): its force limit; 1500 instead unless the panda runs this build (below)
    "ToyotaAngleSteeringWheel",  # HL-FEAT(wheel-limit): its wheel limit; 95 instead unless the panda runs this build (below)
    "ToyotaSteerTorqueMax",  # HL-FEAT(torque-cap): 1500 instead unless the panda runs this build (below)
  ])

  values = {k: params.get(k, return_default=True) for k in keys}
  # HL-FEAT(torque-cap): the old-panda guard. A raised limit reaches the start latch only when the panda runs this build
  panda_version, git_commit = params.get("PandaFwVersion"), params.get("GitCommit")
  if not panda_runs_this_build(panda_version, git_commit):
    if values["ToyotaSteerTorqueMax"] != TORQUE_CAP_BASE:
      cloudlog.event("torque_cap_guard", stored=values["ToyotaSteerTorqueMax"], panda_version=panda_version, git_commit=git_commit)
    values["ToyotaSteerTorqueMax"] = TORQUE_CAP_BASE
    # HL-FEAT(angle-steer): the same guard for Angle Steering. An older panda does not know the angle rules and would refuse
    # the angle frames, so the start latch is handed "off" for the switch and for its sub-setting, and the car starts on
    # torque steering exactly as with the switch off. The stored settings are not changed: the next start, on this build's
    # panda, latches them
    if values["ToyotaAngleSteering"]:
      cloudlog.event("angle_steer_guard", stored=values["ToyotaAngleSteering"], torque_feel=values["ToyotaAngleSteeringTorqueFeel"],
                     panda_version=panda_version, git_commit=git_commit)
    values["ToyotaAngleSteering"] = False
    values["ToyotaAngleSteeringTorqueFeel"] = False
    values["ToyotaAngleSteeringForce"] = ANGLE_LIMIT_BASE  # HL-FEAT(angle-limit)
    values["ToyotaAngleSteeringWheel"] = WHEEL_LIMIT_BASE  # HL-FEAT(wheel-limit)
  return [{k: v} for k, v in values.items()]
