#pragma once

#include <string>
#include <unordered_map>

#include "openpilot/cereal/gen/cpp/log.capnp.h"

inline static std::unordered_map<std::string, ParamKeyAttributes> keys = {
    {"AccessToken", {CLEAR_ON_MANAGER_START | DONT_LOG, STRING}},
    {"AdbEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"AlwaysOnDM", {PERSISTENT | BACKUP, BOOL}},
    {"AlwaysOnDMLock", {PERSISTENT, BOOL}},
    {"ApiCache_FirehoseStats", {PERSISTENT, JSON}},
    {"AssistNowToken", {PERSISTENT, STRING}},
    {"AthenadPid", {PERSISTENT, INT}},
    {"AthenadUploadQueue", {PERSISTENT, JSON}},
    {"AthenadRecentlyViewedRoutes", {PERSISTENT, STRING}},
    {"BootCount", {PERSISTENT, INT}},
    {"CalibrationParams", {PERSISTENT, BYTES}},
    {"CameraDebugExpGain", {CLEAR_ON_MANAGER_START, STRING}},
    {"CameraDebugExpTime", {CLEAR_ON_MANAGER_START, STRING}},
    {"CarBatteryCapacity", {PERSISTENT, INT}},
    {"CarParams", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsPersistent", {PERSISTENT, BYTES}},
    {"CarParamsPrevRoute", {PERSISTENT, BYTES}},
    {"CompletedTrainingVersion", {PERSISTENT, STRING, "0"}},
    {"ControlsReady", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"CurrentBootlog", {PERSISTENT, STRING}},
    {"CurrentRoute", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"DisableDriverCameraIR", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisableLogging", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisablePowerDown", {PERSISTENT | BACKUP, BOOL}},
    {"DisableUpdates", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DisengageOnAccelerator", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DongleId", {PERSISTENT, STRING}},
    {"DoReboot", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoShutdown", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoUninstall", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DriverTooDistracted", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"DriverLockoutCount", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, INT, "0"}},
    {"AlphaLongitudinalEnabled", {PERSISTENT | DEVELOPMENT_ONLY | BACKUP, BOOL}},
    {"FirmwareQueryDone", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ForcePowerDown", {PERSISTENT, BOOL}},
    {"GitBranch", {PERSISTENT, STRING}},
    {"GitCommit", {PERSISTENT, STRING}},
    {"GitCommitDate", {PERSISTENT, STRING}},
    {"GitDiff", {PERSISTENT, STRING}},
    {"GithubSshKeys", {PERSISTENT | BACKUP, STRING}},
    {"GithubUsername", {PERSISTENT | BACKUP, STRING}},
    {"GitRemote", {PERSISTENT, STRING}},
    {"GsmApn", {PERSISTENT | BACKUP, STRING}},
    {"GsmMetered", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"GsmRoaming", {PERSISTENT | BACKUP, BOOL}},
    {"HardwareSerial", {PERSISTENT, STRING}},
    {"HasAcceptedTerms", {PERSISTENT, STRING, "0"}},
    {"InstallDate", {PERSISTENT, TIME}},
    {"IsDriverViewEnabled", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsEngaged", {PERSISTENT, BOOL}},
    {"IsLdwEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"IsLiveStreaming", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"IsMetric", {PERSISTENT | BACKUP, BOOL}},
    {"IsOffroad", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsRhdDetected", {PERSISTENT, BOOL}},
    {"IsReleaseBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsTestedBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"JoystickDebugMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LanguageSetting", {PERSISTENT | BACKUP, STRING, "en"}},
    {"LastAthenaPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"LastGPSPosition", {PERSISTENT, BYTES}},
    {"LastManagerExitReason", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastOffroadStatusPacket", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"LastAgnosPowerMonitorShutdown", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastPowerDropDetected", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateException", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateRouteCount", {PERSISTENT, INT, "0"}},
    {"LastUpdateTime", {PERSISTENT, TIME}},
    {"LastUpdateUptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"LiveDelay", {PERSISTENT | BACKUP, BYTES}},
    {"LiveParameters", {PERSISTENT, JSON}},
    {"LiveParametersV2", {PERSISTENT, BYTES}},
    {"LivestreamEncoderBitrate", {CLEAR_ON_MANAGER_START | DONT_LOG, INT}},
    {"LivestreamRequestKeyframe", {CLEAR_ON_MANAGER_START | DONT_LOG, BOOL}},
    {"LiveTorqueParameters", {PERSISTENT | DONT_LOG, BYTES}},
    {"LocationFilterInitialState", {PERSISTENT, BYTES}},
    {"LateralManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalPersonality", {PERSISTENT | BACKUP, INT, std::to_string(static_cast<int>(cereal::LongitudinalPersonality::STANDARD))}},
    {"NetworkMetered", {PERSISTENT | BACKUP, BOOL}},
    {"ObdMultiplexingChanged", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ObdMultiplexingEnabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"Offroad_CarUnrecognized", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutBranch", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutNotDetected", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutOverheated", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutPcieUnavailable", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutUncompiled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUpdateFailed", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUsbSlow", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ConnectivityNeeded", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ConnectivityNeededPrompt", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ExcessiveActuation", {PERSISTENT, JSON}},
    {"Offroad_Recalibration", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_TemperatureTooHigh", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UnregisteredHardware", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UpdateFailed", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_DriverMonitoringUncertain", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    // HL-FEAT(device-lock): alert key for alerts_offroad.json's Offroad_DeviceLocked entry. Every
    // registry key MUST be declared here - params_pyx raises UnknownKeyName on undeclared keys,
    // which silently killed the mici alerts-refresh thread when this was missing (pinned by test).
    {"Offroad_DeviceLocked", {CLEAR_ON_MANAGER_START, JSON}},
    {"OnroadCycleRequested", {CLEAR_ON_MANAGER_START, BOOL}},
    {"OpenpilotEnabledToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"PandaHeartbeatLost", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"PrimeType", {PERSISTENT, INT}},
    {"RecordAudio", {PERSISTENT | BACKUP, BOOL}},
    {"RecordFront", {PERSISTENT | BACKUP, BOOL}},
    {"RecordFrontLock", {PERSISTENT, BOOL}},  // for the internal fleet
    {"SecOCKey", {PERSISTENT | DONT_LOG | BACKUP, STRING}},
    {"Notifications", {PERSISTENT, JSON}},
    {"ShowDebugInfo", {PERSISTENT, BOOL}},
    {"RouteCount", {PERSISTENT, INT, "0"}},
    {"SnoozeUpdate", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"SshEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"TermsVersion", {PERSISTENT, STRING}},
    {"TorqueBar", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TrainingVersion", {PERSISTENT, STRING}},
    {"UbloxAvailable", {PERSISTENT, BOOL}},
    {"UpdateAvailable", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"UpdateFailedCount", {CLEAR_ON_MANAGER_START, INT}},
    {"UpdaterAvailableBranches", {PERSISTENT, STRING}},
    {"UpdaterCurrentDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterCurrentReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterFetchAvailable", {CLEAR_ON_MANAGER_START, BOOL}},
    {"UpdaterNewDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterNewReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterState", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterTargetBranch", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterLastFetchTime", {PERSISTENT, TIME}},
    {"UptimeOffroad", {PERSISTENT, FLOAT, "0.0"}},
    {"UptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"ChestnutActive", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutLoading", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutRetry", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"InitialCruiseSpeedKph", {PERSISTENT, INT, "40"}},
    {"NavDestination", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"NavigationEnabled", {PERSISTENT, BOOL, "0"}},
    {"Offroad_ChestnutModelError", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_Pairing", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UploadsIgnored", {CLEAR_ON_MANAGER_START, JSON}},
    {"PairingEmail", {PERSISTENT, STRING}},
    {"PairingProvider", {PERSISTENT, STRING}},
    {"Version", {PERSISTENT, STRING}},

    // --- sunnypilot params --- //
    {"AccelBoostSP", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"ApiCache_DriveStats", {PERSISTENT, JSON}},
    {"AutoLaneChangeBsmDelay", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AutoLaneChangeTimer", {PERSISTENT | BACKUP, INT, "0"}},
    {"BlinkerLateralReengageDelay", {PERSISTENT | BACKUP, INT, "0"}},  // seconds
    {"BlinkerMinLateralControlSpeed", {PERSISTENT | BACKUP, INT, "20"}},  // MPH or km/h
    {"BlinkerPauseLateralControl", {PERSISTENT | BACKUP, INT, "0"}},
    {"BsmApproachingAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"Brightness", {PERSISTENT | BACKUP, INT, "0"}},
    {"CarList", {PERSISTENT, JSON}},
    {"CarParamsSP", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsSPCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsSPPersistent", {PERSISTENT, BYTES}},
    {"CarPlatformBundle", {PERSISTENT | BACKUP, JSON}},
    {"ChevronInfo", {PERSISTENT | BACKUP, INT, "4"}},
    {"CompletedSunnylinkConsentVersion", {PERSISTENT, STRING, "0"}},
    {"CompletedTrainingVersionSP", {PERSISTENT, STRING, "0"}},
    {"CustomAccIncrementsEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"CustomAccLongPressIncrement", {PERSISTENT | BACKUP, INT, "5"}},
    {"CustomAccShortPressIncrement", {PERSISTENT | BACKUP, INT, "1"}},
    {"DeviceBootMode", {PERSISTENT | BACKUP, INT, "0"}},
    // HL-FEAT(device-lock): dealership lock. DeviceLocked is the source of truth; OffroadMode is
    // re-asserted from it (boot + every UI tick) so the car stays on its factory ADAS and a local
    // Always-Offroad toggle-off self-heals. BACKUP so lock+PIN survive a factory reset via sunnylink.
    {"DeviceLocked", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DeviceLockPinHash", {PERSISTENT | BACKUP, STRING}},
    {"DeviceLockAttempts", {PERSISTENT, INT, "0"}},
    {"DeviceLockPrevOffroadMode", {PERSISTENT, BOOL, "0"}},
    {"DeviceLockPinFormat", {PERSISTENT | BACKUP, INT, "0"}},
    {"DevUIInfo", {PERSISTENT | BACKUP, INT, "0"}},
    {"EnableCopyparty", {PERSISTENT | BACKUP, BOOL}},
    {"EnableGithubRunner", {PERSISTENT | BACKUP, BOOL}},
    {"GreenLightAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"HasAcceptedTermsSP", {PERSISTENT, STRING, "0"}},
    {"HideVEgoUI", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"IntelligentCruiseButtonManagement", {PERSISTENT | BACKUP , BOOL}},
    {"InteractivityTimeout", {PERSISTENT | BACKUP, INT, "0"}},
    {"IsDevelopmentBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsReleaseSpBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"LastGPSPositionFused", {PERSISTENT, STRING}},
    {"LeadDepartAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"MaxTimeOffroad", {PERSISTENT | BACKUP, INT, "1800"}},
    {"ModelRunnerTypeCache", {CLEAR_ON_ONROAD_TRANSITION, INT}},
    {"OffroadMode", {CLEAR_ON_MANAGER_START, BOOL}},
    {"Offroad_TiciSupport", {CLEAR_ON_MANAGER_START, JSON}},
    {"OnroadScreenOffBrightness", {PERSISTENT | BACKUP, INT, "0"}},
    {"OnroadScreenOffBrightnessMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"OnroadScreenOffTimer", {PERSISTENT | BACKUP, INT, "15"}},
    {"OnroadScreenOffTimerMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"OnroadUploads", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"QuickBootToggle", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"QuietMode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RainbowMode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RoadEdgeLaneChangeEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RocketFuel", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ScreenSaverEnabled", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"ScreenSaverTimeout", {PERSISTENT | BACKUP, INT, "300"}},
    {"ShowAdvancedControls", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ShowTurnSignals", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"StandstillTimer", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TrueVEgoUI", {PERSISTENT | BACKUP, BOOL, "0"}},

    // MADS params
    {"Mads", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsMainCruiseAllowed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsMainCruiseKeepLateral", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"MadsSteeringMode", {PERSISTENT | BACKUP, INT, "0"}},
    {"MadsUnifiedEngagementMode", {PERSISTENT | BACKUP, BOOL, "1"}},

    // Model Manager params
    {"ModelManager_ActiveBundle", {PERSISTENT, JSON}},
    {"ModelManager_ActiveBundleUSBGPU", {PERSISTENT, JSON}}, //TODO-SP: kept for migration, remove on next sync?
    {"ModelManager_ActiveBundleChestnut", {PERSISTENT, JSON}},
    {"ModelManager_ActiveJson", {CLEAR_ON_MANAGER_START, JSON}},
    {"ModelManager_ClearCache", {CLEAR_ON_MANAGER_START, BOOL}},
    {"ModelManager_DownloadRef", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"ModelManager_Favs", {PERSISTENT | BACKUP, STRING}},
    {"ModelManager_LastSyncTime", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    {"ModelManager_LastSyncTime_Chestnut", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    {"ModelManager_ModelsCache", {PERSISTENT | BACKUP, JSON}},
    {"ModelManager_ModelsCache_Chestnut", {PERSISTENT | BACKUP, JSON}},

    // Neural Network Lateral Control
    {"NeuralNetworkLateralControl", {PERSISTENT | BACKUP, BOOL, "0"}},

    // sunnylink params
    {"EnableSunnylinkUploader", {PERSISTENT | BACKUP, BOOL}},
    {"LastSunnylinkPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"ParamsVersion", {PERSISTENT, INT}},
    {"SunnylinkCache_Roles", {PERSISTENT, STRING}},
    {"SunnylinkCache_Users", {PERSISTENT, STRING}},
    {"SunnylinkDongleId", {PERSISTENT, STRING}},
    {"SunnylinkdPid", {PERSISTENT, INT}},
    {"SunnylinkEnabled", {PERSISTENT, BOOL, "1"}},
    {"SunnylinkTempFault", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL, "0"}},

    // Backup Manager params
    {"BackupManager_CreateBackup", {PERSISTENT, BOOL}},
    {"BackupManager_RestoreVersion", {PERSISTENT, STRING}},

    // sunnypilot car specific params
    {"HyundaiLongitudinalTuning", {PERSISTENT | BACKUP, INT, "0"}},
    {"SubaruStopAndGo", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SubaruStopAndGoManualParkingBrake", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TeslaCoopSteering", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TeslaMadsScreenButton", {PERSISTENT | BACKUP, INT, "0"}},
    {"ToyotaEnhancedBsm", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaEnforceStockLongitudinal", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaStopAndGoHack", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaTSS2Smooth", {PERSISTENT | BACKUP, BOOL, "0"}},

    {"BlindSpot", {PERSISTENT | BACKUP, BOOL, "0"}},

    // sunnypilot model params
    {"CameraOffset", {PERSISTENT | BACKUP, FLOAT, "0.0"}},
    {"LagdToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"LagdToggleDelay", {PERSISTENT | BACKUP, FLOAT, "0.2"}},
    {"LagdValueCache", {PERSISTENT, FLOAT, "0.2"}},
    {"LaneTurnDesire", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LaneTurnValue", {PERSISTENT | BACKUP, FLOAT, "19.0"}},
    // HL-FEAT(lane-turn-pause): Lane Turn Desire pauses its turn hint while stopped (below 0.3 m/s, back above 1.0 m/s); read by the
    // desire helper every ~2.5 s, so it takes effect while driving; sunnylink Steering page; default OFF (owner, 2026-12-12)
    {"LaneTurnPauseWhileStopped", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"Blendful", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(blendful-low-speed): Blendful keeps centring down to 3 m/s (6.7 mph) instead of 5 m/s (11.2); read by the runner every
    // 3 s, so it takes effect while driving; sunnylink Steering page; default ON (owner, 2026-12-09)
    {"BlendfulLowSpeed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"PlanplusControl", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    // HL-FEAT(stock-hud-lat-off): Toyota cluster mirrors stock-LTA-off while lateral is off; default ON
    {"ToyotaStockHudLatOff", {PERSISTENT | BACKUP, BOOL, "1"}},
    // HL-FEAT(stop-assist): phase 1, model-planned stops with no car ahead (lights, crosswalks)
    {"StopAssistLights", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"StopAssistLightsOffsetFt", {PERSISTENT | BACKUP, INT, "10"}},
    // HL-FEAT(stop-assist): r87 Take More Stops: the through-going-lead rule and the looser too-late limit and new-stop
    // distance (stop_assist/constants.py), all or none; read every 3 s, latched per stop; sunnylink Vehicle page; default OFF
    {"StopAssistLightsMoreStops", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(stop-sign): "Stop Sign: Full Stop" (stop_assist/stop_sign.py): a full stop, held until the accelerator, where the car
    // camera's stop sign (0x36D) and openpilot's own plan agree; and its second switch, the stop at the line after a car ahead
    // left; and its third, an armed stop carried through the turn mode of a turn signal. All read every 3 s, no restart;
    // sunnylink Vehicle page; default OFF
    {"ToyotaStopSignStop", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaStopSignStopQueue", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaStopSignStopTurn", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(pass-accel): passing acceleration on a left turn signal (sunnypilot/selfdrive/controls/lib/pass_accel): the
    // lead-follow and model requests are lifted to a Toyota-shaped pass request under conditions. Read every 3 s by the
    // planner, no restart; sunnylink Vehicle page; default OFF
    {"PassAccel", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(curve-slowdown-toggle): upstream's gentle slowdown before sharp curves (#39307); default ON = stock
    {"CurveSlowdown", {PERSISTENT | BACKUP, BOOL, "1"}},
    // HL-FEAT(brake-hold): Toyota, brake at an openpilot stop keeps the car's own hold; accelerator or RES hands back.
    // Latched at car start (CarParamsSP flags + panda safety param); default OFF
    {"ToyotaStandstillBrakeHold", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FIX(handback-permit): Toyota hybrids, "No Brake Tap After Gas": with cruise engaged below 15 mph the car's cruise
    // computer gets no brake permission while the accelerator is pressed and for a quarter second after, unless openpilot
    // asks to stop or to slow firmly (opendbc/sunnypilot/car/toyota/handback.py). Latched at car start (CarParamsSP flags);
    // default OFF
    {"ToyotaGasReleaseNoBrake", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(angle-steer): "Angle Steering". The torque-steered Highlander TSS2 is steered by wheel-angle commands (0x191)
    // instead of steering torque (0x2E4), and its sub-setting "Torque-Like Feel": the assist stays on under the driver's hand
    // instead of fading at a firm push (opendbc/sunnypilot/car/toyota/angle_steer.py). Both are latched at car start
    // (CarParamsSP flags + panda safety param), and only when the panda runs this build. No BACKUP: a test feature that
    // changes what the comma transmits, so a sunnylink restore must never switch it on; default OFF
    {"ToyotaAngleSteering", {PERSISTENT, BOOL, "0"}},
    {"ToyotaAngleSteeringTorqueFeel", {PERSISTENT, BOOL, "0"}},
    // HL-FEAT(angle-limit): the EPS force limit in angle mode, 1500-2250 in steps of 50 (1500 = the standard one), latched at car
    // start with the switch above (CarParamsSP.safetyParam bits 7-12). No BACKUP: a sunnylink restore must never raise it
    {"ToyotaAngleSteeringForce", {PERSISTENT, INT, "1500"}},
    // HL-FEAT(wheel-limit): how far angle mode may turn the wheel, 95-165 deg in steps of 10 (95 = Toyota's own range), latched at
    // car start like the two above. No BACKUP: a sunnylink restore must never raise it
    {"ToyotaAngleSteeringWheel", {PERSISTENT, INT, "95"}},
    // HL-FEAT(angle-steer): what the car learns differs by steering mode, so each mode keeps its own copy of
    // LiveTorqueParameters, LiveDelay and the CarParamsPrevRoute that validates them, and card swaps them at a car start in
    // the other mode (sunnypilot/selfdrive/car/steer_mode_learned.py). SteerModeLearned names the mode the live keys belong
    // to ("torque" when missing, "moving" while a swap is under way); the six copies are device-only and not logged
    {"SteerModeLearned", {PERSISTENT, STRING}},
    {"SteerModeTorqueLiveTorqueParameters", {PERSISTENT | DONT_LOG, BYTES}},
    {"SteerModeTorqueLiveDelay", {PERSISTENT | DONT_LOG, BYTES}},
    {"SteerModeTorqueCarParamsPrevRoute", {PERSISTENT | DONT_LOG, BYTES}},
    {"SteerModeAngleLiveTorqueParameters", {PERSISTENT | DONT_LOG, BYTES}},
    {"SteerModeAngleLiveDelay", {PERSISTENT | DONT_LOG, BYTES}},
    {"SteerModeAngleCarParamsPrevRoute", {PERSISTENT | DONT_LOG, BYTES}},
    // HL-FEAT(torque-cap): the steering torque limit, 1500-3800 in steps of 50 (1500 = today). Latched at car start into all
    // three caps (CarParamsSP.safetyParam bits 7-12). No BACKUP, so a sunnylink restore never brings back a raised value
    {"ToyotaSteerTorqueMax", {PERSISTENT, INT, "1500"}},
    // HL-FEAT(torque-cap): pandad's panda version read after its flash (DEV-<8 hex>-DEBUG); the start latch holds 1500
    // unless it matches GitCommit, so a raised value is never driven on an older panda build
    {"PandaFwVersion", {CLEAR_ON_MANAGER_START, STRING}},
    // HL-FEAT(low-set-speed): "Cruise Below 18". The car's cruise takes no set speed below 18 mph; with the switch on the comma
    // keeps its own lower ceiling under the car's number, down to the floor (5-17 mph), and from r93 keeps it above 18 too
    // until the car's number is not above it (no jump at 18). Both are latched once at car start
    // (opendbc sunnypilot/car/interfaces.py; the rule itself is toyota/low_set_speed.py); default OFF, floor 5
    {"ToyotaLowSetSpeed", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaLowSetSpeedFloor", {PERSISTENT | BACKUP, INT, "5"}},
    // HL-FEAT(low-set-speed): the experiment: the dash shows the comma's number (the comma sends the car's own 0x399 dash frame
    // with only the set speed changed), also read at car start. No BACKUP: it makes the comma transmit a frame, so a sunnylink
    // restore must never switch it on; default OFF
    {"ToyotaLowSetSpeedDash", {PERSISTENT, BOOL, "0"}},
    // HL-FEAT(slip-pause): "Slip Pause". While the car's slip indicator light is on (and it is not a pull-away), openpilot's
    // steering pauses; a light that lasts or repeats cancels cruise (opendbc sunnypilot/car/toyota/slip_pause.py). Read by card
    // while driving, so it takes effect at once; default ON
    {"SlipPause", {PERSISTENT | BACKUP, BOOL, "1"}},
    // HL-FEAT(weather-caution): the planner's caution level (sunnypilot/selfdrive/controls/lib/weather_caution): after the car's
    // slip indicator comes on at 25 mph or more, 10 minutes at the Relaxed gap (locked) with an acceleration limit, no boost
    // and no passing acceleration. Read every 3 s by the planner, no restart; sunnylink Vehicle page; default OFF
    {"WeatherCaution", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(weather-caution): developer value, in no settings page and never written by tooling: 1 wet, 2 icy, 3 slip,
    // 4 heavy rain forces that level while WeatherCaution is on, to check the lock, the bars and the limit on a dry road.
    // Cleared when the drive ends (the manager's offroad edge) and at every manager start, so it lasts one drive at most
    {"WeatherCautionForceLevel", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    // HL-FEAT(weather-caution): "Act on Road Weather": with WeatherCaution on, the looked-up road state (roadWeatherSP, the
    // RoadWeather switch) also starts a caution level: wet (softer launches only), heavy rain and icy (the Relaxed gap locked
    // too). Off: the planner never reads that message. Read every 3 s with WeatherCaution; sunnylink Vehicle page; default OFF
    {"WeatherCautionRoad", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(blendful-readout): the comma four's Blendful number box (removed by sunnypilot #2172); display only; default ON
    {"BlendfulReadout", {PERSISTENT | BACKUP, BOOL, "1"}},
    // HL-FEAT(video-toggle): the HD road + wide-road files (fcamera.hevc, ecamera.hevc) behind one switch, read once by loggerd at its
    // start like RecordFront; default "1" = stock recording (C++ get has no default fallback, so it must be declared)
    {"RecordRoadVideo", {PERSISTENT | BACKUP, BOOL, "1"}},
    // HL-FEAT(dm-eye): a less strict eyes-closed check in driver monitoring (sunnypilot/selfdrive/monitoring/eye_strictness.py),
    // read once by dmonitoringd at its start; default "0" = the stock check
    {"DmEyeLessStrict", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(log-archive): the log archive watcher (sunnypilot/log_archive): the two switches (BACKUP, writable from sunnylink), the
    // destination and the device's public key (DONT_LOG: never in initData), counters, the status and the page's one-shot request.
    // SSIDs and keys never live in a param (files under /data/hihy/log_archive). Five keys are in sunnylinkd BLOCKED_PARAMS.
    {"LogArchiveEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LogArchiveIncludeQcamera", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"LogArchiveDeleteAfterUpload", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LogArchiveDestination", {PERSISTENT | DONT_LOG, STRING}},
    {"LogArchivePublicKey", {PERSISTENT | DONT_LOG, STRING}},
    {"LogArchiveStats", {PERSISTENT | DONT_LOG, JSON}},
    {"LogArchiveState", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"LogArchiveRequest", {CLEAR_ON_MANAGER_START | DONT_LOG, STRING}},
    // HL-FEAT(log-archive-video): also copy HD video (fcamera / ecamera / dcamera .hevc) to the archive server, after the logs,
    // and with delete after archiving keep a segment until its video is there too. Read with the other archive switches; default OFF
    {"LogArchiveIncludeVideo", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(home-tunnel): all traffic through the owner's home gateway when not on a trusted Wi-Fi network
    {"HomeTunnel", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"HomeTunnelState", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"HomeTunnelClockGuess", {CLEAR_ON_MANAGER_START | DONT_LOG, BOOL, "0"}},
    // HL-FEAT(road-weather): look up the road state at the car's position while driving (logged only)
    {"RoadWeather", {PERSISTENT | BACKUP, BOOL, "0"}},
    // HL-FEAT(stop-line): look for the painted stop line in the forward camera picture and log what is found (stopLineSP).
    // Nothing acts on it. The program runs only while driving with this on; sunnylink Vehicle page; default OFF
    {"StopLineLog", {PERSISTENT | BACKUP, BOOL, "0"}},

    // HL-FIX(audio-retry): soundd is still retrying the speaker past upstream's 30 s budget; selfdrived warns
    {"AudioUnavailable", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},

    // mapd
    {"MapAdvisorySpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, FLOAT}},
    {"Mapd_ClearCache", {CLEAR_ON_MANAGER_START, BOOL}},
    {"MapdVersion", {PERSISTENT, STRING}},
    {"MapSpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, FLOAT, "0.0"}},
    {"NextMapSpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_OSMUpdateRequired", {CLEAR_ON_MANAGER_START, JSON}},
    {"OsmDbUpdatesCheck", {CLEAR_ON_MANAGER_START, BOOL}},  // mapd database update happens with device ON, reset on boot
    {"OSMDownloadBounds", {PERSISTENT, STRING}},
    {"OsmDownloadedDate", {PERSISTENT, STRING, "0.0"}},
    {"OSMDownloadLocations", {PERSISTENT, JSON}},
    {"OSMDownloadProgress", {CLEAR_ON_MANAGER_START, JSON}},
    {"OsmLocal", {PERSISTENT, BOOL}},
    {"OsmLocationName", {PERSISTENT, STRING}},
    {"OsmLocationTitle", {PERSISTENT, STRING}},
    {"OsmLocationUrl", {PERSISTENT, STRING}},
    {"OsmStateName", {PERSISTENT, STRING, "All"}},
    {"OsmStateTitle", {PERSISTENT, STRING}},
    {"OsmWayTest", {PERSISTENT, STRING}},
    {"RoadName", {CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"RoadNameToggle", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Speed Limit
    {"SpeedLimitMode", {PERSISTENT | BACKUP, INT, "1"}},
    {"SpeedLimitOffsetType", {PERSISTENT | BACKUP, INT, "0"}},
    {"SpeedLimitPolicy", {PERSISTENT | BACKUP, INT, "3"}},
    {"SpeedLimitValueOffset", {PERSISTENT | BACKUP, INT, "0"}},

    // Smart Cruise Control
    {"MapTargetVelocities", {CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"SmartCruiseControlMap", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SmartCruiseControlVision", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Torque lateral control custom params
    {"CustomTorqueParams", {PERSISTENT | BACKUP , BOOL}},
    {"EnforceTorqueControl", {PERSISTENT | BACKUP, BOOL}},
    {"LateralJerkTorqueController", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LiveTorqueParamsToggle", {PERSISTENT | BACKUP , BOOL}},
    {"LiveTorqueParamsRelaxedToggle", {PERSISTENT | BACKUP , BOOL}},
    {"TorqueControlTune", {PERSISTENT | BACKUP, FLOAT}},
    {"TorqueControlTuneMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"TorqueParamsOverrideEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TorqueParamsOverrideFriction", {PERSISTENT | BACKUP, FLOAT, "0.1"}},
    {"TorqueParamsOverrideLatAccelFactor", {PERSISTENT | BACKUP, FLOAT, "2.5"}},
};
