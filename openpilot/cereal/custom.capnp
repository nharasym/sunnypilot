using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;
  # HL-FEAT(brake-hold): the hand-back hook is armed or its re-engage window is open (brake_hold_resume.py)
  brakeHoldReady @4 :Bool;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;
  stopAssist @8 :StopAssist;  # HL-FEAT(stop-assist)
  stopSign @9 :StopSign;  # HL-FEAT(stop-sign)
  passAccel @10 :PassAccel;  # HL-FEAT(pass-accel)
  weatherCaution @11 :WeatherCaution;  # HL-FEAT(weather-caution)
  lightLine @12 :LightLine;  # HL-FEAT(light-line)

  deprecated :group {
    dec @0 :DynamicExperimentalControlDEPRECATED;
  }

  struct DynamicExperimentalControlDEPRECATED {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }

  # HL-FEAT(stop-assist): fork-owned telemetry of openpilot/sunnypilot/selfdrive/controls/lib/stop_assist,
  # written every planner frame (also while off). Append fields only; never renumber.
  struct StopAssist {
    state @0 :State;
    enabled @1 :Bool;         # the StopAssistLights setting
    active @2 :Bool;          # an entry was returned to the planner this frame
    offsetM @3 :Float32;      # applied offset, m
    remainingM @4 :Float32;   # target minus odometer, m (0 when there is no target)
    planStopM @5 :Float32;    # this frame's planned stop distance, m (-1 if none)
    aCandidate @6 :Float32;   # accel of the returned entry, m/s^2 (0 when none)
    aNeed @7 :Float32;        # the control law's required deceleration (positive), m/s^2
    shouldStop @8 :Bool;      # stop flag of the returned entry
    modelAccel @9 :Float32;   # modelV2.action.desiredAcceleration, m/s^2
    holdS @10 :Float32;       # time in HOLD, s
    reason @11 :Reason;       # why the last episode ended or an arm was refused
    modelBig @12 :Bool;       # modelV2.big

    enum State {
      off @0;
      idle @1;
      confirm @2;
      approach @3;
      final @4;
      hold @5;
      released @6;
      rampOut @7;
      faulted @8;
    }

    enum Reason {
      none @0;
      green @1;
      stopLost @2;
      lead @3;
      gas @4;
      brake @5;
      disengaged @6;
      settingOff @7;
      modelGap @8;
      modelSwitch @9;
      newStop @10;
      tooLate @11;
      fault @12;
      noModelCandidate @13;
    }
  }

  # HL-FEAT(light-line): fork-owned telemetry of stop_assist/light_line.py ("Red Light: Stop At The Painted Line"), written every planner
  # frame (also while off). Append fields only; never renumber.
  struct LightLine {
    state @0 :StopAssist.State;
    enabled @1 :Bool;         # the RedLightStopLine setting
    active @2 :Bool;          # an entry was returned to the planner this frame
    acted @3 :Bool;           # this episode has braked for the line; before that it returns nothing and the stop is openpilot's
    planStopM @4 :Float32;    # this frame's planned stop distance, m (-1 if none)
    remainingM @5 :Float32;   # the law's point (the line's once it is taken, else the plan's) minus odometer, m
    lineM @6 :Float32;        # the stop point the painted line gives, m ahead (0 when there is no usable line)
    lineTaken @7 :Bool;       # the line fits the plan and is this episode's point
    aCandidate @8 :Float32;   # accel of the returned entry, m/s^2 (0 when none)
    aNeed @9 :Float32;        # the deceleration the stop at the line needs (positive), m/s^2
    shouldStop @10 :Bool;     # stop flag of the returned entry
    holdS @11 :Float32;       # time in HOLD, s
    reason @12 :StopAssist.Reason;  # why the last episode ended or an arm was refused
  }

  # HL-FEAT(stop-sign): fork-owned telemetry of stop_assist/stop_sign.py ("Stop Sign: Full Stop"), written every planner
  # frame (also while off). Append fields only; never renumber.
  struct StopSign {
    state @0 :State;
    enabled @1 :Bool;         # the ToyotaStopSignStop setting
    active @2 :Bool;          # an entry was returned to the planner this frame
    camera @3 :Bool;          # the car camera reports a stop sign (carStateSP.stopSignCam, fresh at the planner)
    planStopM @4 :Float32;    # this frame's planned slow point (<= 2 m/s within 60 m), m (-1 if none)
    remainingM @5 :Float32;   # target minus odometer, m (0 when there is no target)
    aCandidate @6 :Float32;   # accel of the returned entry, m/s^2 (0 when none)
    aNeed @7 :Float32;        # the control law's required deceleration (positive), m/s^2
    shouldStop @8 :Bool;      # stop flag of the returned entry
    holdS @9 :Float32;        # time in HOLD, s
    reason @10 :Reason;       # why the last episode ended or an arm was refused
    queue @11 :Bool;          # this episode is the stop after a car ahead left (ToyotaStopSignStopQueue)
    queueEnabled @12 :Bool;   # the ToyotaStopSignStopQueue setting
    go @13 :Bool;             # the model's planner entry was raised this frame (go after the accelerator at a sign)
    turnKept @14 :Bool;       # this frame's approach was kept by the turn-mode rule (the plan is the turn's: no dropout)
    turnEnabled @15 :Bool;    # the ToyotaStopSignStopTurn setting
    lineEnabled @16 :Bool;    # HL-FEAT(sign-line): the ToyotaStopSignStopLine setting
    lineUsed @17 :Bool;       # this approach's target was given by the painted line
    lineM @18 :Float32;       # the stop point the painted line gives, m ahead (0 when there is no usable line)

    enum State {
      off @0;
      idle @1;
      confirm @2;
      approach @3;
      final @4;
      hold @5;
      released @6;
      rampOut @7;
      faulted @8;
      queue @9;               # creeping up to the line after the car ahead left
    }

    enum Reason {
      none @0;
      green @1;
      stopLost @2;
      lead @3;
      gas @4;
      brake @5;
      disengaged @6;
      settingOff @7;
      modelGap @8;
      modelSwitch @9;
      newStop @10;
      tooLate @11;
      fault @12;
      noModelCandidate @13;
      cameraLost @14;
      queueTimeout @15;
      queueStopped @16;       # the car stopped well short of the target (something else stopped it)
      turned @17;             # a stop kept through the turn mode was given up: the car has turned (the sign was not its stop)
    }
  }

  # HL-FEAT(pass-accel): fork-owned telemetry of openpilot/sunnypilot/selfdrive/controls/lib/pass_accel (passing
  # acceleration on a turn signal), written every planner frame (also while off). Append fields only; never renumber.
  struct PassAccel {
    state @0 :State;
    shadow @1 :Bool;              # the pass was started by a right signal: computed and logged, nothing applied
    endReason @2 :EndReason;      # why the last pass ended (during ending: the soft end that started it; none from a new start on)
    startBlock @3 :UInt32;        # bit mask of the start conditions that failed on the last blinker edge that was checked as a
                                  # start (0 = it started). Checked: an edge with no pass active, and an edge of the other side
                                  # during a pass (that pass ends first: oppositeBlinker, or a hard end that ranks before it).
                                  # An edge of the active pass's own side is not checked (one pass per signal). After a fault
                                  # nothing is checked or recorded any more
    side @4 :UInt8;               # 0 none, 1 left, 2 right: the side of the active pass, else of the last checked blinker edge
    passCount @5 :UInt32;         # passes started since the planner started
    timeS @6 :Float32;            # time since the signal, s (0 when no pass)
    laneChangeStarted @7 :Bool;   # the lane-change-started latch
    aPass @8 :Float32;            # the pass request, m/s^2
    top @9 :Float32;              # its top: min(0.5, 0.3 x (target - vEgo)), not below 0
    fade @10 :Float32;            # 0..1, the lower of the gap-budget and the closing-speed factor
    leadLift @11 :Bool;           # the lead lift raised the solver's request this frame (shadow: would have)
    leadLiftWon @12 :Bool;        # ... and that value is the lowest of the planner's three stock candidates
    modelLift @13 :Bool;          # the model lift raised the model's request this frame (shadow: would have)
    modelLiftWon @14 :Bool;       # ... and that value is the lowest of the planner's three stock candidates
    solverRequest @15 :Float32;   # the solver's (lead-follow) request before the lift, m/s^2 (every frame, also off)
    cruiseRequest @16 :Float32;   # the set-speed request (a_cruise), m/s^2
    modelRequestRaw @17 :Float32; # desiredAcceleration + curve offset, before Acceleration Boost (edge and pass frames)
    modelRequestBoost @18 :Float32; # the model's request after Acceleration Boost, before the lift (every frame, also off)
    timeGap @19 :Float32;         # raw time gap dRel / vEgo, s (the worse of leadOne and leadTwo, as all four below)
    gEq @20 :Float32;             # braking-equivalent gap, s
    gRef @21 :Float32;            # its reference, s
    closing @22 :Float32;         # closing speed, m/s
    aLeadK @23 :Float32;          # m/s^2
    planMinAccel @24 :Float32;    # lowest planned solver acceleration over the first 2 s, m/s^2
    envelopeFail @25 :UInt32;     # bit mask of the failing envelope lines and solver guards (pass_accel.Env)
    modelFail @26 :UInt32;        # bit mask of the failing model lift conditions (pass_accel.ModelFail)
    mismatchS @27 :Float32;       # time since the last lead sample the continuity test accepted, s
    enabled @28 :Bool;            # the PassAccel setting
    clearReason @29 :UInt8;       # which follow -> clear rule ended the lead lift (pass_accel.Clear), 0 = none

    enum State {
      off @0;
      follow @1;                  # the car ahead at the signal is still the car ahead: the lead lift may act
      clear @2;                   # the lead lift is off for good; the model lift may act
      ending @3;                  # the pass request ramps down
      fault @4;                   # an exception: off for the life of the planner process
    }

    enum EndReason {
      none @0;
      brake @1;
      gas @2;
      longInactive @3;
      forceDecel @4;
      reset @5;
      fcw @6;
      cruiseUnset @7;
      bothBlinkers @8;
      oppositeBlinker @9;
      speed @10;
      envGap @11;
      envALead @12;
      envClosing @13;
      solverRequest @14;
      planBraking @15;
      planUnsound @16;
      blindSpot @17;
      nonFinite @18;
      stale @19;
      modelGap @20;
      radarError @21;
      settingOff @22;
      fault @23;
      signalOff @24;              # from here on: soft ends (the request ramps down)
      target @25;
      targetNotSet @26;
      timeout @27;
      followCap @28;
      clearCap @29;
      modelConditions @30;
      weatherCaution @31;         # HL-FEAT(weather-caution): a caution level came into force (soft)
    }
  }

  # HL-FEAT(weather-caution): fork-owned telemetry of openpilot/sunnypilot/selfdrive/controls/lib/weather_caution (the
  # planner's caution level: Relaxed gap, an acceleration limit, no boost, no passing acceleration), written every planner
  # frame (also while off). gapLocked is what the dash bars, the gap button and the screen go by: a message older than
  # 0.5 s counts as not locked. Append fields only; never renumber.
  struct WeatherCaution {
    level @0 :Level;              # the level in force
    reason @1 :Reason;            # why (picks the label and the icon)
    gapLocked @2 :Bool;           # the planner follows at Relaxed whatever the saved setting is
    accelLimit @3 :Float32;       # m/s2, the limit on the planner's request this frame (2.0 = none); moves at its ramp
    limiting @4 :Bool;            # the limit lowered the request on this frame
    timeLeft @5 :Float32;         # s left of the slip level (0 when it is not running)
    slipCount @6 :UInt16;         # slip lights at or above the speed line that started the slip time, this drive
    boostFade @7 :Float32;        # share of what Acceleration Boost adds that is let through (1 = all)
    switchOn @8 :Bool;            # the WeatherCaution setting, on a car with openpilot longitudinal control
    fault @9 :Bool;               # an exception: off for the life of the planner process
    # the road weather as a source of the level (weather_caution/road_input.py), with the WeatherCautionRoad setting on
    roadLevel @10 :Level;         # the level the looked-up road state puts in force (normal: none)
    roadState @11 :RoadState;     # what the planner makes of roadWeatherSP on this frame
    roadHoldLeft @12 :Float32;    # s left of the hold while there is no verdict (0 when it is not running)
    roadSwitchOn @13 :Bool;       # the WeatherCautionRoad setting, with switchOn

    enum Level {                  # the numbers are the log's: heavyWater came later and is not the strictest (levels.py ORDER)
      normal @0;
      wet @1;
      icy @2;
      slip @3;
      heavyWater @4;              # "Heavy Rain" on the screen: a wet road with a lot of water on it
    }

    enum Reason {
      none @0;
      rain @1;
      heavyRain @2;
      snow @3;
      freezingRain @4;
      fog @5;
      slip @6;
      forced @7;                  # the developer value WeatherCautionForceLevel
      roadWeather @8;             # the looked-up road state (the detail is roadWeatherSP.shadowReason)
    }

    enum RoadState {
      off @0;                     # the setting is off (or WeatherCaution is)
      noMessage @1;               # no roadWeatherSP in the last 5 s, and no level held
      noVerdict @2;               # a message without a verdict the planner believes, and no level held
      fresh @3;                   # a believed verdict on this frame
      frozen @4;                  # no believed verdict: the level in force is held (roadHoldLeft), it cannot rise or fall
      fault @5;                   # an exception in the road weather part: off for the life of the planner process
    }
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitchedDEPRECATED @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    bigModelReady @25;
    bsmApproaching @26;
    audioUnavailable @27;  # HL-FIX(audio-retry)
    stopAssist @28;  # HL-FEAT(stop-assist)
    # HL-FEAT(brake-hold): Toyota standstill hold after a brake press at an openpilot stop, see
    # openpilot/sunnypilot/selfdrive/car/brake_hold_resume.py
    brakeHoldWaiting @29;
    brakeHoldResumed @30;
    brakeHoldPressBrake @31;
    brakeHoldPressBrakeNow @32;
    brakeHoldUnavailable @33;
    # HL-FEAT(torque-cap): the steering torque limit setting's silent start and end notices, see
    # openpilot/sunnypilot/selfdrive/controls/lib/torque_cap.py
    torqueCapArmed @34;
    torqueCapHeld @35;
    torqueCapEnded @36;
    stopSign @37;  # HL-FEAT(stop-sign)
    # HL-FEAT(slip-pause): the car's slip indicator paused steering / cancelled cruise, see
    # opendbc sunnypilot/car/toyota/slip_pause.py
    slipSteeringPaused @38;
    slipCruiseCanceled @39;
    # HL-FEAT(weather-caution): a caution level came into force (sunnypilot/selfdrive/controls/lib/weather_caution), one
    # per level, raised by the planner; and a distance-button press while the gap is locked, raised by selfdrived
    weatherCautionWet @40;
    weatherCautionIcy @41;
    weatherCautionSlip @42;
    weatherCautionGapLocked @43;
    roadWeatherAllowance @44;  # HL-FEAT(road-weather): the start-of-drive allowance notice
    # HL-FIX(lkas-button): the steering-assist button's four text notices, raised by MADS (sunnypilot/mads/mads.py): a
    # press before the comma and the panda can act on it, the one reminder after such a press, a press that armed, and
    # a press that switched an armed steering assist off
    lkasNotReady @45;
    lkasReady @46;
    lkasArmed @47;
    lkasOff @48;
    weatherCautionHeavyWater @49;  # HL-FEAT(weather-caution): "Heavy Rain", raised like the three at 40 to 42
    lightLine @50;  # HL-FEAT(light-line)
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;
  # HL-FEAT(brake-hold): selfdriveStateSP.brakeHoldReady; the Toyota car controller holds its cancel back only while set
  brakeHoldReady @5 :Bool;
  # HL-FEAT(torque-cap): cap 1's limit state (openpilot/sunnypilot/selfdrive/controls/lib/torque_cap.py), every frame.
  # The Toyota car controller reads it for the standby trip; selfdrived's notices and the drive analysis read it too
  torqueCap @6 :TorqueCap;

  struct TorqueCap {
    state @0 :TorqueCapState;
    limit @1 :Int16;  # L latched at this start (1500 when the setting is not active; 0 = never published)
    left @2 :Float32;  # cap 1's left-side limit in units of 1500 (1.0 = today's limit)
    right @3 :Float32;  # cap 1's right-side limit in units of 1500
    # @4 and @5: Angle Steering's wheel limit (r116 to r118), retired with the feature; never reuse the numbers
    wheelDEPRECATED @4 :UInt8;
    wheelEndedDEPRECATED @5 :Bool;
  }

  enum TorqueCapState {
    inert @0;  # the setting is at 1500 or not for this car: cap 1 sets nothing
    raised @1;  # both sides at L / 1500
    eased @2;  # at least one side lowered to 1.0 by the opposing driver
    heldTune @3;  # the setting is active but the tune is not v0 or NNLC is on: cap 1 stays at 1.0
    endedFault @4;  # a latch tripped this drive: both sides at 1.0 and the setting stored back to 1500
    endedStandby @5;
    endedCollapse @6;
  }

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  leftBlindspotApproaching @1 :Bool;
  rightBlindspotApproaching @2 :Bool;
  # HL-FEAT(brake-hold): the PCM left its standstill hold under the hand-back rule (opendbc sunnypilot/car/toyota/brake_hold.py),
  # held for 100 ms after the exit and withdrawn by any brake press
  brakeHoldExitGrant @3 :Bool;
  # HL-FEAT(torque-cap): Toyota EPS_STATUS LKA_STATE as received (1 = standby, which is not a fault flag), for controlsd's
  # standby latch and the drive analysis
  epsLkaState @4 :UInt8;
  # @5 to @10: Cruise Below 18 (r90 to r119), retired with the feature; never reuse the numbers
  cruiseLeverMinusDEPRECATED @5 :Bool;
  cruiseLeverPlusDEPRECATED @6 :Bool;
  cruiseLowSpeedDEPRECATED @7 :Float32;
  cruiseLowSpeedClusterDEPRECATED @8 :Float32;
  cruiseLowMinusPressDEPRECATED @9 :UInt8;
  cruiseLowDashDEPRECATED @10 :UInt8;
  # HL-FEAT(stop-sign): the car camera reports a stop sign (0x36D byte 3 == 0x71, under 2.5 s old) and that byte while fresh
  stopSignCam @11 :Bool;
  roadSignCode @12 :UInt8;
  # HL-FEAT(slip-pause): the car's slip indicator rule (opendbc sunnypilot/car/toyota/slip_pause.py), filled on the measured
  # car only. As received, on every drive whatever the SlipPause setting: the 3-bit slip indicator value of 0x3B7 (0 = light
  # off, and 0 once that message is stale) and the two reference bits of 0x226 (bit 36 "stability control active", bit 59
  # "ABS active": both unproven on this car)
  slipLamp @13 :UInt8;
  slipVscBit @14 :Bool;
  slipAbsBit @15 :Bool;
  # HL-FEAT(slip-pause): the rule's two results, False with the SlipPause setting off: controlsd stops steering while
  # slipPause, the Toyota car controller asks the car to cancel cruise while slipCancel, selfdrived shows the alerts
  slipPause @16 :Bool;
  slipCancel @17 :Bool;
  # HL-FEAT(weather-caution): the car's own outside temperature in degrees C, the number the dash shows (Toyota 0x3B0,
  # half-degree steps, held by the car while stopped; opendbc/sunnypilot/car/toyota/outside_temp.py), filled on the measured
  # car only. outsideTempC is a temperature only while outsideTempValid (0.0 otherwise). Read only: nothing acts on it yet
  outsideTempC @18 :Float32;
  outsideTempValid @19 :Bool;
  # @20 and @21: why Angle Steering ended a raised force or wheel limit (r114 to r118), retired with the feature; never reuse
  # the numbers
  angleLimitEndedDEPRECATED @20 :UInt8;
  angleWheelEndedDEPRECATED @21 :UInt8;
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  blendfulCurvature @3 :Float32;
  blendfulTrust @4 :Float32;
  modelCurvature @5 :Float32;
  blendfulGoingAround @6 :Bool;
  blendfulLeftProb @7 :Float32;
  blendfulRightProb @8 :Float32;
  blendfulLaneWidth @9 :Float32;
  truckRoom @10 :TruckRoom;  # HL-FEAT(truck-room)
  truckRoomLog @11 :TruckRoom;  # HL-FEAT(rear-truck): what Truck Room would do with both cameras, with the TruckRoomLog switch on. Moves nothing
  laneTurnWaiting @12 :Bool;  # HL-FEAT(lane-turn-wait): the turn hint is held back because the plan slows to a stop

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }

  # HL-FEAT(truck-room): fork-owned telemetry of openpilot/sunnypilot/modeld_v2/truck_room.py, written every model frame
  struct TruckRoom {
    reason @0 :Reason;
    bandLeft @1 :Float32;   # m from the lane centre, + = right: the band Blendful was given, both 0 = none
    bandRight @2 :Float32;  # m
    share @3 :Float32;      # 0 to 1, how much of the band is in force
    left @4 :Side;
    right @5 :Side;

    struct Side {
      found @0 :Bool;      # a long vehicle is in the next lane on this side
      occupied @1 :Bool;   # anything is
      tail @2 :Float32;    # m ahead of our bumper, carried on by its speed when out of view; 255 = nothing tracked
      length @3 :Float32;  # m, the part of the body the radar has seen
      speed @4 :Float32;   # m/s over the ground
      camera @5 :Bool;     # HL-FEAT(truck-cam): the road camera says it is a truck
      behind @6 :Bool;     # HL-FEAT(rear-truck): a truck came up from behind on this side and has not been gone for long
    }

    enum Reason {
      noTruck @0;
      active @1;
      switchedOff @2;
      noRadar @3;
      notSteering @4;
      tooSlow @5;
      laneChange @6;
      otherSide @7;
      laneLines @8;
      curve @9;
      narrowLane @10;
      modelAgainst @11;
      fault @12;
    }
  }
}

struct GpsLocationSP @0xcb9fd56c7057593a {
  latitude @0 :Float64;
  longitude @1 :Float64;
  speed @2 :Float32;
  bearingDeg @3 :Float32;
  horizontalAccuracy @4 :Float32;  # m
  bearingAccuracyDeg @5 :Float32;
  hasFix @6 :Bool;
  gpsOK @7 :Bool;  # a raw fix arrived in the last 2 s
  fused @8 :Bool;  # false while passing the raw fix through
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

# HL-FEAT(cell-check): how well the mobile data of the car's own modem works, behind the car's Wi-Fi router (openpilot/sunnypilot/cell_check/),
# while driving with the CellCheck switch on. For the log: nothing reads it. A message for each answer and at least one every 5 s. The cell's
# number is in here (only with the modem's password on the device), no position.
struct CellCheckSP @0xbd443b539493bc68 {
  version @0 :UInt16;         # cell_checkd.VERSION
  place @1 :Place;
  way @2 :Way;                # where the router's way out leads; only looked at away from home
  online @3 :Bool;            # the last connection to a public address worked; only away from home, as the next three
  delayMs @4 :Float32;        # how long it took, NaN without one
  checks @5 :UInt32;          # since the program started
  misses @6 :UInt32;
  uploads @7 :UInt32;         # since the program started: a new number = a new result in the next two
  upMbps @8 :Float32;         # 1 MB to a public speed test, 0 = it did not get through, NaN = none yet, or upError is no fault of the line
  upSeconds @9 :Float32;
  signalKnown @10 :Bool;      # the modem said the rest, at most 30 s ago; a value it did not give is NaN, its texts empty
  tech @11 :Text;             # the modem's own word, such as LTE or 5G
  operator @12 :Text;
  lteBands @13 :List(UInt16); # the main one first
  nrBands @14 :List(UInt16);
  bars @15 :Float32;
  rsrp @16 :Float32;          # dBm, 4G
  rsrq @17 :Float32;          # dB
  sinr @18 :Float32;          # dB
  nrRsrp @19 :Float32;        # the same for 5G
  nrRsrq @20 :Float32;
  nrSinr @21 :Float32;
  temp @22 :Float32;          # the modem's own temperature, C
  cell @23 :UInt64;           # 0 = not known
  upError @24 :Text;          # the kind of error of the last upload, empty = it got through
  watching @25 :Bool;         # false: the part that looks is not running, so online, way and delayMs say nothing

  enum Place {
    noRouter @0;              # not on the car's router: nothing is looked at
    home @1;                  # home answers through the router: only the modem's signal is looked at
    away @2;
  }

  enum Way {
    unknown @0;
    modem @1;
    other @2;                 # a house's Wi-Fi, or no way out at all
  }
}

# HL-FEAT(rear-truck): trucks in the two next lanes behind us, by the dash cam's rear view (openpilot/sunnypilot/rear_truck/), while that view is
# recorded and the TruckRoomLog or the TruckRoomRear switch is on. One reader: Truck Room. A message for each picture it looked at (about
# every 1.25 s) and one a second otherwise. No position and no picture are in here.
struct RearTruckSP @0xfc6241ed8877b611 {
  version @0 :UInt16;         # rear_watch.VERSION
  state @1 :State;
  faults @2 :UInt32;          # passes that ended in an error since the program started
  execTimeMs @3 :Float32;     # the look of this pass, 0 = none
  pictureAge @4 :Float32;     # s since that picture arrived; the dash cam's delay of about 1 s comes on top
  left @5 :Side;              # our left, our right
  right @6 :Side;
  unreadable @7 :UInt32;      # pictures that could not be decoded since the program started
  brightness @8 :Float32;     # of the last picture, 0 to 255: it has only learned daylight

  struct Side {
    lane @0 :Bool;            # the driving model sees a lane there; without one it is not looked at
    score @1 :Float32;        # the best spot of the last look; above rear_watch.CUT = a truck
    looks @2 :UInt8;          # how many of the last looks are kept
    truck @3 :Bool;           # a truck, bus, box truck, motorhome or big trailer
    coming @4 :Bool;          # and it has come nearer
    behind @5 :Float32;       # m behind our rear bumper, 0 without a truck
  }

  enum State {
    idle @0;                  # too slow
    looking @1;
    noPicture @2;             # nothing from the dash cam
  }
}

# HL-FEAT(truck-cam): the vehicles in the two next lanes, followed by radar, and what the road camera says about each
# (openpilot/sunnypilot/truck_cam/), with the TruckRoom or the TruckRoomCamera switch on. One reader: Truck Room, with the second one on.
# One message per frame of the driving model while there is such a vehicle, one a second otherwise. No position and no picture are in here.
struct TruckCamSP @0xa30662f84033036c {
  version @0 :UInt16;         # truck_model.VERSION
  state @1 :State;
  faults @2 :UInt32;          # passes that ended in an error since the program started
  execTimeMs @3 :Float32;     # the look of this pass, 0 = none
  vehicles @4 :List(Vehicle); # at most 3 on each side, left ones first, nearest first

  struct Vehicle {
    number @0 :UInt32;        # the same as long as it is followed
    right @1 :Bool;           # in the lane to our right, else to our left
    ahead @2 :Float32;        # m from our front bumper to the end of it that faces us
    speed @3 :Float32;        # m/s over the ground
    score @4 :Float32;        # the mean of the last looks; above truck_model.CUT = a truck
    looks @5 :UInt8;          # how many that is
    truck @6 :Bool;           # a truck, bus, box truck or motorhome
  }

  enum State {
    idle @0;                  # too slow, or no radar or lanes
    looking @1;
    noCalibration @2;
    noCamera @3;              # the camera type is not known, its picture stream is not there, or the picture has another size
  }
}

# HL-FEAT(stop-line): what the stop line finder saw in one forward-camera frame (openpilot/sunnypilot/stop_line/), with the
# StopLineLog, the ToyotaStopSignStopLine or the RedLightStopLine switch on. Two readers, each with its own switch on, take the line's
# stop point: the stop sign feature (HL-FEAT(sign-line)) and the red light one (HL-FEAT(light-line)). One message for every frame it looked at (at most 20 a second) while
# the car's camera reports a stop sign or openpilot's plan shows a stop, and one a second otherwise. Distances are metres
# ahead of the comma's camera along a flat road, at that frame's time. No position and no picture are in here.
struct StopLineSP @0xc86a3d38d13eb3ef {
  version @0 :UInt16;         # finder.VERSION: the rules and numbers behind this reading
  state @1 :State;
  trigger @2 :UInt8;          # why it is looking: 1 = the car's camera reports a stop sign, 2 = openpilot's plan shows a stop, 3 = both
  frameId @3 :UInt32;         # the camera frame that was read (the number in narrowRoadCameraState and modelV2)
  timestampEof @4 :UInt64;    # that frame's end-of-frame time, ns since boot
  frameLag @5 :Int8;          # that frame's number minus the frame of the motion estimate of this pass (0 = the same frame)
  pitch @6 :Float32;          # rad, the camera pitch used: the calibration plus this frame's nose dive
  pitchSource @7 :PitchSource;  # what decided the nose dive part
  height @8 :Float32;         # m, the camera height used
  bands @9 :List(Band);       # bright bands across the car's path, nearest first, at most 8
  execTimeMs @10 :Float32;    # time spent fetching and searching this frame (reading the inputs and sending are not in it)
  skipped @11 :UInt16;        # frames of the driving model passed over since the last reading in this run of looking
  faults @12 :UInt32;         # passes that ended in an error since the program started
  # HL-FEAT(line-model): which band is the stop line, and where the car would stop for it. LOGGED ONLY, like the rest: nothing acts on
  # it. The five below are 0 unless lineState is line, or done: then they are the
  # line that was passed (negative distances). In every message, also while
  # standing and in state idle (line_track.py)
  modelVersion @13 :UInt8;    # line_model.VERSION, 0 = the model is not running
  lineState @14 :LineState;
  lineDistance @15 :Float32;  # m ahead of the camera on the car's own path; carried on by the car's speed once it is too near to see
  lineSlant @16 :Float32;     # as Band.slant
  lineScore @17 :Float32;     # the mean of the model's looks at it
  lineLooks @18 :UInt8;
  wouldStopIn @19 :Float32;   # m the car would still roll to stop with its first front corner 0.3 m before the middle of the line; negative = past it
  # HL-FEAT(faint-line): the same question for bands too faint for the line above. LOGGED ONLY, nothing acts on it
  faintState @20 :LineState;
  faintDistance @21 :Float32;
  faintScore @22 :Float32;
  faintLooks @23 :UInt8;
  # HL-FEAT(sign-watch): a stop for a sign the car's camera did not report, as it would have been. LOGGED ONLY, nothing acts on it
  missKind @24 :MissKind;     # the one running now
  missEnd @25 :MissEnd;       # how it ended, or the last one did
  missCount @26 :UInt16;      # begun since the program started
  missNeed @27 :Float32;      # m/s2 it needed when it began
  missStopIn @28 :Float32;    # m still to roll to its stop point; 0 when none is running

  struct Band {
    distance @0 :Float32;     # m ahead of the camera, to the middle of the band
    contrast @1 :Float32;     # grey levels (0..255) above the road just before and after it
    score @2 :Float32;        # the contrast over the noise estimate; the study counted 3 or more as found
    step @3 :Float32;         # m of road in one step of the search at this distance: the reading cannot be finer than this
    slant @4 :Float32;        # m farther away per m to the left (from version 3; steps of 0.15): negative = the front left corner gets there first
    looked @5 :Bool;          # HL-FEAT(line-model): the model looked at this band in this frame, with this score:
    modelScore @6 :Float32;   # line_model.CUT or more on average = a stop line
  }

  enum State {
    idle @0;                  # neither reason to look
    looking @1;               # a frame was read; bands holds what was found, which may be nothing
    standing @2;              # a reason to look, but the car is not moving
    noCalibration @3;         # the camera calibration is not ready or not a number
    noCamera @4;              # the camera type is not known, its picture stream is not there, or the picture has another size
    noFrame @5;               # nothing to read: no new frame from the driving model, or no camera frame for three passes
  }

  enum LineState {
    none @0;                  # no band is held, or the model takes none of them for a line
    unsure @1;                # a band is held that the model has not looked at yet, or is not sure about
    line @2;
    done @3;                  # the front went over the line less than 25 m ago: nothing is taken for the next one yet
    off @4;                   # the model could not be loaded, or this part failed: off until the next start
  }

  enum MissKind {
    none @0;
    signalOff @1;
    signalOn @2;              # the crawl was planned first, then the turn signal came on
  }

  enum MissEnd {
    none @0;
    stop @1;                  # it came to the point where it would have stopped
    red @2;                   # the plan went all the way to a stop: a red light
    gone @3;                  # the plan no longer slowed: a green light, or nothing there
    car @4;                   # a car took the place
    faster @5;
    off @6;                   # this part failed: off until the next start
  }

  enum PitchSource {
    calibration @0;           # no reading (the once-a-second messages)
    motion @1;                # the driving model's motion estimate for the frame
    braking @2;               # the car's deceleration times the measured nose dive
  }
}

# HL-FEAT(road-weather): the road weather lookup (openpilot/sunnypilot/road_weather/), 1 Hz while driving with the
# RoadWeather switch on. Logged; selfdrived reads the allowance fields for the start-of-drive notice. The planner reads the
# verdict (usable, shadowLevel, rulesVersion, answers, answerRestored, ageS) and acts on it only with the WeatherCautionRoad
# setting on (weather_caution/road_input.py). No position and no road name are in here. A number that is not known is NaN.
struct RoadWeatherSP @0xa4f1eb3323f5f582 {
  # why no request is going out right now, and how the last finished request ended
  block @0 :Block;
  lastResult @1 :Result;

  # the answer in use: asked for no more than 20 minutes ago and 10 km away (usable); everything from here to riskRollover
  # is the answer's period in force and is "unknown" / NaN while there is no usable answer
  usable @2 :Bool;
  condition @3 :Condition;
  summaryIndex @4 :Int8;        # the service's own 0 green / 1 yellow / 2 red; -1 unknown
  roadType @5 :RoadType;
  periodIndex @6 :UInt8;        # which of the answer's 15-minute periods is in force ...
  periodOffsetS @7 :Float32;    # ... and how far into it, by the service's own clock
  ageS @8 :Float32;             # since the answer arrived
  movedM @9 :Float32;           # from the point last asked about to here
  roadTempC @10 :Float32;
  waterFilmMm @11 :Float32;
  iceMm @12 :Float32;
  snowCm @13 :Float32;
  chanceDry @14 :Float32;       # percent, as are the seven below
  chanceWet @15 :Float32;
  chanceSnow @16 :Float32;
  chanceIce @17 :Float32;
  riskHydroplane @18 :Float32;
  riskFog @19 :Float32;
  riskBlowingSnow @20 :Float32;
  riskRollover @21 :Float32;

  # the caution verdict (rules.verdict): first values to tune from these logs; the planner's road input reads it
  shadowLevel @22 :ShadowLevel;
  shadowReason @23 :ShadowReason;

  cold @24 :Bool;               # the car's own outside temperature says cold (3 C, until 5 C)
  fastRate @25 :Bool;           # asking every 2 minutes instead of every 5: cold, or the answer in use is not dry
  inFlight @26 :Bool;

  # this drive's requests, and the last finished one (lastError: an exception's class name or a fixed word)
  requests @27 :UInt32;
  answers @28 :UInt32;
  noRoad @29 :UInt32;
  failures @30 :UInt32;
  refusals @31 :UInt32;
  lastHttpStatus @32 :UInt16;
  lastError @33 :Text;
  lastDurationS @34 :Float32;
  lastBytes @35 :UInt32;

  # the month's allowance of accesses: counted on the device, or the service's own figure when that is lower
  accessesUsed @36 :UInt32;
  accessesLeft @37 :UInt32;
  accessesLimit @38 :UInt32;
  serviceRemaining @39 :Int32;  # the service's "remaining" at its last answer; -1 not stated
  allowanceNotice @40 :Bool;    # show the start-of-drive notice (decided once, when the drive starts)
  allowancePaused @41 :Bool;    # lookups are stopped: the reserve is reached or the service refused

  rulesVersion @42 :UInt8;
  answerRestored @43 :Bool;     # the answer in use was read back from the last-answer file after the program restarted

  enum Block {
    none @0;          # a request is going out
    noKey @1;
    countFile @2;     # the count of accesses cannot be read or written: no requests
    secondCopy @3;
    denied @4;        # the service turned the key down
    refused @5;       # the service says the allowance is used up
    budget @6;        # the device's own count reached the reserve
    hourLimit @7;
    inFlight @8;
    noPosition @9;
    notDue @10;
    noTunnel @11;     # the Home Tunnel switch is on and the tunnel is not connected
  }

  enum Result {
    none @0;
    answer @1;
    noRoad @2;        # the service knows no road near the position
    failed @3;
    refused @4;
    denied @5;
  }

  enum Condition {
    unknown @0;
    dry @1;
    moist @2;
    wet @3;
    slush @4;
    snow @5;
    ice @6;
  }

  enum RoadType {
    unknown @0;
    primary @1;
    secondary @2;
    other @3;
  }

  enum ShadowLevel {
    none @0;          # no verdict: never read as "normal"
    normal @1;
    wet @2;
    heavyWater @3;
    icy @4;
  }

  enum ShadowReason {
    none @0;
    dry @1;
    moist @2;
    wet @3;
    waterFilm @4;
    hydroplane @5;
    slush @6;
    snow @7;
    ice @8;
    iceChance @9;
  }
}
