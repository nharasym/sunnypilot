"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(weather-caution): "Weather Caution", the planner's part. One object in the longitudinal planner decides a level
(normal, wet, heavy water, icy, slip: levels.py) and, while the level is not normal:
  the limit   the planner's final request is held under a limit (1.2 m/s2 wet, 1.0 heavy water, 0.8 icy and slip). The
              limit only ever lowers a request for acceleration: it is never below 0.8, so it cannot ask for braking
and at the loud levels (heavy water, icy, slip; wet is the quiet one and does none of these):
  the gap     the planner follows at Relaxed whatever the saved setting is ("gap locked"). The saved setting is never
              written: the dash bars, the gap button and the screen read gapLocked from longitudinalPlanSP
  the boost   what Acceleration Boost adds to the model's request is faded out
  passing     passing acceleration starts nothing, and a pass in progress ends softly
  the alert   one announcement when a level starts or gets stricter ("Slippery Roads / Driving Cautiously"), made while
              openpilot controls the speed; a level that starts before that is announced at the next engagement
Nothing here steps. The limit moves toward its value at RAMP (RAMP_SLIP_DOWN on the way down for slip) and back up
at RAMP; while the driver controls the speed (the planner's reset state) it follows the car, so handing back never
steps either. The boost fades over BOOST_FADE_OUT_S and returns over BOOST_FADE_IN_S.

Sources of the level in this version:
  slip        the car's own slip indicator (carStateSP.slipLamp) coming on at SLIP_MIN_SPEED or more starts SLIP_HOLD_S
              of the slip level, whoever is driving; a new such light starts the time again. The speed is taken on the
              frame the light comes on and holds for as long as that light stays lit: a light that came on below the
              line starts nothing however fast the car is by the time it goes out. Wheel spin while pulling away starts
              nothing either: a light that comes on below LAUNCH_MAX_SPEED within LAUNCH_WINDOW_S of the car being at
              LAUNCH_SLOW_SPEED or less (Slip Pause's own three launch numbers). Of the recorded launch spins every one
              came on below the line, and one in three was still lit above it. Time is the model frame clock; nothing
              is kept across an ignition cycle
  forced      a developer value (FORCE_PARAM, cleared when the drive ends and at every manager start, in no settings
              page) sets a level, so the lock, the bars and the limit can be checked on a dry road
  the road    with the second switch (ROAD_PARAM) on as well: the looked-up road state (roadWeatherSP, road_input.py)
              starts wet, heavy water or icy. Up at once, down after two answers, frozen without a verdict. With that
              switch off the message is never read. An error in this part, a failed read of its switch included,
              switches this part off for the rest of the drive and leaves the slip level working
The level in force is the strictest of the three. With the switch (PARAM) off, on a car without openpilot longitudinal
control, or after any other internal error, the level is normal, the latch is forgotten and whatever was in force is
released through the same ramps.

The planner calls, in this order, once per model frame: update(sm), personality(p), fade_boost(before, after),
limit(a, reset_state), fill(plan_sp). None of them raises.
"""
import math

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.levels import LOUD, Level, Reason, milder, stricter, strictest

PARAM = "WeatherCaution"                  # the switch: PERSISTENT | BACKUP, BOOL, default "0"
ROAD_PARAM = "WeatherCautionRoad"         # "Act on Road Weather": PERSISTENT | BACKUP, BOOL, default "0"; read while PARAM is on
FORCE_PARAM = "WeatherCautionForceLevel"  # developer value, gone when the drive ends: INT; 1 wet, 2 icy, 3 slip, 4 heavy water
PARAMS_EVERY_FRAMES = int(PARAMS_UPDATE_PERIOD / DT_MDL)

SLIP_MIN_SPEED = 25.0 * CV.MPH_TO_MS  # a slip light that comes on below this starts nothing
LAUNCH_SLOW_SPEED = 10.0 * CV.MPH_TO_MS  # pulling away: the car was at this speed or less ...
LAUNCH_WINDOW_S = 10.0                   # ... within this long before the light came on ...
LAUNCH_MAX_SPEED = 35.0 * CV.MPH_TO_MS   # ... and the light came on below this
SLIP_HOLD_S = 600.0                   # the slip level lasts this long after the last such light
LIMIT_WET = 1.2                       # m/s2
LIMIT_HEAVY = 1.0                     # m/s2, heavy water ("Heavy Rain")
LIMIT_ICY = 0.8                       # m/s2, the slip level too
RAMP = 0.5                            # m/s3, the limit's rate both ways
RAMP_SLIP_DOWN = 1.0                  # m/s3, the limit's rate on the way down at the slip level
BOOST_FADE_OUT_S = 0.5                # the boost's share goes from all to none in this time
BOOST_FADE_IN_S = 2.0                 # and comes back in this time
ANNOUNCE_S = 5.0                      # the announcement: its event is raised for this long in one go
ANNOUNCE_SEEN_S = 3.0                 # one cut short after this long counts as made; cut short earlier it is made again
ANNOUNCE_QUIET_S = 1.5                # it waits until the slip light has been off this long (the Slip Pause alerts)
REANNOUNCE_S = 900.0                  # a loud road weather level back within this long of its last frame is not announced again
ANNOUNCE_FRAMES = int(round(ANNOUNCE_S / DT_MDL))
ANNOUNCE_SEEN_FRAMES = int(round(ANNOUNCE_SEEN_S / DT_MDL))
ANNOUNCE_QUIET_FRAMES = int(round(ANNOUNCE_QUIET_S / DT_MDL))

RELAXED = log.LongitudinalPersonality.relaxed
EventNameSP = custom.OnroadEventSP.EventName


LIMITS = {Level.NORMAL: ACCEL_MAX, Level.WET: LIMIT_WET, Level.HEAVY_WATER: LIMIT_HEAVY, Level.ICY: LIMIT_ICY, Level.SLIP: LIMIT_ICY}
LIMIT_FLOOR = min(LIMITS.values())
# the loud levels' announcements. The wet level has none: its event (weatherCautionWet) stays defined and is never raised
ANNOUNCE = {Level.HEAVY_WATER: EventNameSP.weatherCautionHeavyWater, Level.ICY: EventNameSP.weatherCautionIcy,
            Level.SLIP: EventNameSP.weatherCautionSlip}
FORCEABLE = (Level.WET, Level.ICY, Level.SLIP, Level.HEAVY_WATER)   # what the developer value can set
ROAD_LEVELS = (Level.WET, Level.HEAVY_WATER, Level.ICY)             # what the road weather can put in force
ROAD_LOUD = tuple(level for level in ROAD_LEVELS if level in LOUD)  # ... and of those, the ones that are announced


def _ns(seconds: float) -> int:
  return int(round(seconds * 1e9))


def since(t: int, t0: int | None) -> float:
  """Seconds from model time t0 to t (ns); inf when there is no t0."""
  return math.inf if t0 is None else (int(t) - int(t0)) / 1e9


def slip_starts(lamp, v_ego, since_slow: float = math.inf) -> bool:
  """Whether a slip light that comes on at this speed counts. lamp: carStateSP.slipLamp, the car's 3-bit indicator
  value: not 0 while the light is lit, 0 once its message is stale (opendbc slip_pause.py). since_slow: seconds since
  the car was last at LAUNCH_SLOW_SPEED or less (inf: never). It counts at SLIP_MIN_SPEED or more, unless the car is
  pulling away: below LAUNCH_MAX_SPEED within LAUNCH_WINDOW_S of that slow moment. A speed that is not a number counts
  as no speed; a slow moment in the future (the clock went back) counts as none."""
  v = float(v_ego)
  if not (bool(lamp) and math.isfinite(v) and v >= SLIP_MIN_SPEED):
    return False
  pulling_away = v < LAUNCH_MAX_SPEED and 0.0 <= since_slow <= LAUNCH_WINDOW_S
  return not pulling_away


def hold_left(t: int, t0: int | None) -> float:
  """Seconds of the slip level left at model time t (ns) when the last counted light was at t0. 0.0 when there was none,
  when the time is used up, or when the clock is behind t0 (a clock that went back must not hold the level for longer)."""
  if t0 is None:
    return 0.0
  dt = (int(t) - int(t0)) / 1e9
  if not 0.0 <= dt < SLIP_HOLD_S:
    return 0.0
  return SLIP_HOLD_S - dt


def forced_level(value) -> int:
  """The developer value as a level: 1 to 4 (the log's own numbers); anything else (unset, text, another number) is no
  forced level."""
  try:
    level = int(value)
  except (TypeError, ValueError):
    return Level.NORMAL
  return level if level in FORCEABLE else Level.NORMAL


def resolve(slip: bool, forced: int, road: int = Level.NORMAL) -> tuple[int, int]:
  """(level, reason): the strictest of the slip level, the road weather's and the forced one. At the same level the slip
  is the reason before the road weather, and the road weather before the forced value."""
  level, reason = Level.NORMAL, Reason.NONE
  if forced in FORCEABLE:
    level, reason = forced, Reason.FORCED
  if road in ROAD_LEVELS and not stricter(level, road):
    level, reason = road, Reason.ROAD_WEATHER
  if slip:
    level, reason = Level.SLIP, Reason.SLIP
  return level, reason


def next_limit(limit: float, target: float, dt: float, slip: bool, reset: bool, a: float) -> float:
  """The limit one frame on. reset (the driver controls the speed): it follows the car's own acceleration a between the
  target and ACCEL_MAX, so the frame the planner takes over again starts where the car is. Otherwise it moves toward
  the target: down at RAMP (RAMP_SLIP_DOWN for slip), up at RAMP. Always within [LIMIT_FLOOR, ACCEL_MAX]."""
  target = min(max(float(target), LIMIT_FLOOR), ACCEL_MAX)
  limit = float(limit)
  if not math.isfinite(limit):
    limit = target
  if reset:
    a = float(a)
    new = max(target, min(ACCEL_MAX, a)) if math.isfinite(a) else max(target, limit)
  else:
    down = RAMP_SLIP_DOWN if slip else RAMP
    new = min(max(target, limit - down * dt), limit + RAMP * dt)
  return min(max(new, LIMIT_FLOOR), ACCEL_MAX)


def next_fade(fade: float, cautious: bool, dt: float) -> float:
  """The share of the boost let through, one frame on: toward 0 while cautious (a loud level), toward 1 otherwise."""
  fade = float(fade)
  if not math.isfinite(fade):
    fade = 0.0 if cautious else 1.0
  step = -dt / BOOST_FADE_OUT_S if cautious else dt / BOOST_FADE_IN_S
  return min(max(fade + step, 0.0), 1.0)


class WeatherCaution:
  def __init__(self, CP, events_sp=None, params=None, dt: float = DT_MDL):
    """Reads nothing and cannot raise. events_sp: the planner's EventsSP (None: nothing is announced). params: anything
    with get_bool() and get() (tests); None -> Params(), made on the first settings read inside update()'s try."""
    self.params = params
    self.events_sp = events_sp
    try:
      self._inert = not bool(CP.openpilotLongitudinalControl)
    except Exception:
      self._inert = True
    self._dt = float(dt)
    self._frame = -1
    self._faulted = False
    self._setting_on = False
    self._forced = Level.NORMAL
    self._road_on = False              # the second switch, with the first
    self._road = road_input.RoadInput()
    self._road_faulted = False         # an exception in the road weather part: that part is off for the rest of the drive

    self._slip_t0: int | None = None   # model time of the last counted slip light
    self._slip_prev = False            # the previous frame had a counted light (for the count)
    self._slip_count = 0
    self._slow_t: int | None = None    # model time the car was last at LAUNCH_SLOW_SPEED or less
    self._lamp_prev = False            # the light was lit on the previous frame
    self._lamp_counts = False          # the light that is lit now counted on the frame it came on

    self._level = Level.NORMAL
    self._reason = Reason.NONE
    self._time_left = 0.0
    self._limit = float(ACCEL_MAX)
    self._limiting = False
    self._fade = 1.0

    self._announced = Level.NORMAL     # the strictest loud level announced since the level was last normal or wet
    # per loud road weather level: model time of the last frame on which that level, or a stricter one, was in force
    # from the road weather and counted as announced
    self._told: dict[int, int] = {}
    self._announce_level = Level.NORMAL  # the level of the announcement that is running (normal: none is)
    self._announce_frames = 0          # frames its event has been raised on so far
    self._quiet = ANNOUNCE_QUIET_FRAMES  # frames since the slip light was last lit, counted up to the wait

  # ---------------------------------------------------------------- what the planner and the telemetry read

  @property
  def level(self) -> int:
    return self._level

  @property
  def reason(self) -> int:
    return self._reason

  @property
  def cautious(self) -> bool:
    """A level other than normal is in force. `_faulted` is only ever compared by identity, as in PassAccel."""
    return self._faulted is False and self._level != Level.NORMAL

  @property
  def loud(self) -> bool:
    """A loud level is in force: the gap is locked, the boost fades out, no pass starts."""
    return self._faulted is False and self._level in LOUD

  @property
  def gap_locked(self) -> bool:
    return self.loud

  @property
  def pass_blocked(self) -> bool:
    return self.loud

  @property
  def accel_limit(self) -> float:
    return self._limit

  @property
  def boost_fade(self) -> float:
    return self._fade

  @property
  def faulted(self) -> bool:
    return self._faulted is not False

  # ---------------------------------------------------------------- planner interface
  # As in PassAccel, each call has two layers: the inner except latches the fault, the outer one catches anything the
  # handler itself could raise, so no path leaves these methods with an exception.

  def update(self, sm) -> None:
    """Once per cycle, before the planner reads the gap. Decides the level and steps the boost fade. Never raises."""
    try:
      if self._faulted is False:
        try:
          self._step(sm)
          return
        except Exception:
          self._fault("update")
      elif self._faulted is not True:
        self._fault("update: the fault latch holds a value that is neither True nor False")
      self._release()
    except Exception:
      pass

  def personality(self, personality):
    """The gap the planner and the solver use: Relaxed while the gap is locked, else the saved setting. Never raises."""
    try:
      if self.gap_locked:
        return RELAXED
    except Exception:
      pass
    return personality

  def fade_boost(self, before, after):
    """The model's request after Acceleration Boost (after), with what the boost added to the request (after - before)
    scaled by the fade. Only ever between the two; a boost that added nothing or lowered the request is left alone.
    Never raises."""
    try:
      fade = self._fade
      if fade >= 1.0:
        return after
      extra = float(after) - float(before)
      if not (math.isfinite(extra) and extra > 0.0):
        return after
      return float(before) + extra * max(fade, 0.0)
    except Exception:
      return after

  def limit(self, a, reset_state):
    """The planner's final request under the limit; steps the limit one frame. A request that is not a number is
    returned as it is. Never raises. A fault in here still leaves through the ramp: that frame's request goes out
    under the last limit plus one step of RAMP (plain arithmetic, so the release cannot stall), never unlimited."""
    last = self._limit
    try:
      try:
        target = LIMITS[self._level] if self._faulted is False else ACCEL_MAX
        self._limit = next_limit(self._limit, target, self._dt, self._level == Level.SLIP, bool(reset_state), a)
        self._limiting = False
        value = float(a)
        if math.isfinite(value) and value > self._limit:
          self._limiting = True
          return float(self._limit)
        return a
      except Exception:
        self._fault("limit")
        self._limiting = False
        self._limit = min(float(ACCEL_MAX), max(LIMIT_FLOOR, float(last)) + RAMP * self._dt)
        value = float(a)
        if math.isfinite(value) and value > self._limit:
          self._limiting = True
          return float(self._limit)
    except Exception:
      pass
    return a

  def fill(self, plan_sp) -> None:
    """Write LongitudinalPlanSP.weatherCaution (every field, every frame). The field is read here, inside the try, so a
    schema without it cannot raise in the planner. Never raises."""
    try:
      msg = plan_sp.weatherCaution
      msg.level = self._level if self._faulted is False else Level.NORMAL
      msg.reason = self._reason if self._faulted is False else Reason.NONE
      msg.gapLocked = bool(self.gap_locked)
      msg.accelLimit = float(self._limit)
      msg.limiting = bool(self._limiting)
      msg.timeLeft = float(self._time_left)
      msg.slipCount = int(min(self._slip_count, 65535))
      msg.boostFade = float(self._fade)
      msg.switchOn = bool(self._setting_on) and not self._inert
      msg.fault = self._faulted is not False
      msg.roadLevel = self._road.level
      msg.roadState = road_input.FAULT if self._road_faulted is not False else self._road.state
      msg.roadHoldLeft = float(self._road.hold_left)
      msg.roadSwitchOn = bool(self._road_on)   # only ever read with the first switch on, on a car this feature runs on
    except Exception:
      pass

  # ---------------------------------------------------------------- internals

  def _step(self, sm) -> None:
    self._frame += 1
    if self._inert:
      self._normal()
      return
    if self._frame % PARAMS_EVERY_FRAMES == 0:
      self._read_settings()
    if not self._setting_on:
      self._normal()
      return

    t = int(sm.logMonoTime['modelV2'])
    v_ego = float(sm['carState'].vEgo)
    lamp = bool(sm['carStateSP'].slipLamp)
    if math.isfinite(v_ego) and v_ego <= LAUNCH_SLOW_SPEED:
      self._slow_t = t
    if not lamp:
      self._lamp_counts = False
    elif not self._lamp_prev:
      self._lamp_counts = slip_starts(lamp, v_ego, since(t, self._slow_t))   # decided once, as the light comes on
    self._lamp_prev = lamp
    counted = lamp and self._lamp_counts
    if counted:
      self._slip_t0 = t
      if not self._slip_prev:
        self._slip_count += 1
    self._slip_prev = counted
    left = hold_left(t, self._slip_t0)
    if left <= 0.0:
      self._slip_t0 = None
    self._time_left = left
    self._level, self._reason = resolve(left > 0.0, self._forced, self._road_level(sm, t))
    self._fade = next_fade(self._fade, self._level in LOUD, self._dt)
    self._announce(bool(sm['selfdriveState'].enabled), lamp, t)

  def _road_level(self, sm, t: int) -> int:
    """The level the road weather puts in force on this frame; normal with its switch off (the message is not read then)
    and after an error in here, which ends this part for the rest of the drive and nothing else."""
    if self._road_faulted is not False:
      return Level.NORMAL
    try:
      if not self._road_on:
        self._road.reset()
        return Level.NORMAL
      return self._road.step(road_input.read(sm, t), t)
    except Exception:
      self._road_fault()
      return Level.NORMAL

  def _road_fault(self) -> None:
    """Latch the road weather part off for the rest of the drive: no level from it. Reports once. Nothing else of the
    feature is touched. Never raises."""
    first = self._road_faulted is not True
    self._road_faulted = True
    try:
      self._road.reset()
      if first:
        cloudlog.exception("weather caution: fault in the road weather part; that part is off until the next drive")
    except Exception:
      pass

  def _announce(self, engaged: bool, lamp: bool, t: int) -> None:
    """One announcement per loud level that starts or gets stricter: its event raised for ANNOUNCE_S in one go (the alert
    is up for as long as the event is). It is made while openpilot controls the speed and the slip light has been off for
    ANNOUNCE_QUIET_S: a level that started before that waits, so the alert is not spent underneath the Slip Pause
    alerts that the same light raises, and a slip that also cancelled cruise is announced at the next engagement.
    One cut short (a disengagement, a new light) after ANNOUNCE_SEEN_S counts as made; cut short earlier it starts
    again in full. A level that eases is not announced. The wet level is never announced and counts as normal here.
    A loud level from the road weather is not announced again while it, or a stricter road weather level, was in force
    less than REANNOUNCE_S ago (counted from that level's last frame): icy that eases to heavy water and comes back says
    "Icy Roads" once. A road weather level the car fell back to when a slip level ended counts as said. The slip level
    and the forced one are not part of that rule."""
    level = self._level if self._level in ANNOUNCE else Level.NORMAL
    self._quiet = 0 if lamp else min(self._quiet + 1, ANNOUNCE_QUIET_FRAMES)
    if stricter(self._announced, level):
      self._announced = level
    wanted = stricter(level, self._announced) and engaged and self._quiet >= ANNOUNCE_QUIET_FRAMES
    if wanted and self._told_lately(level, t):
      self._announced, wanted = level, False
    if self._announce_frames > 0 and (not wanted or level != self._announce_level):
      if self._announce_frames >= ANNOUNCE_SEEN_FRAMES:
        self._announced = milder(level, strictest(self._announced, self._announce_level))
        wanted = wanted and stricter(level, self._announced)
      self._announce_level, self._announce_frames = Level.NORMAL, 0
    if wanted:
      self._announce_level = level
      self._announce_frames += 1
      event = ANNOUNCE[level]
      if self.events_sp is not None and not self.events_sp.has(event):
        self.events_sp.add(event)
      if self._announce_frames >= ANNOUNCE_FRAMES:
        self._announced = level
        self._announce_level, self._announce_frames = Level.NORMAL, 0
    if self._reason == Reason.ROAD_WEATHER and level != Level.NORMAL and not stricter(level, self._announced):
      for covered in ROAD_LOUD:      # the level in force covers every milder loud one too
        if not stricter(covered, level):
          self._told[covered] = t

  def _told_lately(self, level: int, t: int) -> bool:
    """This road weather level, or a stricter one, was in force and counted as announced less than REANNOUNCE_S ago."""
    if self._reason != Reason.ROAD_WEATHER:
      return False
    return 0.0 <= since(t, self._told.get(level)) < REANNOUNCE_S

  def _read_settings(self) -> None:
    if self.params is None:
      self.params = Params()
    self._setting_on = bool(self.params.get_bool(PARAM))
    self._forced = forced_level(self.params.get(FORCE_PARAM)) if self._setting_on else Level.NORMAL
    self._road_on = self._read_road_switch() if self._setting_on else False

  def _read_road_switch(self) -> bool:
    """The second switch. A read that fails (a params library that does not know the key) is a fault of the road weather
    part alone, and the switch counts as off: the slip level must not go down with it."""
    try:
      return bool(self.params.get_bool(ROAD_PARAM))
    except Exception:
      self._road_fault()
      return False

  def _normal(self) -> None:
    """Switch off or not this car's feature: no level, the latch forgotten, the boost on its way back."""
    self._slip_t0 = None
    self._slip_prev = False
    self._slow_t = None
    self._lamp_prev = self._lamp_counts = False
    self._level, self._reason, self._time_left = Level.NORMAL, Reason.NONE, 0.0
    self._fade = next_fade(self._fade, False, self._dt)
    self._announced = self._announce_level = Level.NORMAL
    self._announce_frames, self._quiet = 0, ANNOUNCE_QUIET_FRAMES
    self._told = {}
    self._road.reset()

  def _release(self) -> None:
    """After a fault: nothing is decided any more. The boost comes back over BOOST_FADE_IN_S; limit() lets the limit
    go up at RAMP."""
    self._level, self._reason, self._time_left = Level.NORMAL, Reason.NONE, 0.0
    self._announce_level, self._announce_frames = Level.NORMAL, 0
    self._fade = min(1.0, max(0.0, float(self._fade)) + self._dt / BOOST_FADE_IN_S)
    self._road.reset()

  def _fault(self, where: str) -> None:
    """Latch the feature off for the rest of the drive. Reports once."""
    first = self._faulted is not True
    self._faulted = True
    self._level, self._reason, self._time_left = Level.NORMAL, Reason.NONE, 0.0
    self._slip_t0 = None
    self._road.reset()
    if first:
      try:
        cloudlog.exception(f"weather caution: fault in {where}; off until the next drive")
      except Exception:
        pass
