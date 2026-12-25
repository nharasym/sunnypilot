"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(weather-caution): the looked-up road state as a source of the caution level. Pure: no clock, no file, no setting.

The lookup program (sunnypilot/road_weather) publishes roadWeatherSP once a second with its verdict on the road where
the car is: normal, wet, heavy water, icy, or none. This is the planner's side of it, used only with the
WeatherCautionRoad setting on:
  read()      what one model frame makes of the newest message: a verdict it believes, or none
  RoadInput   the level those verdicts put in force
A verdict is believed when a message has been received, the newest is at most MESSAGE_FRESH_S old, it is marked valid
and usable (the program's own limits on the answer's age and distance), its rules version is this build's, and its
level is one this build knows. Anything else, a planner without the service included, is "no verdict".
The level:
  stricter verdict     up at once, any number of steps, but only from an answer at most RAISE_MAX_AGE_S old
  the same verdict     stays
  milder verdict       down only after EASE_ANSWERS different answers in a row were milder, to the stricter of them
  no verdict           frozen: it cannot rise or fall; after HOLD_S without a verdict it ends
So a message that cannot be trusted can end a level, after the hold, but never start one or make one stricter.
Time is the model frame clock and the message's own stamp, both the device's since-boot clock: the wall clock plays no
part, so a wrong date cannot make old weather look fresh.
"""
import dataclasses
import math

from openpilot.sunnypilot.road_weather import rules
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.levels import Level, stricter, strictest

SERVICE = "roadWeatherSP"
MESSAGE_FRESH_S = 5.0     # the newest message may be this old (the program sends one a second)
MESSAGE_AHEAD_S = 1.0     # ... and stamped this far ahead of the model frame, no further (the clock went back)
RAISE_MAX_AGE_S = 600.0   # a level starts or gets stricter only from an answer at most this old
EASE_ANSWERS = 2          # a level eases after this many different answers in a row were milder
HOLD_S = 600.0            # without a verdict the level in force is kept for this long

# the lookup program's verdict (rules.LEVEL_*, roadWeatherSP.shadowLevel) -> the caution level; "none" is not in here
LEVELS = {rules.LEVEL_NORMAL: Level.NORMAL, rules.LEVEL_WET: Level.WET, rules.LEVEL_HEAVY_WATER: Level.HEAVY_WATER,
          rules.LEVEL_ICY: Level.ICY}

# plain ints equal to custom.LongitudinalPlanSP.WeatherCaution.RoadState (pinned by test_weather_telemetry)
OFF, NO_MESSAGE, NO_VERDICT, FRESH, FROZEN, FAULT = range(6)


@dataclasses.dataclass(frozen=True)
class Reading:
  """What one frame makes of the newest roadWeatherSP."""
  live: bool = False            # one has been received and the newest is fresh
  level: int | None = None      # the verdict it carries, as a caution level; None: no verdict
  age_s: float = math.inf       # how old the answer behind the verdict is (inf: not stated)
  answers: int | None = None    # the program's count of answers this drive (None: not readable)
  restored: bool = False        # the answer was taken up from the program's file after it restarted


NOTHING = Reading()


def read(sm, t: int) -> Reading:
  """The newest roadWeatherSP at model time t (ns). A planner without the service, a message that was never received, one
  that is old or from ahead of the clock, and one whose fields cannot be read all give "no verdict". Never raises."""
  try:
    if not sm.recv_frame[SERVICE] > 0:
      return NOTHING
    behind = (int(t) - int(sm.logMonoTime[SERVICE])) / 1e9
    if not -MESSAGE_AHEAD_S <= behind <= MESSAGE_FRESH_S:
      return NOTHING
    msg = sm[SERVICE]
    answers, restored = int(msg.answers), bool(msg.answerRestored)
  except Exception:
    return NOTHING
  try:
    believed = bool(sm.valid[SERVICE]) and bool(msg.usable) and int(msg.rulesVersion) == rules.RULES_VERSION
    level = LEVELS.get(int(msg.shadowLevel.raw)) if believed else None
    age = float(msg.ageS)
  except Exception:
    return Reading(live=True, answers=answers, restored=restored)
  if not (math.isfinite(age) and age >= 0.0):
    age = math.inf
  return Reading(live=True, level=level, age_s=age, answers=answers, restored=restored)


class RoadInput:
  """The caution level the road weather puts in force. step() once per model frame; reset() when the setting is off."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.level = Level.NORMAL
    self.state = OFF
    self.hold_left = 0.0
    self._hold_t0: int | None = None    # model time of the first frame without a verdict
    self._answers: int | None = None    # the program's answer count at the last live message
    self._ease_n = 0                    # different answers in a row that were milder than the level in force
    self._ease_level = Level.NORMAL     # the strictest of what they said

  def step(self, r: Reading, t: int) -> int:
    """One frame: the reading and the model time (ns). Returns the level in force."""
    new_answer = self._new_answer(r)
    if r.level is None:
      return self._no_verdict(r, int(t))
    self._hold_t0, self.hold_left, self.state = None, 0.0, FRESH
    if stricter(r.level, self.level):
      self._ease_n = 0
      if 0.0 <= r.age_s <= RAISE_MAX_AGE_S:
        self.level = r.level
    elif r.level == self.level:
      self._ease_n = 0
    else:
      if self._ease_n == 0:
        self._ease_n, self._ease_level = 1, r.level
      else:
        self._ease_n += 1 if new_answer else 0
        self._ease_level = strictest(self._ease_level, r.level)
      if self._ease_n >= EASE_ANSWERS:
        self.level, self._ease_n = self._ease_level, 0
    return self.level

  def _new_answer(self, r: Reading) -> bool:
    """This reading comes from another answer than the last live one did. The count going back (the program restarted)
    is another answer too, unless it is the old one taken up again from the file."""
    if r.answers is None:
      return False
    changed = self._answers is not None and r.answers != self._answers
    self._answers = r.answers
    return changed and not r.restored

  def _no_verdict(self, r: Reading, t: int) -> int:
    idle = NO_VERDICT if r.live else NO_MESSAGE
    if self.level == Level.NORMAL:
      self._hold_t0, self.hold_left, self.state = None, 0.0, idle
      return self.level
    if self._hold_t0 is None:
      self._hold_t0 = t
    held = (t - self._hold_t0) / 1e9
    if not 0.0 <= held < HOLD_S:      # used up, or the clock went back: a clock must not hold a level for longer
      self.level, self._ease_n = Level.NORMAL, 0
      self._hold_t0, self.hold_left, self.state = None, 0.0, idle
      return self.level
    self.hold_left, self.state = HOLD_S - held, FROZEN
    return self.level
