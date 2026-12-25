"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(weather-caution): the caution levels, which one is stricter, and which ones are loud. Plain numbers and tables,
no imports: the planner's part (weather_caution.py) and the road weather input (road_input.py) both read this.

  normal        nothing
  wet           the quiet level: the acceleration limit and the raindrop, nothing else
  heavy water   "Heavy Rain" on the screen: a wet road with a lot of water on it
  icy           slush, snow, ice, or a high chance of ice
  slip          the 10 minutes after the car's own slip light
The last three are the loud ones: the gap locked to Relaxed, Acceleration Boost faded out, Passing Acceleration blocked,
and one announcement.
"""


class Level:
  """Plain ints equal to custom.LongitudinalPlanSP.WeatherCaution.Level (pinned by test_weather_telemetry). The numbers
  are the log's and may only be added to; heavy water came after slip, so a higher number is NOT the stricter level.
  ORDER says which is."""
  NORMAL = 0
  WET = 1
  ICY = 2
  SLIP = 3
  HEAVY_WATER = 4


class Reason:
  """Plain ints equal to custom.LongitudinalPlanSP.WeatherCaution.Reason: why the level is what it is. 1 to 5 are not
  produced by this version (the road weather's own detail is in the lookup program's message, its shadowReason)."""
  NONE = 0
  RAIN = 1
  HEAVY_RAIN = 2
  SNOW = 3
  FREEZING_RAIN = 4
  FOG = 5
  SLIP = 6
  FORCED = 7
  ROAD_WEATHER = 8


ORDER = (Level.NORMAL, Level.WET, Level.HEAVY_WATER, Level.ICY, Level.SLIP)   # from the mildest to the strictest
LOUD = frozenset((Level.HEAVY_WATER, Level.ICY, Level.SLIP))
_RANK = {level: place for place, level in enumerate(ORDER)}


def rank(level) -> int:
  """The level's place in ORDER (0: normal). A value that is no level counts as normal. Never raises."""
  try:
    return _RANK.get(level, 0)
  except TypeError:
    return 0


def stricter(a, b) -> bool:
  """Level a is stricter than level b."""
  return rank(a) > rank(b)


def strictest(*levels) -> int:
  """The strictest of the levels given; normal for none, and for values that are no level."""
  best = Level.NORMAL
  for level in levels:
    if rank(level) > rank(best):
      best = level
  return best


def milder(a, b) -> int:
  """The milder of two levels (a value that is no level counts as normal and comes back as normal)."""
  a = a if rank(a) > 0 else Level.NORMAL
  b = b if rank(b) > 0 else Level.NORMAL
  return a if rank(a) <= rank(b) else b
