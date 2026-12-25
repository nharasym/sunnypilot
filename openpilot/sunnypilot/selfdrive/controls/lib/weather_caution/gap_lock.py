"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(weather-caution): "the gap is locked", for the readers outside the planner. While a loud caution level is in force
(heavy rain, icy, slip; not the wet level) the planner follows at Relaxed whatever the saved setting is and says so in
longitudinalPlanSP.weatherCaution.gapLocked.
Three places go by that flag, through the functions here, so the driver sees one consistent state:
  controlsd    the dash bars: Relaxed's bars while locked (the Toyota car controller presses the car's distance button
               until the dash agrees)
  selfdrived   the distance button: a press while locked changes nothing and raises "Following Distance Locked"
  the screen   the comma's own gap bars: Relaxed's while locked, with the level's icon beside them
The saved setting (LongitudinalPersonality) is never written by any of this, so when the level ends everything returns to
it by itself. A longitudinalPlanSP that is not alive (the message hub's own test: none received for 0.5 s) or cannot be
read counts as not locked. This module imports nothing: it is loaded by controlsd, selfdrived and the screen.
"""

SERVICE = "longitudinalPlanSP"
RELAXED = 2     # log.LongitudinalPersonality.relaxed (pinned by test_weather_gap_lock)
SETTINGS = 3    # aggressive, standard, relaxed

# longitudinalPlanSP.weatherCaution.level (raw) -> the words on the screen
LABELS = {1: "Wet Roads", 2: "Icy Roads", 3: "Slippery Roads", 4: "Heavy Rain"}
REASON_ROAD_WEATHER = 8   # weatherCaution.reason (raw): the level comes from the looked-up road state
ROAD_FROZEN = 4           # weatherCaution.roadState (raw): no verdict right now, the level is held (both pinned by test_weather_gap_lock)


def gap_locked(sm) -> bool:
  """The planner says the gap is locked, in a message that is alive. Never raises."""
  try:
    return bool(sm.alive[SERVICE]) and bool(sm[SERVICE].weatherCaution.gapLocked)
  except Exception:
    return False


def shown_gap(sm, personality: int) -> int:
  """The gap to show (0 aggressive, 1 standard, 2 relaxed): Relaxed while locked, else the one given. Never raises."""
  return RELAXED if gap_locked(sm) else personality


def gap_press(sm, personality: int) -> tuple[int, bool]:
  """One release of the distance button: (the saved gap after it, the press was refused). Locked: the saved gap stays
  as it is and the press is refused. Not locked: the next setting down, as before this feature."""
  if gap_locked(sm):
    return personality, True
  return (personality - 1) % SETTINGS, False


def caution_level(sm) -> int:
  """The level in force (0 none, 1 wet, 2 icy, 3 slip, 4 heavy rain); 0 when the message is not alive or cannot be read.
  Never raises."""
  try:
    return int(sm[SERVICE].weatherCaution.level.raw) if sm.alive[SERVICE] else 0
  except Exception:
    return 0


def caution_label(sm) -> str:
  """The words for the level in force ("Slippery Roads"), or "" when there is none or it cannot be read."""
  return LABELS.get(caution_level(sm), "")


def caution_frozen(sm) -> bool:
  """The level in force comes from the road weather and there is no verdict behind it right now (no signal, no answer):
  the screen shows its icon at half strength. False when the message is not alive or cannot be read. Never raises."""
  try:
    wc = sm[SERVICE].weatherCaution
    return bool(sm.alive[SERVICE]) and int(wc.reason.raw) == REASON_ROAD_WEATHER and int(wc.roadState.raw) == ROAD_FROZEN
  except Exception:
    return False
