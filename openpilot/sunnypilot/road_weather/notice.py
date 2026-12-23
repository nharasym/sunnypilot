"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(road-weather): what the driver is shown about the road weather allowance. Two things, both read from the
program's message and nothing else:

  the start-of-drive notice (selfdrived)   from rules.NOTICE_AT accesses used in the period, the program sets
      `allowanceNotice` for the whole drive. selfdrived raises the event once per drive, for one frame; the alert stays up
      for SHOW_S and says how many accesses are left.
  the status drum item (the driving screen)   while lookups are stopped (`allowancePaused`: the reserve is reached or the
      service refused), the top-right drum carries an amber "weather" badge over "paused", for as long as that lasts.

Nothing here may ever be a reason selfdrived or the screen stops: every function swallows its own errors and answers
"nothing to show". The message is in selfdrived's ignore lists, so one that never arrives is not a communication fault.
This module imports nothing: selfdrived loads it on every drive, whether the feature is on or not.
"""
SERVICE = "roadWeatherSP"
AFTER_S = 6.0     # not before this long after selfdrived started: the start-of-drive notice (5 s) has left the screen
SHOW_S = 6.0
TITLE = "Road Weather"
TITLE_PAUSED = "Road Weather Paused"
# the drum item: a word badge with one line under it, in the amber of the tunnel's item (a nuisance, not a fault)
DRUM_WORD = "weather"
DRUM_LINE = "paused"
AMBER = (255, 175, 3)
BADGE_INK = (20, 20, 20)


def wanted(sm) -> bool:
  """A message has arrived and asks for the notice. Never raises."""
  try:
    return bool(sm.recv_frame[SERVICE] > 0 and sm[SERVICE].allowanceNotice)
  except Exception:
    return False


def lines(sm) -> tuple[str, str]:
  """The notice's two lines. Never raises."""
  try:
    msg = sm[SERVICE]
    return (TITLE_PAUSED if msg.allowancePaused else TITLE), f"{max(0, int(msg.accessesLeft)):,} Accesses Left"
  except Exception:
    return TITLE, ""


class Latch:
  """Once per drive: True on the one frame the event is to be raised."""

  def __init__(self):
    self.shown = False

  def update(self, sm, running_s: float, initialized: bool) -> bool:
    try:
      if self.shown or not initialized or not running_s >= AFTER_S or not wanted(sm):
        return False
      self.shown = True
      return True
    except Exception:
      return False


def paused(sm) -> bool:
  """The drum's item is up: a live message says lookups are stopped. The program publishes every second while it runs, so
  with the switch off, or the program gone, there is no live message and nothing is shown. Never raises."""
  try:
    return bool(sm.alive[SERVICE] and sm[SERVICE].allowancePaused)
  except Exception:
    return False
