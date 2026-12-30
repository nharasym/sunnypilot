"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.


HL-FEAT(rear-camera): what the driving screen's status drum says about the dash cam recorder (a fault of any kind is
flagged like the eGPU's). One badge and one short line, only while something is
wrong. Amber: nothing in the driving stack depends on it. The program leaves its state in a small file in memory (no flash wear) every
two seconds; a program that died leaves an old one, so the age is judged too. Pure but for read() and write().
"""
import json
import os
import sys

PATH = os.path.join("/tmp" if sys.platform == "darwin" else "/dev/shm", "rear_camera_state.json")
PARKED, JOINING, NOT_SAVED, NO_ANSWER, NOT_REAR, NOT_SAVING, RECORDING = ("parked", "joining", "not_saved", "no_answer", "not_rear", "not_saving",
                                                                         "recording")
STATUS_TEXT = {                 # the settings page's line
  PARKED: "parked", JOINING: "looking for the dash cam", NOT_SAVED: "join the dash cam's Wi-Fi once on the device", NO_ANSWER: "dash cam does not answer",
  NOT_REAR: "wrong view: set Live Video Source to Rear Camera", NOT_SAVING: "cannot save the video", RECORDING: "recording",
}
BADGE_WORD = "REAR"
STOPPED_LINE = "stopped"
LINES = {JOINING: "no Wi-Fi", NOT_SAVED: "not set up", NO_ANSWER: "no video", NOT_REAR: "wrong view", NOT_SAVING: "can't save"}
START_S = 60.0                  # after the start of a drive: the dash cam and the program are still coming up
LASTS_S = 8.0                   # shorter hiccups are not shown
WRITE_S = 2.0
STALE_S = 40.0                  # one try to join the Wi-Fi can keep the program busy for 25 s


def write(state: str, now: float, path: str = PATH) -> None:
  try:
    with open(path + ".tmp", "w") as f:
      json.dump({"state": state, "t": now}, f)
    os.replace(path + ".tmp", path)
  except OSError:
    pass


def read(path: str = PATH) -> dict | None:
  try:
    with open(path) as f:
      d = json.load(f)
  except (OSError, ValueError):
    return None
  return d if isinstance(d, dict) else None


def fault_line(state, now: float) -> str | None:
  """the line for this state file, None when all is well"""
  t = state.get("t") if isinstance(state, dict) else None
  if not isinstance(t, (int, float)) or not 0.0 <= now - t <= STALE_S:
    return STOPPED_LINE
  return LINES.get(state.get("state"))


class FaultTracker:
  """update() every frame; what it returns is drawn"""

  def __init__(self):
    self._driving_since: float | None = None
    self._bad_since: float | None = None

  def update(self, on: bool, started: bool, state, now: float) -> str | None:
    if not (on and started):
      self._driving_since = self._bad_since = None
      return None
    if self._driving_since is None:     # also when the switch goes on in mid-drive: the program is only starting
      self._driving_since = now
    line = fault_line(state, now)
    if line is None:
      self._bad_since = None
      return None
    if self._bad_since is None:
      self._bad_since = now
    return line if now - self._driving_since >= START_S and now - self._bad_since >= LASTS_S else None
