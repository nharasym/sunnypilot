"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(torque-cap): the steering torque limit setting (ToyotaSteerTorqueMax) as the comma 4 (mici) row shows and writes it
(plan 2.1). Pure: no raylib, no Params, no messaging, so tests/test_torque_cap_settings.py imports it as is. Every number comes
from opendbc's torque_cap.py, the one home of the torque-cap numbers.
- The screen shows what the next car start would latch: a stored value off the 50 grid or outside 1500..3800 shows as 1500,
  exactly as torque_cap_code() reads it.
- The only key written is ToyotaSteerTorqueMax, as a plain int (Params' INT type takes nothing else). Nothing here writes
  OnroadCycleRequested: a new value waits for the next car start or Always Offroad cycle.
"""
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_BASE, TORQUE_CAP_MAX, TORQUE_CAP_STEP, TORQUE_CAP_VALIDATED, torque_cap_code

PARAM = "ToyotaSteerTorqueMax"
OPTIONS: tuple[int, ...] = tuple(range(TORQUE_CAP_BASE, TORQUE_CAP_MAX + 1, TORQUE_CAP_STEP))  # 1500, 1550, ..., 3800: OPTIONS[code]

TITLE = "steering\ntorque limit"
# the sunnylink item's description (vehicle.yaml), with the numbers from the constants; the test pins the two equal
DESCRIPTION = (f"{TORQUE_CAP_BASE} = today's limit (default). Leave it there. It is how hard openpilot may turn the wheel; a higher value lets it " +
               f"push harder on every road and at every speed. Values above {TORQUE_CAP_VALIDATED} are not known to work. The one time a " +
               "higher limit was tried on a Highlander (2100), the car's own steering computer faulted in a curve and steering assist was " +
               "gone for about 2 seconds. Takes effect at the next car start or Always Offroad cycle.")


def status_text(value: int | None) -> str:
  """The word shown with a value: "default" at 1500, "untested" above TORQUE_CAP_VALIDATED, otherwise nothing."""
  if value is None:
    return ""
  if value == TORQUE_CAP_BASE:
    return "default"
  return "untested" if value > TORQUE_CAP_VALIDATED else ""


def row_value(value: int) -> str:
  """The settings row's value line: "1500, default", "2100, untested", or the number alone."""
  status = status_text(value)
  return f"{value}, {status}" if status else str(value)


def read_value(params) -> int:
  """The stored setting as the value the next car start would latch, one of OPTIONS: 1500 when it is missing, unreadable, off
  the 50 grid or outside the range. Read once per open and after a write, never per frame."""
  try:
    stored = params.get(PARAM, return_default=True)
  except Exception:
    return TORQUE_CAP_BASE
  return OPTIONS[torque_cap_code(stored)]


def write_value(params, value) -> bool:
  """Store one of OPTIONS and return True; anything else writes nothing and returns False. block=True as in the initial max
  speed picker (set_initial_cruise_speed), so the value is on disk before the car can be switched off."""
  if value not in OPTIONS:
    return False
  params.put(PARAM, int(value), block=True)
  return True
