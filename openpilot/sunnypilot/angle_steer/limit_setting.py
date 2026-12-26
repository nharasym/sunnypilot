"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(angle-limit): the force limit of Angle Steering (ToyotaAngleSteeringForce) as the comma 4 (mici) row shows and writes
it. Pure, like torque_cap/setting.py, whose functions these mirror with their own numbers: the number picker of the steering
torque limit row (torque_cap/page_mici.py) takes either module. Every number comes from opendbc's angle_limit.py.
"""
from opendbc.sunnypilot.car.toyota.angle_limit import ANGLE_LIMIT_BASE, ANGLE_LIMIT_MAX, ANGLE_LIMIT_STEP, ANGLE_LIMIT_VALIDATED, angle_limit_code

PARAM = "ToyotaAngleSteeringForce"
OPTIONS: tuple[int, ...] = tuple(range(ANGLE_LIMIT_BASE, ANGLE_LIMIT_MAX + 1, ANGLE_LIMIT_STEP))  # 1500, 1550, ..., 2250: OPTIONS[code]

TITLE = "Angle Force Limit"        # the sunnylink title
ROW_TITLE = "angle force\nlimit"
# the sunnylink item's description (vehicle.yaml); the test pins the two equal
DESCRIPTION = (f"With Angle Steering: {ANGLE_LIMIT_BASE} = the standard limit (default). Higher values push harder in curves. " +
               f"Values above {ANGLE_LIMIT_VALIDATED} are untested. Not with Torque-Like Feel. Applies at the next start.")


def status_text(value: int | None) -> str:
  """The word shown with a value: "default" at 1500, "untested" above ANGLE_LIMIT_VALIDATED, otherwise nothing."""
  if value is None:
    return ""
  if value == ANGLE_LIMIT_BASE:
    return "default"
  return "untested" if value > ANGLE_LIMIT_VALIDATED else ""


def row_value(value: int) -> str:
  """The settings row's value line: "1500, default", "1750, untested", or the number alone."""
  status = status_text(value)
  return f"{value}, {status}" if status else str(value)


def read_value(params) -> int:
  """The stored setting as the value the next car start would latch, one of OPTIONS: 1500 when it is missing, unreadable, off
  the 50 grid or outside the range."""
  try:
    stored = params.get(PARAM, return_default=True)
  except Exception:
    return ANGLE_LIMIT_BASE
  return OPTIONS[angle_limit_code(stored)]


def write_value(params, value) -> bool:
  """Store one of OPTIONS and return True; anything else writes nothing and returns False."""
  if value not in OPTIONS:
    return False
  params.put(PARAM, int(value), block=True)
  return True


def usable(angle_steering: bool, torque_feel: bool) -> bool:
  """Whether the limit decides anything at the next start: only with Angle Steering, and not with Torque-Like Feel."""
  return bool(angle_steering) and not torque_feel
