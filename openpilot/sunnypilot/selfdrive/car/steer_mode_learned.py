"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(angle-steer): what the car learned about its steering, kept per steering mode.

The Angle Steering switch (ToyotaAngleSteering) lets the same car start with torque steering one day and angle steering the
next. Two learned values differ between the modes, and each has one cache key that its learner rewrites every minute:
  LiveTorqueParameters   torqued, the torque map. It restores the cache only when CarParamsPrevRoute gives the same
                         restore key as this start's CarParams (torqued.py get_restore_key: car, tune type, the tune's
                         friction and factor, version). The latch gives an angle start a tune without those, so the keys
                         differ between the modes.
  LiveDelay              lagd, the steering delay. It restores the cache when CarParamsPrevRoute is the same car.
Without this module the first angle drive overwrites what torque steering learned, and the first torque drive after it
starts both learners from nothing.

The rule: each mode ("torque", "angle") keeps its own copy of the two values and of the CarParamsPrevRoute that belongs to
them, in the SteerMode<Mode><Key> params. card calls swap_learned_values at the car start, after it wrote
CarParamsPrevRoute and before it writes CarParams, which every learner waits for. On a start in the other mode the live
values go into the old mode's copies and the new mode's copies come back into the live keys. A torque start after angle
drives therefore finds LiveTorqueParameters, LiveDelay and the CarParamsPrevRoute of the last torque drive, and torqued's
and lagd's own checks pass as if the angle drives had not happened.

SteerModeLearned is the marker: the mode the live keys were last set up for (missing means torque). A start in that mode
returns after reading it, so a car that never used the switch runs one param read here.

On a start in the other mode, the CarParamsPrevRoute card just wrote is the record of the previous route:
- It must be this start's car. After a route on another car, or a start that could not identify the car, every learner
  rejects its caches by itself and nothing live is this car's: nothing is saved, loaded or marked, and the next start on
  this car tries again. This is also what keeps another car's values out of a mode's copies.
- Its steering mode says whose the live values are. They are saved only when that is the other mode. When it is already
  this start's mode (the marker is behind, after a start that was skipped as above), the live values stay.
- A mode's copies are used only when their CarParamsPrevRoute reads as a route of this car in that mode. Otherwise (nothing
  stored yet, another car, unreadable) the mode has nothing usable: the two live values are removed, so the learners start
  fresh instead of from the other mode's numbers, and the live CarParamsPrevRoute stays as card wrote it. It is never
  removed: paramsd and calibrationd read it too, and without it paramsd drops the learned steer ratio and angle offset
  (LiveParametersV2), which both modes share and this module never touches.

A swap is several writes. Before the first write into the live keys the marker goes to "moving": if card dies in the middle,
the next start knows the live keys belong to no mode, saves nothing from them and loads its own mode's copies, which are
complete. A marker that is neither mode is read the same way.

Nothing in here may stop a car start: any error is logged and the live keys are left as they are.
"""
from opendbc.car.structs import car
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.angle_steer.rules import angle_steer_by_switch, angle_steer_route

TORQUE, ANGLE = "torque", "angle"
MOVING = "moving"  # a swap is under way: the live keys belong to no mode
MARKER = "SteerModeLearned"
PREV_ROUTE = "CarParamsPrevRoute"
LEARNED = ("LiveTorqueParameters", "LiveDelay")  # LiveParametersV2 is the same car in both modes and stays shared


def stored_key(mode: str, key: str) -> str:
  """The param that holds `mode`'s copy of the live key `key`: SteerModeTorqueLiveDelay, SteerModeAngleCarParamsPrevRoute."""
  return f"SteerMode{mode.capitalize()}{key}"


def steer_mode(CP, CP_SP) -> str:
  """The mode this start steers in: angle when the Angle Steering switch is latched, torque for everything else."""
  return ANGLE if angle_steer_by_switch(CP, CP_SP) else TORQUE


def route_mode(route: bytes | None, CP) -> str | None:
  """The steering mode of the route these CarParams bytes were written for, when it was a route of this start's car (the
  check lagd, paramsd and calibrationd make before they trust anything from it). None for another car, for nothing and for
  bytes that do not read as CarParams."""
  if route is None:
    return None
  try:
    with car.CarParams.from_bytes(route) as route_CP:
      if route_CP.carFingerprint != CP.carFingerprint:
        return None
      return ANGLE if angle_steer_route(route_CP) else TORQUE
  except Exception:
    return None


def _copy(params, src: str, dst: str) -> bool:
  """dst becomes what src holds, and is removed when src holds nothing. True when there was a value."""
  value = params.get(src)
  if value is None:
    params.remove(dst)
    return False
  params.put(dst, value, block=True)
  return True


def _save(params, mode: str) -> list[str]:
  """The live keys go into `mode`'s copies, as they are. A live key that holds nothing removes its copy: an older copy must
  not come back later as the last thing the mode learned. Returns the keys that held a value."""
  return [key for key in (*LEARNED, PREV_ROUTE) if _copy(params, key, stored_key(mode, key))]


def _load(params, mode: str, CP, keep_live: bool) -> list[str]:
  """`mode`'s copies come back into the live keys when they are usable. When they are not, the two learned values are
  removed unless they are this mode's already (keep_live), and CarParamsPrevRoute is left alone. Returns the live keys
  that were written."""
  prev_route = params.get(stored_key(mode, PREV_ROUTE))
  if route_mode(prev_route, CP) != mode:
    if not keep_live:
      for key in LEARNED:
        params.remove(key)
    return []
  loaded = [key for key in LEARNED if _copy(params, stored_key(mode, key), key)]
  params.put(PREV_ROUTE, prev_route, block=True)
  return [*loaded, PREV_ROUTE]


def swap_learned_values(params, CP, CP_SP) -> None:
  """card's one call, between its CarParamsPrevRoute write and its CarParams write. See the module text."""
  try:
    mode = steer_mode(CP, CP_SP)
    marker = params.get(MARKER) or TORQUE
    if marker == mode:
      return

    prev_mode = route_mode(params.get(PREV_ROUTE), CP)
    if prev_mode is None:
      cloudlog.event("steer_mode_learned", was=marker, now=mode, skipped="the previous route was not this car")
      return

    # whose the live values are: the previous route's mode, or nobody's after a swap that did not finish
    owner = prev_mode if marker in (TORQUE, ANGLE) else None
    saved = _save(params, owner) if owner not in (None, mode) else []
    params.put(MARKER, MOVING, block=True)
    loaded = _load(params, mode, CP, keep_live=owner == mode)
    params.put(MARKER, mode, block=True)
    cloudlog.event("steer_mode_learned", was=marker, now=mode, previous_route=prev_mode, saved=saved, loaded=loaded)
  except Exception:
    cloudlog.exception("steer mode learned values: the swap failed, the live values are left as they are")
