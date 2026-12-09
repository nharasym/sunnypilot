"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FIX(offroad-park): who may force Always Offroad from the device screen.
#
# Upstream refuses whenever ui_state.engaged, which is started and (selfdriveState.enabled or MADS enabled).
# MADS stays 'enabled' while paused, e.g. after an LDA press in Park, and on this fork a second press while
# paused resumes rather than disables (HL-FIX r39 button rule). So in Park, with nothing steering or
# controlling speed, the owner could not force offroad from the screen at all (2026-12-07).
#
# The one relaxation: MADS enabled but NOT active, openpilot not enabled, fresh carState in Park at
# standstill. Everything else keeps upstream's refusal, and a stale or missing carState also refuses.
from opendbc.car.structs import car

GEAR_PARK = car.CarState.GearShifter.park  # from opendbc.car.structs, as the rest of the UI does (status.py dropped its alias in #39528)


def always_offroad_blocked(started: bool, op_enabled: bool, mads_enabled: bool, mads_active: bool,
                           car_state_fresh: bool, in_park: bool, standstill: bool) -> bool:
  if not started:
    return False  # offroad already: nothing can be dropped (upstream: engaged is False when not started)
  if op_enabled or mads_active:
    return True
  if not mads_enabled:
    return False
  return not (car_state_fresh and in_park and standstill)


def always_offroad_blocked_from(started: bool, selfdrive_state, selfdrive_state_sp, car_state, car_state_fresh: bool) -> bool:
  """Same rule, read from the capnp readers the UI holds in ui_state.sm."""
  mads = selfdrive_state_sp.mads
  return always_offroad_blocked(started, bool(selfdrive_state.enabled), bool(mads.enabled), bool(mads.active),
                                bool(car_state_fresh), car_state.gearShifter == GEAR_PARK, bool(car_state.standstill))
