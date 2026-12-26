"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(angle-steer): which car is steered by angle because of the Angle Steering switch, and not because it is an angle car
by design. Pure: no Params, no raylib, no messaging, so card, the UI's params thread and the tests import it as is.

The switch is latched once at the car start by opendbc (opendbc/sunnypilot/car/interfaces.py): it sets a flag in
CarParamsSP.flags and turns CarParams.steerControlType to angle. sunnypilot treats every car that is not torque-steered as a
car that can never use the torque controller settings and deletes them (EnforceTorqueControl, NeuralNetworkLateralControl,
LateralJerkTorqueController). On the owner's car the mode is a switch away from torque steering, so those settings must
still be there when the switch goes off again: keeps_torque_settings is what the two deleters ask before they delete.
"""
from opendbc.car import structs
from opendbc.car.toyota.values import CAR
from opendbc.sunnypilot.car.toyota.angle_steer import angle_steer_latched

# HL-FEAT(angle-limit): the sideways pull, m/s2, that may be missing in a turn before "turn exceeds limit" is due on the car the
# switch steers by angle. It stops short of openpilot's angle at its force limit, steadily, and stock's two tests let that pass
# in silence: 2.5 deg of wheel is 0.54 m/s2 at 69 mph, and a fifth of what the car delivers is 0.35 to 0.52 at the limit
TURN_SHORT_LAT_ACCEL = 0.25

BRAND = "toyota"
PLATFORM = CAR.TOYOTA_HIGHLANDER_TSS2  # the one car the latch acts on (opendbc angle_steer.angle_steer_supported)


def angle_steer_by_switch(CP, CP_SP) -> bool:
  """True when this car steers by angle because the Angle Steering switch was latched at its start. CarParamsSP.flags is
  one field shared by every brand and the latch flag is a Toyota bit, so the brand is tested first: the same bit on another
  brand's car means something else. Works on card's CarParams and CarParamsSP and on the capnp readers the UI holds; a
  missing CarParams or CarParamsSP is False."""
  if CP is None or CP_SP is None:
    return False
  return CP.brand == BRAND and CP.steerControlType == structs.CarParams.SteerControlType.angle and angle_steer_latched(CP_SP)


def angle_steer_route(CP) -> bool:
  """The same question for CarParams that come without their CarParamsSP (a stored CarParamsPrevRoute): were they written
  by a start that the switch had latched? The one car the latch acts on is torque-steered by design, so angle on it can
  only be the switch."""
  return (CP.brand == BRAND and CP.carFingerprint == PLATFORM and
          CP.steerControlType == structs.CarParams.SteerControlType.angle)


def keeps_torque_settings(CP, CP_SP) -> bool:
  """What both deleters ask about a car that is not torque-steered (_cleanup_unsupported_params in card,
  ui_state._enforce_constraints in the UI): are the three torque controller settings kept? Yes when the car is steered by
  angle through the switch. The UI's params thread reads CarParamsPersistent and CarParamsSPPersistent five times a second
  while card writes them one after the other at the car start, so at the first start with the switch on it can hold the new
  CarParams (angle) next to the old CarParamsSP (no flag yet). CarParams alone answer for that moment."""
  return angle_steer_by_switch(CP, CP_SP) or (CP is not None and angle_steer_route(CP))


def turn_falls_short(desired_lat_accel: float, actual_lat_accel: float) -> bool:
  """HL-FEAT(angle-limit): the car turns less than openpilot asks by more than TURN_SHORT_LAT_ACCEL. selfdrived asks it on the
  car the switch steers by angle, next to stock's ratio test, for the "turn exceeds limit" alert."""
  short = desired_lat_accel - actual_lat_accel
  return (short if desired_lat_accel >= 0. else -short) > TURN_SHORT_LAT_ACCEL
