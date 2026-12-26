import math

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.sunnypilot.angle_steer.rules import TURN_SHORT_LAT_ACCEL, angle_steer_by_switch  # HL-FEAT(angle-limit)

# TODO This is speed dependent
STEER_ANGLE_SATURATION_THRESHOLD = 2.5  # Degrees


class LatControlAngle(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.sat_check_min_speed = 5.
    self.use_steer_limited_by_safety = CP.brand in ("tesla", "hyundai")
    self.angle_steer = angle_steer_by_switch(CP, CP_SP)  # HL-FEAT(angle-limit)

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    angle_log = log.ControlsState.LateralAngleState.new_message()

    if not active:
      angle_log.active = False
      angle_steers_des = float(CS.steeringAngleDeg)
    else:
      angle_log.active = True
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      angle_steers_des += params.angleOffsetDeg

    if self.use_steer_limited_by_safety:
      # these cars' carcontrollers calculate max lateral accel and jerk, so we can rely on carOutput for saturation
      angle_control_saturated = steer_limited_by_safety
    else:
      # for cars which use a method of limiting torque such as a torque signal (Nissan and Toyota)
      # or relying on EPS (Ford Q3), carOutput does not capture maxing out torque  # TODO: this can be improved
      threshold = STEER_ANGLE_SATURATION_THRESHOLD
      if self.angle_steer:
        # HL-FEAT(angle-limit): never more than the angle that is worth TURN_SHORT_LAT_ACCEL at this speed (rules.py says why)
        v = max(CS.vEgo, self.sat_check_min_speed)
        threshold = min(threshold, abs(math.degrees(VM.get_steer_from_curvature(TURN_SHORT_LAT_ACCEL / v ** 2, v, 0.))))
      angle_control_saturated = abs(angle_steers_des - CS.steeringAngleDeg) > threshold
    angle_log.saturated = bool(self._check_saturation(angle_control_saturated, CS, False, curvature_limited))
    angle_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    angle_log.steeringAngleDesiredDeg = angle_steers_des
    return 0, float(angle_steers_des), angle_log
