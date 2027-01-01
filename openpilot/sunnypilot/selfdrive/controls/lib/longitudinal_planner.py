"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_OFFSET_JERK
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP  # HL-FEAT(accel-boost-restore)
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import PassAccel  # HL-FEAT(pass-accel)
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist import StopAssist  # HL-FEAT(stop-assist)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.light_line import LightLine  # HL-FEAT(light-line)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_sign import StopSign  # HL-FEAT(stop-sign)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import WeatherCaution  # HL-FEAT(weather-caution)
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


# HL-FEAT(curve-slowdown-toggle): the owner can switch off upstream's gentle curve slowdown (#39307, up to -0.5 m/s2
# on the e2e candidate before sharp curves). Default ON = stock behaviour. Turning it off mid-curve eases the offset
# back to zero at upstream's own offset jerk instead of stepping it away.
CURVE_SLOWDOWN_PARAM = "CurveSlowdown"


class CurveSlowdownOff(NoCurveSpeed):
  def __init__(self, dt: float, accel_offset: float = 0.0):
    self.dt = dt
    self.accel_offset = min(0.0, float(accel_offset))

  def reset(self):
    self.accel_offset = 0.0

  def update(self, model, roll) -> float:
    self.accel_offset = min(0.0, self.accel_offset + MAX_OFFSET_JERK * self.dt)
    return self.accel_offset


class LongitudinalPlannerSP:
  dt: float

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.stop_assist = StopAssist(CP, self.events_sp)  # HL-FEAT(stop-assist)
    self.stop_sign = StopSign(CP, self.events_sp)  # HL-FEAT(stop-sign)
    self.light_line = LightLine(CP, self.events_sp)  # HL-FEAT(light-line)
    self.pass_accel = PassAccel(CP)  # HL-FEAT(pass-accel)
    self.weather_caution = WeatherCaution(CP, self.events_sp)  # HL-FEAT(weather-caution)
    self.resolver = SpeedLimitResolver()
    self.scc = SmartCruiseControl()
    self.resolver = SpeedLimitResolver()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl
    # HL-FEAT(accel-boost-restore): sunnypilot's Acceleration Boost, removed upstream by #2124, kept on this fork
    self.accel_boost_sp = AccelBoostSP()
    self.curve_slowdown = True  # HL-FEAT(curve-slowdown-toggle)
    self._curve_params = None
    self._curve_frame = 0

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (self.sla.output_v_target, self.sla.output_a_target),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _read_curve_slowdown(self) -> None:
    # HL-FEAT(curve-slowdown-toggle): same cadence as Smart Cruise Control's own settings
    if self._curve_frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      if self._curve_params is None:
        self._curve_params = Params()
      value = self._curve_params.get(CURVE_SLOWDOWN_PARAM, return_default=True)
      self.curve_slowdown = True if value is None else bool(value)
    self._curve_frame += 1

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and self.openpilot_longitudinal
    # HL-FEAT(curve-slowdown-toggle): otherwise the CurveSlowdown setting decides; off eases the offset out
    curves_off = not scc_curves and not getattr(self, 'curve_slowdown', True)
    want = NoCurveSpeed if scc_curves else (CurveSlowdownOff if curves_off else CurveSpeed)
    if type(self.curve_speed) is not want:
      if want is CurveSlowdownOff:
        self.curve_speed = CurveSlowdownOff(self.dt, getattr(self.curve_speed, 'accel_offset', 0.0))
      else:
        self.curve_speed = NoCurveSpeed() if want is NoCurveSpeed else CurveSpeed(self.dt)

  def _update_accel_boost(self) -> None:
    # HL-FEAT(accel-boost-restore): the AccelBoostSP toggle swaps comma's per-personality boost for sunnypilot's
    # (the two lines upstream had before #2124; both classes share reset() and update(sm, e2e, curve_offset))
    if self.accel_boost_sp.update_params():
      self.accel_boost = self.accel_boost_sp if self.accel_boost_sp.enabled and self.openpilot_longitudinal else AccelBoost()

  def update(self, sm: messaging.SubMaster) -> None:
    self._read_curve_slowdown()
    self._update_curve_speed()
    self._update_accel_boost()

    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)
    self.weather_caution.update(sm)  # HL-FEAT(weather-caution): decides this frame's level before the planner reads the gap

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    self.weather_caution.fill(longitudinalPlanSP)  # HL-FEAT(weather-caution): the weatherCaution field is read inside fill()'s own try
    self.pass_accel.fill(longitudinalPlanSP, self)  # HL-FEAT(pass-accel): both are read inside fill()'s own try (the passAccel field, the planner)
    self.stop_assist.fill(longitudinalPlanSP.stopAssist)  # HL-FEAT(stop-assist)
    self.stop_sign.fill(longitudinalPlanSP.stopSign)  # HL-FEAT(stop-sign)
    self.light_line.fill(longitudinalPlanSP.lightLine)  # HL-FEAT(light-line)
    pm.send('longitudinalPlanSP', plan_sp_send)
