#!/usr/bin/env python3
from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  cloudlog.info("plannerd is waiting for CarParamsSP")
  CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
  cloudlog.info("plannerd got CarParamsSP")

  gps_location_service = get_gps_location_service(params)
  # HL-FEAT(weather-caution): roadWeatherSP is published only with the RoadWeather switch on; ignored in every check, so a
  # missing or late one never makes the plan invalid (weather_caution/road_input.py judges it by itself)
  # HL-FEAT(stop-sign): modelDataV2SP carries the turn the model was given (stop_assist/stop_sign.py reads it with
  # ToyotaStopSignStopTurn on, and judges its age by itself); ignored in every check like the others
  ignore_services = ["liveMapDataSP", "carStateSP", "selfdriveStateSP", gps_location_service, "roadWeatherSP",  # HL-FEAT(weather-caution)
                     "modelDataV2SP",  # HL-FEAT(stop-sign)
                     "stopLineSP"]  # HL-FEAT(sign-line): sent only while its program runs; stop_sign.py judges its age by itself

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP, CP_SP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance', 'longitudinalPlanSP'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
                            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', gps_location_service,
                            'roadWeatherSP',  # HL-FEAT(weather-caution): the looked-up road state, read with WeatherCautionRoad on
                            'modelDataV2SP',  # HL-FEAT(stop-sign): the turn the model was given
                            'stopLineSP'],  # HL-FEAT(sign-line): the painted line, read with ToyotaStopSignStopLine on
                           poll='modelV2', ignore_alive=ignore_services, ignore_avg_freq=ignore_services, ignore_valid=ignore_services)

  while True:
    sm.update()
    longitudinal_planner.sla.update_buttons(sm['selfdriveStateSP'].buttonsReleaseToggle)
    if sm.updated['modelV2']:
      longitudinal_planner.update(sm)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
