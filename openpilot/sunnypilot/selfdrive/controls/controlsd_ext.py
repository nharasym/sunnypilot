"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from opendbc.sunnypilot.car.toyota.slip_pause import slip_pause_supported  # HL-FEAT(slip-pause)
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.angle_steer.rules import angle_steer_by_switch  # HL-FEAT(angle-limit)
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.angle_limit import AngleLimit  # HL-FEAT(angle-limit)
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.torque_cap import TorqueCap  # HL-FEAT(torque-cap)


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lat_active = False
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    # HL-FEAT(torque-cap): cap 1, latched from CarParamsSP at this start (torque_cap.py); inert at 1500
    # HL-FEAT(angle-limit): on a drive steered by angle its place is taken by the angle force limit's side (angle_limit.py)
    self.torque_cap = AngleLimit(self.CP_SP, params) if angle_steer_by_switch(CP, self.CP_SP) else TorqueCap(CP, self.CP_SP, params)

    self.sm_services_ext = ['radarState', 'selfdriveStateSP']
    if self.torque_cap.active:
      self.sm_services_ext.append('carStateSP')  # HL-FEAT(torque-cap): the standby latch reads epsLkaState
    # HL-FEAT(slip-pause): steering pauses while the car port's slip indicator rule says so (carStateSP.slipPause). Only on
    # the car that has the rule; every other car reads nothing more than today
    self.slip_pause = slip_pause_supported(CP)
    if self.slip_pause and 'carStateSP' not in self.sm_services_ext:
      self.sm_services_ext.append('carStateSP')
    # HL-FEAT(weather-caution): the dash bars follow the planner's gap lock (longitudinalPlanSP.weatherCaution.gapLocked). Only
    # where openpilot controls the speed; controlsd's own validity does not depend on its subscriptions
    if CP.openpilotLongitudinalControl:
      self.sm_services_ext.append('longitudinalPlanSP')
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    # HL-FEAT(angle-steer): only a torque-steered car can get the torque v0 controller. The swap used to look at the tune
    # alone, so a car steered by angle that still carried a torque tune would have lost its angle controller here. The
    # Angle Steering latch drops the torque tune as well (opendbc sunnypilot/car/interfaces.py); this test does not rely on it
    if self.CP.steerControlType != structs.CarParams.SteerControlType.torque:
      return lac
    if self.CP.lateralTuning.which() == 'torque' and self.params.get("TorqueControlTune") == 0.0:
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    self.lat_active = self._get_lat_active(sm)
    return self.lat_active

  def _get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      return False

    # HL-FEAT(slip-pause): the slip indicator is on and it is not a pull-away (opendbc sunnypilot/car/toyota/slip_pause.py):
    # no steering until the light has been off 1 s. Steering assist stays engaged; the lateral controller resets and
    # the torque ramps back through the car controller's rate limit. False with the SlipPause setting off
    if self.slip_pause and sm['carStateSP'].slipPause:
      return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(src: log.RadarState.LeadData) -> dict:
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if sm.recv_frame['radarState'] != self._lead_frame:
      self._lead_frame = sm.recv_frame['radarState']
      self._leads = (self.get_lead_data(sm['radarState'].leadOne), self.get_lead_data(sm['radarState'].leadTwo))

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    mads = {
      'state': mads_src.state,
      'enabled': mads_src.enabled,
      'active': mads_src.active,
      'available': mads_src.available,
    }

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    icbm = {
      'state': icbm_src.state,
      'sendButton': icbm_src.sendButton,
      'vTarget': icbm_src.vTarget,
    }

    # HL-FEAT(brake-hold): the hand-back hook's state for the Toyota car controller's cancel. Written every 100 Hz frame
    # (outside the radarState-rate lead cache above); a never-received selfdriveStateSP reads False (SubMaster default).
    return custom.CarControlSP.new_message(leadOne=self._leads[0], leadTwo=self._leads[1], mads=mads,
                                           intelligentCruiseButtonManagement=icbm,
                                           brakeHoldReady=bool(sm['selfdriveStateSP'].brakeHoldReady))

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    # HL-FEAT(torque-cap): cap 1's limit state every frame (inert, 1500, 1.0, 1.0 at 1500), for the car controller's standby
    # trip, selfdrived's notices and the drive analysis
    CC_SP.torqueCap = self.torque_cap.published()
    self.publish_ext(CC_SP, sm, pm)
