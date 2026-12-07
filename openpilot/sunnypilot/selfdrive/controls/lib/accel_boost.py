"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.stop_point import planned_stop

ACCEL_BOOST_MIN_SPEED = 1.0
ACCEL_BOOST_MAX = (0.4, 0.25, 0.1)  # aggressive, standard, relaxed, m/s^2
ACCEL_BOOST_BUILD, ACCEL_BOOST_RELEASE = 0.2, 1.0  # m/s^3
BRAKE_PROB = (0.1, 0.3)  # the model's brake press in 4 s: it wants to slow
GAS_PROB = (0.6, 0.8)  # predicts a human gas press at this hypothesis at about 23%
CURVE_LAT_ACCEL = (1.5, 2.5)


def get_boost_max(personality=log.LongitudinalPersonality.standard):
  if personality == log.LongitudinalPersonality.relaxed:
    return ACCEL_BOOST_MAX[2]
  elif personality == log.LongitudinalPersonality.standard:
    return ACCEL_BOOST_MAX[1]
  elif personality == log.LongitudinalPersonality.aggressive:
    return ACCEL_BOOST_MAX[0]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class AccelBoostSP:
  def __init__(self):
    self.params = Params()
    self.frame = -1
    self.enabled = False
    self.boost = 0.0
    self.total_boost = 0.0

  def update_params(self):
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) != 0:
      return False
    enabled = self.params.get_bool("AccelBoostSP")
    if enabled == self.enabled:
      return False
    self.enabled = enabled
    self.boost = self.total_boost = 0.0
    return True

  def reset(self):
    self.boost = self.total_boost = 0.0

  def update(self, sm, output_a_target_e2e, curve_offset):
    model = sm['modelV2']
    brake_probs = model.meta.disengagePredictions.brakePressProbs
    gas_probs = model.meta.disengagePredictions.gasPressProbs
    if not sm['selfdriveState'].enabled or len(brake_probs) < 2 or len(gas_probs) < 2:
      self.boost = self.total_boost = 0.0
      return output_a_target_e2e

    # HL-FIX(accel-boost-nan): one non-finite model or car value used to stick in self.boost, and with it the e2e
    # candidate, until the next disengage: the planner's min() then never picks e2e, so the model's own braking was
    # ignored. Zero the boost and leave the request unchanged.
    inputs = (brake_probs[1], gas_probs[1], model.action.desiredCurvature, sm['carState'].vEgo, output_a_target_e2e)
    if not all(math.isfinite(float(x)) for x in inputs):
      self.boost = self.total_boost = 0.0
      return output_a_target_e2e

    want = max(float(np.interp(brake_probs[1], BRAKE_PROB, [1.0, 0.0])), float(np.interp(gas_probs[1], GAS_PROB, [0.0, 1.0])))
    want = 0.0 if model.action.shouldStop else want
    # HL-FIX(boost-stop-gate): no boost while the model plans a stop (its plan drops below 1 m/s within 100 m: a red light,
    # a stop sign, a stopped car), the owner's call 2026-12-07. It sees a stop only once the 10 s plan reaches it, so the
    # model's first gentle easing for a light further out can still be lifted (comma's plan gate closes earlier, on any
    # planned slowdown). The boost releases at its normal rate and builds back once the plan clears. Without this the
    # boost lifted the model's early braking and Stop Assist started from that lifted output (r73 review PI-SA-SEED).
    want = 0.0 if planned_stop(model.position.x, model.velocity.x) is not None else want
    # HL-FIX(boost-curve-gate): no boost while upstream's curve slowdown eases off before a sharp bend (curve_offset < 0),
    # as comma's own boost does. Otherwise the boost cancelled up to 0.40 of that 0.5 m/s2 ease-off (r73 review PI-CURVE).
    # The boost and its fade only fall while the offset builds, so on top of the model's own action the request only goes
    # down meanwhile (r73 final review BG-5).
    want = 0.0 if curve_offset < 0.0 else want
    want *= float(np.interp(abs(model.action.desiredCurvature) * sm['carState'].vEgo ** 2, CURVE_LAT_ACCEL, [1.0, 0.0]))
    target = want * get_boost_max(sm['selfdriveState'].personality)
    self.boost = float(np.clip(target, self.boost - ACCEL_BOOST_RELEASE * DT_MDL, self.boost + ACCEL_BOOST_BUILD * DT_MDL))
    speed_scale = np.interp(sm['carState'].vEgo, [ACCEL_BOOST_MIN_SPEED, 2 * ACCEL_BOOST_MIN_SPEED], [0.0, 1.0])
    self.total_boost = self.boost * speed_scale * np.interp(output_a_target_e2e, [-0.7, -0.2, 5.0], [0.0, 1.0, 1.0], right=0.0)
    return output_a_target_e2e + self.total_boost
