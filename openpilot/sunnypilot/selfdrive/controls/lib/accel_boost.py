"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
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
PLAN_SLOW_GATE = -1.0  # m/s: no boost while the 10 s plan's average speed (along the path) runs more than this below the current speed
PLAN_AHEAD_RC = 0.3  # s, comma's filter on plan_ahead (selfdrive/controls/lib/accel_boost.py): smooths 1-3 frame blips


def get_boost_max(personality=log.LongitudinalPersonality.standard):
  if personality == log.LongitudinalPersonality.relaxed:
    return ACCEL_BOOST_MAX[2]
  elif personality == log.LongitudinalPersonality.standard:
    return ACCEL_BOOST_MAX[1]
  elif personality == log.LongitudinalPersonality.aggressive:
    return ACCEL_BOOST_MAX[0]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def plan_ahead(position, velocity, v_ego):
  """m/s the plan's average speed over the next 10 s runs ahead of the current speed: comma's plan_ahead
  (selfdrive/controls/lib/accel_boost.py) with the distance measured ALONG the planned path, velocity.x (the speed along
  the path, as planned_stop and comma's curve speed read it) integrated over position.t. comma's x[-1] / t[-1] takes the
  forward coordinate seen from the car now, which falls short of the path in every bend: on the owner's drives it read a
  1.6 m/s slowdown (median) in 1.5-2 m/s2 bends held at a steady speed, and kept the gate shut for 23 s on a loop
  on-ramp while the model accelerated (r73 plan-gate review). None for an empty plan (no information); NaN for a plan
  that is not finite, whose lengths differ or whose times do not increase (a 0 time would raise in plannerd)."""
  if not (len(position.t) and len(velocity.x)):
    return None
  t = np.asarray(position.t, dtype=float)
  v = np.asarray(velocity.x, dtype=float)
  if len(t) != len(v) or len(t) < 2 or not (np.isfinite(t).all() and np.isfinite(v).all() and (np.diff(t) > 0.0).all()):
    return math.nan
  path = 0.5 * float(np.sum((v[1:] + v[:-1]) * np.diff(t)))
  return path / float(t[-1] - t[0]) - max(float(v_ego), 1.0)


class AccelBoostSP:
  def __init__(self):
    self.params = Params()
    self.frame = -1
    self.enabled = False
    self.boost = 0.0
    self.total_boost = 0.0
    self.plan_ahead_filter = FirstOrderFilter(0.0, PLAN_AHEAD_RC, DT_MDL, initialized=False)  # HL-FIX(boost-plan-gate)

  def _clear(self):
    # zero the boost and forget the plan gate's history (HL-FIX(boost-plan-gate)): a slowdown seen before a disengage,
    # a planner reset or a toggle change must neither close nor open the gate afterwards; the next frame starts it fresh
    self.boost = self.total_boost = 0.0
    self.plan_ahead_filter.initialized = False

  def update_params(self):
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) != 0:
      return False
    enabled = self.params.get_bool("AccelBoostSP")
    if enabled == self.enabled:
      return False
    self.enabled = enabled
    self._clear()
    return True

  def reset(self):
    self._clear()

  def update(self, sm, output_a_target_e2e, curve_offset):
    model = sm['modelV2']
    brake_probs = model.meta.disengagePredictions.brakePressProbs
    gas_probs = model.meta.disengagePredictions.gasPressProbs
    if not sm['selfdriveState'].enabled or len(brake_probs) < 2 or len(gas_probs) < 2:
      self._clear()
      return output_a_target_e2e

    # HL-FIX(accel-boost-nan): one non-finite model or car value used to stick in self.boost, and with it the e2e
    # candidate, until the next disengage: the planner's min() then never picks e2e, so the model's own braking was
    # ignored. Zero the boost and leave the request unchanged. The plan gate's input is checked here too, so a bad plan
    # end never enters its filter (stuck there, a NaN would hold the gate open for good); the filter keeps its last good
    # state meanwhile.
    ahead = plan_ahead(model.position, model.velocity, sm['carState'].vEgo)
    inputs = (brake_probs[1], gas_probs[1], model.action.desiredCurvature, sm['carState'].vEgo, output_a_target_e2e)
    if not all(math.isfinite(float(x)) for x in inputs + (() if ahead is None else (ahead,))):
      self.boost = self.total_boost = 0.0
      return output_a_target_e2e

    # HL-FIX(boost-plan-gate): comma's plan gate at a -1.0 m/s threshold (r73 final review BG-1, the owner's yes
    # 2026-12-07): no boost while the plan's average speed over the next 10 s, measured along the path (plan_ahead above,
    # not comma's straight-ahead distance) and filtered 0.3 s as comma's is, runs more than 1 m/s below the current speed
    # (a light, a stop or slower traffic ahead, also before a stop is inside the plan). The filter is fed on every frame
    # that gets this far, so 0.3 s is 6 frames of plan: unfiltered, 1-3 frame dips in the plan pumped the boost 1.4-4.9
    # times a minute on the owner's drives. _clear() forgets its history with the boost. An empty plan (only test fakes:
    # plannerd's modelV2 always carries the 33-point plan, and a default message has no disengagePredictions, so it
    # returns above) gives no information and leaves the gate open, so the restored upstream tests keep their meaning.
    if ahead is not None:
      self.plan_ahead_filter.update(ahead)
    plan_slowing = ahead is not None and self.plan_ahead_filter.x < PLAN_SLOW_GATE

    want = max(float(np.interp(brake_probs[1], BRAKE_PROB, [1.0, 0.0])), float(np.interp(gas_probs[1], GAS_PROB, [0.0, 1.0])))
    want = 0.0 if model.action.shouldStop else want
    # HL-FIX(boost-stop-gate): no boost while the model plans a stop (its plan drops below 1 m/s within 100 m: a red light,
    # a stop sign, a stopped car), the owner's call 2026-12-07. It sees a stop only once the 10 s plan reaches it; the
    # model's first gentle easing for a light further out is the plan gate's (above), which also covers most planned
    # stops but not all (a stop from below about 2 m/s can keep the plan's average within 1 m/s of the current speed).
    # The boost releases at its normal rate and builds back once the plan clears. Without this the boost lifted the
    # model's early braking and Stop Assist started from that lifted output (r73 review PI-SA-SEED).
    want = 0.0 if planned_stop(model.position.x, model.velocity.x) is not None else want
    want = 0.0 if plan_slowing else want  # HL-FIX(boost-plan-gate)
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
