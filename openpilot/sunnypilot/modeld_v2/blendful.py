"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

LANE_WIDTH_DEFAULT = 3.6  # m
LANE_WIDTH_CLIP = (2.8, 4.5)  # m
LOOKAHEAD_TIME = 1.5  # s
MIN_LOOKAHEAD = 10.0  # m
MIN_SPEED = 5.0  # m/s
# HL-FEAT(blendful-low-speed): the floor with BlendfulLowSpeed on (sunnylink Steering page, default on): 3 m/s = 6.7 mph; off = MIN_SPEED (11.2 mph)
LOW_SPEED_FLOOR = 3.0  # m/s
LINE_STD = (0.2, 0.6)
POINT_STD = 0.1
YIELD = (0.2, 0.45)
# HL-FEAT(blendful-low-speed): on a switch-on in the low band, a plan this far from the usual spot (the lane centre when none is learned
# yet) is a go-around under way. The car's deepest queue lean in the 2026-12-09 study was 0.50 m; the plan at the lookahead reached 0.6-0.96 m
# in the deepest ones, so a cold recheck there yields instead of centring (no pull: the stock behaviour below 11 mph)
GO_AROUND_OFFSET = 0.6  # m
X_IDXS = np.array(ModelConstants.X_IDXS)


class Blendful:
  # HL-FEAT(blendful-low-speed): the class default keeps the upstream floor on a fresh instance; set_low_speed (the runner's 60-frame params
  # read) writes the instance attribute, which __init__ never touches, so the self.__init__() resets keep the runner's choice
  min_speed = MIN_SPEED
  # HL-FEAT(truck-room): where the car may sit, in metres from the lane centre (+ = right), smaller value first. (0, 0) is the centre:
  # Blendful as it was. A class default for the same reason as min_speed: the runner sets it every frame, the resets must not touch it
  band = (0.0, 0.0)

  def __init__(self):
    self.lane_width = FirstOrderFilter(LANE_WIDTH_DEFAULT, 10.0, DT_MDL, initialized=False)
    self.line_gone = FirstOrderFilter(np.zeros(2), 2.0, DT_MDL)
    self.line_probs_slow = FirstOrderFilter(np.zeros(2), 3.0, DT_MDL)
    self.line_probs = FirstOrderFilter(np.zeros(2), 0.5, DT_MDL)
    self.usual_offset = FirstOrderFilter(0.0, 10.0, DT_MDL, initialized=False)
    self.going_around = False
    self.since_turning = 0.0
    self.trust = 0.0
    self.line_trust = 0.0
    self.dk = 0.0 # delta kappa; difference between lane center and model plan
    self.l_prob = 0.0
    self.r_prob = 0.0
    self.model_curvature = 0.0
    self.smooth = 0.0 # smooths the correction target below .53 lat accel
    self.curvature = 0.0
    self.recheck = False  # HL-FEAT(blendful-low-speed): set while held off in the low band, cleared by the go-around recheck in _target

  def set_low_speed(self, on: bool) -> None:
    if on and self.min_speed == MIN_SPEED:  # the off -> on edge (the first read too): the first band frame rechecks for a go-around under way
      self.recheck = True
    self.min_speed = LOW_SPEED_FLOOR if on else MIN_SPEED

  def update(self, model_output: dict[str, np.ndarray], v_ego: float, active: bool, model_curvature: float, enabled: bool = True) -> float:
    self.l_prob = self.r_prob = 0.0
    self.model_curvature = model_curvature
    if not enabled:
      if self.curvature or self.trust:
        self.__init__()
      return 0.0
    # HL-FIX(blendful-finite-guard) 2026-12-09: one non-finite input latched curvature and smooth at NaN for the rest of the drive; reset, sit the frame out
    if not self._inputs_finite(model_output, v_ego, model_curvature):
      self.__init__()
      return 0.0
    fading = not active or v_ego < self.min_speed  # HL-FEAT(blendful-low-speed): was MIN_SPEED
    if fading:
      self.trust = self.line_trust = 0.0
      self.lane_width.initialized = False
      # HL-FEAT(blendful-low-speed): with the switch on, a fade only for speed keeps the learned usual spot (and a yield under way), and a
      # fade in the low band arms the go-around recheck for the next frame Blendful acts on. Switch off: upstream exactly.
      switch_on = self.min_speed < MIN_SPEED
      if not (active and switch_on):
        self.usual_offset.initialized = False
        self.going_around = False
      self.recheck = switch_on and v_ego < MIN_SPEED
    target = 0.0 if fading else self._target(model_output, v_ego, model_curvature)
    target = self.smooth = self.smooth + (target - self.smooth) * DT_MDL / (DT_MDL + np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, DT_MDL]))
    build = 0.5 / max(v_ego, 1.0) ** 2 * DT_MDL  # jerk over 1 second
    release = (0.5 if fading else 2.0) / max(v_ego, 1.0) ** 2 * DT_MDL  # lets go fast, but past zero it builds like any other pull
    k = self.curvature
    self.curvature = float(np.clip(target, max(k - release, -build) if k > 0 else k - build, min(k + release, build) if k < 0 else k + build))
    # HL-FIX(blendful-finite-guard) 2026-12-09: finite inputs can still divide 0/0 in _target; a non-finite result or state must not survive the frame
    if not self._state_finite():
      self.__init__()
      return 0.0
    return self.curvature

  # HL-FIX(blendful-finite-guard) 2026-12-09: the two checks behind the resets above: only what update reads (lines 1 and 2, their probabilities, plan x and y)
  def _inputs_finite(self, model_output: dict[str, np.ndarray], v_ego: float, model_curvature: float) -> bool:
    return bool(np.isfinite(v_ego) and np.isfinite(model_curvature)
                and np.isfinite(model_output['lane_lines'][0, 1:3, :, 0]).all() and np.isfinite(model_output['lane_lines_stds'][0, 1:3, :, 0]).all()
                and np.isfinite(model_output['lane_lines_prob'][0, 1::2][1:3]).all() and np.isfinite(model_output['plan'][0, :, :2]).all())

  def _state_finite(self) -> bool:
    return bool(np.isfinite([self.curvature, self.smooth, self.trust, self.line_trust, self.dk, self.l_prob, self.r_prob, self.since_turning,
                             self.model_curvature, self.lane_width.x, self.usual_offset.x,
                             *self.line_gone.x, *self.line_probs_slow.x, *self.line_probs.x]).all())

  def _target(self, model_output: dict[str, np.ndarray], v_ego: float, model_curvature: float) -> float:
    lookahead = max(v_ego * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
    lines = model_output['lane_lines'][0, :, :, 0]
    stds = model_output['lane_lines_stds'][0, :, :, 0]

    lone_weight = np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 1.0])  # 0.5 on straights, 1.0 in curves
    probs = self.line_probs.update(model_output['lane_lines_prob'][0, 1::2][1:3])
    absent = (probs < 0.3) & (lone_weight > 0.5)
    gone = self.line_gone.update((model_output['lane_lines_prob'][0, 1::2][1:3] < 0.3).astype(float))
    missing = np.where(absent, 1.0, gone)
    dropping = bool(np.any((probs < 0.6 * self.line_probs_slow.update(model_output['lane_lines_prob'][0, 1::2][1:3])) & ~absent))
    l_prob = float(probs[0] * np.interp(np.interp(0.5 * lookahead, X_IDXS, stds[1]), LINE_STD, [1.0, 0.0]))
    r_prob = float(probs[1] * np.interp(np.interp(0.5 * lookahead, X_IDXS, stds[2]), LINE_STD, [1.0, 0.0]))
    self.l_prob, self.r_prob = l_prob, r_prob
    # HL-FEAT(blendful-low-speed): below MIN_SPEED (reached only with the switch on) Blendful acts only on a lane measured from both lines
    # this frame (the width test below) and once the both-lines-gone filter has let go after a turn or an intersection. Any other frame is
    # HELD: no pull, nothing learned about the usual spot or the fit (the lane width still updates when both lines measure), the go-around
    # recheck stays armed. On a faded centre line the remembered width (or the 3.6 m default)
    # aims left of a narrow lane's middle, toward oncoming traffic; acting inside the gone window, the relearn below would drop a yield on
    # the very next frame. A held frame still runs upstream's go-around test (set only, never cleared, below): a parked car hides the line
    # on its own side before the model plans around it, and the yield must not wait for that line to come back
    held = v_ego < MIN_SPEED and (l_prob * r_prob <= 0.5 or min(gone) > 0.5)
    if held:
      self.recheck = True
    # one line steadily on its own still centers at lone_weight. a line that is disappearing gives control back to laneless
    if missing[1] > 0.8 and l_prob > 0.5:
      lane_trust = l_prob * lone_weight
    elif missing[0] > 0.8 and r_prob > 0.5:
      lane_trust = r_prob * lone_weight
    elif dropping:
      lane_trust = min(l_prob, r_prob)
    else:
      lane_trust = l_prob + r_prob - l_prob * r_prob
    if lone_weight > 0.5 and lane_trust < self.line_trust:
      lane_trust = self.line_trust + (lane_trust - self.line_trust) * DT_MDL / (lone_weight - 0.5 + DT_MDL)
    self.line_trust = lane_trust
    if lane_trust <= 0.0 or (held and l_prob + r_prob <= 0.0):  # HL-FEAT(blendful-low-speed): held with no line at all: no centre to test
      self.trust = 0.0
      if held:
        self.line_trust = 0.0
      return 0.0
    if l_prob + r_prob <= 0.0:  # keep the last fit while trust lets go
      self.trust = min(self.trust, lane_trust)
      return float(self.trust * self.dk)

    win = (X_IDXS >= 0.5 * lookahead) & (X_IDXS <= 1.5 * lookahead)
    x = X_IDXS[win]
    half_width = self.lane_width.x / 2
    if l_prob * r_prob > 0.5:
      width = np.interp(lookahead, X_IDXS, lines[2]) - np.interp(lookahead, X_IDXS, lines[1])
      self.lane_width.update(float(np.clip(width, *LANE_WIDTH_CLIP)))
      half_width = np.clip(lines[2, win] - lines[1, win], *LANE_WIDTH_CLIP) / 2
    l_var = stds[1, win] ** 2 / max(l_prob, 1e-4)
    r_var = stds[2, win] ** 2 / max(r_prob, 1e-4)
    center = (r_var * (lines[1, win] + half_width) + l_var * (lines[2, win] - half_width)) / (l_var + r_var)
    weight = 1.0 / (l_var * r_var / (l_var + r_var) + POINT_STD ** 2)

    # Fit curvature to place the plant in center: e ~ dk x^2 / 2
    plan_x = np.interp(x, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
    plan_share = np.interp(abs(model_curvature) * lookahead ** 2 / 2, [0.5, 2.0], [0.3, 0.5]) # up to 50% plan y vs curvature parabola in sharp curves
    error = center - ((1 - plan_share) * model_curvature * x ** 2 / 2 + plan_share * plan_x)
    if self.band != (0.0, 0.0):  # HL-FEAT(truck-room): to the nearest spot of the band; a plan inside it is left alone
      error = error + np.clip(-error, *self.band)
    error = np.clip(error, -1.0, 1.0)
    dk = 2.0 * np.sum(weight * error * x ** 2) / np.sum(weight * x ** 4)

    # A model planning to end up further from its usual spot in the lane than the plant is now is likely going around something
    hw_now = np.clip(lines[2, 0] - lines[1, 0], *LANE_WIDTH_CLIP) / 2 if l_prob * r_prob > 0.5 else self.lane_width.x / 2
    center_now = (l_prob * (lines[1, 0] + hw_now) + r_prob * (lines[2, 0] - hw_now)) / (l_prob + r_prob)
    plan_y = np.interp(lookahead, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
    offset = plan_y - np.interp(lookahead, x, center)
    if min(gone) > 0.5 and not held:  # both lines gone: turns, intersections, relearn ideal model position (HL: not on a held frame)
      self.usual_offset.initialized = False
    # HL-FEAT(blendful-low-speed): the go-around recheck on the first low-band frame Blendful acts on after holding off (a fade, or held
    # frames, so both lines are measured here and the gone window is shut). Upstream takes the plan's spot as 'usual' when it switches on,
    # so a switch-on partway around an obstacle pulled back toward it. Nothing learned yet (start of a drive): the lane centre stands in
    # when the plan is GO_AROUND_OFFSET off it. Then a plan ahead of the car by the yield distance, or GO_AROUND_OFFSET from the usual
    # spot, yields (the chain below keeps or ends it as usual). A frame above MIN_SPEED that gets here drops a pending recheck; held
    # frames keep it pending, which can only make a later low-band frame yield, never pull.
    recheck, self.recheck = (False, True) if held else (self.recheck and v_ego < MIN_SPEED, False)
    if recheck and not self.usual_offset.initialized and abs(offset) > GO_AROUND_OFFSET:
      self.usual_offset.x, self.usual_offset.initialized = 0.0, True
    if self.band != (0.0, 0.0) and not self.usual_offset.initialized:  # HL-FEAT(truck-room): nothing learned yet, the lane centre stands in
      self.usual_offset.x, self.usual_offset.initialized = 0.0, True
    usual = self.usual_offset.x if self.usual_offset.initialized else offset
    swerve = abs(offset - usual) - 0.25 * abs(model_curvature) * lookahead ** 2 / 2
    away = swerve - abs(-center_now - usual)
    if recheck and self.usual_offset.initialized and (away > YIELD[0] or abs(offset - usual) > GO_AROUND_OFFSET):
      self.going_around = True
    lane_curvature = 2.0 * np.polyfit(x, center, 2)[0]
    inside_curve = abs(lane_curvature) * lookahead ** 2 / 2 > 0.1 and (offset - usual) * lane_curvature > 0
    self.since_turning = 0.0 if abs(model_curvature) * lookahead ** 2 / 2 > 0.5 else self.since_turning + DT_MDL
    if held:  # HL-FEAT(blendful-low-speed): upstream's latch test only (set, never cleared here), then no pull; the usual spot and the fit stay
      if self.usual_offset.initialized and not inside_curve and away > YIELD[0] and self.since_turning > 2.0:
        self.going_around = True
      self.trust = self.line_trust = 0.0
      return 0.0
    # HL-FEAT(blendful-low-speed): in the band an inside curve does not end a yield already latched (a go-around toward the inside of a
    # curved street pulled back toward the obstacle); the yield still ends on its swerve, a fade or a reset. At MIN_SPEED and up: upstream
    if inside_curve and not (self.going_around and v_ego < MIN_SPEED):
      self.going_around = False
    elif away > YIELD[0] and self.since_turning > 2.0:
      self.going_around = True
    elif swerve < YIELD[0] / 2:
      self.going_around = False
    if self.band == (0.0, 0.0):  # HL-FEAT(truck-room): the spot beside a truck is not the usual one, do not learn it
      self.usual_offset.update_alpha(20.0 if self.going_around else 10.0)
      self.usual_offset.update(offset)

    if inside_curve and not self.going_around:  # HL-FEAT(blendful-low-speed): a band yield kept through an inside curve is judged by its swerve
      lane_trust *= np.interp(abs(offset) - abs(center_now) - 0.25 * abs(model_curvature) * lookahead ** 2 / 2, (0.5, 1.0), [1.0, 0.0])
    else:
      lane_trust *= np.interp(swerve, (YIELD[0] / 2, YIELD[0]), [1.0, 0.0]) if self.going_around else np.interp(away, YIELD, [1.0, 0.0])

    if lane_trust < self.trust:
      dk = float(np.clip(dk, min(self.dk, 0.0), max(self.dk, 0.0)))
    self.trust = lane_trust if lane_trust < self.trust else self.trust + (lane_trust - self.trust) * DT_MDL / (1.5 + DT_MDL)
    self.dk = dk
    return float(self.trust * dk)
