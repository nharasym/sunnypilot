"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import truck_room_icon as tri  # HL-FEAT(truck-room-icon)
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
# HL-FEAT(blendful-readout): sunnypilot #2172 removed the comma four's number box; restored (compact since r90), shown while BlendfulReadout is on
from openpilot.sunnypilot.modeld_v2.blendful import LANE_WIDTH_CLIP, LOOKAHEAD_TIME, MIN_LOOKAHEAD
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached

BLENDFUL_COLOR = (0, 200, 255)
FULL_BAR = 1.0


class BlendfulRenderer:
  def __init__(self, readout: bool = True, rect_relative: bool = False):
    self._readout = readout
    self._rect_relative = rect_relative
    self._center_points = np.empty((0, 2), dtype=np.float32)
    self._trust = 0.0
    self._font = gui_app.font(FontWeight.BOLD)
    self._pull_display = FirstOrderFilter(0.0, 0.5, DT_MDL)
    self._trust_display = FirstOrderFilter(0.0, 0.5, DT_MDL)
    self._alpha = FirstOrderFilter(0.0, 0.3, DT_MDL)

  def update(self, renderer, max_idx: int, *map_args) -> None:
    blendful = ui_state.sm['modelDataV2SP']
    if ui_state.sm.updated['modelDataV2SP']:
      self._alpha.update(float(blendful.blendfulTrust > 0.0))
      if blendful.blendfulTrust > 0.0:
        self._trust = blendful.blendfulTrust
      if self._readout:
        lookahead = max(ui_state.sm['carState'].vEgo * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
        self._pull_display.update(blendful.blendfulCurvature * lookahead ** 2 / 2)
        self._trust_display.update(self._trust)

    left, right = renderer._lane_lines[1].raw_points, renderer._lane_lines[2].raw_points
    stds = list(ui_state.sm['modelV2'].laneLineStds)
    if self._alpha.x < 0.01 or len(left) == 0 or len(right) != len(left) or len(stds) < 3:
      self._center_points = np.empty((0, 2), dtype=np.float32)
      return

    l_prob, r_prob = blendful.blendfulLeftProb, blendful.blendfulRightProb
    if blendful.blendfulTrust > 0.0 and l_prob + r_prob > 0.0:
      half_width = np.clip(right[:, 1] - left[:, 1], *LANE_WIDTH_CLIP) / 2 if l_prob * r_prob > 0.5 else blendful.blendfulLaneWidth / 2
      l_var = stds[1] ** 2 / max(l_prob, 1e-4)
      r_var = stds[2] ** 2 / max(r_prob, 1e-4)
      center = left.copy()
      center[:, 1] = (r_var * (left[:, 1] + half_width) + l_var * (right[:, 1] - half_width)) / (l_var + r_var)
      # HL-FEAT(truck-room-icon): the line is where Blendful aims, and beside a semi Truck Room moves that off the middle
      center[:, 1] += tri.line_shift(ui_state.sm.valid['modelDataV2SP'], blendful.truckRoom.bandLeft, blendful.truckRoom.bandRight)
      self._center_points = renderer._map_line_to_polygon(center, 0.15, 0.0, max_idx, *map_args)

  def _color(self, rgb, alpha: float) -> rl.Color:
    return rl.Color(*rgb, int(alpha * self._alpha.x))

  def draw(self, rect: rl.Rectangle) -> None:
    if not UIStateSP.lateral_active(ui_state):
      return
    if self._center_points.size and self._trust > 0.05:
      points = self._center_points + (rect.x, rect.y) if self._rect_relative else self._center_points
      draw_polygon(rect, points, self._color(BLENDFUL_COLOR, np.clip(self._trust, 0.2, 1.0) * 255))
    if self._center_points.size and self._readout and ui_state.blendful_readout:  # HL-FEAT(blendful-readout): sunnylink switch, default on
      self._draw_readout(rect)

  def _draw_readout(self, rect: rl.Rectangle) -> None:
    # HL-FEAT(blendful-readout) r90: the compact box. The owner: "In r90 I want to shrink the blendful box so if we do turn it back on it
    # is taking up less space", "Compress it, width is fine". Same spot and content at 190 x 40 (was 190 x 76): number size 26 (was
    # 44) with its line centred 16 px down, arrows 11 x 15 (were 16 x 24), pull bar 3 px thick 8 px above the bottom edge (was 6 px,
    # 16 px above). The numbers are option B of the sheet he picked from.
    pull, trust = self._pull_display.x, self._trust_display.x
    w, h = 190, 40
    x, y = rect.x + (rect.width - w) / 2, rect.y + 10
    cx, cy = x + w / 2, y + 16
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.5, 12, self._color((0, 0, 0), 170))

    text = f"{abs(pull) * 100:.0f}"
    text_size = measure_text_cached(self._font, text, 26, 0)
    rl.draw_text_ex(self._font, text, rl.Vector2(cx - text_size.x / 2, cy - text_size.y / 2), 26, 0, self._color((255, 255, 255), 255))

    active = self._color(BLENDFUL_COLOR, np.clip(abs(pull) / 0.1, 0.0, 1.0) * 255)
    idle = self._color((255, 255, 255), 40)
    lx, rx = x + 18, x + w - 18
    rl.draw_triangle_fan([rl.Vector2(lx, cy), rl.Vector2(lx + 11, cy + 7.5), rl.Vector2(lx + 11, cy - 7.5)], 3, active if pull < 0 else idle)
    rl.draw_triangle_fan([rl.Vector2(rx - 11, cy - 7.5), rl.Vector2(rx - 11, cy + 7.5), rl.Vector2(rx, cy)], 3, active if pull > 0 else idle)

    bar = rl.Rectangle(x + 24, y + h - 8, w - 48, 3)
    rl.draw_rectangle_rounded(bar, 1.0, 6, self._color((255, 255, 255), 40))
    rl.draw_rectangle(int(cx - 1), int(bar.y - 2), 2, int(bar.height + 4), self._color((255, 255, 255), 120))
    fill = bar.width / 2 * float(np.sqrt(np.clip(abs(pull) / FULL_BAR, 0.0, 1.0)))
    if fill > 1:
      fill_x = cx if pull > 0 else cx - fill
      rl.draw_rectangle_rounded(rl.Rectangle(fill_x, bar.y, fill, bar.height), 1.0, 6,
                                self._color(BLENDFUL_COLOR, np.clip(0.3 + 0.7 * trust, 0.0, 1.0) * 255))
