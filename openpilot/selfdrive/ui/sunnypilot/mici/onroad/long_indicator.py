"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(long-indicator-corner): upstream's longitudinal policy indicator (lead car + personality bars,
#39040) draws in the LEFT column under the DMoji, stacked over the steering-wheel icon. This fork moves it
to the BOTTOM-RIGHT corner of the content area -- the spot upstream's transient chestnut icon used before
our GPU badge moved it to the top -- so the driver-facing items (face, wheel) keep the left edge and the
status cluster (badge, temps above; lead/gap below) keeps the right. Only the placement changes: the base
widget's state, crossfades and personality display are untouched.
Geometry on the 536 x 240 mici view: column centred 46 px left of the confidence ball's lane (r71: the ball
now rides the camera's right edge; before r71 the camera itself ended there), stack shifted down 60 px so the
car sits at y 156 and the bars at 183 / 198 / 215, i.e. the stack ends ~20 px above the bottom edge.
r71 (comma #39317 and its follow-ups): upstream now renders the indicator in its new black side panel on the
left, between the DMoji and the wheel, with the panel's rect. This subclass draws against the camera view's
rect instead (the view passes a getter for its content rect), and only while onroad: offroad there is no
camera view and the view's content rect is the last drive's.
HL-FEAT(weather-caution): while a caution level is in force its icon (caution_icon.py: raindrop, drop on water,
snowflake or skidding car) sits left of the bars and fades with them; at half strength while a road weather level is
held without a fresh answer behind it.
"""
from collections.abc import Callable
from itertools import pairwise

import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad.long_indicator import LongIndicator
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import caution_icon as ci  # HL-FEAT(weather-caution)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import ball_lane_px, blind_spot_showing  # HL-FEAT(bsm-hold)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.gap_lock import caution_frozen, caution_level  # HL-FEAT(weather-caution)
from openpilot.system.ui.lib.application import gui_app

_X_FROM_RIGHT = 46   # upstream centred on rect.x + 46 before r71; mirror it from the right edge
_Y_SHIFT = 60        # r71 base: car 96 -> 156, bars 123/138/155 -> 183/198/215


class LongIndicatorSP(LongIndicator):
  def __init__(self, content_rect: Callable[[], rl.Rectangle] | None = None):
    super().__init__()
    self._content_rect = content_rect
    self._caution_fade = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)  # HL-FEAT(weather-caution)
    self._caution_kind: str | None = None  # HL-FEAT(weather-caution): the last icon shown, kept while it fades out

  def set_should_draw(self, should_draw: bool):
    # the corner never meets the set speed or the DMoji at the top left, so the view's top-icon gating does not apply;
    # alerts and the right blind-spot glyph still hide it (below)
    super().set_should_draw(True if self._content_rect is not None else should_draw)

  def _render(self, rect: rl.Rectangle) -> None:
    if self._content_rect is not None:
      if not ui_state.started:
        return
      rect = self._content_rect()
      # r71: upstream draws the indicator from its side panel AFTER the alerts, the HUD and the blind-spot glyphs,
      # outside the camera view's scissor, so in this corner it would sit on top of them. Before r71 they covered it.
      # Fade it out through the base alpha filter while an alert is up or the right blind-spot glyph is showing.
      # HL-FEAT(bsm-hold): "showing" is the HUD's own predicate, not the raw carState flag: the glyph is held BSM_HOLD_S after the
      # radar's last report, so on the raw flag this would fade back in under the still-lit glyph and re-create the overlap r71 hid.
      # Now it returns only once the glyph is fully gone.
      sm = ui_state.sm
      if sm['selfdriveState'].alertSize != 0 or blind_spot_showing(right=True):
        self._should_draw = False
    super()._render(rect)
    if self._content_rect is not None:
      self._draw_caution(rect, float(self._alpha_filter.x[1]))  # HL-FEAT(weather-caution): with the bars' own fade

  def _draw_caution(self, rect: rl.Rectangle, bars_alpha: float) -> None:
    # HL-FEAT(weather-caution): the level's icon left of the bars (shapes and place: caution_icon.py)
    kind = ci.icon_kind(caution_level(ui_state.sm))
    if kind is not None:
      self._caution_kind = kind
    alpha = self._caution_fade.update(kind is not None) * bars_alpha * ci.ALPHA
    if caution_frozen(ui_state.sm):
      alpha *= ci.FROZEN_DIM   # the level is held: no fresh road weather answer behind it
    if self._caution_kind is None or alpha < 0.01:
      return
    cx = rect.x + rect.width - ball_lane_px() - _X_FROM_RIGHT - ci.DX
    cy = rect.y + ci.Y + _Y_SHIFT
    color = rl.Color(*ci.COLORS[self._caution_kind], round(255 * alpha))
    if self._caution_kind == ci.DROP:
      self._fill_drop(ci.drop(cx, cy, ci.R), color)
    elif self._caution_kind == ci.HEAVY:
      shape = ci.heavy(cx, cy, ci.R)
      self._fill_drop(shape["drop"], color)
      for (x1, y1), (x2, y2) in pairwise(shape["wave"]):
        rl.draw_line_ex(rl.Vector2(x1, y1), rl.Vector2(x2, y2), ci.STROKE, color)
    elif self._caution_kind == ci.FLAKE:
      for x1, y1, x2, y2 in ci.flake(cx, cy, ci.R):
        rl.draw_line_ex(rl.Vector2(x1, y1), rl.Vector2(x2, y2), ci.STROKE, color)
    else:
      shape = ci.skid(cx, cy, ci.R)
      rl.draw_rectangle_rounded(rl.Rectangle(*shape["cabin"]), 0.5, 6, color)
      rl.draw_rectangle_rounded(rl.Rectangle(*shape["window"]), 0.4, 6, rl.Color(0, 0, 0, round(200 * alpha)))
      rl.draw_rectangle_rounded(rl.Rectangle(*shape["body"]), 0.5, 6, color)
      for wheel in shape["wheels"]:
        rl.draw_rectangle_rec(rl.Rectangle(*wheel), color)
      for mark in shape["marks"]:
        for (x1, y1), (x2, y2) in pairwise(mark):
          rl.draw_line_ex(rl.Vector2(x1, y1), rl.Vector2(x2, y2), ci.STROKE, color)

  @staticmethod
  def _fill_drop(shape: dict, color: rl.Color) -> None:
    # HL-FEAT(weather-caution): a fan from the round part's centre fills the raindrop
    centre = rl.Vector2(*shape["centre"])
    pts = [rl.Vector2(x, y) for x, y in shape["outline"]]
    for a, b in zip(pts, pts[1:] + pts[:1], strict=True):
      rl.draw_triangle_fan([centre, a, b], 3, color)   # one of the two windings is drawn, the other is culled
      rl.draw_triangle_fan([centre, b, a], 3, color)

  def _draw_centered(self, texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float) -> None:  # type: ignore[override]
    # the base class calls self._draw_centered(texture, rect, y, alpha) for the dial, the car and every bar,
    # so overriding the one placement helper moves the whole stack
    pos = rl.Vector2(rect.x + rect.width - ball_lane_px() - _X_FROM_RIGHT - texture.width / 2,
                     rect.y + y + _Y_SHIFT - texture.height / 2)
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha)))
