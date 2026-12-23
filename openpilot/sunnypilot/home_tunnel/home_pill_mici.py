"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(home-tunnel): the home screen's tunnel pill, in the status bar next to the network icon (home.py). It is there
whenever the switch is on; which look it has is status_text.home_pill (pure, tested). Drawn like the eGPU pill beside it.
"""
import math

import raylib_nb as rl

from openpilot.sunnypilot.home_tunnel import status_text
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# the eGPU pill's geometry (selfdrive/ui/sunnypilot/mici/layouts/home.py)
_PILL_H = 40
_PILL_FONT = 26
_PILL_PAD_X = 10
_PILL_ROUNDNESS = 0.4
_BANG_GAP = 6


class TunnelPill(Widget):
  """set_kind() runs before the bar renders (home.py's _set_chestnut_visibility), so the width is right before the
  HBoxLayout reads it, like the eGPU and archive pills."""

  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.BOLD)
    self._text_w = measure_text_cached(self._font, status_text.HOME_PILL_TEXT, _PILL_FONT).x
    self._bang_w = measure_text_cached(self._font, "!", _PILL_FONT).x
    self._style = None
    self.set_enabled(False)
    self.set_kind(None)

  @property
  def pill_w(self) -> float:
    return self._text_w + 2 * _PILL_PAD_X

  def set_kind(self, kind: str | None) -> None:
    style = status_text.HOME_PILL_STYLE.get(kind) if kind is not None else None
    self._style = style
    self.set_visible(style is not None)
    w = self.pill_w + (_BANG_GAP + self._bang_w if style is not None and style[4] else 0)
    if w != self._rect.width or self._rect.height != _PILL_H:
      self.set_rect(rl.Rectangle(self._rect.x, self._rect.y, w, _PILL_H))

  def _render(self, _) -> None:
    if self._style is None:
      return
    (bg_r, bg_g, bg_b), bg_a, (fg_r, fg_g, fg_b), breathe, bang = self._style
    k = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0)) if breathe else 1.0
    x, y = self._rect.x, self._rect.y
    text_y = y + (_PILL_H - _PILL_FONT) / 2
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, self.pill_w, _PILL_H), _PILL_ROUNDNESS, 8, rl.Color(bg_r, bg_g, bg_b, int(bg_a * k)))
    rl.draw_text_ex(self._font, status_text.HOME_PILL_TEXT, rl.Vector2(x + _PILL_PAD_X, text_y), _PILL_FONT, 0,
                    rl.Color(fg_r, fg_g, fg_b, int(255 * k)))
    if bang:   # in the fill's colour at full strength, so the two dim looks still show it
      rl.draw_text_ex(self._font, "!", rl.Vector2(x + self.pill_w + _BANG_GAP, text_y), _PILL_FONT, 0, rl.Color(bg_r, bg_g, bg_b, 255))
