"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): what the log archive draws outside its settings page (plan 2.6).
- ArchiveStrip, onroad (augmented_road_view's extension point, next to the startup rail): a start banner in the top band for
  BANNER_S, a progress line in the bottom band while transferring, a green completion line and ONE amber failure line for LINE_S.
  Nothing for waiting / off / paused / stopped (a stop by rule is not a failure), nothing while an alert is up (alerts own the
  screen), no banner in the first BANNER_SUPPRESS_S onroad (the startup rail owns the top band then). No sounds.
- ArchivePill, the offroad home status bar (home.py, next to the eGPU pill): "archive 3/14" while transferring, "N to archive"
  while segments wait (white) or after a failed try (red; "archive failed" with none counted), green "archived" when nothing is
  left. Hidden when the archive is off, the watcher is not running or it has no count yet. home.py swaps in the short form
  (status_text.pill_short) when the bar would run under the alerts pill.
Every text and every edge comes from status_text.py (pure, tested); this file only reads ui_state.log_archive_state (parsed on
the params thread) and draws. The clock handed to status_text is the WALL clock, the one the daemon stamps `ts` with.
"""
import time

import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import ball_lane_px
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_rail import _BADGE_RESERVE, _COLOR_FAULT, _COLOR_READY, _STRIP_X0
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.log_archive.rules import Phase
from openpilot.sunnypilot.log_archive.status_text import BANNER_SUPPRESS_S, PILL_DONE, PILL_FAILED, PILL_FONTS, StripTracker
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# onroad geometry on the 536 x 240 mici view (plan 2.6)
_BANNER_Y = 8              # top band y 8..48, between the DMoji column and the eGPU badge (the startup rail's band)
_BANNER_H = 40
_BANNER_FONT = 26
_LINE_X0 = 100             # bottom band: clear of the DMoji / wheel column (LEFT_COLUMN_WIDTH = 92)
_LINE_RIGHT = 46 + 40      # clear of the long indicator stack (centred 46 px left of the ball lane, ~40 px half-width + gap)
_LINE_TEXT_Y = 26          # text top at rect.bottom - 26
_LINE_FONT = 22
_LINE_PAD_X = 10
_LINE_PAD_Y = 2
_MIN_FONT = 14
_PILL_BG = rl.Color(0, 0, 0, 128)          # the 50 % black pill under onroad text
_COLOR_TEXT = rl.Color(255, 255, 255, 255)

# home status bar pill, the eGPU pill's geometry (home.py)
_HOME_PILL_H = 40
_HOME_PILL_FONT = PILL_FONTS[0]   # home.py hands a smaller one of PILL_FONTS to a crowded bar
_HOME_PILL_PAD_X = 10
_HOME_PILL_BG = rl.Color(255, 255, 255, 38)
_HOME_PILL_FAILED = rl.Color(255, 66, 66, 255)   # the red of the hot eGPU temps (hud_renderer._TEMP_COLORS)


def _wall() -> float:
  return time.time()  # noqa: TID251  the daemon's ts is wall clock (status_text compares the two)


def _with_alpha(c: rl.Color, a: float) -> rl.Color:
  return rl.Color(c.r, c.g, c.b, int(c.a * max(0.0, min(1.0, a))))


def _state_phase(state) -> str | None:
  return state.get("phase") if isinstance(state, dict) else None


class ArchiveStrip(Widget):
  def __init__(self):
    super().__init__()
    self._tracker = StripTracker()
    self._font = gui_app.font(FontWeight.SEMI_BOLD)
    self._banner_alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._line_alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._banner: str | None = None       # last text shown, kept while it fades out
    self._line: str | None = None
    self._line_color = _COLOR_TEXT
    self._view = None

  def _update_state(self) -> None:
    # the tracker runs every frame the view renders, alert or not, so a phase entered under an alert is still an edge
    self._view = self._tracker.update(ui_state.log_archive_state, _wall())

  def _onroad_age(self) -> float:
    return time.monotonic() - ui_state.started_time

  def _render(self, rect: rl.Rectangle) -> None:
    view = self._view
    if view is None or not ui_state.started:
      return
    # alerts own the screen (startup_rail.py, hud_renderer.py, long_indicator.py do the same)
    if ui_state.sm['selfdriveState'].alertSize != 0:
      return
    # a stop by rule draws nothing: the progress line goes away and no banner or failure line is shown
    if _state_phase(ui_state.log_archive_state) == Phase.STOPPED:
      self._banner_alpha.x = self._line_alpha.x = 0.0
      return

    banner_on = view.banner is not None and self._onroad_age() >= BANNER_SUPPRESS_S
    if banner_on:
      self._banner = view.banner
    a = self._banner_alpha.update(1.0 if banner_on else 0.0)
    if self._banner and a > 1e-2:
      self._draw_banner(rect, self._banner, a)

    line_on = view.line is not None
    if line_on:
      self._line = view.line
      self._line_color = {"done": _COLOR_READY, "failure": _COLOR_FAULT}.get(view.mode, _COLOR_TEXT)
    a = self._line_alpha.update(1.0 if line_on else 0.0)
    if self._line and a > 1e-2:
      self._draw_line(rect, self._line, self._line_color, a)

  def _fit(self, text: str, size: int, max_w: float) -> tuple[int, float]:
    w = measure_text_cached(self._font, text, size).x
    if w > max_w:
      size = max(_MIN_FONT, int(size * max_w / w))
      w = measure_text_cached(self._font, text, size).x
    return size, w

  def _draw_banner(self, rect: rl.Rectangle, text: str, alpha: float) -> None:
    x0 = rect.x + _STRIP_X0
    band_w = max(80.0, rect.width - _STRIP_X0 - ball_lane_px() - _BADGE_RESERVE)
    size, w = self._fit(text, _BANNER_FONT, band_w - 2 * _LINE_PAD_X)
    pill_w = w + 2 * _LINE_PAD_X
    x = x0 + (band_w - pill_w) / 2
    y = rect.y + _BANNER_Y
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, pill_w, _BANNER_H), 0.45, 8, _with_alpha(_PILL_BG, alpha))
    rl.draw_text_ex(self._font, text, rl.Vector2(x + _LINE_PAD_X, y + (_BANNER_H - size) / 2), size, 0, _with_alpha(_COLOR_TEXT, alpha))

  def _draw_line(self, rect: rl.Rectangle, text: str, color: rl.Color, alpha: float) -> None:
    x = rect.x + _LINE_X0
    band_w = max(80.0, rect.width - _LINE_X0 - ball_lane_px() - _LINE_RIGHT)
    size, w = self._fit(text, _LINE_FONT, band_w - 2 * _LINE_PAD_X)
    text_y = rect.y + rect.height - _LINE_TEXT_Y
    pill = rl.Rectangle(x, text_y - _LINE_PAD_Y, w + 2 * _LINE_PAD_X, size + 2 * _LINE_PAD_Y)
    rl.draw_rectangle_rounded(pill, 0.5, 8, _with_alpha(_PILL_BG, alpha))
    rl.draw_text_ex(self._font, text, rl.Vector2(x + _LINE_PAD_X, text_y), size, 0, _with_alpha(color, alpha))


class ArchivePill(Widget):
  """The offroad home status bar's archive pill. set_state() runs before the bar renders (home.py's _set_chestnut_visibility),
  so the width is right before the HBoxLayout reads it, like the eGPU pill."""

  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.BOLD)
    self._text: str | None = None
    self._text_w = 0.0
    self._kind: str | None = None
    self._size = _HOME_PILL_FONT
    self.set_enabled(False)
    self.set_state(None)

  def set_state(self, text: str | None, kind: str | None = None, size: int = _HOME_PILL_FONT) -> None:
    self._kind = kind
    if text != self._text or size != self._size:
      self._text, self._size = text, size
      self._text_w = measure_text_cached(self._font, text, size).x if text else 0.0
    self.set_visible(bool(text))
    w = self._text_w + 2 * _HOME_PILL_PAD_X if text else 0.0
    if w != self._rect.width or self._rect.height != _HOME_PILL_H:
      self.set_rect(rl.Rectangle(self._rect.x, self._rect.y, w, _HOME_PILL_H))

  def _render(self, _) -> None:
    if not self._text:
      return
    x, y = self._rect.x, self._rect.y
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, self._rect.width, _HOME_PILL_H), 0.4, 8, _HOME_PILL_BG)
    color = {PILL_DONE: _COLOR_READY, PILL_FAILED: _HOME_PILL_FAILED}.get(self._kind, _COLOR_TEXT)
    rl.draw_text_ex(self._font, self._text, rl.Vector2(x + _HOME_PILL_PAD_X, y + (_HOME_PILL_H - self._size) / 2), self._size, 0, color)
