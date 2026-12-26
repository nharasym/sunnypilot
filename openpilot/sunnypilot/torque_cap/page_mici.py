"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(torque-cap): the comma 4 (mici) row for the steering torque limit (plan 2.1): Settings > device, right after the log
archive row (settings.py adds it through the scroller's add_widget). A tap opens a number picker copied from the initial max speed
picker (selfdrive/ui/mici/layouts/settings/initial_cruise_speed.py: SpeedScroller, InitialCruiseSpeedPicker) over 1500..3800 in
steps of 50, with "default" or "untested" under the number.

UI-thread rules this file keeps (pinned as SOURCE by tests/test_torque_cap_settings.py: raylib is not importable off the device):
- the options, texts, read and write come from the pure setting.py (the picker is handed the module it edits, HL-FEAT(angle-limit):
  the angle force limit's row in angle_steer/page_mici.py uses the same picker with its own);
- the param is read in show_event and refresh only (once per open and after a write), never per frame;
- it is written only by setting.write_value in the scroller's _lock (a release or a tap), and nothing here requests an onroad
  cycle: a new value waits for the next car start or Always Offroad cycle.
"""
import math
from collections.abc import Callable

import raylib_nb as rl

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, LABEL_COLOR
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialogBase
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.torque_cap import setting
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment, FONT_SCALE
from openpilot.system.ui.lib.scroll_panel2 import AUTO_SCROLL_TC, GuiScrollPanel2, ScrollState
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel

ITEM_DRAG_DISTANCE = 120  # px of drag per value
ITEM_GAP = 20  # px between adjacent values
VALUE_CENTER_Y = 102
VISIBLE_VALUES = 3  # on each side of center value

# value styles
CENTER_FONT_SIZE = 120
CENTER_LETTER_SPACING = -0.03
SIDE_FONT_SIZE = 96
SIDE_LETTER_SPACING = -0.01


def lerp(start: float, end: float, t: float) -> float:
  return start + (end - start) * t


class TorqueCapScroller(Widget):
  """SpeedScroller over setting.OPTIONS: it reads the stored value when shown, and writes the value it locks onto."""

  def __init__(self, change_callback: Callable[[], None], rules=setting):
    super().__init__()
    self._change_callback = change_callback
    self._setting = rules

    self._center_font = gui_app.font(FontWeight.BOLD)
    self._side_font = gui_app.font(FontWeight.ROMAN)

    self._scroll_panel = GuiScrollPanel2(horizontal=True)
    self._scroll_panel.set_enabled(lambda: self.enabled)
    self.set_touch_valid_callback(self._scroll_panel.is_touch_valid)
    self.set_click_callback(self._on_tap)

    self._options: list[int] = []
    self._center_widths: list[float] = []
    self._side_widths: list[float] = []
    self._locked_idx: int | None = None  # value the scroller is easing onto, None while the user drags

  def show_event(self):
    super().show_event()
    self._options = list(self._setting.OPTIONS)
    self._locked_idx = self._options.index(self._setting.read_value(ui_state.params))
    self._center_widths = [measure_text_cached(self._center_font, str(option), CENTER_FONT_SIZE,
                                               CENTER_LETTER_SPACING * CENTER_FONT_SIZE * FONT_SCALE).x for option in self._options]
    self._side_widths = [measure_text_cached(self._side_font, str(option), SIDE_FONT_SIZE,
                                             SIDE_LETTER_SPACING * SIDE_FONT_SIZE * FONT_SCALE).x for option in self._options]

    self._scroll_panel.set_offset(-self._locked_idx * ITEM_DRAG_DISTANCE)

  def nearest_value(self) -> int | None:
    """the value at the center right now, while dragging too (the picker's text under the number follows it)"""
    if not self._options:
      return None
    return self._options[self._clamp_index(round(-self._scroll_panel.get_offset() / ITEM_DRAG_DISTANCE))]

  def _clamp_index(self, idx: int) -> int:
    return max(0, min(len(self._options) - 1, idx))

  def _lock(self, idx: int):
    self._locked_idx = self._clamp_index(idx)
    self._setting.write_value(ui_state.params, self._options[self._locked_idx])
    self._change_callback()

  def _update_state(self):
    super()._update_state()

    # when the finger releases, lock the value where the scroll will stop
    if self._scroll_panel.state == ScrollState.MANUAL_SCROLL:
      self._locked_idx = None
    elif self._locked_idx is None and self._scroll_panel.state != ScrollState.PRESSED:
      projected_offset = self._scroll_panel.get_offset() + self._scroll_panel.velocity * AUTO_SCROLL_TC
      self._lock(round(-projected_offset / ITEM_DRAG_DISTANCE))

    snap_target = -self._locked_idx * ITEM_DRAG_DISTANCE if self._locked_idx is not None else None
    content_size = (len(self._options) - 1) * ITEM_DRAG_DISTANCE + self._rect.width
    self._scroll_panel.update(self._rect, content_size, snap_target=snap_target)

  def _on_tap(self):
    if self._locked_idx is None:
      return

    # a tap on the left or the right moves one value
    tap_x = gui_app.last_mouse_event.pos.x
    center_x = self._rect.x + self._rect.width / 2
    tap_zone = self._center_widths[self._locked_idx] / 2 + ITEM_GAP / 2
    if tap_x > center_x + tap_zone:
      self._lock(self._locked_idx + 1)
    elif tap_x < center_x - tap_zone:
      self._lock(self._locked_idx - 1)

  def _render(self, _):
    center_x = self._rect.x + self._rect.width / 2
    current = -self._scroll_panel.get_offset() / ITEM_DRAG_DISTANCE

    # the style of each value changes from the center style to the side style over a distance of one value
    blends = [min(abs(idx - current), 1.0) for idx in range(len(self._options))]
    widths = [lerp(center, side, t) for center, side, t in zip(self._center_widths, self._side_widths, blends, strict=True)]

    # lay values out with a constant gap, then shift so the scroll position sits at the center
    centers = [0.0]
    for idx in range(1, len(widths)):
      centers.append(centers[-1] + widths[idx - 1] / 2 + ITEM_GAP + widths[idx] / 2)
    left_idx = max(0, min(len(widths) - 2, math.floor(current)))
    shift = center_x - lerp(centers[left_idx], centers[left_idx + 1], current - left_idx)

    # only the values near the center can be on the screen. the nearest value uses the bold font
    closest_idx = self._clamp_index(round(current))
    for idx in range(max(0, closest_idx - VISIBLE_VALUES), min(len(self._options), closest_idx + VISIBLE_VALUES + 1)):
      t = blends[idx]
      font_size = lerp(CENTER_FONT_SIZE, SIDE_FONT_SIZE, t)
      spacing = lerp(CENTER_LETTER_SPACING, SIDE_LETTER_SPACING, t) * font_size * FONT_SCALE
      color = rl.Color(255, 255, 255, int(255 * lerp(0.9, 0.45, t)))
      # use the width of the font that draws the value. this keeps the value at its center when the font changes
      if idx == closest_idx:
        font, width = self._center_font, self._center_widths[idx] * font_size / CENTER_FONT_SIZE
      else:
        font, width = self._side_font, self._side_widths[idx] * font_size / SIDE_FONT_SIZE
      position = rl.Vector2(centers[idx] + shift - width / 2, self._rect.y + VALUE_CENTER_Y - font_size * FONT_SCALE / 2)
      rl.draw_text_ex(font, str(self._options[idx]), position, font_size, spacing, color)

    # gradient on left and right
    rl.draw_rectangle_gradient_h(int(self._rect.x), int(self._rect.y), 100, int(self._rect.height), rl.BLACK, rl.BLANK)
    rl.draw_rectangle_gradient_h(int(self._rect.x + self._rect.width - 100), int(self._rect.y), 100, int(self._rect.height), rl.BLANK, rl.BLACK)


class TorqueCapPicker(BigDialogBase):
  """InitialCruiseSpeedPicker with the value's word ("default" or "untested") where the speed picker shows its unit."""

  def __init__(self, change_callback: Callable[[], None], rules=setting):
    super().__init__()
    self._setting = rules
    self._scroller = self._child(TorqueCapScroller(change_callback, rules))
    self._scroller.set_enabled(lambda: self.enabled and not self.is_dismissing)
    self._status_label = self._child(UnifiedLabel(self._status_text, 36, FontWeight.BOLD, LABEL_COLOR, alignment=TextAlignment.CENTER,
                                                  letter_spacing=-0.03))

  def _status_text(self) -> str:
    return self._setting.status_text(self._scroller.nearest_value())

  def _render(self, _):
    self._scroller.render(self._rect)
    self._status_label.render(rl.Rectangle(self._rect.x, self._rect.y + 166, self._rect.width, self._rect.height - 166))


class TorqueCapRow(BigButton):
  """Settings > device: the setting with its stored value ("1500, default", "2100, untested"); a tap opens the picker. No icon,
  so the two-line title and the value fit the card."""

  def __init__(self):
    super().__init__(setting.TITLE, " ", description=setting.DESCRIPTION)
    self._picker = TorqueCapPicker(self.refresh)
    self.set_click_callback(lambda: gui_app.push_widget(self._picker))
    self.refresh()

  def show_event(self):
    super().show_event()
    self.refresh()  # sunnylink, or a latch trip (it stores 1500), may have changed the value since the last open

  def refresh(self):
    value = setting.row_value(setting.read_value(ui_state.params))
    if value != self.value:
      self.set_value(value)


def torque_cap_row_mici() -> TorqueCapRow:
  """Row factory for settings.py (SettingsLayoutSP adds it to the device panel's scroller with add_widget)."""
  return TorqueCapRow()
