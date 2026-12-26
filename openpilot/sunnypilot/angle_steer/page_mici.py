"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(angle-steer), HL-FEAT(angle-limit) (the third row): the rows on the comma 4 (mici) screen, Settings > device, after the home tunnel row (settings.py
adds them through the scroller's add_widget): the Angle Steering switch and its sub-setting Torque-Like Feel, which can only
be changed while Angle Steering is on. Each row is the switch itself (BigParamControl writes its own key on a tap) with a
value line from the pure setting.py.

UI-thread rules this file keeps (pinned as SOURCE by tests/test_angle_steer_settings.py: raylib is not importable off the
device):
- the stored switches are read once a second (they can also be changed from sunnylink), never per frame;
- what the car's last start latched comes from ui_state's CarParams and CarParamsSP, which its params thread already holds;
- nothing here requests an onroad cycle: a change waits for the next car start.
HL-FEAT(angle-limit): the third row is the force limit, with the number picker of the steering torque limit row
(torque_cap/page_mici.py) over its own numbers (limit_setting.py). It can only be changed while it decides something: with
Angle Steering on and Torque-Like Feel off.
"""
import time

from opendbc.sunnypilot.car.toyota.angle_steer import torque_feel_latched
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.angle_steer import limit_setting, setting
from openpilot.sunnypilot.angle_steer.rules import angle_steer_by_switch
from openpilot.sunnypilot.torque_cap.page_mici import TorqueCapPicker
from openpilot.system.ui.lib.application import gui_app

REFRESH_S = 1.0


class SwitchRow(BigParamControl):
  """One of the two switches, with "on" / "off" and "at next start" while the car's last start latched the other one."""

  def __init__(self, title: str, param: str, description: str):
    super().__init__(title, param, description=description)
    self._last_refresh = 0.0
    self._last_latched = False

  def _latched(self) -> bool:
    raise NotImplementedError

  def _value(self) -> str:
    return setting.row_value(self._checked, self._last_latched)

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._last_refresh > REFRESH_S:   # the switch can also be changed from the remote settings
      self._last_refresh = now
      self.refresh()
      self._last_latched = self._latched()
    value = self._value()
    if value != self.value:
      self.set_value(value)


class AngleSteerRow(SwitchRow):
  """The Angle Steering switch."""

  def __init__(self):
    super().__init__(setting.ROW_TITLE, setting.PARAM, setting.DESCRIPTION)

  def _latched(self) -> bool:
    return angle_steer_by_switch(ui_state.CP, ui_state.CP_SP)


class TorqueFeelRow(SwitchRow):
  """The sub-setting. It is dimmed and takes no tap while Angle Steering is off: alone it does nothing."""

  def __init__(self):
    super().__init__(setting.ROW_TITLE_TORQUE_FEEL, setting.PARAM_TORQUE_FEEL, setting.DESCRIPTION_TORQUE_FEEL)
    self._angle_on = self.params.get_bool(setting.PARAM)
    self.set_enabled(lambda: self._angle_on)

  def _latched(self) -> bool:
    return angle_steer_by_switch(ui_state.CP, ui_state.CP_SP) and torque_feel_latched(ui_state.CP_SP)

  def _value(self) -> str:
    return setting.sub_row_value(self._checked, self._last_latched, self._angle_on)

  def refresh(self):
    super().refresh()
    self._angle_on = self.params.get_bool(setting.PARAM)


class AngleLimitRow(BigButton):
  """HL-FEAT(angle-limit): the force limit with its stored value ("1500, default", "1750, untested"); a tap opens the picker."""

  def __init__(self):
    super().__init__(limit_setting.ROW_TITLE, " ", description=limit_setting.DESCRIPTION)
    self._picker = TorqueCapPicker(self.refresh, limit_setting)
    self.set_click_callback(lambda: gui_app.push_widget(self._picker))
    self._last_refresh = 0.0
    self._usable = False
    self.set_enabled(lambda: self._usable)
    self.refresh()

  def refresh(self):
    params = ui_state.params
    self._usable = limit_setting.usable(params.get_bool(setting.PARAM), params.get_bool(setting.PARAM_TORQUE_FEEL))
    value = limit_setting.row_value(limit_setting.read_value(params))
    if value != self.value:
      self.set_value(value)

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._last_refresh > REFRESH_S:   # the switches above, sunnylink, or the end of a raise (it stores 1500)
      self._last_refresh = now
      self.refresh()


def angle_steer_row_mici() -> AngleSteerRow:
  """Row factory for settings.py (SettingsLayoutSP adds it to the device panel's scroller with add_widget)."""
  return AngleSteerRow()


def torque_feel_row_mici() -> TorqueFeelRow:
  """Row factory for settings.py, the row right after angle_steer_row_mici()."""
  return TorqueFeelRow()


def angle_limit_row_mici() -> AngleLimitRow:
  """HL-FEAT(angle-limit): row factory for settings.py, the row right after torque_feel_row_mici()."""
  return AngleLimitRow()
