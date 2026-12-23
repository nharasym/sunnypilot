"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(home-tunnel): the Device page's row on the comma four: the switch, with the tunnel's short status as its value.
The switch must be reachable on the device itself: the remote settings cannot reach a device whose tunnel is down.
"""
import time

from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.home_tunnel import status_text


REFRESH_S = 1.0


class HomeTunnelRow(BigParamControl):
  def __init__(self):
    super().__init__(status_text.ROW_TITLE, "HomeTunnel", description=status_text.ROW_DESCRIPTION)
    self._last_refresh = 0.0

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._last_refresh > REFRESH_S:   # the switch can also be changed from the remote settings
      self._last_refresh = now
      self.refresh()
    value = status_text.row_value(ui_state.home_tunnel_state, now) if self._checked else "off"
    if value != self.value:
      self.set_value(value)


def home_tunnel_row_mici() -> HomeTunnelRow:
  """Row factory for settings.py (SettingsLayoutSP adds it to the device panel's scroller with add_widget)."""
  return HomeTunnelRow()
