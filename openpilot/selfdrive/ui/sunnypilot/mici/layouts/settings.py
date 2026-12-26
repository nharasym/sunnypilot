"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.mici.layouts.settings import settings as OP
from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsBigButton
from openpilot.selfdrive.ui.mici.layouts.settings.device.device_layout import DeviceLayoutMici
from openpilot.selfdrive.ui.mici.widgets.button import BigCircleButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.sunnylink import SunnylinkLayoutMici
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.models import ModelsLayoutMici
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.angle_steer.page_mici import angle_limit_row_mici, angle_steer_row_mici, torque_feel_row_mici  # HL-FEAT(angle-steer)
from openpilot.sunnypilot.device_lock.lock_setup_mici import device_lock_circle_button_mici  # HL-FEAT(device-lock)
from openpilot.sunnypilot.home_tunnel.page_mici import home_tunnel_row_mici  # HL-FEAT(home-tunnel)
from openpilot.sunnypilot.log_archive.page_mici import log_archive_row_mici  # HL-FEAT(log-archive)
from openpilot.sunnypilot.torque_cap.page_mici import torque_cap_row_mici  # HL-FEAT(torque-cap)
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr

ICON_SIZE = 70
BIG_ICON_SIZE = 110


class SunnylinkBigButton(SettingsBigButton):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self._label.set_font_weight(FontWeight.AUDIOWIDE)

  def _get_label_font_size(self):
    # Audiowide runs wider than Inter: "sunnylink" wraps to two lines at 64
    return 56


class SettingsLayoutSP(OP.SettingsLayout):
  def __init__(self):
    OP.SettingsLayout.__init__(self)

    device_panel = DeviceLayoutMici()
    self._scroller._items[2].set_click_callback(lambda: gui_app.push_widget(device_panel))
    # HL-FEAT(log-archive): the archive page's row, right after the device-info card. add_widget wraps the row's touch-valid
    # callback with the scroller's (a bare _items.insert would let the row fire during scroll and snap gestures), then the
    # row moves from the end to index 1
    sc = device_panel._scroller
    sc.add_widget(log_archive_row_mici())
    sc._items.insert(1, sc._items.pop())
    # HL-FEAT(torque-cap): the steering torque limit row, right after the log-archive row, through the same add_widget path
    sc.add_widget(torque_cap_row_mici())
    sc._items.insert(2, sc._items.pop())
    # HL-FEAT(home-tunnel): the tunnel's switch and status, after the torque row, through the same add_widget path
    sc.add_widget(home_tunnel_row_mici())
    sc._items.insert(3, sc._items.pop())
    # HL-FEAT(angle-steer): the Angle Steering switch and its sub-setting, after the tunnel row, through the same add_widget path
    sc.add_widget(angle_steer_row_mici())
    sc._items.insert(4, sc._items.pop())
    sc.add_widget(torque_feel_row_mici())
    sc._items.insert(5, sc._items.pop())
    # HL-FEAT(angle-limit): its force limit, right after them
    sc.add_widget(angle_limit_row_mici())
    sc._items.insert(6, sc._items.pop())

    self.icon_offroad_enable = gui_app.texture("../../sunnypilot/selfdrive/assets/icons_mici/always_offroad.png", BIG_ICON_SIZE,
                                               BIG_ICON_SIZE)
    self.icon_offroad_disable = gui_app.texture("../../sunnypilot/selfdrive/assets/icons_mici/disable_offroad.png", BIG_ICON_SIZE,
                                                BIG_ICON_SIZE)
    self.icon_offroad_slider = gui_app.texture("icons_mici/settings/device/lkas.png", BIG_ICON_SIZE, BIG_ICON_SIZE)

    sunnylink_panel = SunnylinkLayoutMici()
    sunnylink_btn = SunnylinkBigButton(tr("sunnylink"), "", gui_app.texture("../../sunnypilot/selfdrive/assets/icons_mici/sunnylink.png", 76, 44))
    sunnylink_btn.set_click_callback(lambda: gui_app.push_widget(sunnylink_panel))

    models_panel = ModelsLayoutMici()
    models_btn = SettingsBigButton(tr("models"), "", gui_app.texture("../../sunnypilot/selfdrive/assets/offroad/icon_models.png", ICON_SIZE, ICON_SIZE))
    models_btn.set_click_callback(lambda: gui_app.push_widget(models_panel))

    # onroad: enable button sits at the front (left of toggles)
    self._enable_offroad_btn_onroad = BigCircleButton(self.icon_offroad_enable, red=True)
    self._enable_offroad_btn_onroad.set_click_callback(lambda: self._handle_always_offroad(True))
    self._enable_offroad_btn_onroad.set_visible(lambda: ui_state.started and not ui_state.always_offroad)

    # offroad: enable button sits at the end (right of developer)
    self._enable_offroad_btn_offroad = BigCircleButton(self.icon_offroad_enable, red=True)
    self._enable_offroad_btn_offroad.set_click_callback(lambda: self._handle_always_offroad(True))
    self._enable_offroad_btn_offroad.set_visible(lambda: not ui_state.started and not ui_state.always_offroad)

    self._disable_offroad_btn = BigCircleButton(self.icon_offroad_disable, red=False)
    self._disable_offroad_btn.set_click_callback(lambda: self._handle_always_offroad(False))
    self._disable_offroad_btn.set_visible(lambda: ui_state.always_offroad)

    # HL-FEAT(device-lock): sibling of the always-offroad controls - the lock forces always-offroad,
    # so it sits at the same level rather than nested inside Settings > Device.
    self._device_lock_btn = device_lock_circle_button_mici()

    items = self._scroller._items.copy()

    items.insert(1, models_btn)
    items.insert(5, sunnylink_btn)

    # front slots (only one ever visible at a time): exit-always-offroad, then enable-onroad
    items.insert(0, self._enable_offroad_btn_onroad)
    items.insert(0, self._disable_offroad_btn)
    # end slot: enable-offroad (right of developer)
    items.append(self._enable_offroad_btn_offroad)
    items.append(self._device_lock_btn)  # HL-FEAT(device-lock): beside always-offroad

    self._scroller._items.clear()
    for item in items:
      self._scroller.add_widget(item)

  def _update_state(self):
    super()._update_state()

  def _handle_always_offroad(self, enable: bool):

    # HL-FIX(offroad-park): always_offroad_blocked, not engaged: MADS paused in Park no longer blocks
    def _set_offroad_status(status: bool):
      if not ui_state.always_offroad_blocked:  # re-checked at confirm time
        ui_state.params.put_bool("OffroadMode", status)
        ui_state.always_offroad = status

    if not enable:
      dlg = BigConfirmationDialog(tr("slide to exit always offroad"), self.icon_offroad_slider, red=False,
                                  confirm_callback=lambda: _set_offroad_status(False))
    else:
      if ui_state.always_offroad_blocked:
        gui_app.push_widget(BigDialog(tr("disengage to enable always offroad"), "", ))
        return

      dlg = BigConfirmationDialog(tr("slide to force offroad"), self.icon_offroad_slider, red=True,
                                  confirm_callback=lambda: _set_offroad_status(True))
    gui_app.push_widget(dlg)
