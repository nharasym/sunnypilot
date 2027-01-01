"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): the device screen's log archive page (plan 2.5): Settings > Device > "log archive", right after the
device-info card (settings.py adds the row through the scroller's add_widget).

UI-thread rules this file keeps (pinned by tests/test_wiring.py, a source contract: raylib is not importable off the device):
- the status comes from ui_state.log_archive_state, the dict the params thread parses at 5 Hz; never a Params read per frame;
- params are read in show_event (once per open) and written only in the `_on_*` click / confirm callbacks; the request param
  (LogArchiveRequest) hands every job to the daemon, which owns ssh, rsync, keyscan and keygen: no subprocess, no socket here;
- the three small JSON files of 2.3 (networks, saved networks, current network) and the public key are read in show_event only
  and networks.json is written in the tap callback;
- every text comes from status_text.py, with the WALL clock (the daemon stamps `ts` with time.time()).
"""
import time

import raylib_nb as rl

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, BigInputDialog
from openpilot.selfdrive.ui.mici.widgets.qr import QR
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.log_archive import archiver, rules, status_text
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import NavScroller

REQUEST_PARAM = "LogArchiveRequest"
DESTINATION_PARAM = "LogArchiveDestination"
PUBLIC_KEY_PARAM = "LogArchivePublicKey"
TEST_TIMEOUT_S = 60.0      # TCP 5 s + ssh/rsync (ConnectTimeout 5, --timeout 30) + keyscan 3 s, with room to spare
SMALL_FONT = 24            # the key / fingerprint / recipe cards: a 100-character token in four lines of ~25 characters
STATUS_TITLE_FONT = 30
HELP_TEXT = "1 type the destination\n2 allow your home Wi-Fi\n3 add the key, test, trust"
QCAMERA_DESCRIPTION = "about 110 to 140 MB per driving hour, the rear view up to 900 MB; after all the logs, before HD video, which has its own switch"
# HL-FEAT(log-archive-video)
VIDEO_DESCRIPTION = ("needs HD recording on; after the logs and low-res video, always; about 2.3 GB per driving hour for each camera; with delete " +
                     "after archiving on, a segment stays until its video is copied; off = HD video is not copied and stays on the device")
DELETE_DESCRIPTION = ("once copied to your server a segment is deleted from the device, previews too; low-res video whose " +
                      "switch is off is deleted too; HD video not copied yet stays until space runs out; drives not yet on " +
                      "comma connect may be missing there; drive data then lives only on the server")


def _wall() -> float:
  return time.time()  # noqa: TID251  the daemon's ts is wall clock (status_text compares the two)


def _state() -> dict | None:
  state = ui_state.log_archive_state
  return state if isinstance(state, dict) else None


def _live_state() -> dict | None:
  """the state, or None when the daemon is not running (ts older than STALE_UI_S)"""
  state = _state()
  return None if status_text.is_stale(state, _wall()) else state


def _request_seq(state):
  req = state.get("request") if isinstance(state, dict) else None
  return req.get("seq") if isinstance(req, dict) else None


def _pending_trust(state) -> dict | None:
  pt = state.get("pending_trust") if isinstance(state, dict) else None
  return pt if isinstance(pt, dict) and isinstance(pt.get("fingerprint"), str) and pt.get("fingerprint") else None


def _destination_value(dest: str | None) -> str:
  """the destination card's value; a long one breaks after the host so the path gets its own line"""
  if not dest:
    return "not set"
  head, sep, tail = dest.partition(":")
  return f"{head}:\n{tail}" if sep and len(dest) > 18 else dest


def _texture(path: str, w: int, h: int):
  return gui_app.texture(path, w, h)


class _SmallGreyCard(GreyBigButton):
  """A grey info card whose value is set in a smaller font (GreyBigButton: 'manage newlines yourself')."""

  def __init__(self, title: str, value: str = "", *, value_font: int = SMALL_FONT, title_font: int | None = None):
    super().__init__(title, value)
    self._sub_label.set_font_size(value_font)
    if title_font is not None:
      self._title_font = title_font
      self._label.set_font_size(title_font)

  def _get_label_font_size(self):
    return getattr(self, "_title_font", 36)

  def set_if_changed(self, title: str, value: str) -> None:
    if title != self.text:
      self.set_text(title)
    if value != self.value:
      self.set_value(value)


class LogArchiveRow(BigButton):
  """The Device page's row: 'log archive' with the short status; a tap opens the page."""

  def __init__(self):
    super().__init__("log archive", status_text.row_value(None, 0.0), _texture("icons_mici/settings/developer/ssh.png", 56, 64),
                     description="Copy driving logs to your own server over Wi-Fi while the car is parked.")
    self._page: LogArchivePage | None = None
    self.set_click_callback(self._on_open)

  def _on_open(self):
    if self._page is None:
      self._page = LogArchivePage()
    gui_app.push_widget(self._page)

  def _update_state(self):
    super()._update_state()
    value = status_text.row_value(_state(), _wall())
    if value != self.value:
      self.set_value(value)


def log_archive_row_mici() -> LogArchiveRow:
  """Row factory for settings.py (SettingsLayoutSP adds it to the device panel's scroller with add_widget)."""
  return LogArchiveRow()


class _TestButton(BigButton):
  """'test connection': writes the test request, spins until the daemon answers with a new request seq, then shows the
  result; if the daemon published a server key to compare, it opens the trust page."""

  def __init__(self, page: "LogArchivePage"):
    super().__init__("test connection", "not run yet", _texture("icons_mici/settings/device/update.png", 64, 75))
    self._page = page
    self._waiting_since: float | None = None
    self._sent_seq = None
    self.set_click_callback(self._on_test)

  @property
  def waiting(self) -> bool:
    return self._waiting_since is not None

  def _on_test(self):
    ui_state.params.put(REQUEST_PARAM, rules.REQUEST_TEST)
    self.mark_sent()

  def mark_sent(self):
    """called right after a test request was written (here or by the destination dialog)"""
    self._sent_seq = _request_seq(_state())
    self._waiting_since = time.monotonic()
    self.set_rotate_icon(True)
    self.set_value("testing...")
    self.set_enabled(False)

  def _finish(self, text: str):
    self._waiting_since = None
    self.set_rotate_icon(False)
    self.set_value(text)
    self.set_enabled(True)

  def poll(self):
    """the answer watch; LogArchivePage._update_state calls it every frame, because the scroller skips _update_state for an
    off-screen card (a test started from the destination card would otherwise wait until this card is scrolled into view)"""
    if self._waiting_since is None:
      return
    state = _state()
    req = state.get("request") if isinstance(state, dict) else None
    # "trust" re-runs the probe after the slide (log_archived._handle_request): its answer lands here too
    if isinstance(req, dict) and req.get("name") in (rules.REQUEST_TEST, rules.REQUEST_TRUST) and req.get("seq") != self._sent_seq:
      self._finish(str(req.get("text") or ("connected" if req.get("ok") else "test failed")))
      trust = _pending_trust(state)
      if trust is not None:
        self._page.open_trust(trust)
    elif time.monotonic() - self._waiting_since > TEST_TIMEOUT_S:
      self._finish(status_text.NOT_RUNNING if status_text.is_stale(state, _wall()) else "no answer, try again")


class _CellButton(BigButton):
  """HL-FEAT(log-archive-cell): 'send over cellular': writes the request and shows the watcher's answer (why not, or that it
  starts), then keeps showing what became of it (the same request with a new text). One press = one run; the watcher only runs it on the car's router
  away from home, or on cellular with the home tunnel up, parked, and never sends HD video."""

  def __init__(self):
    super().__init__("send over cellular", "away from home", _texture("icons_mici/settings/device/update.png", 64, 75),
                     description="One archive run over the car router's mobile data, or through the home tunnel. Drive logs, then low-res video; never HD video. Parked only.")
    self._waiting_since: float | None = None
    self._sent_seq = None
    self._answered_seq = None   # the press whose fate is shown
    self.set_click_callback(self._on_press)

  def _on_press(self):
    self._sent_seq = _request_seq(_state())
    self._answered_seq = None
    ui_state.params.put(REQUEST_PARAM, rules.REQUEST_SYNC_CELL)
    self._waiting_since = time.monotonic()
    self.set_rotate_icon(True)
    self.set_value("asking...")
    self.set_enabled(False)

  def _finish(self, text: str):
    self._waiting_since = None
    self.set_rotate_icon(False)
    self.set_value(text)
    self.set_enabled(True)

  def poll(self):
    """the answer watch (LogArchivePage._update_state calls it every frame, like the test button's)"""
    if self._waiting_since is None and self._answered_seq is None:
      return
    state = _state()
    req = state.get("request") if isinstance(state, dict) else None
    if self._waiting_since is None:
      if isinstance(req, dict) and req.get("name") == rules.REQUEST_SYNC_CELL and req.get("seq") == self._answered_seq:
        text = status_text.cell_button_text(state, _wall())
        if text and text != self.value:
          self.set_value(text)
      return
    if isinstance(req, dict) and req.get("name") == rules.REQUEST_SYNC_CELL and req.get("seq") != self._sent_seq:
      self._answered_seq = req.get("seq")
      self._finish(str(req.get("text") or ("sending over cellular" if req.get("ok") else "not possible now")))
    elif time.monotonic() - self._waiting_since > TEST_TIMEOUT_S:
      self._finish(status_text.NOT_RUNNING if status_text.is_stale(state, _wall()) else "no answer, try again")


class LogArchivePage(NavScroller):
  def __init__(self):
    super().__init__()
    self._status = _SmallGreyCard(status_text.NOT_RUNNING, "", title_font=STATUS_TITLE_FONT)
    self._enabled_toggle = BigParamControl("archive logs", "LogArchiveEnabled",
                                           description="Copy finished driving logs to your server while parked on a chosen Wi-Fi. Away from home HD video waits, and on the car's router all of it: use send over cellular.")
    self._qcamera_toggle = BigParamControl("include low-res video", "LogArchiveIncludeQcamera", description=QCAMERA_DESCRIPTION)
    self._video_toggle = BigParamControl("include HD video", "LogArchiveIncludeVideo", description=VIDEO_DESCRIPTION)
    self._delete_toggle = BigParamControl("delete after archiving", "LogArchiveDeleteAfterUpload", description=DELETE_DESCRIPTION)

    self._destination_btn = BigButton("destination", "not set", scroll=True)
    self._destination_btn.set_click_callback(self._on_destination)

    self._networks_btn = BigButton("networks", "", _texture("icons_mici/settings/network/wifi_strength_full.png", 54, 40))
    self._networks_btn.set_click_callback(self._on_networks)

    self._key_btn = BigButton("device key", "none", _texture("icons_mici/settings/network/new/lock.png", 42, 54))
    self._key_btn.set_click_callback(self._on_key)

    self._test_btn = _TestButton(self)
    self._cell_btn = _CellButton()

    # shown only while the daemon has a server key waiting to be compared (first contact)
    self._trust_btn = BigButton("trust server", "compare the key", _texture("icons_mici/setup/green_info.png", 64, 64))
    self._trust_btn.set_click_callback(self._on_trust)
    self._trust_btn.set_visible(lambda: _pending_trust(_live_state()) is not None)

    self._help = _SmallGreyCard("how to set up", HELP_TEXT)

    self._networks_page = NetworksPage()
    self._key_page = KeyPage()
    self._destination: str | None = None

    self._scroller.add_widgets([
      self._status,
      self._enabled_toggle,
      self._qcamera_toggle,
      self._video_toggle,
      self._delete_toggle,
      self._destination_btn,
      self._networks_btn,
      self._key_btn,
      self._test_btn,
      self._cell_btn,
      self._trust_btn,
      self._help,
    ])

  def show_event(self):
    super().show_event()
    self._enabled_toggle.refresh()
    self._qcamera_toggle.refresh()
    self._video_toggle.refresh()
    self._delete_toggle.refresh()
    try:
      dest = ui_state.params.get(DESTINATION_PARAM)
    except Exception:
      dest = None
    self._destination = dest if isinstance(dest, str) and dest else None
    self._destination_btn.set_value(_destination_value(self._destination))

  def _update_state(self):
    super()._update_state()
    self._test_btn.poll()
    self._cell_btn.poll()
    now = _wall()
    state = _state()
    line1, line2 = status_text.page_lines(state, now)
    self._status.set_if_changed(line1, line2)
    self._status.set_enabled(not status_text.is_stale(state, now))   # greyed title when the daemon is not running

    live = None if status_text.is_stale(state, now) else state
    networks = live.get("networks") if live is not None else None
    allowed = networks.get("allowed") if isinstance(networks, dict) else None
    value = f"{allowed} allowed" if isinstance(allowed, int) else "choose"
    if value != self._networks_btn.value:
      self._networks_btn.set_value(value)
    fp = status_text.short_fingerprint(live.get("key_fingerprint") if live is not None else None)
    if fp != self._key_btn.value:
      self._key_btn.set_value(fp)

  # ---- callbacks (the only places that write params) ----

  def _on_destination(self):
    gui_app.push_widget(BigInputDialog("user@host:/path", self._destination or "", minimum_length=0,
                                       confirm_callback=self._on_destination_saved, auto_return_to_letters="@:/.",
                                       text_validator=lambda t: t == "" or rules.destination_valid(t)))

  def _on_destination_saved(self, text: str):
    text = text.strip()
    if text == "":
      ui_state.params.remove(DESTINATION_PARAM)
      self._destination = None
    else:
      ui_state.params.put(DESTINATION_PARAM, text)
      self._destination = text
      ui_state.params.put(REQUEST_PARAM, rules.REQUEST_TEST)   # a new destination is tested at once
      self._test_btn.mark_sent()
    self._destination_btn.set_value(_destination_value(self._destination))

  def _on_networks(self):
    gui_app.push_widget(self._networks_page)

  def _on_key(self):
    gui_app.push_widget(self._key_page)

  def _on_trust(self):
    trust = _pending_trust(_live_state())
    if trust is not None:
      self.open_trust(trust)

  def mark_test_sent(self):
    self._test_btn.mark_sent()

  def open_trust(self, trust: dict):
    state = _state()
    host = state.get("host") if isinstance(state, dict) else None
    gui_app.push_widget(TrustPage(self, trust["fingerprint"], host))


class _NetworkButton(BigButton):
  """One saved Wi-Fi: tap to allow or disallow; a check mark left of the value when allowed (esim_ui.py's pattern)."""

  def __init__(self, ssid: str, allowed: bool, current: bool, on_toggle):
    super().__init__(ssid, "", scroll=True)
    self.ssid = ssid
    self._current = current
    self._check_txt = _texture("icons_mici/setup/driver_monitoring/dm_check.png", 32, 32)
    self.allowed = allowed
    self._refresh_value()
    self.set_click_callback(lambda: on_toggle(self))

  def set_allowed(self, allowed: bool):
    self.allowed = allowed
    self._refresh_value()

  def _refresh_value(self):
    value = "allowed" if self.allowed else "not allowed"
    self.set_value(f"{value}, current" if self._current else value)

  def _draw_subtitle(self, rect: rl.Rectangle):
    if not self.allowed:
      super()._draw_subtitle(rect)
      return
    h = self._sub_label.get_content_height(int(rect.width))
    check_y = rect.y + rect.height - h + (h - self._check_txt.height) / 2
    rl.draw_texture_ex(self._check_txt, rl.Vector2(rect.x, check_y), 0.0, 1.0, rl.WHITE)
    shift = self._check_txt.width + 14
    self._sub_label.render(rl.Rectangle(rect.x + shift, rect.y, rect.width - shift, rect.height))


class NetworksPage(NavScroller):
  """Every Wi-Fi the device knows (saved_networks.json, written by the daemon every 60 s), the allowed ones
  (networks.json) and the current one (current_network.json), read when the page opens. A tap rewrites networks.json."""

  def __init__(self):
    super().__init__()
    self._files = archiver.ArchiveFiles()
    self._allowed: set[str] = set()

  def show_event(self):
    saved = archiver.read_saved_networks(self._files.saved_networks)
    self._allowed = set(archiver.read_allowed_networks(self._files.networks))
    current = archiver.read_current_network(self._files.current_network)
    names = sorted(set(saved) | self._allowed | ({current} if current else set()), key=str.lower)
    items = [_NetworkButton(ssid, ssid in self._allowed, ssid == current, self._on_toggle) for ssid in names]
    if not items:
      items = [_SmallGreyCard("no saved Wi-Fi yet", "join one under Network;\nthis list refreshes\nonce a minute")]
    self._scroller._items.clear()
    self._scroller.add_widgets(items)
    super().show_event()

  def _on_toggle(self, btn: _NetworkButton):
    allowed = set(self._allowed)
    if btn.allowed:
      allowed.discard(btn.ssid)
    else:
      allowed.add(btn.ssid)
    try:
      self._files.ensure_dir()
      archiver.write_allowed_networks(self._files.networks, allowed)
    except OSError:
      gui_app.push_widget(BigDialog("", "could not save the network list"))
      return
    self._allowed = allowed
    btn.set_allowed(btn.ssid in allowed)


class _KeyQR(Widget):
  """The public key line as a QR code (QR is built for one fixed string, so a new line builds a new QR)."""

  SIZE = 170

  def __init__(self):
    super().__init__()
    self._line: str | None = None
    self._qr: QR | None = None
    self.set_rect(rl.Rectangle(0, 0, self.SIZE, self.SIZE))
    self.set_visible(lambda: self._qr is not None)

  def set_line(self, line: str | None) -> None:
    if line != self._line:
      self._line = line
      self._qr = QR(line, self.SIZE) if line else None

  def _render(self, rect: rl.Rectangle):
    if self._qr is not None:
      self._qr.render(rect)


class KeyPage(NavScroller):
  """The device's public key as a QR code and as text (the two practical copy paths), its fingerprint, and the red slides
  that replace the key or forget the trusted server key. The key itself is made by the daemon (ssh-keygen), never here."""

  def __init__(self):
    super().__init__()
    self._files = archiver.ArchiveFiles()
    self._shown_fp: str | None = None
    self._qr = _KeyQR()
    self._text_card = _SmallGreyCard("", "")
    self._fp_card = _SmallGreyCard("fingerprint", "")
    self._fp_card.set_visible(lambda: self._shown_fp is not None)
    self._replace_btn = BigButton("replace key", "", _texture("icons_mici/settings/device/reboot.png", 64, 70))
    self._replace_btn.set_click_callback(self._on_replace)
    self._forget_btn = BigButton("forget server key", "", _texture("icons_mici/settings/network/new/trash.png", 54, 64))
    self._forget_btn.set_click_callback(self._on_forget)
    self._forget_btn.set_visible(lambda: bool((_live_state() or {}).get("host_fingerprint")))
    self._scroller.add_widgets([self._qr, self._text_card, self._fp_card, self._replace_btn, self._forget_btn])

  def show_event(self):
    line = archiver.read_public_key(self._files.pub)
    if line is None:
      try:
        param = ui_state.params.get(PUBLIC_KEY_PARAM)
      except Exception:
        param = None
      line = param.strip() if isinstance(param, str) and param.strip().startswith("ssh-ed25519 ") else None
    self._qr.set_line(line)
    self._shown_fp = rules.fingerprint_of_key_line(line) if line else None
    if line:
      self._text_card.set_if_changed("", "\n".join(status_text.wrap_key_line(line, 4)))
      self._fp_card.set_if_changed("fingerprint", "\n".join(status_text.wrap_key_line(self._shown_fp or "", 2)))
    else:
      self._text_card.set_if_changed("no device key yet", "the watcher makes one\nat its first start")
    super().show_event()

  def _update_state(self):
    super()._update_state()
    live = _live_state()
    fp = live.get("key_fingerprint") if live is not None else None
    stale_key = bool(fp) and self._shown_fp is not None and fp != self._shown_fp
    value = "new key made:\nreopen this page" if stale_key else ""
    if value != self._replace_btn.value:
      self._replace_btn.set_value(value)

  def _on_replace(self):
    gui_app.push_widget(BigConfirmationDialog("slide to replace key", _texture("icons_mici/settings/device/reboot.png", 64, 70),
                                              confirm_callback=self._on_replace_confirmed, red=True))

  def _on_replace_confirmed(self):
    ui_state.params.put(REQUEST_PARAM, rules.REQUEST_KEYGEN)

  def _on_forget(self):
    gui_app.push_widget(BigConfirmationDialog("slide to forget server", _texture("icons_mici/settings/network/new/trash.png", 54, 64),
                                              confirm_callback=self._on_forget_confirmed, red=True))

  def _on_forget_confirmed(self):
    ui_state.params.put(REQUEST_PARAM, rules.REQUEST_FORGET_HOST)


class TrustPage(NavScroller):
  """First contact: the server's ed25519 key fingerprint (from the daemon's keyscan) to compare with `ssh-keygen -lf` on the
  server, and the slide that trusts exactly that fingerprint (the daemon writes known_hosts only if it matches pending_trust)."""

  def __init__(self, page: LogArchivePage, fingerprint: str, host: str | None):
    super().__init__()
    self._page = page
    self._fingerprint = fingerprint
    info = _SmallGreyCard(f"server {host}" if host else "server key", "compare with\nssh-keygen -lf\non the server")
    fp_card = _SmallGreyCard("fingerprint", "\n".join(status_text.wrap_key_line(fingerprint, 2)))
    trust_btn = BigButton("trust this server", "", _texture("icons_mici/setup/green_info.png", 64, 64))
    trust_btn.set_click_callback(self._on_trust)
    self._scroller.add_widgets([info, fp_card, trust_btn])

  def _on_trust(self):
    gui_app.push_widget(BigConfirmationDialog("slide to trust server", _texture("icons_mici/setup/green_info.png", 64, 64),
                                              confirm_callback=self._on_trust_confirmed))

  def _on_trust_confirmed(self):
    ui_state.params.put(REQUEST_PARAM, f"{rules.REQUEST_TRUST}:{self._fingerprint}")
    self._page.mark_test_sent()   # the test button spins until the daemon answers the trust (it probes again at once)
    gui_app.pop_widgets_to(self._page)
