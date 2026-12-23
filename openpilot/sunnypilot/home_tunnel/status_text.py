"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(home-tunnel): every text of the home tunnel UI and the rules for what each screen shows. Pure (no raylib), so
the gate tests it; page_mici.py, home_pill_mici.py and the HUD's status drum
(selfdrive/ui/sunnypilot/mici/onroad/status_drum.py) only read ui_state.home_tunnel_state and draw.

Home screen (parked): a "tunnel" pill in the status bar, next to the network icon, whenever the switch is on (owner's call:
the status belongs there all the time). Green connected, white breathing while connecting, amber with a bang when the
connection works but home does not answer, dim on a trusted Wi-Fi (off by design), dim with a bang when the device files
are missing, red with a bang when the guard is not in place.

Driving screen: something only for a bad state (owner's call: a constant "all fine" mark is noise there):
  amber "tunnel" item in the status drum   the tunnel has been down for ICON_AFTER_S while the manager's direct check says
                                           the connection itself works: home is not answering
  nothing                                  connected, switch off, trusted Wi-Fi, not set up, any gap shorter than
                                           ICON_AFTER_S, and no service (a dead zone passes by itself)
The settings row always shows the status.

A state the manager stopped renewing (rules.STATE_STALE_S on the monotonic clock both sides read) counts as no state.
"""
from openpilot.sunnypilot.home_tunnel import rules

ROW_TITLE = "home tunnel"
ROW_DESCRIPTION = " ".join([
  "All of the device's internet traffic goes through your home gateway whenever it is not on a trusted Wi-Fi network.",
  "If the tunnel cannot connect there is no internet until it can: turn this off to go direct.",
  "Needs the tunnel files on the device. Default off.",
])

ICON_HOME_DOWN = "home_down"
ICON_AFTER_S = 30.0

# the drum item: a word badge with one line under it, in the amber the temps and the startup rail already use
BADGE_WORD = "tunnel"
BADGE_LINE = "home down"
AMBER = (255, 175, 3)
BADGE_INK = (20, 20, 20)

# the home screen's pill, in the eGPU pill's look (startup_phases.HOME_BADGE_STYLE): (fill rgb, fill alpha, text rgb,
# breathe, bang). The two dim ones use the archive pill's quiet fill.
HOME_PILL_TEXT = "tunnel"
PILL_CONNECTED, PILL_CONNECTING, PILL_HOME_DOWN = "connected", "connecting", "home_down"
PILL_IDLE, PILL_NOT_SET_UP, PILL_FAULT = "idle", "not_set_up", "fault"
HOME_PILL_STYLE: dict[str, tuple[tuple[int, int, int], int, tuple[int, int, int], bool, bool]] = {
  PILL_CONNECTED: ((0, 255, 38), 255, (20, 20, 20), False, False),
  PILL_CONNECTING: ((255, 255, 255), 255, (20, 20, 20), True, False),
  PILL_HOME_DOWN: (AMBER, 255, (20, 20, 20), False, True),
  PILL_IDLE: ((255, 255, 255), 38, (255, 255, 255), False, False),
  PILL_NOT_SET_UP: ((255, 255, 255), 38, (255, 255, 255), False, True),
  PILL_FAULT: ((228, 42, 42), 255, (255, 255, 255), False, True),
}


def _state_name(state, now_s: float | None = None) -> str | None:
  """The manager's state name, or None for no state, a malformed one, or (with a clock) one it stopped renewing."""
  if not isinstance(state, dict):
    return None
  if now_s is not None:
    stamp = state.get("t")
    if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not -1.0 <= now_s - stamp <= rules.STATE_STALE_S:
      return None
  name = state.get("state")
  return name if isinstance(name, str) else None


def _internet_works(state) -> bool:
  return isinstance(state, dict) and state.get("internet") is True


def row_value(state, now_s: float | None = None) -> str:
  """The settings row's short status, for a switch that is on."""
  name = _state_name(state, now_s)
  if name == rules.CONNECTED:
    return "connected"
  if name == rules.TRYING:
    return "home down" if _internet_works(state) else "connecting"
  if name == rules.LOCAL:
    return "trusted Wi-Fi"
  if name == rules.NOT_SET_UP:
    return "not set up"
  if name == rules.FAULT:
    return "error"
  return "off" if name == rules.OFF else "no status"


def home_pill(state, now_s: float) -> str | None:
  """Which pill the home screen shows (a HOME_PILL_STYLE key), or None: switch off, or the manager is not reporting."""
  name = _state_name(state, now_s)
  if name == rules.TRYING:
    return PILL_HOME_DOWN if _internet_works(state) else PILL_CONNECTING
  return {rules.CONNECTED: PILL_CONNECTED, rules.LOCAL: PILL_IDLE, rules.NOT_SET_UP: PILL_NOT_SET_UP,
          rules.FAULT: PILL_FAULT}.get(name)


class IconTracker:
  """Turns the manager's state into what the driving screen draws. Every doubt shows less: an unknown, missing or stale
  state draws nothing, and "trying" draws only once it has lasted ICON_AFTER_S on the caller's monotonic clock and only
  while the manager's direct check says the connection works (anything but True, a missing answer included, draws nothing)."""

  def __init__(self):
    self._since: float | None = None

  def update(self, state, now_s: float) -> str | None:
    if _state_name(state, now_s) != rules.TRYING:
      self._since = None
      return None
    if self._since is None:
      self._since = now_s
    return ICON_HOME_DOWN if now_s - self._since >= ICON_AFTER_S and _internet_works(state) else None
