"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(car-router): decisions, texts and commands for a small Wi-Fi router that lives in the car. No I/O but load(), read() and write().

The device and the dash cam are both on the router's Wi-Fi, all the time. The router has no mobile data: it leads to the internet only at
home, where it joins the home Wi-Fi. The device cannot tell by itself, and prefers any Wi-Fi to its own mobile data, so on the road it would
be without internet. Here the router's way out counts as the LAST choice (AWAY_METRIC), until a server at home answers through it: then a
second, preferred way out over the router goes in (HOME_METRIC), and comes out again when home no longer answers.
Whatever else follows the device's way out follows by itself: the network type, the archive, the home tunnel (which stays off while home
answers through the router, as on a trusted Wi-Fi, and only then: the router's name alone is never trusted).

The network's name and the addresses are the owner's and are in no source file: CONF_PATH on the device, one "name = value" a line:
  ssid = the router's Wi-Fi name
  dash_cam = the dash cam's address there
  home = address:port of an ssh server at home
"""
import ipaddress
import itertools
import json
import os
import sys
from dataclasses import dataclass

CONF_PATH = os.environ.get("CAR_ROUTER_CONF", "/data/car_router/car_router.conf")
STATE_PATH = os.path.join("/tmp" if sys.platform == "darwin" else "/dev/shm", "car_router_state.json")
WIFI_IFACE = "wlan0"
MOBILE_METRIC = 1000          # what mobile data has on this device; Wi-Fi has 600 unless its entry says otherwise
AWAY_METRIC = 1500
HOME_METRIC = 500
MARK = 51820                  # the home tunnel's mark (home_tunnel/rules.py): only marked packets may go past the tunnel
TICK_S = 5.0
CHECK_S = 10.0                # between two looks for home
CHECK_SLOW_S = 30.0           # after SLOW_AFTER looks without an answer: on the road
SLOW_AFTER = 6
LOST_AFTER = 2                # looks without an answer until home counts as gone
RELEASE_S = 8.0               # home is said to be gone this long before the way out goes: the home tunnel (it looks every 5 s) is back first
RETRY_S = 30.0
STATE_STALE_S = 20.0
STATE_AHEAD_S = 1.0           # a reader may have looked at its clock just before the state was written


@dataclass(frozen=True)
class Router:
  ssid: str
  dash_cam: str | None = None
  home: tuple[str, int] | None = None


def private_v4(text: str) -> str | None:
  try:
    a = ipaddress.IPv4Address(text)
  except ValueError:
    return None
  return str(a) if a.is_private and not (a.is_loopback or a.is_link_local or a.is_unspecified) else None


def parse(text: str) -> Router | None:
  """None without a network name. An address that is not a private IPv4 one is as good as none."""
  got = {}
  for line in text.splitlines():
    name, sep, value = line.partition("=")
    if sep and not line.lstrip().startswith("#"):
      got[name.strip()] = value.strip()
  if not got.get("ssid"):
    return None
  host, _, port = got.get("home", "").partition(":")
  address = private_v4(host.strip())
  port = port.strip() or "22"
  home = (address, int(port)) if address and port.isascii() and port.isdigit() and 0 < int(port) < 65536 else None
  return Router(got["ssid"], private_v4(got.get("dash_cam", "")), home)


def load(path: str = CONF_PATH) -> Router | None:
  try:
    with open(path, encoding="utf-8") as f:
      return parse(f.read(4096))
  except (OSError, ValueError):
    return None


# -- what the other programs read ------------------------------------------------------------------------------------------------------
def write(ssid: str | None, home: bool, now: float, path: str = STATE_PATH) -> None:
  try:
    with open(path + ".tmp", "w") as f:
      json.dump({"ssid": ssid, "home": home, "t": now}, f)
    os.replace(path + ".tmp", path)
  except OSError:
    pass


def read(path: str = STATE_PATH) -> dict | None:
  try:
    with open(path) as f:
      d = json.load(f)
  except (OSError, ValueError):
    return None
  return d if isinstance(d, dict) else None


def home_names(state, now: float) -> frozenset[str]:
  """the router's Wi-Fi name while home answers through it, else nothing. An old state says nothing"""
  if not isinstance(state, dict) or state.get("home") is not True:
    return frozenset()
  t, ssid = state.get("t"), state.get("ssid")
  if isinstance(t, bool) or not isinstance(t, (int, float)) or not -STATE_AHEAD_S <= now - t <= STATE_STALE_S or not isinstance(ssid, str) or not ssid:
    return frozenset()
  return frozenset((ssid,))


# -- ways out --------------------------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class WayOut:
  gateway: str
  dev: str
  metric: int


def ways_out(output: str) -> list[WayOut]:
  """`ip -4 route show default`; one without a gateway is left out"""
  out = []
  for line in output.splitlines():
    w = line.split()
    after = {a: b for a, b in itertools.pairwise(w) if a in ("via", "dev", "metric")}
    if w[:1] == ["default"] and "via" in after and "dev" in after and after.get("metric", "0").isdigit():
      out.append(WayOut(after["via"], after["dev"], int(after.get("metric", "0"))))
  return out


def router_way(ways: list[WayOut]) -> WayOut | None:
  """NetworkManager's own way out over the Wi-Fi (not ours)"""
  return next((w for w in ways if w.dev == WIFI_IFACE and w.metric != HOME_METRIC), None)


def ours(ways: list[WayOut]) -> WayOut | None:
  return next((w for w in ways if w.dev == WIFI_IFACE and w.metric == HOME_METRIC), None)


def show_command() -> list[str]:
  return ["ip", "-4", "route", "show", "default"]


def prefer_command(gateway: str) -> list[str]:
  return ["ip", "-4", "route", "replace", "default", "via", gateway, "dev", WIFI_IFACE, "metric", str(HOME_METRIC)]


def release_command() -> list[str]:
  return ["ip", "-4", "route", "del", "default", "dev", WIFI_IFACE, "metric", str(HOME_METRIC)]


# -- the saved Wi-Fi entry --------------------------------------------------------------------------------------------------------------
def active_command() -> list[str]:
  return ["nmcli", "-t", "-f", "UUID,DEVICE", "connection", "show", "--active"]


def active_entry(output: str) -> str | None:
  for line in output.splitlines():
    uuid, _, dev = line.partition(":")
    if dev == WIFI_IFACE and uuid:
      return uuid
  return None


def last_choice_command(uuid: str) -> list[str]:
  """kept with the entry: from the next join on it is the last choice from the first moment"""
  return ["nmcli", "connection", "modify", "uuid", uuid, "ipv4.route-metric", str(AWAY_METRIC)]


def reapply_command() -> list[str]:
  """and for the join there is now, without leaving the network"""
  return ["nmcli", "device", "reapply", WIFI_IFACE]


# -- does home answer? ------------------------------------------------------------------------------------------------------------------
# Runs as root: only root may tie a connection to the Wi-Fi and mark it past the home tunnel. It reads the address from the file, connects,
# and wants an ssh server's greeting. Nothing is sent.
_CHECK = """
import ipaddress, socket, sys
got = dict((a.strip(), b.strip()) for a, s, b in (x.partition("=") for x in open(sys.argv[1], encoding="utf-8").read(4096).splitlines()) if s)
host, _, port = got["home"].partition(":")
assert ipaddress.IPv4Address(host.strip()).is_private
s = socket.socket()
s.settimeout(3)
s.setsockopt(socket.SOL_SOCKET, 25, sys.argv[2].encode() + b"\\0")
s.setsockopt(socket.SOL_SOCKET, 36, int(sys.argv[3]))
s.connect((host.strip(), int(port.strip() or 22)))
sys.exit(0 if s.recv(4) == b"SSH-" else 1)
"""


def check_command(conf_path: str = CONF_PATH, python: str = sys.executable) -> list[str]:
  return [python, "-I", "-S", "-c", _CHECK, conf_path, WIFI_IFACE, str(MARK)]
