"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(car-router): decisions, texts and commands for a small Wi-Fi router that lives in the car. No I/O but load(), read() and write().

The device and the dash cam are both on the router's Wi-Fi, all the time. The device cannot tell by itself where the router leads, and prefers
any Wi-Fi to its own mobile data. Here the router's way out counts as the LAST choice (AWAY_METRIC; the only one when the device has no mobile
data), until the device is at home: then a second, preferred way out over the router goes in (HOME_METRIC), and comes out again afterwards.
At home = the router says that it is on the home Wi-Fi (PLACE_PORT, PLACE_PATH) AND a server at home answers through it. The server alone does
not say so: the router has a tunnel home, through which it answers from everywhere, over the modem's mobile data. No word from the router, an
old one or any other word: not at home.
What follows from it: the network type, the archive, which by itself sends only at home (on_the_road), and the device's own home tunnel, if it
is switched on (it stays down at home, as on a trusted Wi-Fi, and only then: the router's name alone is never trusted).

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
FORCE_PATH = os.path.join("/tmp" if sys.platform == "darwin" else "/dev/shm", "log_archive_force")   # HL-FEAT(force-upload)
WIFI_IFACE = "wlan0"
MOBILE_METRIC = 1000          # what mobile data has on this device; Wi-Fi has 600 unless its entry says otherwise
AWAY_METRIC = 1500
HOME_METRIC = 500
MARK = 51820                  # the home tunnel's mark (home_tunnel/rules.py): only marked packets may go past the tunnel
PLACE_PORT, PLACE_PATH = 8077, "/place"   # the router writes "home" or "away" there every 5 s (its own small program)
SAID_AWAY = 3
PLACE_OLD_S = 30              # by the router's own clock: then that program no longer runs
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


def write_forced(now: float | None, path: str = FORCE_PATH) -> None:
  """HL-FEAT(force-upload): the log archive says so again every second while a forced upload is on; None: it is over"""
  try:
    if now is None:
      os.unlink(path)
    else:
      with open(path + ".tmp", "w") as f:
        f.write(str(now))
      os.replace(path + ".tmp", path)
  except OSError:
    pass


def forced(now: float, path: str = FORCE_PATH) -> bool:
  """an old word, or one that cannot be read, is none"""
  try:
    with open(path) as f:
      return -STATE_AHEAD_S <= now - float(f.read(64)) <= STATE_STALE_S
  except (OSError, ValueError):
    return False


def usable(path: str = CONF_PATH) -> Router | None:
  """as load(), but a folder without a file that names the router is an error: the owner has such a router, and it cannot be told which Wi-Fi it is"""
  router = load(path)
  if router is None and os.path.isdir(os.path.dirname(path)):
    raise ValueError("the car router's file is missing or names no Wi-Fi")
  return router


def on_the_road(ssid: str | None, router: Router | None, state, now: float) -> bool:
  """on the car's router (by the owner's file, or by what its program wrote last, should the file be unreadable) and not known to be at home"""
  if not ssid:
    return False
  names = {router.ssid if router is not None else None, state.get("ssid") if isinstance(state, dict) else None}
  return ssid in names and ssid not in home_names(state, now)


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


# -- at home? ---------------------------------------------------------------------------------------------------------------------------
# Runs as root: only root may tie a connection to the Wi-Fi and mark it past the home tunnel. First the router's own word, which has to be "home"
# and fresh (a fresh "away" ends with SAID_AWAY: that is an answer, not a miss); only then the server: its address is read from the file, and it
# has to greet as an ssh server does. Nothing is sent to it.
_CHECK = """
import email.utils, ipaddress, socket, sys
def tied(to):
  s = socket.socket()
  s.settimeout(3)
  s.setsockopt(socket.SOL_SOCKET, 25, sys.argv[2].encode() + b"\\0")
  s.setsockopt(socket.SOL_SOCKET, 36, int(sys.argv[3]))
  s.connect(to)
  return s
s, page = tied((sys.argv[4], int(sys.argv[5]))), b""
s.sendall(f"GET {sys.argv[6]} HTTP/1.0\\r\\nHost: {sys.argv[4]}\\r\\n\\r\\n".encode())
while len(page) < 4096 and (more := s.recv(4096)):
  page += more
head, _, word = page.decode("ascii").partition("\\r\\n\\r\\n")
first, *rest = head.split("\\r\\n")
said = dict((a.strip().lower(), b.strip()) for a, _, b in (x.partition(":") for x in rest))
when = [email.utils.parsedate_to_datetime(said[x]) for x in ("date", "last-modified")]
if first.split()[1] != "200" or abs((when[0] - when[1]).total_seconds()) > int(sys.argv[7]):
  sys.exit(1)
if word.strip() != "home":
  sys.exit(AWAY if word.strip() == "away" else 1)
got = dict((a.strip(), b.strip()) for a, s, b in (x.partition("=") for x in open(sys.argv[1], encoding="utf-8").read(4096).splitlines()) if s)
host, _, port = got["home"].partition(":")
assert ipaddress.IPv4Address(host.strip()).is_private
sys.exit(0 if tied((host.strip(), int(port.strip() or 22))).recv(4) == b"SSH-" else 1)
""".replace("AWAY", str(SAID_AWAY))


def check_command(gateway: str, conf_path: str = CONF_PATH, python: str = sys.executable) -> list[str]:
  return [python, "-I", "-S", "-c", _CHECK, conf_path, WIFI_IFACE, str(MARK), gateway, str(PLACE_PORT), PLACE_PATH, str(PLACE_OLD_S)]
