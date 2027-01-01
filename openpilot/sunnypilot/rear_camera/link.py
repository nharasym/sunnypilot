"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.


HL-FEAT(rear-camera): the Wi-Fi side. The dash cam makes its own network; the device joins it only while driving and leaves it in Park,
because it can be on one network at a time and the archive uploads in Park. The network is saved once by hand on the device's
Wi-Fi page (a name that starts with VIOFO or has RearCam in it); here its saved entry is set to
- never join by itself (only this program joins it),
- never carry internet traffic or name lookups: the dash cam has no internet, everything else stays on mobile data.

No call waits for the network: joining is started, then asked about, so Park and the end of the program are heard within a second or two.
"""
import re
import subprocess
from collections.abc import Callable

from openpilot.sunnypilot.car_router.rules import Router
from openpilot.sunnypilot.rear_camera.live_view import HOST

NAMES = re.compile(r"^VIOFO|REAR[-_]?CAM", re.I)     # the dash cam's own name for its network, or a chosen one that says what it is
CALL_S = 4                      # the longest a single nmcli may take
ASK_S = 1.0                     # between two looks while joining
JOIN_S = 20.0                   # from the start of joining to giving up
RETRY_S = (5.0, 10.0, 20.0, 40.0)
AGAIN_S = 3.0                   # between two tries to leave
TIDY_S = 30.0                   # in Park: how often the saved entry and the present network are looked at
PARK_LOOK_S = 10.0              # in Park: between two looks for the dash cam by way of the car's router
SETTINGS = (("connection.autoconnect", "no"), ("ipv4.never-default", "yes"), ("ipv4.ignore-auto-dns", "yes"))
SSID = "802-11-wireless.ssid"
NOT_ACTIVE = 10                 # nmcli: no such active connection
RUN_FAILED = -1

Runner = Callable[[list[str]], tuple[int, str]]


def run(argv: list[str], front: tuple[str, ...] = ("sudo", "-n", "timeout", "-k", "1", str(CALL_S), "nmcli")) -> tuple[int, str]:
  """as root (saved networks belong to it). A root child takes no signal from us, so it is never killed here: it has an end of its own.
  An interrupt while waiting goes straight through (subprocess.run would try to kill the child and lose the interrupt on the way)."""
  try:
    p = subprocess.Popen([*front, *argv], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
  except OSError:
    return RUN_FAILED, ""
  try:
    out, _ = p.communicate(timeout=CALL_S + 3)
    return p.returncode, out
  except (OSError, ValueError, subprocess.SubprocessError):
    return RUN_FAILED, ""


def split_terse(line: str) -> list[str]:
  """one line of nmcli -t: fields parted by ':', a ':' inside one written '\\:'"""
  return [re.sub(r"\\(.)", r"\1", f) for f in re.split(r"(?<!\\):", line)]


def pick(output: str) -> str | None:
  """the dash cam's entry in `nmcli -t -f NAME,TYPE connection show`: an entry's name ends in the network's name"""
  for line in output.splitlines():
    f = split_terse(line)
    if len(f) == 2 and "wireless" in f[1] and NAMES.search(f[0].split(" ")[-1]):
      return f[0]
  return None


class Link:
  stays = False                         # can it be read in Park as well? Not on its own network: that one is left there

  def __init__(self, runner: Runner = run):
    self._run = runner
    self._profile: str | None = None
    self._maybe_on = True               # not known to be off it: an earlier run of this program may have left the device there
    self._joined = False
    self._joining: float | None = None  # since when
    self._fails, self._next, self._tidy, self._again = 0, 0.0, 0.0, 0.0
    self.saved: bool | None = None      # is there a dash cam network at all; None = could not be asked

  def up(self, now: float) -> bool:
    """joined? Each call does one short thing at most."""
    if self._joined or now < self._next:
      return self._joined
    if self._joining is None:
      ssid = self._prepare()
      if ssid is None or not self._in_sight(ssid):
        return self._failed(now)
      self._maybe_on, self._joining = True, now    # before the call: it may work although it is cut short
      if self._run(["--wait", "0", "connection", "up", "id", self._profile or ""])[0] != 0:
        return self._failed(now)
      self._next = now + ASK_S
      return False
    if self._on():
      self._joined, self._joining, self._fails = True, None, 0
      return True
    self._next = now + ASK_S
    if now - self._joining > JOIN_S:
      self.leave()
      return self._failed(now)
    return False

  def up_in_park(self, now: float) -> bool:
    """HL-FEAT(rear-in-park): is it there without joining anything?"""
    return False

  @property
  def joining(self) -> bool:
    return self._joining is not None

  def lost(self, now: float) -> None:
    """the dash cam does not answer: leave and join again"""
    self.leave()
    self._joined, self._joining = False, None
    self._next = max(self._next, now + RETRY_S[0])

  def down(self, now: float) -> bool:
    """off the dash cam's network? Asked again until it is; NetworkManager then joins home by itself."""
    self._joined, self._joining, self._fails, self._next = False, None, 0, 0.0
    if self._maybe_on and now >= self._again:
      self.leave()
      self._again = now + AGAIN_S
    elif not self._maybe_on and now >= self._tidy:             # what was saved or joined by hand in the meantime
      self._tidy = now + TIDY_S
      self._prepare()                   # whether or not its entry could be put right: it has to go
      if self._profile is not None and self._on():
        self._maybe_on, self._again = True, now
        self.leave()
    return not self._maybe_on

  def leave(self) -> None:
    if self._profile is None and self._find() is None:
      if self.saved is False:
        self._maybe_on = False          # there is no such network to be on
      return
    if self._run(["--wait", "2", "connection", "down", "id", self._profile or ""])[0] in (0, NOT_ACTIVE):
      self._maybe_on = False

  # -- nmcli -----------------------------------------------------------------------------------------------------------------------

  def _failed(self, now: float) -> bool:
    self._joining = None
    self._next = now + RETRY_S[min(self._fails, len(RETRY_S) - 1)]
    self._fails += 1
    return False

  def _on(self) -> bool:
    code, out = self._run(["-t", "-f", "NAME,STATE", "connection", "show", "--active"])
    return code == 0 and any(split_terse(x) == [self._profile, "activated"] for x in out.splitlines())

  def _find(self) -> str | None:
    code, out = self._run(["-t", "-f", "NAME,TYPE", "connection", "show"])
    self._profile = pick(out) if code == 0 else None
    self.saved = None if code != 0 else self._profile is not None
    return self._profile

  def _prepare(self) -> str | None:
    """the network's name once its saved entry is as it has to be; never joined otherwise: with a default route the device would take
    the dash cam for the internet. Looked at before every join, as it can be saved anew at any time."""
    name = self._find()
    if name is None:
      return None
    code, out = self._run(["-g", ",".join([SSID, *(k for k, _ in SETTINGS)]), "connection", "show", "id", name])
    got = [re.sub(r"\\(.)", r"\1", v) for v in out.splitlines()]
    if code != 0 or len(got) != 1 + len(SETTINGS):
      return None
    if got[1:] != [v for _, v in SETTINGS] and self._run(["connection", "modify", "id", name, *(x for kv in SETTINGS for x in kv)])[0] != 0:
      return None
    return got[0]

  def _in_sight(self, ssid: str) -> bool:
    """trying a network that is not there would throw the device off the one it is on"""
    code, out = self._run(["-t", "-f", "SSID", "device", "wifi", "list", "--rescan", "no"])
    if code == 0 and ssid in (split_terse(x)[0] for x in out.splitlines()):
      return True
    self._run(["device", "wifi", "rescan"])
    return False


class RouterLink(Link):
  """HL-FEAT(car-router): the device and the dash cam are both on the car's router (car_router/rules.py), the device all the time: there is
  nothing to join, and the router is never left, in Park neither. Only when the dash cam does not answer there is its own network tried, if
  that is in sight: then the dash cam is not on the router. Without the owner's file this is Link.
  In Park (up_in_park) only the router counts, and nothing is ever joined."""

  def __init__(self, router: Callable[[], Router | None], runner: Runner = run):
    super().__init__(runner)
    self._router = router
    self._there = False                 # reading by way of the router
    self._own_first = False
    self._looks, self._own_at, self._own_tries = 0, 0.0, 0
    self._park_at = 0.0
    self.host = HOST                    # where the dash cam is on the way that up() found

  def up(self, now: float) -> bool:
    if self._there:
      return True
    if self._joined or self._joining is not None:       # on its own network, or on the way there
      return super().up(now)
    if now < self._next:
      return False
    router = self._router()
    if router is None or router.dash_cam is None:
      self.host = HOST
      return super().up(now)
    if not self._own_first and self._ssid_now() == router.ssid:
      self.host, self._there = router.dash_cam, True
      self._looks, self._own_at, self._own_tries = 0, 0.0, 0
      return True
    self._looks += 1
    if not self._own_first and now < self._own_at:
      self._next = now + self._pause()
      return False
    self._own_first = False
    self.host = HOST
    ssid = self._prepare()
    if ssid is not None and self._seen(ssid):
      return super().up(now)
    self.saved = None                   # its own network is not needed here: nothing to complain about
    self._own_at = now + RETRY_S[min(self._own_tries, len(RETRY_S) - 1)]
    self._own_tries += 1
    self._next = now + self._pause()
    return False

  @property
  def stays(self) -> bool:
    return self._there

  def up_in_park(self, now: float) -> bool:
    if self._there:
      return True
    if self._joined or self._joining is not None or self._maybe_on or now < self._park_at:   # first off the dash cam's own network (down)
      return False
    self._park_at = now + PARK_LOOK_S
    router = self._router()
    if router is None or router.dash_cam is None or self._ssid_now() != router.ssid:
      return False
    self.host, self._there = router.dash_cam, True
    return True

  def _pause(self) -> float:
    """the device joins the router by itself: looked for often at first, then less"""
    return 2 * ASK_S if self._looks <= 10 else RETRY_S[1]

  def lost(self, now: float) -> None:
    if not self._there:
      return super().lost(now)
    self._there, self._own_first = False, True
    self._run(["device", "wifi", "rescan"])
    self._next = now + RETRY_S[0]       # the list of networks takes a few seconds

  def down(self, now: float) -> bool:
    self._there = self._own_first = False
    self._looks, self._own_at, self._own_tries = 0, 0.0, 0
    return super().down(now)

  def _ssid_now(self) -> str | None:
    code, out = self._run(["-t", "-f", "ACTIVE,SSID", "device", "wifi", "list", "--rescan", "no"])
    rows = (split_terse(x) for x in out.splitlines()) if code == 0 else ()
    return next((r[1] for r in rows if len(r) == 2 and r[0] == "yes"), None)

  def _seen(self, ssid: str) -> bool:
    code, out = self._run(["-t", "-f", "SSID", "device", "wifi", "list", "--rescan", "no"])
    return code == 0 and ssid in (split_terse(x)[0] for x in out.splitlines())
