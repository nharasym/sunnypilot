"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(cell-check): how well the mobile data of the car's own modem works, for the drive log only. The modem hangs on the car's Wi-Fi router
(car_router/rules.py); the device's own mobile data is not looked at.

When it runs: the manager starts it only while driving (the car switched on, also in Park) with the CellCheck switch on. It then needs the
car's router and, to know the modem from a house's Wi-Fi behind the same router, the modem's address in the owner's file (probe.conf):
  modem = the modem's address
  password = its admin password     (optional: without it no signal, band or cell)
What it does, one thing at a time, by probe.py, over the router alone:
  every 5 s   does the internet answer, and how fast              (not at home)
  every 30 s  does the way out lead over the modem                (not at home)
  every 10 s  what the modem says of its signal                   (with the password)
  every 5 min how fast 1 MB goes up, when it leads over the modem (about 12 MB an hour, however often the car leaves and joins the router)
Nothing in the car reads `cellCheckSP`; no position is in it, and nothing about the car goes out.
"""
import json
import math
import queue
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from openpilot.sunnypilot.car_router import rules as car_router
from openpilot.sunnypilot.cell_check import probe
from openpilot.sunnypilot.home_tunnel.rules import MARK

SERVICE = "cellCheckSP"
VERSION = 1
CONF_PATH = "/data/cell_check/cell_check.conf"
NO_ROUTER, HOME, AWAY = range(3)                    # custom.capnp CellCheckSP.Place
UNKNOWN, MODEM, OTHER = range(3)                    # custom.capnp CellCheckSP.Way

TICK_S = 0.5
SEND_S = 5.0
LINE_EVERY, HOP_EVERY, SIGNAL_EVERY, UPLOAD_EVERY = 5.0, 30.0, 10.0, 300.0
UPLOAD_FIRST = 30.0                                 # this long after the modem's way out is first seen
WAY_OLD_S = 75.0                                    # two looks without an answer: the way is not known any more
SIGNAL_OLD_S = 30.0
LOGIN_AGAIN_S = 300.0                               # after a login: if the owner takes the modem's page, it is his for this long
SIGNAL_TRIES = 3                                    # refused logins until it is left alone for the drive
ANSWER_S = 75.0                                     # longer than any alarm in probe.py
START_AGAIN_S = 30.0
STARTS = 5                                          # in a row, without an answer in between
ENDED = "Ended"                                     # the error of a word that probe.py did not live to answer
NO_SERVICE = {"TimeoutError", "ConnectionResetError", "ConnectionAbortedError", "ConnectionRefusedError", "BrokenPipeError", "OSError", "RemoteDisconnected",
              "SSLEOFError", "SSLZeroReturnError", "IncompleteRead", ENDED}      # the line's fault. Any other kind says nothing about the line


@dataclass
class Seen:
  """what goes into the message"""
  place: int = NO_ROUTER
  way: int = UNKNOWN
  online: bool = False
  delay_ms: float = math.nan
  checks: int = 0
  misses: int = 0
  uploads: int = 0                                  # a new number = a new result below
  up_mbps: float = math.nan                         # 0 = it did not get through, NaN = that says nothing about the line
  up_error: str = ""
  watching: bool = False                            # probe.py is there to look
  up_s: float = math.nan
  signal: dict = field(default_factory=dict)


class CellCheck:
  """`ask(word)` hands a word to probe.py and says whether it could; `answers()` gives what came back since the last time"""

  def __init__(self, ask: Callable[[str], bool], answers: Callable[[], list[dict]], modem: str | None, password: bool,
               log: Callable[[str], None] = lambda text: None):
    self.ask, self.answers, self.modem, self.password, self.log = ask, answers, modem, password, log
    self.seen = Seen()
    self.due = {"line": 0.0, "hop": 0.0, "signal": 0.0, "upload": math.inf}
    self.waiting: str | None = None
    self.asked_at = self.way_at = self.signal_at = -math.inf
    self.upload_at = -math.inf
    self.refused = self.answered = 0
    self._logged_in = False

  def tick(self, now: float, place: int) -> bool:
    """True: something new to send"""
    new = place != self.seen.place
    if new:
      self._moved(place)
    for got in self.answers():
      self.answered += 1
      new = self._take(now, got) or new
    if self.seen.way != UNKNOWN and now - self.way_at > WAY_OLD_S:
      self._way(now, UNKNOWN)
      new = True
    if self.seen.signal and now - self.signal_at > SIGNAL_OLD_S:
      self.seen.signal, new = {}, True
    if self.waiting is None and place != NO_ROUTER:
      word = self._next(now)
      if word is not None and self.ask(word):
        self.waiting, self.asked_at = word, now
    return new

  def lost(self, now: float) -> None:
    """probe.py has ended. What it was asked counts as not answered, so it is not asked again at once; nothing is known until the next one looks"""
    if self.waiting is not None:
      self._take(now, {"word": self.waiting, "error": ENDED})
    s = self.seen
    s.way, s.online, s.delay_ms, s.signal = UNKNOWN, False, math.nan, {}
    self.due.update(line=0.0, hop=0.0)

  def stuck(self, now: float) -> bool:
    return self.waiting is not None and now - self.asked_at > ANSWER_S

  def _moved(self, place: int) -> None:
    s = self.seen
    s.place, s.way, s.online, s.delay_ms = place, UNKNOWN, False, math.nan
    self.due.update(line=0.0, hop=0.0, upload=math.inf)

  def _next(self, now: float) -> str | None:
    """what is due, the quick ones first"""
    words = ["line", "hop"] if self.seen.place == AWAY else []
    if self.password and self.modem and self.refused < SIGNAL_TRIES:
      words.append("signal")
    if self.seen.place == AWAY and self.seen.way == MODEM and self.seen.online:
      words.append("upload")
    return next((w for w in words if now >= self.due[w]), None)

  def _way(self, now: float, way: int) -> None:
    if way == MODEM and self.due["upload"] == math.inf:
      self.due["upload"] = max(now + UPLOAD_FIRST, self.upload_at + UPLOAD_EVERY)
    self.seen.way = way

  def _take(self, now: float, got: dict) -> bool:
    word, self.waiting = got.get("word"), None
    s, error = self.seen, got.get("error")
    if word == "signal":
      self.due[word] = now + SIGNAL_EVERY
      if error == "Refused":
        self.refused += 1
        self.due[word] = now + LOGIN_AGAIN_S
        self.log("cell_check: the modem does not take the password")
      elif error is None:
        if got.get("login") and self._logged_in:    # somebody else was the modem's admin in between: his turn, the next one later
          self.due[word] = now + LOGIN_AGAIN_S
        self._logged_in = True
        s.signal, self.signal_at, self.refused = got, now, 0
      return error is None
    if word == "upload" and error != probe.NOT_MODEM:
      self.upload_at = now
    if word in ("line", "hop", "upload") and s.place != AWAY:
      return False                                  # asked before the car came home or left the router
    if word == "line":
      self.due[word] = now + LINE_EVERY
      s.checks += 1
      s.online = error is None
      s.misses += error is not None
      s.delay_ms = float(got["ms"]) if s.online else math.nan
    elif word == "hop":
      self.due[word] = now + HOP_EVERY
      if error is None and got.get("hop") and self.modem:
        self.way_at = now
        self._way(now, MODEM if got["hop"] == self.modem else OTHER)
    elif word == "upload":
      if error == probe.NOT_MODEM:                  # the way out has changed since the last look: look again first
        self.due.update(upload=math.inf, hop=0.0)
        self._way(now, UNKNOWN)
        return True
      self.due[word] = now + UPLOAD_EVERY
      s.uploads, s.up_error = s.uploads + 1, error or ""
      if error is None:
        s.up_mbps, s.up_s = got["bytes"] * 8e-6 / max(got["s"], 1e-3), float(got["s"])
      else:
        s.up_mbps, s.up_s = 0.0 if error in NO_SERVICE else math.nan, math.nan
    else:
      return False
    return True


def place_of(state, now: float) -> int:
  """from what car_routerd writes down"""
  if not isinstance(state, dict) or not state.get("ssid"):
    return NO_ROUTER
  t = state.get("t")
  if isinstance(t, bool) or not isinstance(t, (int, float)) or not -car_router.STATE_AHEAD_S <= now - t <= car_router.STATE_STALE_S:
    return NO_ROUTER
  return HOME if state.get("home") is True else AWAY


def fill(m, s: Seen) -> None:
  m.version, m.place, m.way = VERSION, s.place, s.way
  m.online, m.delayMs, m.checks, m.misses = s.online, s.delay_ms, s.checks, s.misses
  m.uploads, m.upMbps, m.upSeconds, m.upError, m.watching = s.uploads, s.up_mbps, s.up_s, s.up_error[:40], s.watching
  g = s.signal
  m.signalKnown = bool(g)
  m.tech, m.operator = g.get("tech") or "", g.get("operator") or ""
  m.lteBands, m.nrBands = [[b for b in g.get(k) or [] if 0 < b < 1000][:8] for k in ("lte", "nr")]
  for name in ("bars", "rsrp", "rsrq", "sinr", "nrRsrp", "nrRsrq", "nrSinr", "temp"):
    value = g.get(name)
    setattr(m, name, math.nan if value is None else float(value))
  cell = g.get("cell")
  m.cell = cell if cell is not None and 0 <= cell < 2 ** 63 else 0


class Child:
  """probe.py as root. It cannot be signalled from here; it ends when its input is closed"""

  def __init__(self, argv: list[str]):
    import subprocess
    import threading
    self.got: queue.Queue[dict] = queue.Queue()
    self.p = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
    threading.Thread(target=self._read, daemon=True).start()

  def _read(self) -> None:
    for row in self.p.stdout:
      try:
        got = json.loads(row)
      except ValueError:
        continue
      if isinstance(got, dict):
        self.got.put(got)

  def ask(self, word: str) -> bool:
    try:
      self.p.stdin.write(word + "\n")
      self.p.stdin.flush()
    except (OSError, ValueError):
      return False
    return True

  def answers(self) -> list[dict]:
    out = []
    while not self.got.empty():
      out.append(self.got.get())
    return out

  def ended(self) -> bool:
    return self.p.poll() is not None

  def close(self) -> None:
    try:
      self.p.stdin.close()
    except OSError:
      pass


def child_command(conf_path: str = CONF_PATH) -> list[str]:
  import os.path
  import sys
  return ["sudo", "-n", sys.executable, "-I", "-S", os.path.abspath(probe.__file__), car_router.WIFI_IFACE, str(MARK), conf_path]


def owner(conf_path: str = CONF_PATH, log: Callable[[str], None] = lambda text: None) -> tuple[str | None, bool]:
  """(the modem's address, is there a password). Without a file neither: then only the line is looked at. A file that is no use is said"""
  try:
    got = probe.conf(conf_path)
  except FileNotFoundError:
    return None, False
  except (OSError, ValueError) as e:
    log(f"cell_check: the owner's file could not be read: {type(e).__name__}")
    return None, False
  modem = car_router.private_v4(got.get("modem", ""))
  if modem is None:
    log("cell_check: the owner's file names no modem address")
  return modem, bool(got.get("password"))


class Runner:
  """keeps probe.py going and the messages coming"""

  def __init__(self, start: Callable[[], Child], send: Callable[[Seen], None], state: Callable[[], dict | None], modem: str | None, password: bool,
               log: Callable[[str], None] = lambda text: None):
    self.start, self.send, self.state, self.log = start, send, state, log
    self.child: Child | None = None
    self.starts, self.start_at, self.send_at = 0, 0.0, 0.0
    self.check = CellCheck(lambda word: self.child is not None and self.child.ask(word),
                           lambda: self.child.answers() if self.child is not None else [], modem, password, log)

  def tick(self, now: float) -> None:
    place = place_of(self.state(), now)
    if self.child is not None and (self.child.ended() or self.check.stuck(now)):
      self.child.close()
      self.child, self.start_at = None, now + START_AGAIN_S
      self.check.lost(now)
      self.send_at = now
    if self.child is None and place != NO_ROUTER and self.starts < STARTS and now >= self.start_at:
      self.starts, self.start_at = self.starts + 1, now + START_AGAIN_S
      self.child = self.start()
    self.check.seen.watching = self.child is not None
    answered = self.check.answered
    new = self.check.tick(now, place)
    if self.check.answered != answered:
      self.starts = 0
    if new or now >= self.send_at:
      self.send_at = now + SEND_S
      self.send(self.check.seen)

  def close(self) -> None:
    if self.child is not None:
      self.child.close()


def run() -> None:
  from openpilot.sunnypilot.stop_line.stop_lined import be_polite
  be_polite()
  import openpilot.cereal.messaging as messaging
  from openpilot.common.swaglog import cloudlog

  pm = messaging.PubMaster([SERVICE])

  def send(seen: Seen) -> None:
    msg = messaging.new_message(SERVICE, valid=True)
    fill(getattr(msg, SERVICE), seen)
    pm.send(SERVICE, msg)

  modem, password = owner(log=cloudlog.warning)
  runner = Runner(lambda: Child(child_command()), send, car_router.read, modem, password, cloudlog.warning)
  try:
    while True:
      runner.tick(time.monotonic())
      time.sleep(TICK_S)
  finally:
    runner.close()


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    run()
  except Exception as e:                # nothing but the manager's interrupt leaves this process with a report
    cloudlog.error(f"cell_check: stopped {type(e).__name__}")


if __name__ == "__main__":
  main()
