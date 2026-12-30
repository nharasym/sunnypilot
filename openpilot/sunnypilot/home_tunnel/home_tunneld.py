"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(home-tunnel): the home tunnel manager process.

`main()` is thin; HomeTunnelDaemon gets its collaborators (params, command runner, clocks, file access) injected so the
loop runs under the gate with fakes (tests/test_daemon.py). The decisions and the command lists are rules.py (pure).

Every TICK_S:
  - the switch first: off means everything down, before anything that could fail;
  - read whether the device files exist and whether a trusted Wi-Fi carries the traffic;
  - tunnel wanted: put the clock forward if it is behind the saved time (once), check the guard and add what is missing
    (never remove-then-add: no moment without it), check the interface and rebuild it when it is not whole (with a
    growing pause), re-set the endpoint when the connection under the tunnel changed;
  - tunnel not wanted and the guard up: remove everything, and keep trying while anything is left;
  - while the tunnel has been down for a while: one ping outside the tunnel every rules.PROBE_EVERY_S, so the status can
    tell a working connection from no service (the only traffic besides the tunnel's own that goes direct);
  - save the time (forward only), publish the state.
Nothing here can affect driving: the process only runs network set-up commands, at low priority; selfdrived ignores it
when it is not running, and the manager starts it again while parked (rules.respawn_parked).
"""
import math
import os
import subprocess
import time
from collections.abc import Callable

from openpilot.common.time_helpers import MAX_DATE
from openpilot.sunnypilot.car_router import rules as car_router
from openpilot.sunnypilot.home_tunnel import rules

ENABLED_KEY = "HomeTunnel"
STATE_KEY = "HomeTunnelState"
CLOCK_GUESS_KEY = "HomeTunnelClockGuess"   # set while the clock is only the saved time: no time hint to the GPS receiver
DEVICE_DIR = os.environ.get("HOME_TUNNEL_DIR", "/data/hometunnel")
CONF_NAME = "tunnel.conf"
TRUSTED_NAME = "trusted_wifi"
CLOCK_NAME = "clock"
SSH_NAME = "ssh_from"            # home networks that may open ssh through the tunnel; without the file nobody may
TOOLS = ("wg", "wireguard-go")
TICK_S = 5.0
HEARTBEAT_S = 30.0
NICE = 10
ROOT_TIMEOUT_S = 15
RUN_FAILED = 125   # the command could not be run, or did not end: no answer, which is not the same as the answer "no"
MAX_TIME_S = MAX_DATE.timestamp()
DOWN_TRIES = 4

Runner = Callable[[list[str]], tuple[int, str]]


def sudo_runner(argv: list[str]) -> tuple[int, str]:
  """Root commands. `timeout` runs as root too, so it can stop what this process cannot: a root child takes no signal
  from us. So it is never signalled here (subprocess.run would try, and turn a request to stop this process into a
  PermissionError that the loop swallows)."""
  try:
    p = subprocess.Popen(["sudo", "-n", "timeout", "-k", "2", str(ROOT_TIMEOUT_S), *argv], stdin=subprocess.DEVNULL,
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
  except Exception:
    return RUN_FAILED, ""
  try:
    out, _ = p.communicate(timeout=ROOT_TIMEOUT_S + 10)
    return p.returncode, out
  except Exception:   # not ended long after its own timeout: left to it, not waited for
    return RUN_FAILED, ""


def plain_runner(argv: list[str]) -> tuple[int, str]:
  """Reads that need no root. Root command lines are logged by the system; these are not."""
  try:
    p = subprocess.run(argv, capture_output=True, text=True, timeout=10, check=False)
    return p.returncode, p.stdout
  except Exception:
    return RUN_FAILED, ""


def _wall_time() -> float:
  # the wall clock is the point here: handshake ages and the saved time are wall-clock values
  return time.time()  # noqa: TID251


class DeviceFiles:
  def __init__(self, directory: str = DEVICE_DIR):
    self.dir = directory

  def path(self, name: str) -> str:
    return os.path.join(self.dir, name)

  def installed(self) -> bool:
    return all(os.path.exists(self.path(n)) for n in (CONF_NAME, *TOOLS))

  def stamp(self, name: str) -> tuple[int, int] | None:
    """Changes when the file is replaced. Works on the root-only peer file: only its directory entry is read."""
    try:
      st = os.stat(self.path(name))
      return st.st_mtime_ns, st.st_size
    except OSError:
      return None

  def read(self, name: str) -> str | None:
    try:
      with open(self.path(name), errors="replace") as f:
        return f.read()
    except Exception:
      return None

  def write(self, name: str, text: str) -> None:
    tmp = self.path(name + ".tmp")
    with open(tmp, "w") as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, self.path(name))


class HomeTunnelDaemon:
  def __init__(self, params, run: Runner, files, wall_clock: Callable[[], float] = _wall_time,
               mono_clock: Callable[[], float] = time.monotonic, log: Callable[[str], None] = lambda _m: None,
               plain: Runner | None = None, car_home: Callable[[float], frozenset[str]] = lambda now: frozenset()):
    self.params, self.run, self.files = params, run, files
    self.car_home = car_home                 # HL-FEAT(car-router): the car's own router, by name, while home answers through it
    self.plain = plain if plain is not None else run
    self.wall, self.mono, self.log = wall_clock, mono_clock, log
    self.guard_up = False                    # anything of the guard may be installed: down() has work to do
    self.guard_ok = True                     # every part of it was seen in place at the last check
    self.fw_ok = False
    self.fw_checked: float | None = None
    self.ssh_from: tuple[str, ...] | None = None    # the networks let in now; None = not known, a run before this one may have left some
    self.ssh_text: str = ""
    self.ssh_retry_at, self.ssh_stuck = -1e9, False
    self.iface_ok = False
    self.retry_s, self.retry_at = 0.0, -1e9
    self.cfg: rules.Config | None = None
    self.cfg_stamp: object = ()
    self.underlay = ""
    self.last_state: str | None = None
    self.last_internet: bool | None = None
    self.last_publish = -1e9
    self.last_clock_save = -1e9
    self.clock_guess = False
    self.clock_fixed = False
    self.last_guess_check = -1e9
    self.hs_stamp: int | None = None       # the last handshake stamp read (the tunnel program's wall clock)
    self.hs_at: float | None = None        # when that handshake happened, on the steady clock
    self.hs_looked: float | None = None    # when the stamps were last read (or the interface was built)
    self.down_since: float | None = None   # monotonic time the tunnel was first seen down
    self.last_probe: float | None = None
    self.internet: bool | None = None      # the last direct check while down: True works, False no answer, None not known

  # -- small readers, each fail-safe --------------------------------------------------------------------------------
  def _enabled(self) -> bool:
    try:
      return bool(self.params.get_bool(ENABLED_KEY))
    except Exception:
      return False

  def _saved_clock(self) -> float | None:
    try:
      value = float((self.files.read(CLOCK_NAME) or "").strip())
    except ValueError:
      return None
    return value if math.isfinite(value) else None

  def _wifi_name(self) -> str | None:
    rc, out = self.plain(rules.wifi_name_command())
    return rules.wifi_name(out) if rc == 0 else None

  def _route(self) -> str:
    """Where the tunnel's own packets would go right now."""
    assert self.cfg is not None
    rc, out = self.plain(rules.underlay_command(self.cfg))
    return out if rc == 0 else ""

  def _load_config(self) -> tuple[rules.Config | None, bool]:
    """-> (config, answered). Not answered = the read itself did not work, which says nothing about the file."""
    rc, out = self.run(rules.public_fields_command(self.files.path(CONF_NAME)))
    if rc != 0:
      return None, False
    try:
      return rules.parse_public_fields(out), True
    except ValueError:
      return None, True

  def _guard_reads(self) -> tuple[str, str, str, str]:
    outs = [self.plain(argv) for argv in rules.guard_check_commands()]
    rules4, table4, rules6, table6 = (out if rc == 0 else "" for rc, out in outs)
    return rules4, table4, rules6, table6

  # -- actions --------------------------------------------------------------------------------------------------------
  def _run_all(self, commands: list[list[str]], stop_on_failure: bool = False) -> bool:
    ok = True
    for argv in commands:
      rc, _ = self.run(argv)
      ok = ok and rc == 0
      if stop_on_failure and not ok:
        break
    return ok

  def _set_clock_guess(self, value: bool) -> None:
    self.clock_guess = value
    try:
      self.params.put_bool(CLOCK_GUESS_KEY, value, block=True)   # written before this returns: see fix_clock
    except Exception:
      pass

  def settle_clock_guess(self) -> None:
    """The guess flag goes as soon as the time service has confirmed the clock: with the switch on or off, set up or not."""
    if not self.clock_guess or self.mono() - self.last_guess_check < rules.CLOCK_SAVE_S:
      return
    self.last_guess_check = self.mono()
    if self._clock_synced():
      self._set_clock_guess(False)

  def _clock_synced(self) -> bool:
    rc, out = self.plain(rules.clock_sync_command())
    return rc == 0 and rules.clock_synced(out)

  def fix_clock(self) -> None:
    """Once per run, before the first handshake, and never over a clock the time service has confirmed."""
    if self.clock_fixed:
      return
    self.clock_fixed = True
    if self._clock_synced():
      return
    target = rules.clock_target(self.wall(), self._saved_clock(), MAX_TIME_S)
    if target is not None:
      self._set_clock_guess(True)   # before the clock moves: the GPS daemon must never see the guess without the flag
      self.run(["date", "-u", "-s", f"@{int(target)}"])
      self.log("home_tunnel: clock put forward to the saved time")

  def save_clock(self) -> None:
    """Every CLOCK_SAVE_S: clear the guess flag once the time service has confirmed the clock, then save the time."""
    if self.mono() - self.last_clock_save < rules.CLOCK_SAVE_S:
      return
    self.last_clock_save = self.mono()
    synced = self._clock_synced()
    if synced and self.clock_guess:
      self._set_clock_guess(False)
    value = rules.clock_to_save(self.wall(), self._saved_clock(), synced, MAX_TIME_S)
    if value is not None:
      try:
        self.files.write(CLOCK_NAME, f"{value:.0f}\n")
      except OSError:
        pass

  def _firewall_down(self) -> bool:
    """True when nothing of it is left. A second copy of a rule needs a second pass."""
    for _ in range(DOWN_TRIES):
      self._run_all(rules.firewall_down_commands())
      if self.run(rules.firewall_any_command())[0] != 0:
        return True
    return False

  def ensure_guard(self) -> tuple[str, str, str, str]:
    """Every tick while the tunnel is wanted: what is missing is added, nothing is removed first."""
    was_up, self.guard_up = self.guard_up, True
    reads = self._guard_reads()
    missing = rules.guard_missing(*reads)
    if missing:
      if was_up:
        self.log("home_tunnel: guard incomplete, adding what is missing")
      self._run_all(missing)
      reads = self._guard_reads()
    now = self.mono()
    if not was_up or self.fw_checked is None or now - self.fw_checked >= rules.FIREWALL_CHECK_S:
      self.fw_checked = now
      self.fw_ok = self.run(rules.firewall_check_command())[0] == 0
      if not self.fw_ok:
        self._firewall_down()
        self._run_all(rules.firewall_commands())
        self.fw_ok = self.run(rules.firewall_check_command())[0] == 0
    ok = self.fw_ok and not rules.guard_missing(*reads)
    if ok != self.guard_ok:
      self.log("home_tunnel: guard in place" if ok else "home_tunnel: GUARD NOT IN PLACE")
    self.guard_ok = ok
    self.ensure_ssh(self.fw_checked == now)
    return reads

  def ensure_ssh(self, check: bool) -> None:
    """Ssh from the listed home networks. Not part of the guard: without it the tunnel side is dropped, which is the safe way to fail."""
    text = self.files.read(SSH_NAME) or ""
    wanted = rules.parse_ssh_from(text)
    if text != self.ssh_text:
      self.ssh_text = text
      if left_out := rules.ssh_lines_left_out(text):
        self.log(f"home_tunnel: {left_out} line(s) of {SSH_NAME} are not a private network and are left out")
    if wanted == self.ssh_from and not (check and wanted):
      return
    if self.ssh_from == () and self.mono() < self.ssh_retry_at:
      return
    if wanted and self.run(rules.ssh_check_command(wanted))[0] == 0:
      self.ssh_from = wanted
      return
    if not self._ssh_down() or not wanted:
      return
    if self._run_all(rules.ssh_commands(wanted), stop_on_failure=True):
      self.ssh_from = wanted
      self.log("home_tunnel: ssh from home allowed")
    else:
      self._ssh_down()
      self.ssh_retry_at = self.mono() + rules.FIREWALL_CHECK_S
      self.log("home_tunnel: ssh from home could not be allowed")

  def _ssh_down(self) -> bool:
    """Nobody is let in any more, and that has been seen. Until then it is not known, and the next tick tries again."""
    self._run_all(rules.ssh_down_commands())
    gone = self.run(rules.ssh_gone_command())[1].strip() == "gone"
    if not gone and not self.ssh_stuck:
      self.log("home_tunnel: SSH FROM HOME COULD NOT BE CLOSED, trying again")
    self.ssh_from, self.ssh_stuck = () if gone else None, not gone
    return gone

  def interface_up(self) -> bool:
    """All of it or none: a half-built interface is removed so the next try starts clean. The guard refuses meanwhile."""
    assert self.cfg is not None
    self._run_all(rules.interface_down_commands())
    if not self._run_all(rules.interface_commands(self.cfg, self.files.dir, self.files.path(CONF_NAME)), stop_on_failure=True):
      self._run_all(rules.interface_down_commands())
      return False
    self.underlay = rules.underlay_key(self._route())
    self.hs_stamp, self.hs_at, self.hs_looked = None, None, self.mono()
    return True

  def _handshake_age(self, handshakes: str) -> float | None:
    now = self.mono()
    self.hs_stamp, self.hs_at = rules.handshake_seen(self.hs_stamp, self.hs_at, rules.handshake_stamp(handshakes),
                                                    self.wall(), now, self.hs_looked)
    self.hs_looked = now
    return None if self.hs_at is None else now - self.hs_at

  def ensure_interface(self, reads: tuple[str, str, str, str]) -> float | None:
    """Returns the handshake age when the interface is whole."""
    present = self.plain(rules.interface_link_command())[0] == 0
    handshakes = None
    if present:
      rc, out = self.run(rules.handshake_command(self.files.dir))
      handshakes = out if rc == 0 else None
    if rules.interface_healthy(present, reads[1], reads[3], handshakes):
      self.iface_ok, self.retry_s = True, 0.0
      now = rules.underlay_key(self._route())
      if now.strip("|") and now != self.underlay:
        self.underlay = now
        # the same root command that set the interface up: it points the tunnel at its endpoint again
        self.run(rules.configure_command(self.files.dir, self.files.path(CONF_NAME)))
        rc, out = self.run(rules.handshake_command(self.files.dir))
        handshakes = out if rc == 0 else ""
      return self._handshake_age(handshakes or "")
    self.iface_ok = False
    if self.mono() < self.retry_at:
      return None
    if self.interface_up():
      self.iface_ok, self.retry_s = True, 0.0
      self.log("home_tunnel: interface up")
    else:
      self.retry_s = rules.retry_pause(self.retry_s)
      self.retry_at = self.mono() + self.retry_s
      self.log(f"home_tunnel: interface did not start, next try in {self.retry_s:.0f} s")
    return None

  def down(self) -> None:
    self._run_all(rules.interface_down_commands())
    link_left = self.plain(rules.interface_link_command())[0] == 0
    for _ in range(DOWN_TRIES):
      self._run_all(rules.guard_down_commands())
      if not rules.guard_present(*self._guard_reads()):
        break
    firewall_gone = self._firewall_down()
    left = link_left or rules.guard_present(*self._guard_reads()) or not firewall_gone
    self.guard_up = left   # something would not go: the next tick tries again, and the state says so
    self.guard_ok = not left
    self.fw_ok, self.fw_checked, self.iface_ok, self.underlay = False, None, False, ""
    self.ssh_from, self.ssh_retry_at = None, -1e9   # looked at again before the tunnel is used again
    self.retry_s, self.retry_at = 0.0, -1e9
    self.hs_stamp, self.hs_at, self.hs_looked = None, None, None
    self.log("home_tunnel: down" if not left else "home_tunnel: DOWN INCOMPLETE, the network may still be restricted")

  def check_internet(self, state: str) -> None:
    """While the tunnel is down: does the connection itself work? Nothing is sent in any other state."""
    now = self.mono()
    if state != rules.TRYING:
      self.down_since, self.last_probe, self.internet = None, None, None
      return
    if self.down_since is None:
      self.down_since = now
    if not rules.probe_due(now - self.down_since, None if self.last_probe is None else now - self.last_probe):
      return
    self.last_probe = now
    if not self.iface_ok:   # the answer could not come back in: say "not known", not "no service"
      self.internet = None
      return
    rc, _ = self.run(rules.probe_command())
    self.internet = rc == 0

  def publish(self, state: str, age: float | None) -> None:
    now = self.mono()
    if (state, self.internet) == (self.last_state, self.last_internet) and now - self.last_publish < HEARTBEAT_S:
      return
    if state != self.last_state:
      self.log(f"home_tunnel: {state}")
    self.last_state, self.last_internet, self.last_publish = state, self.internet, now
    try:
      # a JSON-typed param takes the object itself (the UI reads it back as a dict). "t" is this boot's monotonic clock,
      # the same one the UI reads, so a manager that stopped publishing is noticed. Rounded DOWN: never ahead of the reader
      self.params.put(STATE_KEY, {"state": state, "handshake_age_s": None if age is None else round(age),
                                  "internet": self.internet, "t": math.floor(now * 10) / 10})
    except Exception:
      pass

  def _finish(self, state: str, age: float | None) -> str:
    self.check_internet(state)
    self.publish(state, age)
    return state

  # -- the tick -------------------------------------------------------------------------------------------------------
  def start(self) -> None:
    """A previous run (a crash, a restart) may have left things behind. With the switch on the interface goes, so every
    handshake seen later is one of this run, and the guard stays until the first decision: a restart with the tunnel
    wanted has no moment of direct traffic. With the switch off nothing is changed here: what is ours is only found, and
    the first tick removes it."""
    try:
      self.clock_guess = bool(self.params.get_bool(CLOCK_GUESS_KEY))   # a run before this one may have set it
    except Exception:
      pass
    if self._enabled():
      self._run_all(rules.interface_down_commands())
    self.guard_up = rules.guard_present(*self._guard_reads()) or self.run(rules.firewall_any_command())[0] == 0

  def tick(self) -> str:
    if not self._enabled():   # first, and with nothing before it that could fail: off always works
      if self.guard_up:
        self.down()
      self.settle_clock_guess()
      return self._finish(rules.state(False, False, False, None, not self.guard_up), None)

    self.settle_clock_guess()
    installed = self.files.installed()
    stamp = self.files.stamp(CONF_NAME) if installed else None
    if installed and stamp != self.cfg_stamp:   # first look, the peer file was replaced, or the last read did not work
      cfg, answered = self._load_config()
      if answered:
        self.cfg, self.cfg_stamp = cfg, stamp
        if self.guard_up:
          self._run_all(rules.interface_down_commands())   # rebuilt below with the new file
      elif self.cfg is None:
        # the read did not work, which is not "a bad file": nothing is decided on it. The guard stays as it is and the
        # next tick reads again. (With a file read before, that one stays in use until the read works.)
        return self._finish(rules.state(True, False, False, None, True), None)
    installed = installed and self.cfg is not None

    want = False
    if installed:
      name = self._wifi_name()
      trusted = rules.parse_trusted(self.files.read(TRUSTED_NAME) or "") | self.car_home(self.mono())
      wifi_is_route = name is not None and name in trusted and rules.route_is_wifi(self._route())
      want = rules.want_tunnel(True, True, name, trusted, wifi_is_route)

    age = None
    if want:
      self.fix_clock()
      age = self.ensure_interface(self.ensure_guard())
    elif self.guard_up:
      self.down()
    if installed:
      self.save_clock()

    guard_ok = self.guard_ok if want else not self.guard_up
    return self._finish(rules.state(True, installed, want, age, guard_ok), age)


def main() -> None:
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog

  try:
    os.nice(NICE)
  except OSError:
    pass
  daemon = HomeTunnelDaemon(Params(), sudo_runner, DeviceFiles(), log=cloudlog.warning, plain=plain_runner,
                            car_home=lambda now: car_router.home_names(car_router.read(), now))
  daemon.start()
  while True:
    try:
      daemon.tick()
    except Exception:
      cloudlog.exception("home_tunnel.tick_failed")
    time.sleep(TICK_S)


if __name__ == "__main__":
  main()
