"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): the log archive watcher process (plan 2.4.1, 2.4.3, 2.4.5, 2.4.7, 2.4.8, 2.4.10).

`main()` is thin: it imports cereal, Params and the hardware layer, pins the process to cores 0-1 and hands everything to
LogArchiveDaemon, whose collaborators (params, SubMaster, rsync runner, device environment, clocks) are injected so the loop
runs under the gate shim and on the Mac with fakes (tests/test_daemon.py).

The 1 s tick (2.4.3):
  - while a session runs (the rsync child's 1 s wait callback, and between two batches): the STOP CHECK FIRST, in its own
    try/except (any exception = stop), then the request param, then the status write;
  - otherwise: the request param (one small read), the car facts and the park counter (every tick: the owner's 3 s Park wait), the
    rules pass on every 10th tick and at once when the park counter reaches PARK_TICKS (or a done/stopped/error hold ends);
  - every input is read in its own try/except and falls back to the fail-closed default of its rules.Inputs field;
  - the state param is written on every phase change, after every batch, for every request and as a HEARTBEAT_S heartbeat.
The decisions themselves are rules.py (pure); the realdata scan, marks and the index are archiver.py; argv, child process, keys
and netinfo are transport.py.
"""
import dataclasses
import os
import sys
import time
from collections.abc import Callable

from openpilot.sunnypilot.log_archive import archiver, rules, status_text, transport
from openpilot.sunnypilot.log_archive.rules import Code, Phase, Reason

STATE_KEY = "LogArchiveState"
STATS_KEY = "LogArchiveStats"
REQUEST_KEY = "LogArchiveRequest"
ENABLED_KEY = "LogArchiveEnabled"
QCAMERA_KEY = "LogArchiveIncludeQcamera"
DESTINATION_KEY = "LogArchiveDestination"
PUBLIC_KEY_KEY = "LogArchivePublicKey"

CORES = [0, 1]               # 2.4.1: pandad sits on core 3, the encoder/sensor IRQs on core 2; the rsync/ssh child inherits this
SERVICES = ["deviceState", "carState", "pandaStates"]
CAR_FRESH_S = 0.5            # DECISIONS: carState updated this tick or within the last 0.5 s
LOG_EVERY_S = 60.0           # a repeating read failure is logged at most once a minute
STATS_VERSION = 1

_EMPTY_LAST = {"ok_ts": None, "segments": 0, "bytes": 0, "error": None, "error_ts": None}


class _NullLog:
  def event(self, *args, **kwargs):
    pass


def _enum_name(value, enumerants: dict | None = None) -> str | None:
  """capnp reader enums print their name; schema-level enum constants are plain ints (HARDWARE.get_network_type)."""
  if value is None:
    return None
  if isinstance(value, int) and not isinstance(value, bool) and enumerants:
    for name, raw in enumerants.items():
      if raw == value:
        return name
  return str(value)


# ---------------------------------------------------------------------------------------------------------------------------------
# the device environment: everything that touches the hardware layer or starts a helper process (fakes replace it in tests)

class DeviceEnv:
  def __init__(self):
    self._network_enumerants: dict | None = None

  def network(self) -> tuple[str | None, str | None]:
    """(str(NetworkType) of the default route, the wlan interface for BindInterface). 'wifi' only with a wlan default route."""
    from openpilot.cereal import log
    from openpilot.common.hardware import HARDWARE
    if self._network_enumerants is None:
      self._network_enumerants = dict(log.DeviceState.NetworkType.schema.enumerants)
    name = _enum_name(HARDWARE.get_network_type(), self._network_enumerants)
    iface = transport.wlan_iface()
    if name == rules.NET_WIFI and iface is None:
      name = "none"   # the route flipped between the two reads: no Wi-Fi this tick (fail closed)
    return name, iface

  def ssid(self) -> str | None:
    return rules.normalize_ssid(transport.current_wifi_ssid())

  def iface_ipv4(self, iface: str) -> str | None:
    return transport.iface_ipv4(iface)

  def saved_ssids(self) -> list[str]:
    return transport.read_saved_ssids(parse=rules.keyfile_ssid)

  def which(self) -> dict[str, str | None]:
    return transport.which_binaries()

  def keygen(self, key_path: str, comment: str, keygen_bin: str) -> str:
    return transport.keygen(key_path, comment, keygen_bin=keygen_bin)

  def keyscan(self, host: str, port: int | None, keyscan_bin: str) -> str | None:
    return transport.keyscan(host, port, keyscan_bin=keyscan_bin)

  def tcp_connect(self, host: str, port: int, source_ip: str | None) -> transport.TcpResult:
    return transport.tcp_connect(host, port, source_ip)

  def release(self) -> str:
    from openpilot.sunnypilot.hihy_release import get_hihy_release
    return get_hihy_release()


# ---------------------------------------------------------------------------------------------------------------------------------

@dataclasses.dataclass
class _Session:
  started_ts: float          # wall clock
  t0: float                  # monotonic
  total: int
  bytes_total: int
  done: int = 0
  done_bytes: int = 0
  speed_bps: float | None = None


class LogArchiveDaemon:
  """The watcher. `setup()` once, then `tick()` every TICK_S (run() does both); a session runs inside the tick that starts it."""

  def __init__(self, params, sm, runner, env, *, files: archiver.ArchiveFiles | None = None, log_root: str = transport.LOG_ROOT,
               source_root: str = transport.SOURCE_ROOT, batch_list: str = transport.BATCH_PATH, marks: archiver.MarkStore | None = None,
               mono: Callable[[], float] = time.monotonic, wall: Callable[[], float] = time.time,  # noqa: TID251 (the UI's staleness clock)
               sleep: Callable[[float], None] = time.sleep, log=None):
    self.params = params
    self.sm = sm
    self.runner = runner
    self.env = env
    self.files = files if files is not None else archiver.ArchiveFiles()
    self.log_root = log_root
    self.source_root = source_root
    self.batch_list = batch_list
    self.marks = marks
    self.mono = mono
    self.wall = wall
    self.sleep = sleep
    self.log = log if log is not None else _NullLog()

    self.mem = rules.Memory(phase=Phase.WAITING, reason=Reason.STARTING)   # until the first rules pass (10th tick): not a bare "off"
    self.tick_no = 0
    self.park_ticks = 0
    self.archiver: archiver.Archiver | None = None
    self.allowed = archiver.AllowedNetworks(self.files.networks)
    self.binaries: dict[str, str | None] = {}

    # the facts, each refreshed on its own cadence and kept at its fail-closed value when a read raised
    self._car: dict = {}
    self._cfg: dict = {}
    self._net: dict = {"network": None, "ssid": None}
    self._iface: str | None = None
    self._pending: list[archiver.Batch] = []
    self.inp = rules.Inputs(now=self.mono())

    self.pending_trust: dict | None = None
    self.request: dict | None = None
    self.request_seq = 0
    self.key_fp: str | None = None
    self.host_fp: str | None = None
    self.saved_count = 0
    self.transfer: dict | None = None
    self.session: _Session | None = None
    self.stats: dict = {}
    self.last: dict = dict(_EMPTY_LAST)

    self._written: tuple | None = None
    self._last_write = -1e9
    self._last_tick = -1e9
    self._last_saved = -1e9
    self._current_ssid_written: object = object()   # sentinel: write current_network.json at the first state write
    self._deleted_written = -1
    self._log_ts: dict[str, float] = {}
    self._rules_now = False
    self._probe_stop: Callable[[rules.Inputs], bool] | None = None   # the stop rule of a running probe (None = no probe)

  # -- small helpers ----------------------------------------------------------------------------------------------------------------

  def _log_limited(self, what: str) -> None:
    now = self.mono()
    if now - self._log_ts.get(what, -1e9) >= LOG_EVERY_S:
      self._log_ts[what] = now
      # 2.4.11: the kind of failure only, never its message (it could carry a host, a path or an SSID)
      self.log.event("log_archive_error", what=what, error=type(sys.exc_info()[1]).__name__)

  def _bin(self, name: str) -> str:
    return self.binaries.get(name) or name

  def _missing_binaries(self) -> tuple[str, ...]:
    return tuple(n for n in transport.BINARIES if not self.binaries.get(n))

  # -- setup ------------------------------------------------------------------------------------------------------------------------

  def setup(self) -> None:
    """Start of the process: the private dir, binaries, stats, the device key (first run), the index, the archiver."""
    try:
      self.files.ensure_dir()
    except Exception:
      self._log_limited("ensure_dir")
    try:
      self.binaries = dict(self.env.which())
    except Exception:
      self.binaries = {}
      self._log_limited("which")
    try:
      stats = self.params.get(STATS_KEY)
      self.stats = stats if isinstance(stats, dict) else {}
      last = self.stats.get("last")
      if isinstance(last, dict):
        self.last = {**_EMPTY_LAST, **{k: last.get(k) for k in _EMPTY_LAST if k in last}}
    except Exception:
      self.stats = {}
      self._log_limited("stats read")
    self._ensure_key()
    try:
      archiver.ensure_index(self.files.index)
    except Exception:
      self._log_limited("ensure_index")
    self._make_archiver()
    self._refresh_saved_networks()
    self._last_saved = self.mono()

  def _make_archiver(self) -> None:
    if self.archiver is not None:
      return
    try:
      deleted = int(self.stats.get("deleted_before_archive") or 0)
    except (TypeError, ValueError):
      deleted = 0
    try:
      self.archiver = archiver.Archiver(self.log_root, marks=self.marks, index_path=self.files.index, deleted_before_archive=deleted,
                                        wall=self.wall, mono=self.mono)
      self._deleted_written = self.archiver.deleted_before_archive
    except Exception:
      self.archiver = None
      self._log_limited("archiver")

  def _ensure_key(self) -> None:
    """Generate the pair at the first run (2.4.8) and keep LogArchivePublicKey equal to the .pub file."""
    try:
      if not os.path.exists(self.files.key) and self.binaries.get("ssh-keygen"):
        self._keygen()
      pub = archiver.read_public_key(self.files.pub)
      self.key_fp = rules.fingerprint_of_key_line(pub) if pub else None
      if pub and self.params.get(PUBLIC_KEY_KEY) != pub:
        self.params.put(PUBLIC_KEY_KEY, pub)
    except Exception:
      self._log_limited("device key")

  def _keygen(self) -> str:
    comment = transport.key_comment(self._dongle())
    pub = self.env.keygen(self.files.key, comment, self._bin("ssh-keygen"))
    self.params.put(PUBLIC_KEY_KEY, pub)
    self.key_fp = rules.fingerprint_of_key_line(pub)
    self.log.event("log_archive_keygen")
    return pub

  def _dongle(self) -> str | None:
    try:
      d = self.params.get("DongleId")
      return d if isinstance(d, str) and d else None
    except Exception:
      return None

  def _periodic(self) -> None:
    """every SAVED_NETWORKS_S: the saved Wi-Fi list for the networks page, the device key and its public-key param"""
    now = self.mono()
    if now - self._last_saved < rules.SAVED_NETWORKS_S:
      return
    self._last_saved = now
    self._refresh_saved_networks()
    if not os.path.exists(self.files.key):
      self._ensure_key()   # a failed first keygen retries on this 60 s cadence
    else:
      try:
        pub = archiver.read_public_key(self.files.pub)
        if pub and self.params.get(PUBLIC_KEY_KEY) != pub:
          self.params.put(PUBLIC_KEY_KEY, pub)
          self.key_fp = rules.fingerprint_of_key_line(pub)
      except Exception:
        self._log_limited("public key")

  def _refresh_saved_networks(self) -> None:
    try:
      ssids = sorted(set(self.env.saved_ssids()))
      if not os.path.exists(self.files.saved_networks) or ssids != archiver.read_saved_networks(self.files.saved_networks):
        archiver.write_saved_networks(self.files.saved_networks, ssids)   # written only when the list changed (flash wear)
      self.saved_count = len(ssids)
    except Exception:
      self._log_limited("saved networks")

  # -- reading the facts (each its own try/except, fail closed) ---------------------------------------------------------------------

  def _read_car(self) -> None:
    """sm.update(0) and the rule B / F facts of this tick. Raises only from sm.update (the caller decides what that means)."""
    self.sm.update(0)
    car: dict = {}
    try:
      device_fresh = bool(self.sm.updated["deviceState"] or self.sm.alive["deviceState"])
      ds = self.sm["deviceState"]
      car["device_fresh"] = device_fresh
      car["started"] = bool(ds.started) if device_fresh else False
      car["thermal"] = str(ds.thermalStatus) if device_fresh else None
    except Exception:
      self._log_limited("deviceState")
    try:
      if self.sm.updated["pandaStates"] or self.sm.alive["pandaStates"]:
        car["ignition"] = any(ps.ignitionLine or ps.ignitionCan for ps in self.sm["pandaStates"] if str(ps.pandaType) != "unknown")
    except Exception:
      self._log_limited("pandaStates")
    try:
      fresh = bool(self.sm.updated["carState"] or (self.mono() - self.sm.recv_time["carState"]) < CAR_FRESH_S)
      cs = self.sm["carState"]
      car["car_fresh"] = fresh
      car["car_valid"] = bool(self.sm.valid["carState"])
      car["gear_park"] = str(cs.gearShifter) == "park"
      car["standstill"] = bool(cs.standstill)
    except Exception:
      self._log_limited("carState")
    self._car = car
    park_now = rules.park_now_of(car.get("started", False), car.get("car_fresh", False), car.get("car_valid", False),
                                 car.get("gear_park", False), car.get("standstill", False))
    self.park_ticks = rules.update_park_ticks(self.park_ticks, park_now)

  def _read_enabled(self) -> None:
    try:
      self._cfg["enabled"] = bool(self.params.get_bool(ENABLED_KEY))
    except Exception:
      self._cfg["enabled"] = False
      self._log_limited("switch")

  def _read_config(self) -> None:
    """rule A (switch, destination, allowed networks, key, known_hosts, binaries)"""
    self._read_enabled()
    cfg = self._cfg
    try:
      dest = self.params.get(DESTINATION_KEY)
      cfg["destination"] = dest if isinstance(dest, str) and dest else None
    except Exception:
      cfg["destination"] = None
      self._log_limited("destination")
    try:
      cfg["allowed"] = tuple(self.allowed.get())   # already in normalize_ssid's form (the page copies saved_networks.json)
    except Exception:
      cfg["allowed"] = ()
      self._log_limited("networks")
    try:
      cfg["key_present"] = os.path.isfile(self.files.key)
    except Exception:
      cfg["key_present"] = False
    try:
      cfg["known_hosts"] = archiver.read_known_hosts(self.files.known_hosts)
      first = next((ln for ln in cfg["known_hosts"].splitlines() if ln.strip()), None)
      self.host_fp = rules.fingerprint_of_key_line(first) if first else None
    except Exception:
      cfg["known_hosts"] = ""
      self.host_fp = None
    missing = self._missing_binaries()
    cfg["binaries_ok"] = not missing
    cfg["missing_binaries"] = missing

  def _read_network(self, with_ssid: bool) -> None:
    """rule C: the default route's type every call (cheap), the SSID only when asked (the 10 s cache of 2.4.3)."""
    try:
      network, iface = self.env.network()
    except Exception:
      network, iface = None, None
      self._log_limited("network type")
    self._net["network"], self._iface = network, iface
    if network != rules.NET_WIFI:
      self._net["ssid"] = None
    elif with_ssid:
      try:
        self._net["ssid"] = self.env.ssid()
      except Exception:
        self._net["ssid"] = None   # a Wi-Fi reset removes the wpa control socket
        self._log_limited("ssid")

  def _read_pending(self) -> None:
    """rule E: the incremental realdata scan (2.4.6); an error = nothing pending"""
    try:
      self._make_archiver()
      if self.archiver is None:
        raise RuntimeError("no archiver")
      started = bool(self._car.get("started", False))
      route = self.params.get("CurrentRoute")
      qcam = bool(self.params.get_bool(QCAMERA_KEY))
      counting = rules.config_blocker(self._inputs()) is None   # rule A: the counter only counts what we meant to send (reviewA F3)
      self._pending = self.archiver.pending(started, route if isinstance(route, str) else None, qcam, count_deleted=counting)
      self._note_deleted()
    except Exception:
      self._pending = []
      self._log_limited("pending scan")

  def _inputs(self) -> rules.Inputs:
    c, car, net = self._cfg, self._car, self._net
    summary = archiver.summarize(self._pending, 0)
    self.inp = rules.Inputs(
      now=self.mono(),
      enabled=c.get("enabled", False), destination=c.get("destination"), allowed=c.get("allowed", ()),
      key_present=c.get("key_present", False), known_hosts=c.get("known_hosts", ""), binaries_ok=c.get("binaries_ok", False),
      missing_binaries=c.get("missing_binaries", ()),
      device_fresh=car.get("device_fresh", False), started=car.get("started", False), ignition=car.get("ignition"),
      car_fresh=car.get("car_fresh", False), car_valid=car.get("car_valid", False), gear_park=car.get("gear_park", False),
      standstill=car.get("standstill", False), park_ticks=self.park_ticks,
      network=net.get("network"), ssid=net.get("ssid"),
      pending_segments=summary["segments"], pending_bytes=summary["bytes"],
      thermal=car.get("thermal"))
    return self.inp

  # -- the loop ---------------------------------------------------------------------------------------------------------------------

  def run(self) -> None:
    self.setup()
    next_t = self.mono()
    try:
      while True:
        try:
          self.tick()
        except Exception:
          self._log_limited("tick")
        next_t += rules.TICK_S
        delay = next_t - self.mono()
        if delay > 0:
          self.sleep(delay)
        else:
          next_t = self.mono()   # after a session the schedule restarts from now
    finally:
      self.runner.abort()      # KeyboardInterrupt (manager SIGINT) or anything else: the child dies first

  def tick(self) -> None:
    """One idle tick (no session running)."""
    self.tick_no += 1
    self._last_tick = self.mono()
    try:
      self._handle_request(in_session=False)
    except Exception:
      self._log_limited("request")
    prev = self.park_ticks
    try:
      self._read_car()
    except Exception:
      self._car = {}
      self.park_ticks = 0
      self._log_limited("car facts")
    hold_over = self.mem.phase in rules.HOLD_PHASES and self.mono() >= self.mem.hold_until
    if self._rules_now or hold_over or rules.rules_pass_due(self.tick_no, prev, self.park_ticks):
      self._rules_now = False
      self._rules_pass()
    else:
      self._inputs()
    self._periodic()
    self._maybe_write_state()

  def _rules_pass(self) -> None:
    self._read_config()
    self._read_network(with_ssid=True)
    self._read_pending()
    inp = self._inputs()
    d = rules.decide(inp, self.mem)
    self.mem = d.mem
    if d.probe:
      self._maybe_write_state(force=True)   # "checking the server"
      code, detail = self._probe(inp, test=False)
      self.mem = rules.on_probe(self.mem, code, self.mono(), detail)
      if self.mem.armed:
        d = rules.decide(self._inputs(), self.mem)
        self.mem = d.mem
    if d.start:
      self._run_session()

  # -- the stop check (while a child runs or between two batches) -------------------------------------------------------------------

  def _session_tick(self) -> bool:
    """One tick inside a session or a probe. Returns True to abort the child. The stop check runs FIRST and alone: any exception
    in it is a stop (2.4.3 step 1)."""
    self.tick_no += 1
    self._last_tick = self.mono()
    stop = False
    try:
      self._read_car()
      self._read_enabled()
      self._cfg["allowed"] = tuple(self.allowed.get())   # one stat: un-checking this network on the page stops within 1 s
      self._read_network(with_ssid=self.tick_no % rules.RULES_EVERY_TICKS == 0)
      inp = self._inputs()
      if self.mem.phase == Phase.TRANSFERRING:
        d = rules.decide(inp, self.mem)
        self.mem = d.mem
        stop = d.stop
        if stop:
          self.log.event("log_archive_stop", reason=self.mem.reason)
      elif self._probe_stop is not None:
        stop = bool(self._probe_stop(inp))
    except Exception:
      self._log_limited("stop check")
      if self.mem.phase == Phase.TRANSFERRING:
        self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
      stop = True
    if self.mem.phase == Phase.TRANSFERRING:   # during a probe the request waits for the next idle tick (no nested probe)
      try:
        self._handle_request(in_session=True)
      except Exception:
        self._log_limited("request")
    try:
      self._maybe_write_state()
    except Exception:
      self._log_limited("state write")
    return stop

  def _test_probe_stop(self, inp: rules.Inputs) -> bool:
    return rules.network_blocker(inp) is not None   # a test runs with the switch off and in any gear: only rule C stops it

  def _rules_probe_stop(self, inp: rules.Inputs) -> bool:
    return rules.stop_reason(inp, self.mem) is not None

  # -- probe (rule D) ---------------------------------------------------------------------------------------------------------------

  def _transport_config(self, dest: rules.Destination) -> transport.TransportConfig:
    return transport.TransportConfig(user=dest.user, host=dest.host, path=dest.path, port=dest.port, key=self.files.key,
                                     known_hosts=self.files.known_hosts, root=self.source_root, index=self.files.index,
                                     bind_iface=self._iface, rsync=self._bin("rsync"), ssh=self._bin("ssh"))

  def _probe(self, inp: rules.Inputs, test: bool) -> tuple[str, str | None]:
    """TCP connect (CONNECT_S, bound to the Wi-Fi address), then one forced rsync of the index (2.4.8). -> (code, detail)"""
    dest = rules.parse_destination(inp.destination)
    if dest is None:
      return Code.OTHER, None
    known = rules.host_known(inp.known_hosts, dest.host, dest.port)
    if self._iface is None:
      return Code.UNREACHABLE, dest.host   # no wlan interface to bind to: never over LTE
    self._probe_stop = self._test_probe_stop if test else self._rules_probe_stop
    try:
      cfg = self._transport_config(dest)
      src = self.env.iface_ipv4(self._iface)
      res = transport.probe(cfg, self.runner, src, should_stop=self._session_tick, connect=self.env.tcp_connect)
    except Exception:
      self._log_limited("probe")
      return Code.OTHER, None
    finally:
      self._probe_stop = None
    if res.run is None:
      code, stderr = rules.classify_result(transport.TCP_FAIL_EXIT, res.tcp.error, known), res.tcp.error
    else:
      code, stderr = rules.classify_result(res.run.exit_code, res.run.stderr, known), res.run.stderr
    self.log.event("log_archive_probe", code=code, test=test)
    return code, rules.error_detail(code, stderr, dest.host)

  # -- requests (LogArchiveRequest) -------------------------------------------------------------------------------------------------

  def _set_request(self, name: str, ok: bool | None, text: str) -> None:
    self.request = {"seq": self.request_seq, "name": name, "ok": ok, "text": text}

  def _handle_request(self, in_session: bool) -> None:
    raw = self.params.get(REQUEST_KEY)
    if raw is None:
      return
    self.params.remove(REQUEST_KEY)
    self.request_seq += 1
    req = rules.parse_request(raw)
    if req is None:
      self._set_request("unknown", False, "unknown request")
      self._maybe_write_state(force=True)
      return
    name, arg = req
    self.log.event("log_archive_request", name=name)
    try:
      if name == rules.REQUEST_TEST:
        if in_session:
          self._set_request(name, True, "archiving now")
        else:
          self._test(name)
      elif name == rules.REQUEST_TRUST:
        if not rules.trust_allowed(arg, self.pending_trust):
          self._set_request(name, False, "server key not confirmed: test again")
        else:
          archiver.write_known_hosts(self.files.known_hosts, self.pending_trust["line"])
          self.pending_trust = None
          self.host_fp = arg
          if in_session:
            self._set_request(name, True, "server trusted")
          else:
            self._test(name)    # 2.4.8: the trust slide re-runs the probe
      elif name == rules.REQUEST_FORGET_HOST:
        archiver.forget_host(self.files.known_hosts)
        self.pending_trust = None
        self.host_fp = None
        self._set_request(name, True, "server key forgotten")
      elif name == rules.REQUEST_KEYGEN:
        self._keygen()
        self._set_request(name, True, "new device key: add it on the server")
    except Exception:
      self._log_limited(f"request {name}")
      self._set_request(name, False, "request failed")
    self._maybe_write_state(force=True)

  def _test(self, name: str) -> None:
    """"test connection": setup without the switch, rule C, then the probe at once in either retry tier. An untrusted host gets a
    TCP connect and a keyscan (no ssh that could only fail) and its key is published as pending_trust for the slide."""
    self._read_config()
    self._read_network(with_ssid=True)
    inp = self._inputs()
    blocked = rules.request_blocker(inp)
    if blocked is not None:
      self._set_request(name, False, status_text.reason_text(*blocked))
      return
    # no interim request write: the page's test button finishes on the first new request seq it sees
    dest = rules.parse_destination(inp.destination)
    if not rules.host_known(inp.known_hosts, dest.host, dest.port):
      self._first_contact(name, dest)
      return
    code, detail = self._probe(inp, test=True)
    self.mem = rules.on_probe(self.mem, code, self.mono(), detail)
    if rules.blocker(inp) is not None:
      self.mem = rules.decide(inp, self.mem).mem   # back to off / waiting with the rule's own reason
    elif self.mem.armed:
      self._rules_now = True                        # everything holds and the server answered: start at the next tick
    self._set_request(name, code == Code.OK, status_text.code_text(code, detail))

  def _first_contact(self, name: str, dest: rules.Destination) -> None:
    if self._iface is None:
      self._set_request(name, False, status_text.code_text(Code.UNREACHABLE))
      return
    tcp = self.env.tcp_connect(dest.host, dest.port or 22, self.env.iface_ipv4(self._iface))
    if not tcp.ok:
      self._set_request(name, False, status_text.code_text(Code.UNREACHABLE))
      return
    line = self.env.keyscan(dest.host, dest.port, self._bin("ssh-keyscan"))
    fp = rules.fingerprint_of_key_line(line) if line else None
    if not fp:
      self.pending_trust = None
      self._set_request(name, False, status_text.code_text(Code.NO_ED25519))
      return
    self.pending_trust = {"fingerprint": fp, "line": line}
    self.log.event("log_archive_first_contact")
    self._set_request(name, False, status_text.code_text(Code.HOST_KEY_UNKNOWN))

  # -- the session (2.4.7) ----------------------------------------------------------------------------------------------------------

  def _meta(self, host: str) -> dict:
    meta = {"host": host, "commit": None, "release": None, "dongle": self._dongle()}
    try:
      commit = self.params.get("GitCommit")
      meta["commit"] = commit[:8] if isinstance(commit, str) and commit else None
    except Exception:
      pass
    try:
      meta["release"] = self.env.release() or None
    except Exception:
      pass
    return meta

  def _run_session(self) -> None:
    """One rsync per batch over the pending snapshot; the stop check every ~1 s (inside the child's wait and between batches);
    exit 0 = index line then marks then stats; exit 24 = counted; any other failure ends the session in error. After the
    queue drained: one index-only push, then done."""
    batches = list(self._pending)
    dest = rules.parse_destination(self.inp.destination)
    if dest is None or not batches or self.archiver is None or self._iface is None:   # no wlan iface = no BindInterface: never start
      self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
      self._maybe_write_state(force=True)
      return
    cfg = self._transport_config(dest)
    meta = self._meta(dest.host)
    s = self.session = _Session(started_ts=self.wall(), t0=self.mono(), total=len(batches), bytes_total=sum(b.bytes for b in batches))
    self.log.event("log_archive_session_start", segments=s.total, bytes=s.bytes_total)
    try:
      for n, batch in enumerate(batches, 1):
        if self.mono() - self._last_tick >= rules.TICK_S and self._session_tick():
          self._ensure_stopped()
        if self.mem.phase != Phase.TRANSFERRING:
          break
        self.transfer = rules.transfer_block(s.started_ts, batch.name, n, s.total, s.done_bytes, s.bytes_total, s.speed_bps)
        self._maybe_write_state()   # not forced: the session's first batch writes (phase change), later ones ride the post-batch write
        out = archiver.transfer_batch(self.archiver, batch, cfg, self.runner, meta, should_stop=self._session_tick,
                                      batch_list=self.batch_list)
        self._pending = [b for b in self._pending if b.name != batch.name] if (out.completed or out.vanished) else self._pending
        if out.completed:
          self._batch_done(s, batch, n)
          continue
        if out.vanished:
          self._note_deleted()
          self.log.event("log_archive_vanished")
          continue
        if self.mem.phase != Phase.TRANSFERRING:
          break    # our own stop check aborted the child
        code = rules.classify_result(out.result.exit_code, out.result.stderr, True)
        if code == Code.ABORTED:
          self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
        else:
          detail = rules.error_detail(code, out.result.stderr, dest.host)
          self.mem = rules.on_failure(self.mem, code, self.mono(), detail)
          self.last = {**self.last, "error": code, "error_ts": self.wall()}
          self._write_stats()
        self.log.event("log_archive_batch_failed", code=code)
        break
      else:
        if self.mem.phase == Phase.TRANSFERRING:
          res = transport.push_index(cfg, self.runner, should_stop=self._session_tick)
          if res.exit_code != 0 and not res.aborted:
            self.log.event("log_archive_index_push_failed", code=rules.classify_result(res.exit_code, res.stderr, True))
          if self.mem.phase == Phase.TRANSFERRING:
            self.mem = rules.on_done(self.mem, self.mono())
    finally:
      if self.mem.phase == Phase.TRANSFERRING:   # an exception escaped: never leave the phase stuck in transferring
        self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
      self.session = None
      try:
        self._inputs()   # the pending count from the pruned queue: the done / stopped write must not show the pre-session count
      except Exception:
        self._log_limited("inputs")
      self.log.event("log_archive_session_end", phase=self.mem.phase, reason=self.mem.reason, segments=s.done, bytes=s.done_bytes)
      self._maybe_write_state(force=True)

  def _ensure_stopped(self) -> None:
    if self.mem.phase == Phase.TRANSFERRING:
      self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())

  def _batch_done(self, s: _Session, batch: archiver.Batch, n: int) -> None:
    s.done += 1
    s.done_bytes += batch.bytes
    elapsed = self.mono() - s.t0
    s.speed_bps = s.done_bytes / elapsed if elapsed > 0 and s.done_bytes > 0 else s.speed_bps
    self.last = {**self.last, "ok_ts": self.wall(), "segments": s.done, "bytes": s.done_bytes}
    self.stats["segments"] = int(self.stats.get("segments") or 0) + 1
    self.stats["bytes"] = int(self.stats.get("bytes") or 0) + batch.bytes
    self.stats["last_ok_ts"] = self.last["ok_ts"]
    self._write_stats()
    # n + 1 = the next batch in flight, so a stop in the gap reports n done (status_text: "<n> of <total> done")
    self.transfer = rules.transfer_block(s.started_ts, batch.name, n + 1, s.total, s.done_bytes, s.bytes_total, s.speed_bps)
    self._inputs()   # the pruned queue's pending count goes into this write
    self._maybe_write_state(force=True)

  # -- persistence ------------------------------------------------------------------------------------------------------------------

  def _note_deleted(self) -> None:
    if self.archiver is not None and self.archiver.deleted_before_archive != self._deleted_written:
      self._write_stats()

  def _write_stats(self) -> None:
    try:
      deleted = self.archiver.deleted_before_archive if self.archiver is not None else int(self.stats.get("deleted_before_archive") or 0)
      self.stats.update({"v": STATS_VERSION, "deleted_before_archive": deleted, "last": dict(self.last)})
      self.params.put(STATS_KEY, dict(self.stats))
      self._deleted_written = deleted
    except Exception:
      self._log_limited("stats write")

  def build_state(self) -> dict:
    deleted = self.archiver.deleted_before_archive if self.archiver is not None else 0
    # only the fingerprint is published: the server's key line stays in daemon memory until the slide trusts it (plan 2.2)
    trust = {"fingerprint": self.pending_trust["fingerprint"]} if self.pending_trust else None
    return rules.build_state(self.mem, self.inp, ts=self.wall(), transfer=self.transfer, last=dict(self.last),
                             deleted_before_archive=deleted, saved_networks=self.saved_count, key_fingerprint=self.key_fp,
                             host_fingerprint=self.host_fp, pending_trust=trust, request=self.request)

  def _maybe_write_state(self, force: bool = False) -> None:
    """Every phase change (seq), every request, forced after a batch, and the HEARTBEAT_S heartbeat (2.4.10)."""
    key = (self.mem.seq, self.mem.phase, self.mem.reason, self.mem.detail, self.request_seq,
           None if self.request is None else self.request.get("ok"), self.pending_trust is not None)
    now = self.mono()
    if not force and key == self._written and now - self._last_write < rules.HEARTBEAT_S:
      return
    if self.mem.phase not in (Phase.TRANSFERRING, Phase.STOPPED):
      self.transfer = None
    try:
      self.params.put(STATE_KEY, self.build_state())
      self._written, self._last_write = key, now
    except Exception:
      self._log_limited("state write")
    ssid = self._net.get("ssid")
    if ssid != self._current_ssid_written:
      try:
        archiver.write_current_network(self.files.current_network, ssid)   # 0600 file, never a param (2.2)
        self._current_ssid_written = ssid
      except Exception:
        self._log_limited("current network")


def main() -> None:
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  from openpilot.common.realtime import set_core_affinity
  from openpilot.common.swaglog import cloudlog

  try:
    set_core_affinity(CORES)
  except Exception:
    cloudlog.event("log_archive_error", what="core affinity")

  daemon = LogArchiveDaemon(Params(), messaging.SubMaster(SERVICES), transport.RsyncRunner(), DeviceEnv(), log=cloudlog)
  daemon.run()


if __name__ == "__main__":
  main()
