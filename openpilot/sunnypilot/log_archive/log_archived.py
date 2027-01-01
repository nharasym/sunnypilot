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
  - otherwise: the request param (one small read), the car facts and the park counter (every tick: the 3 s Park wait), the
    rules pass on every 10th tick and at once when the park counter reaches PARK_TICKS (or a done/stopped/error hold ends);
  - every input is read in its own try/except and falls back to the fail-closed default of its rules.Inputs field;
  - the state param is written on every phase change, after every batch, for every request and as a HEARTBEAT_S heartbeat.
Delete after archiving (LogArchiveDeleteAfterUpload, default off; every delete reads the switches fresh, so no reboot and off = off now):
  - a segment whose batch ended with rsync exit 0 is deleted from the device right after its files were marked, while the session
    is still transferring (a stop leaves it to the sweep);
  - the backlog sweep (segments archived earlier) runs on idle ticks only, never inside a session, and only when the car is
    parked by rule B (ignition off, or 3 consecutive Park ticks), the device is not hot, the archive is fully set up (destination,
    trusted host, key: rules.config_blocker) and only for segments the index shows were sent to the CURRENT destination (user, host,
    port AND path: a server or folder move deletes nothing that only the old one holds; index lines from before r97 have no
    destination and never match): it needs no network, but while driving the flash belongs to
    loggerd and the stock deleter already frees space oldest first. Each tick deletes at most SWEEP_MAX_DELETES directories,
    examines at most SWEEP_MAX_EXAMINED and stops after SWEEP_BUDGET_S,
    so the 1 s tick (request read, park counter) keeps its cadence and driving off ends the sweep within a tick;
  - every delete is archiver.delete_archived(): the checks are made on the disk right then. A failed delete is logged (rate
    limited) and never fails or stalls anything; LogArchiveStats gains deleted_after_archive(+_bytes) once something was deleted.
Send order (HL-FEAT(log-archive-order)): all logs, then all low-res video (LogArchiveIncludeQcamera), then all HD video, each
  oldest first; before each chunk of video, whatever finished meanwhile and belongs to an earlier step goes first. The low-res
  video is an item of its own in "n of total", and is also sent for segments whose logs went earlier without it.
HD video (HL-FEAT(log-archive-video), LogArchiveIncludeVideo, default off; read where the low-res video switch is read):
  - the last step of the send order: it waits for every log and low-res video, also for those that finish while it is going
    up (the car records on while parked with the engine on);
  - with delete after archiving on, a segment goes only once its video is on the server too; with the video switch off
    nothing of it is sent and a segment whose video is not on the server stays (HL-FEAT(hd-keep)) until the switch is on again, or
    until the stock deleter needs the space (oldest first, below 10 % free);
  - a segment's video is one more item in a session's "n of total"; the pending count stays in segments.
Send over cellular (HL-FEAT(log-archive-cell); the request "sync_cell" from the device page's button):
  - nothing ever goes over cellular by itself. One press allows ONE session, which must start within rules.CELL_GRANT_S, and only
    while the default route is cellular, the home tunnel reports connected (its own state param, at most STATE_STALE_S old) and
    everything else a session needs holds (set up, switched on, parked, not hot, something to send);
  - the connection is tied to the tunnel's interface (BindInterface), so it cannot leave over the bare cellular link; the session
    stops within a tick when the tunnel is no longer up, and does not resume by itself;
  - HD video never goes over cellular: such a session sends logs (and low-res video by its switch) only.
A chosen Wi-Fi away from home (HL-FEAT(log-archive-away); a phone's hotspot):
  - the home tunnel's own state says whether this Wi-Fi is one it trusts. On one it does not, the server is reached only through the
    tunnel: the archive waits until it is connected and ties its connection to the tunnel's interface, by itself, no press;
  - logs and low-res video (by its switch) only: HD video stays for a trusted Wi-Fi, still counted as pending;
  - a tunnel that drops stops the session, and it goes on by itself once the tunnel is back;
  - tunnel switched off, not set up, faulty, or its state old or unreadable: the connection is tied to the Wi-Fi, as at home.
The car's Wi-Fi router away from home (HL-FEAT(archive-road), car_router.on_the_road):
  - it leads over its modem's mobile data, and home answers there too, through the router's own tunnel. So nothing goes by itself: as on the
    device's own mobile data one press of "send over cellular" allows one session, never with HD video;
  - not known to be at home counts as away: no word from car_routerd, an old one, an unreadable one;
  - the connection is tied to the Wi-Fi, or to the device's own tunnel while that is switched on;
  - a session begun at home stops within a tick when the car is no longer there, and the other way round.
The decisions themselves are rules.py (pure); the realdata scan, marks and the index are archiver.py; argv, child process, keys
and netinfo are transport.py.
"""
import dataclasses
import fcntl
import os
import sys
import time
from collections.abc import Callable

from openpilot.sunnypilot.car_router import rules as car_router
from openpilot.sunnypilot.home_tunnel import rules as tunnel_rules
from openpilot.sunnypilot.log_archive import archiver, rules, status_text, transport
from openpilot.sunnypilot.log_archive.rules import Code, Phase, Reason

STATE_KEY = "LogArchiveState"
STATS_KEY = "LogArchiveStats"
REQUEST_KEY = "LogArchiveRequest"
ENABLED_KEY = "LogArchiveEnabled"
QCAMERA_KEY = "LogArchiveIncludeQcamera"
VIDEO_KEY = "LogArchiveIncludeVideo"
# HL-FEAT(log-archive-away): what the home tunnel says while it is wanted, so on any network it does not trust. Not FAULT: it is
# also said on a trusted Wi-Fi (leftovers of the guard), where the server must stay reachable directly
TUNNEL_WANTED = (tunnel_rules.TRYING, tunnel_rules.CONNECTED)
TUNNEL_STATE_KEY = "HomeTunnelState"   # HL-FEAT(log-archive-cell): the home tunnel's own published state
DELETE_KEY = "LogArchiveDeleteAfterUpload"
DESTINATION_KEY = "LogArchiveDestination"
PUBLIC_KEY_KEY = "LogArchivePublicKey"

CORES = [0, 1]               # 2.4.1: pandad sits on core 3, the encoder/sensor IRQs on core 2; the rsync/ssh child inherits this
SERVICES = ["deviceState", "carState", "pandaStates"]
CAR_FRESH_S = 0.5            # DECISIONS: carState updated this tick or within the last 0.5 s
LOG_EVERY_S = 60.0           # a repeating read failure is logged at most once a minute
STATS_VERSION = 1
SWEEP_MAX_DELETES = 4        # delete after archiving: segment directories removed per idle tick (600 directories = 2.5 minutes)
SWEEP_MAX_EXAMINED = 25      # ... directories looked at per idle tick (a listing + a few xattr reads each)
SWEEP_BUDGET_S = 0.5         # ... and no new directory is started once a tick's sweep has run this long
LOG_TRIES = 2                # HL-FEAT(log-archive-order): a log or low-res batch is sent at most this often in one session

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

  def car_router(self) -> tuple[car_router.Router | None, dict | None]:
    """HL-FEAT(archive-road): the owner's file about the car's Wi-Fi router, and what car_routerd last said"""
    return car_router.usable(), car_router.read()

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
  done: int = 0              # segments really archived (exit 0, marked)
  done_bytes: int = 0
  handled: int = 0           # archived + vanished: the position of the counter ("n of total")
  shown: int = 0             # segments of the chunk in flight that the live counter shows as finished (display only)
  shown_bytes: int = 0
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
    self._delete_after = False   # LogArchiveDeleteAfterUpload as last read (fail closed: unread = off); _sweep and _delete_batch re-read it
    self._qcam = True            # LogArchiveIncludeQcamera as last read (True = the stricter delete check); the delete paths re-read it
    self._video = True           # LogArchiveIncludeVideo as last read (True = the stricter delete check); the delete paths re-read it
    self._sent_cache: tuple | None = None   # ((index size, mtime_ns, destination identity), {segment: {file: sizes}} sent to it)
    self._probe_away = False
    self._probe_road = False
    self._cell_failed: str | None = None    # why the press in force has not started a session yet (its last server check)
    self._cell_until: float | None = None   # HL-FEAT(log-archive-cell): a "send over cellular" press is in force until this (monotonic)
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
    # HL-FEAT(log-archive-cell): on cellular, only with a press in force (or the session it started still running) and the tunnel up
    cell_ok = False
    if rules.is_cell(network) and (self._cell_press_live() or self.mem.session_cell):
      cell_ok = self._tunnel_up()
      if cell_ok:
        self._iface = tunnel_rules.IFACE   # the connection is tied to the tunnel: it cannot leave over the bare cellular link
    self._net["cell_ok"] = cell_ok
    # HL-FEAT(log-archive-away): on a Wi-Fi the home tunnel does not trust, the server is behind the tunnel
    tunnel = self._tunnel_state() if network == rules.NET_WIFI else None
    self._net["away"] = tunnel in TUNNEL_WANTED
    self._net["tunnel_up"] = tunnel == tunnel_rules.CONNECTED
    if self._net["away"]:
      self._iface = tunnel_rules.IFACE   # never the Wi-Fi itself, also while the tunnel is still down
    if network != rules.NET_WIFI:
      self._net["ssid"] = None
    elif with_ssid:
      try:
        self._net["ssid"] = self.env.ssid()
      except Exception:
        self._net["ssid"] = None   # a Wi-Fi reset removes the wpa control socket
        self._log_limited("ssid")
    self._net["road"] = network == rules.NET_WIFI and self._on_the_road(self._net.get("ssid"))   # HL-FEAT(archive-road)
    if self._net["road"] and (self._cell_press_live() or self.mem.session_cell):
      self._net["cell_ok"] = True

  def _cell_press_live(self) -> bool:
    return self._cell_until is not None and self.mono() < self._cell_until

  def _on_the_road(self, ssid: str | None) -> bool:
    """HL-FEAT(archive-road): on the car's router and not known to be at home. A look that fails counts as that"""
    try:
      router, state = self.env.car_router()
      return car_router.on_the_road(ssid, router, state, self.mono())
    except Exception:
      self._log_limited("car router")
      return True

  def _tunnel_up(self) -> bool:
    """HL-FEAT(log-archive-cell): the home tunnel's own state says connected, and said so recently. Anything else, an unreadable
    state included, is down."""
    return self._tunnel_state() == tunnel_rules.CONNECTED

  def _tunnel_state(self) -> str | None:
    """what the home tunnel last said about itself; None when that is old, missing or unreadable"""
    try:
      st = self.params.get(TUNNEL_STATE_KEY)
      if not isinstance(st, dict) or not isinstance(st.get("state"), str):
        return None
      t = st.get("t")
      fresh = isinstance(t, (int, float)) and not isinstance(t, bool) and 0.0 <= self.mono() - t < tunnel_rules.STATE_STALE_S
      return st["state"] if fresh else None
    except Exception:
      self._log_limited("tunnel state")
      return None

  def _sendable(self) -> list[archiver.Batch]:
    """what a session on this tick's network sends: everything, or on a cellular run or away from home everything but HD video"""
    if self._net.get("cell_ok") or self.mem.session_cell or self._net.get("away") or self.mem.session_away or self._net.get("road"):
      return [b for b in self._pending if b.kind != archiver.KIND_VIDEO]
    return list(self._pending)

  def _read_pending(self) -> None:
    """rule E: the incremental realdata scan (2.4.6); an error = nothing pending"""
    self._delete_after = self._read_delete_switch()   # first and alone: a failing read below must never leave a stale True (F1)
    try:
      self._make_archiver()
      if self.archiver is None:
        raise RuntimeError("no archiver")
      started = bool(self._car.get("started", False))
      route = self.params.get("CurrentRoute")
      qcam = self._qcam = bool(self.params.get_bool(QCAMERA_KEY))
      video = self._video = bool(self.params.get_bool(VIDEO_KEY))
      counting = rules.config_blocker(self._inputs()) is None   # rule A: the counter only counts what we meant to send (reviewA F3)
      self._pending = self.archiver.pending(started, route if isinstance(route, str) else None, qcam, count_deleted=counting,
                                            include_video=video)
      self._note_deleted()
    except Exception:
      self._pending = []
      self._qcam = True
      self._video = True
      self._log_limited("pending scan")

  def _read_delete_switch(self) -> bool:
    try:
      return bool(self.params.get_bool(DELETE_KEY))
    except Exception:
      self._log_limited("delete switch")
      return False

  def _inputs(self) -> rules.Inputs:
    c, car, net = self._cfg, self._car, self._net
    summary = archiver.summarize(self._sendable(), 0)
    # HL-FEAT(log-archive-away): what stays behind here is still pending, for the status
    waiting = archiver.summarize(self._pending, 0) if net.get("away") or net.get("road") else summary
    self.inp = rules.Inputs(
      now=self.mono(),
      enabled=c.get("enabled", False), destination=c.get("destination"), allowed=c.get("allowed", ()),
      key_present=c.get("key_present", False), known_hosts=c.get("known_hosts", ""), binaries_ok=c.get("binaries_ok", False),
      missing_binaries=c.get("missing_binaries", ()),
      device_fresh=car.get("device_fresh", False), started=car.get("started", False), ignition=car.get("ignition"),
      car_fresh=car.get("car_fresh", False), car_valid=car.get("car_valid", False), gear_park=car.get("gear_park", False),
      standstill=car.get("standstill", False), park_ticks=self.park_ticks,
      network=net.get("network"), ssid=net.get("ssid"), cell_ok=bool(net.get("cell_ok", False)),
      away=bool(net.get("away", False)), tunnel_up=bool(net.get("tunnel_up", False)), road=bool(net.get("road", False)),
      pending_segments=summary["segments"], pending_bytes=summary["bytes"],
      held_segments=waiting["segments"] - summary["segments"], held_bytes=waiting["bytes"] - summary["bytes"],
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
    self._sweep()
    self._maybe_write_state()

  def _rules_pass(self) -> None:
    self._read_config()
    self._read_network(with_ssid=True)
    self._read_pending()
    inp = self._inputs()
    if self._cell_until is not None and (rules.blocker(inp) is not None or not inp.cell_ok):
      # HL-FEAT(log-archive-cell): a press is good only while everything a session needs keeps holding. The car left Park, the
      # tunnel dropped, there is nothing left to send, Wi-Fi is back: the press is over, and a later moment needs a new one.
      inp = self._end_press(rules.blocker(inp))
    d = rules.decide(inp, self.mem)
    self.mem = d.mem
    if d.probe:
      self._maybe_write_state(force=True)   # "checking the server"
      code, detail = self._probe(inp, test=False)
      self.mem = rules.on_probe(self.mem, code, self.mono(), detail)
      if inp.cell_ok and code != Code.ABORTED:   # aborted = something else stopped holding: the next pass says what
        self._cell_failed = None if code == Code.OK else status_text.cell_failed_text(code, detail)
        self._answer_press(code == Code.OK, self._cell_failed or status_text.CELL_SENDING)
      if self.mem.armed:
        d = rules.decide(self._inputs(), self.mem)
        self.mem = d.mem
    if d.start:
      self._run_session()

  def _answer_press(self, ok: bool, text: str) -> None:
    """HL-FEAT(log-archive-cell): what became of the press the button already got an answer to: the same request (same seq) with
    the new text, which the button keeps showing. A request made since then is never overwritten."""
    req = self.request
    if req is None or req.get("name") != rules.REQUEST_SYNC_CELL or (req.get("ok"), req.get("text")) == (ok, text):
      return
    self.request = {**req, "ok": ok, "text": text}
    self._maybe_write_state(force=True)

  def _end_press(self, blocked: tuple[str, str, str | None] | None) -> rules.Inputs:
    """the press in force is over without a session: say why. Its time ran out: the last server check's answer; else the first
    thing that no longer holds. -> the inputs without the press"""
    lapsed = not self._cell_press_live()
    failed, self._cell_failed = self._cell_failed, None
    self._cell_until = None
    self._net["cell_ok"] = False
    inp = self._inputs()
    if not (lapsed and failed):
      why = rules.cell_request_blocker(inp, inp.tunnel_up or rules.is_cell(inp.network) and self._tunnel_up()) or (blocked[1:] if blocked else None)
      failed = status_text.cell_failed_text(*why) if why else "not possible now"
    self._answer_press(False, failed)
    return inp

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
    # HL-FEAT(log-archive-cell): the probe before a cellular run is judged like that run (cellular + tunnel up, or it is aborted)
    mem = dataclasses.replace(self.mem, session_cell=True) if rules.is_cell(inp.network) and inp.cell_ok else self.mem
    if self._probe_road:   # HL-FEAT(archive-road): the same on the car's router, and one that began at home is over away from it
      mem = dataclasses.replace(mem, session_cell=True, session_road=True)
    if self._probe_away:   # HL-FEAT(log-archive-away): the same for a probe that began through the tunnel on a Wi-Fi
      mem = dataclasses.replace(mem, session_away=True)
    return rules.stop_reason(inp, mem) is not None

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
    self._probe_away = inp.network == rules.NET_WIFI and inp.away
    self._probe_road = inp.road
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
      elif name == rules.REQUEST_SYNC_CELL:
        if in_session:
          self._set_request(name, True, "archiving now")
        else:
          self._sync_cell(name)
    except Exception:
      self._log_limited(f"request {name}")
      self._set_request(name, False, "request failed")
    self._maybe_write_state(force=True)

  def _test(self, name: str) -> None:
    """"test connection": setup without the switch, rule C, then the probe at once in either retry tier. An untrusted host gets a
    TCP connect and a keyscan (no ssh that could only fail) and its key is published as pending_trust for the slide."""
    self._read_config()
    self._read_network(with_ssid=True)
    # HL-FEAT(log-archive-cell): a "send over cellular" press is for one archive session, never for a test: on cellular the test
    # is refused as it always was (keyscan and ssh only ever run on a chosen Wi-Fi)
    inp = dataclasses.replace(self._inputs(), cell_ok=False)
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

  def _sync_cell(self, name: str) -> None:
    """HL-FEAT(log-archive-cell): "send over cellular". One press = at most one session, and only if everything it needs holds
    right now: set up, switched on, parked, not hot, on cellular, the home tunnel up, logs to send. The answer is why it will not
    run, or that it starts (this tick's rules pass, right after, probes the server through the tunnel and begins)."""
    self._cell_until = None                     # a new press never rides on an older one
    self._cell_failed = None
    self._read_config()
    self._read_network(with_ssid=True)          # no press in force: cell_ok is False here, as cell_request_blocker wants
    self._read_pending()
    inp = self._inputs()
    logs = [b for b in self._pending if b.kind != archiver.KIND_VIDEO]
    inp = dataclasses.replace(inp, pending_segments=archiver.summarize(logs, 0)["segments"])
    blocked = rules.cell_request_blocker(inp, inp.tunnel_up or rules.is_cell(inp.network) and self._tunnel_up())
    if blocked is not None:
      only_video = blocked[0] == Reason.NOTHING_PENDING and bool(self._pending)
      self._set_request(name, False, "HD video waits for Wi-Fi" if only_video else status_text.reason_text(*blocked))
      return
    self._cell_until = self.mono() + rules.CELL_GRANT_S
    self._rules_now = True
    self.log.event("log_archive_cell_press")
    self._set_request(name, True, status_text.CELL_SENDING)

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

  def _meta(self, dest: rules.Destination) -> dict:
    meta = {"host": dest.host, "dest": rules.dest_identity(dest), "commit": None, "release": None, "dongle": self._dongle()}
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
    """HL-FEAT(log-archive-chunks): one rsync per CHUNK of segments (r95: archiver.make_chunks) over the pending snapshot; the stop check every ~1 s (inside the
    child's wait and between chunks); exit 0 = per segment index line then marks, then stats; exit 24 = counted (the chunk's other
    segments are sent again at once); any other failure ends the session in error and marks nothing of that chunk. After the queue
    drained: one index-only push, then done."""
    batches = self._sendable()   # HL-FEAT(log-archive-cell): a cellular run never takes HD video
    dest = rules.parse_destination(self.inp.destination)
    if dest is None or not batches or self.archiver is None or self._iface is None:   # no wlan iface = no BindInterface: never start
      self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
      self._cell_until = None
      self._net["cell_ok"] = False
      self._maybe_write_state(force=True)
      return
    cfg = self._transport_config(dest)
    meta = self._meta(dest)
    s = self.session = _Session(started_ts=self.wall(), t0=self.mono(), total=len(batches), bytes_total=sum(b.bytes for b in batches))
    self.log.event("log_archive_session_start", segments=s.total, bytes=s.bytes_total)
    try:
      if self._run_chunks(s, batches, cfg, meta, dest) and self.mem.phase == Phase.TRANSFERRING:
        res = transport.push_index(cfg, self.runner, should_stop=self._session_tick)
        if res.exit_code != 0 and not res.aborted:
          self.log.event("log_archive_index_push_failed", code=rules.classify_result(res.exit_code, res.stderr, True))
        if self.mem.phase == Phase.TRANSFERRING:
          self.mem = rules.on_done(self.mem, self.mono())
    finally:
      if self.mem.phase == Phase.TRANSFERRING:   # an exception escaped: never leave the phase stuck in transferring
        self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
      self.session = None
      self._cell_until = None   # HL-FEAT(log-archive-cell): one press, one session, however it ended
      self._net["cell_ok"] = False   # ... so what is counted as pending from here on is everything again, HD video included
      try:
        self._inputs()   # the pending count from the pruned queue: the done / stopped write must not show the pre-session count
      except Exception:
        self._log_limited("inputs")
      if self.mem.ended_cell and self.mem.phase == Phase.DONE:   # HL-FEAT(log-archive-cell)
        self._answer_press(True, status_text.CELL_SENT)
      elif self.mem.ended_cell and self.mem.phase in (Phase.STOPPED, Phase.ERROR):
        self._answer_press(False, status_text.cell_failed_text(self.mem.reason, self.mem.detail))
      self.log.event("log_archive_session_end", phase=self.mem.phase, reason=self.mem.reason, segments=s.done, bytes=s.done_bytes)
      self._maybe_write_state(force=True)

  def _show(self, s: _Session, name: str | None) -> None:
    """The state's transfer block from the session's counters: n = the next position, bytes = archived + the live counter's share."""
    done_bytes = s.done_bytes + s.shown_bytes
    elapsed = self.mono() - s.t0
    speed = done_bytes / elapsed if elapsed > 0 and done_bytes > 0 else s.speed_bps
    self.transfer = rules.transfer_block(s.started_ts, name, s.handled + s.shown + 1, s.total, done_bytes, s.bytes_total, speed)

  def _drop_pending(self, batch: archiver.Batch) -> None:
    """off the status queue: this batch only (a segment's video batches stay when its log batch is done, and the other way round)"""
    self._pending = [p for p in self._pending if (p.name, p.kind) != (batch.name, batch.kind)]

  def _new_earlier(self, s: _Session, queue: list[list[archiver.Batch]], tries: dict[tuple[str, str], int]) -> list[archiver.Batch]:
    """HL-FEAT(log-archive-order): the batches of the steps before the queue's next one (logs; before HD video low-res video
    too) that are pending on the disk right now and not waiting in this session's queue: segments that finished while video
    was going up, and files of this session that did not get marked (a file that grew during its send, a file rsync reported vanished). They join the session and are sent before the next chunk of video; a
    batch is taken at most LOG_TRIES times in a session, so files that keep failing cannot hold the video back for ever. Any
    failure = none (the next session finds them)."""
    mine = list(self._pending)         # the status queue as this session left it
    try:
      if self.archiver is not None:
        self.archiver.invalidate()     # look at the disk now: a segment that finished a moment ago must not wait a minute behind video
      self._read_pending()             # a scan that failed leaves an empty queue (and has logged it)
      queued = {(b.name, b.kind) for chunk in queue for b in chunk}
      earlier = archiver.KIND_ORDER[:archiver.KIND_ORDER.index(queue[0][0].kind)]
      fresh = [b for b in self._pending if b.kind in earlier and (b.name, b.kind) not in queued
               and tries.get((b.name, b.kind), 0) < LOG_TRIES]
      if not self._pending:
        self._pending = mine           # the session still has video to send: the status must not say "nothing waiting"
      for b in fresh:
        tries[(b.name, b.kind)] = tries.get((b.name, b.kind), 0) + 1
      s.total += len(fresh)
      s.bytes_total += sum(b.bytes for b in fresh)
      return fresh
    except Exception:
      self._pending = mine
      self._log_limited("new earlier batches")
      return []

  def _run_chunks(self, s: _Session, batches: list[archiver.Batch], cfg, meta: dict, dest) -> bool:
    """True when every chunk went through (the queue drained); False when the session ended early (stop, failure)."""
    tries = {(b.name, b.kind): 1 for b in batches}
    queue = archiver.make_chunks(batches)
    while queue:
      if queue[0][0].kind != archiver.KIND_LOGS:
        fresh = self._new_earlier(s, queue, tries)
        # a video switch that went off (the scan just made read both; a failed read leaves them on): what is queued of it stays here
        off = {k for k, on in ((archiver.KIND_LOWRES, self._qcam), (archiver.KIND_VIDEO, self._video)) if not on}
        if off:
          dropped = [b for chunk in queue for b in chunk if b.kind in off]
          queue = [chunk for chunk in queue if chunk[0].kind not in off]
          s.total -= len(dropped)
          s.bytes_total -= sum(b.bytes for b in dropped)
          self._pending = [p for p in self._pending if p.kind not in off]   # ... and is no longer waiting, as the status counts it
        if fresh:
          queue = archiver.make_chunks(fresh) + queue   # in KIND_ORDER: what finished meanwhile, what is not yet marked
        if not queue:
          break
      chunk = queue.pop(0)
      remaining = list(chunk)
      while remaining:
        if self.mono() - self._last_tick >= rules.TICK_S and self._session_tick():
          self._ensure_stopped()
        if self.mem.phase != Phase.TRANSFERRING:
          return False
        s.shown, s.shown_bytes = 0, 0
        self._show(s, remaining[0].name)
        self._maybe_write_state()   # not forced: the session's first chunk writes (phase change), later ones ride the post-batch write
        progress = archiver.ChunkProgress(remaining)

        def stop_check(progress=progress, first=remaining) -> bool:
          stop = self._session_tick()   # the stop check FIRST and alone; the counter only after it
          try:
            n = progress.finished()
            if n != s.shown:
              s.shown, s.shown_bytes = n, progress.finished_bytes()
              self._show(s, first[min(n, len(first) - 1)].name)
              self._maybe_write_state(force=True)
          except Exception:
            self._log_limited("progress")
          return stop

        out = archiver.transfer_chunk(self.archiver, remaining, cfg, self.runner, meta, should_stop=stop_check,
                                      batch_list=self.batch_list, on_line=progress.feed,
                                      still_valid=lambda: self._dest_now() == meta.get("dest"))
        s.shown, s.shown_bytes = 0, 0
        if out.moved:   # HL-FIX(log-archive-dest-scope): sent to the old server, nothing recorded; the next idle tick starts over on the new one
          self._show(s, None)
          self.log.event("log_archive_destination_changed")
          if self.mem.phase == Phase.TRANSFERRING:
            self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
          return False
        for b in out.gone:   # the deleter took them: counted once each by the archiver, off the queue, not an error
          self._drop_pending(b)
          s.handled += 1
          self._note_deleted()
          self.log.event("log_archive_vanished")
        if out.completed:
          for b in out.batches:
            self._drop_pending(b)
            self._delete_batch(b, meta.get("dest"))   # before _batch_done: its one stats write carries the delete counters too
            self._batch_done(s, b)
          remaining = []
          continue
        if out.vanished:
          if not out.gone:   # exit 24 with every file still there: the queue is rescanned, the chunk is not retried
            for b in out.batches:
              self._drop_pending(b)
              s.handled += 1
            self._note_deleted()
            self.log.event("log_archive_vanished")
          remaining = list(out.batches) if out.retry else []
          self._show(s, remaining[0].name if remaining else None)
          continue
        if out.result is None:   # every batch of the chunk was already gone
          remaining = []
          self._show(s, None)
          continue
        self._show(s, None)   # nothing of this chunk was marked: the block shows what is really done, not the live counter
        if self.mem.phase != Phase.TRANSFERRING:
          return False    # our own stop check aborted the child
        code = rules.classify_result(out.result.exit_code, out.result.stderr, True)
        if code == Code.ABORTED:
          self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())
        else:
          detail = rules.error_detail(code, out.result.stderr, dest.host)
          self.mem = rules.on_failure(self.mem, code, self.mono(), detail)
          self.last = {**self.last, "error": code, "error_ts": self.wall()}
          self._write_stats()
        self.log.event("log_archive_batch_failed", code=code)
        return False
    return True

  def _ensure_stopped(self) -> None:
    if self.mem.phase == Phase.TRANSFERRING:
      self.mem = rules.on_stopped(self.mem, Reason.CHECK_FAILED, self.mono())

  def _batch_done(self, s: _Session, batch: archiver.Batch) -> None:
    s.done += 1
    s.handled += 1
    s.done_bytes += batch.bytes
    elapsed = self.mono() - s.t0
    s.speed_bps = s.done_bytes / elapsed if elapsed > 0 and s.done_bytes > 0 else s.speed_bps
    self.last = {**self.last, "ok_ts": self.wall(), "segments": s.done, "bytes": s.done_bytes}
    if batch.kind == archiver.KIND_VIDEO:   # HL-FEAT(log-archive-video): its own lifetime counters (the keys appear with the first video sent)
      self.stats["video_segments"] = int(self.stats.get("video_segments") or 0) + 1
      self.stats["video_bytes"] = int(self.stats.get("video_bytes") or 0) + batch.bytes
    else:
      if batch.kind == archiver.KIND_LOGS:   # low-res video adds bytes only: its segment was counted with its logs
        self.stats["segments"] = int(self.stats.get("segments") or 0) + 1
      self.stats["bytes"] = int(self.stats.get("bytes") or 0) + batch.bytes
    self.stats["last_ok_ts"] = self.last["ok_ts"]
    self._write_stats()
    # handled + 1 = the next segment in flight, so a stop in the gap reports `handled` done (status_text: "<n> of <total> done")
    self._show(s, batch.name)
    self._inputs()   # the pruned queue's pending count goes into this write
    self._maybe_write_state(force=True)

  # -- HL-FEAT(log-archive-delete): delete after archiving (r91) -----------------------------------------------------------------------------------------

  def _live_route(self, started: bool) -> str | None:
    """CurrentRoute for the live-segment rule; only read while started (it raises to its caller: no route = no delete)."""
    if not started:
      return None
    route = self.params.get("CurrentRoute")
    return route if isinstance(route, str) and route else None

  def _dest_now(self) -> str | None:
    """HL-FIX(log-archive-dest-scope): identity of the destination as the param holds it right now (fresh read; None = unreadable or invalid)."""
    dest = rules.parse_destination(self.params.get(DESTINATION_KEY))
    return rules.dest_identity(dest) if dest is not None else None

  def _delete_batch(self, batch: archiver.Batch, sent_to: str | None = None) -> None:
    """The segment whose batch just completed (exit 0, index line, marks). Both switches are read now, not at the session start.
    `sent_to` = the identity of the destination it was sent to: a different destination NOW = no delete (r97).
    Nothing is written here: the caller's stats write follows."""
    try:
      if batch.immediate or self.archiver is None or self.mem.phase != Phase.TRANSFERRING or not self._car.get("device_fresh", False):
        return
      if sent_to is None or self._dest_now() != sent_to:
        return
      self._delete_after = self._read_delete_switch()   # also what the sweep of this tick goes by: off mid-session = off now
      if not self._delete_after:
        return
      started = bool(self._car.get("started", False))
      self._qcam = bool(self.params.get_bool(QCAMERA_KEY))   # fresh, and what this tick's sweep goes by (F2)
      self._video = bool(self.params.get_bool(VIDEO_KEY))    # fresh too: on = the segment stays until its video is on the server
      proof = self._sent_proof(sent_to)   # HL-FIX(log-archive-dest-scope): the marks alone say nothing about WHICH server got a file
      if not proof:
        return
      out = self.archiver.delete_archived(batch.name, started, self._live_route(started), self._qcam, only=proof,
                                          include_video=self._video)
      self._count_deleted("batch", int(out.deleted), out.bytes, int(out.error is not None), out.error)
    except Exception:
      self._log_limited("delete after upload")

  def _sent_proof(self, dest_id: str) -> dict[str, dict[str, frozenset[int]]] | None:
    """What the archive index shows was pushed to `dest_id` (rules.dest_identity of the CURRENT destination: user, host, port AND path):
    {segment name: {file name: the sizes it was sent at}}, the union over every index line of that destination (a segment sent in two
    pieces has two lines). HL-FIX(log-archive-dest-scope), r97: r95 kept a name when ANY line had the host, so a qlog marked for
    server A plus an rlog sent to server B counted as whole for B. Lines without a "dest" key (written before r97) never match: a host
    alone cannot prove the same folder. Cached until the index file changes; None = the index cannot be read (nothing is deleted)."""
    idx = self.archiver.index if self.archiver is not None else None
    if idx is None:
      return None
    try:
      st = os.stat(idx.path)
    except OSError:
      return None
    key = (st.st_size, st.st_mtime_ns, dest_id)
    if self._sent_cache is not None and self._sent_cache[0] == key:
      return self._sent_cache[1]
    proof: dict[str, dict[str, set[int]]] = {}
    for ln in idx.lines():
      if ln.get("dest") != dest_id or not isinstance(ln.get("route"), str) or not isinstance(ln.get("seg"), int):
        continue
      files = ln.get("files")
      if not isinstance(files, dict):
        continue
      per = proof.setdefault(f"{ln['route']}--{ln['seg']}", {})
      for fname, size in files.items():
        if isinstance(fname, str) and isinstance(size, int) and not isinstance(size, bool):
          per.setdefault(fname, set()).add(size)
    frozen = {n: {f: frozenset(s) for f, s in per.items()} for n, per in proof.items()}
    self._sent_cache = (key, frozen)
    return frozen

  def _sweep(self) -> None:
    """One bounded piece of the backlog sweep, on an idle tick (see the module docstring for when and why). A delete cannot be taken
    back, so nothing here goes by the rules pass's copies (up to 10 ticks old, older when a read before them failed): the three
    switches and the destination are read now, and any failed read means no sweep this tick."""
    if not self._delete_after or self.archiver is None:
      return
    try:
      inp = self.inp
      if inp.thermal != rules.THERMAL_OK or rules.park_blocker(inp) is not None:
        return
      self._delete_after = self._read_delete_switch()
      if not self._delete_after:
        return
      self._read_config()   # the archive switch, destination, networks, key and known_hosts as they are now (a few small reads)
      inp = self._inputs()
      if rules.config_blocker(inp) is not None:   # switch off / destination missing or untrusted / no key: not set up, nothing goes
        return
      self._qcam = bool(self.params.get_bool(QCAMERA_KEY))   # a raise = no sweep this tick
      self._video = bool(self.params.get_bool(VIDEO_KEY))    # the same
      dest = rules.parse_destination(self.params.get(DESTINATION_KEY))
      only = self._sent_proof(rules.dest_identity(dest)) if dest is not None else None
      if not only:   # None (no index / no destination) or empty (nothing was ever sent to this destination): nothing can be proven
        return
      t0 = self.mono()
      out = self.archiver.sweep_archived(inp.started, self._live_route(inp.started), self._qcam, SWEEP_MAX_DELETES, SWEEP_MAX_EXAMINED,
                                         should_stop=lambda: self.mono() - t0 >= SWEEP_BUDGET_S, only=only, include_video=self._video)
      if self._count_deleted("sweep", out.deleted, out.bytes, out.failed, out.error):
        self._write_stats()
    except Exception:
      self._log_limited("delete sweep")

  def _count_deleted(self, source: str, segments: int, nbytes: int, failed: int, error: str | None) -> bool:
    """The persisted counters (the keys appear with the first delete) and one event per pass that deleted something; a pass
    that only failed is logged at most once every LOG_EVERY_S. True when the stats changed."""
    changed = segments > 0 or nbytes > 0
    if changed:
      self.stats["deleted_after_archive"] = int(self.stats.get("deleted_after_archive") or 0) + segments
      self.stats["deleted_after_archive_bytes"] = int(self.stats.get("deleted_after_archive_bytes") or 0) + nbytes
    now = self.mono()
    if segments > 0:
      self.log.event("log_archive_deleted", source=source, segments=segments, bytes=nbytes, failed=failed)
    elif failed > 0 and now - self._log_ts.get("delete failed", -1e9) >= LOG_EVERY_S:
      self._log_ts["delete failed"] = now
      self.log.event("log_archive_delete_failed", source=source, failed=failed, error=error)   # the kind only, never a path
    return changed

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
                             host_fingerprint=self.host_fp, pending_trust=trust, request=self.request,
                             hd_kept=self.archiver.hd_kept if self.archiver is not None and self._delete_after else 0)   # HL-FEAT(hd-keep)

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


def acquire_instance_lock(path: str) -> int | None:
  """One watcher at a time (two would share the batch list and mark each other's segments, DL-7). Returns the fd to keep open, None
  when another process holds the lock, -1 when the lock file cannot be opened (not a reason to stop archiving)."""
  try:
    os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
  except OSError:
    return -1
  try:
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
  except OSError:
    os.close(fd)
    return None
  return fd


def main() -> None:
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  from openpilot.common.realtime import set_core_affinity
  from openpilot.common.swaglog import cloudlog

  try:
    set_core_affinity(CORES)
  except Exception:
    cloudlog.event("log_archive_error", what="core affinity")

  lock = acquire_instance_lock(os.path.join(transport.SCRATCH_DIR, "watcher.lock"))
  if lock is None:
    cloudlog.event("log_archive_error", what="already running")
    return

  daemon = LogArchiveDaemon(Params(), messaging.SubMaster(SERVICES), transport.RsyncRunner(), DeviceEnv(), log=cloudlog)
  daemon.run()
  del lock   # held (and the flock with it) until the daemon returns


if __name__ == "__main__":
  main()
