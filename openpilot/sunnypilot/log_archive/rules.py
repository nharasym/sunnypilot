"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): the pure decision layer of the log archive watcher (plan 2.4.2-2.4.10).

Stdlib only: no openpilot import, no subprocess, no file or socket access. log_archived.py gathers the facts once per 1 s tick
(each input in its own try/except, falling back to the fail-closed default of its Inputs field), threads one Memory through
decide() and the on_* helpers, and writes build_state() into the LogArchiveState param. The UI turns that dict into text with
status_text.py. Rule letters are the ones of plan 1.6: A configured, B parked, C chosen Wi-Fi, D server ok, E work pending,
F not hot.
"""
import base64
import dataclasses
import hashlib
import hmac
import re

# --- timing (seconds unless the name says ticks) ---
TICK_S = 1.0             # the daemon's tick: request read + stop check while a transfer runs + the park counter
RULES_EVERY_TICKS = 10   # the rules pass runs on every 10th tick (the 10 s cadence) ...
PARK_TICKS = 3           # ... and at once on the tick the park counter reaches 3 consecutive 1 s ticks
QUIET_S = 10             # a segment is pending only when every payload file is older than this (rotation window, 2.4.6)
CONNECT_S = 5            # the probe's TCP connect timeout and ssh ConnectTimeout (5 s to start)
BACKOFF_SSH_S = 60       # an ssh- or rsync-level refusal waits this long before the next probe (2.4.8, second tier)
HOLD_S = 6               # done / stopped / error are held this long so the UI sees them
HEARTBEAT_S = 20         # the state param is rewritten at least this often; must stay well below STALE_UI_S
STALE_UI_S = 30          # the UI greys the status ("watcher not running (reboot)") when ts is older than this
SAVED_NETWORKS_S = 60    # the daemon refreshes saved_networks.json this often
DEFAULT_SPEED_BPS = 10_000_000  # first ETA estimate (the measured pull rate), replaced after the first batch
HANDSHAKE_S = 0.1        # ETA allowance per remaining segment (r95: one ~1 s ssh handshake per chunk of ~10 segments)
DETAIL_MAX = 80          # the 'other' code keeps at most this many characters of stderr in detail
STATE_VERSION = 1

NET_WIFI = "wifi"
NET_ETHERNET = "ethernet"
NET_CELL_PREFIX = "cell"  # 'cell2G' ... 'cell5G'
CELL_GRANT_S = 120       # HL-FEAT(log-archive-cell): a "send over cellular" press is good for one session that starts within this
THERMAL_OK = "ok"        # deviceState.thermalStatus: anything else (overheated, critical, unknown) pauses the archive


class Phase:
  OFF = "off"                    # rule A false
  WAITING = "waiting"            # one of B..E false, or the probe failed
  PROBING = "probing"            # TCP connect + the forced index push
  TRANSFERRING = "transferring"  # a session is running (an rsync child or the gap between two batches)
  DONE = "done"                  # held HOLD_S
  STOPPED = "stopped"            # held HOLD_S, a stop by rule (not a failure)
  ERROR = "error"                # held HOLD_S, a failed batch
  PAUSED = "paused"              # rule F false
  ALL = (OFF, WAITING, PROBING, TRANSFERRING, DONE, STOPPED, ERROR, PAUSED)


HOLD_PHASES = (Phase.DONE, Phase.STOPPED, Phase.ERROR)


class Code:
  """classify_result() codes (plan 2.4.8). Probe failures are also the waiting reason."""
  OK = "ok"
  HOST_KEY_UNKNOWN = "host_key_unknown"
  HOST_KEY_CHANGED = "host_key_changed"
  NO_ED25519 = "no_ed25519"
  AUTH_FAILED = "auth_failed"
  UNREACHABLE = "unreachable"
  SERVER_REFUSED_RSYNC = "server_refused_rsync"
  NOT_WRITABLE = "not_writable"
  SOURCE_VANISHED = "source_vanished"
  ABORTED = "aborted"
  OTHER = "other"
  ALL = (OK, HOST_KEY_UNKNOWN, HOST_KEY_CHANGED, NO_ED25519, AUTH_FAILED, UNREACHABLE, SERVER_REFUSED_RSYNC, NOT_WRITABLE,
         SOURCE_VANISHED, ABORTED, OTHER)


TRANSPORT_CODES = (Code.UNREACHABLE,)                     # tier 1: re-probe at the next 10 s rules pass
BENIGN_CODES = (Code.OK, Code.SOURCE_VANISHED, Code.ABORTED)  # no back-off, no failure line
SSH_LEVEL_CODES = (Code.HOST_KEY_UNKNOWN, Code.HOST_KEY_CHANGED, Code.NO_ED25519, Code.AUTH_FAILED, Code.SERVER_REFUSED_RSYNC,
                   Code.NOT_WRITABLE, Code.OTHER)         # tier 2: BACKOFF_SSH_S


class Reason:
  # phase off (rule A), in the order they are checked
  SWITCH_OFF = "switch_off"
  BINARIES_MISSING = "binaries_missing"
  NO_KEY = "no_key"
  NO_DESTINATION = "no_destination"
  DESTINATION_INVALID = "destination_invalid"
  NO_NETWORK = "no_network"
  NOT_TRUSTED = "not_trusted"
  # phase paused (rule F)
  DEVICE_HOT = "device_hot"
  # phase waiting, rule B
  STARTING = "starting"
  IGNITION_NO_CAR_DATA = "ignition_no_car_data"
  NO_CAR_DATA = "no_car_data"
  DRIVING = "driving"
  NOT_IN_PARK = "not_in_park"
  SETTLING = "settling"
  # phase waiting, rule C
  NOT_WIFI = "not_wifi"
  NOT_WIFI_CELL = "not_wifi_cell"
  NOT_WIFI_WIRED = "not_wifi_wired"
  WIFI_NOT_CHOSEN = "wifi_not_chosen"
  # phase waiting, rule E (shown as "idle")
  NOTHING_PENDING = "nothing_pending"
  # phase waiting, rule D: the Code of the failed probe is the reason
  # phase stopped (a stop by rule while transferring)
  CAR_MOVING = "car_moving"
  CAR_STARTED = "car_started"
  CAR_OFF = "car_off"
  NO_DATA = "no_data"
  NETWORK_LOST = "network_lost"
  CHECK_FAILED = "check_failed"   # the daemon's stop check raised: stop wins (2.4.3 step 1)
  # HL-FEAT(log-archive-cell): a cellular run (one per button press) needs the home tunnel up, from the press to its last byte
  TUNNEL_DOWN = "tunnel_down"
  ON_WIFI = "on_wifi"             # the answer to a press on Wi-Fi: nothing to force
  ROAD = "road"                   # HL-FEAT(archive-road): on the car's router away from home: mobile data, so only after a press of the button
  # HL-FEAT(log-archive-away): on a chosen Wi-Fi away from home everything but HD video went; HD waits for a Wi-Fi the home tunnel trusts
  VIDEO_WAITS = "video_waits"
  # DEVICE_HOT and SWITCH_OFF are reused as stop reasons


# reasons whose detail could only ever be network related: detail is forced to None for them (no SSID in the state, 2.2)
_NO_DETAIL_REASONS = (Reason.NOT_WIFI, Reason.NOT_WIFI_CELL, Reason.NOT_WIFI_WIRED, Reason.WIFI_NOT_CHOSEN, Reason.NO_NETWORK,
                      Reason.NETWORK_LOST, Reason.TUNNEL_DOWN, Reason.ON_WIFI, Reason.ROAD)


# --- destination ---

@dataclasses.dataclass(frozen=True)
class Destination:
  user: str
  host: str
  port: int | None   # None = not given (ssh's 22, no -p)
  path: str

  @property
  def target(self) -> str:
    """the rsync remote argument, user@host:path"""
    return f"{self.user}@{self.host}:{self.path}"


def dest_identity(dest: Destination) -> str:
  """HL-FIX(log-archive-dest-scope): the full identity of an archive destination, user@host:port:path (port 22 when none is given, one
  trailing '/' on the path ignored). The index line carries it and the delete checks compare it: the same host with another path or
  user is ANOTHER destination (r97; r95 compared the host only)."""
  path = dest.path.rstrip("/") or "/"
  return f"{dest.user}@{dest.host}:{dest.port or 22}:{path}"


_USER_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9._-]{0,63}")
_HOST_RE = re.compile(r"[A-Za-z0-9](?:[A-Za-z0-9.-]{0,252}[A-Za-z0-9])?")
_PATH_RE = re.compile(r"/[A-Za-z0-9._/+=,@~-]{0,1023}")


def parse_destination(text) -> Destination | None:
  """`user@host:/path` or `user@host:port:/path`; None when invalid. A user or host may not start with '-' (no option injection
  into ssh), no whitespace or shell characters anywhere, the path is absolute, the port is 1..65535."""
  if not isinstance(text, str) or not text or len(text) > 1200:
    return None
  user, at, rest = text.partition("@")
  if not at or not _USER_RE.fullmatch(user):
    return None
  parts = rest.split(":")
  if len(parts) == 2:
    host, port_text, path = parts[0], None, parts[1]
  elif len(parts) == 3:
    host, port_text, path = parts
  else:
    return None
  if not _HOST_RE.fullmatch(host) or not _PATH_RE.fullmatch(path):
    return None
  port = None
  if port_text is not None:
    if not port_text.isdigit() or len(port_text) > 5:
      return None
    port = int(port_text)
    if not 1 <= port <= 65535:
      return None
  return Destination(user, host, port, path)


def destination_valid(text) -> bool:
  return parse_destination(text) is not None


def dialog_text_valid(text) -> bool:
  """the destination dialog's validator: the empty string is accepted (confirming it clears the destination)"""
  return text == "" or destination_valid(text)


# --- SSIDs ---

_SIMPLE_ESCAPES = {"\\": 0x5C, '"': 0x22, "e": 0x1B, "n": 0x0A, "r": 0x0D, "t": 0x09}


def _bytes_to_ssid(raw: bytes) -> str | None:
  if not raw:
    return None
  # invalid UTF-8 keeps its bytes as \xNN text, so two different SSIDs never collapse into one string
  return raw.decode("utf-8", errors="backslashreplace")


def normalize_ssid(raw) -> str | None:
  """wpa_supplicant STATUS ssid -> the SSID as text, None when empty. wpa_supplicant prints non-printable and non-ASCII bytes as
  \\xNN (plus \\\\, \\", \\e, \\n, \\r, \\t), the rule hardware.py:235-237 decodes; literal non-ASCII text is kept as is."""
  if not isinstance(raw, str) or not raw:
    return None
  out = bytearray()
  i = 0
  while i < len(raw):
    ch = raw[i]
    if ch == "\\" and i + 1 < len(raw):
      nxt = raw[i + 1]
      if nxt == "x" and i + 4 <= len(raw) and re.fullmatch(r"[0-9A-Fa-f]{2}", raw[i + 2:i + 4]):
        out.append(int(raw[i + 2:i + 4], 16))
        i += 4
        continue
      if nxt in _SIMPLE_ESCAPES:
        out.append(_SIMPLE_ESCAPES[nxt])
        i += 2
        continue
    out += ch.encode("utf-8")
    i += 1
  return _bytes_to_ssid(bytes(out))


_KEYFILE_BYTES_RE = re.compile(r"(?:\d{1,3};)+\d{0,3}")
_KEYFILE_ESCAPES = {"s": " ", "n": "\n", "t": "\t", "r": "\r", "\\": "\\"}


def keyfile_ssid(text) -> str | None:
  """the `ssid=` value of the [wifi] section of a NetworkManager keyfile, as normalize_ssid would print it; None when absent.
  NM writes printable SSIDs literally (GKeyFile escapes) and others as a `byte;byte;` decimal list."""
  if not isinstance(text, str):
    return None
  section = None
  for line in text.splitlines():
    line = line.strip()
    if line.startswith("[") and line.endswith("]"):
      section = line[1:-1].strip()
      continue
    if section != "wifi" or not line.startswith("ssid="):
      continue
    value = line[len("ssid="):]
    if _KEYFILE_BYTES_RE.fullmatch(value):
      nums = [int(n) for n in value.split(";") if n != ""]
      if all(n < 256 for n in nums):
        return _bytes_to_ssid(bytes(nums))
      return None
    out, i = [], 0
    while i < len(value):
      if value[i] == "\\" and i + 1 < len(value) and value[i + 1] in _KEYFILE_ESCAPES:
        out.append(_KEYFILE_ESCAPES[value[i + 1]])
        i += 2
      else:
        out.append(value[i])
        i += 1
    return "".join(out) or None
  return None


# --- keys and known_hosts ---

_KEY_TYPE_RE = re.compile(r"(?:ssh-|ecdsa-|sk-)\S+")


def fingerprint_of_key_line(line) -> str | None:
  """`SHA256:<base64 without padding>` of the key blob in a public key or known_hosts line (the ssh-keygen -l format)."""
  if not isinstance(line, str):
    return None
  tokens = line.split()
  for i, tok in enumerate(tokens[:-1]):
    if _KEY_TYPE_RE.fullmatch(tok):
      try:
        blob = base64.b64decode(tokens[i + 1], validate=True)
      except (ValueError, TypeError):
        return None
      if not blob:
        return None
      return "SHA256:" + base64.b64encode(hashlib.sha256(blob).digest()).decode().rstrip("=")
  return None


def _host_patterns(host: str, port: int | None) -> tuple[str, ...]:
  host = host.lower()
  if port is None or port == 22:
    return (host, f"[{host}]:22")
  return (f"[{host}]:{port}",)


def _hashed_match(entry: str, candidates: tuple[str, ...]) -> bool:
  # |1|<base64 salt>|<base64 HMAC-SHA1(salt, host)>, ssh-keygen -H's format
  parts = entry.split("|")
  if len(parts) != 4 or parts[1] != "1":
    return False
  try:
    salt = base64.b64decode(parts[2], validate=True)
    want = base64.b64decode(parts[3], validate=True)
  except (ValueError, TypeError):
    return False
  return any(hmac.compare_digest(hmac.new(salt, c.encode(), hashlib.sha1).digest(), want) for c in candidates)


def host_known(known_hosts_text, host, port=None) -> bool:
  """True when known_hosts holds a usable line whose host field names this host (bare for port 22 / none, `[host]:port`
  otherwise); a file holding another host's line is NOT a known host (a changed destination is not a changed server key)."""
  if not isinstance(known_hosts_text, str) or not isinstance(host, str) or not host:
    return False
  candidates = _host_patterns(host, port)
  for line in known_hosts_text.splitlines():
    fields = line.split()
    if len(fields) < 3 or fields[0].startswith("#") or fields[0].startswith("@"):
      continue
    for entry in fields[0].split(","):
      if entry.startswith("|1|"):
        if _hashed_match(entry, candidates):
          return True
      elif entry.lower() in candidates:
        return True
  return False


# --- result classification (2.4.8): stderr text first, exit code second ---

_UNREACHABLE_TEXT = ("Connection refused", "timed out", "No route to host", "Could not resolve hostname", "Network is unreachable")
_REFUSED_TEXT = ("rrsync error", "command not found", "protocol version mismatch")
_NOT_WRITABLE_TEXT = ("Permission denied (13)", "No space left", "Read-only file system")
_HOST_UNKNOWN_RE = re.compile(r"No \S+ host key is known")


def classify_result(exit_code, stderr, host_known: bool) -> str:
  """(rsync/ssh exit code, stderr text, host_known for the destination) -> a Code. exit_code None or negative = killed by
  our signal (Popen's returncode for a signal death)."""
  err = stderr if isinstance(stderr, str) else ""
  if exit_code == 0:
    return Code.OK
  if exit_code is None or exit_code < 0 or exit_code == 20:
    return Code.ABORTED
  if exit_code == 24:
    return Code.SOURCE_VANISHED
  if "REMOTE HOST IDENTIFICATION HAS CHANGED" in err:
    return Code.HOST_KEY_CHANGED
  if "Host key verification failed" in err or _HOST_UNKNOWN_RE.search(err):
    return Code.HOST_KEY_CHANGED if host_known else Code.HOST_KEY_UNKNOWN
  if "no matching host key type found" in err or "Unable to negotiate" in err:
    return Code.NO_ED25519
  if "Permission denied (publickey" in err:
    return Code.AUTH_FAILED
  if any(t in err for t in _UNREACHABLE_TEXT):
    return Code.UNREACHABLE
  if any(t in err for t in _REFUSED_TEXT):
    return Code.SERVER_REFUSED_RSYNC
  if any(t in err for t in _NOT_WRITABLE_TEXT):
    return Code.NOT_WRITABLE
  if exit_code in (10, 30):
    return Code.UNREACHABLE
  if exit_code in (2, 5, 12):
    return Code.SERVER_REFUSED_RSYNC
  return Code.OTHER


def error_detail(code: str, stderr, host: str | None) -> str | None:
  """the state's detail for a failed probe or batch: the host, or for Code.OTHER the first stderr line (<= DETAIL_MAX chars)"""
  if code == Code.OTHER:
    first = next((ln.strip() for ln in (stderr or "").splitlines() if ln.strip()), "")
    return first[:DETAIL_MAX] or None
  return host


# --- requests (LogArchiveRequest, one shot, written by the device page) ---

REQUEST_TEST = "test"
REQUEST_TRUST = "trust"
REQUEST_FORGET_HOST = "forget_host"
REQUEST_KEYGEN = "keygen"
REQUEST_SYNC_CELL = "sync_cell"   # HL-FEAT(log-archive-cell): one archive session over cellular, through the home tunnel


def parse_request(text) -> tuple[str, str | None] | None:
  """"test" | "trust:<SHA256:...>" | "forget_host" | "keygen" | "sync_cell" -> (name, argument); None for anything else"""
  if isinstance(text, bytes):
    text = text.decode("utf-8", errors="replace")
  if not isinstance(text, str):
    return None
  text = text.strip()
  if text in (REQUEST_TEST, REQUEST_FORGET_HOST, REQUEST_KEYGEN, REQUEST_SYNC_CELL):
    return text, None
  if text.startswith(REQUEST_TRUST + ":"):
    fp = text[len(REQUEST_TRUST) + 1:]
    if fp.startswith("SHA256:") and len(fp) > len("SHA256:"):
      return REQUEST_TRUST, fp
  return None


def trust_allowed(request_fingerprint, pending_trust) -> bool:
  """the trust slide writes known_hosts only when its fingerprint is the one the daemon published (pending_trust)"""
  return (isinstance(pending_trust, dict) and isinstance(request_fingerprint, str) and bool(request_fingerprint)
          and pending_trust.get("fingerprint") == request_fingerprint and bool(pending_trust.get("line")))


# --- inputs, memory, decisions ---

@dataclasses.dataclass(frozen=True)
class Inputs:
  """The facts of one tick. Every default is the FAIL-CLOSED value: an input whose read raised keeps its default, and a row of
  defaults never starts a transfer."""
  now: float = 0.0                     # time.monotonic() of this tick (back-off and hold timers)
  # rule A
  enabled: bool = False                # LogArchiveEnabled
  destination: str | None = None       # LogArchiveDestination, raw text
  allowed: tuple[str, ...] = ()        # networks.json "allowed", normalized SSIDs
  key_present: bool = False            # id_ed25519 exists
  known_hosts: str = ""                # known_hosts text
  binaries_ok: bool = False            # rsync, ssh, ssh-keygen, ssh-keyscan all resolved
  missing_binaries: tuple[str, ...] = ()
  # rule B (deviceState / pandaStates / carState of this tick)
  device_fresh: bool = False           # sm.updated or sm.alive for deviceState
  started: bool = False                # deviceState.started
  ignition: bool | None = None         # any panda ignition; None = unreadable (fail closed)
  car_fresh: bool = False              # carState updated this tick or within 0.5 s (DECISIONS)
  car_valid: bool = False              # sm.valid['carState']
  gear_park: bool = False              # carState.gearShifter == park
  standstill: bool = False             # carState.standstill
  park_ticks: int = 0                  # the debounce counter AFTER this tick (update_park_ticks)
  # rule C
  network: str | None = None           # str(NetworkType): 'wifi', 'ethernet', 'none', 'cell4G', ...; None = unreadable
  ssid: str | None = None              # normalized current SSID (never leaves the daemon except current_network.json)
  cell_ok: bool = False                # HL-FEAT(log-archive-cell): a "send over cellular" press is in force AND the home tunnel is up now
  # HL-FEAT(log-archive-away): a chosen Wi-Fi the home tunnel does not trust (a phone's hotspot): the server is reached through it only
  away: bool = False                   # on Wi-Fi, and the home tunnel says it is wanted here (connected or not)
  tunnel_up: bool = False              # ... and it is connected now
  # HL-FEAT(archive-road): on the car's router and not known to be at home (car_router.on_the_road). Home answers there too, through the router's
  # own tunnel, but over its modem's mobile data. cell_ok is then the press alone
  road: bool = False
  # rule E
  pending_segments: int = 0            # what a session on this network would send
  pending_bytes: int = 0
  held_segments: int = 0               # away: segments of which only HD video is left, which stays for a Wi-Fi at home
  held_bytes: int = 0
  # rule F
  thermal: str | None = None           # str(deviceState.thermalStatus)


@dataclasses.dataclass(frozen=True)
class Memory:
  """What decide() remembers between ticks. The daemon keeps one, replaces it with every Decision.mem / on_* result."""
  phase: str = Phase.OFF
  reason: str | None = None
  detail: str | None = None
  seq: int = 0
  hold_until: float = 0.0              # monotonic end of a done / stopped / error hold
  probe_code: str | None = None        # last probe or batch failure code (None = never probed)
  probe_detail: str | None = None
  probe_ts: float | None = None        # monotonic time of that result
  armed: bool = False                  # a probe passed: the next decide() starts the session
  session_started: bool | None = None  # deviceState.started when the running session began
  session_cell: bool = False           # HL-FEAT(log-archive-cell): the running session began on cellular (it needs the tunnel to its end)
  session_road: bool = False           # HL-FEAT(archive-road): ... on the car's router away from home
  session_away: bool = False           # HL-FEAT(log-archive-away): the running session goes through the home tunnel on a Wi-Fi (it needs both to its end)
  ended_cell: bool = False             # ... and the session that just ended was such a run (for the status text only: it will not resume)


@dataclasses.dataclass(frozen=True)
class Decision:
  phase: str
  reason: str | None
  detail: str | None
  start: bool          # begin a transfer session now (mem is already in transferring)
  stop: bool           # abort the running rsync child now (mem is already in stopped)
  probe: bool          # run the probe now (mem is in probing), then feed the result to on_probe()
  mem: Memory
  changed: bool        # phase, reason or detail differ from the previous Memory: write the state param


def park_now_of(started: bool, car_fresh: bool, car_valid: bool, gear_park: bool, standstill: bool) -> bool:
  """this tick sees the car in Park: started, carState fresh and valid, gear park, standstill (2.4.4)"""
  return bool(started and car_fresh and car_valid and gear_park and standstill)


def update_park_ticks(prev_ticks: int, park_now: bool) -> int:
  """the 1 s debounce counter: +1 on a park tick (saturating at PARK_TICKS), 0 on any other tick"""
  return min(max(int(prev_ticks), 0) + 1, PARK_TICKS) if park_now else 0


def rules_pass_due(tick: int, prev_park_ticks: int, park_ticks: int) -> bool:
  """the rules pass runs on every RULES_EVERY_TICKS-th tick and at once on the tick the park counter reaches PARK_TICKS"""
  return tick % RULES_EVERY_TICKS == 0 or (prev_park_ticks < PARK_TICKS <= park_ticks)


def parked_offroad(inp: Inputs) -> bool:
  return bool(inp.device_fresh and not inp.started and inp.ignition is False)


def parked(inp: Inputs) -> bool:
  return parked_offroad(inp) or bool(inp.device_fresh and inp.started and inp.park_ticks >= PARK_TICKS
                                     and park_now_of(inp.started, inp.car_fresh, inp.car_valid, inp.gear_park, inp.standstill))


def ssid_allowed(inp: Inputs) -> bool:
  return bool(inp.ssid) and inp.ssid in inp.allowed


def is_cell(network) -> bool:
  return isinstance(network, str) and network.startswith(NET_CELL_PREFIX)


def config_blocker(inp: Inputs) -> tuple[str, str | None] | None:
  """rule A: (reason, detail) of the first missing piece, None when configured"""
  if not inp.enabled:
    return Reason.SWITCH_OFF, None
  return setup_blocker(inp, need_trust=True)


def setup_blocker(inp: Inputs, need_trust: bool) -> tuple[str, str | None] | None:
  """rule A without the switch (the setup page works with the switch off)"""
  if not inp.binaries_ok:
    return Reason.BINARIES_MISSING, (" ".join(inp.missing_binaries) or None)
  if not inp.key_present:
    return Reason.NO_KEY, None
  if not inp.destination:
    return Reason.NO_DESTINATION, None
  dest = parse_destination(inp.destination)
  if dest is None:
    return Reason.DESTINATION_INVALID, None
  if not inp.allowed:
    return Reason.NO_NETWORK, None
  if need_trust and not host_known(inp.known_hosts, dest.host, dest.port):
    return Reason.NOT_TRUSTED, dest.host
  return None


def park_blocker(inp: Inputs) -> str | None:
  """rule B: the waiting reason, None when parked (bench / ignition off, or PARK_TICKS consecutive park ticks)"""
  if not inp.device_fresh:
    return Reason.STARTING
  if not inp.started:
    if inp.ignition is None:
      return Reason.STARTING
    if inp.ignition:
      return Reason.IGNITION_NO_CAR_DATA
    return None
  if not (inp.car_fresh and inp.car_valid):
    return Reason.NO_CAR_DATA
  if not inp.standstill:
    return Reason.DRIVING
  if not inp.gear_park:
    return Reason.NOT_IN_PARK
  if inp.park_ticks < PARK_TICKS:
    return Reason.SETTLING
  return None


def network_blocker(inp: Inputs) -> str | None:
  """rule C: the waiting reason, None when the default route is Wi-Fi and the SSID is allowed. HL-FEAT(log-archive-cell): or when it
  is cellular and a "send over cellular" press is in force with the home tunnel up (Inputs.cell_ok; never by itself).
  HL-FEAT(log-archive-away): a chosen Wi-Fi away from home also needs the home tunnel up."""
  net = inp.network
  if net == NET_WIFI:
    if not ssid_allowed(inp):
      return Reason.WIFI_NOT_CHOSEN
    if inp.road and not inp.cell_ok:   # HL-FEAT(archive-road)
      return Reason.ROAD
    return Reason.TUNNEL_DOWN if inp.away and not inp.tunnel_up else None
  if is_cell(net):
    return None if inp.cell_ok else Reason.NOT_WIFI_CELL
  if net == NET_ETHERNET:
    return Reason.NOT_WIFI_WIRED
  return Reason.NOT_WIFI


def blocker(inp: Inputs) -> tuple[str, str, str | None] | None:
  """(phase, reason, detail) of the first false rule in the order A, F, B, C, E; None when only D (the probe) is left"""
  a = config_blocker(inp)
  if a is not None:
    return Phase.OFF, a[0], a[1]
  if inp.thermal != THERMAL_OK:
    return Phase.PAUSED, Reason.DEVICE_HOT, None
  b = park_blocker(inp)
  if b is not None:
    return Phase.WAITING, b, None
  c = network_blocker(inp)
  if c is not None:
    return Phase.WAITING, c, None
  if inp.pending_segments <= 0:
    return Phase.WAITING, (Reason.VIDEO_WAITS if inp.held_segments > 0 else Reason.NOTHING_PENDING), None
  return None


def request_blocker(inp: Inputs) -> tuple[str, str | None] | None:
  """what keeps a "test" request from probing: setup without the switch and without trust (first contact is how trust is
  made), plus rule C (keyscan and ssh only ever run on a chosen Wi-Fi). None = probe now."""
  a = setup_blocker(inp, need_trust=False)
  if a is not None:
    return a
  c = network_blocker(inp)
  if c is not None:
    return c, None
  return None


def cell_request_blocker(inp: Inputs, tunnel_up: bool) -> tuple[str, str | None] | None:
  """HL-FEAT(log-archive-cell): what keeps a "send over cellular" press from starting a session, in the order it is said: the
  archive's own setup and switch (rule A), a hot device, not parked (rule B), not on cellular, the home tunnel not up, nothing to
  send. None = the press is good. inp is read WITHOUT the press in force (cell_ok False), so nothing here depends on it."""
  a = config_blocker(inp)
  if a is not None:
    return a
  if not inp.device_fresh:
    return Reason.STARTING, None      # the car's state has not been read yet: not "hot", just too early
  if inp.thermal != THERMAL_OK:
    return Reason.DEVICE_HOT, None
  b = park_blocker(inp)
  if b is not None:
    return b, None
  road = inp.network == NET_WIFI and ssid_allowed(inp) and inp.road   # HL-FEAT(archive-road)
  if inp.network == NET_WIFI and not road:
    return (Reason.ON_WIFI if ssid_allowed(inp) else Reason.WIFI_NOT_CHOSEN), None
  if not road and not is_cell(inp.network):
    return network_blocker(inp), None
  if not tunnel_up and (inp.away or not road):   # on the car's router only while the device's own tunnel is switched on
    return Reason.TUNNEL_DOWN, None
  if inp.pending_segments <= 0:
    return Reason.NOTHING_PENDING, None
  return None


def stop_reason(inp: Inputs, mem: Memory) -> str | None:
  """the 1 s stop check of a running session (2.4.3 step 1, 2.4.4): a Reason, or None to keep going. Only the stop facts are
  read (started, ignition, the instant park state, network, SSID vs allowed, thermal, the switch); D and E never stop."""
  if mem.session_started is not None and inp.started != mem.session_started:
    return Reason.CAR_STARTED if inp.started else Reason.CAR_OFF
  if not inp.device_fresh:
    return Reason.NO_DATA
  if inp.started:
    if not (inp.car_fresh and inp.car_valid):
      return Reason.NO_DATA
    if not park_now_of(inp.started, inp.car_fresh, inp.car_valid, inp.gear_park, inp.standstill):
      return Reason.CAR_MOVING
  elif inp.ignition is not False:
    return Reason.CAR_STARTED
  if inp.network == NET_WIFI and ssid_allowed(inp) and inp.road != mem.session_road:
    # HL-FEAT(archive-road): begun at home (HD video included) it never goes on over mobile data; begun away by a press it ends at home, where
    # the next one starts by itself and takes everything
    return Reason.ROAD if inp.road else Reason.NETWORK_LOST
  if mem.session_cell and not mem.session_road:
    # HL-FEAT(log-archive-cell): a session that began on cellular goes on only on cellular with the tunnel up. On any other network
    # its connection (tied to the tunnel) is gone anyway, and the next rules pass starts a normal one if a chosen Wi-Fi is there.
    if not is_cell(inp.network):
      return Reason.NETWORK_LOST
    if not inp.cell_ok:
      return Reason.TUNNEL_DOWN
  elif inp.network != NET_WIFI or not ssid_allowed(inp):
    return Reason.NETWORK_LOST
  elif mem.session_away and not (inp.away and inp.tunnel_up):
    return Reason.TUNNEL_DOWN      # HL-FEAT(log-archive-away): its connection is tied to the tunnel
  elif inp.away and not mem.session_away:
    return Reason.NETWORK_LOST     # it began on a Wi-Fi at home (tied to the Wi-Fi, HD video included): never carried on away
  if inp.thermal != THERMAL_OK:
    return Reason.DEVICE_HOT
  if not inp.enabled:
    return Reason.SWITCH_OFF
  return None


def probe_due(mem: Memory, now: float, test: bool = False) -> bool:
  """two-tier retry (2.4.8): first probe and after ok / unreachable / benign = now (the 10 s rules pass is the cadence);
  after an ssh- or rsync-level refusal not before BACKOFF_SSH_S; a "test" request probes at once in either tier"""
  if test or mem.probe_code is None or mem.probe_ts is None:
    return True
  if mem.probe_code in TRANSPORT_CODES or mem.probe_code in BENIGN_CODES:
    return True
  return now - mem.probe_ts >= BACKOFF_SSH_S


def enter(mem: Memory, phase: str, now: float, reason: str | None = None, detail: str | None = None) -> Memory:
  """move to a phase; seq increments on every phase change, holds start on entering done / stopped / error"""
  if reason in _NO_DETAIL_REASONS:
    detail = None
  if phase == mem.phase:
    return dataclasses.replace(mem, reason=reason, detail=detail)
  hold = now + HOLD_S if phase in HOLD_PHASES else 0.0
  return dataclasses.replace(mem, phase=phase, reason=reason, detail=detail, seq=mem.seq + 1, hold_until=hold)


def _decision(old: Memory, new: Memory, start=False, stop=False, probe=False) -> Decision:
  changed = (old.phase, old.reason, old.detail) != (new.phase, new.reason, new.detail)
  return Decision(new.phase, new.reason, new.detail, start, stop, probe, new, changed)


def decide(inp: Inputs, mem: Memory) -> Decision:
  """One pass. While transferring it is the stop check alone (call it every tick); otherwise the rules pass (call it when
  rules_pass_due). Decision.mem is the next Memory in every case.
    start  -> the session begins now (mem is transferring; call on_done / on_failure / on_stopped when it ends)
    stop   -> abort the child now (mem is stopped, held HOLD_S)
    probe  -> run the TCP connect + forced index push now (mem is probing), then on_probe(); then decide() again"""
  now = inp.now
  if mem.phase == Phase.TRANSFERRING:
    why = stop_reason(inp, mem)
    if why is None:
      return _decision(mem, mem)
    new = dataclasses.replace(enter(mem, Phase.STOPPED, now, why), armed=False, session_started=None, session_cell=False, session_road=False,
                              session_away=False,
                              ended_cell=mem.session_cell)
    return _decision(mem, new, stop=True)
  if mem.phase in HOLD_PHASES and now < mem.hold_until:
    return _decision(mem, mem)
  b = blocker(inp)
  if b is not None:
    new = dataclasses.replace(enter(mem, b[0], now, b[1], b[2]), armed=False)
    return _decision(mem, new)
  dest = parse_destination(inp.destination)
  host = dest.host if dest is not None else None
  if mem.armed:
    new = dataclasses.replace(enter(mem, Phase.TRANSFERRING, now, None, host), armed=False, session_started=inp.started,
                              session_cell=is_cell(inp.network) or inp.road, session_road=inp.road,
                              session_away=inp.network == NET_WIFI and inp.away, ended_cell=False)
    return _decision(mem, new, start=True)
  if probe_due(mem, now):
    return _decision(mem, enter(mem, Phase.PROBING, now, None, host), probe=True)
  return _decision(mem, enter(mem, Phase.WAITING, now, mem.probe_code, mem.probe_detail))


def on_probe(mem: Memory, code: str, now: float, detail: str | None = None) -> Memory:
  """feed a probe result (a Code). ok arms the session (the next decide() starts it); a failure is the waiting reason and
  sets the retry tier. detail: error_detail(code, stderr, host)."""
  mem = dataclasses.replace(mem, probe_code=code, probe_detail=(None if code == Code.OK else detail), probe_ts=now)
  if code == Code.OK:
    return dataclasses.replace(mem, armed=True)
  return dataclasses.replace(enter(mem, Phase.WAITING, now, code, detail), armed=False)


def on_failure(mem: Memory, code: str, now: float, detail: str | None = None) -> Memory:
  """a batch exited non-zero. source_vanished: nothing changes (counted, rescan, next segment); aborted: the stop already
  moved mem to stopped; anything else ends the session in error (held HOLD_S, one failure line) and sets the retry tier."""
  if code in (Code.SOURCE_VANISHED, Code.ABORTED, Code.OK):
    return mem
  mem = dataclasses.replace(mem, probe_code=code, probe_detail=detail, probe_ts=now, armed=False, session_started=None, session_cell=False, session_road=False,
                              session_away=False,
                            ended_cell=mem.session_cell)
  return enter(mem, Phase.ERROR, now, code, detail)


def on_done(mem: Memory, now: float) -> Memory:
  """the queue is empty and the final index push ran: done, held HOLD_S"""
  return dataclasses.replace(enter(mem, Phase.DONE, now, None, mem.detail), armed=False, session_started=None, session_cell=False, session_road=False,
                              session_away=False,
                             ended_cell=mem.session_cell)


def on_stopped(mem: Memory, reason: str, now: float) -> Memory:
  """the daemon stopped a session on its own (for example the stop check raised: Reason.CHECK_FAILED)"""
  return dataclasses.replace(enter(mem, Phase.STOPPED, now, reason), armed=False, session_started=None, session_cell=False, session_road=False,
                              session_away=False,
                             ended_cell=mem.session_cell)


# --- progress and the status param ---

def eta_s(bytes_remaining: int, speed_bps: float | None, segments_remaining: int) -> int:
  """remaining bytes at the session's measured speed (DEFAULT_SPEED_BPS before the first batch) + HANDSHAKE_S per segment (the measured
  speed already contains the handshakes of the finished chunks; this term only covers the connection set-up still to come)"""
  speed = speed_bps if speed_bps and speed_bps > 0 else DEFAULT_SPEED_BPS
  return max(0, round(max(0, bytes_remaining) / speed + HANDSHAKE_S * max(0, segments_remaining)))


def transfer_block(started_ts: float, segment: str | None, n: int, total: int, bytes_done: int, bytes_total: int,
                   speed_bps: float | None) -> dict:
  """the state's `transfer` dict. n = 1-based number of the batch in flight (n - 1 are complete), total = batches this session"""
  remaining_segments = max(0, total - n + 1)
  return {"started_ts": started_ts, "segment": segment, "n": n, "total": total, "bytes_done": bytes_done,
          "bytes_total": bytes_total, "speed_bps": speed_bps,
          "eta_s": eta_s(bytes_total - bytes_done, speed_bps, remaining_segments)}


def build_state(mem: Memory, inp: Inputs, *, ts: float, transfer: dict | None = None, last: dict | None = None,
                deleted_before_archive: int = 0, saved_networks: int = 0, key_fingerprint: str | None = None,
                host_fingerprint: str | None = None, pending_trust: dict | None = None, request: dict | None = None, hd_kept: int = 0) -> dict:
  """The LogArchiveState dict (2.4.10). ts is the wall clock (time.time()): the UI compares it with its own wall clock.
  There is no ssid key, `networks` carries counts only, and detail never carries the SSID (2.2)."""
  dest = parse_destination(inp.destination)
  detail = mem.detail
  if mem.reason in _NO_DETAIL_REASONS or (detail is not None and inp.ssid and inp.ssid in detail):
    detail = None
  return {
    "v": STATE_VERSION,
    "seq": mem.seq,
    "ts": ts,
    "phase": mem.phase,
    "reason": mem.reason,
    "detail": detail,
    "parked": parked(inp),
    "started": bool(inp.started),
    "host": dest.host if dest is not None else None,
    "port": (dest.port or 22) if dest is not None else None,
    "pending": {"segments": max(0, int(inp.pending_segments) + int(inp.held_segments)),
                "bytes": max(0, int(inp.pending_bytes) + int(inp.held_bytes)),
                "deleted_before_archive": max(0, int(deleted_before_archive)),
                **({"hd_kept": int(hd_kept)} if hd_kept > 0 else {})},   # HL-FEAT(hd-keep): segments kept for their unsent HD video
    "transfer": transfer if mem.phase in (Phase.TRANSFERRING, Phase.STOPPED) else None,
    "last": last if last is not None else {"ok_ts": None, "segments": 0, "bytes": 0, "error": None, "error_ts": None},
    "key_fingerprint": key_fingerprint,
    "host_fingerprint": host_fingerprint,
    "pending_trust": pending_trust,
    "networks": {"allowed": len(inp.allowed), "saved": max(0, int(saved_networks))},
    "binaries_ok": bool(inp.binaries_ok),
    "request": request,
    # HL-FEAT(log-archive-cell): the running session goes over cellular through the home tunnel, or the one that just ended did
    "cell": bool(mem.session_cell or (mem.phase in HOLD_PHASES and mem.ended_cell)),
  }
