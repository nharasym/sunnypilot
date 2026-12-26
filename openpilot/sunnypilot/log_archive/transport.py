"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): transfer mechanics for the log archive watcher (plan 2.4.7, 2.4.8).

- the rsync argv builders (per-batch transfer and the index-only probe) and the ssh option string, pure;
- the --files-from list (source root /data/, rsync's /./ marker in every entry, the index file last);
- RsyncRunner: the rsync child in its own session, a 1 s wait loop with a stop callback, killpg on abort;
- the first-contact helpers: TCP connect bound to the Wi-Fi address, ssh-keyscan (ed25519 only), ssh-keygen;
- netinfo: the saved Wi-Fi SSIDs (NetworkManager keyfiles via sudo -n cat), the wpa_supplicant STATUS ssid, the default-route
  wlan interface and its IPv4 address (hardware is imported lazily inside the functions, never at module level);
- `python -m openpilot.sunnypilot.log_archive.transport --print-argv [--probe]` prints the two argvs of the server checklist (2.9 step 5).

stdlib only at module level: no cereal, no Params, no raylib, and nothing from rules.py (io stays independent of the core modules).
"""
import argparse
import configparser
import ctypes
import errno
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass

ARCHIVE_DIR = "/data/hihy/log_archive"
SOURCE_ROOT = "/data/"
LOG_ROOT = "/data/media/0/realdata"
KEY_PATH = os.path.join(ARCHIVE_DIR, "id_ed25519")
KNOWN_HOSTS_PATH = os.path.join(ARCHIVE_DIR, "known_hosts")
INDEX_PATH = os.path.join(ARCHIVE_DIR, "archive_index.jsonl")
# Paths.shm_path() (common/hardware/hw.py) without importing hardware: /dev/shm on the device, /tmp on macOS
SCRATCH_DIR = os.path.join("/tmp" if sys.platform == "darwin" else "/dev/shm", "hihy_log_archive")
BATCH_PATH = os.path.join(SCRATCH_DIR, "batch.txt")
INDEX_NAME = "archive_index.jsonl"

CONNECT_S = 5           # the owner 2026-12-12: the probe's TCP connect and ssh ConnectTimeout
IO_TIMEOUT_S = 30       # rsync --timeout (I/O)
KEEPALIVE_S = 5         # ssh ServerAliveInterval
KEEPALIVE_COUNT = 2     # ssh ServerAliveCountMax
KEYSCAN_TIMEOUT_S = 3   # ssh-keyscan -T
SUDO_READ_TIMEOUT_S = 2
ABORT_GRACE_S = 2.0     # SIGTERM to the process group, then SIGKILL
WAIT_STEP_S = 1.0       # the runner's wait loop = the daemon's 1 s tick
PROGRESS_FLAG = "-v"    # a transfer's one extra flag: rsync lists each finished file on stdout (the live counter parses these lines).
                        # NOT --out-format: rsync sends `--log-format=X` to the server for it (seen with openrsync), and the server's
                        # rrsync wrapper may refuse that; -v is a plain option every rrsync accepts.
OUTPUT_KEEP = 8192      # bytes of stderr/stdout kept at each end (head + tail)

BINARIES = ("rsync", "ssh", "ssh-keygen", "ssh-keyscan")
NM_DIRS = ("/run/NetworkManager/system-connections", "/data/etc/NetworkManager/system-connections")

# every value that ends up inside the -e string or as an ssh destination: no whitespace or quotes (rsync splits -e on spaces),
# no leading '-' (ssh would read it as an option)
_SAFE_PATH = re.compile(r"^[A-Za-z0-9._/+=:,@%-]+$")
_SAFE_HOST = re.compile(r"^[A-Za-z0-9._:\[\]%-]+$")
_SAFE_USER = re.compile(r"^[A-Za-z0-9._][A-Za-z0-9._-]*$")
_SAFE_IFACE = re.compile(r"^[A-Za-z0-9._-]{1,15}$")


def _check(pattern: re.Pattern, value: str, what: str) -> str:
  if not isinstance(value, str) or not pattern.match(value) or value.startswith("-"):
    raise ValueError(f"unsafe {what}")
  return value


# ---------------------------------------------------------------------------------------------------------------------------------
# argv builders (pure)

@dataclass(frozen=True)
class TransportConfig:
  """Everything the two argvs need. `port` None = ssh's default (no -p); `bind_iface` None = no BindInterface (the 2.9 self-test
  line); on the device the daemon always passes the wlan interface of the default route (DECISIONS: traffic never leaves over LTE)."""
  user: str
  host: str
  path: str
  port: int | None = None
  key: str = KEY_PATH
  known_hosts: str = KNOWN_HOSTS_PATH
  root: str = SOURCE_ROOT
  index: str = INDEX_PATH
  bind_iface: str | None = None
  rsync: str = "rsync"
  ssh: str = "ssh"


def ssh_command(cfg: TransportConfig) -> str:
  """The -e string. Order is the plan's 2.4.7 line (the 2.9 checklist copies it), then BindInterface, then -p."""
  key = _check(_SAFE_PATH, cfg.key, "key path")
  known_hosts = _check(_SAFE_PATH, cfg.known_hosts, "known_hosts path")
  ssh = _check(_SAFE_PATH, cfg.ssh, "ssh binary")
  parts = [ssh, "-F", "/dev/null",
           "-o", "BatchMode=yes",
           "-o", "StrictHostKeyChecking=yes",
           "-o", f"UserKnownHostsFile={known_hosts}",
           "-o", "GlobalKnownHostsFile=/dev/null",
           "-o", "HostKeyAlgorithms=ssh-ed25519",
           "-o", "UpdateHostKeys=no",
           "-o", "IdentitiesOnly=yes",
           "-i", key,
           "-o", "PasswordAuthentication=no",
           "-o", "KbdInteractiveAuthentication=no",
           "-o", f"ConnectTimeout={CONNECT_S}",
           "-o", f"ServerAliveInterval={KEEPALIVE_S}",
           "-o", f"ServerAliveCountMax={KEEPALIVE_COUNT}"]
  if cfg.bind_iface is not None:
    parts += ["-o", f"BindInterface={_check(_SAFE_IFACE, cfg.bind_iface, 'interface')}"]
  if cfg.port is not None:
    if not isinstance(cfg.port, int) or isinstance(cfg.port, bool) or not 1 <= cfg.port <= 65535:
      raise ValueError("bad port")
    parts += ["-p", str(cfg.port)]
  return " ".join(parts)


def remote_spec(cfg: TransportConfig, name: str = "") -> str:
  """user@host:path. The user@host:path/<name> form is no longer used by the product and must not be an rsync destination:
  the probe targets the folder (remote_dir_spec says why)."""
  user = _check(_SAFE_USER, cfg.user, "user")
  host = _check(_SAFE_HOST, cfg.host, "host")
  if not isinstance(cfg.path, str) or any(c.isspace() for c in cfg.path) or "'" in cfg.path or '"' in cfg.path:
    raise ValueError("unsafe remote path")
  path = cfg.path
  if name:
    path = (path.rstrip("/") + "/" + name) if path else name
  return f"{user}@{host}:{path}"


def remote_dir_spec(cfg: TransportConfig) -> str:
  """user@host:path/ : the destination FOLDER, for the probe's single file. The file's own remote path must not be the
  destination: a hardened rrsync (rsync 3.5) pins an existing destination file to its inode (/proc/self/fd/N), which rsync can
  then not replace ("could not make way for new regular file"), so every push after the first one failed. A folder destination
  is pinned as a folder and the file inside it is replaced as in a segment transfer."""
  spec = remote_spec(cfg)
  return spec if spec.endswith((":", "/")) else spec + "/"


def _common_flags() -> list[str]:
  # zst logs, ts and hevc video are compressed already: not worth the processor time (hevc: HL-FEAT(log-archive-video))
  return ["-rt", "--sparse", "-z", "--skip-compress=zst/ts/hevc", "--partial", "--partial-dir=.rsync-partial", f"--timeout={IO_TIMEOUT_S}"]


def transfer_argv(cfg: TransportConfig, batch_list: str = BATCH_PATH) -> list[str]:
  """HL-FEAT(log-archive-chunks): one rsync per CHUNK of segments (r95; or one boot/crash batch): --files-from with the source root,
  never a delete flag (2.4.7).
  -v lists each file as it finishes: the live counter's input, display only (archiver.ChunkProgress)."""
  root = _check(_SAFE_PATH, cfg.root, "source root")
  if not root.endswith("/"):
    raise ValueError("source root must end with /")
  batch_list = _check(_SAFE_PATH, batch_list, "batch list path")
  return [_check(_SAFE_PATH, cfg.rsync, "rsync binary"), *_common_flags(), PROGRESS_FLAG, f"--files-from={batch_list}",
          "-e", ssh_command(cfg), root, remote_spec(cfg)]


def probe_argv(cfg: TransportConfig) -> list[str]:
  """The probe and the index-only push (2.4.8): the transfer argv without --files-from, the index file as the one source and the
  destination FOLDER as the target (remote_dir_spec says why),
  --ignore-times so an unchanged index still writes (a read-only or full inbox must fail here)."""
  index = _check(_SAFE_PATH, cfg.index, "index path")
  if os.path.basename(index) != INDEX_NAME:
    raise ValueError(f"index file must be named {INDEX_NAME}")   # the folder destination keeps the source's name
  return [_check(_SAFE_PATH, cfg.rsync, "rsync binary"), *_common_flags(), "--ignore-times",
          "-e", ssh_command(cfg), index, remote_dir_spec(cfg)]


def files_from_entry(root: str, path: str) -> str:
  """`<dir rel to root>/./<last component>` for the index, `.../realdata/./<seg>/<file>` for a segment file: the /./ marker cuts
  the implied directories before it, so the server mirrors realdata and keeps the index at the inbox root."""
  rel = os.path.relpath(path, root)
  if rel.startswith("..") or os.path.isabs(rel):
    raise ValueError("path outside the source root")
  return rel


def files_from_lines(root: str, log_root: str, files: Sequence[str], index: str) -> list[str]:
  """The --files-from list of one batch: each payload file as `<log_root rel>/./<seg or boot>/<name>`, the index file last."""
  log_rel = files_from_entry(root, log_root)
  lines = []
  for f in files:
    rel = os.path.relpath(f, log_root)
    if rel.startswith("..") or os.path.isabs(rel) or "\n" in rel:
      raise ValueError("payload file outside the log root")
    lines.append(f"{log_rel}/./{rel}")
  index_rel = files_from_entry(root, os.path.dirname(index))
  lines.append(f"{index_rel}/./{os.path.basename(index)}")
  return lines


def files_from_lines_chunk(root: str, log_root: str, file_groups: Sequence[Sequence[str]], index: str) -> list[str]:
  """The --files-from list of one CHUNK: every batch's payload files in order (one group per batch), the index file ONCE, last."""
  lines: list[str] = []
  for group in file_groups:
    lines.extend(files_from_lines(root, log_root, group, index)[:-1])
  index_rel = files_from_entry(root, os.path.dirname(index))
  lines.append(f"{index_rel}/./{os.path.basename(index)}")
  return lines


def write_files_from(path: str, lines: Sequence[str]) -> None:
  """tmp + rename into the 0700 scratch dir, file 0600."""
  d = os.path.dirname(path)
  os.makedirs(d, mode=0o700, exist_ok=True)
  os.chmod(d, 0o700)
  tmp = f"{path}.tmp-{os.getpid()}"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  try:
    os.write(fd, ("\n".join(lines) + "\n").encode())
  finally:
    os.close(fd)
  os.chmod(tmp, 0o600)
  os.replace(tmp, path)


# ---------------------------------------------------------------------------------------------------------------------------------
# the rsync child

@dataclass(frozen=True)
class RunResult:
  exit_code: int | None   # Popen.returncode: negative = killed by that signal; None only if the child could not be reaped
  stderr: str             # bounded (head + tail), for the classifier; never logged
  aborted: bool           # we stopped it (stop callback true or raised, or abort()); the classifier's `aborted`
  duration_s: float
  stdout: str = ""


def die_with_parent() -> None:
  """athenad.py's belt: PR_SET_PDEATHSIG = SIGKILL. killpg is the load-bearing abort; this only covers a SIGKILLed daemon."""
  if sys.platform == "linux":
    try:
      ctypes.CDLL(None).prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG
    except Exception:
      pass


class _Drain(threading.Thread):
  """Reads a pipe to EOF so the child never blocks on a full pipe; keeps the first and the last OUTPUT_KEEP bytes."""
  def __init__(self, pipe, on_line: Callable[[str], None] | None = None):
    super().__init__(daemon=True)
    self.pipe = pipe
    self.head = bytearray()
    self.tail = bytearray()
    self.truncated = False
    self.on_line = on_line
    self._partial = bytearray()

  def _lines(self, chunk: bytes) -> None:
    """Whole lines to the callback (display only: an exception in it, or a line that is not text, is dropped)."""
    self._partial += chunk
    while (i := self._partial.find(b"\n")) >= 0:
      raw = bytes(self._partial[:i])
      del self._partial[:i + 1]
      try:
        self.on_line(raw.decode("utf-8", "replace"))
      except Exception:
        pass
    if len(self._partial) > 4 * OUTPUT_KEEP:
      self._partial.clear()   # a line that never ends: drop it, never grow

  def run(self) -> None:
    read = getattr(self.pipe, "read1", self.pipe.read)   # read1 returns what has arrived; read(4096) would wait for 4096 bytes (no live lines)
    try:
      while chunk := read(4096):
        if self.on_line is not None:
          self._lines(chunk)
        if len(self.head) < OUTPUT_KEEP:
          take = OUTPUT_KEEP - len(self.head)
          self.head += chunk[:take]
          chunk = chunk[take:]
        if chunk:
          self.tail += chunk
          if len(self.tail) > OUTPUT_KEEP:
            self.truncated = True
            del self.tail[:len(self.tail) - OUTPUT_KEEP]
    except (OSError, ValueError):
      pass

  def text(self) -> str:
    sep = b"\n...\n" if self.truncated else b""
    return (bytes(self.head) + sep + bytes(self.tail)).decode("utf-8", "replace")


def _close_pipes(proc) -> None:
  for p in (getattr(proc, "stdout", None), getattr(proc, "stderr", None)):
    if p is not None:
      try:
        p.close()
      except (OSError, ValueError):
        pass


class RsyncRunner:
  """Runs one child at a time. `run()` blocks in a WAIT_STEP_S loop and calls `should_stop()` once per step; a true answer or an
  exception from it aborts the child (stop wins over an error). The manager signals only the daemon's pid, so the daemon owns
  the child: abort = killpg SIGTERM, ABORT_GRACE_S, killpg SIGKILL."""

  def __init__(self, popen: Callable = subprocess.Popen, wait_step_s: float = WAIT_STEP_S, grace_s: float = ABORT_GRACE_S):
    self._popen = popen
    self._wait_step_s = wait_step_s
    self._grace_s = grace_s
    self._proc = None
    self._aborted = False
    self._in_run = False
    self._lock = threading.Lock()

  @property
  def running(self) -> bool:
    proc = self._proc
    return proc is not None and proc.poll() is None

  def start(self, argv: Sequence[str]):
    if self.running:
      raise RuntimeError("a child is already running")
    self._aborted = False
    self._proc = self._popen(list(argv), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             start_new_session=True, preexec_fn=die_with_parent if sys.platform == "linux" else None)
    return self._proc

  def abort(self) -> None:
    """Idempotent; safe from the stop check and from the KeyboardInterrupt/finally path (fits the manager's 5 s budget)."""
    with self._lock:
      proc = self._proc
      if proc is None or proc.poll() is not None:
        return
      self._aborted = True
      for sig, wait_s in ((signal.SIGTERM, self._grace_s), (signal.SIGKILL, self._grace_s)):
        try:
          os.killpg(proc.pid, sig)
        except (ProcessLookupError, PermissionError):
          pass
        try:
          proc.wait(timeout=wait_s)
          break
        except subprocess.TimeoutExpired:
          continue
      if not self._in_run:
        _close_pipes(proc)   # inside run() the drain threads own the pipes until they are joined

  def run(self, argv: Sequence[str], should_stop: Callable[[], bool] = lambda: False,
          on_line: Callable[[str], None] | None = None) -> RunResult:
    """`on_line` gets each whole stdout line while the child runs (from the drain thread; display only)."""
    t0 = time.monotonic()
    proc = self.start(argv)
    self._in_run = True
    drains = [_Drain(p, on_line if p is proc.stdout else None) for p in (proc.stdout, proc.stderr) if p is not None]
    for d in drains:
      d.start()
    try:
      while True:
        try:
          proc.wait(timeout=self._wait_step_s)
          break
        except subprocess.TimeoutExpired:
          pass
        try:
          stop = bool(should_stop())
        except Exception:
          stop = True
        if stop:
          self.abort()
          break
    except BaseException:
      self.abort()   # KeyboardInterrupt (manager SIGINT) or anything else: the child never outlives the wait loop
      raise
    finally:
      for d in drains:
        d.join(timeout=1.0)
      self._in_run = False
      _close_pipes(proc)
    out = drains[0].text() if len(drains) > 1 else ""
    err = drains[-1].text() if drains else ""
    return RunResult(exit_code=proc.returncode, stderr=err, aborted=self._aborted, duration_s=time.monotonic() - t0, stdout=out)


# ---------------------------------------------------------------------------------------------------------------------------------
# probe, host trust, key

TCP_FAIL_EXIT = 255   # what ssh itself exits with when it cannot connect: pass it with TcpResult.error to the core's classify_result


@dataclass(frozen=True)
class TcpResult:
  ok: bool
  error: str   # "" when ok; otherwise text the classifier maps to `unreachable` (Connection refused, Connection timed out, ...)


def tcp_connect(host: str, port: int, source_ip: str | None, timeout: float = CONNECT_S) -> TcpResult:
  """The probe's first step: a TCP connect bounded by CONNECT_S, bound to the Wi-Fi IPv4 address (SO_BINDTODEVICE needs root).
  source_ip None = no Wi-Fi address known: returns not ok and the daemon stays waiting (DECISIONS)."""
  if not source_ip:
    return TcpResult(False, "Network is unreachable (no wlan address)")
  try:
    with socket.create_connection((host, port or 22), timeout=timeout, source_address=(source_ip, 0)):
      return TcpResult(True, "")
  except socket.gaierror:
    return TcpResult(False, "Could not resolve hostname")
  except ConnectionRefusedError:
    return TcpResult(False, "Connection refused")
  except TimeoutError:
    return TcpResult(False, "Connection timed out")
  except OSError as e:
    if e.errno == errno.EHOSTUNREACH:
      return TcpResult(False, "No route to host")
    if e.errno == errno.ENETUNREACH:
      return TcpResult(False, "Network is unreachable")
    if e.errno == errno.EADDRNOTAVAIL:
      return TcpResult(False, "Network is unreachable (wlan address gone)")
    return TcpResult(False, f"Network is unreachable (connect failed: {e.strerror or e})")  # any TCP-level failure = transport tier


@dataclass(frozen=True)
class ProbeResult:
  tcp: TcpResult
  run: RunResult | None   # None when the TCP connect failed (no ssh handshake spent)

  @property
  def ok(self) -> bool:
    return self.tcp.ok and self.run is not None and self.run.exit_code == 0


def push_index(cfg: TransportConfig, runner, should_stop: Callable[[], bool] = lambda: False) -> RunResult:
  """The index-only push (probe argv): the session-start probe's rsync and the final push after a session's last segment."""
  return runner.run(probe_argv(cfg), should_stop)


def probe(cfg: TransportConfig, runner, source_ip: str | None, should_stop: Callable[[], bool] = lambda: False,
          connect: Callable[..., TcpResult] = tcp_connect) -> ProbeResult:
  """Rule D: TCP connect (CONNECT_S, bound to the Wi-Fi address), then one forced rsync of the index. exit 0 proves TCP, host key,
  user key, rsync on the server and a writable folder. The caller classifies (tcp.error) or (run.exit_code, run.stderr)."""
  tcp = connect(cfg.host, cfg.port or 22, source_ip)
  if not tcp.ok:
    return ProbeResult(tcp, None)
  return ProbeResult(tcp, push_index(cfg, runner, should_stop))


def keyscan_argv(host: str, port: int | None, keyscan: str = "ssh-keyscan") -> list[str]:
  argv = [keyscan, "-T", str(KEYSCAN_TIMEOUT_S), "-t", "ed25519"]
  if port is not None:
    argv += ["-p", str(int(port))]
  return argv + [_check(_SAFE_HOST, host, "host")]


def parse_keyscan(output: str) -> str | None:
  """The first `<host> ssh-ed25519 <base64>` line (keyscan writes `[host]:port` itself for a non-default port, the known_hosts form)."""
  for line in output.splitlines():
    fields = line.split()
    if len(fields) >= 3 and not line.startswith("#") and fields[1] == "ssh-ed25519":
      return " ".join(fields[:3])
  return None


def keyscan(host: str, port: int | None, keyscan_bin: str = "ssh-keyscan", run: Callable = subprocess.run) -> str | None:
  """ssh-keyscan -T 3 -t ed25519 [-p port] host -> the host's known_hosts line, or None (empty answer = no_ed25519 / unreachable).
  keyscan has no bind option: the daemon runs it only while rule C holds."""
  try:
    r = run(keyscan_argv(host, port, keyscan_bin), stdin=subprocess.DEVNULL, capture_output=True, text=True,
            timeout=KEYSCAN_TIMEOUT_S + 2)
  except (OSError, subprocess.SubprocessError):
    return None
  return parse_keyscan(r.stdout or "")


def keygen_argv(key_path: str, comment: str, keygen: str = "ssh-keygen") -> list[str]:
  return [keygen, "-q", "-t", "ed25519", "-N", "", "-f", key_path, "-C", comment]


def key_comment(dongle_id: str | None) -> str:
  return f"hihy-archive-{dongle_id or 'unknown'}"


def keygen(key_path: str, comment: str, keygen_bin: str = "ssh-keygen", run: Callable = subprocess.run) -> str:
  """Generate (or replace) the device key: written under a temporary name, then renamed over the old pair, private 0600, public
  0644. Returns the public line (the one the owner adds on the server). Raises on failure (the daemon turns it into a status reason)."""
  d = os.path.dirname(key_path)
  os.makedirs(d, mode=0o700, exist_ok=True)
  tmp = f"{key_path}.new-{os.getpid()}"
  for p in (tmp, tmp + ".pub"):
    try:
      os.unlink(p)
    except FileNotFoundError:
      pass
  try:
    run(keygen_argv(tmp, comment, keygen_bin), stdin=subprocess.DEVNULL, capture_output=True, timeout=30, check=True)
    os.chmod(tmp, 0o600)
    os.chmod(tmp + ".pub", 0o644)
    with open(tmp + ".pub") as f:
      pub = f.read().strip()
    if not pub.startswith("ssh-ed25519 "):
      raise RuntimeError("ssh-keygen wrote no ed25519 public key")
    os.replace(tmp, key_path)
    os.replace(tmp + ".pub", key_path + ".pub")
    return pub
  finally:
    for p in (tmp, tmp + ".pub"):
      try:
        os.unlink(p)
      except FileNotFoundError:
        pass


def which_binaries(which: Callable[[str], str | None] = shutil.which) -> dict[str, str | None]:
  """Resolved once at daemon start; a None entry is a status reason ('rsync missing on device'), never a crash."""
  return {name: which(name) for name in BINARIES}


# ---------------------------------------------------------------------------------------------------------------------------------
# netinfo

def sudo_cat(path: str, timeout: float = SUDO_READ_TIMEOUT_S, run: Callable = subprocess.run) -> str | None:
  """`sudo -n cat -- <path>`: a broken sudoers fails at once instead of prompting (not common.utils.sudo_read)."""
  try:
    r = run(["sudo", "-n", "cat", "--", path], stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout)
  except (OSError, subprocess.SubprocessError):
    return None
  if r.returncode != 0:
    return None
  out = r.stdout
  return out.decode("utf-8", "replace") if isinstance(out, bytes) else out


def _list_regular_files(d: str, run: Callable = subprocess.run) -> list[str]:
  """Every regular file in d. The keyfile dirs may be root-only: os.scandir first, `sudo -n find` when the listing is refused."""
  try:
    with os.scandir(d) as it:
      return sorted(e.path for e in it if e.is_file(follow_symlinks=False))
  except FileNotFoundError:
    return []
  except PermissionError:
    pass
  try:
    r = run(["sudo", "-n", "find", d, "-maxdepth", "1", "-type", "f", "-print0"], stdin=subprocess.DEVNULL, capture_output=True,
            timeout=SUDO_READ_TIMEOUT_S)
  except (OSError, subprocess.SubprocessError):
    return []
  if r.returncode != 0:
    return []
  out = r.stdout.decode("utf-8", "replace") if isinstance(r.stdout, bytes) else r.stdout
  return sorted(p for p in out.split("\0") if p)


_BYTE_LIST = re.compile(r"^(\d{1,3};)+$")


def parse_keyfile_ssid(text: str) -> str | None:
  """`ssid=` of the [wifi] section of a NetworkManager keyfile. NM stores a printable SSID literally and anything else as a
  `byte;byte;` list; the list is decoded as UTF-8 (invalid bytes replaced). None when the file has no [wifi] ssid."""
  cp = configparser.ConfigParser(interpolation=None, strict=False)
  try:
    cp.read_string(text)
    ssid = cp.get("wifi", "ssid", fallback="")
  except (configparser.Error, ValueError):
    return None
  if not ssid:
    return None
  if _BYTE_LIST.match(ssid):
    try:
      return bytes(int(b) for b in ssid.rstrip(";").split(";")).decode("utf-8", "replace") or None
    except ValueError:
      return None
  return ssid


def read_saved_ssids(dirs: Sequence[str] = NM_DIRS, read: Callable[[str], str | None] = sudo_cat,
                     list_files: Callable[[str], list[str]] = _list_regular_files,
                     parse: Callable[[str], str | None] = parse_keyfile_ssid) -> list[str]:
  """Every Wi-Fi the device knows: EVERY regular file in both keyfile dirs (no suffix filter: the live ones are netplan-NM-<uuid>),
  read with sudo -n cat; files without a [wifi] ssid are ignored. Sorted, de-duplicated. Never raises for one bad file.
  The daemon passes parse=rules.keyfile_ssid so saved, allowed and current SSIDs share normalize_ssid's form."""
  ssids: set[str] = set()
  for d in dirs:
    for path in list_files(d):
      try:
        text = read(path)
      except Exception:
        text = None
      try:
        ssid = parse(text) if text else None
      except Exception:
        ssid = None
      if ssid:
        ssids.add(ssid)
  return sorted(ssids)


def current_wifi_ssid() -> str | None:
  """The raw `ssid=` of wpa_supplicant STATUS (wpa's \\xNN escapes intact: normalise it with the core's normalize_ssid), None when
  not associated. Raises when the control socket is gone (a Wi-Fi reset): the caller fails closed."""
  from openpilot.common.hardware.comma.hardware import wpa_supplicant_cmd
  return wpa_supplicant_cmd("STATUS").get("ssid") or None


def network_is_wifi() -> bool:
  """HARDWARE.get_network_type() == wifi (the default route, not deviceState, which lags by up to 10 s). Raises on error."""
  from openpilot.cereal import log
  from openpilot.common.hardware import HARDWARE
  return bool(HARDWARE.get_network_type() == log.DeviceState.NetworkType.wifi)


def default_route_iface(route_path: str = "/proc/net/route") -> str | None:
  """The lowest-metric default route's interface (hardware.py get_default_route_iface's rule; the device has wlan0 at metric 600
  and ppp0 = LTE at 1000)."""
  with open(route_path) as f:
    routes = [(int(r[6]), r[0]) for line in f.readlines()[1:]
              if len(r := line.split()) > 6 and r[1] == "00000000" and int(r[3], 16) & 0x1]
  return min(routes)[1] if routes else None


def wlan_iface(route_path: str = "/proc/net/route") -> str | None:
  """The default route's interface when it is a wlan one (the BindInterface value), else None."""
  iface = default_route_iface(route_path)
  return iface if iface and iface.startswith("wlan") and _SAFE_IFACE.match(iface) else None


def parse_ip_addr(output: str) -> str | None:
  """First IPv4 of `ip -4 -o addr show dev <iface>`: `3: wlan0    inet 192.0.2.31/24 brd ... scope global ...`."""
  m = re.search(r"\binet (\d{1,3}(?:\.\d{1,3}){3})/", output)
  return m.group(1) if m else None


def iface_ipv4(iface: str, run: Callable = subprocess.run) -> str | None:
  """The interface's IPv4 address: SIOCGIFADDR first (no root needed), `ip -4 -o addr show dev` second, None when neither works."""
  if not iface or not _SAFE_IFACE.match(iface):
    return None
  if sys.platform == "linux":
    try:
      import fcntl
      import struct
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        res = fcntl.ioctl(s.fileno(), 0x8915, struct.pack("256s", iface.encode()[:15]))  # SIOCGIFADDR
      return socket.inet_ntoa(res[20:24])
    except Exception:
      pass
  try:
    r = run(["ip", "-4", "-o", "addr", "show", "dev", iface], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=2)
  except (OSError, subprocess.SubprocessError):
    return None
  return parse_ip_addr(r.stdout or "") if r.returncode == 0 else None


# ---------------------------------------------------------------------------------------------------------------------------------
# --print-argv: the two lines of the server checklist (2.9 step 5)

def split_dest(dest: str) -> tuple[str, str, int | None, str]:
  """`user@host:/path` or `user@host:port:/path` (CLI only; the daemon passes parsed fields from the core's parse_destination)."""
  user, sep, rest = dest.partition("@")
  if not sep:
    raise ValueError("destination needs user@host:path")
  parts = rest.split(":")
  if len(parts) == 3 and parts[1].isdigit():
    return user, parts[0], int(parts[1]), parts[2]
  if len(parts) == 2:
    return user, parts[0], None, parts[1]
  raise ValueError("destination needs user@host:path")


PLACEHOLDER_HOST = "<SERVER_IP>"


def print_argv(dest: str, probe: bool = False, port: int | None = None, key: str = KEY_PATH, known_hosts: str = KNOWN_HOSTS_PATH,
               root: str = SOURCE_ROOT, batch: str = BATCH_PATH, index: str = INDEX_PATH, bind_iface: str | None = None) -> list[str]:
  """The argv --print-argv prints (the builder's own output; the checklist's `<SERVER_IP>` placeholder passes through)."""
  user, host, dest_port, path = split_dest(dest)
  placeholder = host == PLACEHOLDER_HOST
  cfg = TransportConfig(user=user, host="SERVER_IP" if placeholder else host, path=path, port=port if port is not None else dest_port,
                        key=key, known_hosts=known_hosts, root=root, index=index, bind_iface=bind_iface)
  args = probe_argv(cfg) if probe else transfer_argv(cfg, batch)
  if placeholder:
    args[-1] = args[-1].replace("@SERVER_IP:", f"@{PLACEHOLDER_HOST}:", 1)
  return args


def main(argv: Sequence[str] | None = None) -> int:
  ap = argparse.ArgumentParser(prog="python -m openpilot.sunnypilot.log_archive.transport",
                               description="print the archive's rsync argv (server checklist 2.9 step 5)")
  ap.add_argument("--print-argv", action="store_true", required=True)
  ap.add_argument("--probe", action="store_true", help="the probe / index-only push argv instead of the per-batch transfer")
  ap.add_argument("--key", default=KEY_PATH)
  ap.add_argument("--known-hosts", default=KNOWN_HOSTS_PATH)
  ap.add_argument("--root", default=SOURCE_ROOT)
  ap.add_argument("--batch", default=BATCH_PATH)
  ap.add_argument("--index", default=INDEX_PATH)
  ap.add_argument("--dest", default=f"archive@{PLACEHOLDER_HOST}:/")
  ap.add_argument("--port", type=int, default=None)
  ap.add_argument("--bind-iface", default=None, help="the device adds -o BindInterface=<wlan iface>; omitted on a LAN test machine")
  a = ap.parse_args(argv)
  print(shlex.join(print_argv(a.dest, probe=a.probe, port=a.port, key=a.key, known_hosts=a.known_hosts, root=a.root,
                              batch=a.batch, index=a.index, bind_iface=a.bind_iface)))
  return 0


if __name__ == "__main__":
  sys.exit(main())
