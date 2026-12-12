"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): what the log archive watcher sends and what it remembers (plan 2.3, 2.4.6, 2.4.9).

- the private files under /data/hihy/log_archive (0700 dir, 0600 files, tmp + rename writes): networks.json, saved_networks.json,
  current_network.json, known_hosts, the key paths, archive_index.jsonl;
- the realdata scan: complete segments only (no *.lock, every payload file quiet for QUIET_S, never the live route's newest segment
  while started), payload rlog + qlog (+ qcamera.ts when the switch is on), boot/ and crash/ first, oldest first; incremental with a
  full rescan every FULL_RESCAN_S; the deleted-before-archive counter;
- MarkStore: the per-file xattr user.hihy.archive = b'1' (system/loggerd/xattr_cache), or a dict for tests;
- ArchiveIndex: the append-only JSON-lines index (write + fsync BEFORE any mark), torn last line truncated at construction;
- transfer_batch(): list -> rsync -> on exit 0 index line then marks; a deleter collision (a file gone before the start, exit 24,
  or exit 23 with only missing-source errors) = benign (counted, no failure).

stdlib + xattr_cache + transport at module level: no cereal, no Params, no raylib, nothing from rules.py.
"""
import json
import os
import re
import time
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field

from openpilot.system.loggerd import xattr_cache
from openpilot.sunnypilot.log_archive.transport import (ARCHIVE_DIR, BATCH_PATH, LOG_ROOT, RunResult, TransportConfig, files_from_lines,
                                                        transfer_argv, write_files_from)

MARK_ATTR = "user.hihy.archive"
MARK_VALUE = b"1"
QUIET_S = 10.0          # every payload file's mtime must be at least this old (closes loggerd's rotation window, 2.4.6)
FULL_RESCAN_S = 60.0    # full scan at start, then every 60 s, or when the realdata directory count changes
IMMEDIATE_DIRS = ("boot", "crash")
LOG_NAMES = ("rlog.zst", "rlog", "qlog.zst", "qlog")
QCAMERA = "qcamera.ts"
EXIT_VANISHED = 24      # rsync: some source files vanished (the deleter took them): benign
EXIT_PARTIAL = 23       # rsync: some files not transferred; benign only when every error is a missing source (2.4.6)
_MISSING_SOURCE_RE = re.compile(r'^(rsync: (\[sender\] )?)?(link_stat ".*" failed: No such file or directory \(2\)|file has vanished: ".*")$')
_EXIT_SUMMARY_RE = re.compile(r"^rsync (error|warning): some files.*\(code 2[34]\)")


# ---------------------------------------------------------------------------------------------------------------------------------
# files on the device (2.3)

@dataclass(frozen=True)
class ArchiveFiles:
  """The paths of 2.3 under one directory (tests pass a temp dir)."""
  root: str = ARCHIVE_DIR

  @property
  def key(self) -> str:
    return os.path.join(self.root, "id_ed25519")

  @property
  def pub(self) -> str:
    return os.path.join(self.root, "id_ed25519.pub")

  @property
  def known_hosts(self) -> str:
    return os.path.join(self.root, "known_hosts")

  @property
  def networks(self) -> str:
    return os.path.join(self.root, "networks.json")

  @property
  def saved_networks(self) -> str:
    return os.path.join(self.root, "saved_networks.json")

  @property
  def current_network(self) -> str:
    return os.path.join(self.root, "current_network.json")

  @property
  def index(self) -> str:
    return os.path.join(self.root, "archive_index.jsonl")

  def ensure_dir(self) -> None:
    """mkdir 0700 (whichever runs first, daemon or device page); an existing dir is forced back to 0700."""
    os.makedirs(self.root, mode=0o700, exist_ok=True)
    os.chmod(self.root, 0o700)


def _fsync_dir(d: str) -> None:
  try:
    fd = os.open(d, os.O_RDONLY)
  except OSError:
    return
  try:
    os.fsync(fd)
  except OSError:
    pass
  finally:
    os.close(fd)


def write_private(path: str, data: bytes, mode: int = 0o600) -> None:
  """tmp (same dir, created with `mode`) + fsync + rename + dir fsync: a reader sees the old or the new file, never half."""
  d = os.path.dirname(path) or "."
  tmp = os.path.join(d, f".{os.path.basename(path)}.tmp-{os.getpid()}")
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, mode)
  try:
    os.write(fd, data)
    os.fchmod(fd, mode)
    os.fsync(fd)
  except BaseException:
    os.close(fd)
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise
  os.close(fd)
  os.replace(tmp, path)
  _fsync_dir(d)


def write_private_json(path: str, obj, mode: int = 0o600) -> None:
  write_private(path, json.dumps(obj, ensure_ascii=False).encode(), mode)


def read_json(path: str):
  """Parsed JSON, or None when missing or unreadable."""
  try:
    with open(path, encoding="utf-8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def _str_list(v) -> list[str]:
  return [s for s in v if isinstance(s, str) and s] if isinstance(v, list) else []


def read_allowed_networks(path: str) -> list[str]:
  """networks.json {"v": 1, "allowed": [...]}; missing or malformed = [] (rule A fails closed)."""
  d = read_json(path)
  return _str_list(d.get("allowed")) if isinstance(d, dict) else []


def write_allowed_networks(path: str, allowed: Iterable[str]) -> None:
  write_private_json(path, {"v": 1, "allowed": sorted({s for s in allowed if isinstance(s, str) and s})})


class AllowedNetworks:
  """networks.json re-read only when its mtime/size changes (the page writes it; the daemon polls it every 10 s)."""
  def __init__(self, path: str):
    self.path = path
    self._sig: tuple | None = None
    self._allowed: list[str] = []

  def get(self) -> list[str]:
    try:
      st = os.stat(self.path)
      sig = (st.st_mtime_ns, st.st_size, st.st_ino)
    except OSError:
      self._sig, self._allowed = None, []
      return []
    if sig != self._sig:
      self._allowed = read_allowed_networks(self.path)
      self._sig = sig
    return list(self._allowed)


def read_saved_networks(path: str) -> list[str]:
  d = read_json(path)
  return _str_list(d.get("ssids")) if isinstance(d, dict) else []


def write_saved_networks(path: str, ssids: Iterable[str]) -> None:
  write_private_json(path, {"v": 1, "ssids": sorted({s for s in ssids if isinstance(s, str) and s})})


def read_current_network(path: str) -> str | None:
  d = read_json(path)
  ssid = d.get("ssid") if isinstance(d, dict) else None
  return ssid if isinstance(ssid, str) and ssid else None


def write_current_network(path: str, ssid: str | None) -> None:
  """{"v": 1, "ssid": "home"} or ssid null off Wi-Fi; the daemon writes it with the status write when the SSID changed."""
  write_private_json(path, {"v": 1, "ssid": ssid or None})


def read_known_hosts(path: str) -> str:
  try:
    with open(path, encoding="utf-8") as f:
      return f.read()
  except OSError:
    return ""


def write_known_hosts(path: str, line: str) -> None:
  """Exactly one line (the trusted server), replacing any previous content; only the trust slide gets here."""
  line = line.strip()
  if not line or "\n" in line or "\r" in line:
    raise ValueError("known_hosts takes exactly one line")
  write_private(path, (line + "\n").encode(), 0o600)


def forget_host(path: str) -> None:
  try:
    os.unlink(path)
  except FileNotFoundError:
    pass


def read_public_key(pub_path: str) -> str | None:
  try:
    with open(pub_path, encoding="utf-8") as f:
      line = f.read().strip()
  except OSError:
    return None
  return line if line.startswith("ssh-ed25519 ") else None


def ensure_index(path: str) -> None:
  """The probe pushes the index file, so it must exist (empty is fine): created 0644, never truncated."""
  fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
  os.close(fd)


# ---------------------------------------------------------------------------------------------------------------------------------
# marks

class MarkStore:
  def is_marked(self, path: str) -> bool:
    raise NotImplementedError

  def mark(self, path: str) -> None:
    raise NotImplementedError


class XattrMarkStore(MarkStore):
  """user.hihy.archive = b'1' on each FILE through xattr_cache (Linux os.getxattr, macOS ctypes). Anything but ENODATA raises
  (e.g. the file vanished mid-scan): the scan skips that directory for this round."""
  def is_marked(self, path: str) -> bool:
    return xattr_cache.getxattr(path, MARK_ATTR) == MARK_VALUE

  def mark(self, path: str) -> None:
    xattr_cache.setxattr(path, MARK_ATTR, MARK_VALUE)


class DictMarkStore(MarkStore):
  """In-memory marks for tests (tmpfs refuses user.* xattrs on the device's 4.9 kernel)."""
  def __init__(self):
    self.marked: set[str] = set()

  def is_marked(self, path: str) -> bool:
    return path in self.marked

  def mark(self, path: str) -> None:
    if not os.path.exists(path):
      raise FileNotFoundError(path)
    self.marked.add(path)


# ---------------------------------------------------------------------------------------------------------------------------------
# the scan (2.4.6)

@dataclass(frozen=True)
class Batch:
  """One rsync: a segment's unmarked payload, or every unmarked file of boot/ or crash/."""
  name: str                      # the realdata directory: "000001a7--ed20da60da--12", "boot", "crash"
  route: str                     # "000001a7--ed20da60da", or "boot" / "crash"
  seg: int | None                # None for boot/crash
  files: tuple[str, ...]         # absolute paths, in send order
  sizes: tuple[tuple[str, int], ...]   # (basename, bytes) per file, same order
  dir_mtime: float

  @property
  def bytes(self) -> int:
    return sum(s for _, s in self.sizes)

  @property
  def immediate(self) -> bool:
    return self.seg is None


def _dir_sort_key(d: str) -> list[str]:
  # uploader.py get_directory_sort: route string, then zero-padded segment number = chronological
  return [s.rjust(10, "0") for s in d.rsplit("--", 1)]


def parse_segment_name(name: str) -> tuple[str, int] | None:
  route, sep, seg = name.rpartition("--")
  if not sep or not route or not seg.isdigit():
    return None
  return route, int(seg)


@dataclass
class _ScanState:
  started: bool | None = None
  current_route: str | None = None
  include_qcamera: bool | None = None
  dir_count: int = -1
  last_full: float = -1e9
  hold_until: float | None = None
  pending: list[Batch] = field(default_factory=list)


class Archiver:
  """Pending work over one log root. `pending()` is cheap between full scans (one scandir for the directory count); a full scan
  examines every directory not yet finished. `complete()` appends the index line (fsync) and THEN marks."""

  def __init__(self, log_root: str = LOG_ROOT, marks: MarkStore | None = None, index_path: str | None = None,
               deleted_before_archive: int = 0, wall: Callable[[], float] = time.time,  # noqa: TID251 (file mtimes are wall clock)
               mono: Callable[[], float] = time.monotonic, quiet_s: float = QUIET_S, full_rescan_s: float = FULL_RESCAN_S):
    self.log_root = log_root
    self.marks = marks if marks is not None else XattrMarkStore()
    self.index = ArchiveIndex(index_path) if index_path else None
    self.deleted_before_archive = int(deleted_before_archive)
    self._wall = wall
    self._mono = mono
    self._quiet_s = quiet_s
    self._full_rescan_s = full_rescan_s
    self._done: set[str] = set()          # segment dirs whose logs are all marked (never revisited) or that hold nothing to send
    self._seen_pending: set[str] = set()  # segment dirs pending at the last full scan (the vanished-unmarked counter)
    self._s = _ScanState()
    self.full_scans = 0

  # -- scan ------------------------------------------------------------------------------------------------------------------------

  def _list_dirs(self) -> list[str]:
    try:
      with os.scandir(self.log_root) as it:
        return [e.name for e in it if e.is_dir(follow_symlinks=False)]
    except FileNotFoundError:
      return []

  def invalidate(self) -> None:
    """Force a full scan on the next pending() call."""
    self._s.last_full = -1e9

  def pending(self, started: bool, current_route: str | None, include_qcamera: bool, count_deleted: bool = True) -> list[Batch]:
    """Rule E: the batches to send, boot/ and crash/ first, then segments oldest first. count_deleted False (the archive is off
    or not set up): a pending directory the deleter removes is forgotten without bumping the deleted-before-archive counter."""
    dirs = self._list_dirs()
    s = self._s
    now_m = self._mono()
    due = (now_m - s.last_full >= self._full_rescan_s or len(dirs) != s.dir_count
           or (started, current_route or None, bool(include_qcamera)) != (s.started, s.current_route, s.include_qcamera)
           or (s.hold_until is not None and self._wall() >= s.hold_until))
    if due:
      self._full_scan(dirs, started, current_route or None, bool(include_qcamera), count_deleted)
      s.last_full = now_m
    return list(s.pending)

  def _full_scan(self, dirs: list[str], started: bool, current_route: str | None, include_qcamera: bool,
                 count_deleted: bool = True) -> None:
    s = self._s
    s.started, s.current_route, s.include_qcamera, s.dir_count = started, current_route, include_qcamera, len(dirs)
    now = self._wall()
    holds: list[float] = []
    present = set(dirs)

    # pending directories seen last time that are gone without being finished: the deleter got there first
    vanished = {n for n in self._seen_pending if n not in present and n not in self._done}
    if count_deleted:
      self.deleted_before_archive += len(vanished)
    self._done &= present

    batches: list[Batch] = []
    for name in IMMEDIATE_DIRS:
      if name in present:
        b, hold = self._scan_immediate(name, now)
        if b is not None:
          batches.append(b)
        if hold is not None:
          holds.append(hold)

    live_newest = None
    if started and current_route:
      live = [n for n in dirs if (p := parse_segment_name(n)) is not None and p[0] == current_route]
      live_newest = max(live, key=lambda n: parse_segment_name(n)[1]) if live else None

    seen: set[str] = set()
    for name in sorted((n for n in dirs if n not in IMMEDIATE_DIRS), key=_dir_sort_key):
      if name in self._done or name == live_newest:
        continue
      try:
        b, done, hold = self._scan_segment(name, include_qcamera, now)
      except OSError:
        continue   # a file vanished mid-scan (xattr/stat raised): next scan decides
      if done:
        self._done.add(name)
      if hold is not None:
        holds.append(hold)
      if b is not None:
        batches.append(b)
        seen.add(name)
    self._seen_pending = seen
    s.hold_until = min(holds) if holds else None
    s.pending = batches
    self.full_scans += 1

  def _payload_names(self, names: set[str], include_qcamera: bool) -> tuple[list[str], list[str]]:
    logs = [n for n in LOG_NAMES if n in names]
    extra = [QCAMERA] if include_qcamera and QCAMERA in names else []
    return logs, extra

  def _scan_segment(self, name: str, include_qcamera: bool, now: float) -> tuple[Batch | None, bool, float | None]:
    parsed = parse_segment_name(name)
    if parsed is None:
      return None, True, None   # not a segment directory: nothing of ours, never revisited
    path = os.path.join(self.log_root, name)
    names = set(os.listdir(path))
    if any(n.endswith(".lock") for n in names):
      return None, False, None  # still being written (or a stale lock from a power cut: cleared at the next boot)
    logs, extra = self._payload_names(names, include_qcamera)
    if not logs:
      return None, True, None
    unmarked_logs = [n for n in logs if not self.marks.is_marked(os.path.join(path, n))]
    if not unmarked_logs:
      return None, True, None   # rlog + qlog archived: never revisited (no qcamera backfill)
    send = unmarked_logs + [n for n in extra if not self.marks.is_marked(os.path.join(path, n))]
    stats = {n: os.stat(os.path.join(path, n)) for n in logs + extra}
    newest = max(st.st_mtime for st in stats.values())
    if now - newest < self._quiet_s:
      return None, False, newest + self._quiet_s
    batch = Batch(name=name, route=parsed[0], seg=parsed[1], files=tuple(os.path.join(path, n) for n in send),
                  sizes=tuple((n, stats[n].st_size) for n in send), dir_mtime=os.stat(path).st_mtime)
    return batch, False, None

  def _scan_immediate(self, name: str, now: float) -> tuple[Batch | None, float | None]:
    path = os.path.join(self.log_root, name)
    files: list[tuple[str, int]] = []
    holds: list[float] = []
    try:
      with os.scandir(path) as it:
        entries = sorted((e for e in it if e.is_file(follow_symlinks=False)), key=lambda e: e.name)
      for e in entries:
        if e.name.endswith(".lock") or e.name.startswith("."):
          continue
        try:
          if self.marks.is_marked(e.path):
            continue
          st = e.stat(follow_symlinks=False)
        except OSError:
          continue
        if now - st.st_mtime < self._quiet_s:
          holds.append(st.st_mtime + self._quiet_s)
          continue
        files.append((e.name, st.st_size))
      dir_mtime = os.stat(path).st_mtime
    except OSError:
      return None, None
    hold = min(holds) if holds else None
    if not files:
      return None, hold
    return Batch(name=name, route=name, seg=None, files=tuple(os.path.join(path, n) for n, _ in files), sizes=tuple(files),
                 dir_mtime=dir_mtime), hold

  # -- results ---------------------------------------------------------------------------------------------------------------------

  def note_vanished(self, batch: Batch) -> None:
    """rsync exit 24 (the deleter removed a file of this batch mid-send): counted once, rescan, no failure."""
    self.deleted_before_archive += 1
    self._seen_pending.discard(batch.name)
    self.invalidate()

  def complete(self, batch: Batch, meta: dict | None = None, pushed_ts: float | None = None) -> dict:
    """After rsync exit 0, in this order: append the index line + fsync, THEN mark every file of the batch. Returns the line.
    A file that vanished after the send is skipped; any other mark error propagates (the line stays on disk, 2.4.7)."""
    line = index_line(batch, meta or {}, self._wall() if pushed_ts is None else pushed_ts)
    if self.index is not None:
      self.index.append(line)
    for f in batch.files:
      try:
        self.marks.mark(f)
      except FileNotFoundError:
        pass
    s = self._s
    s.pending = [b for b in s.pending if b.name != batch.name]
    self._seen_pending.discard(batch.name)
    if not batch.immediate:
      if self._logs_all_marked(batch.name):
        self._done.add(batch.name)
      else:
        self.invalidate()
    return line

  def _logs_all_marked(self, name: str) -> bool:
    path = os.path.join(self.log_root, name)
    try:
      names = set(os.listdir(path))
      return all(self.marks.is_marked(os.path.join(path, n)) for n in LOG_NAMES if n in names)
    except OSError:
      return False


def summarize(batches: Sequence[Batch], deleted_before_archive: int) -> dict:
  """The status `pending` block: batches (boot/crash count as one each), bytes, the deleted counter."""
  return {"segments": len(batches), "bytes": sum(b.bytes for b in batches), "deleted_before_archive": int(deleted_before_archive)}


# ---------------------------------------------------------------------------------------------------------------------------------
# the index (2.4.9)

def _iso_utc(ts: float, z: bool) -> str:
  return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(ts)) + ("Z" if z else "")


def index_line(batch: Batch, meta: dict, pushed_ts: float) -> dict:
  """{"v", "route", "seg", "files", "dir_mtime", "pushed", "host", "commit", "release", "dongle"}; dir_mtime and pushed are UTC."""
  return {"v": 1, "route": batch.route, "seg": batch.seg, "files": dict(batch.sizes), "dir_mtime": _iso_utc(batch.dir_mtime, False),
          "pushed": _iso_utc(pushed_ts, True), "host": meta.get("host"), "commit": meta.get("commit"), "release": meta.get("release"),
          "dongle": meta.get("dongle")}


class ArchiveIndex:
  """archive_index.jsonl: append-only, one line per pushed batch; a torn last line (power cut mid-append) is truncated here."""
  def __init__(self, path: str):
    self.path = path
    self.truncated_bytes = self.repair()

  def repair(self) -> int:
    """Cut everything after the last newline; returns the bytes removed (0 for a missing, empty or clean file)."""
    try:
      size = os.path.getsize(self.path)
    except OSError:
      return 0
    if size == 0:
      return 0
    with open(self.path, "r+b") as f:
      f.seek(size - 1)
      if f.read(1) == b"\n":
        return 0
      keep, pos = 0, size
      while pos > 0:
        start = max(0, pos - 65536)
        f.seek(start)
        i = f.read(pos - start).rfind(b"\n")
        if i >= 0:
          keep = start + i + 1
          break
        pos = start
      f.truncate(keep)
      f.flush()
      os.fsync(f.fileno())
    return size - keep

  def append(self, line: dict) -> None:
    data = (json.dumps(line, separators=(", ", ": "), ensure_ascii=False) + "\n").encode()
    fd = os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    try:
      os.write(fd, data)
      os.fsync(fd)
    finally:
      os.close(fd)

  def lines(self) -> list[dict]:
    """Every decodable line (tests, the status row); an undecodable line is skipped."""
    out = []
    try:
      with open(self.path, encoding="utf-8") as f:
        for raw in f:
          try:
            out.append(json.loads(raw))
          except ValueError:
            continue
    except OSError:
      pass
    return out


# ---------------------------------------------------------------------------------------------------------------------------------
# one batch, end to end (the daemon's transferring phase calls this per batch)

@dataclass(frozen=True)
class BatchOutcome:
  batch: Batch
  result: RunResult
  completed: bool        # exit 0: index line written, files marked
  vanished: bool         # exit 24: benign, counted, rescan
  line: dict | None      # the index line written on completion


def only_vanished_errors(stderr) -> bool:
  """True when rsync's stderr holds at least one missing-source line and nothing else but the exit summary: a source file the
  deleter removed BEFORE rsync listed it (`link_stat ... failed: No such file or directory (2)`, exit 23) or while it ran
  (`file has vanished`, exit 24)."""
  lines = [ln.strip() for ln in (stderr if isinstance(stderr, str) else "").splitlines() if ln.strip()]
  missing = [ln for ln in lines if _MISSING_SOURCE_RE.match(ln)]
  return bool(missing) and all(ln in missing or _EXIT_SUMMARY_RE.match(ln) for ln in lines)


def _batch_gone(batch: Batch) -> bool:
  return any(not os.path.lexists(f) for f in batch.files)


def transfer_batch(archiver: Archiver, batch: Batch, cfg: TransportConfig, runner, meta: dict | None = None,
                   should_stop: Callable[[], bool] = lambda: False, batch_list: str = BATCH_PATH) -> BatchOutcome:
  """Write the --files-from list (payload, index last), run rsync, then: exit 0 -> complete (index line + fsync, then marks);
  exit 24, or exit 23 whose only errors are missing sources while a batch file is really gone -> note_vanished; anything else
  (incl. an abort) -> nothing marked, the caller classifies result.exit_code/stderr. A batch with a file already gone (the
  session works from a snapshot and the deleter goes oldest first, like us) is noted vanished without starting rsync."""
  if _batch_gone(batch):
    archiver.note_vanished(batch)
    return BatchOutcome(batch, RunResult(EXIT_VANISHED, "", False, 0.0), False, True, None)
  write_files_from(batch_list, files_from_lines(cfg.root, archiver.log_root, batch.files, cfg.index))
  result = runner.run(transfer_argv(cfg, batch_list), should_stop)
  if result.exit_code == 0:
    return BatchOutcome(batch, result, True, False, archiver.complete(batch, meta))
  if not result.aborted and (result.exit_code == EXIT_VANISHED or
                             (result.exit_code == EXIT_PARTIAL and only_vanished_errors(result.stderr) and _batch_gone(batch))):
    archiver.note_vanished(batch)
    return BatchOutcome(batch, result, False, True, None)
  return BatchOutcome(batch, result, False, False, None)
