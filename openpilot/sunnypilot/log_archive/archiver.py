"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): what the log archive watcher sends and what it remembers (plan 2.3, 2.4.6, 2.4.9).

- the private files under /data/hihy/log_archive (0700 dir, 0600 files, tmp + rename writes): networks.json, saved_networks.json,
  current_network.json, known_hosts, the key paths, archive_index.jsonl;
- the realdata scan: complete segments only (no *.lock, every payload file quiet for QUIET_S, never the live route's newest segment
  while started), payload rlog + qlog (qcamera.ts by its switch), boot/ and crash/ first, oldest first; incremental with a
  full rescan every FULL_RESCAN_S; the deleted-before-archive counter;
- MarkStore: the per-file xattr user.hihy.archive = b'1' (system/loggerd/xattr_cache), or a dict for tests;
- ArchiveIndex: the append-only JSON-lines index (write + fsync BEFORE any mark), torn last line truncated at construction;
- transfer_chunk() (r95): ONE rsync for a chunk of up to CHUNK_SEGMENTS segments / CHUNK_BYTES (boot/crash batches go alone): on exit 0
  and ONLY then, per segment: index line, then marks. Any other end (failure, abort, stop) marks nothing and the chunk is sent again
  later (rsync skips what already landed). The -v output feeds ChunkProgress, a display-only counter that never marks.
  transfer_batch() = a chunk of one;
- transfer_batch(): list -> rsync -> on exit 0 index line then marks; a deleter collision (a file gone before the start, exit 24,
  or exit 23 with only missing-source errors) = benign (counted, no failure);
- HL-FEAT(log-archive-delete): delete after archiving (the LogArchiveDeleteAfterUpload switch, r91): Archiver.delete_archived() removes ONE whole segment
  directory after re-checking, right then, that it is a real segment directory inside the log root, not the live segment, holds no
  *.lock, is quiet, and that every payload file is marked; Archiver.sweep_archived() does the same for the backlog, oldest first,
  a bounded number per call. Neither ever touches the deleted-before-archive counter. A file whose size changed after the scan is
  not marked by complete() (r95). Both take an optional `only` set (segments the index shows were sent to the CURRENT server).

- HL-FEAT(log-archive-order): three steps: every segment's logs, then every segment's low-res video (Batch.kind "lowres", the
  LogArchiveIncludeQcamera switch), then HD video, each oldest first. The low-res video is also sent for segments whose logs went
  earlier without it;
- HL-FEAT(log-archive-video): HD video (the LogArchiveIncludeVideo switch, default off). With it on, a segment's fcamera / ecamera /
  dcamera .hevc files are a batch of their own (Batch.kind "video"). Every video batch comes AFTER every other batch in
  pending(), a segment is finished only when its logs AND its video are marked, video is also sent for segments whose logs went
  earlier, and the delete checks ask for the video's marks and index lines like they do for the logs. With it off nothing here
  differs from before: video is neither sent nor asked about, and a delete takes it with the segment.

stdlib + xattr_cache + transport at module level: no cereal, no Params, no raylib, nothing from rules.py.
"""
import json
import os
import re
import stat
import threading
import time
from collections import deque
from collections.abc import Callable, Container, Iterable, Mapping, Sequence
from dataclasses import dataclass, field

from openpilot.system.loggerd import xattr_cache
from openpilot.sunnypilot.log_archive.transport import (ARCHIVE_DIR, BATCH_PATH, LOG_ROOT, RunResult, TransportConfig,
                                                        files_from_lines_chunk, transfer_argv, write_files_from)

MARK_ATTR = "user.hihy.archive"
MARK_VALUE = b"1"
QUIET_S = 10.0          # every payload file's mtime must be at least this old (closes loggerd's rotation window, 2.4.6)
FULL_RESCAN_S = 60.0    # full scan at start, then every 60 s, or when the realdata directory count changes
IMMEDIATE_DIRS = ("boot", "crash")
LOG_NAMES = ("rlog.zst", "rlog", "qlog.zst", "qlog")
QCAMERA = "qcamera.ts"
RCAMERA = "rcamera.ts"  # HL-FEAT(rear-camera): the dash cam's rear view. Low-res video like qcamera: goes wherever and whenever that goes
LOWRES_NAMES = (QCAMERA, RCAMERA)
VIDEO_NAMES = ("fcamera.hevc", "ecamera.hevc", "dcamera.hevc")   # HL-FEAT(log-archive-video): forward, wide and cabin HD video (loggerd.h)
KIND_LOGS = "logs"      # a segment's rlog / qlog, or a boot / crash batch
KIND_LOWRES = "lowres"  # HL-FEAT(log-archive-order): a segment's qcamera.ts and rcamera.ts
KIND_VIDEO = "video"    # a segment's HD video files
KIND_ORDER = (KIND_LOGS, KIND_LOWRES, KIND_VIDEO)   # the send order: all of one kind before any of the next
EXIT_VANISHED = 24      # rsync: some source files vanished (the deleter took them): benign
EXIT_PARTIAL = 23       # rsync: some files not transferred; benign only when every error is a missing source (2.4.6)
CHUNK_SEGMENTS = 10     # r95: segments per rsync (one ssh connection + one rsync start for the lot)
CHUNK_BYTES = 150 * 1024 * 1024   # r95: a chunk stops growing past this (a single bigger segment still goes alone)
DELETE_RETRY_S = 600.0  # a segment directory whose delete failed (permissions, a busy file) is not tried again before this
SWEEP_RELIST_S = 60.0   # the backlog sweep lists the log root again at most this often once its queue is empty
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

  def is_marked_fresh(self, path: str) -> bool:
    """The mark as it is on the file NOW (no cache): what the delete check asks."""
    return self.is_marked(path)

  def forget(self, path: str) -> None:
    """The file is gone: drop whatever is remembered about it."""


class XattrMarkStore(MarkStore):
  """user.hihy.archive = b'1' on each FILE through xattr_cache (Linux os.getxattr, macOS ctypes). Anything but ENODATA raises
  (e.g. the file vanished mid-scan): the scan skips that directory for this round."""
  def is_marked(self, path: str) -> bool:
    return xattr_cache.getxattr(path, MARK_ATTR) == MARK_VALUE

  def mark(self, path: str) -> None:
    xattr_cache.setxattr(path, MARK_ATTR, MARK_VALUE)

  def is_marked_fresh(self, path: str) -> bool:
    self.forget(path)   # xattr_cache never expires an entry: read the file itself
    return self.is_marked(path)

  def forget(self, path: str) -> None:
    xattr_cache._cached_attributes.pop((path, MARK_ATTR), None)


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

  def forget(self, path: str) -> None:
    self.marked.discard(path)


# ---------------------------------------------------------------------------------------------------------------------------------
# the scan (2.4.6)

@dataclass(frozen=True)
class Batch:
  """One rsync: a segment's unmarked payload, or every unmarked file of boot/ or crash/."""
  name: str                      # the realdata directory: "000001a7--abcdef0123--12", "boot", "crash"
  route: str                     # "000001a7--abcdef0123", or "boot" / "crash"
  seg: int | None                # None for boot/crash
  files: tuple[str, ...]         # absolute paths, in send order
  sizes: tuple[tuple[str, int], ...]   # (basename, bytes) per file, same order
  dir_mtime: float
  kind: str = KIND_LOGS          # KIND_LOWRES / KIND_VIDEO: the segment's video, batches of their own, sent in KIND_ORDER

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
  # isdigit() is also true for '²' and other non-ASCII digits that int() refuses (r97): such a name is not a segment, it must not raise
  if not sep or not route or not seg.isascii() or not seg.isdigit():
    return None
  try:
    return route, int(seg)
  except ValueError:
    return None


class Keep:
  """Why delete_archived() left a directory alone (DeleteOutcome.kept). None of these is a failure."""
  NOT_SEGMENT = "not_segment"   # boot, crash, or any name parse_segment_name() refuses
  NOT_DIR = "not_dir"           # a symlink or a file where the directory should be
  OUTSIDE = "outside"           # resolves outside the log root
  NO_ROUTE = "no_route"         # the car is started and the live route is unknown: nothing is deleted
  LIVE = "live"                 # the live route's newest segment while started
  LOCKED = "locked"             # a *.lock file: still being written
  UNEXPECTED = "unexpected"     # a sub-directory, or a payload name that is not a regular file
  NO_LOGS = "no_logs"           # no rlog / qlog here: nothing proves it was archived
  UNMARKED = "unmarked"         # a payload file is not marked: the normal scan decides
  YOUNG = "young"               # a file changed within the quiet period
  GONE = "gone"                 # already removed by someone else (the stock deleter)
  NOT_COVERED = "not_covered"   # r97: a payload file the index does not show (at this size) was sent to the CURRENT destination
  REAR_KEPT = "rear_kept"       # HL-FEAT(rear-camera): the low-res switch is off and the rear view here is not on the CURRENT destination
  HD_KEPT = "hd_kept"           # HL-FEAT(hd-keep): the HD video switch is off and an HD file here is not on the CURRENT destination
  OTHER_SERVER = "other_server"  # not in the caller's `only` set: the index does not show it was sent to the CURRENT server (r95, DL-3)


@dataclass(frozen=True)
class DeleteOutcome:
  name: str
  deleted: bool              # the whole directory is gone and it was us
  bytes: int = 0             # bytes of the files we removed (also on a partial delete)
  kept: str | None = None    # a Keep reason: nothing was touched
  error: str | None = None   # the exception type of a delete that failed part way (retried after DELETE_RETRY_S)


@dataclass(frozen=True)
class SweepOutcome:
  deleted: int = 0           # segment directories removed
  bytes: int = 0
  failed: int = 0            # deletes that raised
  examined: int = 0
  remaining: int = 0         # names still queued for the next call
  error: str | None = None   # the exception type of the last failed delete


@dataclass
class _ScanState:
  started: bool | None = None
  current_route: str | None = None
  include_qcamera: bool | None = None
  include_video: bool | None = None
  dir_count: int = -1
  last_full: float = -1e9
  hold_until: float | None = None
  pending: list[Batch] = field(default_factory=list)


class Archiver:
  """Pending work over one log root. `pending()` is cheap between full scans (one scandir for the directory count); a full scan
  examines every directory not yet finished. `complete()` appends the index line (fsync) and THEN marks."""

  def __init__(self, log_root: str = LOG_ROOT, marks: MarkStore | None = None, index_path: str | None = None,
               deleted_before_archive: int = 0, wall: Callable[[], float] = time.time,  # noqa: TID251 (file mtimes are wall clock)
               mono: Callable[[], float] = time.monotonic, quiet_s: float = QUIET_S, full_rescan_s: float = FULL_RESCAN_S,
               sweep_relist_s: float = SWEEP_RELIST_S):
    self.log_root = log_root
    self.marks = marks if marks is not None else XattrMarkStore()
    self.index = ArchiveIndex(index_path) if index_path else None
    self.deleted_before_archive = int(deleted_before_archive)
    self._wall = wall
    self._mono = mono
    self._quiet_s = quiet_s
    self._full_rescan_s = full_rescan_s
    self._sweep_relist_s = sweep_relist_s
    self._done: set[str] = set()          # segment dirs whose payload is all marked (never revisited) or that hold nothing to send
    self._hd_kept: set[str] = set()       # HL-FEAT(hd-keep): finished segment dirs that hold unsent HD video (its switch is off)
    self._seen_pending: set[str] = set()  # segment dirs pending at the last full scan (the vanished-unmarked counter)
    self._s = _ScanState()
    self.full_scans = 0
    self._delete_failed: dict[str, float] = {}   # segment dir -> monotonic time of its failed delete
    self._sweep_queue: deque[str] = deque()
    self._sweep_listed = -1e9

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

  def pending(self, started: bool, current_route: str | None, include_qcamera: bool, count_deleted: bool = True,
              include_video: bool = False) -> list[Batch]:
    """Rule E: the batches to send, boot/ and crash/ first, then segments' logs, then (include_qcamera) their low-res video,
    then (include_video) their HD video, each oldest first. count_deleted False (the archive is off or not set up): a pending
    directory the deleter removes is forgotten without bumping the deleted-before-archive counter."""
    dirs = self._list_dirs()
    s = self._s
    now_m = self._mono()
    video = bool(include_video)
    if (bool(include_qcamera), video) != (s.include_qcamera, s.include_video):
      self._done.clear()   # "finished" was judged under other settings: every directory is looked at again
      self._hd_kept.clear()
    due = (now_m - s.last_full >= self._full_rescan_s or len(dirs) != s.dir_count
           or (started, current_route or None, bool(include_qcamera), video) != (s.started, s.current_route, s.include_qcamera, s.include_video)
           or (s.hold_until is not None and self._wall() >= s.hold_until))
    if due:
      self._full_scan(dirs, started, current_route or None, bool(include_qcamera), count_deleted, video)
      s.last_full = now_m
    return list(s.pending)

  def _full_scan(self, dirs: list[str], started: bool, current_route: str | None, include_qcamera: bool,
                 count_deleted: bool = True, include_video: bool = False) -> None:
    s = self._s
    s.started, s.current_route, s.include_qcamera, s.dir_count = started, current_route, include_qcamera, len(dirs)
    s.include_video = include_video
    now = self._wall()
    holds: list[float] = []
    present = set(dirs)

    # pending directories seen last time that are gone without being finished: the deleter got there first
    vanished = {n for n in self._seen_pending if n not in present and n not in self._done}
    if count_deleted:
      self.deleted_before_archive += len(vanished)
    self._done &= present
    self._hd_kept &= present

    by_kind: dict[str, list[Batch]] = {k: [] for k in KIND_ORDER}
    for name in IMMEDIATE_DIRS:
      if name in present:
        b, hold = self._scan_immediate(name, now)
        if b is not None:
          by_kind[KIND_LOGS].append(b)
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
        found, done, hold = self._scan_segment(name, include_qcamera, now, include_video)
      except OSError:
        continue   # a file vanished mid-scan (xattr/stat raised): next scan decides
      if done:
        self._done.add(name)
        self._note_hd_kept(name, include_video)
      if hold is not None:
        holds.append(hold)
      for b in found:
        by_kind[b.kind].append(b)
        if b.kind == KIND_LOGS:
          seen.add(name)   # pending LOGS only: the deleted-before-archive counter and the sweep's skip list are about logs
    self._seen_pending = seen
    s.hold_until = min(holds) if holds else None
    s.pending = [b for k in KIND_ORDER for b in by_kind[k]]   # HL-FEAT(log-archive-order)
    self.full_scans += 1

  def _note_hd_kept(self, name: str, include_video: bool) -> None:
    """HL-FEAT(hd-keep): remember a finished segment whose HD video stays behind because its switch is off (for the status only)"""
    if include_video:
      return
    path = os.path.join(self.log_root, name)
    try:
      names = set(os.listdir(path))
      if any(n in names for n in LOG_NAMES) and any(not self.marks.is_marked(os.path.join(path, n)) for n in self._video_names(names, True)):
        self._hd_kept.add(name)
    except OSError:
      pass

  @property
  def hd_kept(self) -> int:
    """segments (minutes of driving) whose HD video was not sent and waits for its switch"""
    return len(self._hd_kept)

  def _payload_names(self, names: set[str], include_qcamera: bool) -> tuple[list[str], list[str]]:
    logs = [n for n in LOG_NAMES if n in names]
    extra = [n for n in LOWRES_NAMES if n in names] if include_qcamera else []
    return logs, extra

  def _video_names(self, names: set[str], include_video: bool) -> list[str]:
    return [n for n in VIDEO_NAMES if n in names] if include_video else []

  def _names_by_kind(self, names: set[str], include_qcamera: bool, include_video: bool) -> dict[str, list[str]]:
    """what of a segment is sent under these switches, by batch kind"""
    logs, lowres = self._payload_names(names, include_qcamera)
    return {KIND_LOGS: logs, KIND_LOWRES: lowres, KIND_VIDEO: self._video_names(names, include_video)}

  def _scan_segment(self, name: str, include_qcamera: bool, now: float,
                    include_video: bool = False) -> tuple[list[Batch], bool, float | None]:
    """(a batch per kind with something unmarked, finished, hold-until or None)"""
    parsed = parse_segment_name(name)
    if parsed is None:
      return [], True, None   # not a segment directory: nothing of ours, never revisited
    path = os.path.join(self.log_root, name)
    names = set(os.listdir(path))
    if any(n.endswith(".lock") for n in names):
      return [], False, None  # still being written (or a stale lock from a power cut: cleared at the next boot)
    payload = self._names_by_kind(names, include_qcamera, include_video)
    if not payload[KIND_LOGS]:
      return [], True, None   # no log here: nothing of this directory is sent, its video neither
    unmarked = {k: [n for n in ns if not self.marks.is_marked(os.path.join(path, n))] for k, ns in payload.items()}
    if not any(unmarked.values()):
      return [], True, None   # everything the switches ask for is archived: never revisited
    stats = {n: os.stat(os.path.join(path, n)) for ns in payload.values() for n in ns}
    newest = max(st.st_mtime for st in stats.values())
    if now - newest < self._quiet_s:
      return [], False, newest + self._quiet_s
    dir_mtime = os.stat(path).st_mtime
    return [Batch(name=name, route=parsed[0], seg=parsed[1], files=tuple(os.path.join(path, n) for n in ns),
                  sizes=tuple((n, stats[n].st_size) for n in ns), dir_mtime=dir_mtime, kind=k)
            for k, ns in unmarked.items() if ns], False, None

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
    """rsync exit 24 (the deleter removed a file of this batch mid-send): counted once, rescan, no failure. The counter is
    about logs that were lost: a video batch that vanished is not counted."""
    if batch.kind == KIND_LOGS:
      self.deleted_before_archive += 1
      self._seen_pending.discard(batch.name)
    self.invalidate()

  def complete(self, batch: Batch, meta: dict | None = None, pushed_ts: float | None = None) -> dict:
    """After rsync exit 0, in this order: append the index line + fsync, THEN mark every file of the batch. Returns the line.
    A file that vanished after the send is skipped; any other mark error propagates (the line stays on disk, 2.4.7).
    A file whose size is no longer the scan's (written to since rsync read it) is NOT marked: what the server holds is unknown, so
    it is sent again once it is quiet, and a mark can never license the delete of data that was not copied (r95, DL-4)."""
    line = index_line(batch, meta or {}, self._wall() if pushed_ts is None else pushed_ts)
    if self.index is not None:
      self.index.append(line)
    sizes = dict(batch.sizes)
    changed = False
    for f in batch.files:
      try:
        if os.stat(f).st_size != sizes.get(os.path.basename(f)):
          changed = True
          continue
        self.marks.mark(f)
      except FileNotFoundError:
        pass
    s = self._s
    s.pending = [b for b in s.pending if (b.name, b.kind) != (batch.name, batch.kind)]   # the segment's other batches stay
    if batch.kind == KIND_LOGS:
      self._seen_pending.discard(batch.name)
    if not batch.immediate:
      ok = self._all_marked(batch.name, bool(s.include_qcamera), bool(s.include_video))
      if all(ok.values()):
        self._done.add(batch.name)
        self._note_hd_kept(batch.name, bool(s.include_video))
      elif not ok[batch.kind]:
        self.invalidate()   # a file of THIS batch was not marked (it changed after the scan): looked at again
    elif changed:
      self.invalidate()
    return line

  def _all_marked(self, name: str, include_qcamera: bool, include_video: bool) -> dict[str, bool]:
    """by batch kind: every file of the directory that is sent under these switches is marked"""
    path = os.path.join(self.log_root, name)
    try:
      payload = self._names_by_kind(set(os.listdir(path)), include_qcamera, include_video)
      return {k: all(self.marks.is_marked(os.path.join(path, n)) for n in ns) for k, ns in payload.items()}
    except OSError:
      return dict.fromkeys(KIND_ORDER, False)

  # -- delete after archiving (r91) -------------------------------------------------------------------------------------------------

  def _delete_plan(self, name: str, dirs: Iterable[str], started: bool, current_route: str | None,
                   include_qcamera: bool, only: Mapping[str, Mapping[str, Container[int]]] | None = None,
                   include_video: bool = False) -> tuple[str | None, list[tuple[str, int]]]:
    """(Keep reason, []) or (None, [(path, bytes), ...] in delete order). Everything is read from the disk in this call: the
    directory itself, its listing, the locks, the marks (uncached) and the mtimes. Raises OSError when something vanishes."""
    parsed = parse_segment_name(name)
    if parsed is None or name in IMMEDIATE_DIRS or name in (".", "..") or "/" in name or os.sep in name or "\0" in name:
      return Keep.NOT_SEGMENT, []
    if only is not None and name not in only:
      return Keep.OTHER_SERVER, []
    path = os.path.join(self.log_root, name)
    if not stat.S_ISDIR(os.lstat(path).st_mode):
      return Keep.NOT_DIR, []     # lstat: a symlink to a directory is not a directory here
    if os.path.realpath(path) != os.path.join(os.path.realpath(self.log_root), name):
      return Keep.OUTSIDE, []
    if started:
      if not current_route:
        return Keep.NO_ROUTE, []
      if parsed[0] == current_route and not any(p[0] == current_route and p[1] > parsed[1]
                                                for p in map(parse_segment_name, dirs) if p is not None):
        return Keep.LIVE, []
    with os.scandir(path) as it:
      entries = {e.name: e for e in it}
    if any(n.endswith(".lock") for n in entries):
      return Keep.LOCKED, []
    logs, extra = self._payload_names(set(entries), include_qcamera)
    # HL-FEAT(log-archive-video): with the video switch on, the HD video is payload like the logs: marked, in the index, or no delete
    extra = extra + self._video_names(set(entries), include_video)
    if any(e.is_dir(follow_symlinks=False) for e in entries.values()) or \
       not all(entries[n].is_file(follow_symlinks=False) for n in logs + extra):
      return Keep.UNEXPECTED, []
    if not logs:
      return Keep.NO_LOGS, []
    if not all(self.marks.is_marked_fresh(os.path.join(path, n)) for n in logs + extra):
      return Keep.UNMARKED, []
    stats = {n: e.stat(follow_symlinks=False) for n, e in entries.items()}
    if only is not None:
      # HL-FIX(log-archive-dest-scope): marks are per file, not per server, so a mark alone proves nothing about THIS destination (a
      # qlog marked for server A and an rlog sent to server B would look whole). Every payload file must be in an index line for the
      # current destination, at the size it has now (a file that grew after its send is not covered either).
      covered = only[name]
      if not all(stats[n].st_size in covered.get(n, ()) for n in logs + extra):
        return Keep.NOT_COVERED, []
    if self._wall() - max(st.st_mtime for st in stats.values()) < self._quiet_s:
      return Keep.YOUNG, []
    # HL-FEAT(hd-keep): HD video that is not on the server is never deleted from here, also with its switch off (nothing is sent then).
    # Switched on again it is sent and the segment goes. When space runs out the stock deleter removes the oldest segments first
    if not include_video and any(not self.marks.is_marked_fresh(os.path.join(path, n)) or
                                 (only is not None and stats[n].st_size not in only[name].get(n, ()))
                                 for n in self._video_names(set(entries), True)):
      return Keep.HD_KEPT, []
    # HL-FEAT(rear-camera): the same for the rear view, which goes with the low-res video: with that switch off it was never sent
    if not include_qcamera and RCAMERA in entries and (not self.marks.is_marked_fresh(os.path.join(path, RCAMERA)) or
                                                       (only is not None and stats[RCAMERA].st_size not in only[name].get(RCAMERA, ()))):
      return Keep.REAR_KEPT, []
    # the marked logs go last: until the directory is gone they keep saying "archived", so a delete cut short (power, an error)
    # is finished by a later sweep and is never mistaken for pending work
    last = [n for n in extra + logs if n in entries]
    order = sorted(n for n in entries if n not in last) + last
    return None, [(os.path.join(path, n), stats[n].st_size) for n in order]

  def delete_archived(self, name: str, started: bool, current_route: str | None, include_qcamera: bool,
                      dirs: Iterable[str] | None = None, only: Mapping[str, Mapping[str, Container[int]]] | None = None,
                      include_video: bool = False) -> DeleteOutcome:
    """Remove the whole segment directory `name` when, checked right now, it is a real segment directory inside the log root, not
    the live route's newest segment, without a *.lock, quiet, and every payload file under the current qcamera switch is marked
    (at least one log). Never raises; never touches the deleted-before-archive counter. A file or the directory that someone
    else removed first (the stock deleter, the uploader) is fine; any other error stops this delete and parks the name for
    DELETE_RETRY_S. `only`, when given, is what the index shows was sent to the CURRENT destination: {segment name: {file name: sizes
    sent}} (see log_archived._sent_proof). A name not in it is kept (Keep.OTHER_SERVER); so is one with a payload file that is not in
    it at its current size (Keep.NOT_COVERED, r97). include_video: the segment's HD video files count as payload too (marked and
    covered, or the directory is kept); False = nothing of it is sent, and a directory with HD video that is not on the current
    destination is kept (Keep.HD_KEPT)."""
    path = os.path.join(self.log_root, name)
    try:
      kept, plan = self._delete_plan(name, self._list_dirs() if dirs is None else dirs, started, current_route or None,
                                     bool(include_qcamera), only, bool(include_video))
    except FileNotFoundError:
      return DeleteOutcome(name, False, kept=Keep.GONE)
    except Exception as e:
      self._delete_failed[name] = self._mono()
      return DeleteOutcome(name, False, error=type(e).__name__)
    if kept is not None:
      return DeleteOutcome(name, False, kept=kept)
    freed = 0
    try:
      for f, size in plan:
        try:
          os.unlink(f)
          freed += size
        except FileNotFoundError:
          pass
        self.marks.forget(f)
      try:
        os.rmdir(path)
      except FileNotFoundError:
        pass
    except Exception as e:   # permissions, a file that appeared since the listing (rmdir: not empty), a read-only remount
      self._delete_failed[name] = self._mono()
      return DeleteOutcome(name, False, bytes=freed, error=type(e).__name__)
    self._forget_dir(name)
    return DeleteOutcome(name, True, bytes=freed)

  def _forget_dir(self, name: str) -> None:
    """Our own delete: not pending, not "deleted before archiving", and no full rescan just because the count went down."""
    s = self._s
    self._done.discard(name)
    self._hd_kept.discard(name)
    self._seen_pending.discard(name)
    self._delete_failed.pop(name, None)
    s.pending = [b for b in s.pending if b.name != name]
    if s.dir_count > 0:
      s.dir_count -= 1

  def sweep_archived(self, started: bool, current_route: str | None, include_qcamera: bool, max_delete: int, max_examine: int,
                     should_stop: Callable[[], bool] = lambda: False, only: Mapping[str, Mapping[str, Container[int]]] | None = None,
                     include_video: bool = False) -> SweepOutcome:
    """The backlog: segment directories archived earlier, oldest first. One call examines at most `max_examine` directories and
    deletes at most `max_delete`, and stops early when should_stop() says so (asked before every directory); the rest waits in
    the queue for the next call. An empty queue is filled from one listing of the log root, at most every SWEEP_RELIST_S.
    Every directory goes through delete_archived(), so each one is re-checked on the disk right before it is removed."""
    now_m = self._mono()
    q = self._sweep_queue
    dirs: list[str] | None = None
    if not q:
      if now_m - self._sweep_listed < self._sweep_relist_s:
        return SweepOutcome()
      self._sweep_listed = now_m
      dirs = self._list_dirs()
      self._delete_failed = {n: t for n, t in self._delete_failed.items() if now_m - t < DELETE_RETRY_S}
      # names the last full scan saw as pending have unmarked logs: not worth a look (delete_archived would refuse them anyway)
      q.extend(sorted((n for n in dirs if n not in IMMEDIATE_DIRS and parse_segment_name(n) is not None
                       and n not in self._seen_pending and n not in self._delete_failed
                       and (only is None or n in only)), key=_dir_sort_key))
    deleted = freed = failed = examined = 0
    error = None
    while q and deleted < max_delete and examined < max_examine and not should_stop():
      if dirs is None:
        dirs = self._list_dirs()   # for the live-segment rule: listed in this call, never carried over from an earlier one
      name = q.popleft()
      examined += 1
      out = self.delete_archived(name, started, current_route, include_qcamera, dirs, only, include_video)
      freed += out.bytes
      if out.deleted:
        deleted += 1
      elif out.error is not None:
        failed += 1
        error = out.error
    return SweepOutcome(deleted, freed, failed, examined, len(q), error)


def summarize(batches: Sequence[Batch], deleted_before_archive: int) -> dict:
  """The status `pending` block: directories with something to send (boot/crash count as one each; a segment whose logs and
  video all wait counts once, so the count is still minutes of driving), bytes, the deleted counter."""
  return {"segments": len({b.name for b in batches}), "bytes": sum(b.bytes for b in batches),
          "deleted_before_archive": int(deleted_before_archive)}


# ---------------------------------------------------------------------------------------------------------------------------------
# the index (2.4.9)

def _iso_utc(ts: float, z: bool) -> str:
  return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(ts)) + ("Z" if z else "")


def index_line(batch: Batch, meta: dict, pushed_ts: float) -> dict:
  """{"v", "route", "seg", "files", "dir_mtime", "pushed", "host", "commit", "release", "dongle", "dest"}; dir_mtime and pushed are UTC.
  HL-FIX(log-archive-dest-scope): "dest" = rules.dest_identity of the destination the segment was sent to. Lines written before r97
  have no "dest": the delete checks never match them (a host alone cannot prove the same folder)."""
  return {"v": 1, "route": batch.route, "seg": batch.seg, "files": dict(batch.sizes), "dir_mtime": _iso_utc(batch.dir_mtime, False),
          "pushed": _iso_utc(pushed_ts, True), "host": meta.get("host"), "commit": meta.get("commit"), "release": meta.get("release"),
          "dongle": meta.get("dongle"), "dest": meta.get("dest")}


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


@dataclass(frozen=True)
class ChunkOutcome:
  """What one rsync over a chunk came to. `batches` = the segments rsync was actually asked to send (the ones already gone before the
  start are not in it). exit 0 -> completed, `lines` = one index line per batch, in order. A deleter collision -> `gone` = the
  batches whose files are really gone now (noted vanished, one count each), `retry` = the rest were not marked and can be sent
  again at once; `vanished` with no `gone` = exit 24 with every file still there (counted once, nothing retried)."""
  batches: tuple[Batch, ...]
  gone: tuple[Batch, ...]
  result: RunResult | None     # None: nothing was left to send
  completed: bool
  vanished: bool
  retry: bool
  lines: tuple[dict, ...]
  moved: bool = False   # HL-FIX(log-archive-dest-scope): rsync exited 0 but the destination changed meanwhile: nothing indexed, marked or deleted


# HL-FEAT(log-archive-chunks): one rsync per chunk of segments (r95), see transfer_chunk
def make_chunks(batches: Sequence[Batch], max_segments: int | None = None, max_bytes: int | None = None) -> list[list[Batch]]:
  """Order kept. A boot/crash batch is a chunk of its own; segments fill a chunk until `max_segments` or `max_bytes` (a segment
  alone over the cap still forms a chunk by itself). The caps default to CHUNK_SEGMENTS / CHUNK_BYTES as they are now. A chunk
  holds one kind: the first batch of the next kind starts a new chunk (a segment's logs and video never share an rsync)."""
  max_segments = CHUNK_SEGMENTS if max_segments is None else max_segments
  max_bytes = CHUNK_BYTES if max_bytes is None else max_bytes
  chunks: list[list[Batch]] = []
  cur: list[Batch] = []
  size = 0
  for b in batches:
    if b.immediate:
      if cur:
        chunks.append(cur)
        cur, size = [], 0
      chunks.append([b])
      continue
    if cur and (len(cur) >= max_segments or size + b.bytes > max_bytes or b.kind != cur[-1].kind):
      chunks.append(cur)
      cur, size = [], 0
    cur.append(b)
    size += b.bytes
  if cur:
    chunks.append(cur)
  return chunks


class ChunkProgress:
  """The live 'n of total' counter of one chunk. DISPLAY ONLY: it never marks, deletes or decides anything; the marks come from
  rsync's exit 0. Input = rsync's -v lines, one path per finished file (any thread; the other -v lines match no segment and fall away).
  rsync sorts its file list by path, so segments go in NAME order (not the queue's numeric order: `--10` before `--9`): a segment
  counts as finished when all its files were reported, or when a segment later in that name order has shown up (files rsync skips
  because they are already on the server print nothing). A line
  that is not understood is ignored."""
  def __init__(self, batches: Sequence[Batch]):
    self._batches = list(batches)
    self._index = {b.name: i for i, b in enumerate(self._batches)}
    order = sorted(range(len(self._batches)), key=lambda i: self._batches[i].name)
    self._rank = {i: r for r, i in enumerate(order)}
    self._files = [{os.path.basename(f) for f in b.files} for b in self._batches]
    self._seen: list[set[str]] = [set() for _ in self._batches]
    self._high = -1          # highest rank a line was seen for
    self._lock = threading.Lock()

  def feed(self, line: str) -> None:
    try:
      parts = [p for p in line.strip().split("/") if p]
      for k, part in enumerate(parts):
        i = self._index.get(part)
        if i is None:
          continue
        with self._lock:
          self._high = max(self._high, self._rank[i])
          if k + 1 < len(parts):
            self._seen[i].add(parts[k + 1])
        return
    except Exception:
      return

  def _done(self) -> list[int]:
    with self._lock:
      return [i for i in range(len(self._batches))
              if self._rank[i] < self._high or (self._files[i] and self._files[i] <= self._seen[i])]

  def finished(self) -> int:
    """How many segments of the chunk look finished."""
    return len(self._done())

  def finished_bytes(self) -> int:
    return sum(self._batches[i].bytes for i in self._done())


def only_vanished_errors(stderr) -> bool:
  """True when rsync's stderr holds at least one missing-source line and nothing else but the exit summary: a source file the
  deleter removed BEFORE rsync listed it (`link_stat ... failed: No such file or directory (2)`, exit 23) or while it ran
  (`file has vanished`, exit 24)."""
  lines = [ln.strip() for ln in (stderr if isinstance(stderr, str) else "").splitlines() if ln.strip()]
  missing = [ln for ln in lines if _MISSING_SOURCE_RE.match(ln)]
  return bool(missing) and all(ln in missing or _EXIT_SUMMARY_RE.match(ln) for ln in lines)


def _batch_gone(batch: Batch) -> bool:
  return any(not os.path.lexists(f) for f in batch.files)


def _still_valid(check: Callable[[], bool]) -> bool:
  try:
    return bool(check())
  except Exception:
    return False   # an unreadable destination is a changed destination


def transfer_chunk(archiver: Archiver, batches: Sequence[Batch], cfg: TransportConfig, runner, meta: dict | None = None,
                   should_stop: Callable[[], bool] = lambda: False, batch_list: str = BATCH_PATH,
                   on_line: Callable[[str], None] | None = None,
                   still_valid: Callable[[], bool] | None = None) -> ChunkOutcome:
  """Write ONE --files-from list (every batch's payload, the index once, last), run rsync once, then:
  exit 0 -> for each batch in order: index line + fsync, THEN its marks (complete());
  exit 24, or exit 23 whose only errors are missing sources -> the batches whose files are really gone are noted vanished (one count
  each) and the others are NOT marked (`retry`); anything else (incl. an abort or a stop) -> nothing marked, the caller classifies
  result.exit_code/stderr. Batches with a file already gone before the start (the session works from a snapshot and the deleter
  goes oldest first, like us) are noted vanished without being sent."""
  gone: list[Batch] = []
  live: list[Batch] = []
  for b in batches:
    if _batch_gone(b):
      archiver.note_vanished(b)
      gone.append(b)
    else:
      live.append(b)
  if not live:
    return ChunkOutcome((), tuple(gone), None, False, bool(gone), False, ())
  write_files_from(batch_list, files_from_lines_chunk(cfg.root, archiver.log_root, [b.files for b in live], cfg.index))
  argv = transfer_argv(cfg, batch_list)
  result = runner.run(argv, should_stop) if on_line is None else runner.run(argv, should_stop, on_line=on_line)
  if result.exit_code == 0:
    if still_valid is not None and not _still_valid(still_valid):
      # HL-FIX(log-archive-dest-scope): the destination changed while rsync ran: these segments went to the OLD server. Index and
      # mark nothing (they are sent again to the new one) and let nothing be deleted on the strength of this send.
      return ChunkOutcome(tuple(live), tuple(gone), result, False, False, False, (), True)
    lines = tuple(archiver.complete(b, meta) for b in live)
    return ChunkOutcome(tuple(live), tuple(gone), result, True, False, False, lines)
  vanished_exit = result.exit_code == EXIT_VANISHED or (result.exit_code == EXIT_PARTIAL and only_vanished_errors(result.stderr))
  if not result.aborted and vanished_exit:
    now_gone = [b for b in live if _batch_gone(b)]
    if now_gone:
      for b in now_gone:
        archiver.note_vanished(b)
      gone.extend(now_gone)
      rest = tuple(b for b in live if b not in now_gone)
      return ChunkOutcome(rest, tuple(gone), result, False, True, bool(rest), ())
    if result.exit_code == EXIT_VANISHED:   # a file vanished and every file is still there now: counted once, rescan, no retry
      archiver.note_vanished(live[0])
      return ChunkOutcome(tuple(live), tuple(gone), result, False, True, False, ())
    # exit 23 with only missing-source errors but nothing really gone is NOT benign: it falls through to the caller's classifier
  return ChunkOutcome(tuple(live), tuple(gone), result, False, False, False, ())


def transfer_batch(archiver: Archiver, batch: Batch, cfg: TransportConfig, runner, meta: dict | None = None,
                   should_stop: Callable[[], bool] = lambda: False, batch_list: str = BATCH_PATH) -> BatchOutcome:
  """A chunk of one (see transfer_chunk): exit 0 -> complete (index line + fsync, then marks); a file gone before the start, exit 24
  or exit 23 whose only errors are missing sources while a batch file is really gone -> note_vanished; anything else (incl. an
  abort) -> nothing marked, the caller classifies result.exit_code/stderr."""
  out = transfer_chunk(archiver, [batch], cfg, runner, meta, should_stop, batch_list)
  if out.result is None:
    return BatchOutcome(batch, RunResult(EXIT_VANISHED, "", False, 0.0), False, True, None)
  if out.completed:
    return BatchOutcome(batch, out.result, True, False, out.lines[0])
  return BatchOutcome(batch, out.result, False, out.vanished, None)
