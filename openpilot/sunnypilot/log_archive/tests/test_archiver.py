"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): tests of archiver.py (plan 4.3): the realdata scan (locks, quiet period, live route, payload, order, scan cost),
marks (DictMarkStore; one XattrMarkStore round trip under /data/media/0 when it exists), the deleted-before-archive counter, the
index (shape, append-only, torn line, index before mark), transfer_batch with a fake runner (success, resume, failure, vanished,
abort, power loss) and the private files of 2.3. Plain unittest, instance setUp only, temp dirs removed in each test's finally.
"""
import json
import os
import shutil
import stat
import tempfile
import time
import unittest

from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import transport as T
from openpilot.system.loggerd import xattr_cache

S1 = "00000010--abcdef0123--2"
S2 = "00000010--abcdef0123--10"
S0 = "0000000f--fedcba9876--0"
LIVE = "00000010--abcdef0123"
META = {"host": "192.168.2.50", "commit": "dd139d21", "release": "r82", "dongle": "60995ab70d87ca2e"}


class FakeRunner:
  """Records each argv and the --files-from list it was given; returns the queued results (or calls them)."""
  def __init__(self, results):
    self.results = list(results)
    self.calls: list[list[str]] = []
    self.lists: list[list[str]] = []

  def run(self, argv, should_stop=lambda: False):
    self.calls.append(list(argv))
    for a in argv:
      if a.startswith("--files-from="):
        with open(a.split("=", 1)[1]) as f:
          self.lists.append(f.read().splitlines())
    r = self.results.pop(0)
    return r(argv, should_stop) if callable(r) else r

  def abort(self):
    pass


def _ok(stdout=""):
  return T.RunResult(0, "", False, 0.5, stdout)


class RaisingMarks(A.DictMarkStore):
  def mark(self, path):
    raise RuntimeError("mark failed")


class _Base(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.root = self.tmp + "/"
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    os.makedirs(self.log_root)
    self.files.ensure_dir()
    self.now = time.time()  # noqa: TID251 (mtimes are wall clock)
    self.mono = 1000.0
    self.marks = A.DictMarkStore()

  def arch(self, **kw) -> A.Archiver:
    kw.setdefault("marks", self.marks)
    kw.setdefault("index_path", self.files.index)
    return A.Archiver(self.log_root, wall=lambda: self.now, mono=lambda: self.mono, **kw)

  def mk(self, d, names=("rlog.zst", "qlog.zst"), age=60.0, size=100):
    path = os.path.join(self.log_root, d)
    os.makedirs(path, exist_ok=True)
    for n in names:
      p = os.path.join(path, n)
      with open(p, "wb") as f:
        f.write(b"x" * size)
      os.utime(p, (self.now - age, self.now - age))
    return path

  def cfg(self):
    return T.TransportConfig(user="comma-archive", host="192.168.2.50", path="/", root=self.root, index=self.files.index,
                             key=self.files.key, known_hosts=self.files.known_hosts, bind_iface="wlan0")

  def batch_list(self):
    return os.path.join(self.tmp, "shm", "hihy_log_archive", "batch.txt")

  def names(self, batches):
    return [b.name for b in batches]


class TestPending(_Base):
  def test_locked_dir_skipped(self):
    try:
      self.mk(S0)
      self.mk(S1, ("rlog.zst", "qlog.zst", "rlog.lock"))
      self.mk(S2, ("rlog.zst", "qlog.zst", "qcamera.ts.lock"))
      self.assertEqual(self.names(self.arch().pending(False, None, True)), [S0])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_live_route_newest_segment(self):
    try:
      for d in (S0, S1, S2):
        self.mk(d)
      self.assertEqual(self.names(self.arch().pending(True, LIVE, False)), [S0, S1])
      self.assertEqual(self.names(self.arch().pending(False, LIVE, False)), [S0, S1, S2])
      self.assertEqual(self.names(self.arch().pending(True, "00000099--0000000000", False)), [S0, S1, S2])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_marked_logs_never_revisited_no_qcamera_backfill(self):
    try:
      p = self.mk(S1, ("rlog.zst", "qlog.zst", "qcamera.ts"))
      self.marks.marked |= {os.path.join(p, "rlog.zst"), os.path.join(p, "qlog.zst")}
      self.assertEqual(self.arch().pending(False, None, True), [])
      self.marks.marked.discard(os.path.join(p, "qlog.zst"))
      b = self.arch().pending(False, None, True)
      self.assertEqual([os.path.basename(f) for f in b[0].files], ["qlog.zst", "qcamera.ts"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_boot_crash_first_then_oldest_first(self):
    try:
      for d in (S2, S1, S0):
        self.mk(d)
      self.mk("boot", ("20261211180000",))
      self.mk("crash", ("tombstone_1",))
      os.makedirs(os.path.join(self.log_root, "not-a-segment"))
      batches = self.arch().pending(False, None, False)
      self.assertEqual(self.names(batches), ["boot", "crash", S0, S1, S2])
      self.assertEqual((batches[0].route, batches[0].seg), ("boot", None))
      self.assertEqual((batches[3].route, batches[3].seg), ("00000010--abcdef0123", 2))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_boot_sends_unmarked_regular_files_only(self):
    try:
      p = self.mk("boot", ("a", "b", "c.lock"))
      os.makedirs(os.path.join(p, "subdir"))
      self.marks.marked.add(os.path.join(p, "a"))
      b = self.arch().pending(False, None, False)
      self.assertEqual(self.names(b), ["boot"])
      self.assertEqual([os.path.basename(f) for f in b[0].files], ["b"])
      self.assertEqual(A.summarize(b, 3), {"segments": 1, "bytes": 100, "deleted_before_archive": 3})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestQuiet(_Base):
  def test_young_rlog_held_until_quiet(self):
    try:
      p = self.mk(S1, age=60)
      os.utime(os.path.join(p, "rlog.zst"), (self.now - 3, self.now - 3))
      a = self.arch()
      self.assertEqual(a.pending(False, None, False), [])
      self.now += 8   # rlog now 11 s old: the hold expiry forces the rescan without waiting for the 60 s full scan
      self.assertEqual(self.names(a.pending(False, None, False)), [S1])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_young_qcamera_holds_only_when_sent(self):
    try:
      p = self.mk(S1, ("rlog.zst", "qlog.zst", "qcamera.ts"), age=60)
      os.utime(os.path.join(p, "qcamera.ts"), (self.now - 2, self.now - 2))
      self.assertEqual(self.arch().pending(False, None, True), [])
      self.assertEqual(self.names(self.arch().pending(False, None, False)), [S1])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_young_boot_file_held(self):
    try:
      p = self.mk("boot", ("old", "new"), age=60)
      os.utime(os.path.join(p, "new"), (self.now - 1, self.now - 1))
      b = self.arch().pending(False, None, False)
      self.assertEqual([os.path.basename(f) for f in b[0].files], ["old"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestPayload(_Base):
  def test_payload_by_switch(self):
    try:
      self.mk(S1, ("rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc", "ecamera.hevc", "dcamera.hevc"))
      off = self.arch().pending(False, None, False)[0]
      on = self.arch().pending(False, None, True)[0]
      self.assertEqual([os.path.basename(f) for f in off.files], ["rlog.zst", "qlog.zst"])
      self.assertEqual([os.path.basename(f) for f in on.files], ["rlog.zst", "qlog.zst", "qcamera.ts"])
      self.assertEqual(dict(on.sizes), {"rlog.zst": 100, "qlog.zst": 100, "qcamera.ts": 100})
      self.assertEqual(on.bytes, 300)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_uncompressed_names_and_no_logs(self):
    try:
      self.mk(S1, ("rlog", "qlog"))
      self.mk(S2, ("fcamera.hevc", "qcamera.ts"))
      b = self.arch().pending(False, None, True)
      self.assertEqual(self.names(b), [S1])
      self.assertEqual([os.path.basename(f) for f in b[0].files], ["rlog", "qlog"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestScanCost(_Base):
  def test_cached_between_full_scans(self):
    try:
      self.mk(S1)
      a = self.arch()
      a.pending(False, None, False)
      self.assertEqual(a.full_scans, 1)
      a.pending(False, None, False)
      self.assertEqual(a.full_scans, 1)
      self.mk(S2)                      # directory count changed
      self.assertEqual(self.names(a.pending(False, None, False)), [S1, S2])
      self.assertEqual(a.full_scans, 2)
      self.mono += 60                  # the 60 s full rescan
      a.pending(False, None, False)
      self.assertEqual(a.full_scans, 3)
      a.pending(True, LIVE, False)     # started / live route / switch changed
      self.assertEqual(a.full_scans, 4)
      a.pending(True, LIVE, True)
      self.assertEqual(a.full_scans, 5)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_finished_dirs_not_revisited(self):
    try:
      p = self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      a.complete(b, META)
      asked = []

      class Spy(A.DictMarkStore):
        def is_marked(s, path):
          asked.append(path)
          return super().is_marked(path)
      spy = Spy()
      spy.marked = self.marks.marked
      a.marks = spy
      a.invalidate()
      self.assertEqual(a.pending(False, None, False), [])
      self.assertFalse([x for x in asked if x.startswith(p)])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestMarks(_Base):
  def test_marks_only_through_complete(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      self.assertEqual(self.marks.marked, set())
      a.complete(b, META)
      self.assertEqual(self.marks.marked, set(b.files))
      self.assertEqual(a.pending(False, None, False), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_xattr_mark_store_round_trip(self):
    # tmpfs (/tmp on AGNOS) refuses user.* xattrs: on the device this runs under /data/media/0, on the Mac in the tempfile default
    d = tempfile.mkdtemp(dir="/data/media/0" if os.path.isdir("/data/media/0") else None)
    try:
      p = os.path.join(d, "rlog.zst")
      with open(p, "wb") as f:
        f.write(b"x")
      store = A.XattrMarkStore()
      self.assertFalse(store.is_marked(p))
      store.mark(p)
      self.assertTrue(store.is_marked(p))
      self.assertEqual(xattr_cache._getxattr(p, "user.hihy.archive"), b"1")
      self.assertEqual(A.MARK_ATTR, "user.hihy.archive")
    finally:
      shutil.rmtree(d, ignore_errors=True)
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestDeletedCounter(_Base):
  def test_pending_dir_removed_counts_marked_does_not(self):
    try:
      self.mk(S0)
      self.mk(S1)
      a = self.arch(deleted_before_archive=5)
      b = a.pending(False, None, False)
      a.complete(b[1], META)                  # S1 archived
      shutil.rmtree(os.path.join(self.log_root, S0))
      shutil.rmtree(os.path.join(self.log_root, S1))
      self.assertEqual(a.pending(False, None, False), [])
      self.assertEqual(a.deleted_before_archive, 6)
      self.mono += 60
      a.pending(False, None, False)
      self.assertEqual(a.deleted_before_archive, 6)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_not_counted_while_the_archive_is_off(self):
    # reviewA F3: with the switch off (or not set up) a pending dir the deleter removes is forgotten, not counted
    try:
      self.mk(S0)
      self.mk(S1)
      a = self.arch()
      self.assertEqual(len(a.pending(False, None, False, count_deleted=False)), 2)
      shutil.rmtree(os.path.join(self.log_root, S0))
      self.assertEqual(self.names(a.pending(False, None, False, count_deleted=False)), [S1])
      self.assertEqual(a.deleted_before_archive, 0)
      self.mono += 60
      self.assertEqual(self.names(a.pending(False, None, False)), [S1])   # switched on later: the old loss is not counted
      self.assertEqual(a.deleted_before_archive, 0)
      shutil.rmtree(os.path.join(self.log_root, S1))
      self.assertEqual(a.pending(False, None, False), [])
      self.assertEqual(a.deleted_before_archive, 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_exit_24_counts_once(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      runner = FakeRunner([T.RunResult(24, "file has vanished", False, 0.2)])
      out = A.transfer_batch(a, b, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertTrue(out.vanished)
      self.assertFalse(out.completed)
      self.assertEqual(a.deleted_before_archive, 1)
      shutil.rmtree(os.path.join(self.log_root, S1))
      a.pending(False, None, False)
      self.assertEqual(a.deleted_before_archive, 1)
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


  def test_batch_gone_before_the_start_skips_rsync(self):
    # reviewA F1: the session works from a snapshot and the deleter goes oldest first: no rsync, counted once, no failure
    try:
      self.mk(S0)
      self.mk(S1)
      a = self.arch()
      b0, b1 = a.pending(False, None, False)
      shutil.rmtree(os.path.join(self.log_root, S0))
      runner = FakeRunner([_ok()])
      out = A.transfer_batch(a, b0, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertTrue(out.vanished)
      self.assertFalse(out.completed)
      self.assertEqual(runner.calls, [])
      self.assertEqual(a.deleted_before_archive, 1)
      self.assertTrue(A.transfer_batch(a, b1, self.cfg(), runner, META, batch_list=self.batch_list()).completed)
      self.mono += 60
      self.assertEqual(a.pending(False, None, False), [])
      self.assertEqual(a.deleted_before_archive, 1)
      self.assertEqual(self.marks.marked, set(b1.files))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_exit_23_missing_source_is_benign_only_when_the_file_is_gone(self):
    # rsync 3.x: a --files-from entry removed before the file list is built = link_stat ENOENT + exit 23 (not 24)
    link = f'rsync: [sender] link_stat "{self.root}media/0/realdata/./{S1}/rlog.zst" failed: No such file or directory (2)'
    summary = "rsync error: some files/attrs were not transferred (see previous errors) (code 23) at main.c(1338) [sender=3.2.8]"
    stderr = f"{link}\n{summary}\n"
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      out = A.transfer_batch(a, b, self.cfg(), FakeRunner([T.RunResult(23, stderr, False, 0.2)]), META, batch_list=self.batch_list())
      self.assertFalse(out.vanished or out.completed)     # every file still there: a real error for the classifier
      self.assertEqual(a.deleted_before_archive, 0)

      def deleter_wins(argv, should_stop):
        shutil.rmtree(os.path.join(self.log_root, S1))
        return T.RunResult(23, stderr, False, 0.2)
      out = A.transfer_batch(a, b, self.cfg(), FakeRunner([deleter_wins]), META, batch_list=self.batch_list())
      self.assertTrue(out.vanished)
      self.assertEqual(a.deleted_before_archive, 1)
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_only_vanished_errors(self):
    try:
      summary = "rsync error: some files/attrs were not transferred (see previous errors) (code 23) at main.c(1338) [sender=3.2.8]"
      link = 'rsync: [sender] link_stat "/data/media/0/realdata/./x--y--1/rlog.zst" failed: No such file or directory (2)'
      for stderr, want in ((f"{link}\n{summary}\n", True),
                           (f"{link.replace('[sender] ', '')}\n{summary}", True),
                           ('file has vanished: "/data/media/0/realdata/x--y--1/qlog.zst"\n' + summary, True),
                           (summary, False),
                           ("", False),
                           (f"{link}\nrsync: mkstemp \"/inbox/x\" failed: Permission denied (13)\n{summary}", False),
                           ('rsync: [sender] link_stat "/x" failed: Permission denied (13)\n' + summary, False)):
        with self.subTest(stderr=stderr):
          self.assertEqual(A.only_vanished_errors(stderr), want)
      self.assertFalse(A.only_vanished_errors(None))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)   # _Base.setUp made a temp dir


class TestIndex(_Base):
  def test_line_shape(self):
    try:
      self.mk(S1)
      self.mk("boot", ("b1",))
      a = self.arch()
      boot, seg = a.pending(False, None, False)
      line = a.complete(seg, META, pushed_ts=1765600000.0)
      self.assertEqual(set(line), {"v", "route", "seg", "files", "dir_mtime", "pushed", "host", "commit", "release", "dongle"})
      self.assertEqual((line["v"], line["route"], line["seg"]), (1, "00000010--abcdef0123", 2))
      self.assertEqual(line["files"], {"rlog.zst": 100, "qlog.zst": 100})
      self.assertEqual(line["pushed"], "2025-12-13T04:26:40Z")
      self.assertRegex(line["dir_mtime"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d$")
      self.assertEqual((line["host"], line["commit"], line["release"], line["dongle"]), tuple(META.values()))
      bl = a.complete(boot, META)
      self.assertEqual((bl["route"], bl["seg"], bl["files"]), ("boot", None, {"b1": 100}))
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [line, bl])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_append_only(self):
    try:
      idx = A.ArchiveIndex(self.files.index)
      idx.append({"v": 1, "seg": 1})
      with open(self.files.index, "rb") as f:
        first = f.read()
      idx.append({"v": 1, "seg": 2})
      with open(self.files.index, "rb") as f:
        both = f.read()
      self.assertTrue(both.startswith(first))
      self.assertEqual(both.count(b"\n"), 2)
      self.assertEqual(stat.S_IMODE(os.stat(self.files.index).st_mode) & 0o022, 0)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_torn_last_line_truncated(self):
    try:
      with open(self.files.index, "wb") as f:
        f.write(b'{"v": 1, "seg": 1}\n{"v": 1, "se')
      idx = A.ArchiveIndex(self.files.index)
      self.assertEqual(idx.truncated_bytes, len(b'{"v": 1, "se'))
      idx.append({"v": 1, "seg": 2})
      with open(self.files.index) as f:
        self.assertEqual([json.loads(x) for x in f], [{"v": 1, "seg": 1}, {"v": 1, "seg": 2}])
      with open(self.files.index, "wb") as f:
        f.write(b'{"torn')
      self.assertEqual(A.ArchiveIndex(self.files.index).truncated_bytes, 6)
      self.assertEqual(os.path.getsize(self.files.index), 0)
      self.assertEqual(A.ArchiveIndex(os.path.join(self.tmp, "missing.jsonl")).truncated_bytes, 0)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_index_line_before_marks(self):
    try:
      self.mk(S1)
      marks = RaisingMarks()
      a = self.arch(marks=marks)
      b = a.pending(False, None, False)[0]
      with self.assertRaises(RuntimeError):
        a.complete(b, META)
      self.assertEqual(len(A.ArchiveIndex(self.files.index).lines()), 1)
      self.assertEqual(marks.marked, set())
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestTransferBatch(_Base):
  def test_success_writes_list_indexes_and_marks(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      runner = FakeRunner([_ok()])
      out = A.transfer_batch(a, b, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertTrue(out.completed)
      self.assertEqual(runner.calls, [T.transfer_argv(self.cfg(), self.batch_list())])
      self.assertEqual(runner.lists, [[f"media/0/realdata/./{S1}/rlog.zst", f"media/0/realdata/./{S1}/qlog.zst",
                                       "hihy/log_archive/./archive_index.jsonl"]])
      self.assertEqual(self.marks.marked, set(b.files))
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [out.line])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_resume_marks_every_file(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      out = A.transfer_batch(a, b, self.cfg(), FakeRunner([_ok("qlog.zst\n")]), META, batch_list=self.batch_list())
      self.assertTrue(out.completed)
      self.assertEqual({os.path.basename(f) for f in self.marks.marked}, {"rlog.zst", "qlog.zst"})
      self.assertEqual(len(A.ArchiveIndex(self.files.index).lines()), 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_failure_marks_nothing(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]
      out = A.transfer_batch(a, b, self.cfg(), FakeRunner([T.RunResult(23, "Permission denied (13)", False, 0.3)]), META,
                             batch_list=self.batch_list())
      self.assertFalse(out.completed or out.vanished)
      self.assertEqual((out.result.exit_code, out.result.stderr), (23, "Permission denied (13)"))
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
      self.assertEqual(a.deleted_before_archive, 0)
      self.assertEqual(self.names(a.pending(False, None, False)), [S1])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_abort_marks_nothing(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]

      def aborted(argv, should_stop):
        self.assertTrue(should_stop())
        return T.RunResult(-15, "", True, 1.0)
      out = A.transfer_batch(a, b, self.cfg(), FakeRunner([aborted]), META, should_stop=lambda: True, batch_list=self.batch_list())
      self.assertFalse(out.completed or out.vanished)
      self.assertTrue(out.result.aborted)
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_power_loss_mid_batch_is_pending_again(self):
    try:
      self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)[0]

      def power_cut(argv, should_stop):
        raise KeyboardInterrupt
      with self.assertRaises(KeyboardInterrupt):
        A.transfer_batch(a, b, self.cfg(), FakeRunner([power_cut]), META, batch_list=self.batch_list())
      fresh = self.arch()   # the next boot: a new daemon over the same files and marks
      self.assertEqual(self.names(fresh.pending(False, None, False)), [S1])
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
      out = A.transfer_batch(fresh, fresh.pending(False, None, False)[0], self.cfg(), FakeRunner([_ok()]), META,
                             batch_list=self.batch_list())
      self.assertTrue(out.completed)
      self.assertEqual(len(A.ArchiveIndex(self.files.index).lines()), 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_every_list_ends_with_the_index(self):
    try:
      self.mk("boot", ("b1", "b2"))
      self.mk(S0)
      self.mk(S1, ("rlog.zst", "qlog.zst", "qcamera.ts"))
      a = self.arch()
      runner = FakeRunner([_ok(), _ok(), _ok()])
      for b in a.pending(False, None, True):
        A.transfer_batch(a, b, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertEqual(len(runner.lists), 3)
      for lst in runner.lists:
        self.assertEqual(lst[-1], "hihy/log_archive/./archive_index.jsonl")
        self.assertTrue(all(x.startswith("media/0/realdata/./") for x in lst[:-1]))
      self.assertEqual(runner.lists[0][:-1], ["media/0/realdata/./boot/b1", "media/0/realdata/./boot/b2"])
      self.assertEqual(a.pending(False, None, True), [])
      self.assertEqual([x["route"] for x in A.ArchiveIndex(self.files.index).lines()], ["boot", "0000000f--fedcba9876", "00000010--abcdef0123"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestDeviceFiles(_Base):
  def test_dir_and_file_modes(self):
    try:
      os.chmod(self.files.root, 0o755)
      self.files.ensure_dir()
      self.assertEqual(stat.S_IMODE(os.stat(self.files.root).st_mode), 0o700)
      A.write_allowed_networks(self.files.networks, ["home"])
      A.write_saved_networks(self.files.saved_networks, ["home", "cafe"])
      A.write_current_network(self.files.current_network, "home")
      A.write_known_hosts(self.files.known_hosts, "192.168.2.50 ssh-ed25519 AAAAC3Nz")
      for p in (self.files.networks, self.files.saved_networks, self.files.current_network, self.files.known_hosts):
        with self.subTest(p=os.path.basename(p)):
          self.assertEqual(stat.S_IMODE(os.stat(p).st_mode), 0o600)
      self.assertEqual(sorted(os.listdir(self.files.root)), ["current_network.json", "known_hosts", "networks.json", "saved_networks.json"])
      self.assertEqual(os.path.basename(self.files.key), "id_ed25519")
      self.assertEqual(os.path.basename(self.files.pub), "id_ed25519.pub")
      self.assertEqual(os.path.basename(self.files.index), "archive_index.jsonl")
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_network_files_round_trip_and_fail_closed(self):
    try:
      A.write_allowed_networks(self.files.networks, ["home", "home", "", "caf\u00e9"])
      self.assertEqual(A.read_allowed_networks(self.files.networks), ["caf\u00e9", "home"])
      with open(self.files.networks) as f:
        self.assertEqual(json.load(f), {"v": 1, "allowed": ["caf\u00e9", "home"]})
      A.write_saved_networks(self.files.saved_networks, ["b", "a"])
      self.assertEqual(A.read_saved_networks(self.files.saved_networks), ["a", "b"])
      A.write_current_network(self.files.current_network, None)
      with open(self.files.current_network) as f:
        self.assertEqual(json.load(f), {"v": 1, "ssid": None})
      self.assertIsNone(A.read_current_network(self.files.current_network))
      A.write_current_network(self.files.current_network, "home")
      self.assertEqual(A.read_current_network(self.files.current_network), "home")
      for body in ("", "{", "[]", '{"allowed": "home"}', '{"allowed": [1, null]}'):
        with self.subTest(body=body):
          with open(self.files.networks, "w") as f:
            f.write(body)
          self.assertEqual(A.read_allowed_networks(self.files.networks), [])
      self.assertEqual(A.read_allowed_networks(os.path.join(self.tmp, "missing.json")), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_allowed_networks_reread_on_change(self):
    try:
      nets = A.AllowedNetworks(self.files.networks)
      self.assertEqual(nets.get(), [])
      A.write_allowed_networks(self.files.networks, ["home"])
      self.assertEqual(nets.get(), ["home"])
      A.write_allowed_networks(self.files.networks, ["home", "cottage"])
      self.assertEqual(nets.get(), ["cottage", "home"])
      os.unlink(self.files.networks)
      self.assertEqual(nets.get(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_known_hosts_one_line_and_forget(self):
    try:
      A.write_known_hosts(self.files.known_hosts, "old ssh-ed25519 AAAA")
      A.write_known_hosts(self.files.known_hosts, "[nas]:2222 ssh-ed25519 BBBB\n")
      self.assertEqual(A.read_known_hosts(self.files.known_hosts), "[nas]:2222 ssh-ed25519 BBBB\n")
      with self.assertRaises(ValueError):
        A.write_known_hosts(self.files.known_hosts, "a ssh-ed25519 X\nb ssh-ed25519 Y")
      A.forget_host(self.files.known_hosts)
      A.forget_host(self.files.known_hosts)
      self.assertEqual(A.read_known_hosts(self.files.known_hosts), "")
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_atomic_write_leaves_no_temp(self):
    try:
      for i in range(3):
        A.write_private_json(self.files.networks, {"v": 1, "allowed": [str(i)]})
      self.assertEqual(os.listdir(self.files.root), ["networks.json"])
      A.ensure_index(self.files.index)
      with open(self.files.index, "w") as f:
        f.write('{"v": 1}\n')
      A.ensure_index(self.files.index)   # never truncates
      self.assertEqual(os.path.getsize(self.files.index), 9)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_read_public_key(self):
    try:
      self.assertIsNone(A.read_public_key(self.files.pub))
      with open(self.files.pub, "w") as f:
        f.write("ssh-ed25519 AAAAC3Nz hihy-archive-60995ab70d87ca2e\n")
      self.assertEqual(A.read_public_key(self.files.pub), "ssh-ed25519 AAAAC3Nz hihy-archive-60995ab70d87ca2e")
      with open(self.files.pub, "w") as f:
        f.write("ssh-rsa AAAA x\n")
      self.assertIsNone(A.read_public_key(self.files.pub))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


if __name__ == "__main__":
  unittest.main()
