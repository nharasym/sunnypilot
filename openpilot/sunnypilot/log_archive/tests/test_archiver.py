"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): tests of archiver.py (plan 4.3): the realdata scan (locks, quiet period, live route, payload, order, scan cost),
marks (DictMarkStore; one XattrMarkStore round trip under /data/media/0 when it exists), the deleted-before-archive counter, the
index (shape, append-only, torn line, index before mark), transfer_batch with a fake runner (success, resume, failure, vanished,
abort, power loss), the private files of 2.3, and delete after archiving (r91: every keep rule of delete_archived, the
bounded oldest-first sweep, failures and races). Plain unittest, instance setUp only, temp dirs removed in each test's finally.
"""
import json
import math
import os
import re
import shutil
import stat
import tempfile
import time
import unittest
from unittest import mock

from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import transport as T
from openpilot.system.loggerd import xattr_cache

S1 = "00000010--abcdef0123--2"
S2 = "00000010--abcdef0123--10"
S0 = "0000000f--fedcba9876--0"
LIVE = "00000010--abcdef0123"
META = {"host": "192.0.2.50", "commit": "dd139d21", "release": "r82", "dongle": "0123456789abcdef", "dest": "archive@192.0.2.50:22:/logs"}


class FakeRunner:
  """Records each argv and the --files-from list it was given; returns the queued results (or calls them)."""
  def __init__(self, results):
    self.results = list(results)
    self.calls: list[list[str]] = []
    self.lists: list[list[str]] = []

  def run(self, argv, should_stop=lambda: False, on_line=None):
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
    return T.TransportConfig(user="archive", host="192.0.2.50", path="/", root=self.root, index=self.files.index,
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

  def test_marked_logs_are_not_sent_again_and_their_low_res_video_still_is(self):
    try:
      p = self.mk(S1, ("rlog.zst", "qlog.zst", "qcamera.ts"))
      self.marks.marked |= {os.path.join(p, "rlog.zst"), os.path.join(p, "qlog.zst")}
      self.assertEqual(self.arch().pending(False, None, False), [])
      self.assertEqual([[os.path.basename(f) for f in b.files] for b in self.arch().pending(False, None, True)], [["qcamera.ts"]])
      self.marks.marked.discard(os.path.join(p, "qlog.zst"))
      b = self.arch().pending(False, None, True)
      self.assertEqual([[os.path.basename(f) for f in x.files] for x in b], [["qlog.zst"], ["qcamera.ts"]])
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
      on = self.arch().pending(False, None, True)
      self.assertEqual([os.path.basename(f) for f in off.files], ["rlog.zst", "qlog.zst"])
      self.assertEqual([[os.path.basename(f) for f in b.files] for b in on], [["rlog.zst", "qlog.zst"], ["qcamera.ts"]])
      self.assertEqual([dict(b.sizes) for b in on], [{"rlog.zst": 100, "qlog.zst": 100}, {"qcamera.ts": 100}])
      self.assertEqual([b.bytes for b in on], [200, 100])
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
      self.assertEqual(set(line), {"v", "route", "seg", "files", "dir_mtime", "pushed", "host", "commit", "release", "dongle", "dest"})
      self.assertEqual((line["v"], line["route"], line["seg"]), (1, "00000010--abcdef0123", 2))
      self.assertEqual(line["files"], {"rlog.zst": 100, "qlog.zst": 100})
      self.assertEqual(line["pushed"], "2025-12-13T04:26:40Z")
      self.assertRegex(line["dir_mtime"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d$")
      self.assertEqual((line["host"], line["commit"], line["release"], line["dongle"], line["dest"]), tuple(META.values()))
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
      runner = FakeRunner([_ok(), _ok(), _ok(), _ok()])
      for b in a.pending(False, None, True):
        A.transfer_batch(a, b, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertEqual(len(runner.lists), 4)
      for lst in runner.lists:
        self.assertEqual(lst[-1], "hihy/log_archive/./archive_index.jsonl")
        self.assertTrue(all(x.startswith("media/0/realdata/./") for x in lst[:-1]))
      self.assertEqual(runner.lists[0][:-1], ["media/0/realdata/./boot/b1", "media/0/realdata/./boot/b2"])
      self.assertEqual(a.pending(False, None, True), [])
      self.assertEqual([x["route"] for x in A.ArchiveIndex(self.files.index).lines()], ["boot", "0000000f--fedcba9876", "00000010--abcdef0123",
                                                                                          "00000010--abcdef0123"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


def shipped_caps() -> tuple[int, int]:
  """CHUNK_SEGMENTS and CHUNK_BYTES as archiver.py sets them, read from its source"""
  with open(A.__file__) as f:
    sizes = dict(re.findall(r"^(CHUNK_SEGMENTS|CHUNK_BYTES) = ([0-9 *]+)", f.read(), re.M))
  return tuple(math.prod(int(n) for n in sizes[name].split("*")) for name in ("CHUNK_SEGMENTS", "CHUNK_BYTES"))


class TestMakeChunks(_Base):
  def setUp(self):
    super().setUp()
    # The release gate never runs the cleanups: a module that ran before this one in the same process (test_daemon) leaves its
    # own caps in the archiver, and three of these tests then failed. The caps are set to the real ones here, as there
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = shipped_caps()

  def batches(self, n, size=100, first=0):
    for i in range(first, first + n):
      self.mk(f"0000000f--fedcba9876--{i}", size=size)
    return self.arch().pending(False, None, False)

  def sizes(self, chunks):
    return [[b.seg for b in c] for c in chunks]

  def test_default_caps_and_order(self):
    try:
      bs = self.batches(25)
      chunks = A.make_chunks(bs)
      self.assertEqual([len(c) for c in chunks], [10, 10, 5])
      self.assertEqual([b.seg for c in chunks for b in c], list(range(25)))     # order kept, nothing lost or doubled
      self.assertEqual((A.CHUNK_SEGMENTS, A.CHUNK_BYTES), (10, 150 * 1024 * 1024))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_segment_cap(self):
    try:
      self.assertEqual(self.sizes(A.make_chunks(self.batches(5), max_segments=2)), [[0, 1], [2, 3], [4]])
      self.assertEqual(A.make_chunks([], max_segments=2), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_byte_cap_and_an_oversized_segment_goes_alone(self):
    try:
      bs = self.batches(5, size=300)                    # 600 bytes a segment (two files)
      self.assertEqual(self.sizes(A.make_chunks(bs, max_bytes=1300)), [[0, 1], [2, 3], [4]])
      self.assertEqual(self.sizes(A.make_chunks(bs, max_bytes=100)), [[0], [1], [2], [3], [4]])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_boot_and_crash_batches_are_chunks_of_their_own(self):
    try:
      self.mk("boot", ("b1",))
      self.mk("crash", ("c1",))
      bs = self.batches(3)
      chunks = A.make_chunks(self.arch().pending(False, None, False))
      self.assertEqual([[b.name for b in c] for c in chunks][:2], [["boot"], ["crash"]])
      self.assertEqual([len(c) for c in chunks[2:]], [3])
      self.assertEqual(len(bs), 5)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestChunkProgress(_Base):
  def prog(self, n=3):
    for i in range(n):
      self.mk(f"0000000f--fedcba9876--{i}")
    bs = self.arch().pending(False, None, False)
    return A.ChunkProgress(bs), bs

  def test_counts_a_segment_when_its_last_file_or_a_later_segment_shows(self):
    try:
      p, bs = self.prog()
      self.assertEqual(p.finished(), 0)
      p.feed(f"{bs[0].name}/rlog.zst")
      self.assertEqual(p.finished(), 0)                 # one of two files
      p.feed(f"{bs[0].name}/qlog.zst")
      self.assertEqual((p.finished(), p.finished_bytes()), (1, bs[0].bytes))
      p.feed(f"{bs[2].name}/qlog.zst")             # rsync sends in order: a later segment means 0 and 1 are past
      self.assertEqual((p.finished(), p.finished_bytes()), (2, bs[0].bytes + bs[1].bytes))
      p.feed(f"{bs[2].name}/rlog.zst")
      self.assertEqual(p.finished(), 3)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_order_is_rsyncs_name_order_not_the_queue_order(self):
    try:
      for i in (9, 10, 11):
        self.mk(f"0000000f--fedcba9876--{i}")
      bs = self.arch().pending(False, None, False)
      self.assertEqual([b.seg for b in bs], [9, 10, 11])            # the queue is numeric ...
      p = A.ChunkProgress(bs)
      p.feed(f"{bs[0].name}/rlog.zst")                         # ... rsync sends --10, --11, --9: a file of --9 means all three passed
      self.assertEqual(p.finished(), 2)                             # (--10 and --11 are before it in name order; --9 itself is mid-way)
      p.feed(f"{bs[0].name}/qlog.zst")
      self.assertEqual((p.finished(), p.finished_bytes()), (3, sum(b.bytes for b in bs)))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_prefix_and_directory_forms(self):
    try:
      p, bs = self.prog(2)
      p.feed(f"media/0/realdata/{bs[1].name}/rlog.zst")   # a path with the realdata prefix still finds the segment
      self.assertEqual(p.finished(), 1)
      p.feed(f"{bs[1].name}/")                      # a directory line: no file, no harm
      self.assertEqual(p.finished(), 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_malformed_lines_are_ignored(self):
    try:
      p, bs = self.prog(2)
      for bad in ("", "sending incremental file list", "sent 1,234 bytes  received 35 bytes  2,538.00 bytes/sec", "total size is 99  speedup is 1.00",
                  "hihy:", "hihy:/", "hihy:../..", "hihy:unknown--1--1/rlog.zst", "garbage", "\x00\xff", None, 7,
                  f"hihy{bs[1].name}/rlog.zst", f"xhihy:{bs[1].name}/rlog.zst", "hihy:" + "a/" * 20000):
        p.feed(bad)
      self.assertEqual((p.finished(), p.finished_bytes()), (0, 0))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_feed_from_another_thread_is_safe(self):
    import threading
    try:
      p, bs = self.prog(3)

      def pump():
        for b in bs:
          for f in ("rlog.zst", "qlog.zst"):
            p.feed(f"{b.name}/{f}")
      t = threading.Thread(target=pump)
      t.start()
      while t.is_alive():
        self.assertIn(p.finished(), (0, 1, 2, 3))
      t.join()
      self.assertEqual(p.finished(), 3)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestTransferChunk(_Base):
  def three(self):
    for i in range(3):
      self.mk(f"0000000f--fedcba9876--{i}")
    a = self.arch()
    return a, a.pending(False, None, False)

  def test_a_destination_that_moved_during_the_send_indexes_and_marks_nothing(self):   # HL-FIX(log-archive-dest-scope)
    try:
      def unreadable():
        raise OSError("unreadable")
      self.three()
      for still_valid in (lambda: False, unreadable):                          # moved, or not even readable = moved
        a, bs = self._fresh_three()
        out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([_ok()]), META, batch_list=self.batch_list(), still_valid=still_valid)
        self.assertTrue(out.moved)
        self.assertFalse(out.completed)
        self.assertEqual(out.lines, ())
        self.assertEqual(self.marks.marked, set())
        self.assertFalse(os.path.exists(self.files.index) and A.ArchiveIndex(self.files.index).lines())
        self.assertEqual(len(a.pending(False, None, False)), 3)                # every segment is still to be sent
      a, bs = self._fresh_three()
      out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([_ok()]), META, batch_list=self.batch_list(), still_valid=lambda: True)
      self.assertTrue(out.completed and not out.moved)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def _fresh_three(self):
    a = self.arch()
    return a, a.pending(False, None, False)

  def test_one_list_the_index_once_last_and_one_line_per_segment(self):
    try:
      a, bs = self.three()
      runner = FakeRunner([_ok()])
      out = A.transfer_chunk(a, bs, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertTrue(out.completed)
      self.assertEqual(len(runner.calls), 1)
      lst = runner.lists[0]
      self.assertEqual(len(lst), 3 * 2 + 1)
      self.assertEqual(lst[-1], "hihy/log_archive/./archive_index.jsonl")
      self.assertEqual(sum("archive_index.jsonl" in x for x in lst), 1)
      self.assertEqual(lst[:-1], [f"media/0/realdata/./0000000f--fedcba9876--{i}/{n}" for i in range(3) for n in ("rlog.zst", "qlog.zst")])
      self.assertEqual(self.marks.marked, {f for b in bs for f in b.files})
      self.assertEqual(A.ArchiveIndex(self.files.index).lines(), list(out.lines))
      self.assertEqual([ln["seg"] for ln in out.lines], [0, 1, 2])
      self.assertEqual(a.pending(False, None, False), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_progress_callback_is_passed_only_when_given(self):
    try:
      a, bs = self.three()
      got = []

      class R(FakeRunner):
        def run(self, argv, should_stop=lambda: False, on_line=None):
          got.append(on_line)
          return super().run(argv, should_stop)
      cb = lambda line: None  # noqa: E731
      A.transfer_chunk(a, bs[:1], self.cfg(), R([_ok()]), META, batch_list=self.batch_list(), on_line=cb)
      self.assertEqual(got, [cb])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_every_non_zero_end_marks_and_indexes_nothing(self):
    for name, res in (("failure", T.RunResult(23, "rsync: mkstemp failed: Permission denied (13)", False, 0.2)),
                      ("ssh", T.RunResult(255, "Connection timed out", False, 0.2)),
                      ("signal", T.RunResult(-9, "", False, 0.2)),
                      ("abort", T.RunResult(-15, "", True, 0.2)),
                      ("abort_exit_24", T.RunResult(24, "file has vanished", True, 0.2)),
                      ("none", T.RunResult(None, "", False, 0.2))):
      with self.subTest(end=name):
        self.setUp()
        try:
          a, bs = self.three()
          out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([res]), META, batch_list=self.batch_list())
          self.assertFalse(out.completed)
          self.assertFalse(out.vanished)
          self.assertFalse(out.retry)
          self.assertEqual((out.lines, out.gone), ((), ()))
          self.assertEqual(self.marks.marked, set())
          self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
          self.assertEqual(a.deleted_before_archive, 0)
          self.assertEqual(len(a.pending(False, None, False)), 3)                 # all three are still to send
        finally:
          shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_mark_error_midway_leaves_a_consistent_prefix(self):
    # exit 0, then the second segment's marking raises: segment 0 is indexed + marked, segment 1 has its index line (the line stays
    # on disk, 2.4.7) but no marks, segment 2 has neither: the next session sends 1 and 2 again, nothing is lost or marked wrongly
    try:
      class FailSecond(A.DictMarkStore):
        def mark(self, path):
          if "--1/" in path:
            raise RuntimeError("mark failed")
          super().mark(path)
      self.marks = FailSecond()
      a, bs = self.three()
      with self.assertRaises(RuntimeError):
        A.transfer_chunk(a, bs, self.cfg(), FakeRunner([_ok()]), META, batch_list=self.batch_list())
      self.assertEqual([ln["seg"] for ln in A.ArchiveIndex(self.files.index).lines()], [0, 1])
      self.assertEqual(self.marks.marked, set(bs[0].files))
      fresh = self.arch(marks=A.DictMarkStore())
      fresh.marks.marked = set(bs[0].files)
      self.assertEqual([b.seg for b in fresh.pending(False, None, False)], [1, 2])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_index_line_is_always_before_the_marks_of_its_segment(self):
    try:
      order = []

      class Spy(A.DictMarkStore):
        def mark(self, path):
          order.append(("mark", A.ArchiveIndex(self.index_path).lines().__len__()))
          super().mark(path)
      self.marks = Spy()
      self.marks.index_path = self.files.index
      a, bs = self.three()
      A.transfer_chunk(a, bs, self.cfg(), FakeRunner([_ok()]), META, batch_list=self.batch_list())
      self.assertEqual([n for _, n in order], [1, 1, 2, 2, 3, 3])               # segment k's marks see exactly k index lines
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_file_that_grew_is_not_marked_but_the_others_are(self):
    try:
      a, bs = self.three()
      grown = bs[1].files[0]

      def grows(argv, should_stop):
        with open(grown, "ab") as f:
          f.write(b"more")
        return _ok()
      out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([grows]), META, batch_list=self.batch_list())
      self.assertTrue(out.completed)
      self.assertNotIn(grown, self.marks.marked)
      self.assertEqual(self.marks.marked, {f for b in bs for f in b.files} - {grown})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_segments_gone_before_the_start_are_dropped_and_counted(self):
    try:
      a, bs = self.three()
      shutil.rmtree(os.path.join(self.log_root, bs[0].name))
      shutil.rmtree(os.path.join(self.log_root, bs[2].name))
      runner = FakeRunner([_ok()])
      out = A.transfer_chunk(a, bs, self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertTrue(out.completed)
      self.assertEqual([b.seg for b in out.batches], [1])
      self.assertEqual([b.seg for b in out.gone], [0, 2])
      self.assertEqual(a.deleted_before_archive, 2)
      self.assertEqual(len(runner.lists[0]), 2 + 1)
      out = A.transfer_chunk(a, bs[:1], self.cfg(), FakeRunner([]), META, batch_list=self.batch_list())   # all gone: nothing runs
      self.assertEqual((out.result, out.completed, out.vanished, out.retry, out.batches), (None, False, True, False, ()))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_vanished_midway_notes_only_the_gone_ones_and_marks_nothing(self):
    link_stat = 'rsync: [sender] link_stat "{p}" failed: No such file or directory (2)\nrsync error: some files/attrs were not transferred (code 23)'
    for code, text in ((24, 'file has vanished: "{p}"'), (23, link_stat)):
      with self.subTest(code=code):
        self.setUp()
        try:
          a, bs = self.three()

          def deleter(argv, should_stop, code=code, text=text):
            d = os.path.join(self.log_root, "0000000f--fedcba9876--1")
            shutil.rmtree(d)
            return T.RunResult(code, text.format(p=d + "/rlog.zst"), False, 0.3)
          out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([deleter]), META, batch_list=self.batch_list())
          self.assertEqual((out.completed, out.vanished, out.retry), (False, True, True))
          self.assertEqual([b.seg for b in out.gone], [1])
          self.assertEqual([b.seg for b in out.batches], [0, 2])                 # what is left to send again
          self.assertEqual(a.deleted_before_archive, 1)                          # one count, for the one gone segment
          self.assertEqual(self.marks.marked, set())
          self.assertEqual(A.ArchiveIndex(self.files.index).lines(), [])
          self.assertEqual([b.seg for b in a.pending(False, None, False)], [0, 2])
        finally:
          shutil.rmtree(self.tmp, ignore_errors=True)

  def test_two_segments_vanishing_midway_count_twice(self):
    try:
      a, bs = self.three()

      def deleter(argv, should_stop):
        for b in bs[:2]:
          shutil.rmtree(os.path.join(self.log_root, b.name))
        return T.RunResult(24, "file has vanished", False, 0.3)
      out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([deleter]), META, batch_list=self.batch_list())
      self.assertEqual(([b.seg for b in out.gone], [b.seg for b in out.batches], out.retry), ([0, 1], [2], True))
      self.assertEqual(a.deleted_before_archive, 2)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_exit_23_with_another_error_and_a_gone_file_is_a_failure(self):
    try:
      a, bs = self.three()
      d = os.path.join(self.log_root, bs[1].name)

      def mixed(argv, should_stop):
        shutil.rmtree(d)
        err = f'rsync: [sender] link_stat "{d}/rlog.zst" failed: No such file or directory (2)\n' + 'rsync: mkstemp failed: Permission denied (13)'
        return T.RunResult(23, err, False, 0.3)
      out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([mixed]), META, batch_list=self.batch_list())
      self.assertEqual((out.completed, out.vanished, out.retry, out.gone), (False, False, False, ()))
      self.assertEqual(a.deleted_before_archive, 0)
      self.assertEqual(self.marks.marked, set())
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_exit_23_missing_source_text_with_every_file_there_is_a_failure(self):
    try:
      a, bs = self.three()
      res = T.RunResult(23, 'rsync: [sender] link_stat "/x/y" failed: No such file or directory (2)', False, 0.3)
      out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([res]), META, batch_list=self.batch_list())
      self.assertEqual((out.completed, out.vanished, out.retry), (False, False, False))
      self.assertEqual(a.deleted_before_archive, 0)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_exit_24_with_every_file_there_counts_once(self):
    try:
      a, bs = self.three()
      out = A.transfer_chunk(a, bs, self.cfg(), FakeRunner([T.RunResult(24, "file has vanished", False, 0.2)]), META,
                             batch_list=self.batch_list())
      self.assertEqual((out.completed, out.vanished, out.retry, out.gone), (False, True, False, ()))
      self.assertEqual(a.deleted_before_archive, 1)
      self.assertEqual(self.marks.marked, set())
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
      A.write_known_hosts(self.files.known_hosts, "192.0.2.50 ssh-ed25519 AAAAC3Nz")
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
        f.write("ssh-ed25519 AAAAC3Nz hihy-archive-0123456789abcdef\n")
      self.assertEqual(A.read_public_key(self.files.pub), "ssh-ed25519 AAAAC3Nz hihy-archive-0123456789abcdef")
      with open(self.files.pub, "w") as f:
        f.write("ssh-rsa AAAA x\n")
      self.assertIsNone(A.read_public_key(self.files.pub))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class StaleCacheMarks(A.DictMarkStore):
  """is_marked() answers from a cache that says "marked" for everything; only is_marked_fresh() reads the truth"""
  def is_marked(self, path):
    return True

  def is_marked_fresh(self, path):
    return path in self.marked


class _DeleteBase(_Base):
  """HL-FEAT(log-archive): delete after archiving (r91). `archived()` makes a segment directory whose payload is marked."""
  def archived(self, d, names=("rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc"), marked=("rlog.zst", "qlog.zst", "qcamera.ts"),
               age=60.0):
    path = self.mk(d, names, age=age)
    self.marks.marked |= {os.path.join(path, n) for n in marked if n in names}
    return path

  def left(self):
    return sorted(os.listdir(self.log_root))

  def proof(self, *names, skip=()):
    """what the index would show was sent to the current destination for these segments: every payload file at its size on the disk now"""
    out = {}
    for n in names:
      d = os.path.join(self.log_root, n)
      out[n] = {f: frozenset({os.path.getsize(os.path.join(d, f))}) for f in ("rlog.zst", "qlog.zst", "qcamera.ts")
                if f not in skip and os.path.exists(os.path.join(d, f))}
    return out


class TestDeleteArchived(_DeleteBase):
  def test_whole_folder_deleted_after_complete(self):
    try:
      p = self.mk(S1, ("rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc", "ecamera.hevc"))
      self.mk(S2)
      a = self.arch()
      b = a.pending(False, None, True)
      mine = [x for x in b if x.name == S1]
      a.complete(mine[0], META)
      self.assertEqual(a.delete_archived(S1, False, None, True).kept, A.Keep.UNMARKED)   # the logs alone are not the whole segment
      a.complete(mine[1], META)
      scans = a.full_scans
      out = a.delete_archived(S1, False, None, True)
      self.assertEqual((out.deleted, out.bytes, out.kept, out.error), (True, 500, None, None))
      self.assertFalse(os.path.lexists(p))
      self.assertEqual(self.left(), [S2])
      self.assertFalse([m for m in self.marks.marked if m.startswith(p)])       # nothing remembered about the removed files
      self.assertEqual(self.names(a.pending(False, None, True)), [S2])          # our delete is not pending ...
      self.assertEqual(a.full_scans, scans)                                     # ... and forces no rescan
      self.mono += 60
      self.assertEqual(self.names(a.pending(False, None, True)), [S2])
      self.assertEqual(a.deleted_before_archive, 0)                             # ... and is not "deleted before archiving"
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_unmarked_payload_file_keeps_the_folder(self):
    try:
      p = self.archived(S1, marked=("rlog.zst",))                               # qlog never made it
      a = self.arch()
      out = a.delete_archived(S1, False, None, False)
      self.assertEqual((out.deleted, out.kept, out.bytes), (False, A.Keep.UNMARKED, 0))
      self.assertEqual(sorted(os.listdir(p)), ["fcamera.hevc", "qcamera.ts", "qlog.zst", "rlog.zst"])
      b = a.pending(False, None, False)                                         # the normal scan treats it as pending
      self.assertEqual([os.path.basename(f) for f in b[0].files], ["qlog.zst"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_qcamera_counts_as_payload_only_while_its_switch_is_on(self):
    try:
      p = self.archived(S1, marked=("rlog.zst", "qlog.zst"))                    # logs archived, the clip not
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, False, None, True).kept, A.Keep.UNMARKED)
      self.assertTrue(os.path.exists(os.path.join(p, "qcamera.ts")))
      out = a.delete_archived(S1, False, None, False)                           # switch off: the clip is not payload, the folder goes
      self.assertEqual((out.deleted, out.bytes), (True, 400))
      self.assertFalse(os.path.lexists(p))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_marks_are_rechecked_at_delete_time(self):
    try:
      p = self.mk(S1)
      a = self.arch()
      a.complete(a.pending(False, None, False)[0], META)
      self.assertIn(S1, a._done)                                                # the scan's snapshot says finished
      self.marks.marked.discard(os.path.join(p, "rlog.zst"))                    # ... but the mark is not on the file any more
      out = a.delete_archived(S1, False, None, False)
      self.assertEqual((out.deleted, out.kept), (False, A.Keep.UNMARKED))
      self.assertEqual(sorted(os.listdir(p)), ["qlog.zst", "rlog.zst"])
      self.assertEqual(a.sweep_archived(False, None, False, 10, 10).deleted, 0)
      self.assertEqual(sorted(os.listdir(p)), ["qlog.zst", "rlog.zst"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_fresh_mark_read_bypasses_the_xattr_cache(self):
    d = tempfile.mkdtemp(dir="/data/media/0" if os.path.isdir("/data/media/0") else None)
    try:
      p = os.path.join(d, "rlog.zst")
      with open(p, "wb") as f:
        f.write(b"x")
      store = A.XattrMarkStore()
      xattr_cache._cached_attributes[(p, A.MARK_ATTR)] = A.MARK_VALUE           # a stale "marked" for a file that is not
      self.assertTrue(store.is_marked(p))
      self.assertFalse(store.is_marked_fresh(p))
      store.mark(p)
      self.assertTrue(store.is_marked_fresh(p))
      store.forget(p)
      self.assertNotIn((p, A.MARK_ATTR), xattr_cache._cached_attributes)
    finally:
      shutil.rmtree(d, ignore_errors=True)
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_locked_folder_kept(self):
    try:
      p = self.archived(S1)
      a = self.arch()
      with open(os.path.join(p, "qcamera.ts.lock"), "wb"):
        pass
      os.utime(os.path.join(p, "qcamera.ts.lock"), (self.now - 60, self.now - 60))
      out = a.delete_archived(S1, False, None, True)
      self.assertEqual((out.deleted, out.kept), (False, A.Keep.LOCKED))
      self.assertEqual(len(os.listdir(p)), 5)
      self.assertEqual(a.sweep_archived(False, None, True, 10, 10).deleted, 0)
      self.assertEqual(len(os.listdir(p)), 5)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_young_folder_kept_until_quiet(self):
    try:
      p = self.archived(S1)
      os.utime(os.path.join(p, "fcamera.hevc"), (self.now - 3, self.now - 3))   # any file, not only the payload
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, False, None, True).kept, A.Keep.YOUNG)
      self.assertEqual(len(os.listdir(p)), 4)
      self.now += 8
      self.assertTrue(a.delete_archived(S1, False, None, True).deleted)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_live_routes_newest_segment_kept_while_started(self):
    try:
      p1, p2 = self.archived(S1), self.archived(S2)                            # LIVE--2 and LIVE--10
      a = self.arch()
      self.assertEqual(a.delete_archived(S2, True, LIVE, True).kept, A.Keep.LIVE)
      self.assertEqual(a.sweep_archived(True, LIVE, True, 10, 10).deleted, 1)   # the older segment of the live route goes
      self.assertFalse(os.path.lexists(p1))
      self.assertEqual(len(os.listdir(p2)), 4)
      self.assertTrue(a.delete_archived(S2, False, LIVE, True).deleted)         # not started: nothing is being recorded
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_started_without_a_known_route_deletes_nothing(self):
    try:
      p = self.archived(S0)
      a = self.arch()
      self.assertEqual(a.delete_archived(S0, True, None, True).kept, A.Keep.NO_ROUTE)
      self.assertEqual(a.delete_archived(S0, True, "", True).kept, A.Keep.NO_ROUTE)
      self.assertEqual(len(os.listdir(p)), 4)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_boot_crash_and_non_segment_names_kept(self):
    try:
      kept = {}
      for name in ("boot", "crash", "not-a-segment", "lost+found"):
        kept[name] = self.archived(name, ("rlog.zst", "qlog.zst"))
      a = self.arch()
      for name in kept:
        self.assertEqual(a.delete_archived(name, False, None, False).kept, A.Keep.NOT_SEGMENT, name)
      for name in ("..", ".", "", f"../realdata/{S1}", f"boot/../{S1}", "/etc--1"):
        self.assertEqual(a.delete_archived(name, False, None, False).kept, A.Keep.NOT_SEGMENT, name)
      out = a.sweep_archived(False, None, False, 10, 10)
      self.assertEqual((out.deleted, out.examined), (0, 0))                     # they never even enter the sweep
      for path in kept.values():
        self.assertEqual(sorted(os.listdir(path)), ["qlog.zst", "rlog.zst"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_symlinked_folder_kept_and_its_target_untouched(self):
    try:
      outside = os.path.join(self.tmp, "elsewhere", S1)
      os.makedirs(outside)
      for n in ("rlog.zst", "qlog.zst"):
        with open(os.path.join(outside, n), "wb") as f:
          f.write(b"x")
        os.utime(os.path.join(outside, n), (self.now - 60, self.now - 60))
      link = os.path.join(self.log_root, S1)
      os.symlink(outside, link)
      self.marks.marked |= {os.path.join(link, "rlog.zst"), os.path.join(link, "qlog.zst")}
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, False, None, False).kept, A.Keep.NOT_DIR)
      self.assertEqual(a.sweep_archived(False, None, False, 10, 10).deleted, 0)
      self.assertTrue(os.path.islink(link))
      self.assertEqual(sorted(os.listdir(outside)), ["qlog.zst", "rlog.zst"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_folder_resolving_outside_the_log_root_kept(self):
    try:
      p = self.archived(S1)
      a = self.arch()
      real = os.path.realpath

      def moved(path, *args, **kw):
        return "/somewhere/else/" + S1 if os.path.basename(path) == S1 else real(path, *args, **kw)

      with mock.patch.object(A.os.path, "realpath", moved):
        out = a.delete_archived(S1, False, None, True)
      self.assertEqual((out.deleted, out.kept), (False, A.Keep.OUTSIDE))
      self.assertEqual(len(os.listdir(p)), 4)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_subdirectory_or_no_logs_kept(self):
    try:
      p1 = self.archived(S1)
      os.makedirs(os.path.join(p1, "sub"))
      p2 = self.archived(S2, ("fcamera.hevc", "qcamera.ts"))                    # never held a log: nothing proves an archive
      p0 = self.archived(S0, ("qlog.zst", "fcamera.hevc"))
      os.unlink(os.path.join(p0, "qlog.zst"))
      os.symlink(os.path.join(p1, "qlog.zst"), os.path.join(p0, "qlog.zst"))    # a payload name that is not a regular file
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, False, None, True).kept, A.Keep.UNEXPECTED)
      self.assertEqual(a.delete_archived(S2, False, None, True).kept, A.Keep.NO_LOGS)
      self.assertEqual(a.delete_archived(S0, False, None, True).kept, A.Keep.UNEXPECTED)
      self.assertEqual(a.sweep_archived(False, None, True, 10, 10).deleted, 0)
      self.assertEqual((len(os.listdir(p1)), len(os.listdir(p2)), len(os.listdir(p0))), (5, 2, 2))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_marked_logs_are_removed_last(self):
    try:
      self.archived(S1, ("rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc", "dcamera.hevc"))
      a = self.arch()
      order = []
      real = os.unlink

      def spy(path, *args, **kw):
        order.append(os.path.basename(path))
        return real(path, *args, **kw)

      with mock.patch.object(A.os, "unlink", spy):
        self.assertTrue(a.delete_archived(S1, False, None, True).deleted)
      self.assertEqual(order, ["dcamera.hevc", "fcamera.hevc", "qcamera.ts", "rlog.zst", "qlog.zst"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_delete_failure_is_an_outcome_not_an_exception(self):
    try:
      p = self.archived(S1)
      self.archived(S2)
      a = self.arch()
      real = os.unlink

      def denied(path, *args, **kw):
        if os.path.basename(path) == "qcamera.ts" and os.path.dirname(path) == p:
          raise PermissionError(13, "Permission denied", path)
        return real(path, *args, **kw)

      with mock.patch.object(A.os, "unlink", denied):
        out = a.delete_archived(S1, False, None, True)
        self.assertEqual((out.deleted, out.error, out.kept, out.bytes), (False, "PermissionError", None, 100))
        self.assertEqual(sorted(os.listdir(p)), ["qcamera.ts", "qlog.zst", "rlog.zst"])   # cut short: the marked logs are still there
        self.assertEqual(a.pending(False, None, True), [])                      # ... so it is not pending
        self.assertEqual(a.deleted_before_archive, 0)
        sw = a.sweep_archived(False, None, True, 10, 10)                        # the failed name is parked, the sweep carries on
        self.assertEqual((sw.deleted, sw.failed, sw.examined), (1, 0, 1))
        self.assertEqual(self.left(), [S1])
      self.mono += A.SWEEP_RELIST_S
      self.assertEqual(a.sweep_archived(False, None, True, 10, 10).examined, 0)  # not retried yet
      self.mono += A.DELETE_RETRY_S
      sw = a.sweep_archived(False, None, True, 10, 10)                          # retried later: finished from the marked logs
      self.assertEqual((sw.deleted, sw.bytes), (1, 300))
      self.assertEqual(self.left(), [])
      self.mono += 60
      self.assertEqual(a.pending(False, None, True), [])
      self.assertEqual(a.deleted_before_archive, 0)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_files_and_folders_removed_by_someone_else_are_tolerated(self):
    try:
      p = self.archived(S1)
      a = self.arch()
      real = os.unlink

      def raced(path, *args, **kw):
        real(path, *args, **kw)
        if os.path.basename(path) != "rlog.zst":
          raise FileNotFoundError(2, "No such file or directory", path)         # the stock deleter / uploader took it first

      with mock.patch.object(A.os, "unlink", raced):
        out = a.delete_archived(S1, False, None, True)
      self.assertEqual((out.deleted, out.error, out.bytes), (True, None, 100))
      self.assertFalse(os.path.lexists(p))

      p2 = self.archived(S2)
      a.pending(False, None, True)
      shutil.rmtree(p2)                                                         # the whole folder is gone before we look
      out = a.delete_archived(S2, False, None, True)
      self.assertEqual((out.deleted, out.kept, out.error), (False, A.Keep.GONE, None))
      self.mono += 60
      self.assertEqual(a.pending(False, None, True), [])
      self.assertEqual(a.deleted_before_archive, 0)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_listing_error_is_an_outcome_too(self):
    try:
      p = self.archived(S1)
      a = self.arch()
      with mock.patch.object(A.os, "scandir", side_effect=PermissionError(13, "Permission denied")):
        out = a.delete_archived(S1, False, None, True, dirs=[S1])
      self.assertEqual((out.deleted, out.error), (False, "PermissionError"))
      self.assertEqual(len(os.listdir(p)), 4)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


  def test_another_routes_later_segment_does_not_unprotect_the_live_one(self):      # kills A08b
    try:
      p = self.archived(S1)                                                     # the live route's only (= newest) segment
      self.archived("00000099--ffffffffff--9")                                  # a higher number, another route
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, True, LIVE, True).kept, A.Keep.LIVE)
      self.assertEqual(len(os.listdir(p)), 4)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_delete_check_asks_for_the_uncached_mark(self):                           # kills A12
    try:
      self.marks = StaleCacheMarks()
      p = self.archived(S1, marked=("rlog.zst",))
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, False, None, False).kept, A.Keep.UNMARKED)
      self.assertEqual(len(os.listdir(p)), 4)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_folder_removed_by_someone_else_before_rmdir_is_tolerated(self):          # kills A16b
    try:
      p = self.archived(S1)
      a = self.arch()
      real = os.rmdir

      def raced(path, *args, **kw):
        real(path, *args, **kw)
        raise FileNotFoundError(2, "No such file or directory", path)

      with mock.patch.object(A.os, "rmdir", raced):
        out = a.delete_archived(S1, False, None, True)
      self.assertEqual((out.deleted, out.error, out.bytes), (True, None, 400))
      self.assertFalse(os.path.lexists(p))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_listing_error_parks_the_name_for_the_retry_time(self):                   # kills A17b
    try:
      self.archived(S1)
      a = self.arch()
      with mock.patch.object(A.os, "scandir", side_effect=PermissionError(13, "Permission denied")):
        self.assertEqual(a.delete_archived(S1, False, None, True, dirs=[S1]).error, "PermissionError")
      self.assertEqual(a.sweep_archived(False, None, True, 10, 10).examined, 0)
      self.mono += A.SWEEP_RELIST_S + A.DELETE_RETRY_S
      self.assertEqual(a.sweep_archived(False, None, True, 10, 10).deleted, 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_deleting_a_folder_the_scan_still_lists_as_pending(self):                 # kills A18b, A18d
    try:
      p = self.mk(S1)
      a = self.arch()
      self.assertEqual(self.names(a.pending(False, None, False)), [S1])         # the scan's snapshot: pending
      self.marks.marked |= {os.path.join(p, "rlog.zst"), os.path.join(p, "qlog.zst")}
      self.assertTrue(a.delete_archived(S1, False, None, False).deleted)
      self.assertEqual(a.pending(False, None, False), [])                       # gone from the snapshot at once
      self.mono += 60
      self.assertEqual(a.pending(False, None, False), [])
      self.assertEqual(a.deleted_before_archive, 0)                             # and never "deleted before archiving"
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_reports_failed_deletes(self):                                      # kills A20o, A20p
    try:
      self.archived(S1)
      self.archived(S2)
      a = self.arch()
      with mock.patch.object(A.os, "unlink", side_effect=PermissionError(13, "Permission denied")):
        out = a.sweep_archived(False, None, True, 10, 10)
      self.assertEqual(out, A.SweepOutcome(deleted=0, bytes=0, failed=2, examined=2, remaining=0, error="PermissionError"))
      self.assertEqual(self.left(), [S2, S1])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_skips_what_the_scan_saw_as_pending(self):                          # kills A20i
    try:
      self.archived(S0)
      self.mk(S1)
      a = self.arch()
      a.pending(False, None, True)
      out = a.sweep_archived(False, None, True, 10, 25)
      self.assertEqual((out.deleted, out.examined), (1, 1))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_single_delete_lists_the_root_itself_for_the_live_rule(self):             # kills A24
    try:
      p1, p2 = self.archived(S1), self.archived(S2)
      a = self.arch()
      self.assertTrue(a.delete_archived(S1, True, LIVE, True).deleted)          # no dirs passed: an older segment of the live route
      self.assertFalse(os.path.lexists(p1))
      self.assertEqual(a.delete_archived(S2, True, LIVE, True).kept, A.Keep.LIVE)
      self.assertEqual(len(os.listdir(p2)), 4)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_complete_does_not_mark_a_file_whose_size_changed(self):
    try:
      p = self.mk(S1)
      a = self.arch()
      b = a.pending(False, None, False)
      with open(os.path.join(p, "rlog.zst"), "ab") as f:
        f.write(b"more")
      a.complete(b[0], META)
      self.assertEqual(self.marks.marked, {os.path.join(p, "qlog.zst")})
      self.assertEqual(a.delete_archived(S1, False, None, False).kept, A.Keep.UNMARKED)
      self.assertTrue(os.path.exists(os.path.join(p, "rlog.zst")))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_only_keeps_what_is_not_in_the_set(self):                                  # DL-3
    try:
      p1, p2 = self.archived(S1), self.archived(S2)
      a = self.arch()
      self.assertEqual(a.delete_archived(S1, False, None, True, only=self.proof(S2)).kept, A.Keep.OTHER_SERVER)
      self.assertEqual(len(os.listdir(p1)), 4)
      self.assertTrue(a.delete_archived(S2, False, None, True, only=self.proof(S2)).deleted)
      self.assertFalse(os.path.lexists(p2))
      self.assertEqual(a.delete_archived(S1, False, None, True, only={}).kept, A.Keep.OTHER_SERVER)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  # HL-FIX(log-archive-dest-scope) (r97): marks are per file, not per server; `only` must prove EVERY payload file, at its size

  def test_a_file_the_index_does_not_show_keeps_the_folder(self):          # a qlog marked for server A, an rlog sent to server B
    try:
      p = self.archived(S1)
      a = self.arch()
      out = a.delete_archived(S1, False, None, True, only=self.proof(S1, skip=("qlog.zst",)))
      self.assertEqual((out.deleted, out.kept), (False, A.Keep.NOT_COVERED))
      self.assertEqual(len(os.listdir(p)), 4)
      out = a.delete_archived(S1, False, None, True, only=self.proof(S1, skip=("qcamera.ts",)))   # qcamera counts while its switch is on ...
      self.assertEqual(out.kept, A.Keep.NOT_COVERED)
      self.assertTrue(a.delete_archived(S1, False, None, False, only=self.proof(S1, skip=("qcamera.ts",))).deleted)   # ... and not when off
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_file_that_grew_after_it_was_sent_keeps_the_folder(self):
    try:
      p = self.archived(S1)
      a = self.arch()
      proof = self.proof(S1)
      with open(os.path.join(p, "rlog.zst"), "ab") as f:
        f.write(b"more")
      old = os.stat(os.path.join(p, "qlog.zst")).st_mtime   # as old as the others: only its size differs
      os.utime(os.path.join(p, "rlog.zst"), (old, old))
      self.assertEqual(a.delete_archived(S1, False, None, True, only=proof).kept, A.Keep.NOT_COVERED)
      self.assertTrue(a.delete_archived(S1, False, None, True, only=self.proof(S1)).deleted)     # sent again at the new size: covered
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_name_with_a_non_ascii_digit_is_not_a_segment_and_wedges_nothing(self):
    try:
      self.assertIsNone(A.parse_segment_name("x--²"))
      self.assertIsNone(A.parse_segment_name("x--٣"))
      self.assertEqual(A.parse_segment_name("x--12"), ("x", 12))
      self.archived(S1)
      os.makedirs(os.path.join(self.log_root, "x--²"))
      a = self.arch()
      a.pending(False, None, False)                                             # does not raise
      self.assertEqual(a.delete_archived("x--²", False, None, True).kept, A.Keep.NOT_SEGMENT)
      out = a.sweep_archived(False, None, True, 10, 10)
      self.assertEqual((out.deleted, out.error), (1, None))
      self.assertEqual(self.left(), ["x--²"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_with_only_examines_and_deletes_just_those(self):                    # DL-3
    try:
      self.archived(S1)
      self.archived(S2)
      a = self.arch()
      out = a.sweep_archived(False, None, True, 10, 10, only=self.proof(S1))
      self.assertEqual((out.deleted, out.examined), (1, 1))
      self.assertEqual(self.left(), [S2])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestSweep(_DeleteBase):
  def segs(self, n):
    return [f"00000020--0123456789--{i}" for i in range(n)]

  def test_oldest_first_and_bounded_per_call(self):
    try:
      names = self.segs(11)                                                     # --10 sorts after --9 (numeric, like the scan)
      for d in reversed(names):
        self.archived(d)
      self.archived(S0)                                                         # an older route: first of all
      a = self.arch()
      out = a.sweep_archived(False, None, True, 4, 25)
      self.assertEqual((out.deleted, out.bytes, out.failed, out.examined, out.remaining), (4, 1600, 0, 4, 8))
      self.assertEqual(set(self.left()), set(names[3:]))
      out = a.sweep_archived(False, None, True, 4, 25)
      self.assertEqual(set(self.left()), set(names[7:]))
      out = a.sweep_archived(False, None, True, 4, 25)
      self.assertEqual((out.deleted, out.remaining), (4, 0))
      self.assertEqual(self.left(), [])
      self.assertEqual(a.sweep_archived(False, None, True, 4, 25), A.SweepOutcome())
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_examine_bound_and_should_stop(self):
    try:
      names = self.segs(8)
      for d in names[:6]:
        self.archived(d, ("fcamera.hevc",))                                     # six folders the sweep must refuse
      for d in names[6:]:
        self.archived(d)
      a = self.arch()
      out = a.sweep_archived(False, None, True, 4, 3)
      self.assertEqual((out.deleted, out.examined, out.remaining), (0, 3, 5))
      out = a.sweep_archived(False, None, True, 4, 3, should_stop=lambda: True)
      self.assertEqual((out.deleted, out.examined, out.remaining), (0, 0, 5))
      calls = []

      def after_two():
        calls.append(1)
        return len(calls) > 2

      out = a.sweep_archived(False, None, True, 4, 25, should_stop=after_two)
      self.assertEqual((out.examined, out.remaining), (2, 3))
      out = a.sweep_archived(False, None, True, 1, 25)
      self.assertEqual((out.deleted, out.examined, out.remaining), (1, 2, 1))
      self.assertEqual(set(self.left()), set(names[:6]) | {names[7]})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_only_archived_folders_go_and_no_counter_moves(self):
    try:
      gone = [self.archived(S0)]
      self.mk(S1)                                                               # pending: never archived
      self.archived(S2, marked=("rlog.zst", "qlog.zst"))                        # the clip is payload (switch on) and unmarked
      self.archived("boot", ("a",), marked=("a",))
      self.archived("crash", ("b",), marked=("b",))
      self.archived("not-a-segment", ("rlog.zst", "qlog.zst"))
      a = self.arch(deleted_before_archive=7)
      before = a.pending(False, None, True)
      self.assertEqual([(b.name, b.kind) for b in before], [(S1, A.KIND_LOGS), (S2, A.KIND_LOWRES)])
      out = a.sweep_archived(False, None, True, 10, 25)
      self.assertEqual((out.deleted, out.failed), (1, 0))
      self.assertFalse(os.path.lexists(gone[0]))
      self.assertEqual(self.left(), sorted([S1, S2, "boot", "crash", "not-a-segment"]))
      self.assertEqual(a.pending(False, None, True), before)
      self.mono += 60
      self.assertEqual(a.pending(False, None, True), before)
      self.assertEqual(a.deleted_before_archive, 7)
      self.assertEqual(A.summarize(a.pending(False, None, True), a.deleted_before_archive),
                       {"segments": 2, "bytes": 200 + before[1].bytes, "deleted_before_archive": 7})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_empty_queue_lists_the_root_at_most_once_a_minute(self):
    try:
      a = self.arch()
      self.assertEqual(a.sweep_archived(False, None, True, 4, 25), A.SweepOutcome())
      p = self.archived(S1)
      listed = []
      real = a._list_dirs

      def spy():
        listed.append(1)
        return real()

      a._list_dirs = spy
      for _ in range(30):
        self.mono += 1
        self.assertEqual(a.sweep_archived(False, None, True, 4, 25).examined, 0)
      self.assertEqual(listed, [])
      self.mono += 30
      self.assertEqual(a.sweep_archived(False, None, True, 4, 25).deleted, 1)
      self.assertEqual(listed, [1])
      self.assertFalse(os.path.lexists(p))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


if __name__ == "__main__":
  unittest.main()
