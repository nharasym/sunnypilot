"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive-video): HD video in the log archive (the LogArchiveIncludeVideo switch).
- off: video is not sent, and a segment whose video is not on the server stays (HL-FEAT(hd-keep)) until the switch is on again or
  the stock deleter needs the space;
- on: every log batch before any video batch, also the logs that finish while video is going up; video is sent for segments
  whose logs went earlier; a segment is finished, and may be deleted, only once its video is marked and in the index too.
Plain unittest, instance setUp only, temp dirs removed in each test's finally (the release gate runs no cleanups).
"""
import ast
import json
import os
import shutil
import time
import tempfile
import unittest
from unittest import mock

from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import log_archived as D
from openpilot.sunnypilot.log_archive import rules as R
from openpilot.sunnypilot.log_archive import status_text as ST
from openpilot.sunnypilot.log_archive import transport as T
from openpilot.sunnypilot.log_archive.tests import test_archiver as TA
from openpilot.sunnypilot.log_archive.tests import test_daemon as TD
from openpilot.system.loggerd import deleter

S0, S1, S2, META = TA.S0, TA.S1, TA.S2, TA.META
LOGS = ("rlog.zst", "qlog.zst")
HD = ("fcamera.hevc", "ecamera.hevc")
OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def kinds(batches):
  return [(b.name, b.kind) for b in batches]


def base(b):
  return [os.path.basename(f) for f in b.files]


class _ArchiverBase(unittest.TestCase):
  """test_archiver's fixture, written out here: the release check counts an added module's tests from its own text, so its classes may
  not stand on a base from another module"""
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
    return T.TransportConfig(user="archive", host=TD.HOST, path="/", root=self.root, index=self.files.index,
                             key=self.files.key, known_hosts=self.files.known_hosts, bind_iface="wlan0")

  def batch_list(self):
    return os.path.join(self.tmp, "shm", "hihy_log_archive", "batch.txt")

  def names(self, batches):
    return [b.name for b in batches]


class TestScan(_ArchiverBase):
  def test_off_the_video_is_not_sent_and_a_segment_is_finished_with_its_logs(self):
    try:
      path = self.mk(S0, LOGS + HD)
      a = self.arch()
      got = a.pending(False, None, True)
      self.assertEqual(kinds(got), [(S0, A.KIND_LOGS)])
      self.assertEqual(base(got[0]), ["rlog.zst", "qlog.zst"])
      A.transfer_chunk(a, got, self.cfg(), TA.FakeRunner([TA._ok()]), META, batch_list=self.batch_list())
      self.assertEqual(a.pending(False, None, True), [])
      self.assertIn(S0, a._done)
      self.assertFalse(self.marks.is_marked(os.path.join(path, "fcamera.hevc")))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_on_every_log_batch_comes_before_any_video_batch_oldest_first(self):
    try:
      for name in (S2, S0, S1):
        self.mk(name, LOGS + HD)
      got = self.arch().pending(False, None, True, include_video=True)
      self.assertEqual(kinds(got), [(S0, "logs"), (S1, "logs"), (S2, "logs"), (S0, "video"), (S1, "video"), (S2, "video")])
      self.assertEqual(base(got[3]), ["fcamera.hevc", "ecamera.hevc"])
      self.assertEqual(got[3].sizes, (("fcamera.hevc", 100), ("ecamera.hevc", 100)))
      self.assertEqual((got[3].route, got[3].seg, got[3].immediate), (got[0].route, got[0].seg, False))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_boot_and_crash_still_go_first(self):
    try:
      self.mk("boot", ("0001",))
      self.mk(S0, LOGS + HD)
      got = self.arch().pending(False, None, True, include_video=True)
      self.assertEqual(kinds(got), [("boot", "logs"), (S0, "logs"), (S0, "video")])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_cabin_video_counts_and_other_files_do_not(self):
    try:
      self.mk(S0, LOGS + ("dcamera.hevc", "fcamera.hevc", "qcamera.ts", "notes.txt", "fcamera.hevc.bak"))
      got = self.arch().pending(False, None, False, include_video=True)
      self.assertEqual(base(got[0]), ["rlog.zst", "qlog.zst"])
      self.assertEqual(base(got[1]), ["fcamera.hevc", "dcamera.hevc"])
      self.assertEqual(A.VIDEO_NAMES, ("fcamera.hevc", "ecamera.hevc", "dcamera.hevc"))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_video_is_sent_for_a_segment_whose_logs_went_earlier(self):
    try:
      path = self.mk(S0, LOGS + HD)
      for n in LOGS:
        self.marks.mark(os.path.join(path, n))
      a = self.arch()
      self.assertEqual(a.pending(False, None, True), [])                      # off: finished
      got = a.pending(False, None, True, include_video=True)                    # on: looked at again at once, no 60 s wait
      self.assertEqual(kinds(got), [(S0, "video")])
      self.assertEqual(a.pending(False, None, True), [])                      # and off again
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_segment_without_video_files_is_finished_with_its_logs(self):
    try:
      self.mk(S0, LOGS)
      a = self.arch()
      got = a.pending(False, None, True, include_video=True)
      self.assertEqual(kinds(got), [(S0, "logs")])
      A.transfer_chunk(a, got, self.cfg(), TA.FakeRunner([TA._ok()]), META, batch_list=self.batch_list())
      self.assertIn(S0, a._done)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_video_without_a_log_is_not_sent(self):
    try:
      self.mk(S0, HD)
      a = self.arch()
      self.assertEqual(a.pending(False, None, True, include_video=True), [])
      self.assertIn(S0, a._done)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_video_file_still_being_written_holds_the_whole_segment(self):
    try:
      path = self.mk(S0, LOGS + HD)
      young = os.path.join(path, "ecamera.hevc")
      os.utime(young, (self.now - 3.0, self.now - 3.0))
      a = self.arch()
      self.assertEqual(a.pending(False, None, True, include_video=True), [])
      self.assertAlmostEqual(a._s.hold_until, self.now - 3.0 + A.QUIET_S, places=3)
      self.now += 8.0
      self.assertEqual(kinds(a.pending(False, None, True, include_video=True)), [(S0, "logs"), (S0, "video")])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_locked_or_live_segment_sends_no_video_either(self):
    try:
      self.mk(S1, LOGS + HD + ("fcamera.hevc.lock",))
      self.mk(S2, LOGS + HD)
      self.assertEqual(self.arch().pending(True, TA.LIVE, True, include_video=True), [])   # S2 is the live route's newest
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestSending(_ArchiverBase):
  def test_the_logs_done_leave_the_video_pending_and_the_segment_unfinished(self):
    try:
      path = self.mk(S0, LOGS + HD)
      a = self.arch()
      logs, video = a.pending(False, None, True, include_video=True)
      runner = TA.FakeRunner([TA._ok(), TA._ok()])
      A.transfer_chunk(a, [logs], self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertEqual(kinds(a.pending(False, None, True, include_video=True)), [(S0, "video")])
      self.assertNotIn(S0, a._done)
      self.assertEqual(self.marks.marked, {os.path.join(path, n) for n in LOGS})
      A.transfer_chunk(a, [video], self.cfg(), runner, META, batch_list=self.batch_list())
      self.assertEqual(a.pending(False, None, True, include_video=True), [])
      self.assertIn(S0, a._done)
      self.assertEqual(self.marks.marked, {os.path.join(path, n) for n in LOGS + HD})
      lines = a.index.lines()
      self.assertEqual([sorted(ln["files"]) for ln in lines], [["qlog.zst", "rlog.zst"], ["ecamera.hevc", "fcamera.hevc"]])
      self.assertEqual({(ln["route"], ln["seg"]) for ln in lines}, {(logs.route, logs.seg)})
      self.assertEqual([[ln.rsplit("/", 1)[1] for ln in lst if S0 in ln] for lst in runner.lists],
                       [["rlog.zst", "qlog.zst"], ["fcamera.hevc", "ecamera.hevc"]])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_video_done_first_does_not_finish_a_segment_whose_logs_wait(self):
    try:
      self.mk(S0, LOGS + HD)
      a = self.arch()
      _, video = a.pending(False, None, True, include_video=True)
      A.transfer_chunk(a, [video], self.cfg(), TA.FakeRunner([TA._ok()]), META, batch_list=self.batch_list())
      self.assertNotIn(S0, a._done)
      self.assertEqual(kinds(a.pending(False, None, True, include_video=True)), [(S0, "logs")])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_video_file_that_grew_after_the_scan_is_not_marked_and_is_sent_again(self):
    try:
      path = self.mk(S0, LOGS + HD)
      for n in LOGS:
        self.marks.mark(os.path.join(path, n))
      a = self.arch()
      (video,) = a.pending(False, None, True, include_video=True)

      def grow(argv, should_stop):
        with open(os.path.join(path, "fcamera.hevc"), "ab") as f:
          f.write(b"more")
        os.utime(os.path.join(path, "fcamera.hevc"), (self.now - 60, self.now - 60))
        return TA._ok()

      A.transfer_chunk(a, [video], self.cfg(), TA.FakeRunner([grow]), META, batch_list=self.batch_list())
      self.assertFalse(self.marks.is_marked(os.path.join(path, "fcamera.hevc")))
      self.assertTrue(self.marks.is_marked(os.path.join(path, "ecamera.hevc")))
      self.assertNotIn(S0, a._done)
      again = a.pending(False, None, True, include_video=True)
      self.assertEqual((kinds(again), base(again[0])), ([(S0, "video")], ["fcamera.hevc"]))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_chunk_holds_one_kind(self):
    try:
      for name in (S0, S1):
        self.mk(name, LOGS + HD)
      got = self.arch().pending(False, None, True, include_video=True)
      chunks = A.make_chunks(got, max_segments=10, max_bytes=10 ** 9)
      self.assertEqual([kinds(c) for c in chunks], [[(S0, "logs"), (S1, "logs")], [(S0, "video"), (S1, "video")]])
      self.assertEqual([kinds(c) for c in A.make_chunks(got[:2], max_segments=10, max_bytes=10 ** 9)], [[(S0, "logs"), (S1, "logs")]])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_video_the_deleter_took_is_not_counted_as_logs_lost(self):
    try:
      self.mk(S0, LOGS + HD)
      a = self.arch()
      logs, video = a.pending(False, None, True, include_video=True)
      a.note_vanished(video)
      self.assertEqual(a.deleted_before_archive, 0)
      a.note_vanished(logs)
      self.assertEqual(a.deleted_before_archive, 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_segment_whose_only_pending_part_is_video_is_not_logs_lost_when_it_vanishes(self):
    try:
      path = self.mk(S0, LOGS + HD)
      for n in LOGS:
        self.marks.mark(os.path.join(path, n))
      a = self.arch()
      self.assertEqual(kinds(a.pending(False, None, True, include_video=True)), [(S0, "video")])
      shutil.rmtree(path)                                                       # the stock deleter
      self.mono += 61.0
      self.assertEqual(a.pending(False, None, True, include_video=True), [])
      self.assertEqual(a.deleted_before_archive, 0)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_pending_count_is_in_segments(self):
    try:
      for name in (S0, S1):
        self.mk(name, LOGS + HD, size=1000)
      got = self.arch().pending(False, None, True, include_video=True)
      self.assertEqual(len(got), 4)
      self.assertEqual(A.summarize(got, 2), {"segments": 2, "bytes": 8000, "deleted_before_archive": 2})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_hevc_is_not_compressed_again_on_the_way(self):
    self.assertIn("--skip-compress=zst/ts/hevc", T.transfer_argv(self.cfg(), self.batch_list()))
    shutil.rmtree(self.tmp, ignore_errors=True)


class TestDelete(_ArchiverBase):
  def proof(self, name, files, size=100):
    return {name: {n: frozenset({size}) for n in files}}

  def test_on_a_segment_is_kept_until_its_video_is_marked_and_in_the_index(self):
    try:
      path = self.mk(S0, LOGS + HD)
      for n in LOGS:
        self.marks.mark(os.path.join(path, n))
      a = self.arch()
      out = a.delete_archived(S0, False, None, True, only=self.proof(S0, LOGS), include_video=True)
      self.assertEqual((out.deleted, out.kept), (False, A.Keep.UNMARKED))
      for n in HD:
        self.marks.mark(os.path.join(path, n))
      out = a.delete_archived(S0, False, None, True, only=self.proof(S0, LOGS), include_video=True)
      self.assertEqual((out.deleted, out.kept), (False, A.Keep.NOT_COVERED))     # marked, but the index does not show the video went to THIS server
      out = a.delete_archived(S0, False, None, True, only=self.proof(S0, LOGS + HD[:1]), include_video=True)
      self.assertEqual(out.kept, A.Keep.NOT_COVERED)                             # one of the two video files is not enough
      self.assertTrue(os.path.isdir(path))
      out = a.delete_archived(S0, False, None, True, only=self.proof(S0, LOGS + HD), include_video=True)
      self.assertEqual((out.deleted, out.bytes), (True, 400))
      self.assertFalse(os.path.exists(path))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_off_a_segment_with_unsent_video_is_kept(self):   # HL-FEAT(hd-keep), changed on purpose: it went with the segment
    try:
      path = self.mk(S0, LOGS + HD)
      for n in LOGS:
        self.marks.mark(os.path.join(path, n))
      a = self.arch()
      for files, marked in ((LOGS, ()), (LOGS, HD), (LOGS + HD[:1], HD), (LOGS + HD, HD[:1])):   # each file marked AND shown on THIS server
        self.marks.marked -= {os.path.join(path, n) for n in HD}
        for n in marked:
          self.marks.mark(os.path.join(path, n))
        out = a.delete_archived(S0, False, None, True, only=self.proof(S0, files))
        self.assertEqual((out.deleted, out.kept), (False, A.Keep.HD_KEPT), (files, marked))
      self.assertEqual(sorted(os.listdir(path)), sorted(LOGS + HD))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_off_a_segment_goes_when_its_video_is_on_the_server_or_it_has_none(self):
    try:
      path = self.mk(S0, LOGS + HD)
      for n in LOGS + HD:
        self.marks.mark(os.path.join(path, n))
      p1 = self.mk(S1, LOGS)
      for n in LOGS:
        self.marks.mark(os.path.join(p1, n))
      a = self.arch()
      self.assertTrue(a.delete_archived(S0, False, None, True, only=self.proof(S0, LOGS + HD)).deleted)
      self.assertTrue(a.delete_archived(S1, False, None, True, only=self.proof(S1, LOGS)).deleted)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_off_kept_segments_are_counted_and_the_sweep_gets_past_them(self):
    try:
      for name, files in ((S0, LOGS + HD), (S1, LOGS + HD), (S2, LOGS)):
        path = self.mk(name, files)
        for n in LOGS:
          self.marks.mark(os.path.join(path, n))
      a = self.arch()
      self.assertEqual(a.pending(False, None, True), [])
      self.assertEqual(a.hd_kept, 2)
      only = {n: {f: frozenset({100}) for f in LOGS} for n in (S0, S1, S2)}
      self.assertEqual(a.sweep_archived(False, None, True, 5, 50, only=only).deleted, 1)
      self.assertEqual(sorted(os.listdir(self.log_root)), sorted((S0, S1)))
      self.assertEqual(len(a.pending(False, None, True, include_video=True)), 2)   # on again: both videos are sent
      self.assertEqual(a.hd_kept, 0)
      a.pending(False, None, True)
      self.assertEqual(a.hd_kept, 2)
      shutil.rmtree(os.path.join(self.log_root, S0))                               # the stock deleter took one
      a.pending(False, None, True)
      self.assertEqual((a.hd_kept, a.deleted_before_archive), (1, 0))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_stock_deleter_still_frees_space_oldest_first_with_kept_video(self):
    """HL-FEAT(hd-keep) leans on it: below 10 % (or 5 GB) free it removes the oldest segment, kept HD video included, until there is room;
    a bookmarked one goes last. The archive's marks and switches are nothing to it."""
    try:
      names = [f"000001a{r}--abcdef0123--{s}" for r in (1, 2) for s in range(5)]
      for n in names:
        self.mk(n, LOGS + HD)
      bookmarked = names[0]
      room = {"free": 8.0}                                                         # one segment = 1 %
      with mock.patch.object(deleter.Paths, "log_root", return_value=self.log_root), \
           mock.patch.object(deleter, "has_preserve_xattr", side_effect=lambda d: d == bookmarked), \
           mock.patch.object(deleter, "get_available_bytes", side_effect=lambda default: 50 * 1024 ** 3), \
           mock.patch.object(deleter, "get_available_percent", side_effect=lambda default: room["free"]):
        gone = []
        while (step := deleter.deleter_step())[0]:
          gone.append(os.path.basename(step[1]))
          room["free"] += 1.0
        self.assertEqual(gone, names[1:3])                                         # 8 % -> 10 %: two, the oldest that are not bookmarked
        self.assertEqual(deleter.deleter_step(), (False, None))                    # room enough: it takes nothing
        room["free"] = 0.0
        rest = [os.path.basename(deleter.deleter_step()[1]) for _ in range(8)]
        self.assertEqual(rest, names[3:] + [bookmarked])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_marked_logs_are_removed_last_so_a_delete_cut_short_is_finished_later(self):
    try:
      path = self.mk(S0, LOGS + HD + ("notes.txt",))
      for n in LOGS + HD:
        self.marks.mark(os.path.join(path, n))
      a = self.arch()
      kept, plan = a._delete_plan(S0, [S0], False, None, True, self.proof(S0, LOGS + HD), True)
      self.assertIsNone(kept)
      self.assertEqual([os.path.basename(f) for f, _ in plan], ["notes.txt", "fcamera.hevc", "ecamera.hevc", "rlog.zst", "qlog.zst"])
      for n in ("notes.txt",) + HD:                                              # the delete was cut short after the video
        os.unlink(os.path.join(path, n))
      out = a.delete_archived(S0, False, None, True, only=self.proof(S0, LOGS + HD), include_video=True)
      self.assertTrue(out.deleted)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_sweep_passes_the_switch_on(self):
    try:
      for name in (S0, S1):
        path = self.mk(name, LOGS + HD)
        for n in LOGS:
          self.marks.mark(os.path.join(path, n))
      for n in HD:
        self.marks.mark(os.path.join(self.log_root, S1, n))
      only = {**self.proof(S0, LOGS + HD), **self.proof(S1, LOGS + HD)}
      out = self.arch().sweep_archived(False, None, True, 10, 10, only=only, include_video=True)
      self.assertEqual((out.deleted, out.examined), (1, 2))                      # S0's video is not marked: kept
      self.assertEqual(sorted(os.listdir(self.log_root)), [S0])
      out = self.arch().sweep_archived(False, None, True, 10, 10, only=only)      # HL-FEAT(hd-keep): off keeps S0 as well
      self.assertEqual(out.deleted, 0)
      self.assertEqual(os.listdir(self.log_root), [S0])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class _DaemonBase(unittest.TestCase):
  """test_daemon's fixture, written out here: the release check counts an added module's tests from its own text, so its classes may
  not stand on a base from another module"""
  CHUNK = 1   # one rsync per segment

  def setUp(self):
    self.addCleanup(setattr, A, "CHUNK_SEGMENTS", TD._CHUNK_DEFAULTS[0])
    self.addCleanup(setattr, A, "CHUNK_BYTES", TD._CHUNK_DEFAULTS[1])
    A.CHUNK_SEGMENTS = self.CHUNK
    A.CHUNK_BYTES = TD._CHUNK_DEFAULTS[1]
    self.tmp = tempfile.mkdtemp()
    self.clock = TD.Clock()
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    os.makedirs(self.log_root)
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    self.files.ensure_dir()
    self.params = TD.FakeParams({D.ENABLED_KEY: True, D.QCAMERA_KEY: True, D.DESTINATION_KEY: TD.DEST, "DongleId": "0123456789abcdef",
                              "GitCommit": "dd139d2198aa"})
    self.sm = TD.FakeSM(self.clock)
    self.env = TD.FakeEnv(self.files)
    self.runner = TD.FakeRunner()
    self.marks = A.DictMarkStore()
    A.write_allowed_networks(self.files.networks, ["home"])

  def trusted(self):
    A.write_known_hosts(self.files.known_hosts, TD.HOST_LINE)

  def with_key(self):
    with open(self.files.key, "w") as f:
      f.write("private\n")
    with open(self.files.pub, "w") as f:
      f.write(TD.PUB_LINE + "\n")

  def segment(self, name, age=100.0):
    d = os.path.join(self.log_root, name)
    os.makedirs(d)
    t = self.clock.wall() - age
    for fn, size in (("rlog.zst", 3000), ("qlog.zst", 1000)):
      p = os.path.join(d, fn)
      with open(p, "wb") as f:
        f.write(b"x" * size)
      os.utime(p, (t, t))
    return d

  def daemon(self):
    dm = D.LogArchiveDaemon(self.params, self.sm, self.runner, self.env, files=self.files, log_root=self.log_root,
                            source_root=self.tmp + "/", batch_list=os.path.join(self.tmp, "shm", "batch.txt"), marks=self.marks,
                            mono=self.clock.mono, wall=self.clock.wall, sleep=self.clock.sleep)
    dm.setup()
    return dm

  def tick(self, dm, n=1):
    for _ in range(n):
      self.clock.t += 1.0
      dm.tick()

  def index_lines(self):
    return A.ArchiveIndex(self.files.index).lines()


class _Daemon(_DaemonBase):
  def hd_segment(self, name, age=100.0, video=HD, video_size=50_000):
    d = self.segment(name, age)
    t = self.clock.wall() - age
    for fn in video:
      p = os.path.join(d, fn)
      with open(p, "wb") as f:
        f.write(b"v" * video_size)
      os.utime(p, (t, t))
    return d

  def recording_runner(self, extra=None):
    """every rsync: what its --files-from list held, and which segment directories existed at that moment"""
    sent, existed = [], []
    batch_list = os.path.join(self.tmp, "shm", "batch.txt")

    def one(should_stop):
      with open(batch_list) as f:
        lines = [ln for ln in f.read().splitlines() if "archive_index" not in ln]
      sent.append([ln.split("/./", 1)[1] for ln in lines])
      existed.append(sorted(os.listdir(self.log_root)))
      if extra is not None:
        extra(len(sent))
      return TD._ok()

    self.runner.transfers = [one] * 50
    return sent, existed

  def ready(self, **params):
    self.trusted()
    self.with_key()
    self.params.d.update(params)

  def done(self):
    """the end of every test here (in its finally): the release gate runs no cleanups, so the temp dir goes and the chunk caps
    the daemon tests' setUp changed are put back by hand"""
    shutil.rmtree(self.tmp, ignore_errors=True)
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = TD._CHUNK_DEFAULTS


class TestSession(_Daemon):
  def test_logs_first_then_video_and_a_segment_goes_once_its_video_is_up(self):
    try:
      self.ready(**{D.VIDEO_KEY: True, D.DELETE_KEY: True})
      self.hd_segment(TD.SEG1)
      self.hd_segment(TD.SEG2)
      sent, existed = self.recording_runner()
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(sent, [[f"{TD.SEG1}/rlog.zst", f"{TD.SEG1}/qlog.zst"], [f"{TD.SEG2}/rlog.zst", f"{TD.SEG2}/qlog.zst"],
                              [f"{TD.SEG1}/fcamera.hevc", f"{TD.SEG1}/ecamera.hevc"], [f"{TD.SEG2}/fcamera.hevc", f"{TD.SEG2}/ecamera.hevc"]])
      # both segments are still on the device while the video goes up; each goes right after its own video
      self.assertEqual(existed, [[TD.SEG1, TD.SEG2], [TD.SEG1, TD.SEG2], [TD.SEG1, TD.SEG2], [TD.SEG2]])
      self.assertEqual(os.listdir(self.log_root), [])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["segments"], stats["bytes"], stats["video_segments"], stats["video_bytes"]), (2, 8000, 2, 200_000))
      self.assertEqual(stats["deleted_after_archive"], 2)
      self.assertEqual(self.params.d[D.STATE_KEY]["last"]["segments"], 4)        # the session's items: two logs, two videos
    finally:
      self.done()

  def test_off_nothing_of_the_video_is_sent_and_the_segment_stays_until_it_is_on_again(self):   # HL-FEAT(hd-keep)
    try:
      self.ready(**{D.DELETE_KEY: True})
      self.hd_segment(TD.SEG1)
      sent, _ = self.recording_runner()
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(sent, [[f"{TD.SEG1}/rlog.zst", f"{TD.SEG1}/qlog.zst"]])
      self.assertEqual(os.listdir(self.log_root), [TD.SEG1])
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["hd_kept"], 1)
      self.assertIn("HD video kept: 1 min", ST.summary_line(self.params.d[D.STATE_KEY], 0.0))
      self.assertNotIn("video_segments", self.params.d[D.STATS_KEY])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.params.d[D.VIDEO_KEY] = True
      self.tick(dm, 90)
      self.assertEqual(sent[1:], [[f"{TD.SEG1}/{n}" for n in HD]])                 # only the video is sent, then the segment goes
      self.assertEqual(os.listdir(self.log_root), [])
      self.assertNotIn("hd_kept", dm.build_state()["pending"])
    finally:
      self.done()

  def test_on_without_delete_the_video_is_sent_and_everything_stays(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      d = self.hd_segment(TD.SEG1)
      sent, _ = self.recording_runner()
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(len(sent), 2)
      self.assertEqual(sorted(os.listdir(d)), ["ecamera.hevc", "fcamera.hevc", "qlog.zst", "rlog.zst"])
      self.assertEqual(self.marks.marked, {os.path.join(d, n) for n in LOGS + HD})
      self.tick(dm, 30)                                                          # nothing is sent twice
      self.assertEqual(len(sent), 2)
    finally:
      self.done()

  def test_logs_that_finish_while_video_goes_up_are_sent_before_more_video(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      self.hd_segment(TD.SEG1)
      self.hd_segment(TD.SEG2)
      new = "000001a7--abcdef0123--5"

      def a_segment_finishes(n):
        if n == 3:                                                               # while the first video is going up
          self.hd_segment(new)

      sent, _ = self.recording_runner(a_segment_finishes)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual([s[0] for s in sent[:5]], [f"{TD.SEG1}/rlog.zst", f"{TD.SEG2}/rlog.zst", f"{TD.SEG1}/fcamera.hevc",
                                                  f"{new}/rlog.zst", f"{TD.SEG2}/fcamera.hevc"])
      totals = [s["transfer"]["total"] for s in self.params.states if s["phase"] == "transferring"]
      self.assertEqual((totals[0], totals[-1]), (4, 5))                          # the new logs joined the session's count
      self.tick(dm, 20)                                                          # the new segment's video: the next session
      self.assertEqual(sent[-1], [f"{new}/fcamera.hevc", f"{new}/ecamera.hevc"])
      self.assertEqual(len(sent), 6)
    finally:
      self.done()

  def test_a_segment_that_finishes_while_video_goes_up_is_seen_before_the_next_video(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      self.hd_segment(TD.SEG1)
      self.hd_segment(TD.SEG2)
      late = "000001a7--abcdef0123--5"
      lock = os.path.join(self.hd_segment(late), "rlog.lock")                    # still being written when the session starts
      with open(lock, "w"):
        pass

      def the_writer_lets_go(n):
        if n == 3:                                                               # while the first video is going up
          os.unlink(lock)

      sent, _ = self.recording_runner(the_writer_lets_go)
      dm = self.daemon()
      self.tick(dm, 10)
      # no new directory and no time passed: only a fresh look at the disk finds it, and it goes ahead of the video still queued
      self.assertEqual([x[0] for x in sent], [f"{TD.SEG1}/rlog.zst", f"{TD.SEG2}/rlog.zst", f"{TD.SEG1}/fcamera.hevc",
                                              f"{late}/rlog.zst", f"{TD.SEG2}/fcamera.hevc"])
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 1)     # its own video joins the next session, and is said to wait
      self.tick(dm, 20)
      self.assertEqual([x[0] for x in sent[5:]], [f"{late}/fcamera.hevc"])
    finally:
      self.done()

  def test_a_log_that_was_not_marked_is_sent_again_before_the_video(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      d = self.hd_segment(TD.SEG1)

      def the_qlog_grows(n):
        if n == 1:                                                               # written to while rsync was reading it
          t = self.clock.wall() - 100.0
          with open(os.path.join(d, "qlog.zst"), "ab") as f:
            f.write(b"more")
          os.utime(os.path.join(d, "qlog.zst"), (t, t))

      sent, _ = self.recording_runner(the_qlog_grows)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(sent, [[f"{TD.SEG1}/rlog.zst", f"{TD.SEG1}/qlog.zst"], [f"{TD.SEG1}/qlog.zst"],
                              [f"{TD.SEG1}/fcamera.hevc", f"{TD.SEG1}/ecamera.hevc"]])
      self.assertEqual(self.marks.marked, {os.path.join(d, n) for n in LOGS + HD})
    finally:
      self.done()

  def test_logs_rsync_called_vanished_are_tried_once_more_before_the_video(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      self.hd_segment(TD.SEG1)
      sent, _ = self.recording_runner()
      one = self.runner.transfers[0]

      def vanished(should_stop):
        one(should_stop)
        return T.RunResult(24, 'file has vanished: "/x/rlog.zst"\nrsync warning: some files vanished before they could be transferred (code 24)',
                           False, 0.2)

      self.runner.transfers[0] = vanished
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual([s_[0] for s_ in sent], [f"{TD.SEG1}/rlog.zst", f"{TD.SEG1}/rlog.zst", f"{TD.SEG1}/fcamera.hevc"])
    finally:
      self.done()

  def test_logs_that_keep_failing_do_not_hold_the_video_back_for_ever(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      d = self.hd_segment(TD.SEG1)

      def the_qlog_grows_every_time(n):
        if n <= 2:
          t = self.clock.wall() - 100.0
          with open(os.path.join(d, "qlog.zst"), "ab") as f:
            f.write(b"more")
          os.utime(os.path.join(d, "qlog.zst"), (t, t))

      sent, _ = self.recording_runner(the_qlog_grows_every_time)
      dm = self.daemon()
      self.tick(dm, 10)
      # twice in this session (LOG_TRIES), then the video; the qlog goes again in the next session
      self.assertEqual([len(x) for x in sent[:3]], [2, 1, 2])
      self.assertEqual(sent[2], [f"{TD.SEG1}/fcamera.hevc", f"{TD.SEG1}/ecamera.hevc"])
      self.assertEqual(D.LOG_TRIES, 2)
      self.assertFalse(self.marks.is_marked(os.path.join(d, "qlog.zst")))
      self.tick(dm, 20)
      self.assertEqual(sent[3], [f"{TD.SEG1}/qlog.zst"])
      self.assertTrue(self.marks.is_marked(os.path.join(d, "qlog.zst")))
    finally:
      self.done()

  def test_the_switch_going_off_mid_session_stops_the_video_that_was_queued(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      for name in (TD.SEG1, TD.SEG2, "000001a7--abcdef0123--5"):
        self.hd_segment(name)

      def switched_off(n):
        if n == 4:                                                               # while the first video is going up
          self.params.d[D.VIDEO_KEY] = False

      sent, _ = self.recording_runner(switched_off)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(len(sent), 4)                                             # three logs, the one video already under way, no more
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 0)     # with the switch off the video is not waiting
      self.tick(dm, 30)
      self.assertEqual(len(sent), 4)
    finally:
      self.done()

  def test_the_progress_count_shrinks_with_the_video_that_was_dropped(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      for name in (TD.SEG1, TD.SEG2, "000001a7--abcdef0123--5"):
        self.hd_segment(name)
      late = "000001a7--abcdef0123--6"

      def switched_off_and_a_segment_finished(n):
        if n == 4:
          self.params.d[D.VIDEO_KEY] = False
          self.segment(late)

      sent, _ = self.recording_runner(switched_off_and_a_segment_finished)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(sent[4:], [[f"{late}/rlog.zst", f"{late}/qlog.zst"]])     # the new logs still go, the two queued videos do not
      shown = [(s_["transfer"]["n"], s_["transfer"]["total"]) for s_ in self.params.states if s_["phase"] == "transferring"]
      self.assertEqual(shown[0], (1, 6))
      self.assertEqual(shown[-1], (6, 5))                                        # 6 - 2 videos + 1 log, all five done
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 0)
      bytes_total = [s_["transfer"]["bytes_total"] for s_ in self.params.states if s_["phase"] == "transferring"]
      self.assertEqual((bytes_total[0], bytes_total[-1]), (3 * 4000 + 3 * 100_000, 4 * 4000 + 100_000))
    finally:
      self.done()

  def test_a_switch_that_cannot_be_read_mid_session_does_not_stop_the_video(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      self.hd_segment(TD.SEG1)
      self.hd_segment(TD.SEG2)
      real = self.params.get_bool

      def broken_after_the_first_video(n):
        if n == 3:
          def get_bool(key, block=False):
            if key == D.VIDEO_KEY:
              raise RuntimeError("params broke")
            return real(key, block)
          self.params.get_bool = get_bool

      sent, _ = self.recording_runner(broken_after_the_first_video)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(len(sent), 4)                                             # both videos went: an unreadable switch is not "off"
    finally:
      self.done()

  def test_the_status_keeps_a_segment_whose_video_waits_while_its_logs_are_done(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      self.hd_segment(TD.SEG1)
      self.hd_segment(TD.SEG2)
      self.recording_runner()
      dm = self.daemon()
      self.tick(dm, 10)
      pend = [s_["pending"]["segments"] for s_ in self.params.states if s_["phase"] == "transferring"]
      # two segments wait until the first video is up (their logs done, their video not), then one, then none
      self.assertEqual(pend[0], 2)
      self.assertIn(1, pend)
      self.assertEqual(pend[-1], 0)
      self.assertEqual([p for p in pend if p == 2][-1], 2)
      i_logs_done = next(i for i, s_ in enumerate(self.params.states) if s_["phase"] == "transferring" and s_["transfer"]["n"] == 3)
      self.assertEqual(self.params.states[i_logs_done]["pending"]["segments"], 2)   # both logs sent, both segments still count
    finally:
      self.done()

  def test_the_state_counts_pending_in_segments(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      self.hd_segment(TD.SEG1)
      self.hd_segment(TD.SEG2)
      self.env.net = ("cell4G", None)                                            # nothing is sent: only the count is of interest
      dm = self.daemon()
      self.tick(dm, 10)
      pending = self.params.d[D.STATE_KEY]["pending"]
      self.assertEqual((pending["segments"], pending["bytes"]), (2, 2 * 4000 + 4 * 50_000))
    finally:
      self.done()

  def test_a_switch_that_cannot_be_read_deletes_nothing(self):
    try:
      self.ready(**{D.VIDEO_KEY: True, D.DELETE_KEY: True})
      d = self.hd_segment(TD.SEG1)
      self.recording_runner()
      dm = self.daemon()
      real = self.params.get_bool
      calls = {"n": 0}

      def get_bool(key, block=False):
        if key == D.VIDEO_KEY:
          calls["n"] += 1
          if calls["n"] > 1:                                                     # the scan read it; every later read fails
            raise RuntimeError("params broke")
        return real(key, block)

      self.params.get_bool = get_bool
      self.tick(dm, 10)
      self.assertTrue(os.path.isdir(d))                                          # sent, marked, but not deleted on a guess
      self.assertEqual(self.marks.marked, {os.path.join(d, n) for n in LOGS + HD})
      self.assertTrue(dm._video)                                                 # and what is remembered is the strict value
    finally:
      self.done()

  def test_the_backlog_sweep_keeps_a_segment_whose_video_has_not_gone(self):
    try:
      self.ready(**{D.VIDEO_KEY: True, D.DELETE_KEY: True})
      d = self.hd_segment(TD.SEG1)
      dest = R.dest_identity(R.parse_destination(TD.DEST))
      for n in LOGS:
        self.marks.mark(os.path.join(d, n))
      A.ArchiveIndex(self.files.index).append({"v": 1, "route": "000001a7--abcdef0123", "seg": 3, "files": {"rlog.zst": 3000, "qlog.zst": 1000},
                                               "dest": dest})
      self.env.net = ("cell4G", None)                                            # no session: the sweep alone
      dm = self.daemon()
      self.tick(dm, 12)
      self.assertTrue(os.path.isdir(d))
      self.params.d[D.VIDEO_KEY] = False                                         # HL-FEAT(hd-keep): off keeps it as well
      self.tick(dm, 65)                                                          # the sweep lists the log root again once a minute
      self.assertTrue(os.path.isdir(d))
      for n in HD:                                                               # without unsent video it goes
        os.unlink(os.path.join(d, n))
      self.tick(dm, 65)
      self.assertFalse(os.path.exists(d))
    finally:
      self.done()


class TestWiring(unittest.TestCase):
  def read(self, *parts):
    with open(os.path.join(OP, *parts)) as f:
      return f.read()

  def test_the_switch_exists_and_ships_off(self):
    src = self.read("common", "params_keys.h")
    self.assertEqual(src.count('    {"LogArchiveIncludeVideo", {PERSISTENT | BACKUP, BOOL, "0"}},\n'), 1)
    self.assertEqual(D.VIDEO_KEY, "LogArchiveIncludeVideo")

  def test_the_program_reads_it_in_the_scan_and_fresh_before_every_delete(self):
    tree = ast.parse(self.read("sunnypilot", "log_archive", "log_archived.py"))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "LogArchiveDaemon")
    body = {n.name: ast.unparse(n) for n in cls.body if isinstance(n, ast.FunctionDef)}
    for method in ("_read_pending", "_delete_batch", "_sweep"):
      self.assertIn("self.params.get_bool(VIDEO_KEY)", body[method], method)
    self.assertIn("include_video=video", body["_read_pending"])
    self.assertIn("include_video=self._video", body["_delete_batch"])
    self.assertIn("include_video=self._video", body["_sweep"])
    self.assertIn("self._video = True", body["_read_pending"])                   # a failed scan remembers the strict value

  def test_it_is_a_row_in_sunnylink_and_a_toggle_on_the_devices_archive_page(self):
    yaml_src = self.read("sunnypilot", "sunnylink", "settings_ui_src", "pages", "device.yaml")
    self.assertEqual(yaml_src.count("  - key: LogArchiveIncludeVideo\n"), 1)
    row = yaml_src.split("  - key: LogArchiveIncludeVideo\n", 1)[1].split("\n  - key: ", 1)[0]
    self.assertIn("    title: 'Archive: Include HD Video'\n", row)
    for phrase in ("Logs always go first, then the low-res video", "deleted only once its", "Default off."):
      self.assertIn(phrase, " ".join(row.split()))
    self.assertIn("    enablement:\n    - type: param\n      key: LogArchiveEnabled\n      equals: true", row)

    def holders(node):
      if isinstance(node, dict):
        if node.get("key") == "LogArchiveIncludeVideo":
          yield node
        for v in node.values():
          yield from holders(v)
      elif isinstance(node, list):
        for v in node:
          yield from holders(v)
    found = list(holders(json.loads(self.read("sunnypilot", "sunnylink", "settings_ui.json"))))
    self.assertEqual([(n["widget"], n["title"]) for n in found], [("toggle", "Archive: Include HD Video")])

    page = self.read("sunnypilot", "log_archive", "page_mici.py")
    self.assertEqual(page.count('BigParamControl("include HD video", "LogArchiveIncludeVideo", description=VIDEO_DESCRIPTION)'), 1)
    self.assertIn("self._video_toggle.refresh()", page)

  def test_nothing_else_touches_the_switch(self):
    hits = []
    for folder, dirs, names in os.walk(OP):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", ".git")]
      for n in names:
        if n.endswith(".py"):
          with open(os.path.join(folder, n), errors="replace") as f:
            if "LogArchiveIncludeVideo" in f.read():
              hits.append(os.path.relpath(os.path.join(folder, n), OP))
    # archiver.py names it in its description only: the switch reaches it as an argument
    self.assertEqual(sorted(hits), ["sunnypilot/log_archive/archiver.py", "sunnypilot/log_archive/log_archived.py",
                                    "sunnypilot/log_archive/page_mici.py"])
    self.assertNotIn("VIDEO_KEY", self.read("sunnypilot", "log_archive", "archiver.py"))


if __name__ == "__main__":
  unittest.main()
