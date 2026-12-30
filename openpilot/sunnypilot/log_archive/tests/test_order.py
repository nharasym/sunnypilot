"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive-order): all logs, then all low-res video, then all HD video.
Plain unittest, instance setUp only, temp dirs removed in each test's finally (the release gate runs no cleanups).
"""
import os
import shutil
import tempfile
import unittest

from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import log_archived as D
from openpilot.sunnypilot.log_archive import rules as R
from openpilot.sunnypilot.log_archive.tests import test_daemon as TD

LOGS = ("rlog.zst", "qlog.zst")
LOW = "qcamera.ts"
HD = "fcamera.hevc"
REAR = "rcamera.ts"   # HL-FEAT(rear-camera): the dash cam's rear view
SIZES = {"rlog.zst": 3000, "qlog.zst": 1000, LOW: 500, HD: 50_000, REAR: 9000}
S1, S2 = TD.SEG1, TD.SEG2
NEW = "000001a7--abcdef0123--5"


def logs(name):
  return [f"{name}/{n}" for n in LOGS]


class TestOrder(unittest.TestCase):
  def setUp(self):
    A.CHUNK_SEGMENTS = 1   # one rsync per batch: the order is what each one held
    self.tmp = tempfile.mkdtemp()
    self.clock = TD.Clock()
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    os.makedirs(self.log_root)
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    self.files.ensure_dir()
    self.params = TD.FakeParams({D.ENABLED_KEY: True, D.QCAMERA_KEY: True, D.VIDEO_KEY: True, D.DESTINATION_KEY: TD.DEST,
                                 "DongleId": "0123456789abcdef", "GitCommit": "dd139d2198aa"})
    self.env = TD.FakeEnv(self.files)
    self.runner = TD.FakeRunner()
    self.marks = A.DictMarkStore()
    A.write_allowed_networks(self.files.networks, ["home"])
    A.write_known_hosts(self.files.known_hosts, TD.HOST_LINE)
    for path, text in ((self.files.key, "private"), (self.files.pub, TD.PUB_LINE)):
      with open(path, "w") as f:
        f.write(text + "\n")
    self.sent = []
    self.after = {}   # nth rsync -> what happens while it runs

  def done(self):
    shutil.rmtree(self.tmp, ignore_errors=True)
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = TD._CHUNK_DEFAULTS

  def segment(self, name, names=(*LOGS, LOW, HD)):
    d = os.path.join(self.log_root, name)
    os.makedirs(d, exist_ok=True)
    for n in names:
      self.write(os.path.join(d, n), SIZES[n])
    return d

  def write(self, path, size):
    with open(path, "wb") as f:
      f.write(b"x" * size)
    t = self.clock.wall() - 100.0
    os.utime(path, (t, t))

  def daemon(self):
    batch_list = os.path.join(self.tmp, "shm", "batch.txt")

    def one(should_stop):
      with open(batch_list) as f:
        self.sent.append([ln.split("/./", 1)[1] for ln in f.read().splitlines() if "archive_index" not in ln])
      self.after.get(len(self.sent), lambda: None)()
      return TD._ok()

    self.runner.transfers = [one] * 50
    dm = D.LogArchiveDaemon(self.params, TD.FakeSM(self.clock), self.runner, self.env, files=self.files, log_root=self.log_root,
                            source_root=self.tmp + "/", batch_list=batch_list, marks=self.marks,
                            mono=self.clock.mono, wall=self.clock.wall, sleep=self.clock.sleep)
    dm.setup()
    return dm

  def tick(self, dm, n=10):
    for _ in range(n):
      self.clock.t += 1.0
      dm.tick()

  def test_three_steps_each_oldest_first(self):
    try:
      self.segment(S2)
      self.segment(S1)
      dm = self.daemon()
      self.tick(dm)
      self.assertEqual(self.sent, [logs(S1), logs(S2), [f"{S1}/{LOW}"], [f"{S2}/{LOW}"], [f"{S1}/{HD}"], [f"{S2}/{HD}"]])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      stats = self.params.d[D.STATS_KEY]
      # lifetime: segments are counted once, with their logs; the low-res bytes stay in the plain byte count
      self.assertEqual((stats["segments"], stats["bytes"], stats["video_segments"], stats["video_bytes"]), (2, 9000, 2, 100_000))
      totals = [s["transfer"]["total"] for s in self.params.states if s["phase"] == "transferring"]
      self.assertEqual(set(totals), {6})
      self.tick(dm, 80)
      self.assertEqual(len(self.sent), 6)
    finally:
      self.done()

  def test_an_rsync_never_mixes_the_steps(self):
    try:
      A.CHUNK_SEGMENTS = 10
      self.segment(S1)
      self.segment(S2)
      self.tick(self.daemon())
      self.assertEqual(self.sent, [logs(S1) + logs(S2), [f"{S1}/{LOW}", f"{S2}/{LOW}"], [f"{S1}/{HD}", f"{S2}/{HD}"]])
    finally:
      self.done()

  def test_what_finishes_during_low_res_sends_its_logs_first(self):
    try:
      self.params.d[D.VIDEO_KEY] = False
      self.segment(S1)
      self.segment(S2)
      self.after = {3: lambda: self.segment(NEW)}
      dm = self.daemon()
      self.tick(dm)
      self.assertEqual(self.sent, [logs(S1), logs(S2), [f"{S1}/{LOW}"], logs(NEW), [f"{S2}/{LOW}"]])
      self.tick(dm, 30)   # its own low-res video: the next session, never forgotten
      self.assertEqual(self.sent[5:], [[f"{NEW}/{LOW}"]])
    finally:
      self.done()

  def test_what_finishes_during_hd_sends_its_logs_and_low_res_first(self):
    try:
      self.segment(S1)
      self.segment(S2)
      self.after = {5: lambda: self.segment(NEW)}
      self.tick(self.daemon())
      self.assertEqual(self.sent[4:8], [[f"{S1}/{HD}"], logs(NEW), [f"{NEW}/{LOW}"], [f"{S2}/{HD}"]])
    finally:
      self.done()

  def test_low_res_that_keeps_growing_does_not_hold_hd_back(self):
    try:
      d = self.segment(S1)
      self.after = {n: (lambda n=n: self.write(os.path.join(d, LOW), 500 + n)) for n in (2, 3)}
      self.tick(self.daemon())
      self.assertEqual(self.sent[:4], [logs(S1), [f"{S1}/{LOW}"], [f"{S1}/{LOW}"], [f"{S1}/{HD}"]])
      self.assertFalse(self.marks.is_marked(os.path.join(d, LOW)))
    finally:
      self.done()

  def test_the_low_res_switch_going_off_mid_session_drops_what_is_queued(self):
    try:
      self.segment(S1)
      self.segment(S2)
      self.after = {3: lambda: self.params.d.update({D.QCAMERA_KEY: False})}
      dm = self.daemon()
      self.tick(dm)
      self.assertEqual(self.sent, [logs(S1), logs(S2), [f"{S1}/{LOW}"], [f"{S1}/{HD}"], [f"{S2}/{HD}"]])
      self.assertEqual([s["transfer"]["total"] for s in self.params.states if s["phase"] == "transferring"][-1], 5)
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 0)
    finally:
      self.done()

  def test_a_segment_is_deleted_only_after_its_last_step(self):
    for video in (False, True):
      try:
        self.params.d.update({D.DELETE_KEY: True, D.VIDEO_KEY: video})
        d = self.segment(S1)
        there = []
        self.after = {n: (lambda: there.append(os.path.isdir(d))) for n in (1, 2, 3)}
        self.tick(self.daemon())
        self.assertEqual(there, [True] * (3 if video else 2))   # still on the device while each step goes up
        self.assertEqual(os.path.exists(d), not video)          # HL-FEAT(hd-keep): off, it stays for its unsent HD video
      finally:
        self.done()
      self.setUp()
    self.done()

  def test_low_res_is_sent_for_logs_that_went_earlier_and_switching_it_on_is_seen_at_once(self):
    try:
      d = self.segment(S1, (*LOGS, LOW))
      for n in LOGS:
        self.marks.mark(os.path.join(d, n))
      a = A.Archiver(self.log_root, marks=self.marks, wall=self.clock.wall, mono=self.clock.mono)
      self.assertEqual(a.pending(False, None, False), [])
      self.assertEqual([(b.name, b.kind) for b in a.pending(False, None, True)], [(S1, A.KIND_LOWRES)])
      shutil.rmtree(d)   # the stock deleter: low-res video lost is not logs lost
      a.invalidate()
      self.assertEqual(a.pending(False, None, True), [])
      self.assertEqual(a.deleted_before_archive, 0)
    finally:
      self.done()

  # HL-FEAT(rear-camera): the rear view counts as low-res video and is uploaded whenever that is

  def test_the_rear_view_goes_with_the_low_res_video(self):
    try:
      self.segment(S1, (*LOGS, LOW, REAR, HD))
      self.segment(S2, (*LOGS, REAR))   # a minute without qcamera.ts
      self.tick(self.daemon())
      self.assertEqual(self.sent, [logs(S1), logs(S2), [f"{S1}/{LOW}", f"{S1}/{REAR}"], [f"{S2}/{REAR}"], [f"{S1}/{HD}"]])
    finally:
      self.done()

  def test_the_rear_view_follows_the_low_res_switch(self):
    try:
      self.params.d[D.QCAMERA_KEY] = False
      self.segment(S1, (*LOGS, LOW, REAR))
      self.tick(self.daemon())
      self.assertEqual(self.sent, [logs(S1)])
    finally:
      self.done()

  def test_a_segment_waits_for_its_rear_view_before_it_is_deleted(self):
    try:
      self.params.d.update({D.VIDEO_KEY: False, D.DELETE_KEY: True})
      d = self.segment(S1, (*LOGS, LOW, REAR))
      there = {}
      self.after = {n: (lambda n=n: there.update({n: os.path.isdir(d)})) for n in (1, 2)}
      self.tick(self.daemon())
      self.assertEqual(self.sent, [logs(S1), [f"{S1}/{LOW}", f"{S1}/{REAR}"]])
      self.assertEqual(there, {1: True, 2: True})
      self.assertFalse(os.path.exists(d))
    finally:
      self.done()

  def test_an_unsent_rear_view_is_never_deleted_with_the_low_res_switch_off(self):
    try:
      self.params.d.update({D.QCAMERA_KEY: False, D.VIDEO_KEY: False, D.DELETE_KEY: True})
      d = self.segment(S1, (*LOGS, LOW, REAR))
      e = self.segment(S2, (*LOGS, LOW))                   # as before: without a rear view it goes
      self.tick(self.daemon())
      self.assertEqual(self.sent, [logs(S1), logs(S2)])
      self.assertTrue(os.path.exists(os.path.join(d, REAR)))
      self.assertFalse(os.path.exists(e))
    finally:
      self.done()

  def test_the_rear_view_that_is_still_being_written_holds_the_segment(self):
    try:
      d = self.segment(S1, (*LOGS, LOW, REAR))
      t = self.clock.wall() - 4.0   # its last seconds are written after the minute has ended
      os.utime(os.path.join(d, REAR), (t, t))
      dm = self.daemon()
      self.tick(dm, 3)
      self.assertEqual(self.sent, [])
      self.tick(dm, 20)
      self.assertEqual(self.sent[:2], [logs(S1), [f"{S1}/{LOW}", f"{S1}/{REAR}"]])
    finally:
      self.done()

  def test_a_cellular_run_sends_logs_then_low_res_and_no_hd(self):
    try:
      self.segment(S1)
      self.segment(S2)
      self.env.net = ("cell4G", None)
      dm = self.daemon()
      self.tick(dm)
      self.assertEqual(self.sent, [])   # never by itself
      self.params.d[D.TUNNEL_STATE_KEY] = {"state": "connected", "t": self.clock.mono()}
      self.params.d[D.REQUEST_KEY] = R.REQUEST_SYNC_CELL
      self.tick(dm)
      self.assertEqual(self.sent, [logs(S1), logs(S2), [f"{S1}/{LOW}"], [f"{S2}/{LOW}"]])
      phases = [st["phase"] for st in self.params.states]
      self.assertIn(R.Phase.DONE, phases)                     # the run finished ...
      self.assertNotIn(R.Phase.STOPPED, phases)
      self.assertNotIn(R.Phase.ERROR, phases)
      self.tick(dm, 200)
      self.assertEqual(len(self.sent), 4)                     # ... and one press is one run: HD video waits for Wi-Fi
    finally:
      self.done()

  def test_a_cellular_run_takes_the_rear_view_along(self):   # HL-FEAT(rear-camera)
    try:
      self.segment(S1, (*LOGS, LOW, REAR, HD))
      self.env.net = ("cell4G", None)
      dm = self.daemon()
      self.tick(dm)
      self.params.d[D.TUNNEL_STATE_KEY] = {"state": "connected", "t": self.clock.mono()}
      self.params.d[D.REQUEST_KEY] = R.REQUEST_SYNC_CELL
      self.tick(dm)
      self.assertEqual(self.sent, [logs(S1), [f"{S1}/{LOW}", f"{S1}/{REAR}"]])
    finally:
      self.done()


if __name__ == "__main__":
  unittest.main()
