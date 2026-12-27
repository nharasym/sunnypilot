"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive-away): the archive on a chosen Wi-Fi away from home (a phone's hotspot).
- the home tunnel's state says whether this Wi-Fi is one it trusts; on one it does not, the connection is tied to the tunnel;
- it goes by itself, waits while the tunnel is down, stops when it drops and goes on by itself;
- HD video stays for a trusted Wi-Fi and is still counted as pending; at home nothing changed.
Plain unittest, instance setUp only, temp dirs removed in each test's finally (the release gate runs no cleanups).
"""
import os
import shutil
import tempfile
import unittest

from openpilot.sunnypilot.home_tunnel import rules as tunnel_rules
from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import log_archived as D
from openpilot.sunnypilot.log_archive import rules as R
from openpilot.sunnypilot.log_archive import status_text as ST
from openpilot.sunnypilot.log_archive import transport as T
from openpilot.sunnypilot.log_archive.tests import test_daemon as TD


def inputs(**kw) -> R.Inputs:
  base = {"now": 100.0, "enabled": True, "destination": TD.DEST, "allowed": ("phone",), "key_present": True,
          "known_hosts": TD.HOST_LINE + "\n", "binaries_ok": True, "device_fresh": True, "started": False, "ignition": False,
          "network": "wifi", "ssid": "phone", "pending_segments": 1, "pending_bytes": 4000, "thermal": "ok"}
  return R.Inputs(**{**base, **kw})


class ArgvRunner(TD.FakeRunner):
  def __init__(self):
    super().__init__()
    self.argvs: list[list[str]] = []

  def run(self, argv, should_stop=lambda: False, on_line=None):
    self.argvs.append(list(argv))
    return super().run(argv, should_stop, on_line)


class TestAwayRules(unittest.TestCase):
  def test_the_network_rule(self):
    self.assertIsNone(R.network_blocker(inputs()))                                       # at home: as before
    self.assertIsNone(R.network_blocker(inputs(away=True, tunnel_up=True)))
    self.assertEqual(R.network_blocker(inputs(away=True)), R.Reason.TUNNEL_DOWN)
    self.assertEqual(R.network_blocker(inputs(ssid="cafe", away=True, tunnel_up=True)), R.Reason.WIFI_NOT_CHOSEN)
    self.assertEqual(R.network_blocker(inputs(network="cell4G", ssid=None, away=True, tunnel_up=True)), R.Reason.NOT_WIFI_CELL)

  def test_a_session_keeps_to_the_way_it_began(self):
    mem = R.on_probe(R.Memory(phase=R.Phase.PROBING), R.Code.OK, 100.0)
    away = R.decide(inputs(away=True, tunnel_up=True), mem).mem
    home = R.decide(inputs(), mem).mem
    self.assertEqual((away.session_away, away.session_cell, home.session_away), (True, False, False))
    self.assertIsNone(R.stop_reason(inputs(away=True, tunnel_up=True), away))
    self.assertEqual(R.stop_reason(inputs(away=True), away), R.Reason.TUNNEL_DOWN)
    self.assertEqual(R.stop_reason(inputs(), away), R.Reason.TUNNEL_DOWN)
    self.assertIsNone(R.stop_reason(inputs(), home))
    self.assertEqual(R.stop_reason(inputs(away=True, tunnel_up=True), home), R.Reason.NETWORK_LOST)
    for ended in (R.on_done(away, 1.0), R.on_stopped(away, R.Reason.CHECK_FAILED, 1.0), R.on_failure(away, R.Code.UNREACHABLE, 1.0),
                  R.decide(inputs(away=True), away).mem):
      self.assertFalse(ended.session_away)

  def test_only_hd_video_left(self):
    inp = inputs(away=True, tunnel_up=True, pending_segments=0, pending_bytes=0, held_segments=2, held_bytes=9000)
    self.assertEqual(R.blocker(inp), (R.Phase.WAITING, R.Reason.VIDEO_WAITS, None))
    self.assertEqual(R.blocker(inputs(pending_segments=0))[1], R.Reason.NOTHING_PENDING)
    state = R.build_state(R.Memory(phase=R.Phase.WAITING, reason=R.Reason.VIDEO_WAITS), inp, ts=1.0)
    self.assertEqual((state["pending"]["segments"], state["pending"]["bytes"]), (2, 9000))
    self.assertEqual(ST.status_line(state), "waiting: HD video waits for home Wi-Fi")
    self.assertEqual(ST.pill_view(state, 1.0), ("2 to archive", ST.PILL_PENDING))                        # not "all done"

  def test_the_stop_says_it_goes_on_by_itself(self):
    self.assertEqual(ST.stopped_text(R.Reason.TUNNEL_DOWN), "stopped: home tunnel down; resumes when it is up")


class TestAwayDaemon(unittest.TestCase):
  def setUp(self):
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = 1, TD._CHUNK_DEFAULTS[1]
    self.tmp = tempfile.mkdtemp()
    self.clock = TD.Clock()
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    os.makedirs(self.log_root)
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    self.files.ensure_dir()
    self.params = TD.FakeParams({D.ENABLED_KEY: True, D.QCAMERA_KEY: True, D.VIDEO_KEY: True, D.DESTINATION_KEY: TD.DEST,
                                 "DongleId": "0123456789abcdef", "GitCommit": "dd139d2198aa"})
    self.sm = TD.FakeSM(self.clock)
    self.env = TD.FakeEnv(self.files)
    self.env.current = "phone"
    self.runner = ArgvRunner()
    self.marks = A.DictMarkStore()
    self.sources: list[str] = []
    self.env.iface_ipv4 = lambda iface: self.sources.append(iface) or "10.77.0.2"
    A.write_allowed_networks(self.files.networks, ["home", "phone"])
    A.write_known_hosts(self.files.known_hosts, TD.HOST_LINE)
    for path, text in ((self.files.key, "private\n"), (self.files.pub, TD.PUB_LINE + "\n")):
      with open(path, "w") as f:
        f.write(text)

  def done(self):
    shutil.rmtree(self.tmp, ignore_errors=True)
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = TD._CHUNK_DEFAULTS

  def segment(self, name, files=("rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc")):
    d = os.path.join(self.log_root, name)
    os.makedirs(d)
    t = self.clock.wall() - 100.0
    for fn in files:
      with open(os.path.join(d, fn), "wb") as f:
        f.write(b"x" * 1000)
      os.utime(os.path.join(d, fn), (t, t))

  def daemon(self):
    dm = D.LogArchiveDaemon(self.params, self.sm, self.runner, self.env, files=self.files, log_root=self.log_root,
                            source_root=self.tmp + "/", batch_list=os.path.join(self.tmp, "shm", "batch.txt"), marks=self.marks,
                            mono=self.clock.mono, wall=self.clock.wall, sleep=self.clock.sleep)
    dm.setup()
    return dm

  def tunnel(self, state, age=0.0):
    self.params.d[D.TUNNEL_STATE_KEY] = {"state": state, "t": self.clock.t - age}

  def tick(self, dm, n=1, state=None):
    for _ in range(n):
      self.clock.t += 1.0
      if state is not None:
        self.tunnel(state)
      dm.tick()

  def bound_to(self):
    return {next(p for p in argv[argv.index("-e") + 1].split() if p.startswith("BindInterface=")).split("=", 1)[1] for argv in self.runner.argvs}

  def marked(self):
    return sorted(os.path.basename(p) for p in self.marks.marked)

  def test_on_a_hotspot_it_goes_through_the_tunnel_by_itself_without_hd_video(self):
    try:
      self.segment(TD.SEG1)
      dm = self.daemon()
      self.tick(dm, 30, tunnel_rules.CONNECTED)
      self.assertEqual(self.marked(), ["qcamera.ts", "qlog.zst", "rlog.zst"])
      self.assertEqual((self.bound_to(), set(self.sources)), ({"wg0"}, {"wg0"}))
      state = self.params.d[D.STATE_KEY]
      self.assertEqual((state["phase"], state["reason"], state["cell"]), ("waiting", R.Reason.VIDEO_WAITS, False))
      self.assertEqual((state["pending"]["segments"], state["pending"]["bytes"]), (1, 1000))
      calls = len(self.runner.calls)
      self.tick(dm, 60, tunnel_rules.CONNECTED)
      self.assertEqual(len(self.runner.calls), calls)                                      # waiting HD video costs no data
      self.env.current = "home"
      self.runner.argvs.clear()
      self.tick(dm, 30, tunnel_rules.LOCAL)                                                # home again: the video follows, directly
      self.assertEqual(self.marked(), ["fcamera.hevc", "qcamera.ts", "qlog.zst", "rlog.zst"])
      self.assertNotIn("wg0", self.bound_to())
    finally:
      self.done()

  def test_it_waits_for_the_tunnel_and_tries_nothing_before(self):
    try:
      self.segment(TD.SEG1)
      dm = self.daemon()
      self.tick(dm, 40, tunnel_rules.TRYING)
      self.assertEqual((self.runner.calls, self.sources), ([], []))
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.WAITING, R.Reason.TUNNEL_DOWN))
      self.tick(dm, 11, tunnel_rules.CONNECTED)
      self.assertIn("transfer", self.runner.calls)
    finally:
      self.done()

  def test_a_dropped_tunnel_stops_it_and_it_goes_on_by_itself(self):
    try:
      self.segment(TD.SEG1)
      self.segment(TD.SEG2)

      def drops(should_stop):
        self.tunnel(tunnel_rules.TRYING)
        self.clock.t += 1.0
        self.assertTrue(should_stop())
        return T.RunResult(None, "", True, 1.0)

      self.runner.transfers = [drops]
      dm = self.daemon()
      self.tunnel(tunnel_rules.CONNECTED)
      while "transfer" not in self.runner.calls:
        self.tick(dm, 1)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.TUNNEL_DOWN))
      self.assertEqual(self.marked(), [])
      self.tick(dm, 60, tunnel_rules.CONNECTED)
      self.assertEqual(self.marked().count("rlog.zst"), 2)
      self.assertNotIn("fcamera.hevc", self.marked())
    finally:
      self.done()

  def test_at_home_or_without_a_working_tunnel_state_nothing_changed(self):
    self.done()
    for what, state, age in (("trusted", tunnel_rules.LOCAL, 0.0), ("switched off", tunnel_rules.OFF, 0.0),
                             ("not set up", tunnel_rules.NOT_SET_UP, 0.0), ("fault", tunnel_rules.FAULT, 0.0),
                             ("old", tunnel_rules.CONNECTED, 1000.0), ("missing", None, 0.0)):
      self.setUp()
      try:
        self.env.current = "home"
        self.segment(TD.SEG1)
        dm = self.daemon()
        for _ in range(30):
          if state is not None:
            self.tunnel(state, age)
          self.tick(dm, 1)
        self.assertIn("fcamera.hevc", self.marked(), what)
        self.assertNotIn("wg0", self.bound_to() | set(self.sources), what)
        self.assertEqual(dm.mem.reason, R.Reason.NOTHING_PENDING, what)
      finally:
        self.done()

  def test_the_test_button_checks_through_the_tunnel_too(self):
    try:
      dm = self.daemon()
      self.tick(dm, 2, tunnel_rules.CONNECTED)
      self.params.d[D.REQUEST_KEY] = "test"
      self.tick(dm, 1, tunnel_rules.CONNECTED)
      self.assertEqual((dm.request["ok"], self.bound_to()), (True, {"wg0"}))
      self.params.d[D.REQUEST_KEY] = "test"
      self.tick(dm, 1, tunnel_rules.TRYING)
      self.assertEqual((dm.request["ok"], dm.request["text"]), (False, "home tunnel not up"))
    finally:
      self.done()


if __name__ == "__main__":
  unittest.main()
