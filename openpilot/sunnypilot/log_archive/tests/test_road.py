"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(archive-road): the log archive on the car's own Wi-Fi router.
- at home (the router says so) everything goes by itself, HD video too;
- away from home nothing goes, although the server at home answers there too: it is the modem's mobile data;
- not known to be at home is away; a session begun at home stops when the car is no longer there.
Plain unittest, instance setUp only, temp dirs removed in each test's finally (the release gate runs no cleanups).
"""
import os
import shutil
import tempfile
import unittest

from openpilot.sunnypilot.car_router import rules as car_router
from openpilot.sunnypilot.car_router.rules import Router
from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import log_archived as D
from openpilot.sunnypilot.log_archive import rules as R
from openpilot.sunnypilot.log_archive import status_text as ST
from openpilot.sunnypilot.log_archive import transport as T
from openpilot.sunnypilot.log_archive.tests import test_daemon as TD

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def inputs(**kw) -> R.Inputs:
  base = {"now": 100.0, "enabled": True, "destination": TD.DEST, "allowed": ("home", "car"), "key_present": True,
          "known_hosts": TD.HOST_LINE + "\n", "binaries_ok": True, "device_fresh": True, "started": False, "ignition": False,
          "network": "wifi", "ssid": "car", "pending_segments": 1, "pending_bytes": 4000, "thermal": "ok"}
  return R.Inputs(**{**base, **kw})


class TestRoadRules(unittest.TestCase):
  def test_the_network_rule(self):
    self.assertIsNone(R.network_blocker(inputs()))
    for away, up in ((False, False), (True, False), (True, True)):              # whatever the device's own tunnel does
      self.assertEqual(R.network_blocker(inputs(road=True, away=away, tunnel_up=up)), R.Reason.ROAD)
    self.assertEqual(R.network_blocker(inputs(road=True, ssid="cafe")), R.Reason.WIFI_NOT_CHOSEN)
    for net in ("cell2G", "cell3G", "cell4G", "cell5G"):                         # the device's own mobile data: never
      self.assertEqual(R.network_blocker(inputs(network=net, ssid=None, away=True, tunnel_up=True)), R.Reason.NOT_WIFI_CELL)

  def test_a_session_never_goes_on_there(self):
    for session_away in (False, True):
      mem = R.Memory(phase=R.Phase.TRANSFERRING, session_started=False, session_away=session_away)
      self.assertEqual(R.stop_reason(inputs(road=True, away=session_away, tunnel_up=True), mem), R.Reason.ROAD)
    self.assertIsNone(R.stop_reason(inputs(), R.Memory(phase=R.Phase.TRANSFERRING, session_started=False)))

  def test_the_words(self):
    self.assertEqual(ST.reason_text(R.Reason.ROAD), "waits for home")
    self.assertEqual(ST.stopped_text(R.Reason.ROAD, {"n": 2, "total": 5}), "stopped: away from home, 1 of 5 done; goes on at home")
    self.assertIn(R.Reason.ROAD, R._NO_DETAIL_REASONS)

  def test_what_counts_as_the_road(self):
    car, yes = Router("car"), {"ssid": "car", "home": True, "t": 100.0}
    no = {**yes, "home": False}
    for ssid, router, state, road in (
      ("car", car, no, True), ("car", car, yes, False), ("car", car, None, True), ("car", car, {**yes, "t": 1.0}, True), ("car", car, [], True),
      ("car", None, no, True), ("car", None, yes, False), ("car", None, None, False),      # no such router at all: a Wi-Fi like any other
      ("home", car, no, False), ("home", car, None, False), (None, car, no, False), ("", car, no, False)):
      self.assertIs(car_router.on_the_road(ssid, router, state, 105.0), road, (ssid, router, state))


class TestRoadDaemon(unittest.TestCase):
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
    self.env.current = "car"
    self.runner = TD.FakeRunner()
    self.marks = A.DictMarkStore()
    self.router(home=False)
    A.write_allowed_networks(self.files.networks, ["home", "car"])
    A.write_known_hosts(self.files.known_hosts, TD.HOST_LINE)
    for path, text in ((self.files.key, "private\n"), (self.files.pub, TD.PUB_LINE + "\n")):
      with open(path, "w") as f:
        f.write(text)

  def done(self):
    shutil.rmtree(self.tmp, ignore_errors=True)
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = TD._CHUNK_DEFAULTS

  def router(self, home=False, age=0.0):
    self.env.car = (Router("car"), {"ssid": "car", "home": home, "t": self.clock.t - age})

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

  def tick(self, dm, n=1, say=lambda: None):
    for _ in range(n):
      self.clock.t += 1.0
      say()
      dm.tick()

  def marked(self):
    return sorted(os.path.basename(p) for p in self.marks.marked)

  def test_away_nothing_goes_although_home_answers(self):
    """the trap of 2027-01-01: through the router's own tunnel the server at home answers everywhere, over the modem's mobile data"""
    self.done()
    for what, say in (("away", lambda: self.router()),
                      ("nothing yet", lambda: setattr(self.env, "car", (Router("car"), None))),
                      ("an old yes", lambda: self.router(home=True, age=1000.0)),
                      ("only the state names it", lambda: setattr(self.env, "car", (None, {"ssid": "car", "home": False, "t": self.clock.t}))),
                      ("nonsense", lambda: setattr(self.env, "car", (Router("car"), "home")))):
      self.setUp()
      try:
        self.segment(TD.SEG1)
        say()
        dm = self.daemon()
        self.tick(dm, 60, say)
        self.assertTrue(self.env.tcp_ok)                                         # it would answer
        self.assertEqual((self.runner.calls, dm.mem.phase, dm.mem.reason), ([], R.Phase.WAITING, R.Reason.ROAD), what)
        self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 1, what)      # and it is still said to wait
      finally:
        self.done()

  def test_whatever_the_devices_own_tunnel_says(self):
    self.done()
    for state in ("trying", "connected", "off", "trusted_wifi", "fault"):
      self.setUp()
      try:
        self.segment(TD.SEG1)
        dm = self.daemon()
        self.tick(dm, 60, lambda s=state: self.params.d.__setitem__(D.TUNNEL_STATE_KEY, {"state": s, "t": self.clock.t}))
        self.assertEqual((self.runner.calls, dm.mem.reason), ([], R.Reason.ROAD), state)
      finally:
        self.done()

  def test_a_look_that_fails_counts_as_away(self):
    try:
      self.segment(TD.SEG1)

      def broken():
        raise ValueError("the car router's file is missing or names no Wi-Fi")   # car_router.usable()

      self.env.car_router = broken
      dm = self.daemon()
      self.tick(dm, 60)
      self.assertEqual((self.runner.calls, dm.mem.reason), ([], R.Reason.ROAD))
    finally:
      self.done()

  def test_at_home_everything_goes_by_itself(self):
    try:
      self.segment(TD.SEG1)
      dm = self.daemon()
      self.tick(dm, 40, lambda: self.router(home=True))
      self.assertEqual(self.marked(), ["fcamera.hevc", "qcamera.ts", "qlog.zst", "rlog.zst"])
      self.assertEqual(dm.mem.reason, R.Reason.NOTHING_PENDING)
    finally:
      self.done()

  def test_leaving_stops_it_at_once_and_home_again_it_goes_on(self):
    try:
      self.segment(TD.SEG1)
      answers = []

      def leaves(should_stop):
        self.router(home=False)
        self.clock.t += 1.0
        answers.append(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [leaves]
      dm = self.daemon()
      while not answers:
        self.tick(dm, 1, lambda: self.router(home=True))
      self.assertEqual((answers, dm.mem.phase, dm.mem.reason), ([True], R.Phase.STOPPED, R.Reason.ROAD))
      calls = len(self.runner.calls)
      self.tick(dm, 60, self.router)
      self.assertEqual((len(self.runner.calls), dm.mem.reason, self.marked()), (calls, R.Reason.ROAD, []))
      self.tick(dm, 40, lambda: self.router(home=True))
      self.assertEqual(self.marked(), ["fcamera.hevc", "qcamera.ts", "qlog.zst", "rlog.zst"])
    finally:
      self.done()

  def test_leaving_during_the_first_check_stops_that_too(self):
    try:
      self.segment(TD.SEG1)
      answers, real = [], self.runner.run

      def run(argv, should_stop=lambda: False, on_line=None):
        if not answers:
          self.router(home=False)
          self.clock.t += 1.0
          answers.append(should_stop())
          return T.RunResult(-15, "", True, 1.0)
        return real(argv, should_stop, on_line)

      self.runner.run = run
      dm = self.daemon()
      while not answers:
        self.tick(dm, 1, lambda: self.router(home=True))
      self.tick(dm, 30, self.router)
      self.assertEqual((answers, self.runner.calls, self.marked()), ([True], [], []))
    finally:
      self.done()

  def test_the_old_request_to_send_anyway_is_gone(self):
    try:
      self.segment(TD.SEG1)
      self.assertIsNone(R.parse_request("sync_cell"))
      for net in (("wifi", "wlan0"), ("cell4G", None)):
        self.env.net = net
        dm = self.daemon()
        self.params.d[D.REQUEST_KEY] = "sync_cell"
        self.tick(dm, 30, self.router)
        self.assertEqual(self.runner.calls, [], net)
    finally:
      self.done()


class TestRoadWiring(unittest.TestCase):
  def read(self, *parts):
    with open(os.path.join(OP, *parts), encoding="utf-8") as f:
      return f.read()

  def test_it_is_decided_in_one_place_and_not_known_is_away(self):
    src = self.read("sunnypilot", "log_archive", "log_archived.py")
    self.assertEqual((src.count("car_router.on_the_road(ssid, router, state, self.mono())"), src.count("self._on_the_road("),
                      src.count("return car_router.usable(), car_router.read()")), (1, 1, 1))

  def test_nothing_offers_to_send_over_mobile_data(self):
    for parts in (("sunnypilot", "log_archive", "page_mici.py"), ("sunnypilot", "log_archive", "status_text.py"), ("sunnypilot", "log_archive", "rules.py"),
                  ("sunnypilot", "log_archive", "log_archived.py"), ("sunnypilot", "sunnylink", "settings_ui.json")):
      for word in ("sync_cell", "over cellular", "cell_ok", "session_cell"):
        self.assertNotIn(word, self.read(*parts), parts)


if __name__ == "__main__":
  unittest.main()
