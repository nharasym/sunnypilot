"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(force-upload): the button "force upload".
- one press sends the logs and the low-res video that wait, over whatever network is up;
- HD video never goes that way: it waits for home, where it goes by itself;
- parked only; over when all is sent, out of Park, at a second press, or ten minutes after the last transfer;
- without a press nothing about the archive is different.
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
LOW = ["qcamera.ts", "qlog.zst", "rlog.zst"]
ALL = ["fcamera.hevc", *LOW]
NO_SERVER = T.RunResult(255, f"ssh: connect to host {TD.HOST} port 22: Connection timed out", False, 5.0)


def inputs(**kw) -> R.Inputs:
  base = {"now": 100.0, "enabled": True, "destination": TD.DEST, "allowed": ("home",), "key_present": True,
          "known_hosts": TD.HOST_LINE + "\n", "binaries_ok": True, "device_fresh": True, "started": False, "ignition": False,
          "network": "wifi", "ssid": "home", "pending_segments": 1, "pending_bytes": 4000, "thermal": "ok"}
  return R.Inputs(**{**base, **kw})


class ArgvRunner(TD.FakeRunner):
  def __init__(self):
    super().__init__()
    self.argvs: list[list[str]] = []

  def run(self, argv, should_stop=lambda: False, on_line=None):
    self.argvs.append(list(argv))
    return super().run(argv, should_stop, on_line)


class TestForceRules(unittest.TestCase):
  def test_any_network_that_is_up(self):
    for net in ("wifi", "ethernet", "cell2G", "cell3G", "cell4G", "cell5G"):
      self.assertIsNone(R.network_blocker(inputs(network=net, ssid="cafe", road=True, force=True)), net)
      self.assertIsNotNone(R.network_blocker(inputs(network=net, ssid="cafe", road=True)), net)
    for net in (None, "", "none"):
      self.assertEqual(R.network_blocker(inputs(network=net, force=True)), R.Reason.NOT_WIFI)

  def test_it_does_not_stop_for_a_network_but_for_all_else(self):
    mem = R.Memory(phase=R.Phase.TRANSFERRING, session_started=False)
    for net in ("wifi", "cell4G"):
      self.assertIsNone(R.stop_reason(inputs(network=net, ssid=None, force=True), mem))
    for now, why in (({"network": "none"}, R.Reason.NETWORK_LOST), ({"thermal": "overheated"}, R.Reason.DEVICE_HOT), ({"enabled": False}, R.Reason.SWITCH_OFF),
                     ({"ignition": True}, R.Reason.CAR_STARTED), ({"device_fresh": False}, R.Reason.NO_DATA)):
      self.assertEqual(R.stop_reason(inputs(force=True, **now), mem), why)

  def test_what_ends_it(self):
    self.assertIsNone(R.force_over(inputs(network="none")))                      # the network is waited for
    driving = {"started": True, "ignition": True, "car_fresh": True, "car_valid": True}
    for now, why in (({"enabled": False}, R.Reason.SWITCH_OFF), ({"known_hosts": ""}, R.Reason.NOT_TRUSTED), ({"thermal": "overheated"}, R.Reason.DEVICE_HOT),
                     (driving, R.Reason.DRIVING), ({**driving, "standstill": True}, R.Reason.NOT_IN_PARK), ({"pending_segments": 0}, R.Reason.NOTHING_PENDING)):
      self.assertEqual(R.force_over(inputs(**now))[0], why)

  def test_the_request(self):
    self.assertEqual((R.parse_request("force"), R.parse_request("force:now"), R.Inputs().force), (("force", None), None, False))


class TestForceDaemon(unittest.TestCase):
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
    self.sources: list = []
    self.env.tcp_connect = lambda host, port, source: self.sources.append(source) or T.TcpResult(True, "")
    self.runner = ArgvRunner()
    self.marks = A.DictMarkStore()
    A.write_allowed_networks(self.files.networks, ["home", "car"])
    A.write_known_hosts(self.files.known_hosts, TD.HOST_LINE)
    for path, text in ((self.files.key, "private\n"), (self.files.pub, TD.PUB_LINE + "\n")):
      with open(path, "w") as f:
        f.write(text)
    self.on_the_road()

  def done(self):
    shutil.rmtree(self.tmp, ignore_errors=True)
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = TD._CHUNK_DEFAULTS

  def on_the_road(self, home=False):
    self.env.net, self.env.current = ("wifi", "wlan0"), "car"
    self.env.car = (Router("car"), {"ssid": "car", "home": home, "t": self.clock.t})

  def segment(self, name=TD.SEG1, files=ALL):
    d = os.path.join(self.log_root, name)
    os.makedirs(d)
    t = self.clock.wall() - 100.0
    for fn in files:
      with open(os.path.join(d, fn), "wb") as f:
        f.write(b"x" * 1000)
      os.utime(os.path.join(d, fn), (t, t))
    return d

  def daemon(self):
    dm = D.LogArchiveDaemon(self.params, self.sm, self.runner, self.env, files=self.files, log_root=self.log_root,
                            source_root=self.tmp + "/", batch_list=os.path.join(self.tmp, "shm", "batch.txt"), marks=self.marks,
                            mono=self.clock.mono, wall=self.clock.wall, sleep=self.clock.sleep)
    dm.setup()
    self.tick(dm, 2)
    return dm

  def tick(self, dm, n=1, say=lambda: None):
    for _ in range(n):
      self.clock.t += 1.0
      say()
      dm.tick()

  def press(self, dm, n=1):
    self.params.d[D.REQUEST_KEY] = "force"
    self.tick(dm, n)
    return dm.request["ok"], dm.request["text"]

  def marked(self):
    return sorted(os.path.basename(p) for p in self.marks.marked)

  def state(self):
    return self.params.d[D.STATE_KEY]

  def test_it_sends_logs_and_low_res_on_every_network_and_never_hd(self):
    self.done()
    for what, net, ssid in (("the car's router on the road", ("wifi", "wlan0"), "car"), ("its own mobile data", ("cell4G", None), None),
                            ("a Wi-Fi that is not chosen", ("wifi", "wlan0"), "cafe"), ("a cable", ("ethernet", None), None)):
      self.setUp()
      try:
        self.segment()
        self.env.net, self.env.current = net, ssid
        dm = self.daemon()
        self.tick(dm, 30)
        self.assertEqual(self.runner.calls, [], what)                            # not without a press
        self.assertTrue(self.press(dm)[0], what)
        self.tick(dm, 30)
        self.assertEqual(self.marked(), LOW, what)
        self.assertFalse(any("BindInterface" in " ".join(argv) for argv in self.runner.argvs), what)
        self.assertEqual(set(self.sources), {"0.0.0.0"}, what)
        self.assertEqual((dm.request["ok"], dm.request["text"], self.state()["force"]), (True, "sent, HD waits for home", False), what)
        self.assertEqual((self.state()["pending"]["segments"], self.env.told[-1]), (1, None), what)         # the HD video is still said to wait
        calls = len(self.runner.calls)
        self.segment(TD.SEG2)
        self.tick(dm, 60)
        self.assertEqual(len(self.runner.calls), calls, what)                    # one press is one press
      finally:
        self.done()

  def test_hd_follows_by_itself_at_home(self):
    try:
      self.segment()
      dm = self.daemon()
      self.press(dm, 30)
      self.assertEqual(self.marked(), LOW)
      self.tick(dm, 40, lambda: self.on_the_road(home=True))
      self.assertEqual(self.marked(), ALL)
      self.assertIn("BindInterface=wlan0", " ".join(self.runner.argvs[-1]))
    finally:
      self.done()

  def test_pressed_at_home_everything_goes(self):
    try:
      self.segment()
      self.runner.probe_result = NO_SERVER
      dm = self.daemon()
      self.tick(dm, 12, lambda: self.on_the_road(home=True))
      self.runner.probe_result = TD._ok()
      self.press(dm)
      self.tick(dm, 60, lambda: self.on_the_road(home=True))
      self.assertEqual(self.marked(), ALL)
    finally:
      self.done()

  def test_with_only_hd_waiting_it_says_so_and_runs_nothing(self):
    try:
      d = self.segment()
      for name in LOW:
        self.marks.mark(os.path.join(d, name))
      dm = self.daemon()
      self.assertEqual(self.press(dm), (False, "HD waits for home"))
      self.tick(dm, 30)
      self.assertEqual((self.runner.calls, self.state()["force"]), ([], False))
    finally:
      self.done()

  def test_why_it_cannot_run(self):
    self.done()
    for arrange, text in ((lambda: self.params.d.__setitem__(D.ENABLED_KEY, False), "archive switch off"), (lambda: self.sm.drive(), "driving"),
                          (lambda: setattr(self.sm, "thermal", "overheated"), "device hot")):
      self.setUp()
      try:
        self.segment()
        self.sm.park()
        dm = self.daemon()
        arrange()
        self.tick(dm, 2)
        self.assertEqual(self.press(dm), (False, text))
        self.tick(dm, 20)
        self.assertEqual(self.runner.calls, [], text)
      finally:
        self.done()

  def test_no_server_it_keeps_trying_for_ten_minutes_and_then_gives_up(self):
    try:
      self.segment()
      self.runner.probe_result = NO_SERVER
      dm = self.daemon()
      self.press(dm)
      self.tick(dm, 300)
      self.assertEqual((self.state()["force"], ST.force_text(self.state(), self.clock.wall())), (True, "trying, press to stop"))
      tries = len(self.runner.calls)
      self.assertGreater(tries, 10)
      self.tick(dm, 320)
      self.assertEqual((dm.request["ok"], dm.request["text"], self.state()["force"]), (False, "gave up: no server", False))
      tries = len(self.runner.calls)
      self.runner.probe_result = TD._ok()
      self.tick(dm, 120)
      self.assertEqual((len(self.runner.calls), self.marked()), (tries, []))     # the server is back hours later: nothing by itself
    finally:
      self.done()

  def test_a_broken_connection_is_tried_again(self):
    try:
      self.segment()
      self.runner.transfers = [T.RunResult(255, "client_loop: send disconnect: Broken pipe", False, 3.0)]
      dm = self.daemon()
      self.press(dm)
      self.tick(dm, 90)
      self.assertEqual(self.marked(), LOW)
    finally:
      self.done()

  def test_a_server_that_refuses_is_not_asked_more_than_once_a_minute(self):
    try:
      self.segment()
      self.runner.probe_result = T.RunResult(255, "archive@server: Permission denied (publickey).", False, 1.0)
      dm = self.daemon()
      self.press(dm)
      self.tick(dm, 300)
      self.assertTrue(4 <= len(self.runner.calls) <= 6, self.runner.calls)
    finally:
      self.done()

  def test_transfers_that_come_to_nothing_end_it_too(self):
    """the server answers and every transfer fails: in the review it went on for hours"""
    try:
      self.segment()
      self.runner.transfers = [T.RunResult(255, "client_loop: send disconnect: Broken pipe", False, 2.0)] * 500
      dm = self.daemon()
      self.press(dm)
      self.tick(dm, 2400)
      self.assertEqual((self.state()["force"], dm.request["ok"]), (False, False))
      self.assertIn("gave up", dm.request["text"])
      self.assertLessEqual(self.runner.calls.count("transfer"), R.FORCE_FAILS)
      calls = len(self.runner.calls)
      self.tick(dm, 1200)
      self.assertEqual(len(self.runner.calls), calls)
    finally:
      self.done()

  def test_a_slow_transfer_that_moves_is_not_given_up(self):
    try:
      self.segment()
      seen = []

      def slow(should_stop):
        for n in range(1500):
          self.clock.t += 1.0
          if n % 60 == 0:
            dm.session.shown_bytes += 100
          if should_stop():
            return T.RunResult(-15, "", True, 1500.0)
        seen.append(dm._force_until is not None)
        return TD._ok()

      self.runner.transfers = [slow]
      dm = self.daemon()
      self.press(dm)
      self.tick(dm, 30)
      self.assertEqual((seen, self.marked()), ([True], LOW))
    finally:
      self.done()

  def test_the_state_says_at_once_that_it_is_over_or_on(self):
    try:
      self.segment()
      self.sm.park()
      self.runner.probe_result = NO_SERVER
      dm = self.daemon()
      self.tick(dm, 4)
      self.press(dm)
      self.assertIs(self.state()["force"], True)
      self.press(dm)
      self.assertEqual((self.state()["force"], ST.force_text(self.state(), self.clock.wall())), (False, "stopped"))
      self.sm.drive()
      self.tick(dm, 2)
      self.press(dm)
      self.assertEqual((self.state()["force"], ST.force_text(self.state(), self.clock.wall())), (False, "driving"))
    finally:
      self.done()

  def test_a_second_press_stops_it(self):
    self.done()
    for mid_transfer in (False, True):
      self.setUp()
      try:
        self.segment()
        answers = []

        def pressed(should_stop, answers=answers):
          self.params.d[D.REQUEST_KEY] = "force"
          for _ in range(3):
            self.clock.t += 1.0
            answers.append(should_stop())
          return T.RunResult(-15, "", True, 3.0)

        if mid_transfer:
          self.runner.transfers = [pressed]
        else:
          self.runner.probe_result = NO_SERVER
        dm = self.daemon()
        self.press(dm)
        if not mid_transfer:
          self.assertEqual(self.press(dm), (True, "stopped"))
        else:
          self.assertIn(True, answers)
        self.runner.probe_result = TD._ok()
        calls = len(self.runner.calls)
        self.tick(dm, 60)
        self.assertEqual((len(self.runner.calls), self.marked(), self.state()["force"], self.env.told[-1]), (calls, [], False, None))
      finally:
        self.done()

  def test_driving_off_ends_it_and_the_next_park_does_not_bring_it_back(self):
    try:
      self.segment()
      self.sm.park()

      def drive_off(should_stop):
        self.sm.drive()
        self.clock.t += 1.0
        self.assertTrue(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [drive_off]
      dm = self.daemon()
      self.tick(dm, 4)
      self.press(dm)
      self.tick(dm, 15)
      self.assertEqual((self.state()["force"], dm.request["text"]), (False, "driving"))
      self.sm.park()
      calls = len(self.runner.calls)
      self.tick(dm, 60)
      self.assertEqual((len(self.runner.calls), self.marked()), (calls, []))
    finally:
      self.done()

  def test_a_press_while_it_uploads_by_itself_changes_nothing(self):
    try:
      self.segment()
      seen = []

      def pressed(should_stop):
        self.params.d[D.REQUEST_KEY] = "force"
        self.clock.t += 1.0
        self.on_the_road(home=True)
        should_stop()
        seen.append((dict(self.params.d.get(D.STATE_KEY)), dm._force_until))
        return TD._ok()

      self.runner.transfers = [pressed]
      dm = self.daemon()
      self.tick(dm, 40, lambda: self.on_the_road(home=True))
      self.assertEqual((seen[0][0]["request"]["text"], seen[0][1], self.marked()), ("uploading already", None, ALL))
    finally:
      self.done()

  def test_the_router_program_hears_it_every_second_and_that_it_is_over(self):
    try:
      self.segment()
      self.runner.probe_result = NO_SERVER
      dm = self.daemon()
      self.assertEqual(self.env.told, [None])                                    # one left behind by an earlier run is taken away, once
      self.press(dm)
      self.tick(dm, 5)
      told = self.env.told[1:]
      self.assertTrue(len(told) >= 5 and None not in told and told == sorted(told))
      self.press(dm)
      self.assertIsNone(self.env.told[-1])
    finally:
      self.done()


class TestForceWords(unittest.TestCase):
  def test_the_button(self):
    base = {"v": R.STATE_VERSION, "ts": 100.0, "seq": 1, "phase": R.Phase.WAITING, "force": False, "request": None}
    self.assertEqual(ST.force_text(base, 100.0), "any network")
    self.assertEqual(ST.force_text({**base, "request": {"name": "force", "text": "gave up: no server"}}, 100.0), "gave up: no server")
    self.assertEqual(ST.force_text({**base, "request": {"name": "test", "text": "connected"}}, 100.0), "any network")
    self.assertEqual(ST.force_text({**base, "force": True}, 100.0), "trying, press to stop")
    self.assertEqual(ST.force_text({**base, "force": True, "phase": R.Phase.TRANSFERRING, "transfer": {"n": 3, "total": 14}}, 100.0), "3 of 14, press to stop")
    self.assertEqual(ST.force_text({**base, "force": True}, 1e6), ST.NOT_RUNNING)

  def test_the_page_has_it_and_only_writes_the_request(self):
    with open(os.path.join(OP, "sunnypilot", "log_archive", "page_mici.py"), encoding="utf-8") as f:
      page = f.read()
    self.assertEqual((page.count("ui_state.params.put(REQUEST_PARAM, rules.REQUEST_FORCE)"), page.count("      self._status,\n      self._force_btn,\n"),
                      page.count("    self._force_btn.poll()\n")), (1, 1, 1))
    button = page[page.index("class _ForceButton(BigButton):"):page.index("class LogArchivePage(NavScroller):")]
    self.assertIn("self.set_enabled(False)", button)                             # no second tap before the first was heard
    self.assertIn("TEST_TIMEOUT_S", button)                                      # and never stuck


class TestForcedFile(unittest.TestCase):
  def test_only_a_fresh_word_counts(self):
    folder = tempfile.mkdtemp()
    try:
      path = os.path.join(folder, "f")
      self.assertFalse(car_router.forced(5.0, path))
      car_router.write_forced(100.0, path)
      self.assertTrue(car_router.forced(101.0, path) and car_router.forced(100.0 + car_router.STATE_STALE_S, path))
      self.assertFalse(car_router.forced(101.0 + car_router.STATE_STALE_S, path) or car_router.forced(50.0, path))
      car_router.write_forced(None, path)
      car_router.write_forced(None, path)
      self.assertFalse(car_router.forced(100.0, path))
      for text in ("", "x", "nan"):
        with open(path, "w") as f:
          f.write(text)
        self.assertFalse(car_router.forced(100.0, path), text)
    finally:
      shutil.rmtree(folder, ignore_errors=True)


if __name__ == "__main__":
  unittest.main()
