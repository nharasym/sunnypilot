"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive-cell): "send over cellular", the one way the log archive ever uses a cellular connection.
- nothing goes over cellular by itself, tunnel or not;
- one press of the device page's button allows one session, only on cellular with the home tunnel up and everything else a
  session needs (set up, switched on, parked, not hot, logs to send);
- its connection is tied to the tunnel's interface; it stops when the tunnel is no longer up and does not resume by itself;
- HD video never goes over cellular.
Plain unittest, instance setUp only, temp dirs removed in each test's finally (the release gate runs no cleanups).
"""
import ast
import dataclasses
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

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
KNOWN = TD.HOST_LINE + "\n"


def parked_inputs(**kw) -> R.Inputs:
  """everything a session needs, on the bench (ignition off), with one segment waiting; the network is the test's"""
  base = {"now": 100.0, "enabled": True, "destination": TD.DEST, "allowed": ("home",), "key_present": True, "known_hosts": KNOWN,
          "binaries_ok": True, "device_fresh": True, "started": False, "ignition": False, "network": "cell4G", "ssid": None,
          "pending_segments": 1, "pending_bytes": 4000, "thermal": "ok"}
  base.update(kw)
  return R.Inputs(**base)


class TestRules(unittest.TestCase):
  def test_cellular_passes_the_network_rule_only_with_a_press_in_force_and_the_tunnel_up(self):
    self.assertEqual(R.network_blocker(parked_inputs()), R.Reason.NOT_WIFI_CELL)
    self.assertIsNone(R.network_blocker(parked_inputs(cell_ok=True)))
    for net in ("cell2G", "cell3G", "cell4G", "cell5G"):
      self.assertIsNone(R.network_blocker(parked_inputs(network=net, cell_ok=True)))
    self.assertFalse(R.Inputs().cell_ok)                                         # an unread input is "no"

  def test_the_press_changes_nothing_on_any_other_network(self):
    self.assertEqual(R.network_blocker(parked_inputs(network="wifi", ssid="cafe", cell_ok=True)), R.Reason.WIFI_NOT_CHOSEN)
    self.assertIsNone(R.network_blocker(parked_inputs(network="wifi", ssid="home", cell_ok=True)))
    self.assertEqual(R.network_blocker(parked_inputs(network="ethernet", cell_ok=True)), R.Reason.NOT_WIFI_WIRED)
    self.assertEqual(R.network_blocker(parked_inputs(network="none", cell_ok=True)), R.Reason.NOT_WIFI)
    self.assertEqual(R.network_blocker(parked_inputs(network=None, cell_ok=True)), R.Reason.NOT_WIFI)

  def test_a_session_that_starts_on_cellular_remembers_it(self):
    mem = R.on_probe(R.Memory(phase=R.Phase.PROBING), R.Code.OK, 100.0)
    d = R.decide(parked_inputs(cell_ok=True), mem)
    self.assertTrue(d.start)
    self.assertTrue(d.mem.session_cell)
    d = R.decide(parked_inputs(network="wifi", ssid="home"), mem)
    self.assertTrue(d.start)
    self.assertFalse(d.mem.session_cell)

  def running(self, cell=True):
    return R.Memory(phase=R.Phase.TRANSFERRING, session_started=False, session_cell=cell)

  def test_a_cellular_session_goes_on_only_on_cellular_with_the_tunnel_up(self):
    self.assertIsNone(R.stop_reason(parked_inputs(cell_ok=True), self.running()))
    self.assertEqual(R.stop_reason(parked_inputs(cell_ok=False), self.running()), R.Reason.TUNNEL_DOWN)
    self.assertEqual(R.stop_reason(parked_inputs(network="wifi", ssid="home", cell_ok=True), self.running()), R.Reason.NETWORK_LOST)
    self.assertEqual(R.stop_reason(parked_inputs(network="none", cell_ok=True), self.running()), R.Reason.NETWORK_LOST)

  def test_the_other_stops_apply_to_it_as_to_any_session(self):
    ok = {"cell_ok": True}
    self.assertEqual(R.stop_reason(parked_inputs(thermal="overheated", **ok), self.running()), R.Reason.DEVICE_HOT)
    self.assertEqual(R.stop_reason(parked_inputs(enabled=False, **ok), self.running()), R.Reason.SWITCH_OFF)
    self.assertEqual(R.stop_reason(parked_inputs(ignition=True, **ok), self.running()), R.Reason.CAR_STARTED)
    self.assertEqual(R.stop_reason(parked_inputs(started=True, **ok), self.running()), R.Reason.CAR_STARTED)
    self.assertEqual(R.stop_reason(parked_inputs(device_fresh=False, **ok), self.running()), R.Reason.NO_DATA)

  def test_a_wifi_session_never_carries_on_over_cellular(self):
    self.assertEqual(R.stop_reason(parked_inputs(cell_ok=True), self.running(cell=False)), R.Reason.NETWORK_LOST)

  def test_every_end_of_a_session_forgets_that_it_was_cellular(self):
    mem = self.running()
    self.assertFalse(R.on_done(mem, 1.0).session_cell)
    self.assertFalse(R.on_stopped(mem, R.Reason.CHECK_FAILED, 1.0).session_cell)
    self.assertFalse(R.on_failure(mem, R.Code.UNREACHABLE, 1.0).session_cell)
    self.assertFalse(R.decide(parked_inputs(cell_ok=False), mem).mem.session_cell)
    # ... and remembers that the one that just ended was, for the status text only, until the next session starts
    for ended in (R.on_done(mem, 1.0), R.on_stopped(mem, R.Reason.CHECK_FAILED, 1.0), R.on_failure(mem, R.Code.UNREACHABLE, 1.0),
                  R.decide(parked_inputs(cell_ok=False), mem).mem):
      self.assertTrue(ended.ended_cell)
      self.assertIs(R.build_state(ended, parked_inputs(), ts=1.0)["cell"], True)
      waiting = R.enter(ended, R.Phase.WAITING, 9.0, R.Reason.NOT_WIFI_CELL)
      self.assertIs(R.build_state(waiting, parked_inputs(), ts=1.0)["cell"], False)
    wifi = R.on_done(self.running(cell=False), 1.0)
    self.assertFalse(wifi.ended_cell)
    armed = R.on_probe(R.on_done(mem, 1.0), R.Code.OK, 20.0)
    self.assertFalse(R.decide(parked_inputs(now=30.0, network="wifi", ssid="home"), armed).mem.ended_cell)

  def test_what_a_press_is_answered_with_in_order(self):
    B = R.cell_request_blocker
    good = parked_inputs()
    self.assertIsNone(B(good, True))
    self.assertEqual(B(dataclasses.replace(good, enabled=False), True), (R.Reason.SWITCH_OFF, None))
    self.assertEqual(B(dataclasses.replace(good, destination=None), True), (R.Reason.NO_DESTINATION, None))
    self.assertEqual(B(dataclasses.replace(good, known_hosts=""), True)[0], R.Reason.NOT_TRUSTED)
    self.assertEqual(B(dataclasses.replace(good, thermal="overheated"), True), (R.Reason.DEVICE_HOT, None))
    driving = dataclasses.replace(good, started=True, ignition=True, car_fresh=True, car_valid=True, gear_park=False, standstill=False)
    self.assertEqual(B(driving, True), (R.Reason.DRIVING, None))
    self.assertEqual(B(dataclasses.replace(driving, standstill=True), True), (R.Reason.NOT_IN_PARK, None))
    self.assertEqual(B(dataclasses.replace(good, device_fresh=False, thermal=None), True), (R.Reason.STARTING, None))   # too early, not "hot"
    self.assertEqual(B(dataclasses.replace(good, network="wifi", ssid="home"), True), (R.Reason.ON_WIFI, None))
    self.assertEqual(B(dataclasses.replace(good, network="wifi", ssid="cafe"), True), (R.Reason.WIFI_NOT_CHOSEN, None))
    self.assertEqual(B(dataclasses.replace(good, network="ethernet"), True), (R.Reason.NOT_WIFI_WIRED, None))
    self.assertEqual(B(dataclasses.replace(good, network=None), True), (R.Reason.NOT_WIFI, None))
    self.assertEqual(B(good, False), (R.Reason.TUNNEL_DOWN, None))
    self.assertEqual(B(dataclasses.replace(good, pending_segments=0), True), (R.Reason.NOTHING_PENDING, None))
    # the first thing wrong is the one that is said
    self.assertEqual(B(dataclasses.replace(driving, enabled=False, thermal="overheated"), False), (R.Reason.SWITCH_OFF, None))
    self.assertEqual(B(dataclasses.replace(driving, pending_segments=0), False), (R.Reason.DRIVING, None))

  def test_the_request_and_the_time_a_press_is_good_for(self):
    self.assertEqual(R.parse_request("sync_cell"), ("sync_cell", None))
    self.assertEqual(R.parse_request(b" sync_cell\n"), ("sync_cell", None))
    self.assertIsNone(R.parse_request("sync_cell:now"))
    self.assertEqual((R.REQUEST_SYNC_CELL, R.CELL_GRANT_S), ("sync_cell", 120))

  def test_the_state_and_the_texts(self):
    inp = parked_inputs(cell_ok=True)
    self.assertIs(R.build_state(R.Memory(phase=R.Phase.TRANSFERRING, session_cell=True), inp, ts=1.0)["cell"], True)
    self.assertIs(R.build_state(R.Memory(phase=R.Phase.TRANSFERRING), inp, ts=1.0)["cell"], False)
    self.assertEqual(ST.reason_text(R.Reason.TUNNEL_DOWN), "home tunnel not up")
    self.assertEqual(ST.reason_text(R.Reason.ON_WIFI), "on Wi-Fi: goes by itself")
    self.assertEqual(ST.stopped_text(R.Reason.TUNNEL_DOWN, cell=True), "stopped: home tunnel down; press again for the rest")   # one press, one run
    state = {"transfer": {"total": 3, "bytes_total": 12_000_000}, "host": TD.HOST}
    self.assertEqual(ST.banner_text(state), f"archiving 3 segments, 12 MB to {TD.HOST}")
    self.assertEqual(ST.banner_text({**state, "cell": True}), f"archiving 3 segments, 12 MB to {TD.HOST} over cellular")
    # neither new reason can ever carry a network name in its detail
    self.assertIn(R.Reason.TUNNEL_DOWN, R._NO_DETAIL_REASONS)
    self.assertIn(R.Reason.ON_WIFI, R._NO_DETAIL_REASONS)


class ArgvRunner(TD.FakeRunner):
  """the daemon tests' runner, also keeping every argv"""
  def __init__(self):
    super().__init__()
    self.argvs: list[list[str]] = []

  def run(self, argv, should_stop=lambda: False, on_line=None):
    self.argvs.append(list(argv))
    return super().run(argv, should_stop, on_line)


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


class _Cell(_DaemonBase):
  def setUp(self):
    super().setUp()
    self.runner = ArgvRunner()
    self.sources: list[str] = []
    real = self.env.iface_ipv4

    def iface_ipv4(iface):
      self.sources.append(iface)
      return "10.77.0.2" if iface == tunnel_rules.IFACE else real(iface)

    self.env.iface_ipv4 = iface_ipv4

  def daemon(self):
    dm = super().daemon()
    self.tick(dm, 1)                       # the watcher has been running: it knows the car's state when a press arrives
    return dm

  def done(self):
    """the end of every test here (in its finally): the release gate runs no cleanups, so the temp dir goes and the chunk caps
    the daemon tests' setUp changed are put back by hand"""
    shutil.rmtree(self.tmp, ignore_errors=True)
    A.CHUNK_SEGMENTS, A.CHUNK_BYTES = TD._CHUNK_DEFAULTS

  def on_cell(self, tunnel=True):
    self.env.net = ("cell4G", None)
    self.tunnel(tunnel)

  def tunnel(self, up=True, age=0.0):
    self.params.d[D.TUNNEL_STATE_KEY] = {"state": tunnel_rules.CONNECTED if up else "no_service", "t": self.clock.t - age}

  def press(self, dm, ticks=1):
    self.params.d[D.REQUEST_KEY] = R.REQUEST_SYNC_CELL
    self.tick(dm, ticks)
    return dm.request

  def ready(self, **params):
    self.trusted()
    self.with_key()
    self.params.d.update(params)

  def bound_to(self):
    """the interface each rsync's ssh was tied to"""
    return [next(p for p in argv[argv.index("-e") + 1].split() if p.startswith("BindInterface=")).split("=", 1)[1] for argv in self.runner.argvs]


class TestPress(_Cell):
  def test_nothing_goes_over_cellular_by_itself_tunnel_or_not(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell(tunnel=True)
      dm = self.daemon()
      for _ in range(6):
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertEqual(self.runner.calls, [])
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.WAITING, R.Reason.NOT_WIFI_CELL))
      self.assertEqual(self.sources, [])                                         # the tunnel's address was not even asked for
    finally:
      self.done()

  def test_a_press_runs_one_session_tied_to_the_tunnel(self):
    try:
      self.ready()
      d = self.segment(TD.SEG1)
      self.on_cell()
      dm = self.daemon()
      self.tick(dm, 3)
      req = self.press(dm)
      self.assertEqual((req["name"], req["ok"], req["text"]), ("sync_cell", True, "sent over cellular"))   # the whole run fits in this tick
      # the same tick's rules pass checked the server through the tunnel and ran the session
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])
      self.assertEqual(self.bound_to(), ["wg0", "wg0", "wg0"])
      self.assertEqual(set(self.sources), {"wg0"})                               # the reachability check went out from the tunnel's address
      self.assertEqual(self.marks.marked, {os.path.join(d, "rlog.zst"), os.path.join(d, "qlog.zst")})
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      cells = [s["cell"] for s in self.params.states if s["phase"] == "transferring"]
      self.assertTrue(cells and all(cells))
      self.assertEqual((self.params.d[D.STATE_KEY]["phase"], self.params.d[D.STATE_KEY]["cell"]), ("done", True))   # what just ended
      self.tunnel(True)
      self.tick(dm, 10)
      self.assertIs(self.params.d[D.STATE_KEY]["cell"], False)                   # waiting again: nothing cellular about it
    finally:
      self.done()

  def test_one_press_is_one_session(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      dm = self.daemon()
      self.press(dm, 2)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])
      self.segment(TD.SEG2)                                                      # another segment finishes
      for _ in range(4):
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])        # it waits: for Wi-Fi, or for another press
      self.assertEqual(dm.mem.reason, R.Reason.NOT_WIFI_CELL)
      self.press(dm, 2)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"] * 2)
    finally:
      self.done()

  def test_what_a_press_is_answered_with_when_it_cannot_run(self):
    cases = [
      ("the home tunnel is down", lambda: self.on_cell(tunnel=False), "home tunnel not up"),
      ("the tunnel's state is old", lambda: (self.on_cell(), self.tunnel(True, age=tunnel_rules.STATE_STALE_S))[0], "home tunnel not up"),
      ("the tunnel's state is unreadable", lambda: (self.on_cell(), self.params.d.__setitem__(D.TUNNEL_STATE_KEY, "connected"))[0],
       "home tunnel not up"),
      ("on a chosen Wi-Fi", lambda: None, "on Wi-Fi: goes by itself"),
      ("the archive is switched off", lambda: (self.on_cell(), self.params.d.__setitem__(D.ENABLED_KEY, False))[0], "archive switch off"),
      ("driving", lambda: (self.on_cell(), self.sm.park(), self.sm.drive())[0], "driving"),
      ("the device is hot", lambda: (self.on_cell(), setattr(self.sm, "thermal", "overheated"))[0], "device hot"),
    ]
    self.done()                                                                  # the dir of the runner's own setUp: each case makes its own
    for what, arrange, answer in cases:
      try:
        self.setUp()
        self.ready()
        self.segment(TD.SEG1)
        dm = self.daemon()
        arrange()
        self.runner.calls.clear()
        self.tick(dm, 2)
        req = self.press(dm)
        self.assertEqual((req["ok"], req["text"]), (False, answer), what)
        self.tunnel(up=(what != "the home tunnel is down"))
        self.tick(dm, 12)
        if what != "on a chosen Wi-Fi":
          self.assertEqual(self.runner.calls, [], what)                          # and nothing ran
      finally:
        self.done()

  def test_with_nothing_to_send(self):
    try:
      self.ready()
      self.on_cell()
      dm = self.daemon()
      req = self.press(dm)
      self.assertEqual((req["ok"], req["text"]), (False, "nothing to archive"))
    finally:
      self.done()

  def test_a_press_while_a_session_runs_is_told_so(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      seen = []

      def pressed_mid_transfer(should_stop):
        self.params.d[D.REQUEST_KEY] = R.REQUEST_SYNC_CELL
        self.clock.t += 1.0
        should_stop()
        seen.append(dict(dm.request))
        return TD._ok()

      self.runner.transfers = [pressed_mid_transfer]
      dm = self.daemon()                                                         # on the chosen Wi-Fi: a normal session
      self.tick(dm, 10)
      self.assertEqual([(r["name"], r["ok"], r["text"]) for r in seen], [("sync_cell", True, "archiving now")])
      self.assertIsNone(dm._cell_until)
    finally:
      self.done()

  def test_a_press_is_good_for_two_minutes_only(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      self.runner.probe_result = T.RunResult(255, f"ssh: connect to host {TD.HOST} port 22: Connection timed out", False, 5.0)
      dm = self.daemon()
      self.press(dm)
      self.assertIsNotNone(dm._cell_until)                                       # taken, and in force
      for _ in range(13):                                                        # the server does not answer for 130 s
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertNotIn("transfer", self.runner.calls)
      probes = len(self.runner.calls)
      self.assertGreaterEqual(probes, 2)                                         # it kept trying while the press was in force
      req = self.params.d[D.STATE_KEY]["request"]                                # ... and the button is told, on the same request
      self.assertEqual((req["name"], req["seq"], req["ok"], req["text"]), ("sync_cell", 1, False, "can't reach server"))
      self.runner.probe_result = TD._ok()                                        # the server is back, the press is over
      for _ in range(3):
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertEqual(len(self.runner.calls), probes)
      self.assertEqual(dm.mem.reason, R.Reason.NOT_WIFI_CELL)
      self.assertEqual(self.params.d[D.STATE_KEY]["request"]["text"], "can't reach server")   # and that is what stays on the button
    finally:
      self.done()

  def test_a_failed_press_is_told_at_once_and_a_later_try_that_works_says_so(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      self.runner.probe_result = T.RunResult(255, f"ssh: connect to host {TD.HOST} port 22: Connection timed out", False, 5.0)
      dm = self.daemon()
      self.press(dm)
      req = self.params.d[D.STATE_KEY]["request"]
      self.assertEqual((req["ok"], req["text"]), (False, "can't reach server"))
      self.runner.probe_result = TD._ok()
      self.tunnel(True)
      self.tick(dm, 10)
      self.assertIn("transfer", self.runner.calls)
      again = self.params.d[D.STATE_KEY]["request"]
      self.assertEqual((again["seq"], again["ok"], again["text"]), (req["seq"], True, "sent over cellular"))
    finally:
      self.done()

  def test_each_other_way_a_press_ends_is_told_too(self):
    timed_out = T.RunResult(255, f"ssh: connect to host {TD.HOST} port 22: Connection timed out", False, 5.0)
    denied = T.RunResult(255, "archive@server: Permission denied (publickey).", False, 1.0)
    for result, change, text in ((timed_out, lambda: self.tunnel(False), "home tunnel down"),
                                 (timed_out, lambda: setattr(self.env, "net", ("wifi", "wlan0")), "on Wi-Fi: goes by itself"),
                                 (denied, lambda: self.tunnel(True), "key not accepted on server")):
      try:
        self.ready()
        self.segment(TD.SEG1)
        self.on_cell()
        self.runner.probe_result = result
        dm = self.daemon()
        self.press(dm)
        change()
        self.tick(dm, 10)
        req = self.params.d[D.STATE_KEY]["request"]
        self.assertEqual((req["ok"], req["text"]), (False, text))
      finally:
        self.done()
      self.setUp()
    self.done()

  def test_the_button_counts_while_it_sends_and_ends_on_sent(self):
    try:
      self.ready()
      for name in (TD.SEG1, TD.SEG2):
        self.segment(name)
      self.on_cell()
      dm = self.daemon()
      self.press(dm)
      shown = []
      for s in self.params.states:
        if s.get("request"):
          text = ST.cell_button_text(s, s["ts"])
          if not shown or shown[-1] != text:
            shown.append(text)
      self.assertEqual(shown, ["sending over cellular", "sending 1 of 2", "sending 2 of 2", "sent over cellular"])
      sending = next(s for s in self.params.states if s["phase"] == "transferring")
      self.assertEqual(ST.cell_button_text({**sending, "cell": False}, sending["ts"]), "sending over cellular")   # a Wi-Fi run is not its count
      self.assertEqual(ST.cell_button_text(sending, sending["ts"] + 3600), ST.NOT_RUNNING)
    finally:
      self.done()

  def test_a_newer_request_is_never_overwritten(self):
    try:
      dm = self.daemon()
      dm.request = {"seq": 9, "name": "test", "ok": True, "text": "connected"}
      dm._answer_press(False, "can't reach server")
      self.assertEqual(dm.request, {"seq": 9, "name": "test", "ok": True, "text": "connected"})
    finally:
      self.done()

  def test_a_press_before_the_cars_state_was_ever_read_is_told_to_wait(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      dm = _DaemonBase.daemon(self)                                                 # the very first tick of the watcher
      req = self.press(dm)
      self.assertEqual((req["ok"], req["text"]), (False, "starting"))
    finally:
      self.done()

  def test_on_a_wifi_that_is_not_chosen_it_says_that(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.env.current = "cafe"
      dm = self.daemon()
      req = self.press(dm)
      self.assertEqual((req["ok"], req["text"]), (False, "not on a chosen Wi-Fi"))
    finally:
      self.done()

  def test_a_press_ends_when_what_it_needs_no_longer_holds(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      self.sm.park()
      dm = self.daemon()
      self.tick(dm, 4)
      self.sm.drive()                                                            # the shift to Drive lands in the same second as the press
      req = self.press(dm)
      self.assertEqual((req["ok"], req["text"]), (False, "driving"))             # let through from the second before ...
      self.assertIsNone(dm._cell_until)                                          # ... and ended by the same tick's rules pass
      self.assertEqual(self.runner.calls, [])
      self.sm.park()                                                             # parked again a moment later, well inside two minutes
      for _ in range(3):
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertEqual(self.runner.calls, [])                                    # nothing runs without a new press
    finally:
      self.done()

  def test_a_refused_press_also_ends_an_older_one(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      self.runner.probe_result = T.RunResult(255, f"ssh: connect to host {TD.HOST} port 22: Connection timed out", False, 5.0)
      dm = self.daemon()
      req = self.press(dm)
      self.assertEqual((req["ok"], req["text"]), (False, "can't reach server"))  # in force, the server not answering
      self.assertIsNotNone(dm._cell_until)
      self.sm.thermal = "overheated"
      self.tick(dm, 1)
      self.assertFalse(self.press(dm)["ok"])                                     # a second press, refused
      self.assertIsNone(dm._cell_until)
      self.sm.thermal = "ok"
      self.runner.probe_result = TD._ok()
      probes = len(self.runner.calls)
      for _ in range(3):
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertEqual(len(self.runner.calls), probes)
    finally:
      self.done()

  def test_a_press_does_not_open_the_test_button_on_cellular(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      self.runner.probe_result = T.RunResult(255, "Permission denied (publickey).", False, 1.0)   # the press is in force, no session starts
      dm = self.daemon()
      self.press(dm)
      self.assertIsNotNone(dm._cell_until)                                       # taken, and in force
      self.assertIsNotNone(dm._cell_until)
      calls, keyscans = len(self.runner.calls), self.env.keyscans
      self.params.d[D.REQUEST_KEY] = R.REQUEST_TEST
      self.tick(dm, 1)
      self.assertEqual((dm.request["name"], dm.request["ok"], dm.request["text"]), ("test", False, "not on Wi-Fi (cellular)"))
      self.assertEqual((len(self.runner.calls), self.env.keyscans), (calls, keyscans))
    finally:
      self.done()

  def test_the_test_button_still_refuses_on_cellular(self):
    try:
      self.ready()
      self.on_cell()
      dm = self.daemon()
      self.params.d[D.REQUEST_KEY] = R.REQUEST_TEST
      self.tick(dm, 1)
      self.assertEqual((dm.request["ok"], dm.request["text"]), (False, "not on Wi-Fi (cellular)"))
      self.assertEqual(self.runner.calls, [])
    finally:
      self.done()


class TestRun(_Cell):
  def test_the_tunnel_going_down_stops_it_within_a_tick_and_it_does_not_resume(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      answers = []

      def tunnel_drops(should_stop):
        self.tunnel(False)
        self.clock.t += 1.0
        answers.append(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [tunnel_drops]
      dm = self.daemon()
      self.press(dm, 2)
      self.assertEqual(answers, [True])
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.TUNNEL_DOWN))
      req = self.params.d[D.STATE_KEY]["request"]
      self.assertEqual((req["ok"], req["text"]), (False, "home tunnel down"))    # the button no longer says it is sending
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(self.runner.calls, ["probe", "transfer"])
      for _ in range(3):                                                         # the tunnel comes back: nothing starts without a press
        self.tunnel(True)
        self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer"])
    finally:
      self.done()

  def test_a_first_check_that_takes_seconds_is_not_stopped_while_the_tunnel_is_up(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      answers = []
      dm = self.daemon()
      real_run = self.runner.run

      def run(argv, should_stop=lambda: False, on_line=None):
        if "--ignore-times" in argv and not answers:
          for _ in range(3):                                                     # the check takes three seconds, as on a real link
            self.clock.t += 1.0
            self.tunnel(True)
            answers.append(should_stop())
        return real_run(argv, should_stop, on_line)

      self.runner.run = run
      self.press(dm)
      self.assertEqual(answers, [False, False, False])
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])
      self.assertEqual(self.bound_to(), ["wg0", "wg0", "wg0"])
    finally:
      self.done()

  def test_a_stopped_cellular_run_does_not_say_it_resumes(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.segment(TD.SEG2)
      self.on_cell()
      self.sm.park()

      def drive_off(should_stop):
        self.sm.drive()
        self.clock.t += 1.0
        should_stop()
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [drive_off]
      dm = self.daemon()
      self.tick(dm, 4)
      self.press(dm)
      state = self.params.d[D.STATE_KEY]
      self.assertEqual((state["phase"], state["reason"], state["cell"]), ("stopped", R.Reason.CAR_MOVING, True))
      self.assertEqual(ST.status_line(state), "stopped: car moving, 0 of 2 done; press again for the rest")
      self.assertEqual(ST.stopped_text(R.Reason.CAR_MOVING, state["transfer"]), "stopped: car moving, 0 of 2 done; resumes when parked")
      self.assertEqual(ST.stopped_text(R.Reason.TUNNEL_DOWN, None, True), "stopped: home tunnel down; press again for the rest")
    finally:
      self.done()

  def test_the_tunnel_going_down_during_the_first_check_stops_that_too(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      answers = []
      dm = self.daemon()
      real_run = self.runner.run

      def run(argv, should_stop=lambda: False, on_line=None):
        if "--ignore-times" in argv and not answers:
          self.tunnel(False)
          self.clock.t += 1.0
          answers.append(should_stop())
          self.runner.calls.append("probe")
          return T.RunResult(-15, "", True, 1.0)
        return real_run(argv, should_stop, on_line)

      self.runner.run = run
      self.press(dm, 2)
      self.assertEqual(answers, [True])
      self.assertNotIn("transfer", self.runner.calls)
    finally:
      self.done()

  def test_driving_off_stops_it_like_any_session(self):
    try:
      self.ready()
      self.segment(TD.SEG1)
      self.on_cell()
      self.sm.park()

      def drive_off(should_stop):
        self.sm.drive()
        self.clock.t += 1.0
        should_stop()
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [drive_off]
      dm = self.daemon()
      self.tick(dm, 4)
      self.press(dm, 2)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.CAR_MOVING))
    finally:
      self.done()

  def hd_segment(self, name):
    d = self.segment(name)
    t = self.clock.wall() - 100.0
    for fn in ("fcamera.hevc", "ecamera.hevc"):
      p = os.path.join(d, fn)
      with open(p, "wb") as f:
        f.write(b"v" * 50_000)
      os.utime(p, (t, t))
    return d

  def sent_lists(self):
    sent = []
    batch_list = os.path.join(self.tmp, "shm", "batch.txt")

    def one(should_stop):
      with open(batch_list) as f:
        sent.append([ln.split("/./", 1)[1] for ln in f.read().splitlines() if "archive_index" not in ln])
      return TD._ok()

    self.runner.transfers = [one] * 20
    return sent

  def test_hd_video_never_goes_over_cellular(self):
    try:
      self.ready(**{D.VIDEO_KEY: True, D.DELETE_KEY: True})
      d = self.hd_segment(TD.SEG1)
      self.on_cell()
      sent = self.sent_lists()
      dm = self.daemon()
      self.press(dm, 2)
      self.assertEqual(sent, [[f"{TD.SEG1}/rlog.zst", f"{TD.SEG1}/qlog.zst"]])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertTrue(os.path.isdir(d))                                          # kept: its video has not gone anywhere yet
      state = self.params.d[D.STATE_KEY]
      self.assertEqual(state["last"]["segments"], 1)
      # the video still waits, and is said to
      self.assertEqual((state["phase"], state["pending"]["segments"], state["pending"]["bytes"]), ("done", 1, 100_000))
      self.env.net = ("wifi", "wlan0")                                           # home: the video goes by itself
      self.params.d[D.TUNNEL_STATE_KEY] = {"state": tunnel_rules.LOCAL, "t": self.clock.t}   # a Wi-Fi the home tunnel trusts
      self.tick(dm, 20)
      self.assertEqual(sent[1:], [[f"{TD.SEG1}/fcamera.hevc", f"{TD.SEG1}/ecamera.hevc"]])
      self.assertEqual(self.bound_to()[-1], "wlan0")
      self.assertFalse(os.path.exists(d))
    finally:
      self.done()

  def test_a_session_that_began_on_cellular_never_takes_video_whatever_the_network_flag_says(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      dm = self.daemon()
      log = A.Batch(name=TD.SEG1, route="r", seg=1, files=(), sizes=(("rlog.zst", 10),), dir_mtime=0.0)
      video = dataclasses.replace(log, sizes=(("fcamera.hevc", 10),), kind=A.KIND_VIDEO)
      dm._pending = [log, video]
      self.assertEqual(dm._sendable(), [log, video])                             # Wi-Fi: everything
      dm._net["cell_ok"] = True
      self.assertEqual(dm._sendable(), [log])
      dm._net["cell_ok"] = False                                                 # the flag flickers (the tunnel, a missed read) ...
      dm.mem = dataclasses.replace(dm.mem, session_cell=True)                    # ... inside a session that began on cellular
      self.assertEqual(dm._sendable(), [log])
    finally:
      self.done()

  def test_with_only_hd_video_waiting_a_press_says_so_and_runs_nothing(self):
    try:
      self.ready(**{D.VIDEO_KEY: True})
      d = self.hd_segment(TD.SEG1)
      for n in ("rlog.zst", "qlog.zst"):
        self.marks.mark(os.path.join(d, n))
      self.on_cell()
      dm = self.daemon()
      req = self.press(dm)
      self.assertEqual((req["ok"], req["text"]), (False, "HD video waits for Wi-Fi"))
      self.tick(dm, 12)
      self.assertEqual(self.runner.calls, [])
    finally:
      self.done()


class TestWiring(unittest.TestCase):
  def read(self, *parts):
    with open(os.path.join(OP, *parts)) as f:
      return f.read()

  def daemon_methods(self):
    tree = ast.parse(self.read("sunnypilot", "log_archive", "log_archived.py"))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "LogArchiveDaemon")
    return {n.name: ast.unparse(n) for n in cls.body if isinstance(n, ast.FunctionDef)}

  def test_the_tunnels_state_is_read_in_one_place_and_only_connected_counts(self):
    body = self.daemon_methods()
    src = self.read("sunnypilot", "log_archive", "log_archived.py")
    self.assertEqual(src.count("self.params.get(TUNNEL_STATE_KEY)"), 1)
    self.assertIn("self.params.get(TUNNEL_STATE_KEY)", body["_tunnel_state"])
    self.assertIn("< tunnel_rules.STATE_STALE_S", body["_tunnel_state"])
    self.assertIn("return self._tunnel_state() == tunnel_rules.CONNECTED", body["_tunnel_up"])
    self.assertEqual((D.TUNNEL_STATE_KEY, tunnel_rules.IFACE, tunnel_rules.CONNECTED), ("HomeTunnelState", "wg0", "connected"))

  def test_the_press_is_set_in_one_place_and_cleared_when_any_session_ends(self):
    body = self.daemon_methods()
    src = self.read("sunnypilot", "log_archive", "log_archived.py")
    self.assertEqual(src.count("self._cell_until = self.mono() + rules.CELL_GRANT_S"), 1)
    self.assertIn("self._cell_until = self.mono() + rules.CELL_GRANT_S", body["_sync_cell"])
    finally_part = body["_run_session"].split("finally:", 1)[1]
    self.assertIn("self._cell_until = None", finally_part)
    self.assertTrue(body["_sync_cell"].split('"""', 2)[2].lstrip().startswith("self._cell_until = None"))

  def test_the_tunnels_interface_is_used_only_on_cellular_with_a_press_or_on_a_wifi_away(self):
    body = self.daemon_methods()["_read_network"]
    self.assertIn("if rules.is_cell(network) and (self._cell_press_live() or self.mem.session_cell):", body)
    self.assertIn("cell_ok = self._tunnel_up()", body)
    self.assertRegex(body, r"if cell_ok:\n\s+self\._iface = tunnel_rules\.IFACE")
    self.assertEqual(self.read("sunnypilot", "log_archive", "log_archived.py").count("tunnel_rules.IFACE"), 2)
    # HL-FEAT(log-archive-away): the other place, on a Wi-Fi the home tunnel does not trust
    self.assertIn("tunnel = self._tunnel_state() if network == rules.NET_WIFI else None", body)
    self.assertRegex(body, r"if self\._net\['away'\]:\n\s+self\._iface = tunnel_rules\.IFACE")

  def test_the_device_page_has_the_button_and_it_only_writes_the_request(self):
    page = self.read("sunnypilot", "log_archive", "page_mici.py")
    self.assertEqual(page.count('super().__init__("send over cellular", "needs the home tunnel",'), 1)
    self.assertEqual(page.count("ui_state.params.put(REQUEST_PARAM, rules.REQUEST_SYNC_CELL)"), 1)
    self.assertIn("self._test_btn,\n      self._cell_btn,\n", page)
    self.assertIn("self._cell_btn.poll()", page)
    cls = next(n for n in ast.parse(page).body if isinstance(n, ast.ClassDef) and n.name == "_CellButton")
    self.assertIn("req.get('seq') == self._answered_seq", ast.unparse(cls))      # it follows its own press to the end
    self.assertNotIn("HomeTunnel", ast.unparse(cls))                             # the watcher decides; the page reads nothing of the tunnel

  def test_nothing_about_it_is_a_setting(self):
    self.assertNotIn("sync_cell", self.read("common", "params_keys.h"))
    self.assertNotIn("Cell", "".join(ln for ln in self.read("common", "params_keys.h").splitlines() if "LogArchive" in ln))
    yaml_src = self.read("sunnypilot", "sunnylink", "settings_ui_src", "pages", "device.yaml")
    self.assertNotIn("sync_cell", yaml_src)                                      # not reachable from the web page: a press on the device only


if __name__ == "__main__":
  unittest.main()
