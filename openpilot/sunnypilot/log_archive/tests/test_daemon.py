"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): tests of the watcher loop (log_archived.LogArchiveDaemon) with fakes for Params, SubMaster, the rsync
runner and the device environment: a whole bench session, a drive-off stopping the child within one tick, the 3 s Park wait
starting the rules pass at once, requests consumed within one tick (test, first contact, trust), status writes on every phase
change, the failure / back-off and vanished paths, the stop check's own exception, keygen at the first start, no SSID in the
state, the child killed on KeyboardInterrupt, and delete after archiving (r91: the completed batch's segment, the backlog
sweep and its bounds, switch off = unchanged, failures). Plain unittest, instance setUp only, temp dirs removed in each test's finally;
no cereal, no Params, no raylib.
"""
import base64
import json
import os
import shutil
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import log_archived as D
from openpilot.sunnypilot.log_archive import rules as R
from openpilot.sunnypilot.log_archive import transport as T

HOST = "192.0.2.50"
DEST = f"archive@{HOST}:/inbox"
HOST_LINE = f"{HOST} ssh-ed25519 " + base64.b64encode(b"\x00\x00\x00\x0bssh-ed25519" + b"h" * 36).decode()
PUB_LINE = "ssh-ed25519 " + base64.b64encode(b"\x00\x00\x00\x0bssh-ed25519" + b"k" * 36).decode() + " hihy-archive-0123456789abcdef"
SEG1 = "000001a7--abcdef0123--3"
SEG2 = "000001a7--abcdef0123--4"
WALL0 = 1_765_600_000.0


class FakeParams:
  """dict-backed, the real Params signatures (sunnypilot/device_lock/tests/_params_stub.py), with a log of state writes"""
  def __init__(self, d=None):
    self.d = dict(d or {})
    self.states: list[dict] = []

  def get(self, key, block=False, return_default=False):
    return self.d.get(key)

  def get_bool(self, key, block=False):
    return bool(self.d.get(key, False))

  def put(self, key, dat, block=False):
    if key == D.STATE_KEY:
      self.states.append(json.loads(json.dumps(dat)))   # what Params stores is JSON
    self.d[key] = dat

  def put_bool(self, key, val, block=False):
    self.d[key] = bool(val)

  def remove(self, key):
    self.d.pop(key, None)


class Clock:
  def __init__(self):
    self.t = 1000.0

  def mono(self):
    return self.t

  def wall(self):
    return WALL0 + self.t

  def sleep(self, s):
    self.t += s


class FakeSM:
  """SubMaster's surface: update(), updated / alive / valid / recv_time, [service]. `car` None = carState not published."""
  def __init__(self, clock):
    self.clock = clock
    self.started = False
    self.ignition = False
    self.thermal = "ok"
    self.car = None            # dict(gear=..., standstill=...) while onroad
    self.raise_on_update = False
    self.updated = {}
    self.alive = {}
    self.valid = {}
    self.recv_time = {"carState": 0.0}
    self.data = {}

  def update(self, timeout=100):
    if self.raise_on_update:
      raise RuntimeError("sm broke")
    car_up = self.car is not None
    self.updated = {"deviceState": True, "pandaStates": True, "carState": car_up}
    self.alive = {"deviceState": True, "pandaStates": True, "carState": car_up}
    self.valid = {"deviceState": True, "pandaStates": True, "carState": car_up}
    if car_up:
      self.recv_time["carState"] = self.clock.t
    self.data = {
      "deviceState": SimpleNamespace(started=self.started, thermalStatus=self.thermal),
      "pandaStates": [SimpleNamespace(ignitionLine=self.ignition, ignitionCan=False, pandaType="tres")],
      "carState": SimpleNamespace(gearShifter=(self.car or {}).get("gear", "unknown"), standstill=(self.car or {}).get("standstill", False)),
    }

  def __getitem__(self, s):
    return self.data[s]

  def drive(self):
    self.car = {"gear": "drive", "standstill": False}

  def park(self):
    self.started, self.ignition = True, True
    self.car = {"gear": "park", "standstill": True}


class FakeEnv:
  def __init__(self, files):
    self.files = files
    self.net = ("wifi", "wlan0")
    self.current = "home"
    self.car = (None, None)              # HL-FEAT(archive-road): the owner's file about the car's router, and what car_routerd last said
    self.told: list[float | None] = []   # HL-FEAT(force-upload)
    self.keyscan_line = HOST_LINE
    self.tcp_ok = True
    self.keygens: list[tuple] = []
    self.keyscans = 0

  def network(self):
    return self.net

  def ssid(self):
    return self.current

  def car_router(self):
    return self.car

  def tell_forced(self, now):
    self.told.append(now)

  def iface_ipv4(self, iface):
    return "192.0.2.31"

  def saved_ssids(self):
    return ["home", "phone"]

  def which(self):
    return {n: f"/usr/bin/{n}" for n in T.BINARIES}

  def keygen(self, key_path, comment, keygen_bin):
    self.keygens.append((key_path, comment, keygen_bin))
    with open(key_path, "w") as f:
      f.write("private\n")
    with open(key_path + ".pub", "w") as f:
      f.write(PUB_LINE + "\n")
    return PUB_LINE

  def keyscan(self, host, port, keyscan_bin):
    self.keyscans += 1
    return self.keyscan_line

  def tcp_connect(self, host, port, source_ip):
    return T.TcpResult(True, "") if self.tcp_ok else T.TcpResult(False, "Connection refused")

  def release(self):
    return "r82"


def _ok():
  return T.RunResult(0, "", False, 0.2)


class FakeRunner:
  """Records argv kinds ('probe' = the index push with --ignore-times, 'transfer' = --files-from); `transfers` queues the
  per-batch results (a RunResult or a callable(should_stop) -> RunResult); probes return `probe_result`."""
  def __init__(self):
    self.calls: list[str] = []
    self.transfers: list = []
    self.probe_result = _ok()
    self.aborts = 0
    self.on_line = None

  def run(self, argv, should_stop=lambda: False, on_line=None):
    kind = "probe" if "--ignore-times" in argv else "transfer"
    self.calls.append(kind)
    self.on_line = on_line   # the queued callables feed rsync's per-file lines through it
    if kind == "probe":
      return self.probe_result
    r = self.transfers.pop(0) if self.transfers else _ok()
    return r(should_stop) if callable(r) else r

  def abort(self):
    self.aborts += 1


_CHUNK_DEFAULTS = (A.CHUNK_SEGMENTS, A.CHUNK_BYTES)   # as imported: the real caps


class _Base(unittest.TestCase):
  CHUNK = 1   # the per-segment tests below queue one rsync result per segment = a chunk of one; TestChunks sets the real size

  def setUp(self):
    # The release gate runs `cls(); setUp()` and never the cleanups, so a test that changed a chunk cap would leak it into the next
    # one: every setUp sets BOTH caps absolutely (the real byte cap, this class's segment count); the cleanups cover unittest / pytest.
    self.addCleanup(setattr, A, "CHUNK_SEGMENTS", _CHUNK_DEFAULTS[0])
    self.addCleanup(setattr, A, "CHUNK_BYTES", _CHUNK_DEFAULTS[1])
    A.CHUNK_SEGMENTS = self.CHUNK
    A.CHUNK_BYTES = _CHUNK_DEFAULTS[1]
    self.tmp = tempfile.mkdtemp()
    self.clock = Clock()
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    os.makedirs(self.log_root)
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    self.files.ensure_dir()
    self.params = FakeParams({D.ENABLED_KEY: True, D.QCAMERA_KEY: True, D.DESTINATION_KEY: DEST, "DongleId": "0123456789abcdef",
                              "GitCommit": "dd139d2198aa"})
    self.sm = FakeSM(self.clock)
    self.env = FakeEnv(self.files)
    self.runner = FakeRunner()
    self.marks = A.DictMarkStore()
    A.write_allowed_networks(self.files.networks, ["home"])

  def trusted(self):
    A.write_known_hosts(self.files.known_hosts, HOST_LINE)

  def with_key(self):
    with open(self.files.key, "w") as f:
      f.write("private\n")
    with open(self.files.pub, "w") as f:
      f.write(PUB_LINE + "\n")

  def segment(self, name, age=100.0):
    d = os.path.join(self.log_root, name)
    os.makedirs(d)
    t = self.clock.wall() - age
    for fn, size in (("rlog.zst", 3000), ("qlog.zst", 1000)):
      p = os.path.join(d, fn)
      with open(p, "wb") as f:
        f.write(b"x" * size)
      os.utime(p, (t, t))
    os.utime(d, (t, t))   # the folder's own time goes into the index line: the fake clock's, not the second the test ran in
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


class TestSession(_Base):
  def test_bench_session_archives_marks_and_pushes_the_index(self):
    try:
      self.trusted()
      self.with_key()
      d = self.segment(SEG1)
      dm = self.daemon()
      self.tick(dm, 10)                                  # the 10th tick is the first rules pass
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])   # probe, one rsync, the final index-only push
      self.assertEqual(self.marks.marked, {os.path.join(d, "rlog.zst"), os.path.join(d, "qlog.zst")})
      self.assertEqual([(ln["route"], ln["seg"]) for ln in self.index_lines()], [("000001a7--abcdef0123", 3)])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      state = self.params.d[D.STATE_KEY]
      self.assertEqual((state["phase"], state["last"]["segments"], state["last"]["bytes"]), ("done", 1, 4000))
      self.assertEqual(self.params.d[D.STATS_KEY]["segments"], 1)
      self.assertEqual(self.index_lines()[0]["commit"], "dd139d21")
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_status_is_written_on_every_phase_change(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      self.segment(SEG2)
      dm = self.daemon()
      self.tick(dm, 10)
      phases = [s["phase"] for s in self.params.states]
      for phase in ("probing", "transferring", "done"):
        self.assertIn(phase, phases)
      seqs = [s["seq"] for s in self.params.states]
      self.assertEqual(seqs, sorted(seqs))
      self.assertEqual(set(range(1, dm.mem.seq + 1)) - set(seqs), set())   # no phase change was skipped
      ns = [s["transfer"]["n"] for s in self.params.states if s["phase"] == "transferring"]
      self.assertIn(1, ns)
      self.assertIn(2, ns)                               # a write per batch
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_one_state_write_per_completed_batch(self):
    # reviewA F7 / plan 2.4.10: the session's first write (phase change) plus one per completed batch, no forced pre-batch write
    try:
      self.trusted()
      self.with_key()
      for name in (SEG1, SEG2, "000001a7--abcdef0123--5"):
        self.segment(name)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      ns = [s["transfer"]["n"] for s in self.params.states if s["phase"] == R.Phase.TRANSFERRING]
      self.assertEqual(ns, [1, 2, 3, 4])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_written_states_read_right_on_the_page_and_pill(self):
    # integrate: the first write says starting (not a bare off), the pending count follows the pruned queue, the pill never
    # shows n past total (n = total + 1 between the last batch and done)
    from openpilot.sunnypilot.log_archive import status_text as ST
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      self.segment(SEG2)
      dm = self.daemon()
      self.tick(dm, 10)
      first = self.params.states[0]
      self.assertEqual((first["phase"], first["reason"]), (R.Phase.WAITING, R.Reason.STARTING))
      self.assertEqual(self.params.states[-1]["phase"], R.Phase.DONE)
      self.assertEqual(self.params.states[-1]["pending"]["segments"], 0)
      for st in self.params.states:
        pill = ST.pill_text(st, st["ts"])
        if st["phase"] == R.Phase.TRANSFERRING:
          n, total = (int(x) for x in pill.split()[1].split("/"))
          self.assertLessEqual(n, total, pill)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_drive_off_stops_the_child_within_one_tick(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      self.sm.park()
      answers = []

      def drive_off(should_stop):
        self.sm.drive()
        answers.append(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [drive_off]
      dm = self.daemon()
      self.tick(dm, 3)                                   # three park ticks: the rules pass runs at once
      self.assertEqual(answers, [True])                  # the first stop check after the shift aborts
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.CAR_MOVING))
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(self.index_lines(), [])
      self.assertEqual(self.runner.calls, ["probe", "transfer"])   # no final push after a stop
      self.assertEqual(self.params.d[D.STATE_KEY]["phase"], "stopped")
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_unchecking_the_network_stops_the_child(self):
    # reviewA F4: the session's 1 s stop check re-reads the allowed networks (a stat), not only the switch
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      answers = []

      def unchecked(should_stop):
        answers.append(should_stop())
        A.write_allowed_networks(self.files.networks, ["phone"])
        answers.append(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [unchecked]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(answers, [False, True])
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.NETWORK_LOST))
      self.assertEqual(self.marks.marked, set())
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_stop_check_exception_stops_the_child(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      answers = []

      def broken(should_stop):
        self.sm.raise_on_update = True
        answers.append(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [broken]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(answers, [True])
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.CHECK_FAILED))
      self.assertEqual(self.marks.marked, set())
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_failure_is_classified_and_backs_off_60_s(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      self.runner.transfers = [T.RunResult(23, 'rsync: mkstemp "/inbox/x" failed: Permission denied (13)', False, 1.0)]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.ERROR, R.Code.NOT_WRITABLE))
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(self.index_lines(), [])
      self.assertEqual(self.params.d[D.STATS_KEY]["last"]["error"], R.Code.NOT_WRITABLE)
      self.tick(dm, 50)                                  # rules passes at 20 .. 60 s after the failure: no probe yet
      self.assertEqual(self.runner.calls, ["probe", "transfer"])
      self.tick(dm, 10)                                  # 60 s later the next probe runs, then the batch again
      self.assertEqual(self.runner.calls[2:4], ["probe", "transfer"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_vanished_batch_is_counted_not_a_failure(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      d2 = self.segment(SEG2)
      self.runner.transfers = [T.RunResult(24, "file has vanished", False, 1.0), _ok()]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(self.marks.marked, {os.path.join(d2, "rlog.zst"), os.path.join(d2, "qlog.zst")})
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_before_archive"], 1)
      self.assertIsNone(self.params.d[D.STATS_KEY]["last"]["error"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


  def test_deleter_collision_exit_23_is_not_an_error(self):
    # reviewA F1: the deleter removes a snapshot segment before rsync lists it: exit 23 + link_stat ENOENT, no error, no back-off
    try:
      self.trusted()
      self.with_key()
      d1 = self.segment(SEG1)
      d2 = self.segment(SEG2)

      def deleter_wins(should_stop):
        shutil.rmtree(d1)
        link = f'rsync: [sender] link_stat "{d1}/rlog.zst" failed: No such file or directory (2)'
        summary = "rsync error: some files/attrs were not transferred (see previous errors) (code 23) at main.c(1338) [sender=3.2.8]"
        return T.RunResult(23, f"{link}\n{summary}\n", False, 1.0)

      self.runner.transfers = [deleter_wins, _ok()]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "probe"])
      self.assertEqual(self.marks.marked, {os.path.join(d2, "rlog.zst"), os.path.join(d2, "qlog.zst")})
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_before_archive"], 1)
      self.assertIsNone(self.params.d[D.STATS_KEY]["last"]["error"])
      self.assertNotIn(R.Phase.ERROR, [s["phase"] for s in self.params.states])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestTicks(_Base):
  def test_park_counter_starts_the_rules_pass_at_once(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      dm = self.daemon()
      self.sm.park()
      self.tick(dm, 2)
      self.sm.drive()                                    # a drive tick resets the counter
      self.tick(dm)
      self.sm.park()
      self.tick(dm, 2)
      self.assertEqual(self.runner.calls, [])            # 2 park ticks are not enough
      self.tick(dm)                                      # the 3rd consecutive park tick (tick 6, not a 10th tick)
      self.assertEqual(self.runner.calls[:2], ["probe", "transfer"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_deleted_counter_is_quiet_while_switched_off(self):
    # reviewA F3: the scan still runs with the switch off (the page shows pending), but a deletion is not "deleted before archiving"
    try:
      self.trusted()
      self.with_key()
      self.params.d[D.ENABLED_KEY] = False
      d1 = self.segment(SEG1)
      self.segment(SEG2)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(dm.inp.pending_segments, 2)
      shutil.rmtree(d1)
      self.tick(dm, 10)
      self.assertEqual(dm.inp.pending_segments, 1)
      self.assertEqual(dm.archiver.deleted_before_archive, 0)
      self.assertEqual((self.params.d.get(D.STATS_KEY) or {}).get("deleted_before_archive", 0), 0)
      self.assertEqual(self.runner.calls, [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_request_is_consumed_within_one_tick(self):
    try:
      self.trusted()
      self.with_key()
      self.env.net = ("cell4G", None)
      dm = self.daemon()
      self.params.put(D.REQUEST_KEY, "test")
      self.tick(dm)
      self.assertNotIn(D.REQUEST_KEY, self.params.d)
      req = self.params.d[D.STATE_KEY]["request"]
      self.assertEqual((req["seq"], req["name"], req["ok"], req["text"]), (1, "test", False, "not on Wi-Fi (cellular)"))
      self.assertEqual(self.runner.calls, [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_first_contact_then_trust_slide(self):
    try:
      self.with_key()
      self.params.d[D.ENABLED_KEY] = False              # setup works with the switch off
      dm = self.daemon()
      self.params.put(D.REQUEST_KEY, "test")
      self.tick(dm)
      state = self.params.d[D.STATE_KEY]
      fp = R.fingerprint_of_key_line(HOST_LINE)
      self.assertEqual(state["pending_trust"], {"fingerprint": fp})    # reviewA F5: the key line never reaches a param
      self.assertNotIn(HOST_LINE.split()[2], json.dumps(state))
      self.assertEqual(state["request"]["text"], "server not trusted yet: compare and trust")
      self.assertEqual(self.runner.calls, [])           # no ssh against an untrusted host
      self.params.put(D.REQUEST_KEY, "trust:SHA256:notthatone")
      self.tick(dm)
      self.assertFalse(os.path.exists(self.files.known_hosts))
      self.params.put(D.REQUEST_KEY, f"trust:{fp}")
      self.tick(dm)
      self.assertEqual(A.read_known_hosts(self.files.known_hosts), HOST_LINE + "\n")
      state = self.params.d[D.STATE_KEY]
      self.assertEqual(self.runner.calls, ["probe"])    # the slide re-runs the probe
      self.assertEqual((state["request"]["ok"], state["request"]["text"]), (True, "connected: folder writable"))
      self.assertIsNone(state["pending_trust"])
      self.assertEqual(state["host_fingerprint"], fp)
      texts = {s["request"]["text"] for s in self.params.states if s["request"] and s["request"]["seq"] == 3}
      self.assertEqual(texts, {"connected: folder writable"})   # one answer per request seq (the page finishes on the first)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_keygen_at_first_start_publishes_the_public_key(self):
    try:
      dm = self.daemon()
      self.assertEqual(len(self.env.keygens), 1)
      self.assertEqual(self.env.keygens[0][1], "hihy-archive-0123456789abcdef")
      self.assertEqual(self.params.d[D.PUBLIC_KEY_KEY], PUB_LINE)
      self.assertEqual(dm.build_state()["key_fingerprint"], R.fingerprint_of_key_line(PUB_LINE))
      self.daemon()                                      # a second start with the key present generates nothing
      self.assertEqual(len(self.env.keygens), 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_state_never_names_the_ssid(self):
    try:
      self.trusted()
      self.with_key()
      self.segment(SEG1)
      self.env.current = "hihy-test-ssid-7f3a"
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.WAITING, R.Reason.WIFI_NOT_CHOSEN))
      for s in self.params.states:
        self.assertNotIn("ssid", s)
        self.assertNotIn("hihy-test-ssid-7f3a", json.dumps(s))
      self.assertEqual(A.read_current_network(self.files.current_network), "hihy-test-ssid-7f3a")
      self.assertEqual(self.runner.calls, [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_keyboard_interrupt_kills_the_child_first(self):
    try:
      self.with_key()
      dm = D.LogArchiveDaemon(self.params, self.sm, self.runner, self.env, files=self.files, log_root=self.log_root,
                              source_root=self.tmp + "/", marks=self.marks, mono=self.clock.mono, wall=self.clock.wall,
                              sleep=self._interrupt)
      with self.assertRaises(KeyboardInterrupt):
        dm.run()
      self.assertEqual(self.runner.aborts, 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def _interrupt(self, s):
    raise KeyboardInterrupt

  def test_shared_constants_agree(self):
    # DECISIONS: 5 s connect for the TCP probe AND ssh ConnectTimeout, 10 s quiet period; transport and archiver cannot import rules
    self.assertEqual(T.CONNECT_S, R.CONNECT_S)
    self.assertEqual(T.tcp_connect.__defaults__[-1], R.CONNECT_S)
    self.assertEqual(A.QUIET_S, R.QUIET_S)
    self.assertEqual((R.PARK_TICKS, R.RULES_EVERY_TICKS, R.BACKOFF_SSH_S), (3, 10, 60))
    try:
      dm = self.daemon()
      dm._iface = "wlan0"
      cmd = T.ssh_command(dm._transport_config(R.parse_destination(DEST)))
      self.assertIn(f"ConnectTimeout={R.CONNECT_S}", cmd)
      self.assertIn("BindInterface=wlan0", cmd)        # every ssh the daemon starts is pinned to the Wi-Fi interface
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_heartbeat_keeps_the_state_fresh(self):
    try:
      self.with_key()
      dm = self.daemon()
      self.tick(dm, 10)
      n = len(self.params.states)
      self.tick(dm, int(R.HEARTBEAT_S))                 # nothing changes: one heartbeat write
      self.assertEqual(len(self.params.states), n + 1)
      self.assertLess(self.clock.wall() - self.params.states[-1]["ts"], R.STALE_UI_S)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class RecLog:
  def __init__(self):
    self.events: list[tuple[str, dict]] = []

  def event(self, name, **kw):
    self.events.append((name, kw))

  def named(self, name):
    return [kw for n, kw in self.events if n == name]


class ListRunner(FakeRunner):
  """FakeRunner that also keeps what each rsync was told to send (argv and the --files-from list), temp dir stripped."""
  def __init__(self, tmp):
    super().__init__()
    self.tmp = tmp
    self.sent: list[tuple] = []

  def run(self, argv, should_stop=lambda: False, on_line=None):
    lists = []
    for a in argv:
      if a.startswith("--files-from="):
        with open(a.split("=", 1)[1]) as f:
          lists = f.read().splitlines()
    self.sent.append((tuple(a.replace(self.tmp, "<tmp>") for a in argv), tuple(ln.replace(self.tmp, "<tmp>") for ln in lists)))
    return super().run(argv, should_stop, on_line)


class TestDeleteAfterUpload(_Base):
  """HL-FEAT(log-archive): the LogArchiveDeleteAfterUpload switch (r91): the segment of a completed batch, the backlog sweep."""
  def logged(self):
    self.log = RecLog()
    dm = D.LogArchiveDaemon(self.params, self.sm, self.runner, self.env, files=self.files, log_root=self.log_root,
                            source_root=self.tmp + "/", batch_list=os.path.join(self.tmp, "shm", "batch.txt"), marks=self.marks,
                            mono=self.clock.mono, wall=self.clock.wall, sleep=self.clock.sleep, log=self.log)
    dm.setup()
    return dm

  def ready(self, delete=True):
    self.trusted()
    self.with_key()
    if delete is not None:
      self.params.d[D.DELETE_KEY] = delete

  def backlog(self, n, route="00000100--aaaaaaaaaa", legacy=False):
    """n segment folders archived in an earlier session (every payload file marked), plus HD video that was never payload"""
    dirs = []
    for i in range(n):
      d = self.segment(f"{route}--{i}")
      with open(os.path.join(d, "extra.jpg"), "wb") as f:
        f.write(b"v" * 500)
      t = self.clock.wall() - 100.0
      os.utime(os.path.join(d, "extra.jpg"), (t, t))
      self.marks.marked |= {os.path.join(d, "rlog.zst"), os.path.join(d, "qlog.zst")}
      self.sent(route, i, legacy=legacy)
      dirs.append(d)
    return dirs

  def sent(self, route, seg, host=None, dest=None, legacy=False):
    """the index line an earlier session wrote for this segment (the sweep only deletes what the index shows went to the CURRENT
    destination: user, host, port and path). `host` = the same destination on another host; `dest` = an explicit identity;
    `legacy` = a line from before r97 (host only, no "dest" key)"""
    d = R.parse_destination(DEST)
    seg_dir = os.path.join(self.log_root, f"{route}--{seg}")
    files = {n: os.path.getsize(os.path.join(seg_dir, n)) if os.path.exists(os.path.join(seg_dir, n)) else s
             for n, s in (("rlog.zst", 3000), ("qlog.zst", 1000))}
    line = {"v": 1, "route": route, "seg": seg, "files": files, "host": host or d.host}
    if not legacy:
      line["dest"] = dest or R.dest_identity(R.Destination(d.user, host or d.host, d.port, d.path))
    A.ArchiveIndex(self.files.index).append(line)

  def left(self):
    return sorted(os.listdir(self.log_root))

  def test_completed_batch_deletes_its_segment(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)
      self.segment(SEG2)
      with open(os.path.join(d1, "extra.jpg"), "wb") as f:
        f.write(b"v" * 500)
      t = self.clock.wall() - 100.0
      os.utime(os.path.join(d1, "extra.jpg"), (t, t))
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "probe"])
      self.assertEqual(self.left(), [])                                         # both whole folders, HD video included
      self.assertEqual([(ln["route"], ln["seg"]) for ln in self.index_lines()], [("000001a7--abcdef0123", 3), ("000001a7--abcdef0123", 4)])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["segments"], stats["bytes"]), (2, 8000))
      self.assertEqual((stats["deleted_after_archive"], stats["deleted_after_archive_bytes"]), (2, 8500))
      self.assertEqual(stats["deleted_before_archive"], 0)
      self.assertIsNone(stats["last"]["error"])
      state = self.params.d[D.STATE_KEY]
      self.assertEqual(state["pending"], {"segments": 0, "bytes": 0, "deleted_before_archive": 0})
      self.assertNotIn(R.Phase.ERROR, [s["phase"] for s in self.params.states])
      self.assertEqual(self.log.named("log_archive_deleted"),
                       [{"source": "batch", "segments": 1, "bytes": 4500, "failed": 0}, {"source": "batch", "segments": 1, "bytes": 4000, "failed": 0}])
      self.tick(dm, 70)                                                         # rescans later: still nothing counted or pending
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_before_archive"], 0)
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 0)
      self.assertEqual(self.log.named("log_archive_vanished"), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def _off_run(self, delete):
    """one bench session of two segments + one backlog folder; -> everything published, sent and left behind"""
    self.ready(delete)
    self.runner = ListRunner(self.tmp)
    self.segment(SEG1)
    self.segment(SEG2)
    self.backlog(1)
    dm = self.logged()
    self.tick(dm, 40)
    return {"states": self.params.states, "stats": dict(self.params.d[D.STATS_KEY]), "sent": self.runner.sent, "calls": self.runner.calls,
            "index": self.index_lines(), "left": self.left(), "events": self.log.events,
            "params": sorted(k for k in self.params.d if k != D.DELETE_KEY)}

  def test_switch_off_publishes_and_sends_exactly_the_same(self):
    # off (declared default "0"), never written, and ON differ in nothing that is published or sent: the same state writes in the
    # same order, the same rsync argv and file lists, the same index lines; ON adds two stats keys and removes the folders
    try:
      unset = self._off_run(None)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)
    self.setUp()
    try:
      off = self._off_run(False)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)
    self.setUp()
    try:
      on = self._off_run(True)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)
    self.assertEqual(json.dumps(off, sort_keys=True), json.dumps(unset, sort_keys=True))        # byte for byte
    self.assertEqual(off["left"], sorted(["00000100--aaaaaaaaaa--0", SEG1, SEG2]))              # nothing deleted
    self.assertEqual(sorted(off["stats"]), ["bytes", "deleted_before_archive", "last", "last_ok_ts", "segments", "v"])
    self.assertEqual([n for n, _ in off["events"] if "delete" in n], [])
    self.assertEqual(len(off["sent"]), 4)                                                       # probe, 2 batches, index push
    for key in ("states", "sent", "calls", "index", "params"):
      self.assertEqual(json.dumps(on[key], sort_keys=True), json.dumps(off[key], sort_keys=True), key)
    self.assertEqual(on["left"], [])
    extra = {"deleted_after_archive": 3, "deleted_after_archive_bytes": 12500}
    self.assertEqual(on["stats"], {**off["stats"], **extra})

  def test_switch_off_never_calls_the_delete_code(self):
    try:
      self.ready(False)
      self.segment(SEG1)
      self.backlog(2)
      dm = self.logged()
      with mock.patch.object(A.Archiver, "delete_archived", side_effect=AssertionError("delete_archived called")), \
           mock.patch.object(A.Archiver, "sweep_archived", side_effect=AssertionError("sweep_archived called")), \
           mock.patch.object(A.os, "unlink", side_effect=AssertionError("unlink called")), \
           mock.patch.object(A.os, "rmdir", side_effect=AssertionError("rmdir called")):
        self.tick(dm, 80)
      self.assertEqual(dm.mem.phase, R.Phase.WAITING)
      self.assertEqual(self.log.named("log_archive_error"), [])
      self.assertEqual(len(self.left()), 3)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_vanished_and_failed_batches_are_never_deleted(self):
    try:
      self.ready()
      d1, d2 = self.segment(SEG1), self.segment(SEG2)
      self.runner.transfers = [T.RunResult(24, "file has vanished", False, 1.0),
                               T.RunResult(23, 'rsync: mkstemp "/inbox/x" failed: Permission denied (13)', False, 1.0)]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.ERROR, R.Code.NOT_WRITABLE))
      self.runner.transfers = [T.RunResult(12, "rsync error: error in rsync protocol data stream (code 12)", False, 1.0)] * 20
      self.tick(dm, 200)                                                        # idle sweeps and retries in between
      for d in (d1, d2):
        self.assertEqual(sorted(os.listdir(d)), ["qlog.zst", "rlog.zst"])
      self.assertEqual(self.marks.marked, set())
      self.assertNotIn("deleted_after_archive", self.params.d[D.STATS_KEY])
      self.assertEqual(self.log.named("log_archive_deleted"), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_exit_23_missing_source_batch_is_not_deleted(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)

      def one_file_gone(should_stop):
        os.unlink(os.path.join(d1, "rlog.zst"))
        link = f'rsync: [sender] link_stat "{d1}/rlog.zst" failed: No such file or directory (2)'
        summary = "rsync error: some files/attrs were not transferred (see previous errors) (code 23) at main.c(1338) [sender=3.2.8]"
        return T.RunResult(23, f"{link}\n{summary}\n", False, 1.0)

      self.runner.transfers = [one_file_gone]
      dm = self.logged()
      with mock.patch.object(A.Archiver, "delete_archived", side_effect=AssertionError("delete_archived called")):
        self.tick(dm, 9)
        self.tick(dm, 1)
      self.assertEqual(os.listdir(d1), ["qlog.zst"])                            # the survivor stays until it is archived itself
      self.assertEqual(self.log.named("log_archive_vanished"), [{}])
      self.assertNotIn("deleted_after_archive", self.params.d[D.STATS_KEY])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_aborted_batch_is_not_deleted_and_the_sweep_waits_for_park(self):
    try:
      self.ready()
      self.params.d["CurrentRoute"] = "000001ff--bbbbbbbbbb"
      d1 = self.segment(SEG1)
      old = self.backlog(3)
      self.sm.park()

      def drive_off(should_stop):
        self.sm.drive()
        should_stop()
        return T.RunResult(-15, "", True, 1.0)

      self.runner.transfers = [drive_off]
      dm = self.logged()
      self.tick(dm, 3)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.STOPPED, R.Reason.CAR_MOVING))
      self.assertEqual(sorted(os.listdir(d1)), ["qlog.zst", "rlog.zst"])
      self.tick(dm, 60)                                                         # driving: rules passes read the switch, no sweep
      self.assertTrue(dm._delete_after)
      self.assertEqual(len(self.left()), 4)
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      self.sm.car = {"gear": "park", "standstill": False}                       # in Park but rolling: still not parked
      self.tick(dm, 5)
      self.assertEqual(len(self.left()), 4)
      self.env.net = ("cell4G", None)                                           # the sweep needs no network
      self.sm.park()
      self.tick(dm, 2)
      self.assertEqual(len(self.left()), 4)                                     # 2 park ticks are not enough
      self.tick(dm, 1)
      self.assertEqual(self.left(), [SEG1])                                     # the backlog went, the unarchived segment stays
      self.assertFalse(any(os.path.lexists(d) for d in old))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_completed_batch_after_a_stop_is_left_to_the_sweep(self):
    try:
      self.ready()
      self.params.d["CurrentRoute"] = "000001ff--bbbbbbbbbb"
      d1 = self.segment(SEG1)
      self.sm.park()

      def done_while_driving_off(should_stop):
        self.sm.drive()
        should_stop()
        return _ok()                                                            # rsync had already finished: exit 0

      self.runner.transfers = [done_while_driving_off]
      dm = self.logged()
      self.tick(dm, 3)
      self.assertEqual(dm.mem.phase, R.Phase.STOPPED)
      self.assertEqual(self.marks.marked, {os.path.join(d1, "rlog.zst"), os.path.join(d1, "qlog.zst")})
      self.assertEqual(sorted(os.listdir(d1)), ["qlog.zst", "rlog.zst"])       # archived, but no delete once the car moves
      self.tick(dm, 30)
      self.assertEqual(self.left(), [SEG1])
      self.sm.park()
      self.tick(dm, 70)
      self.assertEqual(self.left(), [])                                         # parked again: the sweep takes it
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_after_archive"], 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_live_segment_and_unknown_route_are_kept_while_started(self):
    try:
      self.ready()
      self.params.d["CurrentRoute"] = "000001a7--abcdef0123"
      self.segment(SEG1)
      d2 = self.segment(SEG2)                                                   # the live route's newest: not even archived
      self.sm.park()
      dm = self.logged()
      self.tick(dm, 3)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])
      self.assertEqual(self.left(), [SEG2])                                     # SEG1 archived + deleted in the session
      self.marks.marked |= {os.path.join(d2, "rlog.zst"), os.path.join(d2, "qlog.zst")}   # even if it carried marks
      self.backlog(2)
      self.params.d.pop("CurrentRoute")
      self.tick(dm, 70)                                                         # started, route unknown: the sweep deletes nothing
      self.assertEqual(len(self.left()), 3)
      self.params.d["CurrentRoute"] = "000001a7--abcdef0123"
      self.tick(dm, 70)
      self.assertEqual(self.left(), [SEG2])                                     # the backlog went, the live segment stays
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_is_bounded_per_tick_oldest_first_and_counts(self):
    try:
      self.ready()
      self.env.net = ("cell4G", None)                                           # no Wi-Fi at all
      dirs = self.backlog(10)
      dm = self.logged()
      self.tick(dm, 9)
      self.assertEqual(len(self.left()), 10)                                    # the switch is read at the rules pass (tick 10)
      self.tick(dm)
      self.assertEqual([os.path.lexists(d) for d in dirs], [False] * 4 + [True] * 6)
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_after_archive"], D.SWEEP_MAX_DELETES)
      self.tick(dm)
      self.assertEqual([os.path.lexists(d) for d in dirs], [False] * 8 + [True] * 2)
      self.tick(dm)
      self.assertEqual(self.left(), [])
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["deleted_after_archive"], stats["deleted_after_archive_bytes"]), (10, 45000))
      self.assertEqual(stats["deleted_before_archive"], 0)
      self.assertNotIn("segments", stats)                                       # nothing was archived by this
      self.assertEqual(self.log.named("log_archive_deleted"),
                       [{"source": "sweep", "segments": 4, "bytes": 18000, "failed": 0}, {"source": "sweep", "segments": 4, "bytes": 18000, "failed": 0},
                        {"source": "sweep", "segments": 2, "bytes": 9000, "failed": 0}])
      self.assertEqual(self.runner.calls, [])
      n = len(self.log.events)
      self.tick(dm, 200)
      self.assertEqual(len(self.log.events), n)                                 # an empty pass logs nothing
      for s in self.params.states:
        self.assertEqual(s["pending"], {"segments": 0, "bytes": 0, "deleted_before_archive": 0})
        self.assertNotEqual(s["phase"], R.Phase.ERROR)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_budget_and_examine_bound_end_a_tick(self):
    try:
      self.ready()
      for d in self.backlog(40):
        with open(os.path.join(d, "rlog.lock"), "wb"):                          # 40 folders the sweep looks at and must refuse
          pass
      dm = self.logged()
      seen = []
      real = dm.archiver.delete_archived

      def spy(name, *args, **kw):
        seen.append(name)
        return real(name, *args, **kw)

      with mock.patch.object(dm.archiver, "delete_archived", spy):
        self.tick(dm, 10)
        self.assertEqual(len(seen), D.SWEEP_MAX_EXAMINED)
        with mock.patch.object(D, "SWEEP_BUDGET_S", 0.0):
          self.tick(dm, 5)
        self.assertEqual(len(seen), D.SWEEP_MAX_EXAMINED)                       # budget used up: no directory is started
        self.tick(dm)
        self.assertEqual(len(seen), 40)
        self.tick(dm, 30)
        self.assertEqual(len(seen), 40)                                         # the refused ones wait for the next listing
      self.assertEqual(len(self.left()), 40)
      self.assertEqual(self.runner.calls, [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_needs_the_archive_switch_and_a_cool_device(self):
    try:
      self.ready()
      self.params.d[D.ENABLED_KEY] = False
      self.backlog(2)
      dm = self.logged()
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 2)
      self.params.d[D.ENABLED_KEY] = True
      self.sm.thermal = "danger"
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 2)
      self.sm.thermal = "ok"
      self.tick(dm, 80)
      self.assertEqual(self.left(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_switch_takes_effect_without_a_restart_both_ways(self):
    try:
      self.ready(False)
      d1 = self.segment(SEG1)
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(sorted(os.listdir(d1)), ["qlog.zst", "rlog.zst"])       # off: archived and kept
      self.params.d[D.DELETE_KEY] = True
      self.tick(dm, 10)                                                         # the next rules pass reads it
      self.assertEqual(self.left(), [])
      self.params.d[D.DELETE_KEY] = False
      self.tick(dm, 10)
      self.backlog(1)
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 1)                                     # off again: nothing more is deleted
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_switch_turned_off_mid_session_stops_deleting(self):
    try:
      self.ready()
      d1, d2 = self.segment(SEG1), self.segment(SEG2)

      def switch_off(should_stop):
        self.params.d[D.DELETE_KEY] = False
        return _ok()

      self.runner.transfers = [_ok(), switch_off]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertFalse(os.path.lexists(d1))
      self.assertEqual(sorted(os.listdir(d2)), ["qlog.zst", "rlog.zst"])
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_after_archive"], 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_unreadable_switch_means_off(self):
    try:
      self.ready()
      self.backlog(1)
      self.segment(SEG1)
      real = self.params.get_bool

      def broken(key, block=False):
        if key == D.DELETE_KEY:
          raise RuntimeError("params broke")
        return real(key, block)

      self.params.get_bool = broken
      dm = self.logged()
      self.tick(dm, 80)
      self.assertEqual(dm.mem.phase, R.Phase.WAITING)                           # the session itself was not disturbed
      self.assertEqual(self.params.d[D.STATS_KEY]["segments"], 1)
      self.assertEqual(len(self.left()), 2)
      self.assertNotIn("deleted_after_archive", self.params.d[D.STATS_KEY])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_delete_failure_never_fails_or_stalls_the_session(self):
    try:
      self.ready()
      d1, d2 = self.segment(SEG1), self.segment(SEG2)
      self.backlog(30)
      dm = self.logged()
      with mock.patch.object(A.os, "unlink", side_effect=PermissionError(13, "Permission denied")):
        self.tick(dm, 10)
        self.assertEqual(dm.mem.phase, R.Phase.DONE)                            # both batches archived, the index pushed
        self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "probe"])
        self.tick(dm, 100)                                                      # the sweep fails on all 30 as well
      self.assertEqual(len(self.left()), 32)
      self.assertEqual(sorted(os.listdir(d1)) + sorted(os.listdir(d2)), ["qlog.zst", "rlog.zst"] * 2)
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["segments"], stats["deleted_before_archive"]), (2, 0))
      self.assertIsNone(stats["last"]["error"])
      self.assertNotIn("deleted_after_archive", stats)
      for s in self.params.states:
        self.assertNotEqual(s["phase"], R.Phase.ERROR)
        self.assertEqual(s["pending"]["deleted_before_archive"], 0)
      self.assertEqual(self.params.states[-1]["pending"]["segments"], 0)        # failed deletes are not pending
      failed = self.log.named("log_archive_delete_failed")
      self.assertEqual(failed[0], {"source": "batch", "failed": 1, "error": "PermissionError"})
      self.assertLessEqual(len(failed), 3)                                      # 32 failures over 110 s: at most one line a minute
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      self.assertEqual(self.log.named("log_archive_error"), [])
      self.tick(dm, int(A.DELETE_RETRY_S) + 120)                                # permissions back: the retry clears everything
      self.assertEqual(self.left(), [])
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_after_archive"], 32)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_stock_deleter_racing_us_is_not_a_failure(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)

      def deleter_after_send(should_stop):
        return _ok()

      self.runner.transfers = [deleter_after_send]
      dm = self.logged()
      real = A.Archiver.delete_archived

      def raced(arch, name, *args, **kw):
        shutil.rmtree(os.path.join(arch.log_root, name))                        # the stock deleter wins by a hair
        return real(arch, name, *args, **kw)

      with mock.patch.object(A.Archiver, "delete_archived", raced):
        self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertFalse(os.path.lexists(d1))
      self.tick(dm, 70)
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["segments"], stats["deleted_before_archive"]), (1, 0))
      self.assertNotIn("deleted_after_archive", stats)                          # not ours: not counted as ours either
      self.assertEqual(self.log.named("log_archive_delete_failed") + self.log.named("log_archive_error"), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


  def test_switch_off_stops_the_sweep_at_the_next_tick(self):
    try:
      self.ready(True)
      self.backlog(60)
      dm = self.logged()
      self.tick(dm, 10)
      left = self.left()
      self.assertLess(len(left), 60)                                            # the sweep is running
      self.params.d[D.DELETE_KEY] = False
      self.tick(dm, 9)                                                          # no rules pass in these ticks
      self.assertEqual(self.left(), left)
      self.tick(dm, 30)
      self.assertEqual(self.left(), left)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_archive_switch_off_stops_the_sweep_at_the_next_tick(self):
    try:
      self.ready(True)
      self.backlog(60)
      dm = self.logged()
      self.tick(dm, 10)
      left = self.left()
      self.assertLess(len(left), 60)
      self.params.d[D.ENABLED_KEY] = False
      self.tick(dm, 30)
      self.assertEqual(self.left(), left)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_switch_off_stops_the_sweep_when_the_rules_pass_cannot_read(self):
    try:
      self.ready(True)
      self.backlog(60)
      dm = self.logged()
      self.tick(dm, 10)
      left = self.left()
      self.params.d[D.DELETE_KEY] = False
      get = self.params.get

      def bad(key, *a, **k):
        if key == "CurrentRoute":
          raise RuntimeError("params")
        return get(key, *a, **k)

      self.params.get = bad                                                     # _read_pending now fails before its switch read
      self.tick(dm, 40)
      self.assertEqual(self.left(), left)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_unreadable_switch_stops_the_sweep(self):
    try:
      self.ready(True)
      self.backlog(60)
      dm = self.logged()
      self.tick(dm, 10)
      left = self.left()
      get_bool = self.params.get_bool
      for key in (D.DELETE_KEY, D.QCAMERA_KEY):
        def bad(k, *a, _key=key, **kw):
          if k == _key:
            raise RuntimeError("params")
          return get_bool(k, *a, **kw)

        self.params.get_bool = bad
        self.tick(dm, 9)
        self.assertEqual(self.left(), left, key)
        self.params.get_bool = get_bool
        self.tick(dm, 1)                                                        # the 20th / 30th tick: a rules pass, readable again
        left = self.left()
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_qcamera_switch_on_is_seen_by_the_sweep_at_the_next_tick(self):
    try:
      self.ready(True)
      self.params.d[D.QCAMERA_KEY] = False
      for d in self.backlog(60):
        p = os.path.join(d, "qcamera.ts")
        with open(p, "wb") as f:
          f.write(b"q" * 10)
        t = self.clock.wall() - 100.0
        os.utime(p, (t, t))
      dm = self.logged()
      self.tick(dm, 10)
      left = self.left()
      self.assertLess(len(left), 60)                                            # clip not payload: folders go
      self.params.d[D.QCAMERA_KEY] = True
      self.tick(dm, 9)
      self.assertEqual(self.left(), left)                                       # the clip is payload now and it is unmarked
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_file_written_after_the_send_is_not_marked_and_not_deleted(self):
    try:
      self.ready(True)
      d = self.segment(SEG1)
      p = os.path.join(d, "rlog.zst")
      dm = self.logged()

      def grow(should_stop):
        with open(p, "ab") as f:
          f.write(b"LATE" * 1000)
        now = self.clock.wall()
        os.utime(p, (now, now))
        return _ok()

      self.runner.transfers = [grow]
      self.tick(dm, 10)
      self.assertEqual(self.marks.marked, {os.path.join(d, "qlog.zst")})
      self.tick(dm, 80)                                                         # quiet again: sent again in full, then deleted
      self.assertEqual(self.left(), [])
      self.assertEqual([ln["files"] for ln in self.index_lines()], [{"rlog.zst": 3000, "qlog.zst": 1000}, {"rlog.zst": 7000}])
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_after_archive"], 1)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_no_delete_is_even_attempted_after_exit_24_23_or_a_failure(self):         # kills D10, D10b
    try:
      self.ready()
      d1, d2 = self.segment(SEG1), self.segment(SEG2)
      d3 = self.segment("000001a7--abcdef0123--5")

      def one_file_gone(should_stop):
        os.unlink(os.path.join(d2, "rlog.zst"))
        link = f'rsync: [sender] link_stat "{d2}/rlog.zst" failed: No such file or directory (2)'
        summary = "rsync error: some files/attrs were not transferred (see previous errors) (code 23) at main.c(1338) [sender=3.2.8]"
        return T.RunResult(23, f"{link}\n{summary}\n", False, 1.0)

      self.runner.transfers = [T.RunResult(24, "file has vanished", False, 1.0), one_file_gone,
                               T.RunResult(12, "rsync error: error in rsync protocol data stream (code 12)", False, 1.0)]
      dm = self.logged()
      asked = []
      real = dm.archiver.delete_archived

      def spy(name, *args, **kw):
        asked.append(name)
        return real(name, *args, **kw)

      with mock.patch.object(dm.archiver, "delete_archived", spy):
        self.tick(dm, 9)
        self.assertEqual(asked, [])                                             # before the rules pass: no sweep yet either
        with mock.patch.object(D.LogArchiveDaemon, "_sweep", lambda self: None):  # the session's own tick only
          self.tick(dm, 1)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "transfer"])
      self.assertEqual(dm.mem.phase, R.Phase.ERROR)
      self.assertEqual(asked, [])
      self.assertEqual(self.log.named("log_archive_error"), [])
      self.assertEqual((sorted(os.listdir(d1)), os.listdir(d2), sorted(os.listdir(d3))),
                       (["qlog.zst", "rlog.zst"], ["qlog.zst"], ["qlog.zst", "rlog.zst"]))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_route_read_failing_at_delete_time_keeps_the_folder_and_the_session(self):  # kills D06, D09
    try:
      self.ready()
      self.params.d["CurrentRoute"] = "000001ff--bbbbbbbbbb"
      d1 = self.segment(SEG1)
      self.sm.park()
      real = self.params.get
      broken = []

      def get(key, block=False, return_default=False):
        if key == "CurrentRoute" and broken:
          raise RuntimeError("params broke")
        return real(key, block, return_default)

      def then_break(should_stop):
        broken.append(1)
        return _ok()

      self.params.get = get
      self.runner.transfers = [then_break]
      dm = self.logged()
      self.tick(dm, 3)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])
      self.assertEqual(dm.mem.phase, R.Phase.DONE)                              # archived, counted, index pushed
      self.assertEqual(self.params.d[D.STATS_KEY]["segments"], 1)
      self.assertEqual(sorted(os.listdir(d1)), ["qlog.zst", "rlog.zst"])       # started + no route: nothing is deleted
      self.assertNotIn("deleted_after_archive", self.params.d[D.STATS_KEY])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_goes_by_the_current_qcamera_switch(self):                          # kills D16, D16b, D29b
    try:
      self.ready()
      for d in self.backlog(2):
        with open(os.path.join(d, "qcamera.ts"), "wb") as f:                    # archived while the clip was not included
          f.write(b"q" * 200)
        t = self.clock.wall() - 100.0
        os.utime(os.path.join(d, "qcamera.ts"), (t, t))
      self.env.net = ("cell4G", None)                                           # no session: the sweep alone
      dm = self.logged()
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 2)                                     # clip is payload and unmarked: kept
      self.assertEqual(self.params.d[D.STATE_KEY]["pending"]["segments"], 2)    # ... and waits for its turn
      self.params.d[D.QCAMERA_KEY] = False
      self.tick(dm, 80)
      self.assertEqual(self.left(), [])                                         # clip is no payload: the whole folder goes
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_after_archive_bytes"], 2 * 4700)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_time_budget_is_half_a_second(self):                                # kills D19b
    try:
      self.ready()
      dirs = self.backlog(10)
      dm = self.logged()
      real = dm.archiver.delete_archived

      def slow(name, *args, **kw):
        self.clock.t += 0.2                                                     # a slow flash: 0.2 s a folder
        return real(name, *args, **kw)

      with mock.patch.object(dm.archiver, "delete_archived", slow):
        self.tick(dm, 10)
      self.assertEqual([os.path.lexists(d) for d in dirs], [False] * 3 + [True] * 7)   # 0, 0.2, 0.4 started; 0.6 >= 0.5 not
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_idle_sweep_ticks_write_no_stats(self):                                   # kills D20b
    try:
      self.ready()
      for d in self.backlog(3):
        with open(os.path.join(d, "rlog.lock"), "wb"):
          pass
      writes = []
      real = self.params.put

      def put(key, dat, block=False):
        if key == D.STATS_KEY:
          writes.append(1)
        return real(key, dat, block)

      self.params.put = put
      dm = self.logged()
      self.tick(dm, 20)
      n = len(writes)
      self.tick(dm, 300)                                                        # 5 listings, 3 refusals each, nothing deleted
      self.assertEqual(len(writes), n)
      self.assertEqual(len(self.left()), 3)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_partial_delete_counts_its_bytes_once(self):                              # kills D25
    try:
      self.ready()
      self.backlog(1)
      dm = self.logged()
      real = os.unlink

      def denied(path, *args, **kw):
        if os.path.basename(path) == "rlog.zst":
          raise PermissionError(13, "Permission denied", path)
        return real(path, *args, **kw)

      with mock.patch.object(A.os, "unlink", denied):
        self.tick(dm, 12)
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["deleted_after_archive"], stats["deleted_after_archive_bytes"]), (0, 500))   # the HD video went
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      self.assertEqual(self.log.named("log_archive_delete_failed"), [{"source": "sweep", "failed": 1, "error": "PermissionError"}])
      self.tick(dm, int(A.DELETE_RETRY_S) + 120)
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["deleted_after_archive"], stats["deleted_after_archive_bytes"]), (1, 4500))
      self.assertEqual(self.left(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_switch_off_wins_even_when_another_read_of_the_pass_fails(self):
    try:
      self.ready()
      dm = self.logged()
      self.tick(dm, 10)
      self.assertTrue(dm._delete_after)
      self.params.d[D.DELETE_KEY] = False                                       # the owner turns it off ...
      real = self.params.get

      def get(key, block=False, return_default=False):
        if key == "CurrentRoute":
          raise RuntimeError("params broke")                                    # ... while another read of the same pass fails
        return real(key, block, return_default)

      self.params.get = get
      self.backlog(3)
      self.tick(dm, 80)
      self.assertFalse(dm._delete_after)
      self.assertEqual(len(self.left()), 3)
      self.assertNotIn("deleted_after_archive", self.params.d.get(D.STATS_KEY) or {})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_qcamera_switched_on_mid_session_keeps_the_unsent_clip(self):
    try:
      self.ready()
      self.params.d[D.QCAMERA_KEY] = False
      d1 = self.segment(SEG1)
      with open(os.path.join(d1, "qcamera.ts"), "wb") as f:
        f.write(b"q" * 200)
      t = self.clock.wall() - 100.0
      os.utime(os.path.join(d1, "qcamera.ts"), (t, t))

      def switch_on(should_stop):
        self.params.d[D.QCAMERA_KEY] = True
        return _ok()

      self.runner.transfers = [switch_on]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(sorted(os.listdir(d1)), ["qcamera.ts", "qlog.zst", "rlog.zst"])   # not by the batch, not by this tick's sweep
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      transfers = len(self.index_lines())
      self.tick(dm, 80)
      self.assertEqual([sorted(ln["files"]) for ln in self.index_lines()[transfers:]], [["qcamera.ts"]])   # the next session sends it ...
      self.assertEqual(self.left(), [])                                         # ... and only then the segment goes
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sweep_deletes_only_what_the_index_shows_went_to_the_current_server(self):     # DL-3
    try:
      self.ready()
      self.backlog(2)                                                           # sent to HOST
      self.backlog(2, route="00000200--bbbbbbbbbb")
      self.params.d[D.DESTINATION_KEY] = "archive@10.9.9.9:/inbox"        # the server moved ...
      dm = self.logged()
      self.tick(dm, 40)
      self.assertEqual(len(self.left()), 4)                                     # ... host not trusted yet: nothing goes
      A.write_known_hosts(self.files.known_hosts, "10.9.9.9 " + HOST_LINE.split(" ", 1)[1])
      self.tick(dm, 40)
      self.assertEqual(len(self.left()), 4)                                     # trusted, but the new server holds none of them
      self.sent("00000100--aaaaaaaaaa", 0, host="10.9.9.9")                     # the index now shows one went to the new server
      self.tick(dm, 80)
      self.assertEqual(self.left(), ["00000100--aaaaaaaaaa--1", "00000200--bbbbbbbbbb--0", "00000200--bbbbbbbbbb--1"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  # HL-FIX(log-archive-dest-scope) (r97): the destination is user + host + port + path, not the host alone

  def test_sweep_does_not_match_the_same_host_with_another_path(self):
    try:
      self.ready()
      self.backlog(3)                                                           # sent to archive@HOST:/inbox
      self.params.d[D.DESTINATION_KEY] = f"archive@{HOST}:/elsewhere"     # same host (already trusted), another folder
      dm = self.logged()
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 3)
      self.params.d[D.DESTINATION_KEY] = f"other-user@{HOST}:/inbox"            # same host and path, another account
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 3)
      self.params.d[D.DESTINATION_KEY] = f"archive@{HOST}:22:/inbox/"     # same destination spelled with the port and a slash
      self.tick(dm, 80)
      self.assertEqual(self.left(), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_index_lines_from_before_r97_never_license_a_sweep(self):
    try:
      self.ready()
      self.backlog(3, legacy=True)                                              # host only, no "dest" key
      dm = self.logged()
      self.tick(dm, 80)
      self.assertEqual(len(self.left()), 3)
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      self.backlog(2, route="00000200--bbbbbbbbbb")                             # lines with a "dest" are still swept
      self.tick(dm, 80)
      self.assertEqual(sorted(self.left()), sorted(f"00000100--aaaaaaaaaa--{i}" for i in range(3)))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_destination_changed_during_a_chunk_records_and_deletes_nothing(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)
      other = f"archive@{HOST}:/elsewhere"

      def move_then_ok(should_stop):
        self.params.d[D.DESTINATION_KEY] = other                                # the owner changes it while rsync runs
        return _ok()
      self.runner.transfers = [move_then_ok]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(self.index_lines(), [])                                  # went to the OLD folder: no index line ...
      self.assertEqual(self.marks.marked, set())                                # ... no marks ...
      self.assertTrue(os.path.isdir(d1))                                        # ... and no delete
      self.assertEqual(len(self.log.named("log_archive_destination_changed")), 1)
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      self.assertNotEqual(dm.mem.phase, R.Phase.ERROR)
      self.tick(dm, 90)                                                         # the next session sends it again, to the new folder
      lines = self.index_lines()
      self.assertEqual([(ln["route"], ln["seg"]) for ln in lines], [("000001a7--abcdef0123", 3)])
      self.assertEqual(lines[0]["dest"], R.dest_identity(R.parse_destination(other)))
      self.assertFalse(os.path.isdir(d1))                                       # and now it is deleted: sent to the CURRENT destination
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_send_split_across_a_server_change_is_never_deleted(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)
      route, seg = SEG1.rsplit("--", 1)
      a = R.parse_destination(DEST)
      sent_to_a = {n: os.path.getsize(os.path.join(d1, n)) for n in ("qlog.zst", "qcamera.ts") if os.path.exists(os.path.join(d1, n))}
      A.ArchiveIndex(self.files.index).append({"v": 1, "route": route, "seg": int(seg), "files": sent_to_a, "host": a.host,
                                               "dest": R.dest_identity(a)})
      self.marks.marked |= {os.path.join(d1, n) for n in sent_to_a}             # server A got everything but the rlog
      self.params.d[D.DESTINATION_KEY] = f"archive@{HOST}:/elsewhere"     # then the destination became server B
      dm = self.logged()
      self.tick(dm, 90)
      self.assertEqual(self.runner.calls.count("transfer"), 1)                  # the batch sent only the unmarked rlog to B
      self.assertTrue(os.path.isdir(d1))                                        # B never got the qlog: nothing is deleted
      self.assertEqual(self.log.named("log_archive_deleted"), [])
      self.assertEqual(sorted(os.listdir(d1)), ["qlog.zst", "rlog.zst"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_destination_that_moves_between_the_marks_and_the_delete_keeps_the_folder(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)
      here = R.dest_identity(R.parse_destination(DEST))
      calls = []

      def dest_now(_self):
        calls.append(1)
        return here if len(calls) == 1 else f"archive@{HOST}:22:/elsewhere"      # unchanged at the send, moved a moment later
      with mock.patch.object(D.LogArchiveDaemon, "_dest_now", dest_now), mock.patch.object(D.LogArchiveDaemon, "_sweep", lambda self: None):
        dm = self.logged()
        self.tick(dm, 10)
      self.assertEqual(len(self.index_lines()), 1)                              # recorded (the destination held at the send) ...
      self.assertTrue(os.path.isdir(d1))                                        # ... but not deleted on a destination that moved since
      self.assertEqual(self.log.named("log_archive_deleted"), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_unreadable_destination_after_the_send_deletes_nothing(self):
    try:
      self.ready()
      d1 = self.segment(SEG1)

      def drop_then_ok(should_stop):
        self.params.d.pop(D.DESTINATION_KEY)
        return _ok()
      self.runner.transfers = [drop_then_ok]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(self.index_lines(), [])
      self.assertTrue(os.path.isdir(d1))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_unconfigured_archive_sweeps_nothing(self):                                  # DL-3: no destination / host not trusted / switch off
    try:
      self.ready()
      dm = self.logged()
      self.tick(dm, 10)
      undo = (lambda: self.params.d.pop(D.DESTINATION_KEY), lambda: os.unlink(self.files.known_hosts),
              lambda: self.params.d.__setitem__(D.ENABLED_KEY, False))
      for i, off in enumerate(undo):
        self.backlog(3, route=f"0000030{i}--cccccccccc")
        left = self.left()
        off()
        self.tick(dm, 40)                                                       # a stale rules-pass copy must not be enough
        self.assertEqual(self.left(), left)
        self.ready()
        self.params.d[D.DESTINATION_KEY] = DEST
        self.params.d[D.ENABLED_KEY] = True
        self.tick(dm, 40)
        self.assertEqual(self.left(), [])                                       # configured again: the sweep finishes it
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_no_index_no_sweep(self):                                                    # nothing proves a send: nothing is deleted
    try:
      self.ready()
      self.backlog(2)
      dm = self.logged()
      os.unlink(self.files.index)                                               # the index vanished after the setup: unprovable, not "all"
      self.tick(dm, 60)
      self.assertEqual(len(self.left()), 2)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestChunks(_Base):
  """HL-FEAT(log-archive) r95: one rsync per chunk of segments. exit 0 is the only completion authority (per segment: index line, then
  marks, then the optional delete); the live counter is display only; a failed, stopped or half-done chunk marks nothing."""
  CHUNK = 10
  ROUTE = "000001a7--abcdef0123"

  def logged(self):
    self.log = RecLog()
    dm = D.LogArchiveDaemon(self.params, self.sm, self.runner, self.env, files=self.files, log_root=self.log_root,
                            source_root=self.tmp + "/", batch_list=os.path.join(self.tmp, "shm", "batch.txt"), marks=self.marks,
                            mono=self.clock.mono, wall=self.clock.wall, sleep=self.clock.sleep, log=self.log)
    dm.setup()
    return dm

  def names(self, n, first=3):
    return [f"{self.ROUTE}--{i}" for i in range(first, first + n)]

  def files_of(self, d):
    return {os.path.join(d, "rlog.zst"), os.path.join(d, "qlog.zst")}

  def feed(self, runner, *names):
    for n in names:
      runner.on_line(n)

  def transfer_states(self):
    return [s["transfer"] for s in self.params.states if s["phase"] == R.Phase.TRANSFERRING]

  def test_many_segments_go_in_one_rsync(self):
    try:
      self.trusted()
      self.with_key()
      dirs = [self.segment(n) for n in self.names(5)]
      self.runner = ListRunner(self.tmp)
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])        # probe, ONE rsync for five segments, index push
      sent = self.runner.sent[1][1]
      self.assertEqual([ln for ln in sent if "archive_index.jsonl" in ln].__len__(), 1)    # the index once, last
      self.assertIn("archive_index.jsonl", sent[-1])
      self.assertEqual(len(sent), 5 * 2 + 1)
      self.assertEqual(self.marks.marked, set().union(*(self.files_of(d) for d in dirs)))
      self.assertEqual([ln["seg"] for ln in self.index_lines()], [3, 4, 5, 6, 7])   # one line per segment, in order
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["segments"], stats["bytes"]), (5, 20000))
      st = self.params.d[D.STATE_KEY]
      self.assertEqual((st["phase"], st["last"]["segments"], st["last"]["bytes"]), ("done", 5, 20000))
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_chunk_size_cap_splits_the_queue(self):
    try:
      self.trusted()
      self.with_key()
      for n in self.names(5):
        self.segment(n)
      A.CHUNK_SEGMENTS = 2
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "transfer", "probe"])   # 2 + 2 + 1
      self.assertEqual(len(self.index_lines()), 5)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_chunk_byte_cap_splits_the_queue(self):
    try:
      self.trusted()
      self.with_key()
      for n in self.names(3):
        self.segment(n)                                  # 4000 bytes each
      A.CHUNK_BYTES = 8000                               # two fit, the third starts a new chunk
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "probe"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_counter_follows_the_files_but_marks_nothing_until_exit_0(self):
    try:
      self.trusted()
      self.with_key()
      dirs = [self.segment(n) for n in self.names(3)]
      seen = {}

      def run(should_stop):
        self.feed(self.runner, f"{self.names(3)[0]}/rlog.zst", f"{self.names(3)[0]}/qlog.zst")
        should_stop()                                    # the daemon's 1 s tick: the counter is read after the stop check
        seen["one"] = (self.params.states[-1]["transfer"], set(self.marks.marked), self.index_lines())
        self.feed(self.runner, f"{self.names(3)[1]}/rlog.zst")          # the next segment has started: the first is surely done
        self.feed(self.runner, f"{self.names(3)[1]}/qlog.zst", f"{self.names(3)[2]}/rlog.zst")
        should_stop()
        seen["two"] = (self.params.states[-1]["transfer"], set(self.marks.marked), self.index_lines(), dict(self.params.d.get(D.STATS_KEY) or {}))
        return _ok()

      self.runner.transfers = [run]
      dm = self.daemon()
      self.tick(dm, 10)
      tr, marked, idx = seen["one"]
      self.assertEqual((tr["n"], tr["total"], tr["bytes_done"]), (2, 3, 4000))     # segment 1 shown as done ...
      self.assertEqual((marked, idx), (set(), []))                                  # ... and nothing marked or indexed yet
      tr, marked, idx, stats = seen["two"]
      self.assertEqual((tr["n"], tr["bytes_done"]), (3, 8000))
      self.assertEqual((marked, idx, stats.get("segments")), (set(), [], None))
      self.assertEqual(self.marks.marked, set().union(*(self.files_of(d) for d in dirs)))   # exit 0: all of them, in one go
      self.assertEqual(self.params.d[D.STATE_KEY]["last"]["segments"], 3)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_failed_chunk_marks_nothing_and_the_block_shows_what_is_really_done(self):
    try:
      self.trusted()
      self.with_key()
      for n in self.names(3):
        self.segment(n)

      def run(should_stop):
        self.feed(self.runner, f"{self.names(3)[0]}/rlog.zst", f"{self.names(3)[1]}/rlog.zst")   # segment 1 looks done
        should_stop()
        return T.RunResult(23, 'rsync: mkstemp "/inbox/x" failed: Permission denied (13)', False, 1.0)

      self.runner.transfers = [run]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual((dm.mem.phase, dm.mem.reason), (R.Phase.ERROR, R.Code.NOT_WRITABLE))
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(self.index_lines(), [])
      self.assertIn(2, [t["n"] for t in self.transfer_states()])                  # the counter did move while it ran
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual(stats.get("segments", 0), 0)
      self.assertEqual(stats["last"]["error"], R.Code.NOT_WRITABLE)
      self.assertIsNone(self.params.d[D.STATE_KEY]["transfer"])                   # an error state carries no counter at all
      # the next try sends the whole chunk again
      self.tick(dm, 70)                                  # past the 60 s back-off (the stop check's own tick shifted the pass by one)
      self.assertEqual(self.runner.calls.count("transfer"), 2)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_stop_mid_chunk_loses_nothing_and_marks_nothing(self):
    try:
      self.trusted()
      self.with_key()
      for n in self.names(3):
        self.segment(n)
      answers = []

      def run(should_stop):
        self.feed(self.runner, f"{self.names(3)[0]}/rlog.zst", f"{self.names(3)[1]}/rlog.zst")
        self.sm.drive()                                  # the car moves: the stop check answers True within this tick
        answers.append(should_stop())
        return T.RunResult(-15, "", True, 1.0)

      self.sm.park()
      self.runner.transfers = [run]
      dm = self.daemon()
      self.tick(dm, 3)                                   # three park ticks: the rules pass runs at once
      self.assertEqual(answers, [True])
      self.assertEqual(dm.mem.phase, R.Phase.STOPPED)
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(self.index_lines(), [])
      self.assertEqual(self.params.d[D.STATE_KEY]["transfer"]["n"], 1)            # "0 of 3 done", not what the counter showed
      self.assertEqual(self.params.d[D.STATE_KEY]["transfer"]["bytes_done"], 0)
      self.sm.park()                                     # parked again: the same three go in one rsync
      self.tick(dm, 40)
      self.assertEqual(len(self.index_lines()), 3)
      self.assertEqual(self.runner.calls.count("transfer"), 2)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_malformed_lines_never_move_the_counter_or_break_the_session(self):
    try:
      self.trusted()
      self.with_key()
      for n in self.names(2):
        self.segment(n)

      def run(should_stop):
        for bad in ("", "sending incremental file list", "sent 99 bytes  received 12 bytes", "hihy:", "hihy:/", "hihy:../../x",
                    "hihy:nope--1--2/rlog.zst", "garbage", "\x00\xff", "hihy:" + "a/" * 5000,
                    f"  hihy  {self.names(2)[1]}/rlog.zst", f"hihy{self.names(2)[1]}/rlog.zst"):
          self.runner.on_line(bad)
        should_stop()
        self.assertEqual(self.params.states[-1]["transfer"]["n"], 1)
        return _ok()

      self.runner.transfers = [run]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertEqual(len(self.index_lines()), 2)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_vanished_segment_in_the_chunk_is_dropped_and_the_rest_retried(self):
    link_stat = 'rsync: [sender] link_stat "{p}" failed: No such file or directory (2)\nrsync error: some files/attrs were not transferred (code 23)'
    for code, stderr in ((24, 'file has vanished: "{p}"'), (23, link_stat)):
      with self.subTest(code=code):
        self.tmp = tempfile.mkdtemp()
        self.setUp_dirs()
        try:
          self.trusted()
          self.with_key()
          dirs = [self.segment(n) for n in self.names(3)]
          self.runner = ListRunner(self.tmp)

          def run(should_stop, d=dirs[1], code=code, stderr=stderr):
            shutil.rmtree(d)                             # the stock deleter takes the middle segment while rsync runs
            return T.RunResult(code, stderr.format(p=os.path.join(d, "rlog.zst")), False, 1.0)

          self.runner.transfers = [run, _ok()]
          dm = self.daemon()
          self.tick(dm, 10)
          self.assertEqual(self.runner.calls, ["probe", "transfer", "transfer", "probe"])
          self.assertEqual(dm.mem.phase, R.Phase.DONE)
          self.assertIsNone(self.params.d[D.STATS_KEY]["last"]["error"])
          self.assertEqual(self.params.d[D.STATS_KEY]["deleted_before_archive"], 1)           # one count for the one gone segment
          self.assertEqual([ln["seg"] for ln in self.index_lines()], [3, 5])
          self.assertEqual(self.marks.marked, self.files_of(dirs[0]) | self.files_of(dirs[2]))
          retry_list = self.runner.sent[2][1]
          self.assertEqual(len(retry_list), 4 + 1)                                              # only the two live segments + the index
          self.assertFalse(any(self.names(3)[1] in ln for ln in retry_list))
          self.assertEqual(self.params.d[D.STATS_KEY]["segments"], 2)
        finally:
          shutil.rmtree(self.tmp, ignore_errors=True)

  def setUp_dirs(self):
    """a fresh temp tree for a subTest (the class setUp built the first one)"""
    self.clock = Clock()
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    os.makedirs(self.log_root)
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    self.files.ensure_dir()
    self.params = FakeParams({D.ENABLED_KEY: True, D.QCAMERA_KEY: True, D.DESTINATION_KEY: DEST, "DongleId": "0123456789abcdef",
                              "GitCommit": "dd139d2198aa"})
    self.sm = FakeSM(self.clock)
    self.env = FakeEnv(self.files)
    self.runner = FakeRunner()
    self.marks = A.DictMarkStore()
    A.write_allowed_networks(self.files.networks, ["home"])

  def test_exit_24_with_every_file_still_there_counts_once_and_retries_nothing(self):
    try:
      self.trusted()
      self.with_key()
      for n in self.names(3):
        self.segment(n)
      self.runner.transfers = [T.RunResult(24, "file has vanished", False, 1.0)]
      dm = self.daemon()
      self.tick(dm, 10)
      self.assertEqual(self.runner.calls, ["probe", "transfer", "probe"])
      self.assertEqual(self.marks.marked, set())
      self.assertEqual(self.params.d[D.STATS_KEY]["deleted_before_archive"], 1)
      self.assertEqual(dm.mem.phase, R.Phase.DONE)
      self.assertIsNone(self.params.d[D.STATS_KEY]["last"]["error"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_delete_after_upload_runs_per_segment_only_after_exit_0(self):
    try:
      self.trusted()
      self.with_key()
      self.params.d[D.DELETE_KEY] = True
      for n in self.names(3):
        self.segment(n)
      during = []

      def run(should_stop):
        self.feed(self.runner, f"{self.names(3)[0]}/rlog.zst", f"{self.names(3)[2]}/rlog.zst")
        should_stop()
        during.append(sorted(os.listdir(self.log_root)))   # a segment the counter shows as done is NOT deleted yet
        return _ok()

      self.runner.transfers = [run]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(during, [self.names(3)])
      self.assertEqual(sorted(os.listdir(self.log_root)), [])
      stats = self.params.d[D.STATS_KEY]
      self.assertEqual((stats["segments"], stats["deleted_after_archive"]), (3, 3))
      self.assertEqual([e["segments"] for e in self.log.named("log_archive_deleted")], [1, 1, 1])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_a_failed_chunk_deletes_nothing(self):
    try:
      self.trusted()
      self.with_key()
      self.params.d[D.DELETE_KEY] = True
      for n in self.names(3):
        self.segment(n)
      self.runner.transfers = [T.RunResult(23, 'rsync: mkstemp "/inbox/x" failed: Permission denied (13)', False, 1.0)]
      dm = self.logged()
      self.tick(dm, 10)
      self.assertEqual(sorted(os.listdir(self.log_root)), self.names(3))
      self.assertNotIn("deleted_after_archive", self.params.d[D.STATS_KEY])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_the_live_segment_of_a_chunk_is_still_never_deleted(self):
    try:
      self.trusted()
      self.with_key()
      self.params.d[D.DELETE_KEY] = True
      names = [f"{self.ROUTE}--{i}" for i in (3, 4)]
      for n in names:
        self.segment(n)
      self.sm.park()
      self.params.d["CurrentRoute"] = self.ROUTE
      dm = self.logged()
      self.tick(dm, 10)
      # the newest segment of the live route stays on the device (it may still be written); the older one is archived and deleted
      self.assertIn(names[-1], os.listdir(self.log_root))
      self.assertNotIn(names[0], os.listdir(self.log_root))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestInstanceLock(unittest.TestCase):
  """HL-FEAT(log-archive): one watcher at a time (DL-7)."""
  def test_second_watcher_is_refused(self):
    tmp = tempfile.mkdtemp()
    try:
      p = os.path.join(tmp, "shm", "watcher.lock")
      a = D.acquire_instance_lock(p)
      self.assertGreaterEqual(a, 0)
      self.assertIsNone(D.acquire_instance_lock(p))
      os.close(a)
      b = D.acquire_instance_lock(p)
      self.assertGreaterEqual(b, 0)
      os.close(b)
      self.assertEqual(D.acquire_instance_lock(os.path.join(p, "x", "watcher.lock")), -1)
    finally:
      shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
  unittest.main()
