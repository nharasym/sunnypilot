"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): tests of the watcher loop (log_archived.LogArchiveDaemon) with fakes for Params, SubMaster, the rsync
runner and the device environment: a whole bench session, a drive-off stopping the child within one tick, the 3 s Park wait
starting the rules pass at once, requests consumed within one tick (test, first contact, trust), status writes on every phase
change, the failure / back-off and vanished paths, the stop check's own exception, keygen at the first start, no SSID in the
state, and the child killed on KeyboardInterrupt. Plain unittest, instance setUp only, temp dirs removed in each test's finally;
no cereal, no Params, no raylib.
"""
import base64
import json
import os
import shutil
import tempfile
import unittest
from types import SimpleNamespace

from openpilot.sunnypilot.log_archive import archiver as A
from openpilot.sunnypilot.log_archive import log_archived as D
from openpilot.sunnypilot.log_archive import rules as R
from openpilot.sunnypilot.log_archive import transport as T

HOST = "192.168.2.50"
DEST = f"comma-archive@{HOST}:/inbox"
HOST_LINE = f"{HOST} ssh-ed25519 " + base64.b64encode(b"\x00\x00\x00\x0bssh-ed25519" + b"h" * 36).decode()
PUB_LINE = "ssh-ed25519 " + base64.b64encode(b"\x00\x00\x00\x0bssh-ed25519" + b"k" * 36).decode() + " hihy-archive-60995ab70d87ca2e"
SEG1 = "000001a7--ed20da60da--3"
SEG2 = "000001a7--ed20da60da--4"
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
    self.keyscan_line = HOST_LINE
    self.tcp_ok = True
    self.keygens: list[tuple] = []
    self.keyscans = 0

  def network(self):
    return self.net

  def ssid(self):
    return self.current

  def iface_ipv4(self, iface):
    return "192.168.2.31"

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

  def run(self, argv, should_stop=lambda: False):
    kind = "probe" if "--ignore-times" in argv else "transfer"
    self.calls.append(kind)
    if kind == "probe":
      return self.probe_result
    r = self.transfers.pop(0) if self.transfers else _ok()
    return r(should_stop) if callable(r) else r

  def abort(self):
    self.aborts += 1


class _Base(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.clock = Clock()
    self.log_root = os.path.join(self.tmp, "media", "0", "realdata")
    os.makedirs(self.log_root)
    self.files = A.ArchiveFiles(os.path.join(self.tmp, "hihy", "log_archive"))
    self.files.ensure_dir()
    self.params = FakeParams({D.ENABLED_KEY: True, D.QCAMERA_KEY: True, D.DESTINATION_KEY: DEST, "DongleId": "60995ab70d87ca2e",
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
      self.assertEqual([(ln["route"], ln["seg"]) for ln in self.index_lines()], [("000001a7--ed20da60da", 3)])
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
      for name in (SEG1, SEG2, "000001a7--ed20da60da--5"):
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
      self.assertEqual(self.env.keygens[0][1], "hihy-archive-60995ab70d87ca2e")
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


if __name__ == "__main__":
  unittest.main()
