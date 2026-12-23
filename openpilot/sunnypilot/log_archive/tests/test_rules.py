"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): the pure decision layer (rules.py) and its texts (status_text.py), plan 4.2. One method per line of the
decision tables in 1.6 where the case is its own rule, subTest loops for the table-shaped groups. Stdlib + the two pure modules
only: no Params, no messaging, no raylib, no files.
"""
import base64
import dataclasses
import hashlib
import hmac
import json
import unittest

from openpilot.sunnypilot.log_archive import rules, status_text
from openpilot.sunnypilot.log_archive.rules import Code, Inputs, Memory, Phase, Reason

HOST = "192.168.2.50"
DEST = f"comma-archive@{HOST}:/"
KEY_BLOB = base64.b64encode(b"\x00\x00\x00\x0bssh-ed25519\x00\x00\x00\x20" + bytes(range(32))).decode()
KNOWN = f"{HOST} ssh-ed25519 {KEY_BLOB}\n"
SSID = "hihy-test-ssid-7f3a"
WALL = 1_765_600_000.0  # the wall clock the UI compares ts with


def _bench(**kw) -> Inputs:
  """bench: offroad, no ignition, on the allowed Wi-Fi, configured, something pending, cool"""
  base = {"now": 1000.0, "enabled": True, "destination": DEST, "allowed": (SSID,), "key_present": True, "known_hosts": KNOWN,
          "binaries_ok": True, "device_fresh": True, "started": False, "ignition": False, "network": "wifi", "ssid": SSID,
          "pending_segments": 14, "pending_bytes": 210_000_000, "thermal": "ok"}
  base.update(kw)
  return Inputs(**base)


def _car(**kw) -> Inputs:
  """car on (READY), in Park, standing still, the counter at PARK_TICKS"""
  base = {"started": True, "ignition": True, "car_fresh": True, "car_valid": True, "gear_park": True, "standstill": True,
          "park_ticks": rules.PARK_TICKS}
  base.update(kw)
  return _bench(**base)


def _start(inp: Inputs, mem: Memory | None = None) -> rules.Decision:
  """one rules pass; when it asks for a probe, answer ok and decide again (the daemon's sequence)"""
  d = rules.decide(inp, mem or Memory())
  if d.probe:
    d = rules.decide(inp, rules.on_probe(d.mem, Code.OK, inp.now))
  return d


def _state(inp: Inputs, mem: Memory | None = None, **kw) -> dict:
  d = rules.decide(inp, mem or Memory())
  return rules.build_state(d.mem, inp, ts=WALL, **kw)


def _row(inp: Inputs, mem: Memory | None = None) -> str:
  return status_text.page_lines(_state(inp, mem), WALL + 1)[0]


def _transferring(inp: Inputs) -> Memory:
  d = _start(inp)
  assert d.start and d.mem.phase == Phase.TRANSFERRING
  return d.mem


class TestUploads(unittest.TestCase):
  def test_bench_uploads(self):
    d = rules.decide(_bench(), Memory())
    self.assertTrue(d.probe)
    self.assertEqual(d.phase, Phase.PROBING)
    d = rules.decide(_bench(), rules.on_probe(d.mem, Code.OK, 1000.0))
    self.assertTrue(d.start)
    self.assertEqual(d.mem.phase, Phase.TRANSFERRING)
    self.assertIs(d.mem.session_started, False)

  def test_car_in_park_three_ticks_uploads(self):
    d = _start(_car())
    self.assertTrue(d.start)
    self.assertIs(d.mem.session_started, True)

  def test_ignition_off_on_power_uploads(self):
    # B3: in the car, device powered, ignition off = the bench rule
    self.assertTrue(rules.parked_offroad(_bench(ignition=False)))
    self.assertTrue(_start(_bench(ignition=False)).start)


class TestDoesNotUpload(unittest.TestCase):
  def _blocked(self, inp, phase, reason, text):
    d = _start(inp)
    self.assertFalse(d.start)
    self.assertFalse(d.probe)
    self.assertEqual((d.phase, d.reason), (phase, reason))
    self.assertEqual(_row(inp), text)

  def test_case01_driving(self):
    self._blocked(_car(standstill=False, gear_park=False, park_ticks=0), Phase.WAITING, Reason.DRIVING, "waiting: driving")

  def test_case02_stopped_in_drive(self):
    self._blocked(_car(gear_park=False, park_ticks=0), Phase.WAITING, Reason.NOT_IN_PARK, "waiting: not in Park")

  def test_case03_park_settling(self):
    self._blocked(_car(park_ticks=rules.PARK_TICKS - 1), Phase.WAITING, Reason.SETTLING, "waiting: parked, settling")

  def test_case04_stale_or_invalid_car_data(self):
    for kw in ({"car_fresh": False}, {"car_valid": False}):
      with self.subTest(**kw):
        self._blocked(_car(**kw), Phase.WAITING, Reason.NO_CAR_DATA, "waiting: no car data")

  def test_case05_ignition_on_not_started(self):
    self._blocked(_bench(ignition=True), Phase.WAITING, Reason.IGNITION_NO_CAR_DATA, "waiting: ignition on, no car data")

  def test_case06_device_state_silent(self):
    self._blocked(_bench(device_fresh=False), Phase.WAITING, Reason.STARTING, "waiting: starting")
    self._blocked(_bench(ignition=None), Phase.WAITING, Reason.STARTING, "waiting: starting")

  def test_case07_cellular(self):
    self._blocked(_bench(network="cell4G", ssid=None), Phase.WAITING, Reason.NOT_WIFI_CELL, "waiting: not on Wi-Fi (cellular)")

  def test_case08_wifi_not_allowed(self):
    self._blocked(_bench(ssid="dealership"), Phase.WAITING, Reason.WIFI_NOT_CHOSEN, "waiting: not on a chosen Wi-Fi")

  def test_case08_ssid_empty(self):
    self._blocked(_bench(ssid=None), Phase.WAITING, Reason.WIFI_NOT_CHOSEN, "waiting: not on a chosen Wi-Fi")
    self.assertIsNone(rules.normalize_ssid(""))

  def test_case09_21_no_default_route(self):
    # own hotspot only, or associated without an address yet: no default route reads 'none'; an unreadable type fails closed
    for net in ("none", None):
      with self.subTest(network=net):
        self._blocked(_bench(network=net), Phase.WAITING, Reason.NOT_WIFI, "waiting: not on Wi-Fi")

  def test_case10_wired(self):
    self._blocked(_bench(network="ethernet"), Phase.WAITING, Reason.NOT_WIFI_WIRED, "waiting: not on Wi-Fi (wired)")

  def test_case16_nothing_pending(self):
    self._blocked(_bench(pending_segments=0, pending_bytes=0), Phase.WAITING, Reason.NOTHING_PENDING, "idle: nothing to archive")

  def test_case18_switch_off(self):
    self._blocked(_bench(enabled=False), Phase.OFF, Reason.SWITCH_OFF, "off: archive switch off")

  def test_case18_no_destination(self):
    self._blocked(_bench(destination=None), Phase.OFF, Reason.NO_DESTINATION, "off: no destination")
    self._blocked(_bench(destination="nonsense"), Phase.OFF, Reason.DESTINATION_INVALID, "off: destination not valid")

  def test_case18_no_network_chosen(self):
    self._blocked(_bench(allowed=()), Phase.OFF, Reason.NO_NETWORK, "off: no network chosen")

  def test_case18_no_key(self):
    self._blocked(_bench(key_present=False), Phase.OFF, Reason.NO_KEY, "off: no device key")

  def test_case18_no_trust_line_for_this_host(self):
    self._blocked(_bench(known_hosts=""), Phase.OFF, Reason.NOT_TRUSTED, "off: server not trusted yet")
    self._blocked(_bench(known_hosts=f"10.0.0.9 ssh-ed25519 {KEY_BLOB}\n"), Phase.OFF, Reason.NOT_TRUSTED, "off: server not trusted yet")

  def test_binaries_missing(self):
    self._blocked(_bench(binaries_ok=False, missing_binaries=("rsync",)), Phase.OFF, Reason.BINARIES_MISSING,
                  "off: rsync missing on device")

  def test_case19_device_hot(self):
    for thermal in ("overheated", "critical", None):
      with self.subTest(thermal=thermal):
        self._blocked(_bench(thermal=thermal), Phase.PAUSED, Reason.DEVICE_HOT, "paused: device hot")

  def test_case22_watcher_not_running(self):
    state = _state(_bench())
    lines = status_text.page_lines(state, WALL + rules.STALE_UI_S + 1)
    self.assertEqual(lines, ("watcher not running (reboot)", ""))
    self.assertTrue(status_text.is_stale(state, WALL + rules.STALE_UI_S + 1))
    self.assertFalse(status_text.is_stale(state, WALL + rules.STALE_UI_S - 1))
    self.assertTrue(status_text.is_stale(None, WALL))
    self.assertIsNone(status_text.pill_text(None, WALL))

  def test_server_codes_are_waiting_rows(self):
    rows = {Code.UNREACHABLE: "waiting: server not answering", Code.HOST_KEY_CHANGED: "refusing: server key changed",
            Code.AUTH_FAILED: "waiting: key not accepted on server", Code.SERVER_REFUSED_RSYNC: "waiting: server refused rsync",
            Code.NOT_WRITABLE: "waiting: server folder not writable"}
    for code, text in rows.items():
      with self.subTest(code=code):
        mem = rules.on_probe(rules.decide(_bench(), Memory()).mem, code, 1000.0, HOST)
        self.assertEqual((mem.phase, mem.reason), (Phase.WAITING, code))
        self.assertEqual(status_text.page_lines(rules.build_state(mem, _bench(), ts=WALL), WALL)[0], text)


class TestDebounce(unittest.TestCase):
  def test_constants(self):
    self.assertEqual((rules.PARK_TICKS, rules.RULES_EVERY_TICKS, rules.QUIET_S, rules.CONNECT_S), (3, 10, 10, 5))
    self.assertEqual((rules.BACKOFF_SSH_S, rules.STALE_UI_S, rules.HOLD_S), (60, 30, 6))
    self.assertLess(rules.HEARTBEAT_S + 2 * rules.TICK_S, rules.STALE_UI_S)

  def test_zero_one_two_three_starts(self):
    ticks, seen = 0, []
    for _ in range(3):
      ticks = rules.update_park_ticks(ticks, rules.park_now_of(True, True, True, True, True))
      seen.append((ticks, _start(_car(park_ticks=ticks)).start))
    self.assertEqual(seen, [(1, False), (2, False), (3, True)])

  def test_no_start_at_two(self):
    d = _start(_car(park_ticks=2))
    self.assertFalse(d.start)
    self.assertEqual(d.reason, Reason.SETTLING)

  def test_reset_on_drive_tick(self):
    self.assertEqual(rules.update_park_ticks(2, rules.park_now_of(True, True, True, False, True)), 0)
    self.assertEqual(rules.update_park_ticks(3, rules.park_now_of(True, True, True, True, False)), 0)
    self.assertEqual(rules.update_park_ticks(3, True), 3)  # saturates

  def test_stale_car_state_resets(self):
    self.assertEqual(rules.update_park_ticks(2, rules.park_now_of(True, False, True, True, True)), 0)
    self.assertEqual(rules.update_park_ticks(2, rules.park_now_of(True, True, False, True, True)), 0)
    self.assertEqual(rules.update_park_ticks(2, rules.park_now_of(False, True, True, True, True)), 0)

  def test_rules_pass_on_reaching_three(self):
    self.assertTrue(rules.rules_pass_due(10, 0, 0))
    self.assertTrue(rules.rules_pass_due(20, 3, 3))
    self.assertFalse(rules.rules_pass_due(11, 1, 2))
    self.assertTrue(rules.rules_pass_due(12, 2, 3))   # the counter just reached PARK_TICKS: run now, not at tick 20
    self.assertFalse(rules.rules_pass_due(13, 3, 3))


class TestStopConditions(unittest.TestCase):
  def test_stops_on_each_condition(self):
    car = _car()
    mem = _transferring(car)
    cases = {
      "gear leaves park": (car, {"gear_park": False}, Reason.CAR_MOVING),
      "standstill false": (car, {"standstill": False}, Reason.CAR_MOVING),
      "started flips off": (car, {"started": False}, Reason.CAR_OFF),
      "car data stale": (car, {"car_fresh": False}, Reason.NO_DATA),
      "network leaves wifi": (car, {"network": "cell4G"}, Reason.NETWORK_LOST),
      "ssid changes": (car, {"ssid": "other"}, Reason.NETWORK_LOST),
      "thermal leaves ok": (car, {"thermal": "overheated"}, Reason.DEVICE_HOT),
      "switch off": (car, {"enabled": False}, Reason.SWITCH_OFF),
    }
    for name, (base, change, reason) in cases.items():
      with self.subTest(name):
        d = rules.decide(dataclasses.replace(base, **change), mem)
        self.assertTrue(d.stop)
        self.assertEqual((d.phase, d.reason), (Phase.STOPPED, reason))
        self.assertEqual(d.mem.hold_until, base.now + rules.HOLD_S)

  def test_bench_session_stops_when_car_starts(self):
    mem = _transferring(_bench())
    for change in ({"started": True}, {"ignition": True}, {"ignition": None}):
      with self.subTest(**change):
        d = rules.decide(_bench(**change), mem)
        self.assertTrue(d.stop)
        self.assertEqual(d.reason, Reason.CAR_STARTED)

  def test_keeps_running_while_parked(self):
    mem = _transferring(_car())
    d = rules.decide(_car(park_ticks=0), mem)  # the stop check reads the instant park state, not the debounce
    self.assertFalse(d.stop)
    self.assertEqual(d.mem, mem)
    self.assertFalse(d.changed)

  def test_failed_probe_or_empty_queue_never_stops(self):
    mem = dataclasses.replace(_transferring(_bench()), probe_code=Code.UNREACHABLE, probe_ts=999.0)
    d = rules.decide(_bench(pending_segments=0, known_hosts="", destination=None, key_present=False), mem)
    self.assertFalse(d.stop)
    self.assertEqual(d.phase, Phase.TRANSFERRING)

  def test_stop_check_isolation(self):
    # every non-stop field at its fail-closed default (the reads raised); the stop facts say: driving off
    mem = _transferring(_car())
    inp = Inputs(now=1001.0, enabled=True, device_fresh=True, started=True, ignition=True, car_fresh=True, car_valid=True,
                 gear_park=False, standstill=False, network="wifi", ssid=SSID, allowed=(SSID,), thermal="ok")
    d = rules.decide(inp, mem)
    self.assertTrue(d.stop)
    self.assertEqual(d.reason, Reason.CAR_MOVING)

  def test_sentinel_never_starts(self):
    for mem in (Memory(), dataclasses.replace(Memory(), armed=True), rules.on_probe(Memory(), Code.OK, 0.0)):
      with self.subTest(mem=mem):
        d = rules.decide(Inputs(), mem)
        self.assertFalse(d.start)
        self.assertFalse(d.probe)
        self.assertEqual(d.phase, Phase.OFF)
    self.assertFalse(rules.parked(Inputs()))
    self.assertIsNotNone(rules.request_blocker(Inputs()))

  def test_hold_then_waiting(self):
    mem = _transferring(_car())
    stopped = rules.decide(_car(standstill=False, gear_park=False), mem).mem
    held = rules.decide(_car(now=1003.0, standstill=False, gear_park=False, park_ticks=0), stopped)
    self.assertEqual(held.phase, Phase.STOPPED)
    after = rules.decide(_car(now=1000.0 + rules.HOLD_S, standstill=False, gear_park=False, park_ticks=0), stopped)
    self.assertEqual((after.phase, after.reason), (Phase.WAITING, Reason.DRIVING))
    self.assertEqual(after.mem.seq, stopped.seq + 1)


class TestProbeRetry(unittest.TestCase):
  def _failed(self, code, at=1000.0):
    return rules.on_probe(rules.decide(_bench(now=at), Memory()).mem, code, at, HOST)

  def test_first_probe_immediate(self):
    d = rules.decide(_bench(), Memory())
    self.assertTrue(d.probe)
    self.assertTrue(rules.probe_due(Memory(), 0.0))

  def test_unreachable_reprobes_next_pass(self):
    mem = self._failed(Code.UNREACHABLE)
    self.assertEqual(mem.reason, Code.UNREACHABLE)
    self.assertTrue(rules.decide(_bench(now=1000.0 + rules.RULES_EVERY_TICKS), mem).probe)

  def test_ssh_level_waits_backoff(self):
    for code in (Code.AUTH_FAILED, Code.HOST_KEY_CHANGED, Code.SERVER_REFUSED_RSYNC, Code.NOT_WRITABLE, Code.NO_ED25519, Code.OTHER):
      with self.subTest(code=code):
        mem = self._failed(code)
        d = rules.decide(_bench(now=1000.0 + rules.BACKOFF_SSH_S - 1), mem)
        self.assertFalse(d.probe)
        self.assertEqual((d.phase, d.reason), (Phase.WAITING, code))
        self.assertTrue(rules.decide(_bench(now=1000.0 + rules.BACKOFF_SSH_S), mem).probe)

  def test_test_request_probes_in_either_tier(self):
    for code in (Code.UNREACHABLE, Code.AUTH_FAILED):
      with self.subTest(code=code):
        self.assertTrue(rules.probe_due(self._failed(code), 1001.0, test=True))
    # a test runs with the switch off and before trust, but only on a chosen Wi-Fi and with a key and a destination
    self.assertIsNone(rules.request_blocker(_bench(enabled=False, known_hosts="")))
    self.assertEqual(rules.request_blocker(_bench(ssid="other")), (Reason.WIFI_NOT_CHOSEN, None))
    self.assertEqual(rules.request_blocker(_bench(key_present=False)), (Reason.NO_KEY, None))

  def test_host_key_changed_never_retrusts(self):
    mem = self._failed(Code.HOST_KEY_CHANGED)
    inp = _bench(now=1000.0 + rules.BACKOFF_SSH_S)
    d = rules.decide(inp, mem)
    self.assertTrue(d.probe)                   # the retry only re-probes
    self.assertEqual(inp.known_hosts, KNOWN)   # nothing in the decision touches known_hosts
    self.assertFalse(rules.trust_allowed("SHA256:x", None))
    self.assertFalse(rules.trust_allowed("SHA256:x", {"fingerprint": "SHA256:y", "line": "h ssh-ed25519 AAAA"}))
    self.assertTrue(rules.trust_allowed("SHA256:y", {"fingerprint": "SHA256:y", "line": "h ssh-ed25519 AAAA"}))

  def test_exit24_sets_no_backoff(self):
    mem = _transferring(_bench())
    self.assertEqual(rules.on_failure(mem, Code.SOURCE_VANISHED, 1001.0), mem)
    self.assertEqual(rules.on_failure(mem, Code.ABORTED, 1001.0), mem)

  def test_transfer_failure_enters_error_then_tier(self):
    mem = rules.on_failure(_transferring(_bench()), Code.NOT_WRITABLE, 1001.0, HOST)
    self.assertEqual((mem.phase, mem.reason), (Phase.ERROR, Code.NOT_WRITABLE))
    self.assertEqual(rules.decide(_bench(now=1003.0), mem).phase, Phase.ERROR)          # held
    d = rules.decide(_bench(now=1001.0 + rules.HOLD_S), mem)
    self.assertEqual((d.phase, d.reason, d.probe), (Phase.WAITING, Code.NOT_WRITABLE, False))
    self.assertTrue(rules.decide(_bench(now=1001.0 + rules.BACKOFF_SSH_S), mem).probe)
    done = rules.on_done(_transferring(_bench()), 1002.0)
    self.assertEqual(done.phase, Phase.DONE)


class TestDestination(unittest.TestCase):
  def test_valid(self):
    self.assertEqual(rules.parse_destination("user@192.168.2.50:/"), rules.Destination("user", "192.168.2.50", None, "/"))
    d = rules.parse_destination("comma-archive@nas.lan:2222:/inbox")
    self.assertEqual((d.user, d.host, d.port, d.path, d.target), ("comma-archive", "nas.lan", 2222, "/inbox", "comma-archive@nas.lan:/inbox"))

  def test_identity_is_user_host_port_and_path(self):   # HL-FIX(log-archive-dest-scope)
    def ident(t):
      return rules.dest_identity(rules.parse_destination(t))
    self.assertEqual(ident("comma-archive@nas.lan:/inbox"), "comma-archive@nas.lan:22:/inbox")
    self.assertEqual(ident("comma-archive@nas.lan:22:/inbox/"), ident("comma-archive@nas.lan:/inbox"))   # port 22 = none, trailing slash ignored
    self.assertEqual(ident("u@h:/"), "u@h:22:/")
    for other in ("comma-archive@nas.lan:/other", "other@nas.lan:/inbox", "comma-archive@nas.lan:2222:/inbox", "comma-archive@nas2.lan:/inbox"):
      self.assertNotEqual(ident(other), ident("comma-archive@nas.lan:/inbox"), other)

  def test_invalid(self):
    for text in ("", None, "host:/x", "user@host", "user@host:inbox", "user@host:0:/x", "user@host:70000:/x", "user@ho st:/x",
                 "user@host:/in box", "-oProxyCommand=x@host:/", "user@-host:/", "user@host:/x;rm", "user@host:22:33:/x"):
      with self.subTest(text=text):
        self.assertFalse(rules.destination_valid(text))

  def test_dialog_validator_accepts_empty(self):
    self.assertTrue(rules.dialog_text_valid(""))
    self.assertTrue(rules.dialog_text_valid(DEST))
    self.assertFalse(rules.dialog_text_valid("nonsense"))


class TestSsid(unittest.TestCase):
  def test_plain_ascii(self):
    self.assertEqual(rules.normalize_ssid("home"), "home")

  def test_escaped_space_and_quote(self):
    self.assertEqual(rules.normalize_ssid("my\\x20net"), "my net")
    self.assertEqual(rules.normalize_ssid('a\\"b\\\\c'), 'a"b\\c')

  def test_non_ascii_survives(self):
    self.assertEqual(rules.normalize_ssid("caf\\xc3\\xa9"), "café")
    self.assertEqual(rules.normalize_ssid("café"), "café")
    self.assertEqual(rules.normalize_ssid("bad\\xff"), "bad\\xff")  # invalid UTF-8 stays distinct and printable

  def test_empty_not_allowed(self):
    for raw in ("", None):
      with self.subTest(raw=raw):
        self.assertIsNone(rules.normalize_ssid(raw))
    self.assertFalse(rules.ssid_allowed(_bench(ssid=None, allowed=("",))))

  def test_keyfile_ssid(self):
    self.assertEqual(rules.keyfile_ssid("[connection]\nid=x\nssid=nope\n[wifi]\nmode=infrastructure\nssid=home\n"), "home")
    self.assertEqual(rules.keyfile_ssid("[wifi]\nssid=99;97;102;195;169;\n"), "café")
    self.assertEqual(rules.keyfile_ssid("[wifi]\nssid=\\smy net\n"), " my net")
    self.assertIsNone(rules.keyfile_ssid("[ethernet]\nmtu=1500\n"))
    self.assertEqual(rules.keyfile_ssid("[wifi]\nssid=my net\n"), rules.normalize_ssid("my\\x20net"))  # both sources agree


class TestFingerprint(unittest.TestCase):
  def test_matches_hashlib(self):
    blob = base64.b64decode(KEY_BLOB)
    want = "SHA256:" + base64.b64encode(hashlib.sha256(blob).digest()).decode().rstrip("=")
    self.assertEqual(rules.fingerprint_of_key_line(f"ssh-ed25519 {KEY_BLOB} hihy-archive-60995ab70d87ca2e"), want)
    self.assertEqual(rules.fingerprint_of_key_line(f"{HOST} ssh-ed25519 {KEY_BLOB}"), want)  # known_hosts / keyscan shape
    self.assertNotIn("=", want)

  def test_garbage(self):
    for line in ("", None, "ssh-ed25519", "ssh-ed25519 !!!notbase64", "no key here at all"):
      with self.subTest(line=line):
        self.assertIsNone(rules.fingerprint_of_key_line(line))
    self.assertEqual(status_text.short_fingerprint("SHA256:abcdefghijkl"), "SHA256:abcdefgh")


class TestHostKnown(unittest.TestCase):
  def test_per_host_and_port(self):
    other = f"10.0.0.9 ssh-ed25519 {KEY_BLOB}\n"
    ported = f"[{HOST}]:2222 ssh-ed25519 {KEY_BLOB}\n"
    cases = [
      (KNOWN, HOST, None, True), (KNOWN, HOST, 22, True), (KNOWN, HOST, 2222, False),
      (ported, HOST, 2222, True), (ported, HOST, None, False),
      (other, HOST, None, False), ("", HOST, None, False),
      ("# " + KNOWN, HOST, None, False), ("@revoked " + KNOWN, HOST, None, False),
      (f"nas.lan,{HOST} ssh-ed25519 {KEY_BLOB}\n", HOST, None, True), (f"NAS.lan ssh-ed25519 {KEY_BLOB}\n", "nas.lan", None, True),
    ]
    for text, host, port, want in cases:
      with self.subTest(text=text[:30], port=port):
        self.assertEqual(rules.host_known(text, host, port), want)

  def test_hashed_line(self):
    salt = bytes(range(20))
    digest = hmac.new(salt, HOST.encode(), hashlib.sha1).digest()
    line = f"|1|{base64.b64encode(salt).decode()}|{base64.b64encode(digest).decode()} ssh-ed25519 {KEY_BLOB}\n"
    self.assertTrue(rules.host_known(line, HOST, None))
    self.assertFalse(rules.host_known(line, "10.0.0.9", None))


class TestClassification(unittest.TestCase):
  def test_table(self):
    rows = [
      (0, "", False, Code.OK),
      (0, "Warning: Permanently added", False, Code.OK),
      (255, "No ED25519 host key is known for 192.168.2.50 and you have requested strict checking.\nHost key verification failed.",
       False, Code.HOST_KEY_UNKNOWN),
      (255, "@@@ WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED! @@@", True, Code.HOST_KEY_CHANGED),
      (255, "Unable to negotiate with 192.168.2.50 port 22: no matching host key type found. Their offer: ssh-rsa", False,
       Code.NO_ED25519),
      (255, "comma-archive@192.168.2.50: Permission denied (publickey).", True, Code.AUTH_FAILED),
      (255, "ssh: connect to host 192.168.2.50 port 22: Connection refused", True, Code.UNREACHABLE),
      (255, "ssh: connect to host 192.168.2.50 port 22: Connection timed out", True, Code.UNREACHABLE),
      (255, "ssh: connect to host 192.168.2.50 port 22: No route to host", True, Code.UNREACHABLE),
      (255, "ssh: Could not resolve hostname nas.lan: Name or service not known", True, Code.UNREACHABLE),
      (255, "ssh: connect to host 192.168.2.50 port 22: Network is unreachable", True, Code.UNREACHABLE),
      (30, "", True, Code.UNREACHABLE),
      (10, "", True, Code.UNREACHABLE),
      (1, "rrsync error: option -I has been disabled on this server", True, Code.SERVER_REFUSED_RSYNC),
      (12, "bash: rsync: command not found", True, Code.SERVER_REFUSED_RSYNC),
      (2, "", True, Code.SERVER_REFUSED_RSYNC),
      (5, "", True, Code.SERVER_REFUSED_RSYNC),
      (12, "", True, Code.SERVER_REFUSED_RSYNC),
      (23, 'rsync: mkstemp "/inbox/.rlog.zst.abc" failed: Permission denied (13)', True, Code.NOT_WRITABLE),
      (11, "rsync: write failed on \"/inbox/x\": No space left on device (28)", True, Code.NOT_WRITABLE),
      (23, "Read-only file system", True, Code.NOT_WRITABLE),
      (23, "something else", True, Code.OTHER),
      (11, "", True, Code.OTHER),
      (24, "file has vanished: \"/data/media/0/realdata/x/rlog.zst\"", True, Code.SOURCE_VANISHED),
      (20, "rsync error: received SIGINT, SIGTERM, or SIGHUP (code 20)", True, Code.ABORTED),
      (-15, "", True, Code.ABORTED),
      (None, "", True, Code.ABORTED),
      (255, "kex_exchange_identification: read: Connection reset by peer", True, Code.OTHER),
    ]
    for exit_code, stderr, known, want in rows:
      with self.subTest(exit=exit_code, stderr=stderr[:40]):
        self.assertEqual(rules.classify_result(exit_code, stderr, known), want)

  def test_host_key_cases_by_host_known(self):
    err = "Host key verification failed."
    self.assertEqual(rules.classify_result(255, err, False), Code.HOST_KEY_UNKNOWN)
    self.assertEqual(rules.classify_result(255, err, True), Code.HOST_KEY_CHANGED)

  def test_every_code_has_a_text(self):
    for code in Code.ALL:
      with self.subTest(code=code):
        self.assertTrue(status_text.code_text(code))
        self.assertTrue(status_text.failure_text(code).startswith("archive stopped: "))
    self.assertEqual(status_text.code_text(Code.OK), "connected: folder writable")
    self.assertEqual(status_text.code_text(Code.HOST_KEY_UNKNOWN), "server not trusted yet: compare and trust")
    self.assertEqual(status_text.failure_text(Code.UNREACHABLE), "archive stopped: server not answering")

  def test_error_detail(self):
    self.assertEqual(rules.error_detail(Code.AUTH_FAILED, "Permission denied (publickey).", HOST), HOST)
    self.assertEqual(rules.error_detail(Code.OTHER, "\n  x" * 1 + "y" * 200, HOST), ("x" + "y" * 200)[:rules.DETAIL_MAX])
    self.assertIsNone(rules.error_detail(Code.OTHER, "", HOST))


class TestStatusText(unittest.TestCase):
  def _s(self, phase, seq, **kw):
    s = {"v": 1, "seq": seq, "ts": WALL, "phase": phase, "reason": None, "detail": None, "host": HOST,
         "transfer": {"n": 3, "total": 14, "bytes_total": 210_000_000, "eta_s": 125},
         "last": {"ok_ts": WALL - 7200, "segments": 14, "bytes": 210_000_000},
         "pending": {"segments": 192, "bytes": 1_900_000_000, "deleted_before_archive": 0}}
    s.update(kw)
    return s

  def _pill(self, phase, pending=192, **kw):
    s = self._s(phase, 9, **kw)
    s["pending"] = {"segments": pending, "bytes": 0, "deleted_before_archive": 0}
    return status_text.pill_view(s, WALL)

  def test_pill_shows_progress_in_white_while_transferring(self):
    self.assertEqual(self._pill("transferring"), ("archive 3/14", status_text.PILL_PENDING))

  def test_pill_counts_what_is_left_in_white_while_it_waits(self):
    for phase, reason in (("waiting", Reason.DRIVING), ("waiting", Reason.WIFI_NOT_CHOSEN), ("probing", None),
                          ("paused", Reason.DEVICE_HOT), ("stopped", Reason.CAR_MOVING)):
      self.assertEqual(self._pill(phase, reason=reason), ("192 to archive", status_text.PILL_PENDING), (phase, reason))

  def test_pill_is_green_when_nothing_is_left(self):
    self.assertEqual(self._pill("waiting", 0, reason=Reason.NOTHING_PENDING), ("archived", status_text.PILL_DONE))
    self.assertEqual(self._pill("waiting", 0, reason=Reason.DRIVING), ("archived", status_text.PILL_DONE))
    self.assertEqual(self._pill("done", 0), ("archived", status_text.PILL_DONE))

  def test_pill_is_red_while_a_batch_failure_is_held(self):
    self.assertEqual(self._pill("error", reason=Code.NOT_WRITABLE), ("192 to archive", status_text.PILL_FAILED))
    self.assertEqual(self._pill("error", 0, reason=Code.OTHER), ("archive failed", status_text.PILL_FAILED))

  def test_pill_is_red_while_the_server_check_fails(self):
    for code in (Code.UNREACHABLE, Code.AUTH_FAILED, Code.HOST_KEY_CHANGED):
      self.assertEqual(self._pill("waiting", reason=code), ("192 to archive", status_text.PILL_FAILED), code)

  def test_pill_stays_red_after_a_failed_batch_until_a_session_finishes(self):
    failed = {"ok_ts": WALL - 7200, "segments": 14, "bytes": 1, "error": Code.NOT_WRITABLE, "error_ts": WALL - 60}
    self.assertEqual(self._pill("waiting", reason=Reason.DRIVING, last=failed), ("192 to archive", status_text.PILL_FAILED))
    never_ok = dict(failed, ok_ts=None)
    self.assertEqual(self._pill("waiting", reason=Reason.DRIVING, last=never_ok)[1], status_text.PILL_FAILED)
    healed = dict(failed, ok_ts=WALL - 10)
    self.assertEqual(self._pill("waiting", reason=Reason.DRIVING, last=healed), ("192 to archive", status_text.PILL_PENDING))
    self.assertEqual(self._pill("waiting", 0, reason=Reason.NOTHING_PENDING, last=healed), ("archived", status_text.PILL_DONE))

  def test_pill_shows_progress_not_red_while_a_retry_transfers(self):
    failed = {"ok_ts": None, "segments": 0, "bytes": 0, "error": Code.UNREACHABLE, "error_ts": WALL - 60}
    self.assertEqual(self._pill("transferring", last=failed), ("archive 3/14", status_text.PILL_PENDING))

  def test_pill_is_hidden_when_off_or_the_watcher_is_not_running(self):
    self.assertEqual(self._pill("off", reason=Reason.SWITCH_OFF), (None, None))
    self.assertEqual(self._pill("off", reason=Reason.NO_DESTINATION), (None, None))
    stale = self._s("waiting", 9, reason=Reason.DRIVING)
    self.assertEqual(status_text.pill_view(stale, WALL + rules.STALE_UI_S + 1), (None, None))
    self.assertEqual(status_text.pill_view(None, WALL), (None, None))

  def test_pill_kinds_are_three_different_values(self):
    self.assertEqual((status_text.PILL_DONE, status_text.PILL_FAILED, status_text.PILL_PENDING), ("done", "failed", "pending"))

  def test_pill_is_hidden_for_every_off_reason(self):
    for reason in (Reason.SWITCH_OFF, Reason.BINARIES_MISSING, Reason.NO_KEY, Reason.NO_DESTINATION, Reason.DESTINATION_INVALID,
                   Reason.NO_NETWORK, Reason.NOT_TRUSTED):
      self.assertEqual(self._pill("off", reason=reason), (None, None), reason)

  def test_pill_is_hidden_while_the_watcher_starts(self):
    # no rules pass yet: the count is still 0 with segments on the disk, so neither green nor red
    self.assertEqual(self._pill("waiting", 0, reason=Reason.STARTING), (None, None))
    failed = {"ok_ts": None, "segments": 0, "bytes": 0, "error": Code.OTHER, "error_ts": WALL - 60}
    self.assertEqual(self._pill("waiting", 0, reason=Reason.STARTING, last=failed), (None, None))

  def test_pill_is_hidden_without_a_count_to_trust(self):
    s = self._s("waiting", 9, reason=Reason.DRIVING)
    self.assertEqual(status_text.pill_view(dict(s, v=2), WALL), (None, None))
    self.assertEqual(status_text.pill_view(dict(s, pending=None), WALL), (None, None))
    self.assertEqual(status_text.pill_view(dict(s, pending={"segments": "3"}), WALL), (None, None))
    self.assertEqual(status_text.pill_view(dict(s, pending={"segments": True}), WALL), (None, None))
    self.assertEqual(status_text.pill_view(dict(s, pending={}), WALL), (None, None))

  def test_pill_counts_a_single_segment(self):
    self.assertEqual(self._pill("waiting", 1, reason=Reason.DRIVING), ("1 to archive", status_text.PILL_PENDING))
    self.assertEqual(self._pill("error", 1, reason=Code.OTHER), ("1 to archive", status_text.PILL_FAILED))

  def test_pill_progress_is_clamped(self):
    self.assertEqual(self._pill("transferring", transfer={"n": 0, "total": 14})[0], "archive 1/14")
    self.assertEqual(self._pill("transferring", transfer={"n": 15, "total": 14})[0], "archive 14/14")
    self.assertEqual(self._pill("transferring", transfer={"n": 1, "total": 0})[0], "archive 1/0")
    self.assertEqual(self._pill("transferring", transfer=None)[0], "archive 1/0")

  def test_pill_failure_stamp_edges(self):
    tie = {"ok_ts": WALL - 60, "segments": 14, "bytes": 1, "error": Code.OTHER, "error_ts": WALL - 60}
    self.assertEqual(self._pill("waiting", reason=Reason.DRIVING, last=tie)[1], status_text.PILL_PENDING)
    no_error = {"ok_ts": None, "segments": 0, "bytes": 0, "error": None, "error_ts": WALL - 60}
    self.assertEqual(self._pill("waiting", reason=Reason.DRIVING, last=no_error)[1], status_text.PILL_PENDING)

  def test_pill_done_hold_is_green_even_after_an_older_failure(self):
    failed = {"ok_ts": WALL - 7200, "segments": 14, "bytes": 1, "error": Code.NOT_WRITABLE, "error_ts": WALL - 60}
    self.assertEqual(self._pill("done", 0, last=failed), ("archived", status_text.PILL_DONE))

  def test_pill_a_code_reason_outside_waiting_is_not_a_failure(self):
    self.assertEqual(self._pill("stopped", reason=Code.UNREACHABLE)[1], status_text.PILL_PENDING)

  def test_pill_an_aborted_server_check_is_not_a_failure(self):
    self.assertEqual(self._pill("waiting", reason=Code.ABORTED), ("192 to archive", status_text.PILL_PENDING))
    self.assertEqual(self._pill("waiting", reason=Code.SOURCE_VANISHED), ("192 to archive", status_text.PILL_PENDING))

  def test_pill_an_old_failure_with_nothing_left_is_green(self):
    failed = {"ok_ts": WALL - 7200, "segments": 14, "bytes": 1, "error": Code.NOT_WRITABLE, "error_ts": WALL - 60}
    self.assertEqual(self._pill("waiting", 0, reason=Reason.NOTHING_PENDING, last=failed), ("archived", status_text.PILL_DONE))
    self.assertEqual(self._pill("waiting", 0, reason=Reason.DRIVING, last=failed), ("archived", status_text.PILL_DONE))

  def test_pill_type_sizes_step_down_from_the_normal_one(self):
    self.assertEqual(status_text.PILL_FONTS[0], 26)
    self.assertEqual(list(status_text.PILL_FONTS), sorted(status_text.PILL_FONTS, reverse=True))
    self.assertGreaterEqual(status_text.PILL_FONTS[-1], 20)   # still readable in a 40 px pill

  def test_pill_short_form(self):
    self.assertEqual(status_text.pill_short("406 to archive"), "406")
    self.assertEqual(status_text.pill_short("archive 170/576"), "170/576")
    self.assertEqual(status_text.pill_short("archive failed"), "failed")
    self.assertEqual(status_text.pill_short("archived"), "archived")
    self.assertIsNone(status_text.pill_short(None))

  def test_pill_stays_red_through_the_next_server_check(self):
    t = status_text.PillTracker()
    red = self._s("waiting", 4, reason=Code.UNREACHABLE)
    self.assertEqual(t.update(red, WALL), ("192 to archive", status_text.PILL_FAILED))
    self.assertEqual(t.update(self._s("probing", 5), WALL), ("192 to archive", status_text.PILL_FAILED))
    self.assertEqual(t.update(self._s("probing", 5), WALL), ("192 to archive", status_text.PILL_FAILED))
    self.assertEqual(t.update(self._s("waiting", 6, reason=Code.UNREACHABLE), WALL)[1], status_text.PILL_FAILED)
    self.assertEqual(t.update(self._s("probing", 7), WALL)[1], status_text.PILL_FAILED)
    self.assertEqual(t.update(self._s("transferring", 8), WALL), ("archive 3/14", status_text.PILL_PENDING))

  def test_pill_a_server_check_that_follows_no_failure_is_white(self):
    t = status_text.PillTracker()
    self.assertEqual(t.update(self._s("waiting", 4, reason=Reason.SETTLING), WALL)[1], status_text.PILL_PENDING)
    self.assertEqual(t.update(self._s("probing", 5), WALL)[1], status_text.PILL_PENDING)
    # a red state that was not the one right before this check does not carry over
    self.assertEqual(t.update(self._s("waiting", 6, reason=Code.UNREACHABLE), WALL)[1], status_text.PILL_FAILED)
    self.assertEqual(t.update(self._s("probing", 9), WALL)[1], status_text.PILL_PENDING)
    # and a hidden pill forgets it
    self.assertEqual(t.update(self._s("waiting", 10, reason=Code.UNREACHABLE), WALL)[1], status_text.PILL_FAILED)
    self.assertEqual(t.update(self._s("off", 11, reason=Reason.SWITCH_OFF), WALL), (None, None))
    self.assertEqual(t.update(self._s("probing", 12), WALL)[1], status_text.PILL_PENDING)

  def test_pill_survives_a_broken_last_block(self):
    for last in (None, "x", {"error": Code.OTHER}, {"error": Code.OTHER, "error_ts": "soon", "ok_ts": None}):
      self.assertEqual(self._pill("waiting", reason=Reason.DRIVING, last=last), ("192 to archive", status_text.PILL_PENDING), last)

  def test_entered_transferring_banner_once(self):
    t = status_text.StripTracker()
    self.assertEqual(t.update(self._s("probing", 1), WALL), status_text.EMPTY_VIEW)
    v = t.update(self._s("transferring", 2), WALL)
    self.assertEqual(v.banner, "archiving 14 segments, 0.2 GB to 192.168.2.50")
    self.assertEqual((v.line, v.mode), ("archiving 3 of 14, about 2 min left", "progress"))
    self.assertIsNotNone(t.update(self._s("transferring", 2), WALL + status_text.BANNER_S - 1).banner)
    self.assertIsNone(t.update(self._s("transferring", 2), WALL + status_text.BANNER_S).banner)  # same seq: never again

  def test_entered_done_completion(self):
    t = status_text.StripTracker()
    t.update(self._s("transferring", 2), WALL)
    v = t.update(self._s("done", 3, transfer=None), WALL + 10)
    self.assertEqual((v.line, v.mode, v.banner), ("archived 14 segments, 0.2 GB", "done", None))
    v = t.update(self._s("waiting", 4, reason=Reason.NOTHING_PENDING), WALL + 10 + status_text.LINE_S - 1)
    self.assertEqual(v.mode, "done")  # entering waiting does not cut the completion line
    self.assertEqual(t.update(self._s("waiting", 4), WALL + 10 + status_text.LINE_S), status_text.EMPTY_VIEW)

  def test_entered_error_one_line(self):
    t = status_text.StripTracker()
    t.update(self._s("transferring", 2), WALL)
    v = t.update(self._s("error", 3, reason=Code.UNREACHABLE), WALL + 1)
    self.assertEqual((v.line, v.mode), ("archive stopped: server not answering", "failure"))
    later = t.update(self._s("error", 3, reason=Code.UNREACHABLE), WALL + 1 + status_text.LINE_S)
    self.assertIsNone(later.line)  # once per entering error, not again for the same seq

  def test_entered_stopped_waiting_paused_draw_nothing(self):
    for phase in ("stopped", "waiting", "paused", "off"):
      with self.subTest(phase=phase):
        t = status_text.StripTracker()
        t.update(self._s("transferring", 2), WALL)
        v = t.update(self._s(phase, 3, reason=Reason.CAR_MOVING), WALL + 1)
        self.assertIsNone(v.line)
        if phase == "stopped":
          self.assertIsNone(v.banner)  # a stop by rule clears the banner too

  def test_waiting_to_done_jump(self):
    t = status_text.StripTracker()
    t.update(self._s("waiting", 5), WALL)
    v = t.update(self._s("done", 7, transfer=None, last={"ok_ts": WALL, "segments": 1, "bytes": 4_000}), WALL + 0.2)
    self.assertEqual(v.banner, "archiving 1 segment, 0 MB to 192.168.2.50")
    self.assertEqual((v.line, v.mode), ("archived 1 segment, 0 MB", "done"))

  def test_first_state_is_a_baseline(self):
    t = status_text.StripTracker()
    v = t.update(self._s("done", 9), WALL)
    self.assertEqual(v, status_text.EMPTY_VIEW)
    self.assertEqual(t.update(self._s("transferring", 9), WALL + 40), status_text.EMPTY_VIEW)  # stale: nothing drawn

  def test_progress_eta_formats(self):
    for eta, text in ((0, "archiving 3 of 14, almost done"), (59, "archiving 3 of 14, under 1 min left"),
                      (125, "archiving 3 of 14, about 2 min left"), (3725, "archiving 3 of 14, about 1 h 2 min left")):
      with self.subTest(eta=eta):
        self.assertEqual(status_text.progress_text({"n": 3, "total": 14, "eta_s": eta}), text)
    self.assertEqual(rules.eta_s(20_000_000, 10_000_000, 3), 2)
    self.assertEqual(rules.eta_s(20_000_000, 10_000_000, 30), 5)       # 0.1 s a segment: one handshake per chunk of ten
    self.assertEqual(rules.transfer_block(0.0, "a--1", 1, 2, 0, 10_000_000, None)["eta_s"], 1)

  def test_page_lines_and_pill(self):
    s = self._s("waiting", 4, reason=Reason.DRIVING)
    self.assertEqual(status_text.page_lines(s, WALL),
                     ("waiting: driving", "last archive 2 h ago, 14 segments, 0.2 GB; pending 3 h 12 min, 1.9 GB"))
    s["pending"]["deleted_before_archive"] = 3
    self.assertTrue(status_text.summary_line(s, WALL).endswith("; 3 segments deleted before archiving"))
    self.assertEqual(status_text.pill_text(self._s("transferring", 2), WALL), "archive 3/14")
    self.assertEqual(status_text.pill_text(self._s("done", 3), WALL), "archived")
    self.assertEqual(status_text.pill_text(s, WALL), "192 to archive")
    stopped = self._s("stopped", 5, reason=Reason.CAR_MOVING)
    self.assertEqual(status_text.page_lines(stopped, WALL)[0], "stopped: car moving, 2 of 14 done; resumes when parked")
    self.assertEqual(status_text.wrap_key_line("x" * 100), ["x" * 25] * 4)

  def test_state_has_no_ssid(self):
    inp = _bench(allowed=(), ssid=SSID)
    state = _state(inp)
    self.assertNotIn("ssid", state)
    self.assertEqual(state["reason"], Reason.NO_NETWORK)
    self.assertIsNone(state["detail"])
    self.assertNotIn(SSID, json.dumps(state))
    inp = _bench(allowed=("home",), ssid=SSID)
    state = _state(inp)
    self.assertEqual(state["reason"], Reason.WIFI_NOT_CHOSEN)
    self.assertIsNone(state["detail"])
    self.assertNotIn(SSID, json.dumps(state))
    for mem in (_transferring(_bench()), rules.on_failure(_transferring(_bench()), Code.OTHER, 1001.0, f"x {SSID} y")):
      with self.subTest(phase=mem.phase):
        state = rules.build_state(mem, _bench(), ts=WALL, transfer=rules.transfer_block(WALL, "a--1", 1, 2, 0, 9, None))
        self.assertNotIn("ssid", state)
        self.assertNotIn(SSID, json.dumps(state))
    self.assertEqual(rules.build_state(_transferring(_bench()), _bench(), ts=WALL)["detail"], HOST)
    self.assertEqual(state["networks"], {"allowed": 1, "saved": 0})


if __name__ == "__main__":
  unittest.main()
