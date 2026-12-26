"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): tests of transport.py (plan 4.3): the rsync/ssh argv, the server checklist pin (2.9 step 5), the --files-from
list, RsyncRunner (real process group kill), the probe, keyscan/keygen and the netinfo helpers. No real rsync or ssh is run; the only
real children are `sleep` and `sh`. Plain unittest, instance setUp only, temp dirs removed in each test's finally.
"""
import ast
import contextlib
import io
import os
import shlex
import shutil
import socket
import stat
import subprocess
import sys
import tempfile
import time
import unittest

from openpilot.sunnypilot.log_archive import transport as T

# 2.9 step 5, copied literally: the three SSH= lines expanded into "$SSH", then the transfer and the probe rsync lines with the
# checklist's paths. shlex.join quoting (what --print-argv prints) is the only difference from the checklist's `-e "$SSH"`.
CHECKLIST_SSH = " ".join([
  "ssh -F /dev/null -o BatchMode=yes -o StrictHostKeyChecking=yes -o UserKnownHostsFile=/tmp/archtest_kh -o GlobalKnownHostsFile=/dev/null",
  "-o HostKeyAlgorithms=ssh-ed25519 -o UpdateHostKeys=no -o IdentitiesOnly=yes -i /tmp/archtest -o PasswordAuthentication=no",
  "-o KbdInteractiveAuthentication=no -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=2",
])
CHECKLIST_TRANSFER = " ".join([
  "rsync -rt --sparse -z --skip-compress=zst/ts/hevc --partial --partial-dir=.rsync-partial --timeout=30",
  "-v --files-from=/tmp/archtest_batch.txt -e", shlex.quote(CHECKLIST_SSH), "/tmp/archroot/ 'comma-archive@<SERVER_IP>:/'",
])
CHECKLIST_PROBE = " ".join([
  "rsync -rt --sparse -z --skip-compress=zst/ts/hevc --partial --partial-dir=.rsync-partial --timeout=30 --ignore-times",
  "-e", shlex.quote(CHECKLIST_SSH), "/tmp/archroot/hihy/log_archive/archive_index.jsonl 'comma-archive@<SERVER_IP>:/'",
])
CHECKLIST_OVERRIDES = {"key": "/tmp/archtest", "known_hosts": "/tmp/archtest_kh", "root": "/tmp/archroot/", "batch": "/tmp/archtest_batch.txt",
                       "index": "/tmp/archroot/hihy/log_archive/archive_index.jsonl"}
CHECKLIST_CLI = ["--key", "/tmp/archtest", "--known-hosts", "/tmp/archtest_kh", "--root", "/tmp/archroot/", "--batch", "/tmp/archtest_batch.txt",
                 "--index", "/tmp/archroot/hihy/log_archive/archive_index.jsonl", "--dest", "comma-archive@<SERVER_IP>:/"]

FORBIDDEN = ("-a", "--archive", "--inplace", "--append", "--append-verify", "--remove-source-files", "--delete")


def _cfg(**kw) -> T.TransportConfig:
  base = {"user": "comma-archive", "host": "192.168.2.50", "path": "/", "port": 2222, "key": "/data/hihy/log_archive/id_ed25519",
          "known_hosts": "/data/hihy/log_archive/known_hosts", "root": "/data/", "index": "/data/hihy/log_archive/archive_index.jsonl",
          "bind_iface": "wlan0"}
  base.update(kw)
  return T.TransportConfig(**base)


def _ssh_opts(ssh: str) -> list[str]:
  toks = ssh.split()
  return [toks[i + 1] for i, t in enumerate(toks) if t == "-o"]


class FakeRunner:
  def __init__(self, results):
    self.results = list(results)
    self.calls: list[list[str]] = []

  def run(self, argv, should_stop=lambda: False, on_line=None):
    self.calls.append(list(argv))
    return self.results.pop(0)

  def abort(self):
    pass


class TestArgv(unittest.TestCase):
  def test_transfer_argv_exact(self):
    argv = T.transfer_argv(_cfg(), "/dev/shm/hihy_log_archive/batch.txt")
    self.assertEqual(argv[:10], ["rsync", "-rt", "--sparse", "-z", "--skip-compress=zst/ts/hevc", "--partial", "--partial-dir=.rsync-partial",
                                 "--timeout=30", "-v", "--files-from=/dev/shm/hihy_log_archive/batch.txt"])
    self.assertEqual(argv[10], "-e")
    self.assertEqual(argv[12:], ["/data/", "comma-archive@192.168.2.50:/"])
    self.assertEqual(len(argv), 14)

  def test_ssh_option_string(self):
    ssh = T.ssh_command(_cfg())
    toks = ssh.split()
    self.assertEqual(toks[:3], ["ssh", "-F", "/dev/null"])
    opts = _ssh_opts(ssh)
    for want in ("BatchMode=yes", "StrictHostKeyChecking=yes", "UserKnownHostsFile=/data/hihy/log_archive/known_hosts",
                 "GlobalKnownHostsFile=/dev/null", "HostKeyAlgorithms=ssh-ed25519", "UpdateHostKeys=no", "IdentitiesOnly=yes",
                 "PasswordAuthentication=no", "KbdInteractiveAuthentication=no", f"ConnectTimeout={T.CONNECT_S}", "ServerAliveInterval=5",
                 "ServerAliveCountMax=2", "BindInterface=wlan0"):
      self.assertIn(want, opts)
    self.assertEqual(T.CONNECT_S, 5)
    self.assertEqual(toks[toks.index("-i") + 1], "/data/hihy/log_archive/id_ed25519")
    self.assertEqual(toks[-2:], ["-p", "2222"])

  def test_port_and_bind_only_when_set(self):
    ssh = T.ssh_command(_cfg(port=None, bind_iface=None))
    self.assertNotIn("-p", ssh.split())
    self.assertNotIn("BindInterface", ssh)
    ssh = T.ssh_command(_cfg(port=None))
    self.assertIn("-o BindInterface=wlan0", ssh)
    self.assertTrue(ssh.endswith("BindInterface=wlan0"))

  def test_probe_argv(self):
    cfg = _cfg()
    probe, transfer = T.probe_argv(cfg), T.transfer_argv(cfg, "/dev/shm/x/batch.txt")
    self.assertIn("--ignore-times", probe)
    self.assertFalse(any(a.startswith("--files-from") for a in probe))
    # the destination is the FOLDER: a hardened rrsync cannot replace an existing destination FILE
    self.assertEqual(probe[-2:], ["/data/hihy/log_archive/archive_index.jsonl", "comma-archive@192.168.2.50:/"])
    self.assertEqual(probe[probe.index("-e") + 1], transfer[transfer.index("-e") + 1])
    without = [a for a in probe if a != "--ignore-times"]
    self.assertEqual(without[:8], transfer[:8])

  def test_remote_path_join(self):
    for path, want in (("/", "u@h:/archive_index.jsonl"), ("/inbox/", "u@h:/inbox/archive_index.jsonl"),
                       ("/inbox", "u@h:/inbox/archive_index.jsonl"), ("", "u@h:archive_index.jsonl")):
      with self.subTest(path=path):
        self.assertEqual(T.remote_spec(_cfg(user="u", host="h", path=path), T.INDEX_NAME), want)
    self.assertEqual(T.remote_spec(_cfg(user="u", host="h", path="/in")), "u@h:/in")

  def test_probe_destination_is_the_folder_never_the_index_file(self):
    self.assertEqual(T.remote_dir_spec(_cfg(user="u", host="h", path="/")), "u@h:/")
    self.assertEqual(T.remote_dir_spec(_cfg(user="u", host="h", path="/inbox")), "u@h:/inbox/")
    self.assertEqual(T.remote_dir_spec(_cfg(user="u", host="h", path="/inbox/")), "u@h:/inbox/")
    self.assertEqual(T.remote_dir_spec(_cfg(user="u", host="h", path="")), "u@h:")
    self.assertEqual(T.probe_argv(_cfg(user="u", host="h", path="/redhihy"))[-1], "u@h:/redhihy/")
    self.assertNotIn(T.INDEX_NAME, T.probe_argv(_cfg(path="/redhihy"))[-1])

  def test_probe_refuses_an_index_with_another_name(self):
    # the folder destination keeps the source's file name, so the source must be the index itself
    with self.assertRaises(ValueError):
      T.probe_argv(_cfg(index="/data/hihy/log_archive/other.jsonl"))
    with self.assertRaises(ValueError):
      T.probe_argv(_cfg(index="/data/hihy/log_archive/old_archive_index.jsonl"))
    with self.assertRaises(ValueError):
      T.probe_argv(_cfg(index="/data/hihy/archive_index.jsonl/other.jsonl"))

  def test_forbidden_flags_absent(self):
    for argv in (T.transfer_argv(_cfg(), "/dev/shm/b.txt"), T.probe_argv(_cfg())):
      for tok in argv[:argv.index("-e")]:
        with self.subTest(tok=tok):
          self.assertNotIn(tok, FORBIDDEN)
          self.assertFalse(tok.startswith("--delete"))
          if tok.startswith("-") and not tok.startswith("--"):
            self.assertNotIn("a", tok)

  def test_unsafe_values_rejected(self):
    bad = ({"host": "-oProxyCommand=x"}, {"host": "a b"}, {"user": "-l"}, {"user": "a b"}, {"key": "/k ey"}, {"key": "/k'ey"},
           {"known_hosts": "-x"}, {"bind_iface": "wlan0 -o X"}, {"port": 0}, {"port": 70000}, {"path": "/a b"}, {"root": "/data"})
    for kw in bad:
      with self.subTest(kw=kw):
        with self.assertRaises(ValueError):
          T.transfer_argv(_cfg(**kw), "/dev/shm/b.txt")
    with self.assertRaises(ValueError):
      T.transfer_argv(_cfg(), "/dev/shm/b c.txt")


class TestChecklistPin(unittest.TestCase):
  def test_transfer_line_is_the_checklist(self):
    argv = T.print_argv("comma-archive@<SERVER_IP>:/", probe=False, **CHECKLIST_OVERRIDES)
    self.assertEqual(shlex.join(argv), CHECKLIST_TRANSFER)
    self.assertEqual(argv[argv.index("-e") + 1], CHECKLIST_SSH)

  def test_probe_line_is_the_checklist(self):
    argv = T.print_argv("comma-archive@<SERVER_IP>:/", probe=True, **CHECKLIST_OVERRIDES)
    self.assertEqual(shlex.join(argv), CHECKLIST_PROBE)

  def test_print_argv_cli_prints_the_builder_output(self):
    for probe, want in ((False, CHECKLIST_TRANSFER), (True, CHECKLIST_PROBE)):
      with self.subTest(probe=probe):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
          rc = T.main(["--print-argv", *(["--probe"] if probe else []), *CHECKLIST_CLI])
        self.assertEqual(rc, 0)
        self.assertEqual(buf.getvalue(), want + "\n")
    # with a real destination the printed line is byte-equal to what the runner would get
    cfg = _cfg()
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
      T.main(["--print-argv", "--dest", "comma-archive@192.168.2.50:2222:/", "--bind-iface", "wlan0", "--batch", "/dev/shm/b.txt"])
    self.assertEqual(buf.getvalue(), shlex.join(T.transfer_argv(cfg, "/dev/shm/b.txt")) + "\n")


class TestFilesFrom(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()

  def test_segment_entries_and_index_last(self):
    try:
      lines = T.files_from_lines("/data/", "/data/media/0/realdata",
                                 ["/data/media/0/realdata/000001a7--ed20da60da--12/rlog.zst",
                                  "/data/media/0/realdata/000001a7--ed20da60da--12/qlog.zst"],
                                 "/data/hihy/log_archive/archive_index.jsonl")
      self.assertEqual(lines, ["media/0/realdata/./000001a7--ed20da60da--12/rlog.zst", "media/0/realdata/./000001a7--ed20da60da--12/qlog.zst",
                               "hihy/log_archive/./archive_index.jsonl"])
      boot = T.files_from_lines("/data/", "/data/media/0/realdata/", ["/data/media/0/realdata/boot/probe.txt"],
                                "/data/hihy/log_archive/archive_index.jsonl")
      self.assertEqual(boot, ["media/0/realdata/./boot/probe.txt", "hihy/log_archive/./archive_index.jsonl"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_outside_root_rejected(self):
    try:
      with self.assertRaises(ValueError):
        T.files_from_lines("/data/", "/data/media/0/realdata", ["/etc/passwd"], "/data/hihy/log_archive/archive_index.jsonl")
      with self.assertRaises(ValueError):
        T.files_from_lines("/data/", "/data/media/0/realdata", [], "/persist/archive_index.jsonl")
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_write_files_from_modes(self):
    try:
      path = os.path.join(self.tmp, "shm", "hihy_log_archive", "batch.txt")
      T.write_files_from(path, ["a/./b", "c/./d"])
      with open(path) as f:
        self.assertEqual(f.read(), "a/./b\nc/./d\n")
      self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o600)
      self.assertEqual(stat.S_IMODE(os.stat(os.path.dirname(path)).st_mode), 0o700)
      self.assertEqual(os.listdir(os.path.dirname(path)), ["batch.txt"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestChunkListAndStream(unittest.TestCase):
  def test_chunk_list_has_every_payload_then_the_index_once(self):
    lines = T.files_from_lines_chunk("/data/", "/data/media/0/realdata",
                                     [["/data/media/0/realdata/a--0/rlog.zst", "/data/media/0/realdata/a--0/qlog.zst"],
                                      ["/data/media/0/realdata/a--1/rlog.zst"]], "/data/hihy/log_archive/archive_index.jsonl")
    self.assertEqual(lines, ["media/0/realdata/./a--0/rlog.zst", "media/0/realdata/./a--0/qlog.zst", "media/0/realdata/./a--1/rlog.zst",
                             "hihy/log_archive/./archive_index.jsonl"])
    with self.assertRaises(ValueError):
      T.files_from_lines_chunk("/data/", "/data/media/0/realdata", [["/etc/passwd"]], "/data/hihy/log_archive/archive_index.jsonl")

  def test_runner_hands_each_whole_stdout_line_over_while_the_child_runs(self):
    got = []
    runner = T.RsyncRunner(wait_step_s=0.05)
    res = runner.run(["sh", "-c", "printf 'hihy:a/rlog.zst\\nhihy:a/ql'; sleep 0.3; printf 'og.zst\\nlast-no-newline'"], on_line=got.append)
    self.assertEqual(res.exit_code, 0)
    self.assertEqual(got, ["hihy:a/rlog.zst", "hihy:a/qlog.zst"])              # a line split across two reads arrives whole; no half line
    self.assertIn("last-no-newline", res.stdout)                                # the bounded stdout copy is unchanged

  def test_lines_arrive_before_the_child_ends(self):
    seen = []
    runner = T.RsyncRunner(wait_step_s=0.05)
    t0 = time.monotonic()
    res = runner.run(["sh", "-c", "echo first; sleep 1.5; echo second"], on_line=lambda ln: seen.append((ln, time.monotonic() - t0)))
    self.assertEqual([ln for ln, _ in seen], ["first", "second"])
    self.assertLess(seen[0][1], 1.0)                                            # streamed, not collected at the end
    self.assertEqual(res.exit_code, 0)

  def test_a_raising_callback_and_an_endless_line_do_not_hurt_the_child(self):
    def boom(line):
      raise RuntimeError("display bug")
    runner = T.RsyncRunner(wait_step_s=0.05)
    res = runner.run(["sh", "-c", "echo a; head -c 200000 /dev/zero | tr '\\0' x; echo; echo b; exit 0"], on_line=boom)
    self.assertEqual(res.exit_code, 0)
    got = []
    runner.run(["sh", "-c", "head -c 200000 /dev/zero | tr '\\0' x; echo; echo b"], on_line=got.append)
    self.assertEqual(got[-1], "b")                                              # the huge line was dropped, the next one arrived
    self.assertTrue(all(len(x) < 5 * T.OUTPUT_KEEP for x in got))

  def test_no_callback_changes_nothing(self):
    res = T.RsyncRunner(wait_step_s=0.05).run(["sh", "-c", "echo out; echo err >&2"])
    self.assertEqual((res.stdout.strip(), res.stderr.strip()), ("out", "err"))


class TestRsyncRunner(unittest.TestCase):
  def test_process_group_kill(self):
    runner = T.RsyncRunner(wait_step_s=0.05, grace_s=2.0)
    proc = runner.start(["sh", "-c", "sleep 30 & sleep 30; wait"])
    try:
      time.sleep(0.2)
      self.assertTrue(runner.running)
      t0 = time.monotonic()
      runner.abort()
      self.assertLess(time.monotonic() - t0, 2.5)
      self.assertIsNotNone(proc.poll())
      # the whole group (incl. the backgrounded sleep) is gone; abort() reaps only the leader, the orphaned sleep stays a zombie
      # (kill(0) still succeeds on it) until init reaps it, so poll up to 2 s instead of asserting at once (reviewB F1)
      gone = False
      for _ in range(20):
        try:
          os.killpg(proc.pid, 0)
        except ProcessLookupError:
          gone = True
          break
        time.sleep(0.1)
      self.assertTrue(gone, "process group still alive 2 s after abort()")
    finally:
      with contextlib.suppress(ProcessLookupError, PermissionError):
        os.killpg(proc.pid, 9)

  def test_stop_callback_and_its_exception_abort(self):
    for name, stop in (("true", lambda: True), ("raises", lambda: 1 / 0)):
      with self.subTest(stop=name):
        runner = T.RsyncRunner(wait_step_s=0.05)
        t0 = time.monotonic()
        res = runner.run(["sleep", "30"], stop)
        self.assertLess(time.monotonic() - t0, 3.0)
        self.assertTrue(res.aborted)
        self.assertNotEqual(res.exit_code, 0)
        self.assertFalse(runner.running)

  def test_keyboard_interrupt_kills_child(self):
    runner = T.RsyncRunner(wait_step_s=0.05)

    def stop():
      raise KeyboardInterrupt
    with self.assertRaises(KeyboardInterrupt):
      runner.run(["sleep", "30"], stop)
    self.assertFalse(runner.running)

  def test_exit_code_and_bounded_stderr(self):
    runner = T.RsyncRunner(wait_step_s=0.05)
    res = runner.run(["sh", "-c", "echo 'rsync: Permission denied (13)' >&2; exit 23"])
    self.assertEqual(res.exit_code, 23)
    self.assertFalse(res.aborted)
    self.assertIn("Permission denied (13)", res.stderr)
    res = runner.run(["sh", "-c", "head -c 200000 /dev/zero | tr '\\0' x >&2; echo TAIL >&2; exit 0"])
    self.assertEqual(res.exit_code, 0)
    self.assertLessEqual(len(res.stderr), 2 * T.OUTPUT_KEEP + 5)
    self.assertTrue(res.stderr.rstrip().endswith("TAIL"))

  def test_popen_arguments(self):
    seen = {}

    class P:
      pid, returncode, stdout, stderr = 1, 0, None, None

      def poll(self):
        return 0

      def wait(self, timeout=None):
        return 0

    def popen(argv, **kw):
      seen.update(kw, argv=argv)
      return P()
    res = T.RsyncRunner(popen=popen).run(["rsync", "x"])
    self.assertEqual(res.exit_code, 0)
    self.assertTrue(seen["start_new_session"])
    self.assertIs(seen["stdin"], subprocess.DEVNULL)
    self.assertIs(seen["stderr"], subprocess.PIPE)
    self.assertIs(seen["preexec_fn"], T.die_with_parent if sys.platform == "linux" else None)


class TestProbe(unittest.TestCase):
  def test_tcp_connect_ok_and_refused(self):
    srv = socket.socket()
    try:
      srv.bind(("127.0.0.1", 0))
      srv.listen(1)
      port = srv.getsockname()[1]
      self.assertEqual(T.tcp_connect("127.0.0.1", port, "127.0.0.1", timeout=2), T.TcpResult(True, ""))
    finally:
      srv.close()
    res = T.tcp_connect("127.0.0.1", port, "127.0.0.1", timeout=2)
    self.assertFalse(res.ok)
    self.assertIn("Connection refused", res.error)

  def test_tcp_without_wlan_address_never_connects(self):
    res = T.tcp_connect("127.0.0.1", 22, None)
    self.assertFalse(res.ok)
    self.assertIn("Network is unreachable", res.error)

  def test_probe_skips_rsync_when_tcp_fails(self):
    runner = FakeRunner([])
    res = T.probe(_cfg(), runner, "192.168.2.31", connect=lambda h, p, s: T.TcpResult(False, "Connection timed out"))
    self.assertFalse(res.ok)
    self.assertIsNone(res.run)
    self.assertEqual(runner.calls, [])

  def test_probe_runs_the_probe_argv(self):
    seen = []
    ok = T.RunResult(0, "", False, 0.1)
    runner = FakeRunner([ok])
    res = T.probe(_cfg(), runner, "192.168.2.31", connect=lambda h, p, s: seen.append((h, p, s)) or T.TcpResult(True, ""))
    self.assertTrue(res.ok)
    self.assertEqual(seen, [("192.168.2.50", 2222, "192.168.2.31")])
    self.assertEqual(runner.calls, [T.probe_argv(_cfg())])
    runner = FakeRunner([ok])
    T.push_index(_cfg(), runner)
    self.assertEqual(runner.calls, [T.probe_argv(_cfg())])


class _Run:
  def __init__(self, stdout="", returncode=0, raises=None, on_call=None):
    self.stdout, self.returncode, self.raises, self.on_call = stdout, returncode, raises, on_call
    self.argv = None
    self.kw = None

  def __call__(self, argv, **kw):
    self.argv, self.kw = argv, kw
    if self.raises:
      raise self.raises
    if self.on_call:
      self.on_call(argv)
    return subprocess.CompletedProcess(argv, self.returncode, self.stdout, "")


class TestKeys(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()

  def test_keyscan(self):
    try:
      self.assertEqual(T.keyscan_argv("192.168.2.50", None), ["ssh-keyscan", "-T", "3", "-t", "ed25519", "192.168.2.50"])
      self.assertEqual(T.keyscan_argv("nas", 2222), ["ssh-keyscan", "-T", "3", "-t", "ed25519", "-p", "2222", "nas"])
      with self.assertRaises(ValueError):
        T.keyscan_argv("-oX", None)
      out = "# 192.168.2.50:22 SSH-2.0-OpenSSH_9.6\n[nas]:2222 ssh-rsa AAAAB3\n[nas]:2222 ssh-ed25519 AAAAC3Nz extra\n"
      self.assertEqual(T.parse_keyscan(out), "[nas]:2222 ssh-ed25519 AAAAC3Nz")
      run = _Run(stdout=out)
      self.assertEqual(T.keyscan("nas", 2222, run=run), "[nas]:2222 ssh-ed25519 AAAAC3Nz")
      self.assertIs(run.kw["stdin"], subprocess.DEVNULL)
      self.assertEqual(T.keyscan("nas", None, run=_Run(stdout="")), None)
      self.assertEqual(T.keyscan("nas", None, run=_Run(raises=subprocess.TimeoutExpired("x", 5))), None)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_keygen_argv_and_comment(self):
    try:
      self.assertEqual(T.keygen_argv("/k", "c"), ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-f", "/k", "-C", "c"])
      self.assertEqual(T.key_comment("60995ab70d87ca2e"), "hihy-archive-60995ab70d87ca2e")
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_keygen_replaces_pair_with_modes(self):
    try:
      key = os.path.join(self.tmp, "log_archive", "id_ed25519")
      os.makedirs(os.path.dirname(key))
      for p in (key, key + ".pub"):
        with open(p, "w") as f:
          f.write("old\n")

      def write(argv):
        tmp = argv[argv.index("-f") + 1]
        with open(tmp, "w") as f:
          f.write("PRIVATE\n")
        with open(tmp + ".pub", "w") as f:
          f.write(f"ssh-ed25519 AAAAC3Nz {argv[-1]}\n")
      pub = T.keygen(key, "hihy-archive-x", run=_Run(on_call=write))
      self.assertEqual(pub, "ssh-ed25519 AAAAC3Nz hihy-archive-x")
      self.assertEqual(stat.S_IMODE(os.stat(key).st_mode), 0o600)
      self.assertEqual(stat.S_IMODE(os.stat(key + ".pub").st_mode), 0o644)
      with open(key) as f:
        self.assertEqual(f.read(), "PRIVATE\n")
      self.assertEqual(sorted(os.listdir(os.path.dirname(key))), ["id_ed25519", "id_ed25519.pub"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_keygen_failure_keeps_old_pair(self):
    try:
      key = os.path.join(self.tmp, "id_ed25519")
      with open(key, "w") as f:
        f.write("old\n")
      with self.assertRaises(subprocess.CalledProcessError):
        T.keygen(key, "c", run=_Run(raises=subprocess.CalledProcessError(1, "ssh-keygen")))
      with open(key) as f:
        self.assertEqual(f.read(), "old\n")
      self.assertEqual(os.listdir(self.tmp), ["id_ed25519"])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_which_binaries(self):
    try:
      found = T.which_binaries(lambda n: None if n == "rsync" else f"/usr/bin/{n}")
      self.assertEqual(found, {"rsync": None, "ssh": "/usr/bin/ssh", "ssh-keygen": "/usr/bin/ssh-keygen", "ssh-keyscan": "/usr/bin/ssh-keyscan"})
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


class TestNetinfo(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()

  def test_parse_keyfile_ssid(self):
    try:
      self.assertEqual(T.parse_keyfile_ssid("[connection]\nid=x\n[wifi]\nmode=infrastructure\nssid=home\n"), "home")
      self.assertEqual(T.parse_keyfile_ssid("[wifi]\nssid=104;111;109;195;169;\n"), "hom\u00e9")
      self.assertIsNone(T.parse_keyfile_ssid("[connection]\nid=wired\n[ethernet]\n"))
      self.assertIsNone(T.parse_keyfile_ssid("not an ini file"))
      self.assertIsNone(T.parse_keyfile_ssid("[wifi]\nssid=\n"))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_read_saved_ssids_every_file_both_dirs(self):
    try:
      files = {"/run/nm": ["/run/nm/netplan-NM-1234", "/run/nm/cafe.nmconnection", "/run/nm/wired"], "/data/nm": ["/data/nm/dup"]}
      texts = {"/run/nm/netplan-NM-1234": "[wifi]\nssid=home\n", "/run/nm/cafe.nmconnection": "[wifi]\nssid=cafe\n",
               "/run/nm/wired": "[ethernet]\n", "/data/nm/dup": "[wifi]\nssid=home\n"}

      def read(p):
        if p == "/run/nm/wired":
          raise OSError("boom")
        return texts[p]
      self.assertEqual(T.read_saved_ssids(("/run/nm", "/data/nm"), read=read, list_files=lambda d: files[d]), ["cafe", "home"])
      upper = T.read_saved_ssids(("/run/nm",), read=read, list_files=lambda d: files[d], parse=lambda t: T.parse_keyfile_ssid(t).upper())
      self.assertEqual(upper, ["CAFE", "HOME"])   # the daemon's parser (rules.keyfile_ssid) plugs in; a raising parse is ignored
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_list_regular_files_only(self):
    try:
      for n in ("netplan-NM-1", "b.nmconnection"):
        with open(os.path.join(self.tmp, n), "w") as f:
          f.write("x")
      os.mkdir(os.path.join(self.tmp, "sub"))
      os.symlink(os.path.join(self.tmp, "b.nmconnection"), os.path.join(self.tmp, "link"))
      self.assertEqual([os.path.basename(p) for p in T._list_regular_files(self.tmp)], ["b.nmconnection", "netplan-NM-1"])
      self.assertEqual(T._list_regular_files(os.path.join(self.tmp, "missing")), [])
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_sudo_cat_is_non_interactive(self):
    try:
      run = _Run(stdout=b"[wifi]\nssid=home\n")
      self.assertEqual(T.sudo_cat("/run/nm/x", run=run), "[wifi]\nssid=home\n")
      self.assertEqual(run.argv, ["sudo", "-n", "cat", "--", "/run/nm/x"])
      self.assertEqual(run.kw["timeout"], 2)
      self.assertIsNone(T.sudo_cat("/run/nm/x", run=_Run(returncode=1)))
      self.assertIsNone(T.sudo_cat("/run/nm/x", run=_Run(raises=subprocess.TimeoutExpired("sudo", 2))))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_default_route_wlan_iface(self):
    try:
      head = "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT\n"
      cases = (
        ("wlan0\t00000000\t0102A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0\nppp0\t00000000\t00000000\t0001\t0\t0\t1000\t00000000\t0\t0\t0\n",
         "wlan0", "wlan0"),
        ("ppp0\t00000000\t00000000\t0001\t0\t0\t1000\t00000000\t0\t0\t0\nwlan0\t0002A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0\n",
         "ppp0", None),
        ("eth0\t00000000\t0102A8C0\t0003\t0\t0\t100\t00000000\t0\t0\t0\nwlan0\t00000000\t0102A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0\n",
         "eth0", None),
        ("", None, None),
      )
      path = os.path.join(self.tmp, "route")
      for body, iface, wlan in cases:
        with self.subTest(iface=iface):
          with open(path, "w") as f:
            f.write(head + body)
          self.assertEqual(T.default_route_iface(path), iface)
          self.assertEqual(T.wlan_iface(path), wlan)
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_parse_ip_addr(self):
    try:
      out = "3: wlan0    inet 192.168.2.31/24 brd 192.168.2.255 scope global dynamic noprefixroute wlan0\\       valid_lft 86000sec\n"
      self.assertEqual(T.parse_ip_addr(out), "192.168.2.31")
      self.assertIsNone(T.parse_ip_addr(""))
      self.assertIsNone(T.iface_ipv4("wlan0 x"))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)

  def test_module_imports_stdlib_only(self):
    try:
      with open(T.__file__) as f:
        tree = ast.parse(f.read())
      top = set()
      for node in tree.body:
        if isinstance(node, ast.Import):
          top |= {a.name.split(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom):
          top.add((node.module or "").split(".")[0])
      self.assertNotIn("openpilot", top)
      self.assertTrue(top <= set(sys.stdlib_module_names), top - set(sys.stdlib_module_names))
    finally:
      shutil.rmtree(self.tmp, ignore_errors=True)


if __name__ == "__main__":
  unittest.main()
