"""
HL-FIX(manager-stall): the manager's loop is never held by a process it is stopping.

The loop stops a process that should not run with stop(block=False) on every pass. From the second pass on that call
used to join the process for up to 5 s, so one process that did not leave on SIGINT froze the loop: managerState went
silent, and past 5 s selfdrived raised "Communication Issue Between Processes" in the middle of a drive (the sunnylink
uploader, when Wi-Fi gave way to mobile data). The same 5 s of silence opened every drive (backup_manager never leaves
on SIGINT).

Now a non-blocking stop never waits: SIGINT, 5 s counted from it, then SIGKILL, and the exit code is collected by a
later call. The blocking stop, used at shutdown and by tests and tools, is as it was.

The first three classes pin the rules on a process that is only pretended: nothing is started and no time passes.
The last four read what stop_scenarios.py measured on the real classes with real children; its scenarios run once, side
by side, in processes of their own.
"""
import ast
import atexit
import contextlib
import inspect
import itertools
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from openpilot.sunnypilot.home_tunnel import rules as home_tunnel_rules
from openpilot.system.manager import process
from openpilot.system.manager.process import DaemonProcess, ManagerProcess, PythonProcess, ensure_running
from openpilot.system.manager.test import stop_scenarios

INT, KILL = int(signal.SIGINT), int(signal.SIGKILL)
HELD_S = 0.25          # a call or a pass that takes longer has waited for something (they take about a millisecond)
KILL_S = (5.0, 5.6)    # SIGKILL: the 5 s, plus at most a few of the scenario's 20 ms passes
BLOCKING_S = (5.0, 6.5)
SCENARIO_S = 120.0


# -- a pretended process: the real start() and stop(), nothing behind them ---------------------------------------------------
class _Proc:
  """What the process classes read of a multiprocessing.Process."""
  pids = itertools.count(1)

  def __init__(self, name=None, target=None, args=()):
    self.exitcode, self.pid, self.joined = None, None, 0

  def start(self):
    self.pid = -next(self.pids)   # never a real pid

  def is_alive(self):
    return self.pid is not None and self.exitcode is None

  def join(self):
    self.joined += 1
    if self.exitcode is None:
      self.exitcode = -KILL   # a real join returns when the process is dead


class _Pretend(PythonProcess):
  def __init__(self, name="pretend", wanted=True, dies_on=(KILL,)):
    super().__init__(name, "not.a.module", lambda started, params, CP: self.wanted)
    self.wanted, self.dies_on, self.sent = wanted, dies_on, []

  def signal(self, sig):
    self.sent.append(int(sig))
    if int(sig) in self.dies_on and self.proc.exitcode is None:
      self.proc.exitcode = -int(sig)


class _Daemon(DaemonProcess):
  starts = 0

  def start(self):
    self.starts += 1


@contextlib.contextmanager
def _pretended():
  """Yields the list of waits the process module asked for: they are noted, not made."""
  waits: list = []
  with mock.patch.object(process, "Process", _Proc), mock.patch.object(process, "join_process", lambda proc, timeout: waits.append(timeout)):
    yield waits


def _running(**kwargs) -> _Pretend:
  p = _Pretend(**kwargs)
  p.start()
  return p


def _loop(*procs, started=True, passes=1):
  for _ in range(passes):
    ensure_running(procs, started, None, None)


class TestNonBlockingStop(unittest.TestCase):
  def test_the_first_call_sends_sigint_and_returns(self):
    with _pretended() as waits:
      p = _running()
      self.assertIsNone(p.stop(block=False))
      self.assertEqual((p.sent, waits, p.shutting_down, p.proc.is_alive()), ([INT], [], True, True))

  def test_the_calls_of_the_next_5_s_neither_wait_nor_signal(self):
    with _pretended() as waits:
      p = _running()
      p.stop(block=False)
      p.stop_t -= 4.0
      self.assertEqual([p.stop(block=False) for _ in range(3)], [None] * 3)
      self.assertEqual((p.sent, waits, p.proc.joined, p.proc.is_alive()), ([INT], [], 0, True))

  def test_the_5_s_count_from_the_first_signal(self):
    with _pretended():
      p = _running()
      p.stop(block=False)
      first = p.stop_t
      self.assertLess(abs(process.time.monotonic() - first), 1.0)
      p.stop(block=False)
      self.assertEqual(p.stop_t, first)

  def test_after_5_s_sigkill_is_sent_once_and_nothing_waits_for_it(self):
    with _pretended() as waits:
      p = _running(dies_on=())   # one that even SIGKILL does not end at once
      p.stop(block=False)
      p.stop_t -= 5.0
      self.assertEqual([p.stop(block=False) for _ in range(3)], [None] * 3)
      self.assertEqual((p.sent, waits, p.proc.joined, p.shutting_down), ([INT, KILL], [], 0, True))

  def test_the_call_after_the_kill_collects_the_exit_code(self):
    with _pretended() as waits:
      p = _running()
      p.stop(block=False)
      p.stop_t -= 5.0
      self.assertIsNone(p.stop(block=False))
      self.assertEqual(p.stop(block=False), -KILL)
      self.assertEqual((p.sent, waits, p.proc, p.shutting_down), ([INT, KILL], [], None, False))

  def test_a_process_that_left_on_sigint_is_collected_and_never_killed(self):
    with _pretended() as waits:
      p = _running()
      p.stop(block=False)
      p.proc.exitcode = 0
      p.stop_t -= 60.0
      self.assertEqual(p.stop(block=False), 0)
      self.assertEqual((p.sent, waits, p.proc, p.shutting_down), ([INT], [], None, False))

  def test_without_retry_it_is_never_killed(self):
    with _pretended() as waits:
      p = _running()
      p.stop(retry=False, block=False)
      p.stop_t -= 60.0
      self.assertEqual([p.stop(retry=False, block=False) for _ in range(2)], [None] * 2)
      self.assertEqual((p.sent, waits, p.proc.is_alive()), ([INT], [], True))

  def test_a_process_that_is_not_running_is_left_alone(self):
    with _pretended() as waits:
      p = _Pretend()
      self.assertIsNone(p.stop(block=False))
      self.assertEqual((p.sent, waits, p.shutting_down), ([], [], False))

  def test_a_later_stop_of_the_restarted_process_has_its_own_5_s(self):
    with _pretended():
      p = _running()
      for _ in range(2):
        p.stop(block=False)
        self.assertFalse(p.kill_sent)
        p.stop_t -= 5.0
        p.stop(block=False)
        self.assertEqual(p.stop(block=False), -KILL)
        p.start()
      self.assertEqual(p.sent, [INT, KILL] * 2)
      self.assertTrue(p.proc.is_alive())


class TestBlockingStopIsUnchanged(unittest.TestCase):
  def test_it_waits_5_s_then_kills_and_joins(self):
    with _pretended() as waits:
      p = _running()
      proc = p.proc
      self.assertEqual(p.stop(), -KILL)
      self.assertEqual((p.sent, waits, proc.joined, p.proc, p.shutting_down), ([INT, KILL], [5], 1, None, False))

  def test_the_shutdown_order_signal_first_then_block(self):
    with _pretended() as waits:
      p = _running()
      self.assertIsNone(p.stop(block=False))
      self.assertEqual(waits, [])
      self.assertEqual(p.stop(block=True), -KILL)
      self.assertEqual((p.sent, waits, p.proc), ([INT, KILL], [5], None))

  def test_it_still_waits_and_kills_after_the_loop_has_sent_its_sigkill(self):
    with _pretended() as waits:
      p = _running(dies_on=())
      proc = p.proc
      p.stop(block=False)
      p.stop_t -= 5.0
      p.stop(block=False)
      self.assertEqual(p.stop(), -KILL)
      self.assertEqual((p.sent, waits, proc.joined, p.proc), ([INT, KILL, KILL], [5], 1, None))

  def test_a_process_that_leaves_on_sigint_is_not_killed(self):
    with _pretended():
      p = _running(dies_on=(INT,))
      self.assertEqual(p.stop(), -INT)
      self.assertEqual((p.sent, p.proc, p.shutting_down), ([INT], None, False))

  def test_start_called_directly_on_a_process_that_is_leaving_still_waits_for_it(self):
    with _pretended() as waits:
      p = _running()
      old = p.proc
      p.stop(block=False)
      p.start()
      self.assertEqual((p.sent, waits, old.joined, p.shutting_down), ([INT, KILL], [5], 1, False))
      self.assertTrue(p.proc is not old and p.proc.is_alive())

  def test_both_ways_give_the_process_the_same_5_s(self):
    self.assertEqual(process.STOP_WAIT_S, 5.0)
    self.assertEqual(inspect.getsource(ManagerProcess.stop).count("join_process(self.proc, 5)"), 1)


class TestTheLoop(unittest.TestCase):
  def test_a_process_that_has_to_stop_gets_one_sigint_and_no_pass_waits(self):
    with _pretended() as waits:
      p = _running(wanted=False)
      _loop(p, passes=5)
      self.assertEqual((p.sent, waits, p.proc.is_alive()), ([INT], [], True))

  def test_wanted_again_while_it_is_leaving_it_is_neither_waited_for_nor_started_twice(self):
    with _pretended() as waits:
      p = _running(wanted=False)
      old = p.proc
      _loop(p)
      p.wanted = True
      _loop(p, passes=3)
      self.assertEqual((p.sent, waits, old.joined), ([INT], [], 0))
      self.assertTrue(p.proc is old and p.shutting_down)

  def test_wanted_again_it_starts_on_the_pass_that_finds_the_old_one_gone(self):
    with _pretended() as waits:
      p = _running(wanted=False)
      old = p.proc
      _loop(p)
      p.wanted = True
      _loop(p)
      old.exitcode = 0
      _loop(p)
      self.assertEqual((p.sent, waits, p.shutting_down), ([INT], [], False))
      self.assertTrue(p.proc is not old and p.proc.is_alive())

  def test_wanted_again_and_still_there_after_5_s_it_is_killed_then_started(self):
    with _pretended() as waits:
      p = _running(wanted=False)
      old = p.proc
      _loop(p)
      p.wanted = True
      p.stop_t -= 5.0
      _loop(p)
      self.assertEqual(p.sent, [INT, KILL])
      self.assertIs(p.proc, old)          # the pass that kills does not start: the exit code is not in yet
      _loop(p)
      self.assertEqual((p.sent, waits, old.joined), ([INT, KILL], [], 0))
      self.assertTrue(p.proc is not old and p.proc.is_alive())

  def test_the_other_processes_are_started_while_one_is_leaving(self):
    with _pretended() as waits:
      leaving, other = _running(wanted=False), _Pretend(name="other", wanted=False)
      _loop(leaving, other, passes=2)
      other.wanted = True
      _loop(leaving, other)
      self.assertTrue(other.proc.is_alive() and leaving.proc.is_alive() and leaving.shutting_down)
      self.assertEqual((leaving.sent, other.sent, waits), ([INT], [], []))

  def test_one_that_is_leaving_does_not_keep_the_wanted_ones_after_it_from_starting(self):
    with _pretended():
      leaving, due = _running(wanted=False), _Pretend(name="due", wanted=False)
      _loop(leaving, due)
      leaving.wanted = due.wanted = True
      _loop(leaving, due)                   # leaving is wanted too, and comes first
      self.assertTrue(leaving.shutting_down and due.proc.is_alive())

  def test_what_reads_the_camera_waits_for_the_old_camerad_to_go(self):
    for camera in process.CAMERAS:
      with _pretended() as waits:
        cam = _running(name=camera)
        clients = [_running(name=n, dies_on=(INT, KILL)) for n in process.CAMERA_CLIENTS]
        other = _running(name="plannerd", dies_on=(INT, KILL))
        procs = [*clients[:2], cam, *clients[2:], other]   # the order in the list does not matter
        for p in procs:
          p.wanted = False
        _loop(*procs, passes=2)
        self.assertTrue(cam.shutting_down and all(p.proc is None for p in [*clients, other]))
        for p in procs:
          p.wanted = True
        _loop(*procs, passes=3)
        self.assertTrue(cam.shutting_down and other.proc.is_alive())
        self.assertEqual([p.name for p in clients if p.proc is not None], [])
        cam.proc.exitcode = 0
        _loop(*procs, passes=2)              # the new camerad, then its clients
        self.assertTrue(all(p.proc.is_alive() and not p.shutting_down for p in procs))
        self.assertEqual(waits, [])

  def test_every_process_that_reads_the_camera_is_named(self):
    # by source: whoever makes a VisionIpcClient and is started by the manager, the UI aside (it connects again by itself)
    root = os.path.dirname(os.path.abspath(process.__file__)) + "/../.."
    for name, src in (("modeld", "selfdrive/modeld/modeld.py"), ("modeld_tinygrad", "sunnypilot/modeld_v2/modeld.py"),
                      ("dmonitoringmodeld", "selfdrive/modeld/dmonitoringmodeld.py"), ("stop_lined", "sunnypilot/stop_line/stop_lined.py")):
      with open(os.path.join(root, src)) as f:
        self.assertIn("VisionIpcClient(", f.read(), src)
      self.assertIn(name, process.CAMERA_CLIENTS)
    # HL-FEAT(truck-cam): reads it through the stop line finder's frame_source
    with open(os.path.join(root, "sunnypilot/truck_cam/truck_camd.py")) as f:
      self.assertIn("frame_source()", f.read())
    self.assertIn("truck_camd", process.CAMERA_CLIENTS)
    with open(os.path.join(root, "system/manager/process_config.py")) as f:
      config = f.read()
    for name in process.CAMERAS + process.CAMERA_CLIENTS:
      self.assertIn(f'Process("{name}"', config)

  def test_a_client_that_already_runs_is_not_touched_while_a_camerad_leaves(self):
    with _pretended():
      cam, client = _running(name="camerad", wanted=False), _running(name="modeld")
      _loop(cam, client)
      proc, cam.wanted = client.proc, True
      _loop(cam, client, passes=2)
      self.assertEqual((client.sent, client.proc is proc, client.shutting_down), ([], True, False))

  def test_a_process_that_runs_and_should_is_left_alone(self):
    with _pretended() as waits:
      p = _running()
      proc = p.proc
      _loop(p, passes=3)
      self.assertEqual((p.sent, waits), ([], []))
      self.assertIs(p.proc, proc)

  def test_a_daemon_is_handed_to_start_on_every_pass_as_before(self):
    d = _Daemon("daemon", "not.a.module", "NotAParam", lambda started, params, CP: True)
    _loop(d, passes=3)
    self.assertEqual((d.starts, d.stop(block=False), d.shutting_down), (3, None, False))

  def test_a_process_that_died_while_parked_is_still_cleared_and_started_in_one_pass(self):
    name = sorted(home_tunnel_rules.RESPAWN_PARKED)[0]
    with _pretended() as waits, mock.patch.dict(process._respawned_at, clear=True):
      p = _running(name=name)
      dead = p.proc
      dead.exitcode = 1
      _loop(p, started=True)
      self.assertIs(p.proc, dead)           # while driving nothing changes
      _loop(p, started=False)
      self.assertTrue(p.proc is not dead and p.proc.is_alive())
      self.assertEqual((p.sent, waits), ([], []))


# -- real processes: what the scenarios measured ----------------------------------------------------------------------------
_runs: dict = {}
_results: dict = {}


def _end_runs(folder: str) -> None:
  for run, out in _runs.values():
    if run.poll() is None:
      run.kill()
      run.wait()
    out.close()
  shutil.rmtree(folder, ignore_errors=True)


def measured(scenario: str) -> dict:
  """All scenarios are started at the first call (most take 5 s and more), each in a process of its own."""
  if not _runs:
    folder = tempfile.mkdtemp(prefix="manager_stall_")
    atexit.register(_end_runs, folder)
    for name in stop_scenarios.SCENARIOS:
      out = open(os.path.join(folder, name), "w+")
      _runs[name] = (subprocess.Popen([sys.executable, "-m", stop_scenarios.__name__, name], stdout=out, stderr=subprocess.STDOUT), out)
  if scenario not in _results:
    run, out = _runs[scenario]
    try:
      run.wait(SCENARIO_S)
    except subprocess.TimeoutExpired:
      run.kill()
      run.wait()
    out.seek(0)
    lines = out.read().splitlines()
    found = [line for line in lines if line.startswith("RESULT ")]
    _results[scenario] = json.loads(found[-1][len("RESULT "):]) if found else "\n".join(lines[-12:])
  result = _results[scenario]
  if not isinstance(result, dict):
    raise AssertionError(f"scenario {scenario} gave no result:\n{result}")
  return result


class _Measured(unittest.TestCase):
  def sigint_then_sigkill(self, signals: list, kill_s: tuple) -> float:
    self.assertEqual([sig for sig, _ in signals], [INT, KILL], signals)
    self.assertLess(signals[0][1], 0.1, signals)
    self.assertTrue(kill_s[0] <= signals[1][1] <= kill_s[1], signals)
    return float(signals[1][1])

  def sigint_only(self, signals: list) -> None:
    self.assertEqual([sig for sig, _ in signals], [INT], signals)
    self.assertLess(signals[0][1], 0.1, signals)


class TestStubbornProcesses(_Measured):
  """A PythonProcess and a NativeProcess whose children ignore SIGINT, given a non-blocking stop on every pass."""
  KINDS = ("stubborn_python", "stubborn_native")

  def test_no_call_and_no_pass_is_held(self):
    m = measured("stubborn")
    self.assertLess(m["longest_pass_s"], HELD_S, m)      # it was 5 s for each such process, one after the other
    self.assertGreater(m["passes"], 50, m)
    for kind in self.KINDS:
      self.assertLess(m[kind]["longest_stop_s"], HELD_S, m)

  def test_sigkill_comes_after_the_same_5_s(self):
    m = measured("stubborn")
    for kind in self.KINDS:
      kill = self.sigint_then_sigkill(m[kind]["signals"], KILL_S)
      self.assertGreater(m[kind]["alive_s"], kill - 0.5, m)      # it had the whole time

  def test_the_exit_code_is_collected_on_a_pass_after_the_kill(self):
    m = measured("stubborn")
    for kind in self.KINDS:
      kill = m[kind]["signals"][-1][1]
      self.assertEqual((m[kind]["exit"], m[kind]["gone"]), (-KILL, True), m)
      self.assertTrue(kill <= m[kind]["collected_s"] <= kill + 0.6, m)

  def test_while_it_is_leaving_it_is_published_as_running_and_not_expected(self):
    # selfdrived flags "expected and not running", the start-up strip counts "running or not expected" as fine
    m = measured("stubborn")
    for kind in self.KINDS:
      self.assertIn([True, False], m[kind]["published"], m)
      self.assertFalse(any(expected for _, expected in m[kind]["published"]), m)

  def test_it_can_be_started_again_afterwards(self):
    m = measured("stubborn")
    for kind in self.KINDS:
      self.assertTrue(m[kind]["started_again"], m)


class TestBlockingStopOnRealProcesses(_Measured):
  def test_a_plain_stop_waits_5_s_for_a_stubborn_process_then_kills_it(self):
    m = measured("blocking")
    self.assertTrue(BLOCKING_S[0] <= m["took_s"] <= BLOCKING_S[1], m)
    self.sigint_then_sigkill(m["signals"], BLOCKING_S)
    self.assertEqual((m["exit"], m["gone"]), (-KILL, True), m)

  def test_the_manager_shutdown_signals_all_then_waits_for_each(self):
    m = measured("shutdown")       # the real manager_cleanup over a prompt and a stubborn process
    prompt, stubborn = m["prompt_python"], m["stubborn_native"]
    self.assertEqual((prompt["stops"], stubborn["stops"]), ([False, True], [False, True]), m)
    self.assertLess(max(prompt["longest_signal_pass_s"], stubborn["longest_signal_pass_s"]), HELD_S, m)
    self.sigint_only(prompt["signals"])
    self.assertEqual((prompt["exit"], prompt["gone"]), (0, True), m)
    self.sigint_then_sigkill(stubborn["signals"], BLOCKING_S)
    self.assertEqual((stubborn["exit"], stubborn["gone"]), (-KILL, True), m)
    self.assertTrue(BLOCKING_S[0] <= stubborn["longest_blocking_s"] <= BLOCKING_S[1], m)
    self.assertTrue(BLOCKING_S[0] <= m["took_s"] <= BLOCKING_S[1] + 1.0, m)

  def test_start_called_directly_waits_for_the_process_that_is_leaving(self):
    m = measured("start_while_leaving")
    self.assertTrue(BLOCKING_S[0] <= m["took_s"] <= BLOCKING_S[1], m)
    self.sigint_then_sigkill(m["signals"], BLOCKING_S)
    self.assertEqual((m["exit"], m["new_process"], m["shutting_down"]), (-KILL, True, False), m)


class TestPromptProcesses(_Measured):
  """Processes that leave on SIGINT: nothing changes for them."""
  KINDS = ("prompt_python", "prompt_native")

  def test_a_non_blocking_stop_collects_them_on_a_next_pass_without_a_kill(self):
    m = measured("prompt")
    self.assertLess(m["longest_pass_s"], HELD_S, m)
    for kind in self.KINDS:
      self.sigint_only(m[kind]["signals"])
      self.assertEqual((m[kind]["exit"], m[kind]["gone"]), (0, True), m)
      self.assertLess(m[kind]["collected_s"], 3.0, m)

  def test_they_can_be_started_again_at_once(self):
    m = measured("prompt")
    for kind in self.KINDS:
      self.assertTrue(m[kind]["started_again"], m)

  def test_a_blocking_stop_returns_their_exit_code_without_the_5_s(self):
    m = measured("prompt")
    for kind in self.KINDS:
      b = m[kind]["blocking"]
      self.sigint_only(b["signals"])
      self.assertEqual((b["exit"], b["gone"]), (0, True), m)
      self.assertLess(b["took_s"], 3.0, m)


class TestTheLoopOnRealProcesses(_Measured):
  """ensure_running on every pass: a stubborn process has to stop, another becomes due 1 s later, the first is wanted again
  after 2 s, a third just runs."""

  def test_no_pass_is_held(self):
    m = measured("loop")
    self.assertLess(m["longest_pass_s"], HELD_S, m)      # it was 5 s
    self.assertLess(m["longest_stop_s"], HELD_S, m)
    self.assertEqual(m["blocking_stops"], 0, m)
    self.assertGreater(m["passes"], 50, m)

  def test_a_process_that_becomes_due_meanwhile_starts_on_time(self):
    m = measured("loop")
    due = stop_scenarios.LATE_S
    self.assertTrue(due <= m["late_started_s"] < due + HELD_S, m)    # it used to wait until the 5 s had run out

  def test_wanted_again_the_old_process_is_kept_until_it_is_gone_then_a_new_one_starts(self):
    m = measured("loop")
    self.assertTrue(m["old_kept_while_leaving"], m)
    kill = self.sigint_then_sigkill(m["signals"], KILL_S)
    self.assertTrue(stop_scenarios.AGAIN_S <= m["wanted_again_s"] < stop_scenarios.AGAIN_S + HELD_S < kill, m)
    self.assertTrue(kill <= m["restarted_s"] <= kill + 0.6, m)
    self.assertEqual((m["exit"], m["old_gone"], m["new_process"]), (-KILL, True, True), m)

  def test_a_process_that_just_runs_is_not_touched(self):
    self.assertTrue(measured("loop")["steady_untouched"])


class TestWiring(unittest.TestCase):
  MANAGER = os.path.join(os.path.dirname(os.path.abspath(process.__file__)), "manager.py")

  def function(self, name: str) -> str:
    with open(self.MANAGER) as f:
      src = f.read()
    return next(ast.get_source_segment(src, node) for node in ast.walk(ast.parse(src)) if isinstance(node, ast.FunctionDef) and node.name == name)

  def test_the_loop_stops_processes_through_ensure_running_without_blocking(self):
    self.assertIn("ensure_running(managed_processes.values(), started, params=params, CP=sm['carParams'], not_run=ignore)",
                  self.function("manager_thread"))
    body = inspect.getsource(ensure_running)
    self.assertEqual(body.count("p.stop("), body.count("p.stop(block=False)"))
    self.assertEqual(body.count("p.stop(block=False)"), 3)     # not to run, died while parked, still leaving

  def test_the_shutdown_signals_all_then_blocks_on_each(self):
    body = self.function("manager_cleanup")
    self.assertLess(body.index("p.stop(block=False)"), body.index("p.stop(block=True)"))

  def test_the_change_is_marked(self):
    with open(process.__file__) as f:
      self.assertIn("HL-FIX(manager-stall)", f.read())


if __name__ == "__main__":
  unittest.main()
