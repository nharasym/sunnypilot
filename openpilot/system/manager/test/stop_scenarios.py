"""
HL-FIX(manager-stall): the scenarios behind test_manager_stall.

  python -m openpilot.system.manager.test.stop_scenarios <scenario>      prints "RESULT <json>": what was measured

Each one drives the real process classes against real children (stop_child.py, as a PythonProcess and as a NativeProcess),
calling them pass after pass the way the manager's loop does, and times every call.

They run in a process of their own: the timing is then not that of an interpreter that has just run thousands of tests,
the children start the same way on the device (fork), on a Mac (spawn) and under any test runner, and none of the
"killing ..." lines reach the device's log.
"""
import contextlib
import json
import os
import shutil
import signal
import sys
import tempfile
import time
from unittest import mock

from openpilot.common import swaglog
from openpilot.system.manager import manager
from openpilot.system.manager.process import NativeProcess, PythonProcess, ensure_running
from openpilot.system.manager.test import stop_child

CHILD = stop_child.__name__
PASS_S = 0.02      # the manager's loop makes 2 passes a second; more here, to time the kill
READY_S = 30.0     # a child gets this long to come up
LATE_S = 1.0       # the loop scenario: a second process becomes due this long after the stop
AGAIN_S = 2.0      # and the stopped one is wanted again


def always(started, params, CP) -> bool:
  return True


def _watched(p):
  """Notes every signal the process class asks for, and every stop() made on it with what it returned and how long it took."""
  p.sent, p.stops = [], []
  send, stop = p.signal, p.stop

  def signal_(sig):
    p.sent.append((int(sig), time.monotonic()))
    send(sig)

  def stop_(retry=True, block=True, sig=None):
    t = time.monotonic()
    ret = stop(retry=retry, block=block, sig=sig)
    p.stops.append((block, ret, time.monotonic() - t))
    return ret

  p.signal, p.stop = signal_, stop_
  return p


def python_process(name: str, should_run=always) -> PythonProcess:
  return _watched(PythonProcess(name, CHILD, should_run))


def native_process(name: str, should_run=always) -> NativeProcess:
  return _watched(NativeProcess(name, "", [sys.executable, "-m", CHILD], should_run))


def wait_up(*procs) -> None:
  """Until each child has said it is up: only from then on does a stubborn one ignore SIGINT."""
  end = time.monotonic() + READY_S
  for p in procs:
    while not os.path.exists(os.path.join(os.environ[stop_child.READY_ENV], str(p.proc.pid))):
      if time.monotonic() > end or p.proc.exitcode is not None:
        raise RuntimeError(f"{p.name} did not come up (exit code {p.proc.exitcode})")
      time.sleep(0.005)


def up(*procs) -> None:
  for p in procs:
    p.start()
  wait_up(*procs)


@contextlib.contextmanager
def managing(*procs):
  """Whatever happens in a scenario, no child is left behind."""
  try:
    yield
  finally:
    for p in procs:
      if p.proc is not None:
        p.signal(signal.SIGKILL)
        p.proc.join()   # dead before stop() looks at it: macOS refuses getpgid() for a child that has died and is not collected
        p.stop()


def passes(step, done, limit_s: float) -> tuple[float, int]:
  """step() pass after pass, as the manager's loop runs, until done() or the limit. Returns the longest pass and their number."""
  longest, n, end = 0.0, 0, time.monotonic() + limit_s
  while not done() and time.monotonic() < end:
    t = time.monotonic()
    step()
    longest, n = max(longest, time.monotonic() - t), n + 1
    time.sleep(PASS_S)
  return longest, n


def sent(p, t0: float) -> list:
  return [[sig, round(t - t0, 3)] for sig, t in p.sent]


def longest_stop(p, block: bool) -> float:
  return round(max((took for b, _, took in p.stops if b == block), default=0.0), 4)


def exit_code(p) -> int | None:
  return next((ret for _, ret, _ in p.stops if ret is not None), None)


def gone(p) -> bool:
  return p.proc is None and not p.shutting_down


def stubborn() -> dict:
  """Two processes that ignore SIGINT, stopped the way the loop stops them: a non-blocking stop on every pass."""
  procs = [python_process("stubborn_python"), native_process("stubborn_native")]
  with managing(*procs):
    up(*procs)
    first = {p.name: p.proc.pid for p in procs}
    seen: dict = {p.name: {"alive_s": None, "collected_s": None, "published": []} for p in procs}
    t0 = time.monotonic()

    def step():
      for p in procs:
        s, ret = seen[p.name], p.stop(block=False)
        now = round(time.monotonic() - t0, 3)
        if ret is not None:
          s["collected_s"] = now
        elif p.proc is not None:
          state = p.get_process_state_msg()   # what the manager publishes about it on the same pass
          if state.running:
            s["alive_s"] = now
          if [state.running, state.shouldBeRunning] not in s["published"]:
            s["published"].append([state.running, state.shouldBeRunning])

    longest, n = passes(step, lambda: all(p.proc is None for p in procs), 12.0)
    for p in procs:
      seen[p.name].update(signals=sent(p, t0), exit=exit_code(p), gone=gone(p), longest_stop_s=longest_stop(p, False))

    up(*procs)
    for p in procs:
      seen[p.name]["started_again"] = p.proc.pid != first[p.name] and p.proc.is_alive()
    return {"longest_pass_s": round(longest, 4), "passes": n, **seen}


def blocking() -> dict:
  """A plain stop(), as the tests and tools make it, on a process that ignores SIGINT."""
  p = python_process("stubborn_python")
  with managing(p):
    up(p)
    t0 = time.monotonic()
    ret = p.stop()
    return {"took_s": round(time.monotonic() - t0, 3), "exit": ret, "signals": sent(p, t0), "gone": gone(p)}


def shutdown() -> dict:
  """The manager's own shutdown (manager_cleanup: a signal to all, then a blocking stop of each), one process of each kind."""
  procs = [python_process("prompt_python"), native_process("stubborn_native")]
  with managing(*procs):
    up(*procs)
    t0 = time.monotonic()
    with mock.patch.object(manager, "managed_processes", {p.name: p for p in procs}):
      manager.manager_cleanup()
    out: dict = {"took_s": round(time.monotonic() - t0, 3)}
    for p in procs:
      out[p.name] = {"signals": sent(p, t0), "exit": exit_code(p), "gone": gone(p), "stops": [block for block, _, _ in p.stops],
                     "longest_signal_pass_s": longest_stop(p, False), "longest_blocking_s": longest_stop(p, True)}
    return out


def start_while_leaving() -> dict:
  """start() called directly on a process that is still leaving waits for it, as before (the manager's loop no longer gets there)."""
  p = python_process("stubborn_python")
  with managing(p):
    up(p)
    old = p.proc.pid
    t0 = time.monotonic()
    p.stop(block=False)
    p.start()
    took = round(time.monotonic() - t0, 3)
    wait_up(p)
    return {"took_s": took, "signals": sent(p, t0), "exit": exit_code(p), "new_process": p.proc.pid != old and p.proc.is_alive(),
            "shutting_down": p.shutting_down}


def prompt() -> dict:
  """Processes that leave on SIGINT, stopped both ways."""
  procs = [python_process("prompt_python"), native_process("prompt_native")]
  with managing(*procs):
    up(*procs)
    first = {p.name: p.proc.pid for p in procs}
    out: dict = {p.name: {} for p in procs}
    t0 = time.monotonic()

    def step():
      for p in procs:
        if p.stop(block=False) is not None:
          out[p.name]["collected_s"] = round(time.monotonic() - t0, 3)

    longest, n = passes(step, lambda: all(p.proc is None for p in procs), 8.0)
    for p in procs:
      out[p.name].update(signals=sent(p, t0), exit=exit_code(p), gone=gone(p))

    up(*procs)
    for p in procs:
      out[p.name]["started_again"] = p.proc.pid != first[p.name] and p.proc.is_alive()
      p.sent.clear()
      t1 = time.monotonic()
      ret = p.stop()
      out[p.name]["blocking"] = {"took_s": round(time.monotonic() - t1, 3), "exit": ret, "signals": sent(p, t1), "gone": gone(p)}
    return {"longest_pass_s": round(longest, 4), "passes": n, **out}


def loop() -> dict:
  """The manager's loop itself (ensure_running on every pass). A process that ignores SIGINT has to stop; a second process
  becomes due LATE_S later; after AGAIN_S the first is wanted again (the uploader, when Wi-Fi comes back); a third just runs."""
  want = {"stubborn_python": True, "late_python": False}
  stubborn_ = python_process("stubborn_python", lambda started, params, CP: want["stubborn_python"])
  late = python_process("late_python", lambda started, params, CP: want["late_python"])
  steady = native_process("steady_native")
  procs = {p.name: p for p in (stubborn_, late, steady)}
  with managing(*procs.values()):
    ensure_running(procs.values(), True, None, None)
    wait_up(stubborn_, steady)
    old, steady_pid = stubborn_.proc.pid, steady.proc.pid
    marks: dict = {}
    t0 = time.monotonic()
    want["stubborn_python"] = False

    def step():
      now = round(time.monotonic() - t0, 3)
      if now >= LATE_S:
        want["late_python"] = True
      if now >= AGAIN_S and not want["stubborn_python"]:
        want["stubborn_python"], marks["wanted_again_s"] = True, now
      ensure_running(procs.values(), True, None, None)
      now = round(time.monotonic() - t0, 3)
      if late.proc is not None:
        marks.setdefault("late_started_s", now)
      if "wanted_again_s" in marks and "old_kept_while_leaving" not in marks:
        marks["old_kept_while_leaving"] = stubborn_.proc is not None and stubborn_.proc.pid == old and stubborn_.proc.is_alive()
      if stubborn_.proc is not None and stubborn_.proc.pid != old:
        marks.setdefault("restarted_s", now)

    longest, n = passes(step, lambda: "restarted_s" in marks, 12.0)
    wait_up(stubborn_)
    try:
      os.kill(old, 0)
      old_gone = False
    except ProcessLookupError:
      old_gone = True
    return {"longest_pass_s": round(longest, 4), "passes": n, **marks, "signals": sent(stubborn_, t0), "exit": exit_code(stubborn_),
            "old_gone": old_gone, "new_process": stubborn_.proc.pid != old and stubborn_.proc.is_alive(),
            "longest_stop_s": longest_stop(stubborn_, False), "blocking_stops": sum(1 for block, _, _ in stubborn_.stops if block),
            "steady_untouched": steady.proc is not None and steady.proc.pid == steady_pid and steady.proc.is_alive() and not steady.sent}


SCENARIOS = {f.__name__: f for f in (stubborn, blocking, shutdown, start_while_leaving, prompt, loop)}


if __name__ == "__main__":
  swaglog.cloudlog.removeHandler(swaglog.ipchandler)
  # a shell starts its background jobs with SIGINT ignored and every child inherits that: the "prompt" ones would never leave
  signal.signal(signal.SIGINT, signal.default_int_handler)
  ready = tempfile.mkdtemp(prefix="stop_child_")
  os.environ[stop_child.READY_ENV] = ready
  try:
    print("RESULT " + json.dumps(SCENARIOS[sys.argv[1]]()), flush=True)
  finally:
    shutil.rmtree(ready, ignore_errors=True)
