import importlib
import os
import signal
import time
import subprocess
from collections.abc import Callable, ValuesView
from abc import ABC, abstractmethod
from multiprocessing import Process

from setproctitle import setproctitle

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.home_tunnel import rules as home_tunnel_rules  # HL-FEAT(home-tunnel): pure, imports nothing of ours


def launcher(proc: str, name: str) -> None:
  try:
    # import the process
    mod = importlib.import_module(proc)

    # rename the process
    setproctitle(proc)

    # add daemon name tag to logs
    cloudlog.bind(daemon=name)

    # exec the process
    mod.main()
  except KeyboardInterrupt:
    cloudlog.warning(f"child {proc} got SIGINT")
  except Exception:
    # can't install the crash handler because sys.excepthook doesn't play nice
    # with threads, so catch it here.
    cloudlog.exception("crash")
    raise


def nativelauncher(pargs: list[str], cwd: str, name: str) -> None:
  os.environ['MANAGER_DAEMON'] = name

  # exec the process
  os.chdir(cwd)
  os.execvp(pargs[0], pargs)


STOP_WAIT_S = 5.0   # HL-FIX(manager-stall): what a non-blocking stop gives a process before SIGKILL, the blocking join's 5 s
# HL-FIX(manager-stall): these connect to camerad once, when they start. One that reached a camerad on its way out would get no
# frame until its own next start, so they wait until the old one has gone (the held loop used to see to that)
CAMERAS = ("camerad", "webcamerad")
CAMERA_CLIENTS = ("encoderd", "stream_encoderd", "modeld", "modeld_tinygrad", "dmonitoringmodeld", "stop_lined", "truck_camd")


def join_process(process: Process, timeout: float) -> None:
  # Process().join(timeout) will hang due to a python 3 bug: https://bugs.python.org/issue28382
  # We have to poll the exitcode instead
  t = time.monotonic()
  while time.monotonic() - t < timeout and process.exitcode is None:
    time.sleep(0.001)


class ManagerProcess(ABC):
  daemon = False
  should_run: Callable[[bool, Params, car.CarParams], bool]
  proc: Process | None = None
  enabled = True
  name = ""
  shutting_down = False
  stop_t = 0.0        # HL-FIX(manager-stall): monotonic time of the stop signal
  kill_sent = False   # HL-FIX(manager-stall): a non-blocking stop has sent SIGKILL and waits to collect the exit code

  @abstractmethod
  def start(self) -> None:
    pass

  def stop(self, retry: bool = True, block: bool = True, sig: signal.Signals | None = None) -> int | None:
    if self.proc is None:
      return None

    if self.proc.exitcode is None:
      if not self.shutting_down:
        cloudlog.info(f"killing {self.name}")
        if sig is None:
          sig = signal.SIGINT
        self.signal(sig)
        self.stop_t, self.kill_sent = time.monotonic(), False  # HL-FIX(manager-stall): before shutting_down, which makes it count
        self.shutting_down = True

        if not block:
          return None

      # HL-FIX(manager-stall): a non-blocking stop never waits. The manager makes one on every pass of its loop, and the
      # join below held the whole loop (and managerState with it) for up to 5 s for each process that did not leave on
      # the first signal. The process still gets its 5 s, counted from that signal, then SIGKILL, once; the exit code
      # is collected by a later call.
      if not block:
        if retry and not self.kill_sent and time.monotonic() - self.stop_t >= STOP_WAIT_S:
          cloudlog.info(f"killing {self.name} with SIGKILL")
          self.signal(signal.SIGKILL)
          self.kill_sent = True
        return None

      join_process(self.proc, 5)

      # If process failed to die send SIGKILL
      if self.proc.exitcode is None and retry:
        cloudlog.info(f"killing {self.name} with SIGKILL")
        self.signal(signal.SIGKILL)
        self.proc.join()

    ret = self.proc.exitcode
    cloudlog.info(f"{self.name} is dead with {ret}")

    if self.proc.exitcode is not None:
      self.shutting_down = False
      self.proc = None

    return ret

  def signal(self, sig: int) -> None:
    if self.proc is None:
      return

    # Don't signal if already exited
    if self.proc.exitcode is not None and self.proc.pid is not None:
      return

    # Can't signal if we don't have a pid
    if self.proc.pid is None:
      return

    cloudlog.info(f"sending signal {sig} to {self.name}")
    if os.getpgid(self.proc.pid) == self.proc.pid:
      os.killpg(self.proc.pid, sig)
    else:
      os.kill(self.proc.pid, sig)

  def get_process_state_msg(self):
    state = log.ManagerState.ProcessState.new_message()
    state.name = self.name
    if self.proc:
      state.running = self.proc.is_alive()
      state.shouldBeRunning = self.proc is not None and not self.shutting_down
      state.pid = self.proc.pid or 0
      state.exitCode = self.proc.exitcode or 0
    return state


class NativeProcess(ManagerProcess):
  launcher: Callable[..., None]

  def __init__(self, name, cwd, cmdline, should_run, enabled=True):
    self.name = name
    self.cwd = cwd
    self.cmdline = cmdline
    self.should_run = should_run
    self.enabled = enabled
    self.launcher = nativelauncher

  def start(self) -> None:
    # In case we only tried a non blocking stop we need to stop it before restarting
    if self.shutting_down:
      self.stop()

    if self.proc is not None:
      return

    cwd = os.path.join(BASEDIR, self.cwd)
    cloudlog.info(f"starting process {self.name}")
    self.proc = Process(name=self.name, target=self.launcher, args=(self.cmdline, cwd, self.name))
    self.proc.start()
    self.shutting_down = False


class PythonProcess(ManagerProcess):
  launcher: Callable[..., None]

  def __init__(self, name, module, should_run, enabled=True):
    self.name = name
    self.module = module
    self.should_run = should_run
    self.enabled = enabled
    self.launcher = launcher

  def start(self) -> None:
    # In case we only tried a non blocking stop we need to stop it before restarting
    if self.shutting_down:
      self.stop()

    if self.proc is not None:
      return

    cloudlog.info(f"starting python {self.module}")
    self.proc = Process(name=self.name, target=self.launcher, args=(self.module, self.name))
    self.proc.start()
    self.shutting_down = False


class DaemonProcess(ManagerProcess):
  """Python process that has to stay running across manager restart.
  This is used for athena so you don't lose SSH access when restarting manager."""
  def __init__(self, name, module, param_name, should_run, enabled=True):
    self.name = name
    self.module = module
    self.param_name = param_name
    self.enabled = enabled
    self.params = None
    self.should_run = should_run

  def start(self) -> None:
    if self.params is None:
      self.params = Params()

    pid = self.params.get(self.param_name)
    if pid is not None:
      try:
        os.kill(int(pid), 0)
        with open(f'/proc/{pid}/cmdline') as f:
          if self.module in f.read():
            # daemon is running
            return
      except (OSError, FileNotFoundError):
        # process is dead
        pass

    cloudlog.info(f"starting daemon {self.name}")
    proc = subprocess.Popen(['python', '-m', self.module],
                               stdin=open('/dev/null'),
                               stdout=open('/dev/null', 'w'),
                               stderr=open('/dev/null', 'w'),
                               process_group=0)

    self.params.put(self.param_name, proc.pid, block=True)

  def stop(self, retry=True, block=True, sig=None) -> None:
    pass


_respawned_at: dict[str, float] = {}   # HL-FEAT(home-tunnel): name -> monotonic time of the last parked restart


def ensure_running(procs: ValuesView[ManagerProcess], started: bool, params: Params, CP: car.CarParams,
                   not_run: list[str] | None=None) -> list[ManagerProcess]:
  if not_run is None:
    not_run = []

  running = []
  for p in procs:
    if p.enabled and p.name not in not_run and p.should_run(started, params, CP):
      running.append(p)
    else:
      p.stop(block=False)

  camera_leaving = any(p.shutting_down for p in running if p.name in CAMERAS)  # HL-FIX(manager-stall)
  for p in running:
    # HL-FEAT(home-tunnel): a process that runs while parked and died there is cleared, so start() starts it again
    dead = p.proc is not None and p.proc.exitcode is not None
    if home_tunnel_rules.respawn_parked(p.name, started, dead, time.monotonic() - _respawned_at.get(p.name, -1e9)):
      _respawned_at[p.name] = time.monotonic()
      p.stop(block=False)
    # HL-FIX(manager-stall): start() waits for a process that is still leaving (its blocking stop). The loop does not:
    # the process is started on a later pass, once the old one has gone
    if p.shutting_down:
      p.stop(block=False)
      if p.shutting_down:
        continue
    if camera_leaving and p.name in CAMERA_CLIENTS and p.proc is None:  # HL-FIX(manager-stall)
      continue
    p.start()

  return running
