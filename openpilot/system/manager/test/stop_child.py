"""
HL-FIX(manager-stall): the process that the stop scenarios manage.

It says it is up (an empty file named after its pid, in the folder $STOP_CHILD_READY) and then idles. One whose manager
name starts with "stubborn" ignores SIGINT, as a process does that is held in a call which cannot be interrupted.
It never outlives a test: it ends when its parent is gone, or after LIFE_S.

Imports nothing of ours, so it is as quick to start as a native process (it is also run as one).
"""
import multiprocessing
import os
import signal
import time

READY_ENV = "STOP_CHILD_READY"
LIFE_S = 60.0


def idle(name: str) -> None:
  if name.startswith("stubborn"):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
  parent, end = os.getppid(), time.monotonic() + LIFE_S
  open(os.path.join(os.environ[READY_ENV], str(os.getpid())), "w").close()
  while os.getppid() == parent and time.monotonic() < end:
    time.sleep(0.05)


def main() -> None:
  # as a PythonProcess: called by the manager's launcher, which turns the KeyboardInterrupt of a SIGINT into exit code 0
  idle(multiprocessing.current_process().name)


if __name__ == "__main__":
  # as a NativeProcess (python -m): the manager's launcher has put the name into the environment
  try:
    idle(os.environ["MANAGER_DAEMON"])
  except KeyboardInterrupt:
    pass
