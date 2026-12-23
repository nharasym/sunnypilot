"""HL-FEAT(road-weather): the process leaves at once when the manager interrupts it, also with a lookup stuck in its
thread. The manager's second look at a process it has interrupted waits up to 5 s for it, and a manager stalled that long
is a communication alert while driving: so this is measured with a real interrupt on a real child process (the real
loop, the real thread runner; fake files, a lookup that never returns, no network, no messaging)."""
import os
import signal
import subprocess
import sys
import time
import unittest

LEAVE_WITHIN_S = 2.0      # the manager would wait 5 s; a healthy exit takes a few hundredths

CHILD = r'''
import json, sys, threading, time
from openpilot.sunnypilot.road_weather import road_weatherd as D
from openpilot.sunnypilot.road_weather import rules as R

class Files:
  def __init__(self):
    self.files = {D.KEY_NAME: json.dumps({"client_id": "made-up-id", "client_secret": "made-up-secret"})}
  def read(self, name):
    return self.files.get(name)
  def write(self, name, text):
    self.files[name] = text
  def lock(self):
    return True

def stuck(lat, lon, key, on_send=None):
  threading.Event().wait()          # a lookup that never comes back

daemon = D.RoadWeatherDaemon(Files(), stuck, D.ThreadRunner(), time.monotonic, lambda: 0.0, "boot", lambda: True)
state = {"told": False}

def step():
  out = daemon.tick(R.Position(10.0, 20.0))
  if out["inFlight"] and not state["told"]:
    state["told"] = True
    print("asked", flush=True)
  if MODE == "raise":
    raise RuntimeError("a pass that fails every time")

MODE = sys.argv[1]
D.loop(step, lambda: time.sleep(1.0), lambda text: None)
'''


class TestLeavesAtOnce(unittest.TestCase):
  def run_child(self, mode: str) -> tuple[float, int]:
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
    child = subprocess.Popen([sys.executable, "-c", CHILD, mode], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, env=env, text=True)
    try:
      self.assertEqual(child.stdout.readline().strip(), "asked")      # the lookup is out and stuck in its thread
      time.sleep(0.3)                                                 # the loop is in its wait
      start = time.monotonic()
      child.send_signal(signal.SIGINT)
      code = child.wait(timeout=20)
      return time.monotonic() - start, code
    finally:
      if child.poll() is None:
        child.kill()
        child.wait()
      child.stdout.close()

  def test_an_interrupt_ends_the_process_with_a_lookup_stuck(self):
    took, code = self.run_child("plain")
    self.assertLess(took, LEAVE_WITHIN_S)
    self.assertNotEqual(code, 0)        # it left through the interrupt, not by finishing

  def test_an_interrupt_ends_a_loop_whose_passes_all_fail(self):
    took, code = self.run_child("raise")
    self.assertLess(took, LEAVE_WITHIN_S)
    self.assertNotEqual(code, 0)


if __name__ == "__main__":
  unittest.main()
