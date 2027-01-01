"""HL-FEAT(mobile-data): no real commands, no Params."""
import json
import os
import tempfile

from openpilot.sunnypilot.car_router import mobile_data as M

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


class System:
  """systemd and the setting, pretended"""
  def __init__(self, folder):
    self.t, self.state, self.want, self.calls, self.works = 100.0, "active", True, [], True
    self.path = os.path.join(folder, "stopped")
    self.new()

  def new(self):
    self.m = M.MobileData(self.root, self.plain, lambda: self.want, stopped_path=self.path)

  def root(self, argv):
    assert argv[:2] == ["systemctl", "--no-block"] and argv[3:] == ["modem.service"], argv
    self.calls.append(argv[2])
    if not self.works:
      return 1, ""
    self.state = {"stop": "inactive", "start": "active"}[argv[2]]
    return 0, ""

  def plain(self, argv):
    assert argv == ["systemctl", "is-active", "modem.service"]
    return (0 if self.state == "active" else 3), self.state + "\n"

  def run(self, seconds):
    for _ in range(int(seconds / 5)):
      self.m.tick(self.t)
      self.t += 5


def test_on_nothing_is_touched():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.run(600)
    s.state = "inactive"                       # stopped by somebody else: not ours to start
    s.run(600)
    assert s.calls == []


def test_off_it_is_stopped_at_once_and_only_once():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.run(20)
    s.want = False
    s.run(5)
    assert s.calls == ["stop"] and s.state == "inactive"
    s.run(600)
    assert s.calls == ["stop"]


def test_on_again_it_is_started_at_once():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.want = False
    s.run(60)
    s.want = True
    s.run(5)
    assert s.calls == ["stop", "start"] and s.state == "active"
    s.run(600)
    assert s.calls == ["stop", "start"] and not os.path.exists(s.path)


def test_after_a_restart_of_the_device_it_is_stopped_again():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.want = False
    s.run(60)
    s.path = os.path.join(folder, "after the restart")     # /dev/shm is empty and the system has started it
    s.state = "active"
    s.new()
    s.run(5)
    assert s.calls == ["stop", "stop"] and s.state == "inactive"


def test_a_restart_of_this_program_forgets_nothing():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.want = False
    s.run(60)
    s.new()
    s.run(60)
    assert s.calls == ["stop"]
    s.want = True
    s.new()
    s.run(5)
    assert s.calls == ["stop", "start"]


def test_something_else_starting_it_does_not_last():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.want = False
    s.run(60)
    s.state = "activating"
    s.run(M.LOOK_S + 5)
    assert s.calls == ["stop", "stop"] and s.state == "inactive"


def test_a_command_that_fails_is_tried_again_without_hurry():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.works, s.want = False, False
    s.run(60)
    assert s.state == "active" and 3 <= len(s.calls) <= 5
    s.works = True
    s.run(M.LOOK_S + 5)
    assert s.state == "inactive"


def test_while_it_is_still_stopping_nothing_more_is_asked():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.want, s.state = False, "deactivating"
    s.run(60)
    assert s.calls == []


def test_no_answer_about_the_setting_changes_nothing():
  with tempfile.TemporaryDirectory() as folder:
    s = System(folder)
    s.want = None
    s.run(60)
    s.want = False
    s.run(20)
    s.want = None
    s.run(60)
    assert s.calls == ["stop"] and s.state == "inactive"


def text(*path):
  with open(os.path.join(OP, *path), encoding="utf-8") as f:
    return f.read()


def test_it_ships_on_and_is_on_both_pages():
  assert text("common", "params_keys.h").count('    {"MobileData", {PERSISTENT | BACKUP, BOOL, "1"}},\n') == 1
  page = text("selfdrive", "ui", "mici", "layouts", "settings", "network", "network_layout.py")
  assert page.count('BigParamControl("mobile data", "MobileData",') == 1 and page.count("      self._mobile_data_btn,\n") == 1
  assert "self._mobile_data_btn.set_visible" not in page          # there whatever the subscription
  assert "self._mobile_data_btn.refresh()" in page[page.index("  def show_event(self):"):page.index("  def hide_event(self):")]
  panels = json.loads(text("sunnypilot", "sunnylink", "settings_ui.json"))["panels"]
  [(panel, item)] = [(p["id"], i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == "MobileData"]
  words = " ".join(item["description"].split())
  assert panel == "device" and words.endswith("Default on.") and "cannot be turned on again from this page" in words


def test_the_routers_program_runs_it_whatever_happens_to_the_rest():
  src = text("sunnypilot", "car_router", "car_routerd.py")
  loop = src[src.index("  while True:"):]
  assert loop.count("try:") == 2 and loop.index("daemon.tick()") < loop.index("mobile.tick(time.monotonic())")
