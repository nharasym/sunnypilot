"""HL-FEAT(truck-cam): source contracts of the wiring. The config files are read as text; no Params."""
import itertools
import json
import os
import unittest

from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.sunnypilot.stop_line.tests.test_wiring import function_source, python_files_mentioning, read, top_imports
from openpilot.sunnypilot.truck_cam import truck_camd as D

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "truck_cam")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")
KEY = "TruckRoomCamera"


class TestWiring(unittest.TestCase):
  def test_it_is_no_reason_to_refuse_to_drive(self):
    self.assertEqual(read(os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")).count("self.ignored_processes.add('truck_camd')"), 1)

  def test_one_reader(self):
    self.assertEqual(python_files_mentioning("truckCamSP"), ["cereal/services.py", "sunnypilot/modeld_v2/modeld.py", "sunnypilot/modeld_v2/truck_room.py",
                                                             "sunnypilot/truck_cam/truck_camd.py"])

  def test_polite_before_anything_heavy(self):
    body = function_source(os.path.join(PKG, "truck_camd.py"), "run")
    first = [line.strip() for line in body.split("\n")[1:3]]
    self.assertEqual(first, ["from openpilot.sunnypilot.stop_line.stop_lined import be_polite", "be_polite()"])
    self.assertEqual(top_imports(os.path.join(PKG, "truck_camd.py")), ["dataclasses", "time"])
    self.assertEqual(top_imports(os.path.join(PKG, "truck_model.py")), ["numpy", "openpilot.sunnypilot.stop_line.finder", "os"])

  def test_it_only_listens_and_sends_its_own_message(self):
    src = read(os.path.join(PKG, "truck_camd.py")) + read(os.path.join(PKG, "vehicle_watch.py")) + read(os.path.join(PKG, "truck_model.py"))
    self.assertEqual((src.count("messaging.PubMaster([SERVICE])"), src.count("PubMaster"), src.count(".send(")), (1, 1, 1))
    for word in ("Params(", ".put(", "put_bool", "sendcan", "open(", "subprocess", "socket", "requests"):
      self.assertNotIn(word, src, word)

  def test_when_it_runs(self):
    cond = function_source(PROCESS_CONFIG, "truck_cam")
    space = {}
    exec("def truck_cam(started, params, CP):\n" + "\n".join(cond.split("\n")[1:]), space)
    for room, camera, log_only in itertools.product((0, 1), repeat=3):
      p = type("P", (), {"get_bool": staticmethod(lambda k, d={"TruckRoom": room, KEY: camera, "TruckRoomLog": log_only}: bool(d[k]))})
      self.assertEqual(bool(space["truck_cam"](True, p, None)), bool(room or camera or log_only))
      self.assertFalse(space["truck_cam"](False, p, None))
    line = '  PythonProcess("truck_camd", "openpilot.sunnypilot.truck_cam.truck_camd", truck_cam, enabled=not PC),  # HL-FEAT(truck-cam)\n'
    self.assertEqual(read(PROCESS_CONFIG).count(line), 1)

  def test_the_switch_ships_off_and_is_on_the_steering_page(self):
    keys = read(os.path.join(OP, "common", "params_keys.h"))
    self.assertEqual((keys.count(KEY), keys.count('    {"%s", {PERSISTENT | BACKUP, BOOL, "0"}},\n' % KEY)), (1, 1))
    self.assertEqual(python_files_mentioning(KEY), ["sunnypilot/modeld_v2/modeld.py", "sunnypilot/truck_cam/truck_camd.py", "system/manager/process_config.py"])
    panels = json.loads(read(os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")))["panels"]
    held = [(p["id"], s["id"], i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") in ("TruckRoom", KEY)]
    self.assertEqual([(p, s, i["key"], i["widget"]) for p, s, i in held],
                     [("steering", "blendful_low_speed", "TruckRoom", "toggle"), ("steering", "blendful_low_speed", KEY, "toggle")])
    self.assertEqual(held[1][2]["enablement"], [{"type": "param", "key": "Blendful", "equals": True}])
    for words in ("6 to 10 inches", "nothing moves", "Default off."):
      self.assertIn(words, held[1][2]["description"])

  def test_the_message(self):
    service = SERVICE_LIST["truckCamSP"]
    self.assertEqual((service.should_log, service.frequency, service.decimation), (True, 20.0, None))
    self.assertEqual(custom.TruckCamSP.schema.node.id, 0xa30662f84033036c)
    self.assertEqual(log.Event.schema.fields["truckCamSP"].proto.ordinal.explicit, 143)
    self.assertEqual(dict(custom.TruckCamSP.State.schema.enumerants), {"idle": D.IDLE, "looking": D.LOOKING, "noCalibration": D.NO_CALIBRATION, "noCamera": D.NO_CAMERA})


if __name__ == "__main__":
  unittest.main()
