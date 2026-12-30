"""HL-FEAT(rear-truck): source contracts of the wiring. The config files are read as text; no Params."""
import itertools
import json
import os

from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.sunnypilot.rear_truck import rear_truckd as D
from openpilot.sunnypilot.stop_line.tests.test_wiring import function_source, python_files_mentioning, read, top_imports

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "rear_truck")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")
LOG, REAR = "TruckRoomLog", "TruckRoomRear"


def test_it_is_no_reason_to_refuse_to_drive():
  assert read(os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")).count("self.ignored_processes.add('rear_truckd')") == 1


def test_one_reader():
  assert python_files_mentioning(D.SERVICE) == ["cereal/services.py", "sunnypilot/modeld_v2/modeld.py", "sunnypilot/modeld_v2/truck_room.py",
                                                "sunnypilot/rear_truck/rear_truckd.py"]


def test_polite_before_anything_heavy():
  body = function_source(os.path.join(PKG, "rear_truckd.py"), "run")
  assert [line.strip() for line in body.split("\n")[1:3]] == ["from openpilot.sunnypilot.stop_line.stop_lined import be_polite", "be_polite()"]
  assert top_imports(os.path.join(PKG, "rear_truckd.py")) == ["dataclasses", "time"]
  assert "numpy" not in top_imports(os.path.join(PKG, "key_picture.py"))        # the recorder imports it


def test_it_only_listens_and_sends_its_own_message():
  src = "".join(read(os.path.join(PKG, f)) for f in ("rear_truckd.py", "rear_watch.py", "key_picture.py"))
  assert (src.count("messaging.PubMaster([SERVICE])"), src.count("PubMaster"), src.count(".send(")) == (1, 1, 1)
  for word in ("Params(", ".put(", "put_bool", "sendcan", "socket", "requests", "urllib", "http"):
    assert word not in src, word
  assert D.SUBSCRIPTIONS == ("modelV2",)                # carState has too many readers already


def test_when_it_runs():
  space = {}
  exec("def rear_truck(started, params, CP):\n" + "\n".join(function_source(PROCESS_CONFIG, "rear_truck").split("\n")[1:]), space)
  for camera, log_only, rear, room in itertools.product((0, 1), repeat=4):
    p = type("P", (), {"get_bool": staticmethod(lambda k, d={"RearCamera": camera, LOG: log_only, REAR: rear, "TruckRoom": room}: bool(d[k]))})
    assert bool(space["rear_truck"](True, p, None)) == bool(camera and (log_only or rear))
    assert not space["rear_truck"](False, p, None)
  assert read(PROCESS_CONFIG).count('  PythonProcess("rear_truckd", "openpilot.sunnypilot.rear_truck.rear_truckd", rear_truck, enabled=not PC),') == 1


def test_both_switches_ship_off_and_are_on_the_steering_page():
  keys = read(os.path.join(OP, "common", "params_keys.h"))
  panels = json.loads(read(os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")))["panels"]
  held = {i.get("key"): (p["id"], s["id"], i) for p in panels for s in p.get("sections", []) for i in s.get("items", [])}
  for key in (LOG, REAR):
    assert keys.count('    {"%s", {PERSISTENT | BACKUP, BOOL, "0"}},\n' % key) == keys.count(key) == 1
    assert held[key][:2] == ("steering", "blendful_low_speed") and held[key][2]["description"].endswith("Default off.")
  assert "never moves the car" in " ".join(held[LOG][2]["description"].split()) and "enablement" not in held[LOG][2]
  assert held[REAR][2]["enablement"] == [{"type": "param", "key": k, "equals": True} for k in ("Blendful", "RearCamera")]


def test_the_log_switch_moves_nothing():
  """its Truck Room gets everything the other one gets, and its answer goes to the log alone"""
  src = read(os.path.join(OP, "sunnypilot", "modeld_v2", "modeld.py"))
  assert src.count("blendful.band = ") == src.count("blendful.band = truck_room.update(") == 1
  lines = [line.strip() for line in src.split("\n") if "truck_room_log" in line]
  assert [line.split("(")[0].split("=")[0].strip() for line in lines] == ["truck_room_log", "truck_room_log.enabled", "seen", "truck_room_log.update",
                                                                          "truck_room_log.fill"]
  assert lines[-1].startswith("truck_room_log.fill(mdv2sp_send.modelDataV2SP.truckRoomLog)")
  assert src.count('truck_room_rear = truck_room.enabled and params.get_bool("TruckRoomRear")') == 1
  assert src.count("rear_trucks(sm, cs_t) if truck_room_rear else None)") == 1
  assert python_files_mentioning("truckRoomLog") == ["sunnypilot/modeld_v2/modeld.py"]       # neither the screen nor anything else reads it


def test_the_message():
  s = SERVICE_LIST[D.SERVICE]
  assert (s.should_log, s.frequency, s.decimation) == (True, 1.0, None)
  assert custom.RearTruckSP.schema.node.id == 0xfc6241ed8877b611 and log.Event.schema.fields[D.SERVICE].proto.ordinal.explicit == 142
  assert "customReserved16" not in log.Event.schema.fields
  assert dict(custom.RearTruckSP.State.schema.enumerants) == {"idle": D.IDLE, "looking": D.LOOKING, "noPicture": D.NO_PICTURE}
