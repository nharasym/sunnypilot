"""HL-FEAT(cell-check): source contracts of the wiring. The config files are read as text; no Params."""
import json
import os

from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.sunnypilot.cell_check import cell_checkd as D
from openpilot.sunnypilot.stop_line.tests.test_wiring import function_source, python_files_mentioning, read, top_imports

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PKG = os.path.join(OP, "sunnypilot", "cell_check")
PROCESS_CONFIG = os.path.join(OP, "system", "manager", "process_config.py")


def test_it_is_no_reason_to_refuse_to_drive():
  assert read(os.path.join(OP, "selfdrive", "selfdrived", "selfdrived.py")).count("self.ignored_processes.add('cell_checkd')") == 1


def test_nothing_reads_it():
  assert python_files_mentioning(D.SERVICE) == ["cereal/services.py", "sunnypilot/cell_check/cell_checkd.py"]


def test_when_it_runs():
  space = {}
  exec("def cell_check(started, params, CP):\n" + "\n".join(function_source(PROCESS_CONFIG, "cell_check").split("\n")[1:]), space)
  for on in (False, True):
    p = type("P", (), {"get_bool": staticmethod(lambda k, d={"CellCheck": on}: d[k])})
    assert space["cell_check"](True, p, None) is on and not space["cell_check"](False, p, None)
  assert read(PROCESS_CONFIG).count('  PythonProcess("cell_checkd", "openpilot.sunnypilot.cell_check.cell_checkd", cell_check, enabled=not PC),') == 1


def test_it_only_sends_its_own_message():
  src = read(os.path.join(PKG, "cell_checkd.py"))
  assert (src.count("PubMaster([SERVICE])"), src.count("PubMaster"), src.count("pm.send(")) == (1, 1, 1)
  for word in ("Params(", ".put(", "put_bool", "sendcan", "SubMaster", "gpsLocation"):
    assert word not in src.replace("self.got.put(got)", ""), word
  body = function_source(os.path.join(PKG, "cell_checkd.py"), "run")
  assert [line.strip() for line in body.split("\n")[1:3]] == ["from openpilot.sunnypilot.stop_line.stop_lined import be_polite", "be_polite()"]


def test_the_root_part_stands_alone():
  """it runs without openpilot, and with Python's own modules only"""
  assert not [m for m in top_imports(os.path.join(PKG, "probe.py")) if m.startswith("openpilot")]


def test_no_address_of_the_owner_is_in_the_source():
  for name in ("probe.py", "cell_checkd.py"):
    assert "192.168." not in read(os.path.join(PKG, name))


def test_the_switch_ships_off_and_says_what_it_sends():
  keys = read(os.path.join(OP, "common", "params_keys.h"))
  assert keys.count('    {"CellCheck", {PERSISTENT | BACKUP, BOOL, "0"}},\n') == 1
  panels = json.loads(read(os.path.join(OP, "sunnypilot", "sunnylink", "settings_ui.json")))["panels"]
  [(panel, item)] = [(p["id"], i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == "CellCheck"]
  text = " ".join(item["description"].split())
  assert panel == "device" and text.endswith("Default off.") and "12 MB an hour" in text and "public speed test" in text


def test_the_message():
  s = SERVICE_LIST[D.SERVICE]
  assert (s.should_log, s.frequency, s.decimation) == (True, 0.2, None)
  assert custom.CellCheckSP.schema.node.id == 0xbd443b539493bc68 and log.Event.schema.fields[D.SERVICE].proto.ordinal.explicit == 141
  assert "customReserved15" not in log.Event.schema.fields
