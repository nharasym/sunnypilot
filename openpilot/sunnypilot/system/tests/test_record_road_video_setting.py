"""
HL-FEAT(video-toggle): the RecordRoadVideo switch gates the two HD road files (fcamera.hevc, ecamera.hevc) the way RecordFront gates
the cabin file. Checked where it lives: params_keys.h (declared once, default "1" = stock recording, because C++ Params::get has no
default fallback), loggerd.h (the two road encoder blocks read it; cabin, livestreams and qcamera untouched), the toggles.yaml source
and the compiled settings_ui.json. Source-text checks only (stdlib), so nothing reads or writes real params. unittest.TestCase with
no setUp state: the device gate shim runs `inst = cls(); inst.setUp(); fn(inst)`.
"""
import ast
import json
import os
import re
import unittest

import openpilot

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
LOGGERD_H = os.path.join(OPENPILOT, "system", "loggerd", "loggerd.h")
LOGGERD_CC = os.path.join(OPENPILOT, "system", "loggerd", "loggerd.cc")
CAR_INTERFACES = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "car", "interfaces.py")
TOGGLES_YAML = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui_src", "pages", "toggles.yaml")
SETTINGS_JSON = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui.json")

KEY = "RecordRoadVideo"
MARKER = "HL-FEAT(video-toggle)"
READ = f'.record = Params().getBool("{KEY}")'
TITLE = "Record HD Road Video"


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _encoder_block(text: str, name: str) -> str:
  m = re.search(rf"const EncoderInfo {name} = \{{(.*?)\n\}};", text, re.S)
  if m is None:
    raise AssertionError(f"{name} not found in loggerd.h")
  return m.group(1)


def _yaml_section_items(text: str, section_id: str) -> list[str]:
  """The item keys of `- id: <section_id>` up to the next top-level section (stdlib only)."""
  lines = text.splitlines()
  keys, inside = [], False
  for line in lines:
    m = re.match(r"^- id: (\w+)\s*$", line)
    if m:
      inside = m.group(1) == section_id
      continue
    if inside:
      k = re.match(r"^  - key: (\w+)\s*$", line)
      if k:
        keys.append(k.group(1))
  return keys


def _yaml_item_block(text: str, key: str) -> str:
  """The lines of `- key: <key>` up to the next item at the same indent (stdlib only)."""
  lines = text.splitlines()
  for i, line in enumerate(lines):
    m = re.match(r"^(\s*)- key: (\w+)\s*$", line)
    if m and m.group(2) == key:
      indent = len(m.group(1))
      block = [line]
      for nxt in lines[i + 1:]:
        stripped = nxt.lstrip()
        if stripped and (len(nxt) - len(stripped)) <= indent and not stripped.startswith('#'):
          break
        block.append(nxt)
      return "\n".join(block)
  raise AssertionError(f"{key} not in toggles.yaml")


def _json_holders(obj, path=()):
  if isinstance(obj, dict):
    if obj.get("key") == KEY:
      yield path, obj
    for k, v in obj.items():
      yield from _json_holders(v, path + (k,))
  elif isinstance(obj, list):
    for i, v in enumerate(obj):
      yield from _json_holders(v, path + (i,))


class TestParamDeclared(unittest.TestCase):
  def test_declared_once_default_on(self):
    text = _read(PARAMS_KEYS_H)
    self.assertEqual(len(re.findall(rf'\{{"{KEY}",', text)), 1)
    self.assertRegex(text, rf'\{{"{KEY}", \{{PERSISTENT \| BACKUP, BOOL, "1"\}}\}}')

  def test_marker_above(self):
    lines = _read(PARAMS_KEYS_H).splitlines()
    idx = next(i for i, line in enumerate(lines) if f'{{"{KEY}",' in line)
    self.assertTrue(any(MARKER in line for line in lines[max(0, idx - 2):idx]))

  def test_not_a_car_start_param(self):
    # loggerd reads its own params; the car-start lists are for keys opendbc reads at car start
    for node in ast.walk(ast.parse(_read(CAR_INTERFACES))):
      if isinstance(node, ast.Constant) and node.value == KEY:
        self.fail(f"{KEY} is listed in sunnypilot/selfdrive/car/interfaces.py")


class TestLoggerdGate(unittest.TestCase):
  def test_two_record_reads(self):
    self.assertEqual(_read(LOGGERD_H).count(READ), 2)

  def test_reads_sit_in_the_road_blocks(self):
    text = _read(LOGGERD_H)
    for name, filename in (("main_road_encoder_info", "fcamera.hevc"), ("main_wide_road_encoder_info", "ecamera.hevc")):
      block = _encoder_block(text, name)
      self.assertEqual(block.count(READ), 1, name)
      self.assertIn(f'.filename = "{filename}"', block)
      # designated initialisers keep declaration order: filename, record, get_settings
      self.assertLess(block.index(".filename"), block.index(READ))
      self.assertLess(block.index(READ), block.index(".get_settings"))

  def test_cabin_and_streams_untouched(self):
    text = _read(LOGGERD_H)
    self.assertIn('.record = Params().getBool("RecordFront")', _encoder_block(text, "main_cabin_encoder_info"))
    for name in ("stream_road_encoder_info", "stream_wide_road_encoder_info", "stream_cabin_encoder_info"):
      self.assertIn(".record = false", _encoder_block(text, name), name)
    self.assertNotIn(".record", _encoder_block(text, "qcam_encoder_info"))

  def test_loggerd_cc_gate_sites(self):
    # parity tripwire: loggerd.cc writes the header and creates the writer only when the encoder records
    self.assertEqual(_read(LOGGERD_CC).count("if (encoder_info.record)"), 2)


class TestSunnylinkEntry(unittest.TestCase):
  def test_yaml_item(self):
    text = _read(TOGGLES_YAML)
    self.assertEqual(_yaml_section_items(text, "recording")[-3:], ["RecordFront", "RecordAudio", KEY])
    block = _yaml_item_block(text, KEY)
    self.assertIn(MARKER, block)
    self.assertRegex(block, r"(?m)^\s+widget: toggle$")
    self.assertRegex(block, r"(?m)^\s+needs_onroad_cycle: true$")
    self.assertRegex(block, rf"(?m)^\s+title: {TITLE}$")

  def test_json_single_holder(self):
    holders = list(_json_holders(json.loads(_read(SETTINGS_JSON))))
    self.assertEqual(len(holders), 1)
    path, item = holders[0]
    data = json.loads(_read(SETTINGS_JSON))
    panel = data[path[0]][path[1]]
    section = panel[path[2]][path[3]]
    self.assertEqual(panel.get("id"), "toggles")
    self.assertEqual(section.get("id"), "recording")
    self.assertEqual(item.get("widget"), "toggle")
    self.assertIs(item.get("needs_onroad_cycle"), True)
    self.assertNotIn("enablement", item)
    self.assertNotIn("visibility", item)

  def test_description_wording(self):
    item = next(obj for _, obj in _json_holders(json.loads(_read(SETTINGS_JSON))))
    self.assertIn("Takes effect at the next start", item["description"])
    self.assertIn("Default on", item["description"])


if __name__ == "__main__":
  unittest.main()
