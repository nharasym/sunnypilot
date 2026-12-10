"""
HL-FEAT(blendful-readout): sunnypilot #2172 removed the comma four's Blendful number box. r77 brings it back behind
BlendfulReadout (sunnylink, default on). These tests read the source and the settings files only: no raylib, no Params,
no sockets, so they run on the Mac and in the on-device gate alike.
"""
import ast
import json
import os
import re
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), *[os.pardir] * 5))
PARAMS_KEYS = os.path.join(ROOT, "openpilot", "common", "params_keys.h")
SETTINGS_JSON = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui.json")
VISUALS_YAML = os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "settings_ui_src", "pages", "visuals.yaml")
UI_STATE_SP = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "ui_state.py")
TICI_RENDERER = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "onroad", "model_renderer.py")
MICI_RENDERER = os.path.join(ROOT, "openpilot", "selfdrive", "ui", "sunnypilot", "mici", "onroad", "model_renderer.py")
KEY = "BlendfulReadout"


def _read(path):
  with open(path) as f:
    return f.read()


def _panels():
  return json.loads(_read(SETTINGS_JSON))["panels"]


def _hud_items():
  panel = next(p for p in _panels() if p["id"] == "visuals")
  section = next(s for s in panel.get("sections", []) if s["id"] == "hud_elements")
  return section.get("items", [])


def _blendful_renderer_calls(path):
  return [n for n in ast.walk(ast.parse(_read(path)))
          if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "BlendfulRenderer"]


def _method(path, cls, name):
  tree = ast.parse(_read(path))
  klass = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls)
  return next(n for n in klass.body if isinstance(n, ast.FunctionDef) and n.name == name)


class TestBlendfulReadoutSetting(unittest.TestCase):
  def test_param_declared_once_default_on(self):
    keys = _read(PARAMS_KEYS)
    self.assertEqual(len(re.findall(rf'\{{"{KEY}",', keys)), 1)
    self.assertRegex(keys, rf'\{{"{KEY}", \{{PERSISTENT \| BACKUP, BOOL, "1"\}}\}}')

  def test_switch_sits_in_hud_elements_after_chevron_info(self):
    # the Models page is not remotely configurable (remote_configurable: false), so the switch lives on Visuals
    keys = [item["key"] for item in _hud_items()]
    self.assertEqual(keys.count(KEY), 1)
    self.assertEqual(keys[keys.index(KEY) - 1], "ChevronInfo")
    self.assertEqual(len(re.findall(rf'"key": "{KEY}"', _read(SETTINGS_JSON))), 1)  # on no other page either

  def test_its_page_can_be_changed_from_sunnylink(self):
    holders = [p for p in _panels() if any(i.get("key") == KEY for s in p.get("sections", []) for i in s.get("items", []))]
    self.assertEqual([p["id"] for p in holders], ["visuals"])
    self.assertIs(holders[0].get("remote_configurable"), True)

  def test_switch_greys_out_only_without_blendful(self):
    item = next(i for i in _hud_items() if i["key"] == KEY)
    self.assertEqual(item["widget"], "toggle")
    # no custom-model capability rule: ModelRunnerTypeCache is cleared at every onroad edge and could grey it out while parked
    self.assertEqual(item["enablement"], [{"type": "param", "key": "Blendful", "equals": True}])
    self.assertNotIn("visibility", item)

  def test_switch_works_while_driving(self):
    item = next(i for i in _hud_items() if i["key"] == KEY)
    self.assertFalse(item.get("needs_onroad_cycle", False))
    self.assertNotIn("offroad", json.dumps(item.get("enablement", [])).lower())
    self.assertNotIn("not_engaged", json.dumps(item.get("enablement", [])).lower())

  def test_yaml_entry_is_marked(self):
    self.assertRegex(_read(VISUALS_YAML), rf"HL-FEAT\(blendful-readout\)[^\n]*\n(?:\s*#[^\n]*\n)*\s*- key: {KEY}\n")

  def test_ui_reads_it_in_the_params_thread_default_on(self):
    init = ast.unparse(_method(UI_STATE_SP, "UIStateSP", "__init__"))
    self.assertIn("self.blendful_readout: bool = True", init)
    update_params = ast.unparse(_method(UI_STATE_SP, "UIStateSP", "update_params"))
    self.assertIn(f"self.blendful_readout = self.params.get('{KEY}', return_default=True)", update_params)
    self.assertEqual(_read(UI_STATE_SP).count(f"'{KEY}'") + _read(UI_STATE_SP).count(f'"{KEY}"'), 1)  # read in one place only

  def test_comma_four_shows_it_and_the_comma_3x_does_not(self):
    tici, = _blendful_renderer_calls(TICI_RENDERER)
    self.assertEqual({k.arg: ast.literal_eval(k.value) for k in tici.keywords}, {"readout": False})
    mici, = _blendful_renderer_calls(MICI_RENDERER)
    self.assertEqual({k.arg: ast.literal_eval(k.value) for k in mici.keywords}, {"rect_relative": True})  # readout defaults on


if __name__ == "__main__":
  unittest.main()
