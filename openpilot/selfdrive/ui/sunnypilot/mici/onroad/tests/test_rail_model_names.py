"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(startup-rail) r76: Default slots get their built-in names, runner-matched (the owner 2026-12-09).
The ready drum names the models that actually drive. Pure: imports only startup_phases, touches no params.
"""
import unittest
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_phases import (
  MODEL_NAME_S, READY_WORD_S, RailInputs, RailMode, StartupPhases, resolve_model_names, short_model_name,
)

# the built-in models' display names as model_info.default_model_name() builds them for the Models page
DEFAULT_BIG = "Fairy Tale Model v1.1 (Default)"
DEFAULT_SMALL = "Crumbly Cheddar (Default)"
# the bundles on the car on 2026-12-09 (eGPU slot since set to Default)
BIG = "Warthog Model (December 02, 2026)"
SMALL = "Smoked Cheddar Model (November 24, 2026)"

PROCS = frozenset({"card", "selfdrived", "plannerd", "controlsd", "modeld_tinygrad", "modeld", "radard", "pandad"})


def _in(t=0.0, started=True, dock=True, cam=False, sd=False, loading=False, active=None, failed=False, big=False,
        small=False, uncompiled=False, dead=None, running=None, names=(), mic=True, spk=True):
  return RailInputs(t=t, started=started, chestnut_present=dock, camera_seen=cam, selfdrive_seen=sd,
                    big_model_loading=loading, chestnut_active=active, chestnut_failed=failed,
                    model_big_seen=big, model_small_seen=small, chestnut_uncompiled=uncompiled, dead_process=dead,
                    procs_ok=PROCS if running is None else frozenset(running), model_names=tuple(names),
                    mic_running=mic, speaker_running=spk)


def _boot(p, t0=0.0):
  """Replay the measured dock boot order up to the first big frame (see test_startup_phases.py)."""
  out = [p.update(_in(t=t0, running=()))]
  out.append(p.update(_in(t=t0 + 1, cam=True, running=())))
  out.append(p.update(_in(t=t0 + 1.1, cam=True, running=("card",))))
  out.append(p.update(_in(t=t0 + 1.2, cam=True, running=("card", "selfdrived"))))
  out.append(p.update(_in(t=t0 + 1.4, cam=True, running=("card", "selfdrived", "plannerd"))))
  out.append(p.update(_in(t=t0 + 1.6, cam=True, running=("card", "selfdrived", "plannerd", "controlsd"))))
  out.append(p.update(_in(t=t0 + 6, cam=True, sd=True)))
  out.append(p.update(_in(t=t0 + 15, cam=True, sd=True, loading=True)))
  out.append(p.update(_in(t=t0 + 34, cam=True, sd=True, loading=True, active=True)))
  out.append(p.update(_in(t=t0 + 37, cam=True, sd=True, loading=False, active=True)))
  out.append(p.update(_in(t=t0 + 37.1, cam=True, sd=True, loading=False, active=True, big=True)))
  return out


class TestResolveModelNames(unittest.TestCase):
  def test_a_dock_with_a_default_egpu_slot_names_both_built_in_models(self):
    # the 2026-12-09 boot: the eGPU slot on Default puts the stock runner up, which drives the built-in big model
    # with the built-in small as its standby; the small slot's pick (Smoked Cheddar) is not running and is not named
    assert resolve_model_names(True, None, SMALL, DEFAULT_BIG, DEFAULT_SMALL) == (DEFAULT_BIG, DEFAULT_SMALL)
    assert resolve_model_names(True, "", SMALL, DEFAULT_BIG, DEFAULT_SMALL) == (DEFAULT_BIG, DEFAULT_SMALL)
    # both slots on Default reads the same
    assert resolve_model_names(True, None, None, DEFAULT_BIG, DEFAULT_SMALL) == (DEFAULT_BIG, DEFAULT_SMALL)

  def test_b_dock_with_a_big_bundle_names_it_and_the_small_slot(self):
    # a sunnypilot bundle on the eGPU slot: the tinygrad runner drives it with the small slot's bundle as the small side
    assert resolve_model_names(True, BIG, SMALL, DEFAULT_BIG, DEFAULT_SMALL) == (BIG, SMALL)
    # an empty small slot under a big bundle gets the built-in small's name
    assert resolve_model_names(True, BIG, None, DEFAULT_BIG, DEFAULT_SMALL) == (BIG, DEFAULT_SMALL)
    assert resolve_model_names(True, BIG, "", DEFAULT_BIG, DEFAULT_SMALL) == (BIG, DEFAULT_SMALL)

  def test_c_no_dock_leaves_the_big_tag_empty_and_names_the_small_slot(self):
    # without the dock the small slot's bundle runs; the eGPU slot's pick does not, whatever it holds
    assert resolve_model_names(False, None, SMALL, DEFAULT_BIG, DEFAULT_SMALL) == ("", SMALL)
    assert resolve_model_names(False, BIG, SMALL, DEFAULT_BIG, DEFAULT_SMALL) == ("", SMALL)

  def test_no_dock_and_a_default_small_slot_names_the_built_in_small(self):
    # a Default small slot without the dock puts the stock runner up with the built-in small model
    assert resolve_model_names(False, None, None, DEFAULT_BIG, DEFAULT_SMALL) == ("", DEFAULT_SMALL)
    assert resolve_model_names(False, BIG, "", DEFAULT_BIG, DEFAULT_SMALL) == ("", DEFAULT_SMALL)

  def test_unknown_defaults_degrade_to_the_pre_r76_look(self):
    # the widget passes "" defaults if model_info is unavailable: an unnamed slot is dropped from the drum as before
    assert resolve_model_names(True, None, SMALL, "", "") == ("", "")
    assert resolve_model_names(True, BIG, None, "", "") == (BIG, "")
    assert resolve_model_names(False, None, None, "", "") == ("", "")

  def test_short_names_of_the_built_in_models_fit_the_label(self):
    # short_model_name strips the parenthesised "(Default)" and the word "Model" for the 240 px label
    assert short_model_name(DEFAULT_BIG) == "Fairy Tale v1.1"
    assert short_model_name(DEFAULT_SMALL) == "Crumbly Cheddar"
    assert short_model_name(BIG) == "Warthog"
    assert short_model_name(SMALL) == "Smoked Cheddar"


class TestDrumNamesTheBuiltInModels(unittest.TestCase):
  def test_ready_then_big_fairy_tale_then_small_crumbly_cheddar(self):
    # the drum after "ready" with the names case (a) resolves to, through short_model_name like the real widget
    names = resolve_model_names(True, None, SMALL, DEFAULT_BIG, DEFAULT_SMALL)
    assert names == ("Fairy Tale Model v1.1 (Default)", "Crumbly Cheddar (Default)")
    p = StartupPhases()
    _boot(p)
    def at(dt):
      return p.update(_in(t=37.1 + dt, cam=True, sd=True, active=True, big=True, names=names))
    assert at(0.0).label == "ready" and at(0.0).visible
    assert at(READY_WORD_S + 0.05).label == "big Fairy Tale v1.1"
    assert at(READY_WORD_S + MODEL_NAME_S + 0.05).label == "small Crumbly Cheddar"
    s = at(READY_WORD_S + 2 * MODEL_NAME_S - 0.05)
    assert s.visible and s.mode == RailMode.READY
    assert not at(READY_WORD_S + 2 * MODEL_NAME_S + 0.05).visible
    assert "Smoked Cheddar" not in {at(READY_WORD_S + 0.5).label, at(READY_WORD_S + MODEL_NAME_S + 0.5).label}

  def test_no_dock_default_small_slot_drum_says_only_small_crumbly_cheddar(self):
    names = resolve_model_names(False, None, None, DEFAULT_BIG, DEFAULT_SMALL)
    p = StartupPhases()
    def at(dt):
      return p.update(_in(t=52 + dt, dock=False, cam=True, sd=True, small=True, names=names))
    assert at(0).label == "ready"
    assert at(READY_WORD_S + 0.5).label == "small Crumbly Cheddar"
    assert not at(READY_WORD_S + MODEL_NAME_S + 0.05).visible
