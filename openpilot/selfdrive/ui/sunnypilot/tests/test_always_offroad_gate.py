# HL-FIX(offroad-park): the force-offroad gate. Pure rule + real capnp readers + source contract (no raylib, no params).
import itertools
import unittest
from pathlib import Path

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.sunnypilot.always_offroad_gate import always_offroad_blocked, always_offroad_blocked_from

UI = Path(__file__).resolve().parents[2]  # openpilot/selfdrive/ui
FIELDS = ("started", "op_enabled", "mads_enabled", "mads_active", "car_state_fresh", "in_park", "standstill")


def _upstream_engaged(started, op_enabled, mads_enabled, **_):
  return started and (op_enabled or mads_enabled)


def _readers(op_enabled=False, mads_enabled=False, mads_active=False, gear="park", standstill=True):
  ss = messaging.new_message("selfdriveState")
  ss.selfdriveState.enabled = op_enabled
  sp = messaging.new_message("selfdriveStateSP")
  sp.selfdriveStateSP.mads.enabled = mads_enabled
  sp.selfdriveStateSP.mads.active = mads_active
  cs = messaging.new_message("carState")
  cs.carState.gearShifter = gear
  cs.carState.standstill = standstill
  return ss.selfdriveState.as_reader(), sp.selfdriveStateSP.as_reader(), cs.carState.as_reader()


class TestRule(unittest.TestCase):
  def test_only_relaxation_is_mads_paused_in_park_at_standstill(self):
    relaxed = []
    for combo in itertools.product((False, True), repeat=len(FIELDS)):
      kw = dict(zip(FIELDS, combo, strict=True))
      new, old = always_offroad_blocked(**kw), _upstream_engaged(**kw)
      if kw["mads_active"] and not kw["mads_enabled"]:
        continue  # impossible state (active implies enabled); covered by the next test
      assert not (new and not old), kw  # never stricter than upstream...
      if old and not new:
        relaxed.append(kw)
    # ...and less strict in exactly one situation
    assert relaxed and all(k["started"] and not k["op_enabled"] and k["mads_enabled"] and not k["mads_active"]
                           and k["car_state_fresh"] and k["in_park"] and k["standstill"] for k in relaxed), relaxed
    assert len(relaxed) == 1

  def test_never_allowed_while_anything_is_actually_controlling(self):
    for combo in itertools.product((False, True), repeat=len(FIELDS)):
      kw = dict(zip(FIELDS, combo, strict=True))
      if kw["started"] and (kw["op_enabled"] or kw["mads_active"]):
        assert always_offroad_blocked(**kw), kw

  def test_mads_paused_needs_park_standstill_and_fresh_car_state(self):
    base = {"started": True, "op_enabled": False, "mads_enabled": True, "mads_active": False,
            "car_state_fresh": True, "in_park": True, "standstill": True}
    assert not always_offroad_blocked(**base)
    for k in ("car_state_fresh", "in_park", "standstill"):
      assert always_offroad_blocked(**{**base, k: False}), k

  def test_offroad_is_never_blocked(self):
    for combo in itertools.product((False, True), repeat=len(FIELDS) - 1):
      kw = dict(zip(FIELDS[1:], combo, strict=True))
      assert not always_offroad_blocked(started=False, **kw)


class TestCapnpReaders(unittest.TestCase):
  def test_the_reported_case_parked_after_an_lda_press_is_allowed(self):
    # 2026-12-07 18:09: MADS enabled, paused, gear park, standstill, openpilot off
    assert not always_offroad_blocked_from(True, *_readers(mads_enabled=True), car_state_fresh=True)

  def test_every_other_gear_still_blocks_with_mads_enabled(self):
    for gear in ("drive", "reverse", "neutral", "sport", "low", "unknown", "brake", "eco", "manumatic"):
      assert always_offroad_blocked_from(True, *_readers(mads_enabled=True, gear=gear), car_state_fresh=True), gear

  def test_park_while_rolling_blocks(self):
    assert always_offroad_blocked_from(True, *_readers(mads_enabled=True, standstill=False), car_state_fresh=True)

  def test_openpilot_enabled_in_park_blocks(self):
    assert always_offroad_blocked_from(True, *_readers(op_enabled=True, mads_enabled=True), car_state_fresh=True)

  def test_stale_car_state_blocks(self):
    assert always_offroad_blocked_from(True, *_readers(mads_enabled=True), car_state_fresh=False)

  def test_park_enum_matches_the_schema(self):
    assert _readers()[2].gearShifter == car.CarState.GearShifter.park


class TestSourceContract(unittest.TestCase):
  def test_both_offroad_handlers_use_the_new_gate(self):
    for rel in ("sunnypilot/mici/layouts/settings.py", "sunnypilot/layouts/settings/device.py"):
      src = (UI / rel).read_text()
      body = src[src.index("def _handle_always_offroad"):]
      body = body[:body.index("\n  def ", 10)] if "\n  def " in body[10:] else body
      assert body.count("ui_state.always_offroad_blocked") == 2, rel
      assert "ui_state.engaged" not in body, rel

  def test_ui_state_exposes_the_gate_and_keeps_engaged(self):
    src = (UI / "ui_state.py").read_text()
    assert "def always_offroad_blocked(self) -> bool:" in src
    assert 'self.sm["carState"], self.received_since_started("carState")' in src
    # engaged itself is unchanged: every other 'disengage to ...' guard keeps upstream behaviour
    assert 'return self.started and (self.sm["selfdriveState"].enabled or self.sm["selfdriveStateSP"].mads.enabled)' in src
