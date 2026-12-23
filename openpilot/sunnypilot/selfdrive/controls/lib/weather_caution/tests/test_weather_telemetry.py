"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): LongitudinalPlanSP.weatherCaution: the schema (ordinal, field order, the two enums against
# the Python numbers) and what fill() writes, read back through bytes as the log would hold it. unittest.TestCase,
# setUp only, fake params only.
import unittest
from unittest.mock import patch

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import Level, Reason
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import BrokenParams, Rig

Schema = custom.LongitudinalPlanSP.WeatherCaution
FIELDS = ("level", "reason", "gapLocked", "accelLimit", "limiting", "timeLeft", "slipCount", "boostFade", "switchOn", "fault")


def camel(name: str) -> str:
  head, *rest = name.lower().split('_')
  return head + ''.join(w.capitalize() for w in rest)


def members(cls) -> dict[str, int]:
  return {camel(k): v for k, v in vars(cls).items() if k.isupper()}


def filled(wc) -> dict:
  """fill() into a real message, through bytes and back: what the log would hold."""
  msg = custom.LongitudinalPlanSP.new_message()
  wc.fill(msg)
  with custom.LongitudinalPlanSP.from_bytes(msg.to_bytes()) as r:
    return r.weatherCaution.to_dict()


class TestSchema(unittest.TestCase):
  def test_field_is_ordinal_11(self):
    # a port that lands an upstream @11 must renumber ours, not silently collide
    field = custom.LongitudinalPlanSP.schema.fields['weatherCaution']
    self.assertEqual(field.proto.ordinal.explicit, 11)

  def test_fields_in_order(self):
    self.assertEqual(tuple(Schema.schema.fieldnames), FIELDS)
    for i, name in enumerate(FIELDS):
      self.assertEqual(Schema.schema.fields[name].proto.ordinal.explicit, i, name)

  def test_python_levels_and_reasons_match_the_schema(self):
    self.assertEqual(members(Level), dict(Schema.Level.schema.enumerants))
    self.assertEqual(members(Reason), dict(Schema.Reason.schema.enumerants))

  def test_relaxed_is_the_logs_relaxed(self):
    self.assertEqual(int(W.RELAXED), 2)

  def test_passing_acceleration_has_the_soft_end_and_the_block_bit(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.pass_accel import Block, End
    ends = dict(custom.LongitudinalPlanSP.PassAccel.EndReason.schema.enumerants)
    self.assertEqual(ends['weatherCaution'], End.WEATHER_CAUTION)
    self.assertEqual(End.WEATHER_CAUTION, 31)
    self.assertEqual(max(ends.values()), 31)
    self.assertGreater(End.WEATHER_CAUTION, End.SIGNAL_OFF)   # in the soft range
    self.assertEqual(Block.WEATHER_CAUTION, 1 << 23)


class TestFill(unittest.TestCase):
  def setUp(self):
    self.rig = Rig()
    self.rig.request = 2.0
    self.rig.step()

  def test_on_and_normal(self):
    self.assertEqual(filled(self.rig.wc), {
      'level': 'normal', 'reason': 'none', 'gapLocked': False, 'accelLimit': 2.0, 'limiting': False, 'timeLeft': 0.0,
      'slipCount': 0, 'boostFade': 1.0, 'switchOn': True, 'fault': False})

  def test_the_frame_of_the_slip(self):
    self.rig.slip()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['limiting'], d['slipCount']), ('slip', 'slip', True, True, 1))
    self.assertEqual(d['timeLeft'], 600.0)
    self.assertAlmostEqual(d['accelLimit'], 1.95, places=6)
    self.assertAlmostEqual(d['boostFade'], 0.9, places=6)

  def test_two_seconds_into_the_slip(self):
    self.rig.slip()
    self.rig.seconds(2.0)
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['gapLocked'], d['limiting'], d['boostFade']), ('slip', True, True, 0.0))
    self.assertAlmostEqual(d['accelLimit'], 0.8, places=6)
    self.assertAlmostEqual(d['timeLeft'], 598.0, places=3)

  def test_not_limiting_when_the_request_is_under_the_limit(self):
    self.rig.slip()
    self.rig.seconds(2.0, request=0.3)
    d = filled(self.rig.wc)
    self.assertEqual((d['gapLocked'], d['limiting']), (True, False))

  def test_forced_levels(self):
    for forced, name in ((Level.WET, 'wet'), (Level.ICY, 'icy'), (Level.SLIP, 'slip')):
      rig = Rig(forced=forced)
      rig.step()
      d = filled(rig.wc)
      self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['timeLeft']), (name, 'forced', True, 0.0))

  def test_the_count_stops_at_the_fields_size(self):
    self.rig.wc._slip_count = 70000
    self.assertEqual(filled(self.rig.wc)['slipCount'], 65535)

  def test_switch_off(self):
    rig = Rig(on=False)
    rig.step(lamp=True)
    d = filled(rig.wc)
    self.assertEqual((d['level'], d['gapLocked'], d['switchOn'], d['accelLimit'], d['boostFade']), ('normal', False, False, 2.0, 1.0))

  def test_a_car_without_openpilot_longitudinal(self):
    rig = Rig(op_long=False)
    rig.step(lamp=True)
    d = filled(rig.wc)
    self.assertEqual((d['level'], d['gapLocked'], d['switchOn']), ('normal', False, False))

  def test_a_fault(self):
    rig = Rig(params=BrokenParams())
    with patch.object(W, "cloudlog"):
      rig.step(lamp=True)
    d = filled(rig.wc)
    self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['fault'], d['switchOn']), ('normal', 'none', False, True, False))

  def test_a_fault_during_a_slip_reads_normal(self):
    self.rig.slip()
    with patch.object(W, "cloudlog"), patch.object(W, "slip_starts", side_effect=RuntimeError("boom")):
      self.rig.step()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['timeLeft'], d['fault']), ('normal', 'none', False, 0.0, True))

  def test_fill_never_raises(self):
    self.rig.wc.fill(None)
    self.rig.wc.fill(object())
    self.rig.wc.fill(custom.CarStateSP.new_message())   # a message without the field


if __name__ == "__main__":
  unittest.main()
