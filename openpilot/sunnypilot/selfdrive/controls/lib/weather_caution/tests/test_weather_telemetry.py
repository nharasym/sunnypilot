"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FEAT(weather-caution): LongitudinalPlanSP.weatherCaution: the schema (ordinal, field order, the three enums against
# the Python numbers, what was added after the first version only at the end) and what fill() writes, read back through
# bytes as the log would hold it. unittest.TestCase, setUp only, fake params only.
import unittest
from unittest.mock import patch

from openpilot.cereal import custom
from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import Level, Reason
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import BrokenParams, NoRoadKeyParams, Rig

Schema = custom.LongitudinalPlanSP.WeatherCaution
FIELDS = ("level", "reason", "gapLocked", "accelLimit", "limiting", "timeLeft", "slipCount", "boostFade", "switchOn", "fault",
          "roadLevel", "roadState", "roadHoldLeft", "roadSwitchOn")
ROAD_OFF = {'roadLevel': 'normal', 'roadState': 'off', 'roadHoldLeft': 0.0, 'roadSwitchOn': False}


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

  def test_the_first_versions_numbers_did_not_move(self):
    # logs written before heavy water existed read exactly as before: both lists were only added to, at the end
    self.assertEqual(dict(Schema.Level.schema.enumerants), {"normal": 0, "wet": 1, "icy": 2, "slip": 3, "heavyWater": 4})
    reasons = dict(Schema.Reason.schema.enumerants)
    self.assertEqual([reasons[n] for n in ("none", "rain", "heavyRain", "snow", "freezingRain", "fog", "slip", "forced", "roadWeather")],
                     list(range(9)))
    self.assertEqual(FIELDS[:10], ("level", "reason", "gapLocked", "accelLimit", "limiting", "timeLeft", "slipCount", "boostFade",
                                   "switchOn", "fault"))

  def test_the_road_states_match_the_schema(self):
    self.assertEqual(dict(Schema.RoadState.schema.enumerants),
                     {"off": RI.OFF, "noMessage": RI.NO_MESSAGE, "noVerdict": RI.NO_VERDICT, "fresh": RI.FRESH, "frozen": RI.FROZEN,
                      "fault": RI.FAULT})
    self.assertEqual((RI.OFF, RI.NO_MESSAGE, RI.NO_VERDICT, RI.FRESH, RI.FROZEN, RI.FAULT), (0, 1, 2, 3, 4, 5))

  def test_the_new_event_took_the_next_free_number(self):
    names = dict(custom.OnroadEventSP.EventName.schema.enumerants)
    self.assertEqual(names["weatherCautionHeavyWater"], 49)
    self.assertEqual(sorted(names.values()), list(range(len(names))))   # no number twice, none left out
    self.assertEqual([names[n] for n in ("weatherCautionWet", "weatherCautionIcy", "weatherCautionSlip", "weatherCautionGapLocked")],
                     [40, 41, 42, 43])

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
      'slipCount': 0, 'boostFade': 1.0, 'switchOn': True, 'fault': False, **ROAD_OFF})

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
    for forced, name, locked in ((Level.WET, 'wet', False), (Level.HEAVY_WATER, 'heavyWater', True), (Level.ICY, 'icy', True),
                                 (Level.SLIP, 'slip', True)):
      rig = Rig(forced=forced)
      rig.step()
      d = filled(rig.wc)
      self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['timeLeft']), (name, 'forced', locked, 0.0))
      self.assertEqual({k: d[k] for k in ROAD_OFF}, ROAD_OFF)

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
    with patch.object(W, "cloudlog"), patch.object(W, "hold_left", side_effect=RuntimeError("boom")):
      self.rig.step()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['timeLeft'], d['fault']), ('normal', 'none', False, 0.0, True))

  def test_the_slip_fills_nothing_into_the_road_fields(self):
    self.rig.slip()
    d = filled(self.rig.wc)
    self.assertEqual({k: d[k] for k in ROAD_OFF}, ROAD_OFF)

  def test_fill_never_raises(self):
    self.rig.wc.fill(None)
    self.rig.wc.fill(object())
    self.rig.wc.fill(custom.CarStateSP.new_message())   # a message without the field


class TestFillRoad(unittest.TestCase):
  def setUp(self):
    self.rig = Rig(road=True)
    self.rig.request = 2.0
    self.rig.step()

  def road(self) -> tuple:
    d = filled(self.rig.wc)
    return d['level'], d['reason'], d['gapLocked'], d['roadLevel'], d['roadState'], d['roadSwitchOn']

  def test_switch_on_without_a_message(self):
    self.assertEqual(self.road(), ('normal', 'none', False, 'normal', 'noMessage', True))

  def test_a_message_without_a_verdict(self):
    self.rig.silence()
    self.rig.step()
    self.assertEqual(self.road(), ('normal', 'none', False, 'normal', 'noVerdict', True))

  def test_each_level_from_the_road(self):
    for theirs, name, locked in ((R.LEVEL_NORMAL, 'normal', False), (R.LEVEL_WET, 'wet', False),
                                 (R.LEVEL_HEAVY_WATER, 'heavyWater', True), (R.LEVEL_ICY, 'icy', True)):
      rig = Rig(road=True)
      rig.answer(theirs)
      rig.step()
      d = filled(rig.wc)
      reason = 'none' if name == 'normal' else 'roadWeather'
      self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['roadLevel'], d['roadState'], d['roadHoldLeft'], d['roadSwitchOn']),
                       (name, reason, locked, name, 'fresh', 0.0, True))

  def test_held_without_a_verdict(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.step()
    self.rig.silence()
    self.rig.seconds(100.0)
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['roadLevel'], d['roadState']), ('icy', 'roadWeather', True, 'icy', 'frozen'))
    self.assertAlmostEqual(d['roadHoldLeft'], 500.0 + 0.05, places=3)

  def test_a_slip_over_an_icy_road_keeps_both_on_record(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.step()
    self.rig.slip()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['reason'], d['roadLevel'], d['roadState'], d['timeLeft']), ('slip', 'slip', 'icy', 'fresh', 600.0))

  def test_the_road_switch_off_with_a_message(self):
    rig = Rig()
    rig.answer(R.LEVEL_ICY)
    rig.step()
    d = filled(rig.wc)
    self.assertEqual({k: d[k] for k in ROAD_OFF}, ROAD_OFF)
    self.assertEqual((d['level'], d['switchOn']), ('normal', True))

  def test_weather_caution_off_reads_off(self):
    rig = Rig(on=False, road=True)
    rig.answer(R.LEVEL_ICY)
    rig.step()
    d = filled(rig.wc)
    self.assertEqual({k: d[k] for k in ROAD_OFF}, ROAD_OFF)

  def test_a_car_without_openpilot_longitudinal_reads_off(self):
    rig = Rig(op_long=False, road=True)
    rig.answer(R.LEVEL_ICY)
    rig.step()
    d = filled(rig.wc)
    self.assertEqual({k: d[k] for k in ROAD_OFF}, ROAD_OFF)

  def test_a_fault_in_the_road_part(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.step()
    with patch.object(W, "cloudlog"), patch.object(W.road_input.RoadInput, "step", side_effect=RuntimeError("boom")):
      self.rig.step()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['reason'], d['fault'], d['roadLevel'], d['roadState'], d['roadHoldLeft'], d['roadSwitchOn']),
                     ('normal', 'none', False, 'normal', 'fault', 0.0, True))

  def test_a_switch_that_cannot_be_read(self):
    rig = Rig(params=NoRoadKeyParams(road=True))
    rig.answer(R.LEVEL_ICY)
    with patch.object(W, "cloudlog"):
      rig.step()
    d = filled(rig.wc)
    self.assertEqual((d['level'], d['fault'], d['switchOn'], d['roadLevel'], d['roadState'], d['roadSwitchOn']),
                     ('normal', False, True, 'normal', 'fault', False))
    rig.slip()
    d = filled(rig.wc)
    self.assertEqual((d['level'], d['reason'], d['gapLocked'], d['fault'], d['roadState']), ('slip', 'slip', True, False, 'fault'))

  def test_a_fault_in_the_limit_clears_the_road_fields_on_that_frame(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.seconds(3.0)
    with patch.object(W, "cloudlog"), patch.object(W, "next_limit", side_effect=RuntimeError("boom")):
      self.rig.wc.limit(2.0, False)      # the fault comes after this frame's update: nothing else runs before fill()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['gapLocked'], d['fault'], d['roadLevel'], d['roadState'], d['roadHoldLeft']),
                     ('normal', False, True, 'normal', 'off', 0.0))

  def test_weather_caution_switched_off_with_a_road_level_in_force(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.step()
    self.rig.params.d[W.PARAM] = False
    self.rig.run(W.PARAMS_EVERY_FRAMES)
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['switchOn']), ('normal', False))
    self.assertEqual({k: d[k] for k in ROAD_OFF}, ROAD_OFF)

  def test_a_fault_of_the_whole_feature(self):
    self.rig.answer(R.LEVEL_ICY)
    self.rig.step()
    with patch.object(W, "cloudlog"), patch.object(W, "hold_left", side_effect=RuntimeError("boom")):
      self.rig.step()
    d = filled(self.rig.wc)
    self.assertEqual((d['level'], d['fault'], d['roadLevel'], d['roadState']), ('normal', True, 'normal', 'off'))


if __name__ == "__main__":
  unittest.main()
