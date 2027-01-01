"""
HL-FEAT(lane-turn-wait): LaneTurnWaitForStops (default off). The turn hint starts only once the model's plan, made without it, has shown
no stop for half a second and the car rolls past 1 m/s. A hint given stays until the signal ends, the car is too fast for it, or it
stands: then it is judged afresh. Off (or unset) is today's behaviour exactly.

Plain unittest, FakeParams only (see test_lane_turn_pause.py).
"""
import json
import os
import unittest

from openpilot.cereal import custom, log
from openpilot.sunnypilot.selfdrive.controls.lib import lane_turn_desire
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LANE_TURN_WAIT_CLEAR_FRAMES, LANE_TURN_WAIT_PARAM, plan_stops
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_turn_pause import build as build_pause, carstate, read, OP, PARAMS_KEYS, SETTINGS_JSON

NONE, LEFT, RIGHT = (getattr(custom.ModelDataV2SP.TurnDirection, n) for n in ("none", "turnLeft", "turnRight"))
MPH = 0.44704
STOP = [8.0, 5.0, 2.0, 0.0]        # slows to a stand
SIGN = [8.0, 3.0, 1.6, 4.5]        # a stop sign: 3.5 mph, then on again
TURN = [8.0, 6.0, 4.6, 5.0]        # a turn on green, about 10 mph
GO = [0.0, 1.0, 4.0, 8.0]          # pulling away
TOO_FAST, FAST = 8.6, 8.4          # m/s, either side of the 19 mph these fake params give


def build(on=True):
  dh, fake = build_pause()
  fake.values[LANE_TURN_WAIT_PARAM] = on
  for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES):  # driving along, nothing planned
    step(dh, TOO_FAST, [TOO_FAST] * 4, left=False)
  dh.lane_turn_controller.param_read_counter = 0
  return dh, fake


def step(dh, v, plan, left=True, right=False, blind=False):
  cs = carstate(v, left=left, right=right)
  cs.leftBlindspot = blind
  dh.update(cs, True, 0.0, plan_v=plan)
  return dh.lane_turn_direction


class TestPlanStops(unittest.TestCase):
  def test_plans(self):
    for plan, v, stops in (
      (STOP, 8.0, True), (SIGN, 8.0, True), (TURN, 8.0, False), (GO, 0.0, False), ([1.2, 2.0, 5.0], 1.2, False), ([0.0, 0.0, 0.0], 0.0, True),
      ([1.5, 1.0, 0.0], 1.5, True), ([1.2, 1.0, 5.0], 1.2, False), ([5.1 * MPH] * 3, 8.0, False), ([4.9 * MPH] * 3, 8.0, True),
    ):
      self.assertIs(stops, plan_stops(plan, v), (plan, v))

  def test_no_plan_to_judge_by(self):
    for plan, v in ((None, 8.0), ([], 8.0), ([float("nan"), 0.0], 8.0), ([0.0, float("nan")], 8.0), ([0.0, float("inf")], 8.0), (STOP, float("nan"))):
      self.assertIsNone(plan_stops(plan, v))


class TestWait(unittest.TestCase):
  def test_half_a_second(self):
    self.assertEqual(10, LANE_TURN_WAIT_CLEAR_FRAMES)  # model frames at 20 Hz

  def test_off_or_unset_is_as_before(self):
    for on in (False, None):
      dh, _ = build(on)
      self.assertEqual(LEFT, step(dh, 8.0, STOP))
      self.assertEqual(LEFT, step(dh, 0.0, STOP))

  def test_red_light_waits_to_the_stand_and_after(self):
    dh, _ = build()
    for v in (FAST, 6.0, 3.0, 1.1, 0.5, 0.0):
      for _ in range(40):
        self.assertEqual(NONE, step(dh, v, [v, v / 2, 0.0]))
        self.assertEqual(log.Desire.none, dh.desire)
    self.assertEqual(0, dh.turn_frames)

  def test_right_signal_and_stop_sign_wait_too(self):
    dh, _ = build()
    self.assertEqual(NONE, step(dh, 8.0, STOP, left=False, right=True))
    dh, _ = build()
    self.assertEqual(NONE, step(dh, 8.0, SIGN))

  def test_turn_on_green_starts_at_once(self):
    dh, _ = build()
    self.assertEqual(NONE, step(dh, TOO_FAST, TURN))  # too fast: no hint yet, as before
    self.assertEqual(LEFT, step(dh, FAST, TURN))

  def test_light_turns_green_while_rolling(self):
    dh, _ = build()
    step(dh, 8.0, STOP)
    for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES - 1):
      self.assertEqual(NONE, step(dh, 6.0, TURN))
    self.assertEqual(LEFT, step(dh, 6.0, TURN))
    self.assertEqual(log.Desire.turnLeft, dh.desire)

  def test_one_stop_frame_starts_the_half_second_again(self):
    dh, _ = build()
    step(dh, 8.0, STOP)
    for _ in range(5):
      for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES - 1):
        self.assertEqual(NONE, step(dh, 6.0, TURN))
      self.assertEqual(NONE, step(dh, 6.0, STOP))

  def test_never_while_standing_or_creeping(self):
    dh, _ = build()
    step(dh, 8.0, STOP)
    for v in (0.0, 0.5, 1.0):
      for _ in range(60):
        self.assertEqual(NONE, step(dh, v, [v + x for x in GO]))
    self.assertEqual(LEFT, step(dh, 1.01, [1.01 + x for x in GO]))

  def test_signal_put_on_while_standing_at_a_red(self):
    dh, _ = build()
    for _ in range(20):
      step(dh, 0.0, [0.0] * 4, left=False)
    for _ in range(60):
      self.assertEqual(NONE, step(dh, 0.0, [0.0] * 4))
    for _ in range(60):  # a plan that wants to go does not start it either, standing or creeping
      self.assertEqual(NONE, step(dh, 0.0, GO))
    self.assertEqual(NONE, step(dh, 2.0, [2.0, 3.0, 0.0]))

  def test_a_hint_given_stays_while_rolling(self):
    dh, _ = build()
    self.assertEqual(LEFT, step(dh, 8.0, TURN))
    for v in (6.0, 2.0, 0.31):
      self.assertEqual(LEFT, step(dh, v, STOP))

  def test_queue_before_a_red_light(self):
    # hint given far back, stand in the queue, roll up to the line: judged afresh, with and without the older pause switch
    for pause in (False, True):
      dh, fake = build()
      fake.values[lane_turn_desire.LANE_TURN_PAUSE_PARAM] = pause
      self.assertEqual(LEFT, step(dh, 8.0, TURN))
      for _ in range(40):
        self.assertEqual(NONE, step(dh, 0.0, [0.0] * 4), pause)
      for _ in range(40):
        self.assertEqual(NONE, step(dh, 2.0, [2.0, 3.0, 0.0]), pause)
      got = [step(dh, 2.0, [2.0, 3.0, 6.0]) for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES)]
      self.assertEqual([NONE] * (LANE_TURN_WAIT_CLEAR_FRAMES - 1) + [LEFT], got, pause)

  def test_one_clear_frame_never_starts_it(self):
    dh, _ = build()
    for v in (TOO_FAST, FAST):
      step(dh, v, STOP)
      self.assertEqual(NONE, step(dh, v, TURN))

  def test_car_beside_us_on_the_way_to_a_red_light(self):
    # the hint hidden from the start, or shown and then hidden: the plan has been free of it and shows the stop
    for shown in (0, 1):
      dh, _ = build()
      for _ in range(shown):
        self.assertEqual(LEFT, step(dh, 8.0, TURN))
      for _ in range(20):
        self.assertEqual(NONE, step(dh, 8.0, TURN, blind=True))
      for _ in range(60):
        self.assertEqual(NONE, step(dh, 7.0, STOP, blind=True))
      self.assertEqual({NONE}, {step(dh, 5.0, [5.0, 2.0, 0.0]) for _ in range(60)})

  def test_a_hint_the_model_never_got_does_not_count_as_given(self):
    dh, _ = build()
    self.assertEqual(NONE, step(dh, 8.0, TURN, blind=True))
    self.assertEqual(NONE, step(dh, 8.0, STOP, blind=True))
    self.assertEqual(NONE, step(dh, 8.0, STOP))

  def test_car_beside_us_on_a_turn_on_green(self):
    dh, _ = build()
    for _ in range(40):
      self.assertEqual(NONE, step(dh, 8.0, TURN, blind=True))
    self.assertEqual(LEFT, step(dh, 8.0, TURN))  # the moment it is gone, as before

  def test_plans_made_under_a_hint_do_not_count(self):
    dh, _ = build()
    for _ in range(40):
      self.assertEqual(LEFT, step(dh, 8.0, TURN))
    got = [step(dh, 8.0, TURN, left=False, right=True) for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES + 1)]
    self.assertEqual([NONE] * LANE_TURN_WAIT_CLEAR_FRAMES + [RIGHT], got)

  def test_signal_goes_from_left_to_right(self):
    dh, _ = build()
    self.assertEqual(LEFT, step(dh, 8.0, TURN))
    self.assertEqual(NONE, step(dh, 8.0, STOP, left=False, right=True))

  def test_faster_than_the_limit_ends_it(self):
    dh, _ = build()
    self.assertEqual(LEFT, step(dh, FAST, TURN))
    step(dh, TOO_FAST, STOP)
    self.assertFalse(dh.lane_turn_controller.waiting)  # no hint due, so none is held back
    self.assertEqual(NONE, step(dh, FAST, STOP))
    self.assertTrue(dh.lane_turn_controller.waiting)

  def test_lane_turn_desire_off_neither_waits_nor_counts_as_given(self):
    dh, fake = build()
    fake.values["LaneTurnDesire"] = False
    for plan in (TURN, STOP):
      self.assertEqual(NONE, step(dh, 8.0, plan))
      self.assertFalse(dh.lane_turn_controller.waiting)
    fake.values["LaneTurnDesire"] = True
    self.assertEqual({NONE}, {step(dh, 8.0, STOP) for _ in range(60)})
    self.assertTrue(dh.lane_turn_controller.waiting)

  def test_signal_off_and_on_judges_afresh(self):
    dh, _ = build()
    self.assertEqual(LEFT, step(dh, 8.0, TURN))
    self.assertEqual(NONE, step(dh, 8.0, STOP, left=False))
    self.assertEqual(NONE, step(dh, 8.0, STOP))
    self.assertEqual(NONE, step(dh, 8.0, TURN, left=False))
    self.assertEqual(LEFT, [step(dh, 8.0, TURN) for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES)][-1])

  def test_car_beside_us_then_gone(self):
    dh, _ = build()
    self.assertEqual(NONE, step(dh, 8.0, STOP, blind=True))
    self.assertEqual(NONE, step(dh, 8.0, STOP))
    dh, _ = build()
    self.assertEqual(LEFT, step(dh, 8.0, TURN))
    self.assertEqual(NONE, step(dh, 8.0, STOP, blind=True))
    self.assertEqual(LEFT, step(dh, 8.0, STOP))  # a hint given comes back after the blind spot, as before

  def test_no_plan_is_as_before(self):
    for plan in (None, [], [float("nan")] * 3):
      dh, _ = build()
      self.assertEqual(LEFT, step(dh, 8.0, plan))

  def test_plan_lost_while_waiting_ends_the_wait(self):
    dh, _ = build()
    step(dh, 8.0, STOP)
    got = [step(dh, 6.0, None) for _ in range(LANE_TURN_WAIT_CLEAR_FRAMES)]
    self.assertEqual([NONE] * (LANE_TURN_WAIT_CLEAR_FRAMES - 1) + [LEFT], got)

  def test_switch_while_driving(self):
    dh, fake = build()
    self.assertEqual(NONE, step(dh, 6.0, STOP))
    fake.values[LANE_TURN_WAIT_PARAM] = False
    self.assertIn(LEFT, [step(dh, 6.0, STOP) for _ in range(50)])
    fake.values[LANE_TURN_WAIT_PARAM] = True
    self.assertEqual({LEFT}, {step(dh, 6.0, STOP) for _ in range(60)})  # on again in mid-turn: the hint stays


class TestWiring(unittest.TestCase):
  def test_param_default_off(self):
    self.assertEqual(1, read(PARAMS_KEYS).count(f'{{"{LANE_TURN_WAIT_PARAM}", {{PERSISTENT | BACKUP, BOOL, "0"}}}},'))

  def test_both_runners_hand_the_plan_over(self):
    for f in (("sunnypilot", "modeld_v2", "modeld.py"), ("selfdrive", "modeld", "modeld.py")):
      src = read(os.path.join(OP, *f))
      self.assertRegex(src, r"DH\.update\([^#]*plan_v=modelv2_send\.modelV2\.velocity\.x\)")
      self.assertLess(src.index("fill_model_msg(", src.index("if model_output is not None:")), src.index("DH.update("))

  def test_both_runners_log_the_wait(self):
    self.assertIn("laneTurnWaiting", custom.ModelDataV2SP.schema.fields)
    for f in (("sunnypilot", "modeld_v2", "modeld.py"), ("selfdrive", "modeld", "modeld.py")):
      self.assertIn("mdv2sp_send.modelDataV2SP.laneTurnWaiting = DH.lane_turn_controller.waiting", read(os.path.join(OP, *f)))

  def test_sunnylink_row(self):
    panels = json.loads(read(SETTINGS_JSON))["panels"]
    rows = [(p["id"], s["id"], i) for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i.get("key") == LANE_TURN_WAIT_PARAM]
    self.assertEqual(1, len(rows))
    panel, section, item = rows[0]
    self.assertEqual(("steering", "lane_turn_pause", "toggle"), (panel, section, item["widget"]))
    self.assertEqual([{"type": "param", "key": "LaneTurnDesire", "equals": True}], item["visibility"])
    for text in ("Below 20 mph", "half a second", "about 2 mph", "tap the gas to go", "after every stand", "notice is hidden", "keep your foot ready"):
      self.assertIn(text, item["description"])
    self.assertEqual(2, round(lane_turn_desire.LANE_TURN_PAUSE_RESUME_SPEED / MPH))
    self.assertEqual(5, round(lane_turn_desire.LANE_TURN_WAIT_SPEED / MPH))
    self.assertTrue(item["description"].endswith("Default off."))


if __name__ == "__main__":
  unittest.main()
