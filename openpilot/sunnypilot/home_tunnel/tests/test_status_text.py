"""HL-FEAT(home-tunnel): the UI texts and what each screen shows. Plain unittest; no raylib."""
import unittest

from openpilot.sunnypilot.home_tunnel import rules
from openpilot.sunnypilot.home_tunnel import status_text as st

NOW = 1000.0


def state(name, t=NOW, **more):
  return {"state": name, "t": t, **more}


class TestTexts(unittest.TestCase):
  def test_row_value(self):
    self.assertEqual(st.row_value(state(rules.CONNECTED), NOW), "connected")
    self.assertEqual(st.row_value(state(rules.TRYING), NOW), "connecting")
    self.assertEqual(st.row_value(state(rules.LOCAL), NOW), "trusted Wi-Fi")
    self.assertEqual(st.row_value(state(rules.NOT_SET_UP), NOW), "not set up")
    self.assertEqual(st.row_value(state(rules.FAULT), NOW), "error")
    self.assertEqual(st.row_value(state(rules.OFF), NOW), "off")

  def test_row_says_home_down_only_when_the_direct_check_works(self):
    self.assertEqual(st.row_value(state(rules.TRYING, internet=True), NOW), "home down")
    for other in (False, None, 1, "true"):
      self.assertEqual(st.row_value(state(rules.TRYING, internet=other), NOW), "connecting")
    self.assertEqual(st.row_value(state(rules.CONNECTED, internet=True), NOW), "connected")

  def test_row_with_no_bad_or_stale_state_says_so(self):
    for bad in (None, "connected", {}, {"state": 3, "t": NOW}, {"state": "something else", "t": NOW}, {"state": rules.CONNECTED}):
      self.assertEqual(st.row_value(bad, NOW), "no status", bad)
    self.assertEqual(st.row_value(state(rules.CONNECTED, t=NOW - rules.STATE_STALE_S - 1), NOW), "no status")
    self.assertEqual(st.row_value(state(rules.CONNECTED, t=NOW + 5), NOW), "no status")   # a stamp from another boot

  def test_description_says_what_happens_without_the_tunnel(self):
    self.assertIn("no internet", st.ROW_DESCRIPTION)
    self.assertIn("Default off", st.ROW_DESCRIPTION)


class TestHomePill(unittest.TestCase):
  def test_one_look_per_state(self):
    self.assertEqual(st.home_pill(state(rules.CONNECTED), NOW), st.PILL_CONNECTED)
    self.assertEqual(st.home_pill(state(rules.TRYING), NOW), st.PILL_CONNECTING)
    self.assertEqual(st.home_pill(state(rules.TRYING, internet=False), NOW), st.PILL_CONNECTING)
    self.assertEqual(st.home_pill(state(rules.TRYING, internet=True), NOW), st.PILL_HOME_DOWN)
    self.assertEqual(st.home_pill(state(rules.LOCAL), NOW), st.PILL_IDLE)
    self.assertEqual(st.home_pill(state(rules.NOT_SET_UP), NOW), st.PILL_NOT_SET_UP)
    self.assertEqual(st.home_pill(state(rules.FAULT), NOW), st.PILL_FAULT)

  def test_there_whenever_the_switch_is_on(self):
    for name in (rules.CONNECTED, rules.TRYING, rules.LOCAL, rules.NOT_SET_UP, rules.FAULT):
      self.assertIn(st.home_pill(state(name), NOW), st.HOME_PILL_STYLE, name)

  def test_hidden_when_the_switch_is_off_or_nothing_is_reported(self):
    self.assertIsNone(st.home_pill(state(rules.OFF), NOW))
    for nothing in (None, {}, "connected", {"state": rules.CONNECTED}, state(rules.CONNECTED, t="soon"), state(rules.CONNECTED, t=True)):
      self.assertIsNone(st.home_pill(nothing, NOW), nothing)

  def test_a_stamp_a_hair_ahead_of_the_reader_is_still_a_state(self):
    # the two clocks are one clock read by two processes; a rounding excess must not blank the pill or restart the drum's wait
    self.assertEqual(st.home_pill(state(rules.CONNECTED, t=NOW + 0.05), NOW), st.PILL_CONNECTED)
    self.assertIsNone(st.home_pill(state(rules.CONNECTED, t=NOW + 5.0), NOW))

  def test_a_manager_that_stopped_reporting_is_not_shown_as_connected(self):
    self.assertEqual(st.home_pill(state(rules.CONNECTED, t=NOW - rules.STATE_STALE_S), NOW), st.PILL_CONNECTED)
    self.assertIsNone(st.home_pill(state(rules.CONNECTED, t=NOW - rules.STATE_STALE_S - 0.1), NOW))

  def test_styles(self):
    for kind, (fill, alpha, ink, breathe, bang) in st.HOME_PILL_STYLE.items():
      self.assertEqual(len(fill), 3, kind)
      self.assertEqual(len(ink), 3, kind)
      self.assertIn(alpha, (38, 255), kind)
      self.assertIsInstance(breathe, bool)
      self.assertIsInstance(bang, bool)
    self.assertEqual(st.HOME_PILL_STYLE[st.PILL_CONNECTED][0], (0, 255, 38))       # the eGPU pill's green
    self.assertEqual(st.HOME_PILL_STYLE[st.PILL_HOME_DOWN][0], st.AMBER)
    self.assertTrue(st.HOME_PILL_STYLE[st.PILL_CONNECTING][3])                     # only "connecting" breathes
    self.assertEqual([k for k, v in st.HOME_PILL_STYLE.items() if v[3]], [st.PILL_CONNECTING])
    self.assertEqual({k for k, v in st.HOME_PILL_STYLE.items() if v[4]}, {st.PILL_HOME_DOWN, st.PILL_NOT_SET_UP, st.PILL_FAULT})
    self.assertEqual({k for k, v in st.HOME_PILL_STYLE.items() if v[1] < 255}, {st.PILL_IDLE, st.PILL_NOT_SET_UP})


class TestIconTracker(unittest.TestCase):
  def setUp(self):
    self.t = st.IconTracker()

  def down(self, now, **more):
    return self.t.update(state(rules.TRYING, t=now, internet=True, **more), now)

  def test_connected_never_draws(self):
    for now in (0.0, 100.0, 5000.0):
      self.assertIsNone(self.t.update(state(rules.CONNECTED, t=now), now))

  def test_off_trusted_wifi_not_set_up_fault_unknown_and_missing_never_draw(self):
    for quiet in (None, {}, state(rules.OFF), state(rules.LOCAL), state(rules.NOT_SET_UP), state(rules.FAULT), state(None), state("x"), [], "trying"):
      self.assertIsNone(st.IconTracker().update(quiet, NOW))
      tracker = st.IconTracker()
      tracker.update(quiet, NOW)
      self.assertIsNone(tracker.update(quiet, NOW + 80))

  def test_trying_draws_only_after_it_has_lasted(self):
    self.assertIsNone(self.down(100.0))
    self.assertIsNone(self.down(100.0 + st.ICON_AFTER_S - 0.1))
    self.assertEqual(self.down(100.0 + st.ICON_AFTER_S), st.ICON_HOME_DOWN)
    self.assertEqual(self.down(100.0 + 500.0), st.ICON_HOME_DOWN)

  def test_no_service_never_draws(self):
    for answer in ({"internet": False}, {"internet": None}, {}, {"internet": 1}, {"internet": "true"}):
      t = st.IconTracker()
      self.assertIsNone(t.update(state(rules.TRYING, t=0.0, **answer), 0.0))
      self.assertIsNone(t.update(state(rules.TRYING, t=st.ICON_AFTER_S * 10, **answer), st.ICON_AFTER_S * 10))

  def test_it_follows_the_direct_check_once_the_wait_is_over(self):
    self.t.update(state(rules.TRYING, t=0.0, internet=False), 0.0)
    self.assertIsNone(self.t.update(state(rules.TRYING, t=100.0, internet=False), 100.0))
    self.assertEqual(self.down(101.0), st.ICON_HOME_DOWN)   # the wait counts time down, not time with an answer
    self.assertIsNone(self.t.update(state(rules.TRYING, t=131.0, internet=False), 131.0))

  def test_a_short_gap_draws_nothing_and_restarts_the_wait(self):
    self.assertIsNone(self.down(0.0))
    self.assertIsNone(self.down(20.0))
    self.assertIsNone(self.t.update(state(rules.CONNECTED, t=21.0), 21.0))
    self.assertIsNone(self.down(22.0))
    self.assertIsNone(self.down(22.0 + st.ICON_AFTER_S - 1))
    self.assertEqual(self.down(22.0 + st.ICON_AFTER_S), st.ICON_HOME_DOWN)

  def test_reconnecting_clears_it_at_once(self):
    self.down(0.0)
    self.assertEqual(self.down(60.0), st.ICON_HOME_DOWN)
    self.assertIsNone(self.t.update(state(rules.CONNECTED, t=61.0), 61.0))

  def test_a_lost_state_param_clears_it(self):
    self.down(0.0)
    self.assertEqual(self.down(60.0), st.ICON_HOME_DOWN)
    self.assertIsNone(self.t.update(None, 61.0))

  def test_a_manager_that_stopped_reporting_clears_it(self):
    self.down(0.0)
    self.assertEqual(self.down(60.0), st.ICON_HOME_DOWN)
    stuck = state(rules.TRYING, t=60.0, internet=True)
    self.assertEqual(self.t.update(stuck, 60.0 + rules.STATE_STALE_S), st.ICON_HOME_DOWN)
    self.assertIsNone(self.t.update(stuck, 60.0 + rules.STATE_STALE_S + 1))


class TestBadge(unittest.TestCase):
  def test_the_item_is_amber_with_dark_ink(self):
    self.assertEqual(st.AMBER, (255, 175, 3))
    self.assertLess(sum(st.BADGE_INK), 100)

  def test_texts_are_short_enough_for_the_slot(self):
    # the drum's slot is 116 px; at the badge's 22 px bold a letter is ~12 px wide, the line's 20 px semi-bold ~10 px
    self.assertLessEqual(len(st.BADGE_WORD) * 12 + 18, 116)
    self.assertLessEqual(len(st.BADGE_LINE) * 10, 116)


if __name__ == "__main__":
  unittest.main()
