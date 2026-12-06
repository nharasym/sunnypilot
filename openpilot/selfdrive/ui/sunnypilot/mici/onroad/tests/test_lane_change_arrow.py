"""
HL-FEAT(lane-change-arrow): r70's lane-change arrow over the wheel, brought back after comma #39317 removed it.
Drives TurnIntentSP's state machine with real capnp onroadEvents (enum names, as selfdrived sends them).
"""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import hud_renderer as hud
from openpilot.selfdrive.ui.ui_state import ui_state


def _events(*names):
  msg = messaging.new_message('onroadEvents', len(names))
  for i, name in enumerate(names):
    msg.onroadEvents[i].name = name
  return msg.as_reader().onroadEvents


class TestLaneChangeArrow(unittest.TestCase):
  def setUp(self):
    tex = SimpleNamespace(width=50, height=20)
    with patch.object(hud.gui_app, 'texture', return_value=tex):
      self.arrow = hud.TurnIntentSP()
    self.sm = {'onroadEvents': _events()}
    patcher = patch.object(ui_state, 'sm', self.sm)
    patcher.start()
    self.addCleanup(patcher.stop)

  def _run(self, *names, frames=60):
    self.sm['onroadEvents'] = _events(*names)
    for _ in range(frames):
      self.arrow._update_state()

  def test_left_signal_swings_the_arrow_in_pointing_left(self):
    self._run('preLaneChangeLeft')
    self.assertEqual(self.arrow._direction, -1)
    self.assertGreater(self.arrow._alpha_filter.x, 0.95)
    self.assertLess(abs(self.arrow._rotation_filter.x), 1.0)

  def test_right_signal_points_right_and_starts_rotated_from_the_other_side(self):
    self.sm['onroadEvents'] = _events('preLaneChangeRight')
    self.arrow._update_state()
    self.assertEqual(self.arrow._direction, 1)
    self.assertLess(self.arrow._rotation_filter.x, 0)   # fades in from -30 degrees toward 0

  def test_moving_over_fades_and_swings_away_the_same_way(self):
    self._run('preLaneChangeLeft')
    self._run('laneChange', frames=60)
    self.assertLess(self.arrow._alpha_filter.x, 0.05)
    self.assertLess(self.arrow._rotation_filter.x, -20)   # r70: the left arrow keeps turning, on toward -30

  def test_cancel_just_hides(self):
    self._run('preLaneChangeLeft')
    self._run(frames=60)
    self.assertEqual(self.arrow._direction, 0)
    self.assertLess(self.arrow._alpha_filter.x, 0.05)

  def test_blocked_lane_change_never_shows_the_arrow(self):
    self._run('laneChangeBlocked')
    self.assertLess(self.arrow._alpha_filter.x, 1e-3)
    self.assertEqual(self.arrow._direction, 0)


if __name__ == "__main__":
  unittest.main()
