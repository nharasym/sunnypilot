"""HL-FEAT(truck-room-icon): when the truck shows, on which side and where (truck_room_icon.py), and source contracts on its wiring
(hud_renderer.py imports raylib_nb, which the gate shim cannot load). No params, no sockets."""
import os
import unittest

import numpy as np

from openpilot.cereal import custom
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import status_drum as sd
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import stop_sign_icon as ssi
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import truck_room_icon as tri
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_phases import BALL_LANE_PX

HERE = os.path.dirname(os.path.abspath(__file__))
HUD = os.path.join(HERE, os.pardir, "hud_renderer.py")
BLENDFUL = os.path.join(HERE, *[os.pardir] * 3, "onroad", "blendful.py")
TRUCK_ROOM = os.path.join(HERE, *[os.pardir] * 6, "sunnypilot", "modeld_v2", "truck_room.py")
VIEW_W = 536


class TestTruckRoomIcon(unittest.TestCase):
  def test_side_and_brightness(self):
    # truck_room.py: + = right, and the band lies on the side away from the truck. The icon is on the band's side: where the car is pushed
    self.assertEqual(tri.icon(True, True, 1.0, -0.25, -0.18), (tri.LEFT, 1.0))   # truck on the right
    self.assertEqual(tri.icon(True, True, 1.0, 0.18, 0.25), (tri.RIGHT, 1.0))    # truck on the left
    self.assertEqual(tri.icon(True, True, 0.4, -0.10, -0.07), (tri.LEFT, 0.4))   # easing over or back
    self.assertEqual(tri.icon(True, True, 1.7, 0.18, 0.25), (tri.RIGHT, 1.0))
    with open(TRUCK_ROOM) as f:
      self.assertIn("near, far = -self.side * self.share * self.near, -self.side * self.share * self.far", f.read())

  def test_nothing_shows_in_doubt(self):
    self.assertIsNone(tri.icon(True, True, 0.0, 0.0, 0.0))                       # a truck seen but no room made, or none at all
    self.assertIsNone(tri.icon(False, True, 1.0, -0.25, -0.18))                  # the message is dead or invalid
    self.assertIsNone(tri.icon(True, False, 1.0, -0.25, -0.18))                  # not steering
    self.assertIsNone(tri.icon(True, True, 0.5, 0.0, 0.0))
    nan = float("nan")
    self.assertIsNone(tri.icon(True, True, nan, -0.25, -0.18))
    self.assertIsNone(tri.icon(True, True, 1.0, nan, -0.18))

  def test_the_blue_line_moves_to_the_middle_of_the_band(self):
    self.assertAlmostEqual(tri.line_shift(True, -0.25, -0.18), -0.215)           # truck on the right: the line moves left
    self.assertAlmostEqual(tri.line_shift(True, 0.18, 0.25), 0.215)
    self.assertEqual(tri.line_shift(True, 0.0, 0.0), 0.0)
    self.assertEqual(tri.line_shift(False, -0.25, -0.18), 0.0)
    self.assertEqual(tri.line_shift(True, float("nan"), -0.18), 0.0)
    with open(BLENDFUL) as f:
      src = f.read()
    aim = src.index("center[:, 1] += tri.line_shift(ui_state.sm.valid['modelDataV2SP'], blendful.truckRoom.bandLeft, blendful.truckRoom.bandRight)")
    self.assertLess(src.index("center[:, 1] = (r_var"), aim)
    self.assertLess(aim, src.index("self._center_points = renderer._map_line_to_polygon(center"))

  def test_a_message_without_truck_room_shows_nothing(self):  # the small model's runner, or an older log
    room = custom.ModelDataV2SP.new_message().truckRoom
    self.assertIsNone(tri.icon(True, True, room.share, room.bandLeft, room.bandRight))

  def test_place(self):
    slot_left = VIEW_W - BALL_LANE_PX - 10 - sd.DRUM_W
    for side in (tri.LEFT, tri.RIGHT):
      x, y = tri.position(0, 0, VIEW_W, side)
      self.assertEqual(x + tri.W / 2 < VIEW_W / 2, side == tri.LEFT)             # on the side the car is pushed to
      self.assertGreaterEqual(y, 10 + 40 + 4)                                    # under Blendful's box
      self.assertGreaterEqual(x, VIEW_W / 2 - 95)                                # no wider than the box
      self.assertLess(x + tri.W, slot_left)                                      # clear of the status drum
      self.assertGreater(x, ssi.CX + ssi.R)                                      # and of the MAX box and the stop sign
      self.assertLessEqual(y + tri.H, 100)                                       # above the blind-spot glyphs and the road ahead
    left, right = tri.position(0, 0, VIEW_W, tri.LEFT), tri.position(0, 0, VIEW_W, tri.RIGHT)
    self.assertEqual(right[0] + left[0] + tri.W, VIEW_W)                         # mirror images
    self.assertEqual(tri.position(7, 9, VIEW_W, tri.RIGHT), (right[0] + 7, right[1] + 9))
    with open(BLENDFUL) as f:
      box = f.read()
    self.assertIn("w, h = 190, 40\n    x, y = rect.x + (rect.width - w) / 2, rect.y + 10", box)
    self.assertIn(f"BLENDFUL_COLOR = {tri.BLUE}", box)

  def test_picture(self):
    left, right = tri.picture(tri.LEFT), tri.picture(tri.RIGHT)
    for picture in (left, right):
      self.assertEqual((picture.shape, picture.dtype), ((tri.H, tri.W, 4), np.uint8))
      self.assertTrue(picture.flags["C_CONTIGUOUS"])                             # what update_texture needs
      self.assertEqual(int(picture[0, 0, 3]), 0)                                 # round corners
    np.testing.assert_array_equal(left, right[:, ::-1])
    blue = np.all(np.abs(left[..., :3].astype(int) - tri.BLUE) < 8, axis=-1)
    white = np.all(left[..., :3] > 247, axis=-1) & (left[..., 3] > 247)
    self.assertGreater(blue.sum(), 150)
    self.assertGreater(white.sum(), 300)
    x = np.arange(tri.W)
    self.assertLess(x[blue.any(axis=0)].max(), x[white.any(axis=0)].min())       # pushed left: our car and its arrow left of the truck

  def test_wiring(self):
    with open(HUD) as f:
      hud = f.read()
    self.assertIn("sm.alive['modelDataV2SP'] and sm.valid['modelDataV2SP']", hud)
    self.assertIn("room.share, room.bandLeft, room.bandRight", hud)
    self.assertIn('if ui_state.received_since_started("modelDataV2SP") else None', hud)
    self.assertIn("if self._truck_room is None or not self._can_draw_top_icons:", hud)
    self.assertIn("{side: _texture(tri.picture(side)) for side in (tri.LEFT, tri.RIGHT)}", hud)
    r = hud.index("  def _render(self", hud.index("class HudRendererSP"))
    self.assertLess(hud.index("self._draw_truck_room(rect)", r), hud.index("self.blind_spot_indicators.render(rect)", r))


if __name__ == "__main__":
  unittest.main()
