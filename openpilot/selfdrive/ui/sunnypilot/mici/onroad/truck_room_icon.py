"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(truck-room-icon): shows on the comma four's driving screen while Truck Room keeps the car over beside a semi. Seen from above:
our car in Blendful's blue with an arrow the way it is pushed, the lane line, the white truck on the other side of it. It sits just under
Blendful's box on the side the car is pushed to, so it lines up with the box's own arrow, and it is as bright as the share of the move in
force: it comes up while the car eases over, stays while it is over, and goes while the car eases back. Nothing shows when a truck is
seen but no room is made for it (turn signal, a vehicle on the other side, below 45 mph and so on): the icon says what the car does, not
what the radar sees.
No raylib here, so the gate tests it directly; hud_renderer.py draws it. The picture is made of shapes with smooth edges at start-up
rather than an image file: image files are LFS objects, which this fork does not add.
"""
import math

import numpy as np

LEFT, RIGHT = -1, 1

# On the 536 x 240 view, from its top centre: Blendful's box is 190 wide and ends at y 50. The status drum's slot starts 100 px right of
# the centre and its dots are at y 92, the driver face and the MAX box are on the far left.
W, H = 70, 46
EDGE = 95  # the outer edge, left or right of the view's centre: in line with the box's
Y = 54

BLUE, WHITE, DARK = (0, 200, 255), (255, 255, 255), (18, 18, 18)


def icon(trusted: bool, steering: bool, share: float, band_left: float, band_right: float) -> tuple[int, float] | None:
  """(the side the car is pushed to, brightness 0 to 1), or None. trusted: the message is alive and valid. share and the band are
  modelDataV2SP.truckRoom's: the band is where the car is kept, + = right of the lane middle."""
  middle = band_left + band_right
  if not (trusted and steering and math.isfinite(share) and math.isfinite(middle)) or share <= 0.0 or middle == 0.0:
    return None
  return (RIGHT if middle > 0.0 else LEFT), min(share, 1.0)


def line_shift(trusted: bool, band_left: float, band_right: float) -> float:
  """How far Blendful's blue line moves off the lane middle, m, + = right: to the middle of the band the car is kept in."""
  middle = (band_left + band_right) / 2
  return middle if trusted and math.isfinite(middle) else 0.0


def position(view_x: float, view_y: float, view_w: float, side: int) -> tuple[int, int]:
  """The picture's top left corner."""
  centre = view_x + view_w / 2
  return round(centre + EDGE - W if side == RIGHT else centre - EDGE), round(view_y + Y)


class _Canvas:
  """Shapes with smooth edges: each is a distance to its outline, and a pixel is covered by how far inside it lies."""

  def __init__(self, w: int, h: int):
    y, x = np.mgrid[0:h, 0:w] + 0.5
    self.x, self.y = x, y
    self.rgb, self.alpha = np.zeros((h, w, 3)), np.zeros((h, w))

  def _add(self, distance: np.ndarray, color: tuple[int, int, int], opacity: float) -> None:
    cover = np.clip(0.5 - distance, 0.0, 1.0) * opacity
    under = self.alpha * (1.0 - cover)
    total = cover + under
    self.rgb = (np.array(color) * cover[..., None] + self.rgb * under[..., None]) / np.where(total > 0.0, total, 1.0)[..., None]
    self.alpha = total

  def box(self, x0: float, y0: float, x1: float, y1: float, radius: float, color: tuple[int, int, int], opacity: float = 1.0) -> None:
    dx = np.abs(self.x - (x0 + x1) / 2) - (x1 - x0) / 2 + radius
    dy = np.abs(self.y - (y0 + y1) / 2) - (y1 - y0) / 2 + radius
    self._add(np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0)) + np.minimum(np.maximum(dx, dy), 0.0) - radius, color, opacity)

  def line(self, points: tuple[tuple[float, float], ...], width: float, color: tuple[int, int, int]) -> None:
    nearest = np.full(self.x.shape, np.inf)
    for (ax, ay), (bx, by) in zip(points, points[1:], strict=False):
      vx, vy = bx - ax, by - ay
      along = np.clip(((self.x - ax) * vx + (self.y - ay) * vy) / (vx * vx + vy * vy), 0.0, 1.0)
      nearest = np.minimum(nearest, np.hypot(self.x - ax - along * vx, self.y - ay - along * vy))
    self._add(nearest - width / 2, color, 1.0)


def picture(side: int) -> np.ndarray:
  """RGBA, H x W, uint8: the car pushed to that side, the truck on the other."""
  c = _Canvas(W, H)
  c.box(0, 0, W, H, 12, (0, 0, 0), 0.67)
  for y in (5, 17, 29):  # the lane line
    c.box(37.2, y, 39.2, y + 8, 1, WHITE, 0.55)
  c.box(47, 14.5, 61, 42, 2, WHITE)  # trailer
  c.box(48, 4, 60, 13, 3, WHITE)  # cab
  c.box(50, 5.6, 58, 7.8, 1, DARK)
  c.box(18, 15, 30, 37, 4.5, BLUE)  # us
  c.box(20, 20, 28, 23.6, 1.4, DARK)
  c.box(20.4, 31, 27.6, 33.6, 1.2, DARK)
  c.line(((12, 20.5), (6.5, 26), (12, 31.5)), 3, BLUE)
  rgba = np.dstack([c.rgb, c.alpha * 255.0]).round().astype(np.uint8)
  return np.ascontiguousarray(rgba if side == LEFT else rgba[:, ::-1])
