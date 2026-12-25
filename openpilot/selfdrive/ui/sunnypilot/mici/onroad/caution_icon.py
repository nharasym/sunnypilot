"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(weather-caution): the caution icon left of the gap bars on the comma four's driving screen.

  nothing        no caution level, or a longitudinalPlanSP older than half a second (gap_lock.caution_level)
  raindrop       wet roads (the quiet level: no alert, the gap bars stay on the saved setting)
  drop on water  heavy rain: a smaller raindrop over a wave line
  snowflake      icy roads
  skidding car   slippery roads: the 10 minutes after the car's slip light
It stays for as long as the level does, after the 5 s alert is gone, next to the gap bars the loud levels hold on Relaxed.
It fades with those bars, so an alert and the right blind-spot glyph hide both, and it never shows without them. While a
road weather level is held without a fresh answer behind it (gap_lock.caution_frozen) it is drawn at FROZEN_DIM strength.
Pure (no raylib), so the gate tests it directly; long_indicator.py draws what the four shape functions return. The shapes
are drawn in code: there is no image file.
"""
import math

DROP, FLAKE, SKID, HEAVY = "drop", "flake", "skid", "heavy"
KINDS = {1: DROP, 2: FLAKE, 3: SKID, 4: HEAVY}   # longitudinalPlanSP.weatherCaution.level (raw) -> the icon
COLORS = {DROP: (79, 163, 255), FLAKE: (255, 255, 255), SKID: (255, 184, 28), HEAVY: (79, 163, 255)}
ALPHA = 0.9      # the lit gap bars' own
FROZEN_DIM = 0.5  # the icon's strength while its level is held without a fresh answer
STROKE = 2.0     # line width of the snowflake, the tyre marks and the wave

# geometry on the 536 x 240 view, from the gap bars' column (long_indicator.py): the icon's centre is DX left of the
# column's centre on the middle bar's row (Y, before that file's shift down); R is half the icon's size
DX, Y, R = 46, 138, 12
BAR_HALF_WIDTH = 24   # the widest bar (distance_3.png is 48 px wide)


def icon_kind(level: int) -> str | None:
  """The icon for a caution level; None for no level and for a value this screen does not know."""
  return KINDS.get(level)


def drop(cx: float, cy: float, r: float) -> dict:
  """A raindrop: a round bottom under a pointed top. 'outline' runs from the tip down the right side, round the bottom
  and up the left side; every point is visible from 'centre' (the round part's centre), so a fan from it fills the shape."""
  rho = 0.62 * r
  oy = cy + r - rho              # the round part sits on the icon's bottom edge
  cos_t = rho / (oy - (cy - r))  # where the straight sides from the tip touch the round part
  t = math.acos(cos_t)
  outline = [(cx, cy - r)]
  n = 14
  for k in range(n + 1):
    a = -math.pi / 2 + t + (2 * math.pi - 2 * t) * k / n   # from the right touching point, clockwise on the screen
    outline.append((cx + rho * math.cos(a), oy + rho * math.sin(a)))
  return {"centre": (cx, oy), "radius": rho, "outline": outline}


def heavy(cx: float, cy: float, r: float) -> dict:
  """Heavy rain: a smaller raindrop over the water on the road. 'drop' is drop()'s own shape in the upper part of the
  box (from the top edge down to 0.4 r below the centre); 'wave' is a line through its points, two waves wide, along the
  bottom from the left edge to the right one."""
  wave = [(cx + (k / 8 - 1.0) * r, cy + (0.8 - 0.16 * math.sin(2 * math.pi * k / 8)) * r) for k in range(17)]
  return {"drop": drop(cx, cy - 0.3 * r, 0.7 * r), "wave": wave}


def flake(cx: float, cy: float, r: float) -> list[tuple[float, float, float, float]]:
  """A snowflake: six arms with a small V on each. Line segments (x1, y1, x2, y2)."""
  segs = []
  for k in range(6):
    a = math.radians(90 + 60 * k)
    ux, uy = math.cos(a), math.sin(a)
    segs.append((cx, cy, cx + r * ux, cy + r * uy))
    bx, by = cx + 0.55 * r * ux, cy + 0.55 * r * uy
    for side in (-1, 1):
      b = a + side * math.radians(50)
      segs.append((bx, by, bx + 0.32 * r * math.cos(b), by + 0.32 * r * math.sin(b)))
  return segs


def skid(cx: float, cy: float, r: float) -> dict:
  """The slip light's own picture: a car from behind over two S-shaped tyre marks. Boxes are (x, y, w, h); 'window' is
  the dark rear window inside 'cabin'; each mark is a line through its points."""
  def box(x0: float, y0: float, x1: float, y1: float) -> tuple[float, float, float, float]:
    return (cx + x0 * r, cy + y0 * r, (x1 - x0) * r, (y1 - y0) * r)

  marks = [[(cx + (x0 + 0.17 * math.sin(2 * math.pi * k / 8)) * r, cy + (0.42 + 0.58 * k / 8) * r) for k in range(9)]
           for x0 in (-0.5, 0.5)]
  return {"cabin": box(-0.48, -1.0, 0.48, -0.45), "window": box(-0.32, -0.86, 0.32, -0.58), "body": box(-0.8, -0.45, 0.8, 0.1),
          "wheels": [box(-0.74, 0.1, -0.42, 0.3), box(0.42, 0.1, 0.74, 0.3)], "marks": marks}
