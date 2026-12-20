"""
HL-FEAT(max-speed-badge): the comma four's always-on max-speed box on the left edge of the driving screen.

The owner: "compress this down and always show a smaller number that is the max set speed, make a proper UI element", and
"When ACC isn't on don't show the max blank icon at all. only show that when ACC is on but no cruise is set". It replaces
upstream's MAX pop-up (2.5 s after every change, which hid the driver face). Pure: no raylib, so the gate tests it directly.

  ACC main off                                    -> nothing
  ACC main on, not engaged (armed, or braked out) -> a dash (a speed the car still remembers shows as the dash until RES / SET)
  engaged with a max speed                        -> the number the dash shows, mph or km/h
  engaged, the comma holding its own lower speed  -> HL-FEAT(low-set-speed): that speed instead, on solid red (max_speed_view)
"""
from typing import NamedTuple

SET_SPEED_NA = 255     # upstream's "no max speed" (V_CRUISE_UNSET); mici hud_renderer.SET_SPEED_NA
KM_TO_MILE = 0.621371  # the factor upstream's MAX box uses (mici hud_renderer.KM_TO_MILE)
DASH = "–"             # upstream's CRUISE_DISABLED_CHAR
MS_TO_KPH = 3.6        # HL-FEAT(low-set-speed): CV.MS_TO_KPH, what cruise.py turns cruiseState.speedCluster into vCruiseCluster with

# geometry on the 536 x 240 view (the owner picked this spot, badge_states_2x.png): between the driver face (ends y 66) and the wheel
# (starts y 178). The left blind-spot glyph (x 20-128, y 100-228) draws after the HUD and can sit against its right edge.
X, Y, W, H = 10, 84, 72, 78
RADIUS = 16
LABEL_SIZE, NUMBER_SIZE = 14, 40


# HL-FEAT(low-set-speed): the box's colours per state, kept here (pure) so the gate pins them. Armed and set are the see-through
# black the box has always had; low is the fourth state, a solid red box with a white "MAX" and a white number (the owner: "Make it
# red or something when below 18"), so one glance tells the comma's own speed from the car's.
class BoxStyle(NamedTuple):
  fill: tuple[int, int, int, int]  # r, g, b, a
  ring: tuple[int, int, int, int]  # the 2 px line around the box
  label_alpha: int                 # the white "MAX"
  number_alpha: int                # the white number or dash


STYLE_ARMED = BoxStyle((0, 0, 0, 110), (255, 255, 255, 45), 110, 120)
STYLE_SET = BoxStyle((0, 0, 0, 150), (255, 255, 255, 70), 170, 255)
STYLE_LOW = BoxStyle((214, 38, 38, 225), (255, 255, 255, 110), 220, 255)


class MaxSpeedView(NamedTuple):
  text: str | None = None  # None = no box
  low: bool = False        # HL-FEAT(low-set-speed): the number is the comma's own lower speed (the red state)


def _number(kph: float, is_metric: bool) -> str:
  return str(round(kph if is_metric else kph * KM_TO_MILE))


def max_speed_text(available: bool, engaged: bool, v_cruise_cluster: float, is_metric: bool) -> str | None:
  """What the box shows, or None for no box. v_cruise_cluster is carState.vCruiseCluster (km/h)."""
  if not available:
    return None
  if not engaged or not (0 < v_cruise_cluster < SET_SPEED_NA):
    return DASH
  return _number(v_cruise_cluster, is_metric)


def max_speed_view(available: bool, engaged: bool, v_cruise_cluster: float, is_metric: bool,
                   low_speed_cluster: float = 0.0, low_trusted: bool = False) -> MaxSpeedView:
  """HL-FEAT(low-set-speed): max_speed_text plus the red state. low_speed_cluster is carStateSP.cruiseLowSpeedCluster: the comma's
  own speed (below 18 mph, and from r93 above it too while the car's number is higher), m/s in the dash's units like
  cruiseState.speedCluster, 0 = none. low_trusted =
  carStateSP alive AND valid. The red number only ever REPLACES the car's number (the comma lowers only a ceiling the car has
  set): no box and the dash stay as they are, and a dead or invalid carStateSP, or a value that is not a speed (0, negative, NaN,
  infinite, at or past "no max speed"), shows the car's number as before. A wrong red number would promise a speed the comma is
  not holding, so every doubt falls that way."""
  text = max_speed_text(available, engaged, v_cruise_cluster, is_metric)
  low_kph = low_speed_cluster * MS_TO_KPH  # then the same km/h -> display unit step as the car's number
  if text is None or text == DASH or not low_trusted or not (0 < low_kph < SET_SPEED_NA):
    return MaxSpeedView(text, False)
  return MaxSpeedView(_number(low_kph, is_metric), True)


def box_style(view: MaxSpeedView) -> BoxStyle:
  """HL-FEAT(low-set-speed): the colours of a view that has a box (the HUD draws nothing for text None)."""
  if view.low:
    return STYLE_LOW
  return STYLE_ARMED if view.text == DASH else STYLE_SET
