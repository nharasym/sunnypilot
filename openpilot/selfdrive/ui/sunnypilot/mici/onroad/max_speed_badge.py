"""
HL-FEAT(max-speed-badge): the comma four's always-on max-speed box on the left edge of the driving screen.

The owner: "compress this down and always show a smaller number that is the max set speed, make a proper UI element", and
"When ACC isn't on don't show the max blank icon at all. only show that when ACC is on but no cruise is set". It replaces
upstream's MAX pop-up (2.5 s after every change, which hid the driver face). Pure: no raylib, so the gate tests it directly.

  ACC main off                                    -> nothing
  ACC main on, not engaged (armed, or braked out) -> a dash (a speed the car still remembers shows as the dash until RES / SET)
  engaged with a max speed                        -> the number the dash shows, mph or km/h
"""
SET_SPEED_NA = 255     # upstream's "no max speed" (V_CRUISE_UNSET); mici hud_renderer.SET_SPEED_NA
KM_TO_MILE = 0.621371  # the factor upstream's MAX box uses (mici hud_renderer.KM_TO_MILE)
DASH = "–"             # upstream's CRUISE_DISABLED_CHAR

# geometry on the 536 x 240 view (the owner picked this spot, badge_states_2x.png): between the driver face (ends y 66) and the wheel
# (starts y 178). The left blind-spot glyph (x 20-128, y 100-228) draws after the HUD and can sit against its right edge.
X, Y, W, H = 10, 84, 72, 78
RADIUS = 16
LABEL_SIZE, NUMBER_SIZE = 14, 40


def max_speed_text(available: bool, engaged: bool, v_cruise_cluster: float, is_metric: bool) -> str | None:
  """What the box shows, or None for no box. v_cruise_cluster is carState.vCruiseCluster (km/h)."""
  if not available:
    return None
  if not engaged or not (0 < v_cruise_cluster < SET_SPEED_NA):
    return DASH
  return str(round(v_cruise_cluster if is_metric else v_cruise_cluster * KM_TO_MILE))
