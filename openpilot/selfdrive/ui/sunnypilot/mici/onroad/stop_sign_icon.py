"""
HL-FEAT(stop-sign): the stop-sign icon right of the MAX box on the comma four's driving screen.

  nothing  the car camera reports no stop sign (or carStateSP is dead / invalid)
  hollow   the car camera reports a stop sign (carStateSP.stopSignCam); display only, with or without the braking switch
  solid    "Stop Sign: Full Stop" is stopping or holding for it (longitudinalPlanSP.stopSign.state approach / final / queue /
           hold), also after the camera dropped the sign in the last metres: the at-a-glance answer to "is it going to stop?"
Pure (no raylib), so the gate tests it directly; hud_renderer.py draws it.
"""
import math

HOLLOW, SOLID = "hollow", "solid"
STOPPING_STATES = ("approach", "final", "queue", "hold")

# geometry on the 536 x 240 view: 8 px right of the MAX box (x 10-82, y 84-162), centred on its height. The left blind-spot
# glyph (x 20-128, y 100-228) draws after it and may cover it.
CX, CY, R = 114, 123, 24
RED = (214, 38, 38)
LABEL, LABEL_SIZE = "STOP", 13


def icon_state(cam_trusted: bool, stop_sign_cam: bool, plan_trusted: bool, plan_state: str) -> str | None:
  """cam_trusted / plan_trusted: the message is alive and valid. Every doubt shows less, never more."""
  if plan_trusted and str(plan_state) in STOPPING_STATES:
    return SOLID
  if cam_trusted and stop_sign_cam:
    return HOLLOW
  return None


def octagon(cx: float, cy: float, r: float) -> list[tuple[float, float]]:
  """The 8 corners of a stop sign (flat top) with circumradius r."""
  return [(cx + r * math.cos(math.radians(22.5 + 45 * k)), cy + r * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]
