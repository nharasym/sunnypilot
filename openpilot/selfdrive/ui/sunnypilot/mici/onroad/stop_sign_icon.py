"""
HL-FEAT(stop-sign): the stop-sign icon right of the MAX box on the comma four's driving screen.

  nothing  the car camera reports no stop sign (or carStateSP is dead / invalid)
  hollow   the car camera reports a stop sign (carStateSP.stopSignCam); display only, with or without the braking switch
  solid    "Stop Sign: Full Stop" is stopping or holding for it (longitudinalPlanSP.stopSign.state approach / final / queue /
           hold), also after the camera dropped the sign in the last metres: the at-a-glance answer to "is it going to stop?"
While the car is held at the sign a one-line caption shows at the top centre of the view (where the Blendful box sits while
driving: that box is gone by then, Blendful lets go below 3 m/s). No alert text is raised for a stop: on the comma four any
alert takes the top of the screen and hides the MAX box and this icon (the owner picked the icon + caption, 2026-12-19).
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

# the hold caption: one line in a dark pill, centred, its top CAPTION_Y below the top edge
CAPTION_GAS = "tap gas to go"
CAPTION_GAS_OR_OK = "tap gas or press ok on wheel to go"   # the owner's text, for when the wheel's OK button releases the hold too
OK_BUTTON_RELEASES = False   # the OK button is not read yet (not found on the car's bus): never promise a control that does nothing
CAPTION_SIZE, CAPTION_Y, CAPTION_PAD_X, CAPTION_PAD_Y = 20, 12, 12, 6


def hold_caption(plan_trusted: bool, plan_state: str) -> str | None:
  """The caption while the car is held at a stop sign, else None."""
  if not plan_trusted or str(plan_state) != "hold":
    return None
  return CAPTION_GAS_OR_OK if OK_BUTTON_RELEASES else CAPTION_GAS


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
