"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time  # HL-FEAT(bsm-hold): the hold's clock (monotonic; ruff bans time.time, rl.get_time() needs a window)
import numpy as np  # HL-FEAT(truck-room-icon)
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer, WHEEL_SIZE
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import max_speed_badge as msb  # HL-FEAT(max-speed-badge)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import status_drum as sd  # HL-FEAT(status-drum)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import stop_sign_icon as ssi  # HL-FEAT(stop-sign)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import truck_room_icon as tri  # HL-FEAT(truck-room-icon)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.blind_spot_hold import BSM_HOLD_S, HeldFlag  # HL-FEAT(bsm-hold)
from openpilot.sunnypilot.home_tunnel import status_text as tunnel_text  # HL-FEAT(home-tunnel)
from openpilot.sunnypilot.rear_camera import status_text as rear_text  # HL-FEAT(rear-camera)
from openpilot.sunnypilot.road_weather import notice as weather_text  # HL-FEAT(road-weather)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.egpu_display import (GPU_AMBER_C, GPU_RED_C, MEM_AMBER_C, MEM_RED_C,  # HL-FEAT(egpu-quiet)
                                                                        EgpuDisplay, EgpuView)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_phases import BADGE_STYLE, BALL_LANE_PX
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP  # HL-FEAT(truck-room-icon)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# HL-FEAT(egpu-temp): the eGPU temperature line under the badge, "core° | memory°" (r89: no label, no CPU line). The badge's
# colour keeps meaning STATE (green running, red broken, grey loading); the thermal zone is the colour of each NUMBER, white /
# amber / red at the egpu_display thresholds (core 85 / 100, memory 90 / 95; the reds are upstream's GPU_TEMP_LIMIT and
# MEMORY_TEMP_LIMIT, where status.py declares the card overheated). r89 HL-FEAT(egpu-quiet): the line only shows once a
# temperature has reached amber this drive (egpu_display.py); the CPU line is gone (the comma's own thermal alerts cover it).
_TEMP_FONT_SIZE = 20   # 26 (r45) -> 22 (r48) -> 18 (r49) -> 20 (r50): 18 was a hair too small
_TEMP_WHITE = (255, 255, 255)
_TEMP_COLORS = ((255, 255, 255), (255, 175, 3), (255, 66, 66))  # white / amber / red, EgpuDisplay.temp_level 0 / 1 / 2
_NO_12V_TEXT = "no 12 V"

# HL-FEAT(gpu-badge): the chestnut state used to be upstream's chestnut PNG, relocated to the
# top band and held permanently (formerly egpu-icon-persist, r17-r31). It is now a rounded word
# badge "eGPU" in the same place, in the look the owner picked from a concept video:
# grey and breathing while the big model loads, green once it runs on the card, red (r89; amber
# before) when it is not up. r89 HL-FEAT(egpu-quiet): egpu_display.py decides whether it shows at
# all (green for a minute after the big model comes up, then nothing unless hot or broken). Same
# alert-band rule, same anchor (right edge, DMoji centreline). Colours come from BADGE_STYLE in
# startup_phases.py as plain tuples: pyray's WHITE/BLACK are tuples without .r/.g/.b, and
# touching them that way kills the UI process on the first onroad frame.
_BADGE_FONT_SIZE = 22
_BADGE_PAD_X = 9
_BADGE_PAD_Y = 2


_navigation_layout = False  # augmented_road_view's own show_navigation for the frame being drawn


def set_navigation_layout(show_navigation: bool) -> None:
  """augmented_road_view hands over its show_navigation every frame, before anything below calls ball_lane_px(). Its
  rule also needs no alert on screen, so recomputing it from ui_state here would disagree while an alert shows or fades
  (r72 review U2: the badge, temps and long indicator then overlapped the ball)."""
  global _navigation_layout
  _navigation_layout = bool(show_navigation)


def ball_lane_px() -> float:
  """Room the confidence ball takes on the camera's right edge; none while the navigation panel replaces the ball
  (augmented_road_view only draws the ball without navigation)."""
  return 0.0 if _navigation_layout else float(BALL_LANE_PX)


# HL-FEAT(bsm-hold): the blind-spot glyph holds BSM_HOLD_S after the radar's last report (why, and the numbers: blind_spot_hold.py).
# [left, right] "glyph drawn this frame", written once per frame by BlindSpotIndicatorsSP.update() and read through
# blind_spot_showing() by what hides behind the right glyph: the bottom-right long indicator (long_indicator.py; the CPU temp
# line that also did is gone in r89). One predicate, so glyph drawn <=> long indicator hidden by construction, and
# it comes back only once the glyph is fully gone (the long indicator used to read the raw carState flag and crossfaded back under
# the still-fading glyph). Fresh in the frame by draw order: augmented_road_view renders the HUD, whose update writes this, before
# the left-panel items; the same hand-over as set_navigation_layout() / ball_lane_px() above.
_blind_spot_showing = [False, False]


def blind_spot_showing(right: bool) -> bool:
  """Is that side's blind-spot glyph on screen this frame: toggle on and its held filter above render()'s 0.01 draw threshold."""
  return _blind_spot_showing[1 if right else 0]


class BlindSpotIndicatorsSP(BlindSpotIndicators):
  """HL-FEAT(bsm-hold): upstream's glyphs, fed the HELD flag per side instead of the raw carState bit. update() is replaced wholesale
  and reuses upstream's two alpha filters by name; render() is inherited untouched, so the rise and the exit fade are exactly
  upstream's and only the start of the fade moves BSM_HOLD_S later. test_blind_spot_hold pins upstream's update()/render() bodies
  and the filter names: a parity port that moves them fails the gate, not the UI process on its first onroad frame."""

  def __init__(self):
    super().__init__()
    self._hold = (HeldFlag(BSM_HOLD_S), HeldFlag(BSM_HOLD_S))  # left, right: the sides are independent

  def update(self) -> None:
    CS = ui_state.sm['carState']
    now = time.monotonic()
    left = self._hold[0].update(bool(CS.leftBlindspot), now)
    right = self._hold[1].update(bool(CS.rightBlindspot), now)
    self._blind_spot_left_alpha_filter.update(1.0 if left else 0.0)
    self._blind_spot_right_alpha_filter.update(1.0 if right else 0.0)
    # the same test render() draws on, toggle included (Visuals > Show Blind Spot Warnings): off = nothing drawn and nothing hidden,
    # exactly as before; the filters keep running underneath as upstream's do, so switching it on mid-drive shows the held state at once
    _blind_spot_showing[0] = bool(ui_state.blindspot) and self._blind_spot_left_alpha_filter.x > 0.01
    _blind_spot_showing[1] = bool(ui_state.blindspot) and self._blind_spot_right_alpha_filter.x > 0.01


class TurnIntentSP(Widget):
  """HL-FEAT(lane-change-arrow): r70's lane-change arrow over the wheel, which comma #39317 removed. It swings in above the
  wheel while a lane change waits (preLaneChangeLeft/Right), then fades and swings away while the car moves over
  (laneChange). Blocked lane changes raise laneChangeBlocked / laneChangeRoadEdge instead, so it stays hidden then."""
  FADE_IN_ANGLE = 30  # degrees

  def __init__(self):
    super().__init__()
    self._pre = False
    self._direction = 0
    self._alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._rotation_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._txt_left = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20)
    self._txt_right = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20, flip_x=True)

  def _update_state(self) -> None:
    names = [e.name for e in ui_state.sm['onroadEvents']]  # a list: capnp enums compare equal to ints but may not hash alike
    left = log.OnroadEvent.EventName.preLaneChangeLeft in names
    right = log.OnroadEvent.EventName.preLaneChangeRight in names
    if left or right:
      if not self._pre:
        self._rotation_filter.x = self.FADE_IN_ANGLE if left else -self.FADE_IN_ANGLE
      self._pre = True
      self._direction = -1 if left else 1
      self._alpha_filter.update(1)
      self._rotation_filter.update(0)
    elif log.OnroadEvent.EventName.laneChange in names:
      # moving over: fade out and swing away
      self._pre = False
      self._alpha_filter.update(0)
      self._rotation_filter.update(self._direction * self.FADE_IN_ANGLE)
    else:
      # cancelled or done: just hide
      self._pre = False
      self._direction = 0
      self._alpha_filter.update(0)
      self._rotation_filter.update(0)

  def _render(self, _) -> None:
    if self._alpha_filter.x <= 1e-2:
      return
    txt = self._txt_right if self._direction == 1 else self._txt_left
    dest = rl.Rectangle(self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2, txt.width, txt.height)
    # pivots on the wheel's centre: the arrow sits half the rect above it
    rl.draw_texture_pro(txt, rl.Rectangle(0, 0, txt.width, txt.height), dest, rl.Vector2(txt.width / 2, self._rect.height / 2),
                        self._rotation_filter.x, rl.Color(255, 255, 255, int(255 * self._alpha_filter.x)))


def _texture(rgba: np.ndarray) -> rl.Texture:
  """HL-FEAT(truck-room-icon): a picture made in code, as in upstream's glow_highlight_texture."""
  h, w = rgba.shape[:2]
  texture = rl.load_texture_from_image(rl.Image(None, w, h, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
  rl.update_texture(texture, rgba)
  return texture


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicatorsSP()  # HL-FEAT(bsm-hold): the held glyphs
    self._sp_engaged: bool = False
    self._badge_h = 0.0  # HL-FEAT(gpu-badge): set when drawn; the temps hang off its bottom edge
    self._turn_intent = TurnIntentSP()  # HL-FEAT(lane-change-arrow)
    self._egpu = EgpuDisplay()  # HL-FEAT(egpu-quiet): when the eGPU corner shows anything
    self._egpu_view = EgpuView()
    self._egpu_start: float | None = None  # ui_state.started_time of the start the display was last reset for
    self._drum = sd.Drum()  # HL-FEAT(status-drum): the corner's items take turns
    self._tunnel_tracker = tunnel_text.IconTracker()  # HL-FEAT(home-tunnel): the tunnel's item, only once it has been down a while
    self._tunnel_down = False
    self._weather_paused = False  # HL-FEAT(road-weather): the drum's third item
    self._rear_tracker = rear_text.FaultTracker()  # HL-FEAT(rear-camera): the drum's fourth item, only while something is wrong
    self._rear_line: str | None = None
    self._max_speed_text: str | None = None  # HL-FEAT(max-speed-badge)
    self._stop_sign: str | None = None  # HL-FEAT(stop-sign): None / hollow / solid (stop_sign_icon.icon_state)
    self._stop_caption: str | None = None  # HL-FEAT(stop-sign): the hold caption at the top centre
    self._truck_room: tuple[int, float] | None = None  # HL-FEAT(truck-room-icon): the side the car is pushed to and the icon's brightness
    self._truck_room_textures = {side: _texture(tri.picture(side)) for side in (tri.LEFT, tri.RIGHT)}

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

    sm = ui_state.sm
    # HL-FEAT(max-speed-badge): ACC main off = no box, armed = dash, engaged = the max speed (upstream's engaged test)
    car_state = sm['carState']
    self._max_speed_text = (msb.max_speed_text(car_state.cruiseState.available, sm['selfdriveState'].enabled,
                                               car_state.vCruiseCluster, ui_state.is_metric)
                            if ui_state.received_since_started("carState") else None)

    # HL-FEAT(stop-sign): hollow while the car camera reports a stop sign, solid while the car stops or holds for it
    self._stop_sign = (ssi.icon_state(sm.alive['carStateSP'] and sm.valid['carStateSP'], sm['carStateSP'].stopSignCam,
                                      sm.alive['longitudinalPlanSP'] and sm.valid['longitudinalPlanSP'],
                                      str(sm['longitudinalPlanSP'].stopSign.state))
                       if ui_state.received_since_started("carState") else None)
    self._stop_caption = (ssi.hold_caption(sm.alive['longitudinalPlanSP'] and sm.valid['longitudinalPlanSP'],
                                           str(sm['longitudinalPlanSP'].stopSign.state))
                          if ui_state.received_since_started("carState") else None)

    # HL-FEAT(truck-room-icon): only while the car is being kept over (truck_room.py writes its share every model frame)
    room = sm['modelDataV2SP'].truckRoom
    self._truck_room = (tri.icon(sm.alive['modelDataV2SP'] and sm.valid['modelDataV2SP'], UIStateSP.lateral_active(ui_state),
                                 room.share, room.bandLeft, room.bandRight)
                        if ui_state.received_since_started("modelDataV2SP") else None)

    # HL-FEAT(egpu-quiet): a new start resets the heat latch, the last temps, the power verdict, the green minute and (r90) the
    # no-card minute. Keyed on ui_state.started_time (stamped at every start edge), not on a started edge seen here: this HUD only
    # updates while the driving screen is drawn, so it can miss the offroad frames between two drives.
    if ui_state.started and ui_state.started_time != self._egpu_start:
      self._egpu.reset()
      self._egpu_start = ui_state.started_time
    if ui_state.started:
      cs, alive = sm['chestnutState'], sm.alive['chestnutState']
      self._egpu_view = self._egpu.update(ui_state.chestnut_state.value, time.monotonic(), alive and cs.tempC > 0, cs.tempC,
                                          cs.memoryTempC, alive and sm.valid['chestnutState'], cs.supplyFault, cs.supplyVoltage)
    else:
      self._egpu_view = EgpuView()
    # HL-FEAT(home-tunnel): every frame, also offroad and under alerts, or the tracker's wait would stall
    self._tunnel_down = self._tunnel_tracker.update(ui_state.home_tunnel_state, time.monotonic()) is not None and ui_state.started
    self._weather_paused = weather_text.paused(sm) and ui_state.started  # HL-FEAT(road-weather): never raises
    # HL-FEAT(rear-camera): every frame, as the tunnel's
    self._rear_line = self._rear_tracker.update(ui_state.rear_camera_on, ui_state.started, ui_state.rear_camera_state, time.monotonic())

  def render_steering_wheel(self, rect: rl.Rectangle) -> None:
    super().render_steering_wheel(rect)
    # HL-FEAT(lane-change-arrow): r70's geometry, a square around the wheel with a 25 px margin. The wheel is centred at the
    # bottom of rect, 10 px up (upstream _draw_steering_wheel).
    margin, cx, cy = 25, rect.x + rect.width / 2, rect.y + rect.height - 10 - WHEEL_SIZE / 2
    self._turn_intent.render(rl.Rectangle(cx - WHEEL_SIZE / 2 - margin, cy - WHEEL_SIZE / 2 - margin,
                                          WHEEL_SIZE + 2 * margin, WHEEL_SIZE + 2 * margin))

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    # HL-FEAT(gpu-badge): full override; upstream's SP renderer has none and upstream's base
    # draws the chestnut PNG bottom-left since r71 (mici/onroad/hud_renderer.py _draw_model_source,
    # rect.x + 14; bottom-right before) -- re-check that mapping at each port. Alerts own the top
    # band: the mici alert layer puts its turn-signal/blind-spot glyphs at top-right and renders
    # BEFORE the HUD.
    if ui_state.sm['selfdriveState'].alertSize != 0:
      return
    if not ui_state.received_since_started('selfdriveState'):  # r71: start frame is private upstream (#39382)
      return
    view = self._egpu_view  # HL-FEAT(egpu-quiet): egpu_display.py decides; None = the eGPU has nothing to show
    style = BADGE_STYLE.get(view.style) if view.style is not None else None
    # HL-FEAT(status-drum): the corner is a drum. The eGPU is one item, by its own rules; the tunnel being down is another
    items = []
    if style is not None and view.alpha > 0.0:
      items.append(sd.EGPU)
    if self._tunnel_down:
      items.append(sd.TUNNEL)
    if self._weather_paused:  # HL-FEAT(road-weather)
      items.append(sd.WEATHER)
    if self._rear_line is not None:  # HL-FEAT(rear-camera)
      items.append(sd.REAR)
    drum = self._drum.update(items, time.monotonic())
    for key, dx, k in drum.draws:
      if key == sd.EGPU and style is not None:
        self._draw_egpu_item(rect, view, style, dx, k)
      elif key == sd.TUNNEL:
        self._draw_tunnel_item(rect, dx, k)
      elif key == sd.WEATHER:
        self._draw_weather_item(rect, dx, k)
      elif key == sd.REAR and self._rear_line is not None:
        self._draw_rear_item(rect, self._rear_line, dx, k)
    self._draw_drum_dots(rect, drum)

  def _drum_centre(self, rect: rl.Rectangle) -> float:
    """HL-FEAT(status-drum): the slot's centre line. Its right edge is 10 px left of the confidence ball's lane (r71: the ball
    rides the camera's right edge, BALL_LANE_PX), where the eGPU badge's right edge always was."""
    return rect.x + rect.width - ball_lane_px() - 10 - sd.DRUM_W / 2

  def _draw_badge(self, rect: rl.Rectangle, text: str, bg: tuple[int, int, int], fg: tuple[int, int, int], dx: float, a: int) -> None:
    """One drum item's word badge, centred in the slot on the DMoji centreline (rect.y + 40), shifted dx while the drum turns."""
    size = measure_text_cached(self._font_bold, text, _BADGE_FONT_SIZE)
    badge_w, badge_h = size.x + 2 * _BADGE_PAD_X, size.y + 2 * _BADGE_PAD_Y
    self._badge_h = badge_h
    x, y = self._drum_centre(rect) - badge_w / 2 + dx, rect.y + 40 - badge_h / 2
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, badge_w, badge_h), 0.45, 8, rl.Color(*bg, a))
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(x + _BADGE_PAD_X, y + _BADGE_PAD_Y), _BADGE_FONT_SIZE, 0, rl.Color(*fg, a))

  def _draw_egpu_item(self, rect: rl.Rectangle, view: EgpuView, style, dx: float, k: float) -> None:
    bg, fg, breathe = style
    opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0)) if breathe else 1.0
    self._draw_badge(rect, "eGPU", bg, fg, dx, int(255 * opacity * view.alpha * k))  # r49: the badge and the temp line say eGPU
    self._draw_temps(rect, view.line, dx, k)

  def _draw_tunnel_item(self, rect: rl.Rectangle, dx: float, k: float) -> None:
    """HL-FEAT(home-tunnel): amber, never red: no internet is a nuisance, not a fault in the driving stack."""
    self._draw_badge(rect, tunnel_text.BADGE_WORD, tunnel_text.AMBER, tunnel_text.BADGE_INK, dx, int(255 * k))
    self._draw_drum_line(rect, [(tunnel_text.BADGE_LINE, tunnel_text.AMBER)], dx, k)

  def _draw_weather_item(self, rect: rl.Rectangle, dx: float, k: float) -> None:
    """HL-FEAT(road-weather): road weather lookups are paused (the month's allowance). Amber, as the tunnel's item: a
    nuisance, not a fault in the driving stack."""
    self._draw_badge(rect, weather_text.DRUM_WORD, weather_text.AMBER, weather_text.BADGE_INK, dx, int(255 * k))
    self._draw_drum_line(rect, [(weather_text.DRUM_LINE, weather_text.AMBER)], dx, k)

  def _draw_rear_item(self, rect: rl.Rectangle, line: str, dx: float, k: float) -> None:
    """HL-FEAT(rear-camera): the dash cam recorder has a fault. Amber: nothing in the driving stack depends on it."""
    self._draw_badge(rect, rear_text.BADGE_WORD, tunnel_text.AMBER, tunnel_text.BADGE_INK, dx, int(255 * k))
    self._draw_drum_line(rect, [(line, tunnel_text.AMBER)], dx, k)

  def _draw_drum_line(self, rect: rl.Rectangle, pieces, dx: float, k: float) -> None:
    """The one text line under a badge, centred in the slot. pieces = (text, rgb or None for the dim separator)."""
    widths = [measure_text_cached(self._font_semi_bold, t, _TEMP_FONT_SIZE).x for t, _ in pieces]
    cx = self._drum_centre(rect) - sum(widths) / 2 + dx
    y = rect.y + 40 + self._badge_h / 2 + 4
    for (text, color), w in zip(pieces, widths, strict=True):
      # the separator stays dim so the eye lands on the numbers
      r, g, b, al = (*color, 230) if color is not None else (*_TEMP_WHITE, 190)
      rl.draw_text_ex(self._font_semi_bold, text, rl.Vector2(cx, y), _TEMP_FONT_SIZE, 0, rl.Color(r, g, b, int(al * k)))
      cx += w

  def _draw_drum_dots(self, rect: rl.Rectangle, drum: sd.DrumView) -> None:
    """Bottom centre of the slot, only while more than one item is waiting: which one is up, and how many there are."""
    for i, x in enumerate(sd.dot_centres(drum.count, self._drum_centre(rect))):
      shade = rl.Color(255, 255, 255, 235) if i == drum.index else rl.Color(255, 255, 255, 80)
      rl.draw_circle_v(rl.Vector2(x, rect.y + sd.DOT_Y), sd.DOT_R, shade)

  def _draw_temps(self, rect: rl.Rectangle, line: str | None, dx: float = 0.0, k: float = 1.0) -> None:
    """HL-FEAT(egpu-temp) + HL-FEAT(egpu-quiet): the one line under the eGPU badge: "no 12 V" in red, or "core° | memory°" (the
    current reading while the card reports, else the last one it sent), each number coloured by its own zone. Nothing for line
    None. dx and k are the drum's slide and fade (HL-FEAT(status-drum)); the eGPU's own fade never reaches a line."""
    if line == "no12v":
      self._draw_drum_line(rect, [(_NO_12V_TEXT, _TEMP_COLORS[2])], dx, k)
      return
    if line != "temps" or self._egpu.core_c <= 0:
      return
    core, mem = self._egpu.core_c, self._egpu.mem_c
    pieces = [(f"{round(core)}°", _TEMP_COLORS[EgpuDisplay.temp_level(core, GPU_AMBER_C, GPU_RED_C)])]
    if mem > 0:  # memory is 0 until its first SMU refresh
      pieces += [(" | ", None), (f"{round(mem)}°", _TEMP_COLORS[EgpuDisplay.temp_level(mem, MEM_AMBER_C, MEM_RED_C)])]
    self._draw_drum_line(rect, pieces, dx, k)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """HL-FEAT(max-speed-badge): upstream's 2.5 s MAX pop-up is replaced by the always-on box (_draw_max_speed). A no-op keeps
    _set_speed_alpha at 0, so drawing_top_icons() stays False and the driver face is never hidden for it. Safe only while
    PERSONALITY_POPUP is False (the same box would carry the following-distance pop-up); test_max_speed_badge pins that."""
    return

  def _draw_max_speed(self, rect: rl.Rectangle) -> None:
    """HL-FEAT(max-speed-badge): the always-on box on the left edge, "MAX" over the number (or a dash while armed); hidden with
    ACC main off and while an alert owns the screen, like upstream's box."""
    text = self._max_speed_text
    if text is None or not self._can_draw_top_icons:
      return
    x, y, w, h = rect.x + msb.X, rect.y + msb.Y, msb.W, msb.H
    armed = text == msb.DASH
    box = rl.Rectangle(x, y, w, h)
    roundness = 2 * msb.RADIUS / min(w, h)
    rl.draw_rectangle_rounded(box, roundness, 10, rl.Color(0, 0, 0, 110 if armed else 150))
    rl.draw_rectangle_rounded_lines_ex(box, roundness, 10, 2, rl.Color(255, 255, 255, 45 if armed else 70))
    label_a, number_a = (110, 120) if armed else (170, 255)
    cx = x + w / 2
    lw = measure_text_cached(self._font_semi_bold, "MAX", msb.LABEL_SIZE).x
    rl.draw_text_ex(self._font_semi_bold, "MAX", rl.Vector2(cx - lw / 2, y + 9), msb.LABEL_SIZE, 0, rl.Color(255, 255, 255, label_a))
    nsize = measure_text_cached(self._font_bold, text, msb.NUMBER_SIZE)
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(cx - nsize.x / 2, y + 50 - nsize.y / 2), msb.NUMBER_SIZE, 0,
                    rl.Color(255, 255, 255, number_a))

  def _draw_stop_sign(self, rect: rl.Rectangle) -> None:
    """HL-FEAT(stop-sign): the octagon right of the MAX box; hidden while an alert owns the screen, like the box. Each triangle
    is drawn in both windings (raylib culls one of them)."""
    state = self._stop_sign
    if state is None or not self._can_draw_top_icons:
      return
    cx, cy = rect.x + ssi.CX, rect.y + ssi.CY
    solid = state == ssi.SOLID
    pts = [rl.Vector2(x, y) for x, y in ssi.octagon(cx, cy, ssi.R)]
    centre = rl.Vector2(cx, cy)
    fill = rl.Color(*ssi.RED, 235) if solid else rl.Color(0, 0, 0, 120)
    edge = rl.Color(255, 255, 255, 230) if solid else rl.Color(*ssi.RED, 255)
    for i in range(8):
      a, b = pts[i], pts[(i + 1) % 8]
      rl.draw_triangle_fan([centre, a, b], 3, fill)
      rl.draw_triangle_fan([centre, b, a], 3, fill)
      rl.draw_line_ex(a, b, 3, edge)
    size = measure_text_cached(self._font_bold, ssi.LABEL, ssi.LABEL_SIZE)
    rl.draw_text_ex(self._font_bold, ssi.LABEL, rl.Vector2(cx - size.x / 2, cy - size.y / 2), ssi.LABEL_SIZE, 0,
                    rl.Color(255, 255, 255, 255) if solid else rl.Color(*ssi.RED, 255))

  def _draw_stop_caption(self, rect: rl.Rectangle) -> None:
    """HL-FEAT(stop-sign): the hold caption, one line in a dark pill at the top centre; hidden while an alert owns the screen."""
    text = self._stop_caption
    if text is None or not self._can_draw_top_icons:
      return
    size = measure_text_cached(self._font_semi_bold, text, ssi.CAPTION_SIZE)
    w, h = size.x + 2 * ssi.CAPTION_PAD_X, size.y + 2 * ssi.CAPTION_PAD_Y
    x, y = rect.x + (rect.width - w) / 2, rect.y + ssi.CAPTION_Y
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.5, 8, rl.Color(0, 0, 0, 170))
    rl.draw_text_ex(self._font_semi_bold, text, rl.Vector2(x + ssi.CAPTION_PAD_X, y + ssi.CAPTION_PAD_Y), ssi.CAPTION_SIZE, 0,
                    rl.Color(255, 255, 255, 240))

  def _draw_truck_room(self, rect: rl.Rectangle) -> None:
    """HL-FEAT(truck-room-icon): under Blendful's box, on the side the car is pushed to; hidden while an alert owns the screen, like the box."""
    if self._truck_room is None or not self._can_draw_top_icons:
      return
    side, k = self._truck_room
    x, y = tri.position(rect.x, rect.y, rect.width, side)
    rl.draw_texture_ex(self._truck_room_textures[side], rl.Vector2(x, y), 0.0, 1.0, rl.Color(255, 255, 255, int(255 * k)))

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self._draw_max_speed(rect)
    self._draw_truck_room(rect)  # HL-FEAT(truck-room-icon)
    self._draw_stop_sign(rect)  # HL-FEAT(stop-sign): right of the box, under the blind-spot glyphs
    self._draw_stop_caption(rect)  # HL-FEAT(max-speed-badge): before the blind-spot glyphs, which draw on top
    self.blind_spot_indicators.render(rect)
