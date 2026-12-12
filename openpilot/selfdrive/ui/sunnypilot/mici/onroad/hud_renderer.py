"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time  # HL-FEAT(bsm-hold): the hold's clock (monotonic; ruff bans time.time, rl.get_time() needs a window)
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer, WHEEL_SIZE
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.blind_spot_hold import BSM_HOLD_S, HeldFlag  # HL-FEAT(bsm-hold)
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.startup_phases import BADGE_STYLE, BALL_LANE_PX
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

ThermalStatus = log.DeviceState.ThermalStatus

# HL-FEAT(egpu-temp): GPU + CPU temp readout under the onroad GPU badge. The badge's
# color keeps meaning STATE (green=active, amber=uncompiled/failed, grey=loading) — the
# thermal zone is encoded in the temp TEXT color instead, so amber never becomes ambiguous
# ("hot" vs "failed").
# Layout (user-picked): a narrow right-aligned column under the badge — the GPU value first,
# under the badge it belongs to, CPU beneath. The right blind-spot indicator occupies this corner from
# rect.y+100 down (blind_spot_indicators.py BLIND_SPOT_Y_OFFSET) and renders AFTER the HUD,
# and the second line's ink reaches past y+100, so the CPU line is skipped while that
# indicator is showing — a whole number missing beats a half-covered one.
# Zones — GPU: amber 85 (early warning), red 100 = the point where upstream's chestnut
# status (system/hardware/chestnut/status.py) declares the card overheated and raises
# Offroad_ChestnutOverheated, so the HUD color agrees with the device's own alerting. CPU: no thresholds of our own — color straight off
# deviceState.thermalStatus, the verdict hardwared already publishes, so the number goes
# amber/red exactly when the device itself begins throttling and engagement gets gated.
# (Do NOT re-derive these from hardwared.THERMAL_BANDS: those min_temp values are the
# step-DOWN exits of a hysteresis machine, not entry points — reading them as entry
# thresholds paints red at 99C while thermalStatus is still ok and nothing is throttling.)
_TEMP_FONT_SIZE = 20   # 26 (r45) -> 22 (r48) -> 18 (r49) -> 20 (r50): 18 was a hair too small
_TEMP_LINE_H = 22  # line advance; the scaled 20px box is ~23px tall, digits ink ~15px
_GPU_AMBER_C = 85
_GPU_RED_C = 100
# GDDR junction runs hotter than the hotspot by design: the Oct 15-18 trip plateaued at 84-86 degC on an 8 h day
# with the card's own alert at 95, so amber/red sit just under that (HL-FEAT(egpu-temp) r48)
_GPU_MEM_AMBER_C = 90
_GPU_MEM_RED_C = 95

# HL-FEAT(gpu-badge): the chestnut state used to be upstream's chestnut PNG, relocated to the
# top band and held permanently (formerly egpu-icon-persist, r17-r31). It is now a rounded word
# badge "GPU" in the same place, in the look the owner picked from a concept video on 2026-10-04:
# grey and breathing while the big model loads, green once it runs on the card, amber when
# uncompiled or failed. Same state source as before (ui_state.chestnut_state), same alert-band
# rule, same anchor (right edge, DMoji centreline); the badge is ~30 px tall against the icon's
# 37, so the temp lines under it sit ~4 px higher than before. Colours come from BADGE_STYLE in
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
# blind_spot_showing() by the two things that hide behind the right glyph: the CPU temp line below and the bottom-right long
# indicator (long_indicator.py). One predicate, so glyph drawn <=> CPU line hidden <=> long indicator hidden by construction, and
# both come back only once the glyph is fully gone (the long indicator used to read the raw carState flag and crossfaded back under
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


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicatorsSP()  # HL-FEAT(bsm-hold): the held glyphs
    self._sp_engaged: bool = False
    self._badge_h = 0.0  # HL-FEAT(gpu-badge): set when drawn; the temps hang off its bottom edge
    self._turn_intent = TurnIntentSP()  # HL-FEAT(lane-change-arrow)

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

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
    style = BADGE_STYLE.get(ui_state.chestnut_state.value)
    if style is None:            # DISCONNECTED / READY: nothing to show, like the icon before
      return
    (bg_r, bg_g, bg_b), (fg_r, fg_g, fg_b), breathe = style
    opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0)) if breathe else 1.0
    a = int(255 * opacity)

    text = "eGPU"  # r49: the owner wants the badge and the temp line to say eGPU
    size = measure_text_cached(self._font_bold, text, _BADGE_FONT_SIZE)
    badge_w, badge_h = size.x + 2 * _BADGE_PAD_X, size.y + 2 * _BADGE_PAD_Y
    self._badge_h = badge_h
    # vertically centred on the DMoji centreline (rect.y + 40), right edge 10 px left of the confidence ball's lane
    # (r71: the ball now rides the camera's right edge, BALL_LANE_PX; before, the camera ended where the lane begins)
    x, y = rect.x + rect.width - ball_lane_px() - 10 - badge_w, rect.y + 40 - badge_h / 2
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, badge_w, badge_h), 0.45, 8, rl.Color(bg_r, bg_g, bg_b, a))
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(x + _BADGE_PAD_X, y + _BADGE_PAD_Y), _BADGE_FONT_SIZE, 0,
                    rl.Color(fg_r, fg_g, fg_b, a))
    self._draw_temps(rect)

  def _draw_temps(self, rect: rl.Rectangle) -> None:
    # HL-FEAT(egpu-temp): GPU metrics only flow while the big model is actually running on
    # the card (modeld gates the SMU read on that), so gate on ACTIVE + a live publisher +
    # a real reading; tempC is 0 until the first SMU refresh. CPU rides the same gate so the
    # corner stays empty with no dock — deliberate, since the readout belongs to the badge.
    if ui_state.chestnut_state != ChestnutState.ACTIVE or not ui_state.sm.alive['chestnutState']:
      return
    gpu_temp = ui_state.sm['chestnutState'].tempC
    if gpu_temp <= 0:
      return

    # badge bottom edge is its centerline (rect.y+40) plus half its height; both lines
    # right-aligned on the badge's right edge. "GPU" stays on the line even under the badge so the
    # number says what it is (road test 2026-10-05: a bare "56°" read as unlabelled).
    right = rect.x + rect.width - ball_lane_px() - 10  # r71: clear of the confidence ball's lane, like the badge
    y = rect.y + 40 + self._badge_h / 2 + 4
    gpu_color = self._temp_color(gpu_temp >= _GPU_AMBER_C, gpu_temp >= _GPU_RED_C)
    # r48: core on the left, memory on the right, "GPU 75° | 84°"; memory is 0 until its first SMU refresh
    mem_temp = ui_state.sm['chestnutState'].memoryTempC
    if mem_temp > 0:
      mem_color = self._temp_color(mem_temp >= _GPU_MEM_AMBER_C, mem_temp >= _GPU_MEM_RED_C)
      self._draw_temp_pair(right, y, "eGPU", gpu_temp, gpu_color, mem_temp, mem_color)
    else:
      self._draw_temp(right, y, "eGPU", gpu_temp, gpu_color)

    # hottest core, colored by the device's own verdict (see the zone note at the top).
    # HL-FEAT(bsm-hold): skipped while the right blind-spot glyph is drawn, through the HUD's own predicate (the held filter, toggle
    # included) that the long indicator shares; before r80 this read upstream's filter by name through getattr.
    if not ui_state.sm.alive['deviceState']:
      return
    if blind_spot_showing(right=True):
      return
    cpu_temp = max(ui_state.sm['deviceState'].cpuTempC, default=0.0)
    if cpu_temp > 0:
      status = ui_state.sm['deviceState'].thermalStatus
      cpu_color = self._temp_color(status == ThermalStatus.overheated, status == ThermalStatus.critical)
      self._draw_temp(right, y + _TEMP_LINE_H, "CPU", cpu_temp, cpu_color)

  def _temp_color(self, hot: bool, critical: bool) -> rl.Color:
    if critical:
      return rl.Color(255, 66, 66, 230)
    return rl.Color(255, 175, 3, 230) if hot else rl.Color(255, 255, 255, 230)

  def _draw_temp_pair(self, right_x: float, y: float, label: str, left: float, left_color: rl.Color,
                      right: float, right_color: rl.Color) -> float:
    """HL-FEAT(egpu-temp): draw '<label> L° | R°' right-aligned at right_x (core left, memory right); returns its left edge."""
    font, size = self._font_semi_bold, _TEMP_FONT_SIZE
    pieces = [(f"{label} ", None), (f"{round(left)}°", left_color), (" | ", None), (f"{round(right)}°", right_color)]
    widths = [measure_text_cached(font, t, size).x for t, _ in pieces]
    x = right_x - sum(widths)
    cx = x
    for (text, color), w in zip(pieces, widths, strict=True):
      # label and separator stay dim so the eye lands on the numbers; each value carries its own thermal color
      rl.draw_text_ex(font, text, rl.Vector2(cx, y), size, 0, color if color is not None else rl.Color(255, 255, 255, 190))
      cx += w
    return x

  def _draw_temp(self, right_x: float, y: float, label: str, temp: float, color: rl.Color) -> float:
    """HL-FEAT(egpu-temp): draw '<label> NN°' right-aligned at right_x; returns its left edge."""
    label_text, value_text = (f"{label} " if label else ""), f"{round(temp)}°"
    label_w = measure_text_cached(self._font_semi_bold, label_text, _TEMP_FONT_SIZE).x if label_text else 0.0
    value_w = measure_text_cached(self._font_semi_bold, value_text, _TEMP_FONT_SIZE).x
    x = right_x - (label_w + value_w)
    # label stays dim so the eye lands on the numbers; only the value carries the thermal color
    if label_text:
      rl.draw_text_ex(self._font_semi_bold, label_text, rl.Vector2(x, y), _TEMP_FONT_SIZE, 0,
                      rl.Color(255, 255, 255, 190))
    rl.draw_text_ex(self._font_semi_bold, value_text, rl.Vector2(x + label_w, y), _TEMP_FONT_SIZE, 0, color)
    return x

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
