"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(bsm-hold): keep the blind-spot glyph lit while the car's radar drops its "vehicle" bit for a moment.
The owner, 2026-12-11: the mirror LED said someone was in the blind spot while the comma's icon had already faded. The Toyota BSM radar
(0x3F6) reports raw 80 ms classification bits with no hold of its own, refreshed every 1 s, and the mici glyph fed them straight
into a 0.15 s fade: every hole of one radar cycle dimmed the icon and every hole over 0.73 s removed it. On the 2026-12-10/11
drives 42 of the 150 left drop-outs were shorter than 1 s, every approaching -> alongside handover among them (24 of 24), and 35 of
the 64 drop-outs under 3 s were full fades. No bit on any logged bus carries the mirror LED's state (buses 0/1/2 scanned: null), so
the hold is rebuilt here from the radar flag.

HeldFlag: held = raw or (now - last_true) < hold_s, with last_true refreshed on every True sample. Time-based, not frame-counted:
the mici panel paces the UI slightly above 60 Hz, so a frame counter would run fast. `now` is the caller's time.monotonic() (ruff
bans time.time; rl.get_time() needs a window; taking the clock as an argument keeps this module free of raylib so the Mac and the
device gate can run it). Precedent: upstream's StatusFade (mici/onroad/status.py) holds the override status 0.3 s the same way
before its fade filter. The held boolean feeds upstream's alpha filters unchanged, so the rise and the exit fade look exactly as
before and only the start of the fade moves hold_s later. UI process only: lane-change blocking, the blind-spot alert and the
approaching chime keep reading the raw carState bits.
"""

# HL-FEAT(bsm-hold): 1.0 s is the radar's own refresh period (41 of the 42 holes it bridges contain no 0x3F6 frame at all) and the
# hold sunnypilot's Enhanced BSM (100 frames) and Auto Lane Change (1 s BSM delay) already use for this signal. On the left it
# bridges all 29 brief dips and 13 of the 35 full fades, and keeps the icon lit one second longer after a car really clears (about
# 70 s per moving hour). After the first drive it is one number: 0.5 s if the linger annoys, 2.0 s if the remaining fades do. r80.
BSM_HOLD_S = 1.0


class HeldFlag:
  """A boolean that stays True for hold_s seconds after its last True sample; one per side."""

  def __init__(self, hold_s: float = BSM_HOLD_S):
    self.hold_s = hold_s
    self._last_true = float('-inf')  # never reported: a fresh flag is released, no phantom hold at a drive's start

  def update(self, raw: bool, now: float) -> bool:
    if raw:
      self._last_true = now
    return raw or (now - self._last_true) < self.hold_s
