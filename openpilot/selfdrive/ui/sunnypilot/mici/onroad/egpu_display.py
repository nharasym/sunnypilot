"""
HL-FEAT(egpu-quiet): when the comma four's driving screen shows the eGPU at all.

The owner: "could we make it so the eGPU and temps for eGPU only show up if the state we have after startup isn't what we want.
That state is having an online and usable eGPU and running on a big model. if temps are at or above amber we show the temp until next
restart", "eGPU broken should be red", "grey pulsing badge, green for 1 minute and then fade away", "just make the current eGPU temp
data show if they turn amber", and the "no 12 V" line ("thats often my issue when the eGPU fails"). ~35 h of logs never
reached amber (core 78, memory 86 at most), so in normal driving the corner stays empty.

  loading (the big model is starting)       -> grey pulsing badge
  active  (big model on the card)           -> green for ACTIVE_SHOW_S after the first active frame of a start, then a FADE_S fade
                                               to nothing; green again with the temps once a temperature reaches amber
  failed / uncompiled                       -> RED badge until the next start, with one line under it: "no 12 V" when the dock's
    (the card broke or is not compiled)        last trusted power reading was low, else the last temperatures if they had reached
                                               amber, else nothing
  disconnected (no card at the start)       -> r90: that red badge for ACTIVE_SHOW_S, then a FADE_S fade to nothing for the rest
                                               of the drive, like green. Only while there is no line to read under it: "no 12 V"
                                               (a dock that answers without power) and a temperature that has reached amber keep
                                               it red until the next start, so a badge that fades never has a line
The heat latch and the two 1-minute timers reset at every start. Pure: no raylib, no params, so the gate tests it directly.
"""
from dataclasses import dataclass

ACTIVE_SHOW_S = 60.0
FADE_S = 1.0

# amber / red, unchanged from HL-FEAT(egpu-temp) r48: core red 100 = upstream's GPU_TEMP_LIMIT, memory red 95 = MEMORY_TEMP_LIMIT
GPU_AMBER_C, GPU_RED_C = 85.0, 100.0
MEM_AMBER_C, MEM_RED_C = 90.0, 95.0
# upstream's CHESTNUT_POWERED_VOLTAGE (system/hardware/chestnut/status.py, mV); copied, not imported: that module pulls in modeld
# helpers the UI does not need. test_egpu_display pins the two equal.
POWERED_MV = 5000

BROKEN_STATES = ("failed", "uncompiled", "disconnected")
# HL-FEAT(egpu-quiet) r90: ui_state takes the dock's presence at the start edge only, so "disconnected" while started always means
# the drive began with no card. Old news after a minute: this one red state goes quiet the way green does. A card that drops out
# mid-drive reads "failed" there, never this.
NO_CARD_STATE = "disconnected"


@dataclass(frozen=True)
class EgpuView:
  style: str | None = None  # a startup_phases.BADGE_STYLE key ("loading" | "active" | "failed"), None = no badge
  alpha: float = 1.0        # opacity factor of the badge (the 1-minute green and the no-card red fade through this; never with a line)
  line: str | None = None   # None | "temps" | "no12v"


class EgpuDisplay:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    """A new start: forget the heat latch, the last temperatures, the green timer and the no-card timer."""
    self.active_since: float | None = None
    self.no_card_since: float | None = None
    self.hot = False
    self.core_c = 0.0
    self.mem_c = 0.0
    self.power_lost = False

  def update(self, state: str, now: float, temps_live: bool, core_c: float, mem_c: float,
             supply_valid: bool, supply_fault: bool, supply_mv: float) -> EgpuView:
    """state = ui_state.chestnut_state.value while started; temps_live = chestnutState alive with a real core reading;
    supply_* = chestnutState's dock power fields, trusted only when supply_valid = alive AND valid (hardwared's own chestnut_valid).
    The power verdict is the LAST trusted reading: a failed USB read publishes zeros with valid False (ignored), and once the GPU
    stops reporting the message turns invalid too, so a mid-drive 12 V loss is caught in the ~1 s before the GPU's own state goes
    stale (as upstream's status.py catches it) and then kept; a dock still powering up at the start is cleared by the next good one."""
    if supply_valid:
      self.power_lost = bool(supply_fault) or supply_mv < POWERED_MV
    if temps_live and core_c > 0:
      self.core_c, self.mem_c = float(core_c), float(mem_c)
      if core_c >= GPU_AMBER_C or mem_c >= MEM_AMBER_C:
        self.hot = True

    if state == "loading":
      return EgpuView("loading")
    if state == "active":
      if self.active_since is None:
        self.active_since = now
      if self.hot:
        return EgpuView("active", 1.0, "temps")
      shown = now - self.active_since
      if shown < ACTIVE_SHOW_S:
        return EgpuView("active")
      if shown < ACTIVE_SHOW_S + FADE_S:
        return EgpuView("active", 1.0 - (shown - ACTIVE_SHOW_S) / FADE_S)
      return EgpuView()
    if state in BROKEN_STATES:
      line = "no12v" if self.power_lost else "temps" if self.hot else None
      if state == NO_CARD_STATE and line is None:
        # HL-FEAT(egpu-quiet) r90: no card at the start shows for the minute green gets, fades and stays away. A line under it
        # keeps it up ("no 12 V", or the amber latch as it keeps green up) and brings it back, and "failed" / "uncompiled"
        # below never fade, also after this one has
        if self.no_card_since is None:
          self.no_card_since = now
        shown = now - self.no_card_since
        if shown >= ACTIVE_SHOW_S + FADE_S:
          return EgpuView()
        if shown >= ACTIVE_SHOW_S:
          return EgpuView("failed", 1.0 - (shown - ACTIVE_SHOW_S) / FADE_S, line)
      return EgpuView("failed", 1.0, line)
    return EgpuView()

  @staticmethod
  def temp_level(value_c: float, amber_c: float, red_c: float) -> int:
    """0 white, 1 amber, 2 red: the colour of one number on the temperature line."""
    return 2 if value_c >= red_c else 1 if value_c >= amber_c else 0
