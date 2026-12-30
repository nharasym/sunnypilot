"""
HL-FEAT(status-drum): the top-right corner of the comma four's driving screen as a drum of problems.

The corner used to hold the eGPU badge alone, and egpu_display.py keeps it empty in normal driving. It is now a slot that any
"something is wrong" item can use, so no second always-there icon is needed (owner's call: show something only for a bad
state). The eGPU badge is one item, by its own unchanged rules; the home tunnel being down is another; road weather
lookups being paused (the month's allowance) is a third; a fault of the dash cam recorder (HL-FEAT(rear-camera)) is a fourth.

  no item     the corner is empty
  one item    it sits there, as the eGPU badge always did
  two or more the drum turns every DWELL_S: the one showing slides left and fades out, the next comes in from the right,
              like the model names on the startup rail; dots at the bottom centre show how many and which one is up

Items keep the order the HUD gives them (the eGPU first). An item that goes away while it is up is replaced at once, with no
slide: nothing is left to slide out. Pure (no raylib), so the gate tests it directly; hud_renderer.py draws.
"""
from dataclasses import dataclass

EGPU, TUNNEL, WEATHER = "egpu", "tunnel", "weather"   # WEATHER: HL-FEAT(road-weather), lookups are paused
REAR = "rear"       # HL-FEAT(rear-camera): the dash cam recorder has a fault

DWELL_S = 4.0       # how long one item stays up while others wait
SLIDE_S = 0.3       # the startup rail's drum timing
SLIDE_PX = 24.0     # shorter than the rail's 40: the slot is narrow and the speed strip is its left neighbour
DRUM_W = 116.0      # the slot, from the confidence ball's lane leftwards to 5 px short of the speed strip (the badge alone was ~75)
DOT_R = 2.5
DOT_GAP = 9.0
DOT_Y = 92.0        # dots' centre line: under the badge (centre y 40) and its one text line


@dataclass(frozen=True)
class DrumView:
  draws: tuple[tuple[str, float, float], ...] = ()   # (item, x offset in px, opacity factor); the leaving item comes first
  count: int = 0
  index: int = 0


class Drum:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.cur: str | None = None
    self.prev: str | None = None
    self.shown_at = 0.0
    self.turn_at: float | None = None

  def update(self, active, now: float) -> DrumView:
    """active: the items that want the corner this frame, in display order. now: a monotonic clock."""
    active = tuple(dict.fromkeys(active))
    if not active:
      self.reset()
      return DrumView()
    if self.cur not in active:
      self.cur, self.prev, self.shown_at, self.turn_at = active[0], None, now, None
    elif len(active) > 1 and now - self.shown_at >= DWELL_S:
      nxt = active[(active.index(self.cur) + 1) % len(active)]
      self.prev, self.cur, self.shown_at, self.turn_at = self.cur, nxt, now, now

    p = 1.0
    if self.turn_at is not None:
      p = min(1.0, max(0.0, (now - self.turn_at) / SLIDE_S))
      if p >= 1.0 or self.prev not in active:
        self.prev, self.turn_at, p = None, None, 1.0
    draws: list[tuple[str, float, float]] = []
    if self.prev is not None and p < 1.0:
      draws.append((self.prev, -p * SLIDE_PX, 1.0 - p))
    draws.append((self.cur, (1.0 - p) * SLIDE_PX, p))
    return DrumView(tuple(draws), len(active), active.index(self.cur))


def dot_centres(count: int, cx: float) -> list[float]:
  """x of each dot, the row centred on cx. No dots for fewer than two items."""
  if count < 2:
    return []
  first = cx - (count - 1) * DOT_GAP / 2
  return [first + i * DOT_GAP for i in range(count)]
