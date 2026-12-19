"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(startup-rail): the state behind the onroad startup rail. Pure Python on purpose:
no pyray, no ui_state, no cereal, so it runs under pytest on the Mac and on the device.

r42: two step lists, chosen once per drive from the dock state latched at ignition. With the eGPU
dock the rail narrates the big-model load; without it the small model is the long step. Both end
on the audio: micd and soundd light when the kernel reports their capture / playback stream
running, which on this device comes 38-55 s into a boot (HL-FIX(audio-retry), 2026-10-09).

Six segments, each a REAL milestone of this device's boot (measured on routes 000000f0/ed,
seconds after ignition): cameras up ~1 s, selfdrived up ~6 s, modeld's main loop ~15-18 s,
big model loaded on the eGPU ~34-37 s, small model loaded ~37-40 s, first big-model frame
right after. Nothing here is a timer pretending to be progress. "ready" needs the first
modelV2 frame that came from the big model, the same edge as the Ready To Drive alert.

The rail doubles as a health strip: a process the manager expects to be running but which
is not shows "<name> not running" in the fault colour. The manager in this tree does not
restart a crashed onroad process, so that normally stays up until the next ignition.
"""
import glob
import re
from dataclasses import dataclass, field
from enum import Enum

# the steps, in boot order. Process steps light when the manager reports that process running this
# session (or not scheduled at all, e.g. maneuver/joystick dev modes); the processes themselves come up within ~2 s on this device, so on a good boot they are
# already lit when the camera page appears. They are here because they have failed before (r20:
# plannerd crash-looped): the strip then stalls on "starting plannerd" and goes amber.
PROCESS_STEPS = (
  ("cameras", "cameras"),
  ("card", "card"),
  ("selfdrived", "selfdrived"),
  ("plannerd", "plannerd"),
  ("controlsd", "controlsd"),
)
# the audio comes last on this device: the DSP is usable 38-55 s into a boot, after the models
AUDIO_STEPS = (
  ("micd", "micd"),                       # capture stream running (micd opened the mic)
  ("soundd", "soundd"),                   # playback stream running (soundd opened the speaker): alerts are audible
)
STEPS = PROCESS_STEPS + (                 # with the eGPU dock
  ("modeld", "modeld"),                   # modeld's main loop, i.e. the ChestnutLoading / bigModelLoading edge
  ("bigmodel", "big model"),              # the long one: big model into the eGPU, ~20 s (elapsed counter shown)
  ("smallmodel", "small model"),
  ("model", "first frame"),               # both models in; waiting for the first big-model frame
) + AUDIO_STEPS
STEPS_NO_DOCK = PROCESS_STEPS + (         # without it: modeld loads only the small model
  ("smallmodel", "small model"),          # modeld up to its first small-model frame (elapsed counter shown)
) + AUDIO_STEPS
MODEL_CHAIN = frozenset(k for k, _ in STEPS if k not in {a for a, _ in AUDIO_STEPS})
# steps that can take tens of seconds show an elapsed counter beside the label
TIMED_STEPS = {id(STEPS): frozenset({"bigmodel", "micd", "soundd"}),
               id(STEPS_NO_DOCK): frozenset({"smallmodel", "micd", "soundd"})}
# labels are bare names: the breathing segment already says "in progress", and short words let the
# rotated text run at 26 px inside the 240 px panel (road test 2026-10-07: verbs made it unreadable)
SEGMENTS = len(STEPS)
LABELS = tuple(label for _, label in STEPS)
BIG_MODEL_STEP = [k for k, _ in STEPS].index("bigmodel")   # the lit count during which the big-model counter shows
# manager process names per process step. The modeld step is deliberately NOT here: its process is
# up at +1.2 s but its main loop (the python/tinygrad import) takes until +15-18 s, which is what
# "starting modeld" should narrate, so that step keys on the loading edge below.
STEP_PROCESSES = {"card": ("card",), "selfdrived": ("selfdrived",), "plannerd": ("plannerd",), "controlsd": ("controlsd",)}
READY_HOLD_S = 2.5     # how long the green "ready" stays before fading when no model names are known
READY_WORD_S = 2.0     # with model names: "ready" first, then the drum turns through the loaded models
MODEL_NAME_S = 2.0     # ... each model name this long, then the rail fades
MODEL_TAGS = ("big", "small")   # the drum says which slot each name fills: "big Cinque Terre V2", "small CD210"
FAILED_HOLD_S = 5.0    # how long an amber big-model message stays before fading
DEAD_PROCESS_DEBOUNCE_S = 0.5   # one managerState period: filters the start()->is_alive() frame of a launch
# only processes the drive depends on are worth an amber strip for the rest of the drive (the manager
# in this tree never restarts a crashed one); helpers like mapd/uploaders/sunnylink are left to their
# own alerts. Display names keep the strip readable in a 240 px panel.
CRITICAL_PROCESSES: dict[str, str] = {
  "camerad": "camerad", "sensord": "sensord", "pandad": "pandad", "card": "card",
  "modeld": "modeld", "modeld_tinygrad": "modeld", "dmonitoringmodeld": "dmonitoringd", "dmonitoringd": "dmonitoringd",
  "selfdrived": "selfdrived", "controlsd": "controlsd", "plannerd": "plannerd", "radard": "radard",
  "locationd": "locationd", "calibrationd": "calibrationd", "paramsd": "paramsd", "torqued": "torqued", "lagd": "lagd",
  # a dead micd/soundd raises processNotRunning too, which blocks engagement for the drive
  "micd": "micd", "soundd": "soundd",
}

# r71: comma #39317 ("mici: move side panel to the left", in sunnypilot sync #2094) moved the confidence ball off its
# right side panel ONTO the camera view's right edge (ConfidenceBall: 10 px margin + 32 px dot), the panel to the left.
# The fork's right-hand overlays (eGPU badge + temps, the long indicator corner, the rail's right end) measure from
# the left edge of that lane, which is where the old right side panel began, so they keep their place beside the ball.
BALL_LANE_PX = 42

# GPU badge look per ui_state.ChestnutState value, kept here (pure) so it is testable and never
# touches pyray's colour constants, which are plain tuples in this raylib and have no .r/.g/.b
# (that exact mistake would kill the UI process on the first onroad frame). (bg rgb, fg rgb, breathe)
# HL-FEAT(egpu-quiet) r89: the two bad states are RED with white text (the owner: "eGPU broken should be red"; amber before).
# The onroad badge only; the home pill (HOME_BADGE_STYLE) and the startup strip keep their own colours.
BADGE_STYLE: dict[str, tuple[tuple[int, int, int], tuple[int, int, int], bool]] = {
  "loading": ((72, 72, 72), (255, 255, 255), True),
  "active": ((0, 255, 38), (0, 0, 0), False),
  "uncompiled": ((228, 42, 42), (255, 255, 255), False),
  "failed": ((228, 42, 42), (255, 255, 255), False),
}

# r51: the home/boot screen's eGPU status, drawn in place of upstream's three chestnut PNGs
# (icons_mici/chestnut{,_green,_orange}.png, which read "GPU") so the offroad screen says eGPU like
# the onroad badge -- drawn rather than re-cut PNGs so no new binary asset is needed. Same colours as
# the PNGs: white breathing while loading, green ready, orange with a bang on a failure. Keyed by
# ui_state.ChestnutState value: (bg rgb, fg rgb, breathe, bang). Absent (disconnected) = hidden.
HOME_BADGE_TEXT = "eGPU"
HOME_BADGE_STYLE: dict[str, tuple[tuple[int, int, int], tuple[int, int, int], bool, bool]] = {
  "loading": ((255, 255, 255), (20, 20, 20), True, False),
  "ready": ((0, 255, 38), (20, 20, 20), False, False),
  "active": ((0, 255, 38), (20, 20, 20), False, False),
  "uncompiled": ((255, 175, 3), (20, 20, 20), False, True),
  "failed": ((255, 175, 3), (20, 20, 20), False, True),
}


_PCM_STATUS = re.compile(r"/pcm\d+([pc])/sub\d+/status$")


def audio_streams_running(root: str = "/proc/asound") -> tuple[bool, bool]:
  """(capture, playback): whether any ALSA capture / playback substream is RUNNING, i.e. micd / soundd
  hold an open, started stream. The kernel's own state, so it is right after a UI restart too. Never
  raises: no /proc (PC, tests) reads as nothing running."""
  capture = playback = False
  for path in glob.glob(f"{root}/card*/pcm*/sub*/status"):
    m = _PCM_STATUS.search(path)
    if m is None:
      continue
    try:
      with open(path) as f:
        running = "RUNNING" in f.read()
    except OSError:
      continue
    if running and m.group(1) == "c":
      capture = True
    elif running:
      playback = True
  return capture, playback


def short_model_name(display_name: str) -> str:
  """'Cinque Terre Model V2 (September 08, 2026)' -> 'Cinque Terre V2': the date and the word
  'Model' carry nothing in a 240 px rotated label."""
  name = re.sub(r"\s*\(.*?\)", "", display_name or "")
  name = re.sub(r"\bModel\b", "", name)
  return re.sub(r"\s+", " ", name).strip()


# HL-FEAT(startup-rail) r76: Default slots get their built-in names, runner-matched (the owner 2026-12-09)
def resolve_model_names(dock: bool, big_bundle_name: str | None, small_bundle_name: str | None,
                        default_big: str, default_small: str) -> tuple[str, str]:
  """(big, small) names for the ready drum, matched to the ONE model runner the manager starts
  (process_config.py: stock modeld under is_stock_model, modeld_tinygrad under is_tinygrad_model, keyed on
  the bundle in the slot the dock state selects, with no cross-slot fallback). A slot with no bundle
  ("Default" on the Models page) is None or "" here; the default_* names are the built-in models' display
  names ("Fairy Tale Model v1.1 (Default)", "Crumbly Cheddar (Default)"), passed in so this stays pure.

  (a) dock, no big bundle -> (default_big, default_small): the eGPU slot on Default puts the STOCK runner
      up, which loads the built-in big model onto the card and the built-in small model as its fallback
      standby (modeld.py: small_model is always built when CHESTNUT). It never reads the model manager's
      slots, so the small slot's pick (Smoked Cheddar on 2026-12-09) is NOT running and must not be named.
      This is the boot the owner saw on 2026-12-09: the drum said only "small Smoked Cheddar" and no big name,
      because the empty eGPU slot read as "" and was dropped.
  (b) dock, a big bundle -> (big bundle name, small bundle name or default_small): a sunnypilot bundle on
      the eGPU slot puts the tinygrad runner up with that bundle as the big side and the small slot's
      bundle as its small side (modeld_v2.py: ModelState(chestnut=False) reads the qcom slot). An empty
      small slot under a big bundle is transient: the models manager queues the Crumbly Cheddar bundle
      into it (models/manager.py main_thread: DEFAULT_MODEL_REF whenever the chestnut slot is set and
      the qcom slot is None, 1 Hz, needs the catalog), and until that lands modeld_v2 asserts on the empty
      slot (it has no built-in pkl of its own), so the default_small label is the only honest one.
      INHERITED, NOT FIXED HERE (r76 review): in that same window a dock that enumerates AFTER the onroad
      edge leaves the manager's one-shot runner choice on the empty qcom slot (helpers.get_active_model_runner
      caches ModelRunnerTypeCache for the session, cleared at the edge and recomputed in the same tick) =
      the STOCK runner, whose cable heuristic (modeld.py: "a cable is a chestnut on its way") loads the
      built-in big; its first frame is big=True, so the rail reads the slots with dock=True and this case
      names the eGPU bundle while Fairy Tale drives. Pre-r76 showed the same big tag and no small tag, so
      r76 only improves the small tag there. To make "runner-matched" literal, a later cut can take the
      runner the manager actually launched (ui_state.active_runner_tinygrad, from ModelRunnerTypeCache,
      refreshed every 0.2 s) and return (default_big, default_small) whenever it is stock.
  (c) no dock -> ("", small bundle name or default_small): the dock state selects the small slot, so
      the eGPU slot's pick is not running whatever it holds, and the big tag stays empty (the drum drops
      it). The small slot's bundle runs on the tinygrad runner; a Default small slot puts the stock runner
      up with the built-in small, hence default_small."""
  small = small_bundle_name or default_small
  if not dock:
    return "", small
  if not big_bundle_name:
    return default_big, default_small
  return big_bundle_name, small


class RailMode(Enum):
  HIDDEN = "hidden"       # offroad: draw nothing, forget everything
  STARTING = "starting"
  READY = "ready"
  FAILED = "failed"       # big model failed, not compiled, or never attempted
  FAULT = "fault"         # a process the manager expects is not running


@dataclass(frozen=True)
class RailInputs:
  t: float                        # monotonic seconds
  started: bool                   # onroad
  chestnut_present: bool          # dock attached this session
  camera_seen: bool               # a road camera frame arrived this session
  selfdrive_seen: bool            # selfdriveState arrived this session
  big_model_loading: bool         # bigModelLoading event / ChestnutLoading param
  chestnut_active: bool | None    # ChestnutActive param: None until modeld writes it
  chestnut_failed: bool           # ui_state says the big model failed
  model_big_seen: bool            # a modelV2 frame with big=True arrived this session
  model_small_seen: bool = False  # a modelV2 frame with big=False arrived this session
  chestnut_uncompiled: bool = False  # dock present but no compiled big model
  dead_process: str | None = None  # a process that should be running but is not (debounced)
  model_names: tuple[str, ...] = ()  # (big, small) display names, "" for an unknown slot; the drum shows
                                     # "big <name>" then "small <name>" after "ready"
  procs_ok: frozenset[str] = frozenset()  # manager process names running, or not scheduled this session (dev modes
                                          # swap plannerd/controlsd out; an unscheduled step must not stall the strip)
  mic_running: bool = False               # an ALSA capture stream is running (micd)
  speaker_running: bool = False           # an ALSA playback stream is running (soundd)


@dataclass(frozen=True)
class RailState:
  mode: RailMode
  lit: int                        # segments lit, 0..SEGMENTS
  label: str
  elapsed_s: float | None         # seconds spent in the current step, only for the long steps (TIMED_STEPS)
  visible: bool                   # draw it (before the widget's own fade)
  segments: int = field(default=SEGMENTS)   # how many segments this drive's step list has


class DeadProcessTracker:
  """Debounces the manager's 'should be running but is not' set, keeps only the drive-critical
  processes, and returns the display name of the one dead longest."""

  def __init__(self):
    self._since: dict[str, float] = {}

  def reset(self) -> None:
    self._since.clear()

  def update(self, missing: set[str], t: float) -> str | None:
    missing = {m for m in missing if m in CRITICAL_PROCESSES}
    for name in list(self._since):
      if name not in missing:
        del self._since[name]
    for name in missing:
      self._since.setdefault(name, t)
    dead = [(since, name) for name, since in self._since.items() if t - since >= DEAD_PROCESS_DEBOUNCE_S]
    return CRITICAL_PROCESSES[min(dead)[1]] if dead else None


class StartupPhases:
  def __init__(self):
    self._segments = SEGMENTS   # survives reset(): the fade-out after ignition-off draws this drive's count
    self.reset()

  def reset(self) -> None:
    self._done: set[str] = set()
    self._lit = 0
    self._loading_seen = False
    self._step_t: float | None = None
    self._ready_t: float | None = None
    self._failed_t: float | None = None

  def _hold(self, start_attr: str, t: float, hold_s: float) -> bool:
    if getattr(self, start_attr) is None:
      setattr(self, start_attr, t)
    return t - getattr(self, start_attr) < hold_s

  def _satisfied_now(self, i: RailInputs) -> set[str]:
    """Steps whose signal is present in THIS frame; latched into _done by update()."""
    done = set()
    if i.camera_seen:
      done.add("cameras")
    for step, names in STEP_PROCESSES.items():
      if any(n in i.procs_ok for n in names):
        done.add(step)
    if i.selfdrive_seen:
      done.add("selfdrived")               # a selfdriveState message is stronger proof than the 2 Hz manager list
    if i.big_model_loading:
      self._loading_seen = True
    if self._loading_seen:
      done.add("modeld")                   # modeld is in its main loop once it raises the loading flag
      if i.chestnut_active is True:
        done.add("bigmodel")
      if not i.big_model_loading:
        done |= {"bigmodel", "smallmodel"}   # loading ended: the big model is in and the small one too
    if i.model_big_seen:
      done |= MODEL_CHAIN                  # the first big frame proves the model chain (not the audio)
    if i.model_small_seen and not i.chestnut_present:
      done |= {k for k, _ in PROCESS_STEPS} | {"smallmodel"}   # no dock: the first small frame proves the chain
    if i.mic_running:
      done.add("micd")
    if i.speaker_running:
      done.add("soundd")
    return done

  def update(self, i: RailInputs) -> RailState:
    if not i.started:
      self.reset()
      return RailState(RailMode.HIDDEN, 0, "", None, False, self._segments)
    steps = STEPS if i.chestnut_present else STEPS_NO_DOCK
    n = self._segments = len(steps)

    # milestones latch: a stale or missing message never un-lights a segment. lit counts the steps
    # satisfied in ORDER from the bottom, so a step that never happens stalls the strip on its label.
    self._done |= self._satisfied_now(i)
    lit = 0
    for key, _ in steps:
      if key not in self._done:
        break
      lit += 1
    if lit != self._lit:
      self._lit = lit
      self._step_t = i.t

    # a dead process is the most specific story at any point (modeld dying mid-load would otherwise
    # leave the elapsed counter climbing forever; after ready it also flips the chestnut to failed)
    if i.dead_process:
      self._ready_t = None       # re-arm the ready hold in case it ever comes back
      self._failed_t = None
      return RailState(RailMode.FAULT, lit, f"{i.dead_process} not running", None, True, n)

    # with the dock: the big model failing, not being compiled, or never being attempted beats the milestones
    if i.chestnut_present:
      if i.chestnut_failed or (self._loading_seen and i.chestnut_active is False):
        return RailState(RailMode.FAILED, lit, "big model failed", None, self._hold("_failed_t", i.t, FAILED_HOLD_S), n)
      if i.chestnut_uncompiled or (i.model_small_seen and not self._loading_seen):
        return RailState(RailMode.FAILED, lit, "big model not loaded", None, self._hold("_failed_t", i.t, FAILED_HOLD_S), n)
    self._failed_t = None

    if lit >= n:
      # "ready", then the drum turns through the loaded models (this replaced the Ready To Drive
      # pop-up's model list, 2026-10-05), then the rail fades
      names = tuple(f"{tag} {name}" for tag, name in zip(MODEL_TAGS, map(short_model_name, i.model_names), strict=False) if name)
      if not names:
        return RailState(RailMode.READY, lit, "ready", None, self._hold("_ready_t", i.t, READY_HOLD_S), n)
      visible = self._hold("_ready_t", i.t, READY_WORD_S + MODEL_NAME_S * len(names))
      dt = i.t - self._ready_t
      label = "ready" if dt < READY_WORD_S else names[min(len(names) - 1, int((dt - READY_WORD_S) / MODEL_NAME_S))]
      return RailState(RailMode.READY, lit, label, None, visible, n)

    key, label = steps[lit]
    elapsed = (i.t - self._step_t) if (key in TIMED_STEPS[id(steps)] and self._step_t is not None) else None
    return RailState(RailMode.STARTING, lit, label, elapsed, True, n)
