"""HL-FIX(lkas-button): the car's camera in front of the test rig.

The steering-assist button is wired to the car's camera; openpilot reads a press from the frame the camera sends for it
(LKAS_HUD, 0x412 on bus 2). Camera models that send the car's own bytes, and the real carstate (opendbc, a real
Highlander CarInterface) that turns them into the button events the rig's MADS gets.

What the camera does, as logged (routes 000001e2 and 000001e3, 2026-12-25, cruise engaged):
  - a press switches its lane tracing on or off, and it sends the new look at once; otherwise one frame every 1.01 s;
  - on: standby with the "on" pulse for 6.0 s (or straight to active); off: its off look, no lane lines;
  - with cruise engaged it goes active about 4.2 s after the on-press, gives up 2.0 s later (the panda blocks its
    steering) and then stays in its fault look until the next press, which only clears it: the off look again.
"""
from opendbc.car.toyota.tests.test_toyota_lkas_button import (
  ACTIVE, ACTIVE_PULSE, FAULT, FAULT_BEEP, OFF, STANDBY, STANDBY_PULSE, LkasButtonHarness,
)
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.mads.tests.lkas_button_rig import Rig

PERIOD = 1.01         # s between frames when nothing changes
PULSE_S = 6.0         # the "on" pulse after an on-press
ACTIVE_AFTER = 4.2    # s from the on-press to the camera's own active state, with cruise engaged
GIVES_UP_AFTER = 2.0  # s it stays active before it gives up
BEEP_S = 1.0          # its two beeps ride on the first second of the fault look


class Camera:
  """The camera's side of the button. gives_up: it goes active and gives up after an on-press (cruise engaged)."""

  def __init__(self, on=False, gives_up=True):
    self.gives_up = gives_up
    self.state = "standby" if on else "off"
    self.t_on = self.t_active = self.t_fault = -1e9
    self.next = 0.0
    self.sent: list[tuple[float, str]] = []

  def _look(self, t) -> str:
    pulse = t - self.t_on < PULSE_S - 1e-9
    if self.state == "off":
      return OFF
    if self.state == "standby":
      return STANDBY_PULSE if pulse else STANDBY
    if self.state == "active":
      return ACTIVE_PULSE if pulse else ACTIVE
    return FAULT_BEEP if t - self.t_fault < BEEP_S - 1e-9 else FAULT

  def _send(self, t) -> str:
    self.next = t + PERIOD
    self.sent.append((round(t, 2), self._look(t)))
    return self.sent[-1][1]

  def press(self, t) -> str:
    """The driver's press: lane tracing on or off, and the frame for it at once."""
    if self.state == "off":
      self.state, self.t_on = "standby", t
    else:
      self.state, self.t_on = "off", -1e9
    return self._send(t)

  def tick(self, t) -> str | None:
    """Its own moves and its once-a-second frame; None when it sends nothing at t."""
    changed = False
    if self.gives_up and self.state == "standby" and t - self.t_on >= ACTIVE_AFTER - 1e-9:
      self.state, self.t_active, changed = "active", t, True
    elif self.state == "active" and t - self.t_active >= GIVES_UP_AFTER - 1e-9:
      self.state, self.t_fault, changed = "fault", t, True
    if changed or t >= self.next - 1e-9 or (self.sent and self._look(t) != self.sent[-1][1]):
      return self._send(t)
    return None


class LoggedCamera:
  """A logged stretch of the camera's frames, (seconds, frame, a press?), played back from t0 with its own timing."""

  def __init__(self, frames, t0):
    self.frames = [(t0 + t - frames[0][0], data, pressed) for t, data, pressed in frames]
    self.i = 0

  def press(self, t):
    raise AssertionError("a logged stretch has its own presses")

  def tick(self, t) -> str | None:
    if self.i < len(self.frames) and t >= self.frames[self.i][0] - 1e-9:
      self.i += 1
      return self.frames[self.i - 1][1]
    return None

  @property
  def done(self) -> bool:
    return self.i >= len(self.frames)


class Road:
  """The rig in Drive with the car's camera and the real carstate in front of it: a press is what carstate counts."""

  def __init__(self, camera=None, v_ego=10.7, **rig):
    self.rig = Rig(gear="drive", **rig)
    self.rig.v_ego = v_ego
    self.camera = camera or Camera()
    self.car = LkasButtonHarness()
    self.counted: list[float] = []  # when carstate counted a press

  def step(self, press=False):
    t = self.rig.t + DT_CTRL
    data = self.camera.press(t) if press else self.camera.tick(t)
    if self.car.cycle(data):
      self.rig.press_next = True
      self.counted.append(round(t, 2))
    self.rig.step()

  def to(self, t):
    while self.rig.t < t - 1e-9:
      self.step()
    return self

  def go(self, seconds):
    return self.to(self.rig.t + seconds)

  def press(self, settle=0.0):
    self.step(press=True)
    return self.go(settle)

  def cruise(self, on=True):
    """openpilot's own (cruise) engagement, as with ACC set."""
    S = log.SelfdriveState.OpenpilotState
    self.rig.state_machine.state = S.enabled if on else S.disabled
    return self

  @property
  def on(self) -> bool:
    return bool(self.rig.mads.enabled)

  @property
  def steering(self) -> bool:
    return bool(self.rig.mads.active)
