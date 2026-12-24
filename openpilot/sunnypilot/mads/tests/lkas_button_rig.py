"""HL-FIX(lkas-button): the test rig for the steering-assist button.

selfdrived's own step() and update_alerts(), compiled from its source (importing selfdrived pulls in camera IPC), around the
real MADS, both real state machines, the real event tables and the real alert manager. The car, the panda's report and
the events selfdrived itself raises are scripted. One frame is 10 ms, as in selfdrived.

Times are seconds since selfdrived started. On the car that is about 4 s after the log starts: startup ends at 6.0 here
(10.0 to 10.3 in the logs), the panda shows the car's safety mode 0.2 s later, and the big model is ready at 12.0 (14.2 to
18.8 in the logs).
"""
import ast
import os
from types import SimpleNamespace
from unittest import mock

from openpilot.cereal import custom, log
from opendbc.car import structs
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine
import openpilot.sunnypilot.mads.mads as mads_module
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
AudibleAlert = log.SelfdriveState.AudibleAlert
ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel

SELFDRIVED = os.path.join(BASEDIR, "openpilot", "selfdrive", "selfdrived", "selfdrived.py")
SOUND = {v: k for k, v in AudibleAlert.schema.enumerants.items()}
NAME_SP = {v: k for k, v in EventNameSP.schema.enumerants.items()}

T_INIT = 6.0    # selfdrived's init: always its 6 s timeout on the car
T_PANDA = 6.2   # the panda reports the car's safety mode
T_MODEL = 12.0  # the big model's load ends
SOUND_S = 1.0   # engage.wav, disengage.wav and refuse.wav are one second long
FAULT = EventName.espDisabled  # refuses entry and is nothing an armed steering assist waits for


def selfdrived_methods(*names):
  with open(SELFDRIVED) as f:
    tree = ast.parse(f.read())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SelfdriveD")
  fns = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  assert len(fns) == len(names), names
  ns = {"ET": ET, "LONGITUDINAL_PERSONALITY_MAP": {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}}
  exec(compile(ast.Module(body=fns, type_ignores=[]), "selfdrived.py", "exec"), ns)
  return [ns[n] for n in names]


class Frame:
  def __init__(self, t, state, enabled, active, alert, events_sp):
    self.t, self.state, self.enabled, self.active = t, state, enabled, active
    self.text, self.text2 = alert.alert_text_1, alert.alert_text_2
    self.sound = SOUND[int(alert.audible_alert)]
    self.alert_type = alert.alert_type
    self.events_sp = events_sp


class SM(dict):
  frame = 0


class Rig:
  step, update_alerts = selfdrived_methods("step", "update_alerts")

  def __init__(self, gear="park", park_brake=None, t_init=T_INIT, t_panda=T_PANDA, t_model=T_MODEL, model_ok=True,
               steering_mode=0, passive=False, brand="toyota"):
    # test_mads_state_machine.py's make_event() replaces entry 0 of the table (lkasEnable) for the rest of its process
    chime = EVENTS_SP[EventNameSP.lkasEnable].get(ET.ENABLE)
    assert chime is not None and chime.audible_alert == AudibleAlert.engage, \
      "the lkasEnable entry of EVENTS_SP was replaced in this process: run this module before test_mads_state_machine, or by itself"
    self.CP = structs.CarParams()
    self.CP.brand = brand
    self.CP.passive = passive
    self.CP_SP = structs.CarParamsSP()
    self.params = SimpleNamespace(get_bool=lambda key: key == "Mads", get=lambda key, **kw: steering_mode)
    self.events, self.events_sp = Events(), EventsSP()
    self.state_machine = StateMachine()
    self.AM = AlertManager()
    self.sm = SM(pandaStates=[])
    self.enabled = self.active = self.initialized = False
    self.personality = log.LongitudinalPersonality.standard
    self.is_metric = False
    self.button_state_tracker = SimpleNamespace(update=lambda CS: None)
    self.CS_prev = structs.CarState()
    with mock.patch.object(mads_module, "Params", lambda: SimpleNamespace(get_bool=lambda key: False)):
      self.mads = ModularAssistiveDrivingSystem(self)

    # the scripted world
    self.t_init, self.t_panda, self.t_model, self.model_ok = t_init, t_panda, t_model, model_ok
    self.gear = gear
    self.park_brake = gear == "park" if park_brake is None else park_brake
    self.door = self.belt_off = self.brake_hold = self.fault = False
    self.brake = False
    self.acc_main = False         # ACC main: off on every start in the logs
    self.v_ego = 0.0
    self.panda_mode = None        # None = follow t_panda; else the safety mode to report
    self.panda_allows = None      # None = the panda allows steering whenever it is in the car's mode; else what it reports
    self.press_next = False
    self.inject: list[int] = []     # openpilot events for the next frame only
    self.inject_sp: list[int] = []  # sunnypilot events for the next frame only
    self.was_loading = False
    self.frames: list[Frame] = []

  # ***** the three parts of step() that are scripted *****
  @property
  def t(self) -> float:
    return self.sm.frame * DT_CTRL

  def data_sample(self):
    self.sm.frame += 1
    if not self.initialized and self.t >= self.t_init:
      self.initialized = True
    mode = self.panda_mode if self.panda_mode is not None else (SafetyModel.toyota if self.t >= self.t_panda else SafetyModel.elm327)
    allows = self.panda_allows if self.panda_allows is not None else mode == SafetyModel.toyota
    self.sm["pandaStates"] = [SimpleNamespace(safetyModel=mode, controlsAllowedLateral=allows, controlsAllowed=False)]

    CS = structs.CarState()
    CS.gearShifter = {"park": GearShifter.park, "drive": GearShifter.drive, "reverse": GearShifter.reverse}[self.gear]
    CS.vEgo = self.v_ego
    CS.standstill = self.v_ego < 0.01
    CS.brakePressed = self.brake
    CS.parkingBrake = self.park_brake
    CS.doorOpen = self.door
    CS.seatbeltUnlatched = self.belt_off
    CS.cruiseState.available = self.acc_main
    if self.press_next:
      CS.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True)]
      self.press_next = False
    return CS

  def update_events(self, CS):
    # the events selfdrived and the car raise in these situations, in selfdrived's order: the model's first, the return
    # before init, then the car's
    self.events.clear()
    self.events_sp.clear()
    loading = self.t < self.t_model
    if self.was_loading and not loading:
      if self.model_ok:
        self.events_sp.add(EventNameSP.bigModelReady)
      else:
        self.events.add(EventName.bigModelFailed)
    self.was_loading = loading
    if loading:
      self.events.add(EventName.bigModelLoading)
    if not self.initialized:
      self.events.add(EventName.selfdriveInitializing)
      return
    if self.door:
      self.events.add(EventName.doorOpen)
    if self.belt_off:
      self.events.add(EventName.seatbeltNotLatched)
    if self.gear == "park":
      self.events.add(EventName.wrongGear)
    if self.gear == "reverse":
      self.events.add(EventName.reverseGear)
    if self.brake_hold:
      self.events.add(EventName.brakeHold)
    if self.park_brake:
      self.events.add(EventName.parkBrake)
    if self.fault:
      self.events.add(FAULT)
    for name in self.inject:
      self.events.add(name)
    for name in self.inject_sp:
      self.events_sp.add(name)
    self.inject, self.inject_sp = [], []

  def publish_selfdriveState(self, CS):
    self.frames.append(Frame(self.t, self.mads.state_machine.state, self.mads.enabled, self.mads.active,
                             self.AM.current_alert, [NAME_SP[e] for e in self.events_sp.names]))

  # ***** driving the rig *****
  def to(self, t: float):
    while self.t < t - 1e-9:
      self.step()
    return self

  def go(self, seconds: float):
    return self.to(self.t + seconds)

  def press(self, settle: float = 0.0):
    """One press on the next frame; then run `settle` seconds more."""
    self.press_next = True
    self.step()
    return self.go(settle)

  def drive(self, v_ego: float = 0.0):
    self.gear, self.park_brake, self.v_ego = "drive", False, v_ego
    return self

  # ***** what happened *****
  @property
  def state(self):
    return self.mads.state_machine.state

  def since(self, t: float) -> list[Frame]:
    return [f for f in self.frames if f.t > t + 1e-9]

  @staticmethod
  def heard(frames) -> list[str]:
    """The sounds the driver hears, by soundd's rule (update_alert): a new sound starts at once; the same sound again
    starts only after the alert went silent and the first one has played to its end."""
    out, current, started = [], "none", 0.0
    for f in frames:
      played_once = current == "none" or f.t - started >= SOUND_S - 1e-9
      if f.sound == "none":
        if played_once:
          current = "none"
      elif f.sound != current:
        current, started = f.sound, f.t
        out.append(f.sound)
    return out

  @staticmethod
  def shown(frames) -> list[str]:
    """The texts on the screen, in order, each once per appearance."""
    out, prev = [], ""
    for f in frames:
      text = f.text if not f.text2 else f"{f.text} / {f.text2}"
      if text != prev and text:
        out.append(text)
      prev = text
    return out

  @staticmethod
  def seconds(frames, text: str) -> float:
    return round(sum(1 for f in frames if f.text == text) * DT_CTRL, 2)
