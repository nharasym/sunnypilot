"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(weather-caution): test helpers. Fake params, a fake SubMaster made of plain objects, and a Rig that steps one
WeatherCaution the way the planner does: update(), personality(), fade_boost(), limit(). The Rig can also carry the
lookup program's message (roadWeatherSP) as plain objects: answer() for a new answer, say() for the same answer saying
something else, silence() for none. No pytest, no fixtures: the on-device unittest shim imports this module too. Nothing
here creates a real Params().
"""
from types import SimpleNamespace as NS

from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import weather_caution as W
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import WeatherCaution

MPH = 0.44704
DT_NS = 50_000_000
DT_S = 0.05
AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2


class FakeParams:
  """Stands in for Params. An unknown key raises, as the real Params does. Counts the reads; never written."""

  def __init__(self, on: bool = True, forced=None, road: bool = False):
    self.d = {W.PARAM: on, W.FORCE_PARAM: forced, W.ROAD_PARAM: road}
    self.reads = 0

  def get_bool(self, key, block=False):
    self.reads += 1
    return bool(self.d[key])

  def get(self, key, block=False, return_default=False):
    self.reads += 1
    return self.d[key]


class NoRoadKeyParams(FakeParams):
  """A params library that does not know the road weather switch: reading that one key raises, the others work."""

  def get_bool(self, key, block=False):
    if key == W.ROAD_PARAM:
      self.reads += 1
      raise KeyError(key)
    return super().get_bool(key, block)


class BrokenParams:
  def get_bool(self, key, block=False):
    raise RuntimeError("params unreadable")

  def get(self, key, block=False, return_default=False):
    raise RuntimeError("params unreadable")


class FakeEvents:
  """Stands in for the planner's EventsSP: add(), has(), clear()."""

  def __init__(self):
    self.names: list = []

  def add(self, name):
    self.names.append(name)

  def has(self, name) -> bool:
    return name in self.names

  def clear(self):
    self.names = []


class FakeSM(dict):
  def __init__(self):
    super().__init__()
    self.logMonoTime: dict[str, int] = {}
    self.recv_frame: dict[str, int] = {}
    self.valid: dict[str, bool] = {}


def road_fields(level: int = R.LEVEL_WET, usable: bool = True, version: int = R.RULES_VERSION, age: float = 5.0,
                answers: int = 1, restored: bool = False):
  """roadWeatherSP as the planner's road input reads it: the six fields, as plain attributes."""
  return NS(usable=usable, shadowLevel=NS(raw=level), rulesVersion=version, ageS=age, answers=answers, answerRestored=restored)


def car_params(op_long: bool = True):
  return NS(openpilotLongitudinalControl=op_long)


class Rig:
  """One WeatherCaution stepped as the planner steps it. Set the inputs as attributes, then step()."""

  def __init__(self, on: bool = True, forced=None, op_long: bool = True, params=None, road: bool = False):
    self.params = FakeParams(on, forced, road) if params is None else params
    self.events = FakeEvents()
    self.wc = WeatherCaution(car_params(op_long), self.events, self.params)
    self.t = 1_000_000_000_000
    self.v = 30.0            # m/s
    self.lamp = 0            # carStateSP.slipLamp: the car's 3-bit indicator value, not 0 = lit
    self.personality = AGGRESSIVE
    self.reset = False
    self.request = 0.0       # the planner's final request before the limit
    self.model = 0.0         # the model's request before the boost
    self.boost = 0.0         # what the boost adds
    self.engaged = True      # selfdriveState.enabled: openpilot controls the speed
    self.weather = None      # the newest roadWeatherSP (road_fields()); None: the planner has no such service
    self.weather_valid = True
    self.weather_behind = 0.0  # s from that message's stamp to the model frame
    self.answers = 0         # the lookup program's count of answers

  def sm(self) -> FakeSM:
    sm = FakeSM()
    sm.logMonoTime['modelV2'] = self.t
    sm['carState'] = NS(vEgo=self.v)
    sm['carStateSP'] = NS(slipLamp=self.lamp)
    sm['selfdriveState'] = NS(enabled=self.engaged)
    if self.weather is not None:
      sm[RI.SERVICE] = self.weather
      sm.recv_frame[RI.SERVICE] = 1
      sm.valid[RI.SERVICE] = self.weather_valid
      sm.logMonoTime[RI.SERVICE] = self.t - int(round(self.weather_behind * 1e9))
    return sm

  def answer(self, level: int, **kw) -> None:
    """A new answer arrived saying `level` (rules.LEVEL_*): the program's count goes up by one."""
    self.answers += 1
    self.weather = road_fields(level, answers=self.answers, **kw)

  def say(self, level: int, **kw) -> None:
    """The answer in use now says `level` (another of its periods came into force): the same count."""
    self.weather = road_fields(level, answers=self.answers, **kw)

  def silence(self) -> None:
    """The program still sends, with no usable answer (out of range, too old, no road near)."""
    self.weather = road_fields(R.LEVEL_NONE, usable=False, age=float('nan'), answers=self.answers)

  def step(self, **kw) -> dict:
    for k, v in kw.items():
      setattr(self, k, v)
    wc = self.wc
    self.events.clear()   # the planner clears its events before every update
    wc.update(self.sm())
    out = {'level': wc.level, 'reason': wc.reason, 'locked': wc.gap_locked, 'personality': wc.personality(self.personality),
           'e2e': wc.fade_boost(self.model, self.model + self.boost), 'a': wc.limit(self.request, self.reset),
           'limit': wc.accel_limit, 'fade': wc.boost_fade, 'left': wc._time_left, 'blocked': wc.pass_blocked, 't': self.t,
           'events': list(self.events.names), 'road': wc._road.level, 'road_state': wc._road.state,
           'hold': wc._road.hold_left}
    self.t += DT_NS
    return out

  def run(self, frames: int, **kw) -> dict:
    out = self.step(**kw)
    for _ in range(frames - 1):
      out = self.step()
    return out

  def seconds(self, s: float, **kw) -> dict:
    return self.run(int(round(s / DT_S)), **kw)

  def slip(self, v: float = 30.0) -> dict:
    """One frame with the slip light on at speed v, then the light off again."""
    out = self.step(lamp=1, v=v)
    self.lamp = 0
    return out
