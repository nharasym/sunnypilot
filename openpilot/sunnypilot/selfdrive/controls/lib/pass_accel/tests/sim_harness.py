"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(pass-accel): a closed-loop highway simulation around the REAL longitudinal planner and the REAL acados solver,
with the feature's real code in its real place (nothing is emulated or monkeypatched except the settings, which are
fakes). It is the harness of the design review (rlogs/analysis_1222_passing/review_v4_sim/passsim4.py) with its
emulated state machine taken out:
  - leads go through radard's own Track (its Kalman filter makes aLeadK) with a sensing delay, and are also given to the
    solver as fused model leads that know nothing about the future,
  - the car answers the planner's output after a pure delay (measured on the car: 0.10 s, no lag),
  - the model's own request follows the logged medians after a signal (design v4 section 1).
Needs the compiled solver: imported by test_pass_real_planner.py only (the comma, and the Mac gate's built tree).
Every planner is built and run inside OpenpilotPrefix, with a fake in every place a setting is read.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

import openpilot.cereal.messaging as messaging
import openpilot.selfdrive.controls.lib.longitudinal_planner as LP
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, KalmanParams, Track
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel.tests.helpers import FakeParams
from openpilot.sunnypilot.road_weather import rules as road_rules
from openpilot.sunnypilot.selfdrive.controls.lib.stop_assist.tests.sim_helpers import FakeParams as StopAssistParams
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import FakeParams as WeatherParams

MPH = 0.44704
DT = 0.05
T_IDXS = np.array(ModelConstants.T_IDXS, dtype=np.float64)
LEAD_T = np.asarray(ModelConstants.LEAD_T_IDXS, dtype=np.float64)
SERVICES = ("carControl", "carState", "controlsState", "radarState", "modelV2", "selfdriveState", "liveMapDataSP",
            "carStateSP", "selfdriveStateSP", "gpsLocationExternal", "gpsLocation", "vehicleParameters")
SENSE_DELAY_FRAMES = 3    # 0.15 s from the road to radarState
PLANT_DELAY_FRAMES = 2    # 0.10 s from the planner's output to the car's acceleration (measured, no lag)
ACTUATOR_DELAY = 0.05     # CarParams.longitudinalActuatorDelay of the TSS2 hybrid
T_BASE_S = 1000.0         # the simulation's t = 0 (the signal) on the message clock


class PlannerSettings:
  """Acceleration Boost and Curve Slowdown at their declared defaults (on), as on the car."""

  def __init__(self):
    self.d = {"AccelBoostSP": True, "CurveSlowdown": True}

  def get_bool(self, key, block=False):
    return bool(self.d[key])

  def get(self, key, block=False, return_default=False):
    return self.d[key]


class NoPass:
  """The three hook calls and the fill doing nothing: the planner as it was before this feature."""

  def update(self, *args):
    pass

  def lift_lead(self, a):
    return a

  def lift_model(self, a):
    return a

  def fill(self, plan_sp, planner=None):
    pass


class NoCaution:
  """HL-FEAT(weather-caution): the planner's five calls doing nothing: the planner as it was before that feature."""
  pass_blocked = False

  def update(self, sm):
    pass

  def personality(self, personality):
    return personality

  def fade_boost(self, before, after):
    return after

  def limit(self, a, reset_state):
    return a

  def fill(self, plan_sp):
    pass


class FakeSM(dict):
  def __init__(self, t_ns: int):
    super().__init__()
    self.logMonoTime, self.updated, self.alive, self.valid, self.freq_ok = {}, {}, {}, {}, {}
    self.recv_frame, self.recv_time, self.seen = {}, {}, {}
    self.frame = 0
    for s in SERVICES:
      self.logMonoTime[s] = t_ns
      self.updated[s] = self.alive[s] = self.valid[s] = self.freq_ok[s] = self.seen[s] = True
      self.recv_frame[s] = 1
      self.recv_time[s] = 0.0

  def all_checks(self, service_list=None):
    return True

  def all_alive(self, service_list=None):
    return True

  def all_valid(self, service_list=None):
    return True


class FakePM:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = msg.to_bytes()

  def pass_accel(self) -> dict:
    with log.Event.from_bytes(self.sent['longitudinalPlanSP']) as ev:
      return ev.longitudinalPlanSP.passAccel.to_dict()

  def weather_caution(self) -> dict:
    with log.Event.from_bytes(self.sent['longitudinalPlanSP']) as ev:
      return ev.longitudinalPlanSP.weatherCaution.to_dict()

  def published(self) -> tuple:
    """What a planner without the feature publishes identically (PUBLISHED[:5]): longitudinalPlanSP without passAccel
    and its valid flag, longitudinalPlan without its two wall-clock fields and its valid flag, the plan's source. The
    two messages as text, so that two NaN compare equal."""
    with log.Event.from_bytes(self.sent['longitudinalPlanSP']) as ev:
      sp, sp_valid = ev.longitudinalPlanSP.to_dict(), bool(ev.valid)
    with log.Event.from_bytes(self.sent['longitudinalPlan']) as ev:
      plan, plan_valid = ev.longitudinalPlan.to_dict(), bool(ev.valid)
    sp.pop('passAccel', None)
    sp.pop('weatherCaution', None)   # HL-FEAT(weather-caution): compared by its own tests
    for k in ('processingDelay', 'solverExecutionTime'):
      plan.pop(k, None)
    return repr(sorted(sp.items())), sp_valid, repr(sorted(plan.items())), plan_valid, str(plan['longitudinalPlanSource'])


class Car:
  """Another vehicle. segs: (t_start, t_end, accel); it never reverses."""

  def __init__(self, v: float, segs=()):
    self.v = float(v)
    self.a = 0.0
    self.x = 0.0
    self.segs = list(segs)
    self.hist: deque = deque(maxlen=64)

  def step(self, t: float) -> None:
    a = 0.0
    for ts, te, acc in self.segs:
      if ts <= t < te:
        a = acc
    v_new = max(0.0, self.v + a * DT)
    self.a = (v_new - self.v) / DT
    self.x += 0.5 * (self.v + v_new) * DT
    self.v = v_new


def model_request(t: float) -> float:
  """The model's own request: the logged medians after a signal (v4 section 1): 0.01 at the signal, 0.10 at 1 s,
  0.23 at 2 s, 0.29 from 3 s."""
  return float(np.interp(t, [0.0, 1.0, 2.0, 3.0], [0.01, 0.10, 0.23, 0.29]))


@dataclass
class Scenario:
  v0_mph: float = 65.0
  personality: str = 'relaxed'
  on: bool = True               # the PassAccel switch
  hooks: bool = True            # False: the planner's pass_accel is a do-nothing object (the planner before this feature)
  room_mph: float = 10.0        # set speed above the starting speed
  warm: float = 5.0             # seconds before t = 0
  dur: float = 10.0             # seconds from t = 0
  side: str = 'left'
  sig_on: float = 0.0
  sig_off: float = 1e9
  lc_started: float = 1e9       # modelV2.meta.laneChangeState is laneChangeStarting from here ...
  lc_done: float = 1e9          # ... until here
  lead_segs: tuple = ()         # the lead's (t_start, t_end, accel) segments
  lead_gone: float = 1e9        # from here the radar reports no lead (the car has left the lane behind it)
  swap: tuple | None = None     # (t, gap_m, speed_delta): from t the car ahead is another one, gap_m ahead and
                                # speed_delta slower than this car (the first one has left the lane)
  swap_segs: tuple = ()         # that car's (t_start, t_end, accel) segments
  lead_y: tuple | None = None   # (t, yRel): from t the radar reports the lead this far to the side
  blind_spot: tuple | None = None  # (t_from, t_to): carState.leftBlindspot (rightBlindspot on a right signal)
  record: bool = False          # also keep, per frame, what must be identical without the feature: run()['published']
  # HL-FEAT(weather-caution): the caution level's inputs (sunnypilot/selfdrive/controls/lib/weather_caution)
  weather: bool = False         # the WeatherCaution switch
  weather_hooks: bool = True    # False: the planner's weather_caution is a do-nothing object (the planner before that feature)
  slip: tuple | None = None     # (t_from, t_to): carStateSP.slipLamp is not 0 (the light is lit)
  forced: int | None = None     # the developer value WeatherCautionForceLevel
  road_switch: bool = False     # the WeatherCautionRoad switch ("Act on Road Weather")
  road: tuple = ()              # the lookup program's answers, ((t_from, road weather rules LEVEL_*), ...): from t_from on
                                # roadWeatherSP carries that verdict, each entry another answer. (): the planner never gets one
  road_stops: float = 1e9       # from here no new roadWeatherSP arrives: the last one only gets older
  model_a: float | None = None  # the model's own request as a constant, instead of the logged medians after a signal


def _build_planner(sc: Scenario, v0: float):
  CP = car.CarParams.new_message(openpilotLongitudinalControl=True, brand="toyota", longitudinalActuatorDelay=ACTUATOR_DELAY)
  planner = LP.LongitudinalPlanner(CP, custom.CarParamsSP.new_message(), init_v=v0)
  # before the first update: never the real params
  planner.stop_assist.params = StopAssistParams(lights=False)
  planner.stop_sign.params = planner.stop_assist.params
  planner.accel_boost_sp.params = planner._curve_params = PlannerSettings()
  if sc.hooks:
    planner.pass_accel.params = FakeParams(sc.on)
  else:
    planner.pass_accel = NoPass()
  if sc.weather_hooks:  # HL-FEAT(weather-caution): never the real params
    planner.weather_caution.params = WeatherParams(on=sc.weather, forced=sc.forced, road=sc.road_switch)
  else:
    planner.weather_caution = NoCaution()
  return planner


def _road_weather(sm, sc: Scenario, t: float) -> None:
  """HL-FEAT(weather-caution): put the newest roadWeatherSP into sm: a real message, the verdict of the last answer at or
  before t (none yet: a message with no usable answer), stamped now, or at sc.road_stops once the messages have stopped."""
  sent = min(t, sc.road_stops)
  msg = messaging.new_message('roadWeatherSP').roadWeatherSP
  taken = [(i, entry) for i, entry in enumerate(sc.road) if entry[0] <= sent + 1e-9]
  msg.rulesVersion = road_rules.RULES_VERSION
  if taken:
    i, (t_from, level) = taken[-1]
    msg.usable, msg.shadowLevel, msg.ageS, msg.answers = True, level, float(sent - t_from), i + 1
  sm['roadWeatherSP'] = msg
  sm.logMonoTime['roadWeatherSP'] = int(round((T_BASE_S + sent) * 1e9))
  sm.recv_frame['roadWeatherSP'] = 1
  sm.updated['roadWeatherSP'] = sm.alive['roadWeatherSP'] = sm.valid['roadWeatherSP'] = sm.freq_ok['roadWeatherSP'] = True


def _lead_fields(track: Track) -> dict:
  return track.get_RadarState(1.0)


def run(sc: Scenario) -> dict:
  """One closed-loop run. Returns numpy arrays over the frames from -warm to dur (keys below) and 'ends', the list of
  (t, state before, end reason) for every pass that ended, 'pass_count' and 'faulted'. With sc.record also
  'published': one tuple per frame, named by PUBLISHED (the two published messages and the solver's carried state)."""
  with OpenpilotPrefix():
    return _run(sc)


def _run(sc: Scenario) -> dict:
  v0 = sc.v0_mph * MPH
  planner = _build_planner(sc, v0)
  pm = FakePM()
  t_follow = float(get_T_FOLLOW(getattr(log.LongitudinalPersonality, sc.personality)))
  v_set = v0 + sc.room_mph * MPH

  x_ego, v_ego, a_act = 0.0, v0, 0.0
  lead = Car(v0, sc.lead_segs)
  lead.x = t_follow * v0 + 6.0
  cars = {'L': lead}
  tracks: dict[str, Track] = {}
  next_id = 1
  cmd_q = deque([0.0] * PLANT_DELAY_FRAMES, maxlen=PLANT_DELAY_FRAMES)
  rows = []
  ends = []
  published = []
  prev_state, prev_count = 'off', 0
  n = int(round((sc.warm + sc.dur) / DT))

  for i in range(n):
    t = -sc.warm + i * DT
    t_ns = int(round((T_BASE_S + t) * 1e9))
    if sc.swap is not None and 'B' not in cars and t >= sc.swap[0]:
      other = Car(v_ego - sc.swap[2], sc.swap_segs)
      other.x = x_ego + sc.swap[1]
      cars = {'B': other}
    for c in cars.values():
      c.hist.append((c.x - x_ego, c.v))

    name = None if t >= sc.lead_gone else ('B' if 'B' in cars else 'L')
    sm = FakeSM(t_ns)
    rs = messaging.new_message('radarState').radarState
    md = messaging.new_message('modelV2').modelV2
    measured = None
    if name is not None:
      c = cars[name]
      d_m, v_m = c.hist[max(0, len(c.hist) - 1 - SENSE_DELAY_FRAMES)]
      if name not in tracks:
        tracks[name] = Track(next_id, v_m, KalmanParams(DT))
        next_id += 1
      tr = tracks[name]
      y_rel = sc.lead_y[1] if sc.lead_y is not None and t >= sc.lead_y[0] else 0.0
      tr.update(max(0.0, d_m), y_rel, v_m - v_ego, v_m)
      rs.leadOne = _lead_fields(tr)
      rs.leadTwo = _lead_fields(tr)
      measured = (d_m, v_m, tr.aLeadK)
    leads = md.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))
    for j, ml in enumerate(leads):
      ml.t = LEAD_T.tolist()
      if measured is None:
        ml.prob = 0.0
        ml.x, ml.v, ml.a = [200.0] * len(LEAD_T), [float(v_ego + 10.0)] * len(LEAD_T), [0.0] * len(LEAD_T)
        continue
      d_m, v_m, a_k = measured
      # a vision lead with no future knowledge: the radar's own filtered acceleration, decaying as the radar path does
      a_tr = a_k * np.exp(-1.5 * LEAD_T ** 2 / 2.0)
      v_tr = np.clip(v_m + np.concatenate(([0.0], np.cumsum(np.diff(LEAD_T) * a_tr[:-1]))), 0.0, None)
      x_tr = d_m + RADAR_TO_CAMERA + np.concatenate(([0.0], np.cumsum(np.diff(LEAD_T) * v_tr[:-1])))
      ml.prob = 1.0
      ml.probTime = float(ModelConstants.LEAD_T_OFFSETS[j])
      ml.x, ml.v, ml.a = x_tr.tolist(), v_tr.tolist(), a_tr.tolist()

    signal = sc.sig_on <= t < sc.sig_off
    changing = sc.lc_started <= t < sc.lc_done
    md.position.x = (v_ego * T_IDXS).tolist()
    md.position.t = T_IDXS.tolist()
    md.velocity.x = [float(v_ego)] * len(T_IDXS)
    md.orientationRate.z = [1e-4] * len(T_IDXS)
    md.action.desiredAcceleration = model_request(t - sc.sig_on) if signal or t >= sc.sig_off else model_request(0.0)
    if sc.model_a is not None:
      md.action.desiredAcceleration = float(sc.model_a)
    md.action.shouldStop = False
    md.timestampEof = t_ns - 55_000_000
    md.meta.disengagePredictions.brakePressProbs = [0.05] * 6
    md.meta.disengagePredictions.gasPressProbs = [0.05] * 6
    md.meta.laneChangeState = 'laneChangeStarting' if changing else ('preLaneChange' if signal else 'off')
    md.meta.laneChangeDirection = sc.side if changing else 'none'

    cs = messaging.new_message('carState').carState
    cs.vEgo, cs.aEgo, cs.standstill = float(v_ego), float(a_act), bool(v_ego < 1e-3)
    cs.vCruise = cs.vCruiseCluster = float(v_set * 3.6)
    cs.leftBlinker, cs.rightBlinker = signal and sc.side == 'left', signal and sc.side == 'right'
    blind = sc.blind_spot is not None and sc.blind_spot[0] <= t < sc.blind_spot[1]
    cs.leftBlindspot, cs.rightBlindspot = blind and sc.side == 'left', blind and sc.side == 'right'
    cc = messaging.new_message('carControl').carControl
    cc.enabled = cc.longActive = True
    ss = messaging.new_message('selfdriveState').selfdriveState
    ss.enabled = True
    ss.personality = sc.personality
    ctl = messaging.new_message('controlsState').controlsState
    ctl.longControlState = 'pid'
    sm['radarState'], sm['modelV2'], sm['carState'], sm['carControl'] = rs, md, cs, cc
    sm['selfdriveState'], sm['controlsState'] = ss, ctl
    cs_sp = messaging.new_message('carStateSP').carStateSP
    cs_sp.slipLamp = 1 if sc.slip is not None and sc.slip[0] <= t < sc.slip[1] else 0   # the 3-bit indicator value: not 0 = lit
    sm['carStateSP'] = cs_sp
    for s in SERVICES:
      if s not in sm:
        sm[s] = getattr(messaging.new_message(s), s)
    if sc.road:  # HL-FEAT(weather-caution): the newest roadWeatherSP, as the lookup program fills it
      _road_weather(sm, sc, t)

    planner.update(sm)
    planner.publish(sm, pm)
    cmd = float(planner.output_a_target)
    pa = pm.pass_accel()
    wc = pm.weather_caution() if sc.weather_hooks else NO_WEATHER
    if sc.record:
      mpc = planner.mpc
      published.append(pm.published() + (np.asarray(mpc.x0, dtype=np.float64).tobytes(), np.asarray(mpc.a_prev, dtype=np.float64).tobytes()))
    if prev_state != 'off' and pa['state'] in ('off', 'fault'):
      ends.append((round(t, 2), prev_state, pa['endReason']))
    elif prev_state == 'off' and pa['state'] == 'off' and pa['passCount'] != prev_count:
      ends.append((round(t, 2), 'follow', pa['endReason']))   # started and ended on the same frame
    prev_state, prev_count = pa['state'], pa['passCount']

    d_near, v_near = float('inf'), float('nan')
    for c in cars.values():
      if c.x - x_ego < d_near:
        d_near, v_near = c.x - x_ego, c.v
    rows.append((t, x_ego, v_ego, cmd, a_act, d_near, v_near, _STATE[pa['state']],
                 pa['aPass'], float(pa['leadLift']), float(pa['modelLift']), float(planner.a_cruise), float(planner.fcw),
                 pa['solverRequest'], pa['modelRequestBoost'], float(planner.output_should_stop), pa['startBlock'],
                 pa['timeGap'], pa['planMinAccel'], float(pa['shadow']),
                 _LEVEL[wc['level']], float(wc['gapLocked']), wc['accelLimit'], float(wc['limiting']), wc['boostFade'], wc['timeLeft'],
                 _LEVEL[wc['roadLevel']], _ROAD_STATE[wc['roadState']], wc['roadHoldLeft']))

    cmd_q.append(cmd)
    a_act = cmd_q[0]
    v_new = max(0.0, v_ego + a_act * DT)
    x_ego += 0.5 * (v_ego + v_new) * DT
    v_ego = v_new
    for c in cars.values():
      c.step(t)

  arr = np.array(rows, dtype=float)
  out = {k: arr[:, j] for j, k in enumerate(COLUMNS)}
  out['ends'] = ends
  out['published'] = published
  out['pass_count'] = prev_count
  out['faulted'] = prev_state == 'fault'
  out['v_set'] = v_set
  out['t_follow'] = t_follow
  return out


_STATE = {'off': 0, 'follow': 1, 'clear': 2, 'ending': 3, 'fault': 4}
_LEVEL = {'normal': 0, 'wet': 1, 'icy': 2, 'slip': 3, 'heavyWater': 4}
_ROAD_STATE = {'off': 0, 'noMessage': 1, 'noVerdict': 2, 'fresh': 3, 'frozen': 4, 'fault': 5}
NO_WEATHER = {'level': 'normal', 'gapLocked': False, 'accelLimit': 2.0, 'limiting': False, 'boostFade': 1.0, 'timeLeft': 0.0,
              'roadLevel': 'normal', 'roadState': 'off', 'roadHoldLeft': 0.0}
COLUMNS = ('t', 'x', 'v', 'cmd', 'a', 'd', 'v_lead', 'state', 'a_pass', 'lead_lift', 'model_lift', 'a_cruise', 'fcw',
           'solver', 'model', 'should_stop', 'start_block', 'time_gap', 'plan_min', 'shadow',
           'level', 'gap_locked', 'accel_limit', 'limiting', 'boost_fade', 'slip_left', 'road_level', 'road_state', 'road_hold')
# one frame of run()['published']: the solver's x0 and a_prev are its state carried into the next cycle, as bytes
PUBLISHED = ('longitudinalPlanSP without passAccel', 'longitudinalPlanSP valid', 'longitudinalPlan', 'longitudinalPlan valid',
             'plan source', 'solver x0', 'solver a_prev')


def at(r: dict, t: float, key: str) -> float:
  return float(r[key][int(np.argmin(np.abs(r['t'] - t)))])


def margin(r: dict, t_from: float = 0.0) -> float:
  """What is left to the nearest car ahead from t_from on: the smallest distance in metres, or, after a collision,
  minus the impact speed difference in mph (so a lower number is always worse)."""
  m = r['t'] >= t_from
  d, v, vl = r['d'][m], r['v'][m], r['v_lead'][m]
  hit = np.where(d <= 0.0)[0]
  if len(hit):
    return -float((v[hit[0]] - vl[hit[0]]) / MPH)
  return float(np.min(d))
