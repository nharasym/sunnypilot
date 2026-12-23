"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(pass-accel): test helpers for the rule tests. A fake SubMaster made of plain objects holding numpy values (as
plannerd's numpy-heavy code would hand them over), a fake solver object, fake params, and a Rig that steps one
PassAccel the way the stock planner does: update(), then lift_lead(), then lift_model(). No pytest, no fixtures: the
on-device unittest shim imports this module too. Nothing here creates a real Params().
"""
import contextlib
import math
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import PassAccel
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import constants as C
from openpilot.sunnypilot.selfdrive.controls.lib.pass_accel import pass_accel as pa_module

T_IDXS = np.array(ModelConstants.T_IDXS, dtype=np.float64)
MPH = C.MPH_TO_MS
KPH = 1.0 / 3.6
DT_NS = 50_000_000
DT_S = 0.05
SERVICES = ("radarState", "carState", "modelV2", "carControl", "controlsState", "selfdriveState")
AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2
LC_OFF, LC_PRE, LC_STARTING, LC_FINISHING = 0, 1, 2, 3
LEFT, RIGHT = 1, 2
LEAD0, LEAD1 = 1, 2   # log.LongitudinalPlan.LongitudinalPlanSource (pinned by test_pass_telemetry)


class FakeParams:
  """Stands in for Params. An unknown key raises, as the real Params does (UnknownKeyName). Counts the reads."""

  def __init__(self, on: bool = True):
    self.d = {"PassAccel": on}
    self.reads = 0

  def get_bool(self, key, block=False):
    self.reads += 1
    return bool(self.d[key])


class FakeSM(dict):
  def __init__(self):
    super().__init__()
    self.logMonoTime: dict[str, int] = {}
    self.alive: dict[str, bool] = {}
    self.valid: dict[str, bool] = {}
    self.freq_ok: dict[str, bool] = {}


class FakeMpc:
  """What the feature reads of the solver: its plan and its source."""

  def __init__(self):
    n = len(C.MPC_T_IDXS)
    self.a_solution = np.zeros(n)
    self.v_solution = np.zeros(n)
    self.source = LEAD0


class CountingLog:
  def __init__(self):
    self.exceptions = 0

  def exception(self, *args, **kwargs):
    self.exceptions += 1


@contextlib.contextmanager
def quiet_faults():
  """For a test that faults the feature on purpose: pass_accel's cloudlog is a counter meanwhile, so the device's
  swaglog never gets a traceback that is not a real fault. Restored on exit, also on failure."""
  log = CountingLog()
  with patch.object(pa_module, 'cloudlog', log):
    yield log


def lead(d_rel, v_lead, a_lead=0.0, y_rel=0.0, radar=True, present=True):
  return NS(present=np.bool_(present), dRel=np.float32(d_rel), vLead=np.float32(v_lead), aLeadK=np.float32(a_lead),
            yRel=np.float32(y_rel), radar=np.bool_(radar))


NO_LEAD = lead(0.0, 0.0, present=False, radar=False)


class Rig:
  """One PassAccel and every input it reads, as attributes a test changes between steps. Defaults: 65 mph, Relaxed,
  set speed 10 mph above, a radar lead at the steady Relaxed gap and the same speed, everything healthy, no signal.
  step() advances one model frame and returns what the planner would see."""

  def __init__(self, on: bool = True, op_long: bool = True, v_mph: float = 65.0, room_mph: float = 10.0,
               personality: int = RELAXED):
    self.params = FakeParams(on)
    self.pa = PassAccel(NS(openpilotLongitudinalControl=op_long), params=self.params)
    self.t = 10 ** 9
    self.dt_ns = DT_NS
    self.v = v_mph * MPH
    self.v_cruise_kph = (self.v + room_mph * MPH) / KPH
    self.v_target = None       # None: the set speed (min(vCruise, 145) kph)
    self.personality = personality
    # the car and the driver
    self.left = self.right = False
    self.bs_left = self.bs_right = False
    self.gas = self.brake = self.standstill = False
    self.long_active = True
    self.force_decel = False
    # the lead(s)
    self.l1 = lead((C.T_FOLLOW[personality] + 0.02) * self.v + 6.0, self.v)
    self.l2 = NO_LEAD
    self.radar_errors = NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
    self.radar_age_ns = 0
    # the model
    self.a_model = 0.05
    self.model_stop = False
    self.curvature = 0.0
    self.brake_probs = [0.05] * 6
    self.lc_state = LC_OFF
    self.lc_dir = 0
    self.plan = None           # None: a constant-speed plan at the car's speed
    # the planner's own values
    self.reset_state = False
    self.fcw = False
    self.prev_out = 0.0
    self.a_mpc = 0.0
    self.a_e2e = None          # None: a_model + curve_offset (no boost)
    self.curve_offset = 0.0
    self.mpc = FakeMpc()
    self.plan_accel = 0.0      # the solver's plan: this accel at every point
    self.v_state = None        # None: the car's speed
    self.mpc_edit = None       # callable(mpc): change the solver's plan after it is filled (a failed or bad plan)
    self.health = {s: [True, True, True] for s in SERVICES}   # alive, valid, freq_ok
    self.age_ns = dict.fromkeys(SERVICES, 0)
    self.sm_override = None
    self.recs: list[dict] = []

  # ---- inputs

  def sm(self) -> FakeSM:
    sm = FakeSM()
    for s in SERVICES:
      sm.logMonoTime[s] = self.t - self.age_ns[s]
      sm.alive[s], sm.valid[s], sm.freq_ok[s] = self.health[s]
    sm.logMonoTime['modelV2'] = self.t
    sm.logMonoTime['radarState'] = self.t - self.radar_age_ns - self.age_ns['radarState']
    x, v = self.plan if self.plan is not None else ((self.v * T_IDXS), np.full(len(T_IDXS), self.v))
    sm['modelV2'] = NS(
      position=NS(x=np.asarray(x, dtype=np.float32), t=T_IDXS.astype(np.float32)), velocity=NS(x=np.asarray(v, dtype=np.float32)),
      action=NS(desiredAcceleration=np.float32(self.a_model), shouldStop=np.bool_(self.model_stop),
                desiredCurvature=np.float32(self.curvature)),
      meta=NS(laneChangeState=self.lc_state, laneChangeDirection=self.lc_dir,
              disengagePredictions=NS(brakePressProbs=[np.float32(p) for p in self.brake_probs])))
    sm['carState'] = NS(vEgo=np.float32(self.v), standstill=np.bool_(self.standstill), gasPressed=np.bool_(self.gas),
                        brakePressed=np.bool_(self.brake), leftBlinker=np.bool_(self.left), rightBlinker=np.bool_(self.right),
                        leftBlindspot=np.bool_(self.bs_left), rightBlindspot=np.bool_(self.bs_right),
                        vCruise=np.float32(self.v_cruise_kph))
    sm['carControl'] = NS(longActive=np.bool_(self.long_active))
    sm['controlsState'] = NS(forceDecel=np.bool_(self.force_decel))
    sm['selfdriveState'] = NS(personality=self.personality)
    sm['radarState'] = NS(leadOne=self.l1, leadTwo=self.l2, radarErrors=self.radar_errors)
    return sm

  def set_speed(self) -> float:
    return min(float(np.float32(self.v_cruise_kph)), 145.0) * KPH

  def set_room_mph(self, room_mph: float) -> None:
    self.v_cruise_kph = (self.v + room_mph * MPH) / KPH

  # ---- one planner cycle

  def step(self, advance: bool = True) -> dict:
    if advance:
      self.t += self.dt_ns
    sm = self.sm() if self.sm_override is None else self.sm_override
    v_target = self.set_speed() if self.v_target is None else self.v_target
    v_state = self.v if self.v_state is None else self.v_state
    a_mpc = np.float64(self.a_mpc)   # get_accel_from_plan returns a numpy scalar
    a_e2e = self.a_model + self.curve_offset if self.a_e2e is None else self.a_e2e
    self.mpc.a_solution[:] = self.plan_accel
    self.mpc.v_solution[:] = v_state + self.plan_accel * np.asarray(C.MPC_T_IDXS)
    if self.mpc_edit is not None:
      self.mpc_edit(self.mpc)
    self.pa.update(sm, v_target, self.prev_out, self.reset_state, self.fcw, a_mpc, a_e2e, self.curve_offset, self.mpc, v_state,
                   getattr(self, 'hold_off', False))   # HL-FEAT(weather-caution): a test sets rig.hold_off
    out_mpc = self.pa.lift_lead(a_mpc)
    out_e2e = self.pa.lift_model(a_e2e)
    rec = {'state': self.pa.state, 'end': self.pa.end_reason, 'a_pass': self.pa.a_pass, 'in_mpc': a_mpc, 'in_e2e': a_e2e,
           'mpc': out_mpc, 'e2e': out_e2e, 'lead_lift': out_mpc is not a_mpc, 'model_lift': out_e2e is not a_e2e,
           'block': self.pa._start_block, 'clear': self.pa._clear_reason, 'fade': self.pa._fade, 't': self.t}
    self.recs.append(rec)
    return rec

  def run(self, n: int) -> dict:
    rec = None
    for _ in range(n):
      rec = self.step()
    return rec

  def quiet(self) -> None:
    """Enough frames with no blinker for a signal to count (BLINKER_QUIET_S of observed history)."""
    self.run(int(math.ceil(C.BLINKER_QUIET_S / DT_S)) + 2)

  def signal(self, side: int = LEFT) -> dict:
    """The quiet time, then the blinker of `side` comes on: the edge cycle's record."""
    self.quiet()
    if side == LEFT:
      self.left = True
    else:
      self.right = True
    return self.step()

  def until(self, pred, max_frames: int = 400) -> dict:
    for _ in range(max_frames):
      rec = self.step()
      if pred(rec):
        return rec
    raise AssertionError("condition not reached")
