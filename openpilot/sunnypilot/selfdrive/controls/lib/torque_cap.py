"""
HL-FEAT(torque-cap): cap 1, controlsd's side of the steering torque limit setting (ToyotaSteerTorqueMax).

The setting is latched at car start into CarParamsSP.safetyParam (opendbc sunnypilot/car/toyota/torque_cap.py), so the panda
(cap 3), the car controller (cap 2) and this module read one value L for the whole drive. Cap 1 acts only on the torque-steered
TOYOTA_HIGHLANDER_TSS2 with a latched L above 1500, the torque v0 controller (TorqueControlTune 0.0) and NNLC off. Then:
  - each side may ask for up to L / 1500 in actuators.torque units (1.0 = 1500 = today's limit), both directions raised;
  - a side drops back to 1.0 only for two things: the driver pushing against it (the opposing ease, the same helper the car
    controller runs on the same carState.steeringTorque) and a latch;
  - three latches, armed after the first lateral-active frame, end the raise for the rest of the onroad session: an EPS fault
    flag, EPS standby while requesting, or the EPS dropping its push above 1500 (the collapse detector). A trip logs a cloudlog
    event, publishes endedFault / endedStandby / endedCollapse and stores 1500 as the setting (temporary, see _trip).
There is no place, speed, wheel-rate or turn-signal term: the selected value applies on every road and at every speed.

The car controller's request bit is mirrored here from what controlsd already has (it is not in carOutput): the car controller
at card frame n uses carState n and controlsd's previous CC.latActive, so cap 1 runs the same rule (carcontroller.py
lat_active and common_fault_avoidance) on the same inputs. On the logged drives the mirror agrees with the sent bit on all but
54 of 14.5 million frames.

At 1500 (code 0) and on any other car it is inert: it reads nothing per frame, sets nothing in the controller, never clips,
and every hook it has in controlsd and the torque controllers falls through to today's code. With the setting latched but
another tune or NNLC on (heldTune), caps 2 and 3 sit at L, so cap 1 holds the command at 1.0 (its final clip) instead.
"""
from collections import deque

import numpy as np

from opendbc.car.lateral import common_fault_avoidance
from opendbc.car.structs import CarControlSP
from opendbc.car.toyota.carcontroller import MAX_STEER_RATE, MAX_STEER_RATE_FRAMES, MAX_USER_TORQUE
from opendbc.car.toyota.values import CarControllerParams
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_BASE, OpposingEase, torque_cap_from_safety_param, \
  torque_cap_supported
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0

TorqueCapState = CarControlSP.TorqueCapState

TORQUE_CAP_PARAM = "ToyotaSteerTorqueMax"
EPS_LKA_STANDBY = 1  # Toyota EPS_STATUS LKA_STATE 1: standby, which is not in either fault set (opendbc toyota/carstate.py)

# Fault latch: steerFaultTemporary or steerFaultPermanent. A flag that starts 1 to this many frames after a request-0 frame
# (a fast-wheel cut or a release) and clears within as many does not trip it: those are request-cut artifacts, while a real
# fault lasts ~2 s and still trips at its 11th frame. A flag already there on the request-0 frame came before the car
# controller sent that frame, so the cut cannot have caused it. A flag drops the request on the next frame, and a flag that
# comes back within this many frames of that request-0 frame continues the same episode, so a flickering fault cannot excuse
# itself through the releases it causes (no logged episode ever did).
FAULT_EXCUSE_FRAMES = 10
# Standby latch: EPS standby with the request on for more than this many frames in a row (one standby sample after a cut is
# normal). In standby the EPS gives no LKA torque while openpilot keeps asking.
STANDBY_FRAMES = 10

# Collapse latch: the EPS stops delivering above 1500 ("ignore"). The 350 rule then pulls the sent command back under 1500
# within a few frames and it saw-tooths, so the motor is compared with the command sent COLLAPSE_LAG frames earlier (the motor
# lags the command) and the latch counts frames in a window instead of in a row. Values from the replay against the logged
# drives and the modelled reactions.
COLLAPSE_LAG = 3  # frames between the sent command and the motor reading compared with it
COLLAPSE_K = 4  # trips when at least K ...
COLLAPSE_W = 50  # ... of the last W frames count
COLLAPSE_RATIO = 0.58  # a frame counts when |motor| < RATIO * |that earlier command| (half the 1.16 free-wheel motor/command)
COLLAPSE_DRIVER_MAX = 100  # a frame counts only with the driver at or below this ...
COLLAPSE_OPPOSE_TORQUE = 100  # ... no push against the command over this ...
COLLAPSE_OPPOSE_FRAMES = 30  # ... in the last 0.3 s ...
COLLAPSE_REQUEST_FRAMES = 10  # ... and at least this many frames after a request-0 frame

LIMITED_TOLERANCE = 1e-2  # controlsd's limited-by-safety tolerance (controlsd.py)
SATURATION_TOLERANCE = 1e-3  # the torque controllers' saturation tolerance (latcontrol_torque_v0.py)


class CollapseDetector:
  """The collapse latch's detector. Pure: no messaging, no params. Step it once per controlsd frame with plain numbers:
  `sent` the command sent (carOutput.actuatorsOutput.torque x 1500, raw counts, the sign of actuators.torque), `motor`
  carState.steeringTorqueEps, `driver` carState.steeringTorque and `request_off` the car controller's request bit being 0.
  The lag is counted in controlsd frames on these streams: a frame compares its motor reading with the `sent` value stepped
  `lag` frames before it.

  A frame counts when that earlier command was above `threshold` (1500) and |motor| is under `ratio` of it, while the driver
  is at or below COLLAPSE_DRIVER_MAX with no push against the command over COLLAPSE_OPPOSE_TORQUE in the last 0.3 s (this
  frame included), and at least COLLAPSE_REQUEST_FRAMES frames after a request-0 frame (a cut or a release lets the motor go
  on purpose; the request-0 frame itself is 0 frames after). It trips once at least `k` of the last `w` frames counted, and
  stays tripped: update() returns `tripped`."""

  def __init__(self, lag: int = COLLAPSE_LAG, k: int = COLLAPSE_K, w: int = COLLAPSE_W, ratio: float = COLLAPSE_RATIO,
               threshold: float = TORQUE_CAP_BASE):
    self.lag = lag
    self.k = k
    self.ratio = ratio
    self.threshold = threshold  # 1500 on the car; the replay's false-trip sweep uses a stand-in below it
    self.tripped = False
    self._sent = deque(maxlen=lag + 1)  # this frame's command and the `lag` before it
    self._counted = deque(maxlen=w)
    self._since_oppose = COLLAPSE_OPPOSE_FRAMES  # frames since the last push against the command over the threshold
    self._since_request_off = 0  # frames since the last request-0 frame (the request is off before the first engagement)

  def update(self, sent: float, motor: float, driver: float, request_off: bool) -> bool:
    self._sent.append(sent)
    opposing = driver * sent < 0 and abs(driver) > COLLAPSE_OPPOSE_TORQUE
    self._since_oppose = 0 if opposing else min(self._since_oppose + 1, COLLAPSE_OPPOSE_FRAMES)
    self._since_request_off = 0 if request_off else min(self._since_request_off + 1, COLLAPSE_REQUEST_FRAMES)

    earlier = abs(self._sent[0]) if len(self._sent) > self.lag else 0.0
    counts = (earlier > self.threshold and abs(motor) < self.ratio * earlier and abs(driver) <= COLLAPSE_DRIVER_MAX and
              self._since_oppose >= COLLAPSE_OPPOSE_FRAMES and self._since_request_off >= COLLAPSE_REQUEST_FRAMES)
    self._counted.append(counts)
    self.tripped = self.tripped or sum(self._counted) >= self.k
    return self.tripped


class TorqueCap:
  """Cap 1. Built once in controlsd_ext from CarParams, CarParamsSP and Params (the tune is read here, once). controlsd calls
  update() every frame after its torque-params refresh, clip() on actuators.torque and limited_by_safety() where it judges
  steer_limited_by_safety; controlsd_ext publishes published() in CarControlSP.torqueCap every frame. A torque v0 controller
  takes the per-side limits through attach(): its update_limits() and the jerk-aware one read `limits`, and its saturation
  check calls saturated()."""

  def __init__(self, CP, CP_SP, params):
    self.params = params
    limit = torque_cap_from_safety_param(CP_SP.safetyParam)
    # the same platform test the latch uses (opendbc sunnypilot/car/interfaces.py): on any other car these safetyParam bits
    # may mean something else
    latched = limit > TORQUE_CAP_BASE and torque_cap_supported(CP)
    # the tune, read once at start: the raise needs the torque v0 controller (controlsd_ext.initialize_lateral_control) and
    # NNLC off; params are read only when the setting is latched, so 1500 reads nothing
    v0 = latched and CP.lateralTuning.which() == 'torque' and params.get("TorqueControlTune") == 0.0
    nnlc = latched and params.get_bool("NeuralNetworkLateralControl")

    self.limit = limit if latched else TORQUE_CAP_BASE  # L latched at this start, 1500 when the setting is not latched
    self.active = latched and v0 and not nnlc
    self.state = TorqueCapState.inert if not latched else (TorqueCapState.raised if self.active else TorqueCapState.heldTune)
    self.left = self.right = (limit / TORQUE_CAP_BASE) if self.active else 1.0  # units of 1500, left = + actuators.torque

    self.ease = OpposingEase()
    self.collapse = CollapseDetector()
    self.ended = False
    self.frame = 0
    self._lac = None
    self._armed = False  # after the first frame with CC.latActive
    self._lat_active_prev = False  # controlsd's previous CC.latActive: what the car controller applies this frame
    self._rate_frames = 0  # the car controller's fast-wheel counter, mirrored
    self._request_off_frame = 0  # the last frame the request bit was 0 (it is 0 before the first engagement)
    self._fault_frames = 0  # flag frames in the current fault episode
    self._fault_last_frame = -FAULT_EXCUSE_FRAMES - 1  # the last frame with a fault flag
    self._fault_excused = False
    self._standby_frames = 0
    self._clip_saturated = False  # the request beyond a sent command at 1500 or more, on a frame that is not a climb
    # limited_by_safety's climb test: |sent| grew by more than half the car controller's rate-up step since the previous call
    # (opendbc toyota/values.py CarControllerParams for this CP: STEER_DELTA_UP over the STEER_MAX scale, 15 / 1500 for the
    # torque tune)
    steer_params = CarControllerParams(CP)
    self._climb_min = 0.5 * steer_params.STEER_DELTA_UP / steer_params.STEER_MAX
    self._sent_prev = None  # the sent command of the previous limited_by_safety call; forgotten on every lat-inactive frame

  @property
  def inert(self) -> bool:
    return self.state == TorqueCapState.inert

  @property
  def limits(self) -> tuple[float, float]:
    """(left, right) in units of 1500. LEFT is + actuators.torque, so it is the torque PID's NEGATIVE limit (v0 returns -output)."""
    return self.left, self.right

  def attach(self, lac) -> None:
    """controlsd hands over the lateral controller controlsd_ext selected. Only a torque v0 controller takes the raised limits;
    anything else (which the tune read at start rules out) holds the setting at 1.0."""
    if not self.active:
      return
    if not isinstance(lac, LatControlTorqueV0):
      self.active = False
      self.state = TorqueCapState.heldTune
      self.left = self.right = 1.0
      return
    self._lac = lac
    lac.torque_cap = self
    self._apply_limits()

  def update(self, sm, lat_active: bool) -> None:
    """One controlsd frame, after the torque-params refresh and before the lateral controller runs. `lat_active` is this
    frame's CC.latActive. Reads carState, carStateSP and carOutput only while active. A frame with lat_active False also
    forgets the sent command limited_by_safety remembers (in every state), so a re-engage never compares with a value from
    before it."""
    if not lat_active:
      self._sent_prev = None
    if not self.active:
      return
    self.frame += 1
    CS = sm['carState']

    # the request bit the car controller sends this frame (contract D.2): its own rule on the same inputs
    cc_lat_active = self._lat_active_prev and abs(CS.steeringTorque) < MAX_USER_TORQUE
    self._rate_frames, request = common_fault_avoidance(abs(CS.steeringRateDeg) >= MAX_STEER_RATE, cc_lat_active,
                                                       self._rate_frames, MAX_STEER_RATE_FRAMES)

    left_eased, right_eased = self.ease.update(CS.steeringTorque)
    collapsed = self.collapse.update(sm['carOutput'].actuatorsOutput.torque * TORQUE_CAP_BASE, CS.steeringTorqueEps,
                                     CS.steeringTorque, not request)

    if self._armed and not self.ended:
      self._update_fault(CS.steerFaultTemporary or CS.steerFaultPermanent)
    if self._armed and not self.ended:
      self._standby_frames = self._standby_frames + 1 if (sm['carStateSP'].epsLkaState == EPS_LKA_STANDBY and request) else 0
      if self._standby_frames > STANDBY_FRAMES:
        self._trip(TorqueCapState.endedStandby, frames=self._standby_frames)
    if self._armed and not self.ended and collapsed:
      self._trip(TorqueCapState.endedCollapse)

    if not request:
      self._request_off_frame = self.frame

    raised = self.limit / TORQUE_CAP_BASE
    if self.ended:
      left, right = 1.0, 1.0
    else:
      left = 1.0 if left_eased else raised
      right = 1.0 if right_eased else raised
      self.state = TorqueCapState.eased if (left_eased or right_eased) else TorqueCapState.raised
    dropped = left < self.left or right < self.right
    self.left, self.right = left, right
    # applied every frame, after controlsd's refresh (which only runs while lateralTorqueParameters is valid)
    self._apply_limits()
    if dropped or (self._lat_active_prev and not lat_active):
      self._clip_integral()

    self._armed = self._armed or lat_active
    self._lat_active_prev = lat_active

  def _update_fault(self, flag: bool) -> None:
    if not flag:
      return
    # the last flag frame dropped the request on the frame after it (controlsd's latActive, mirrored in update()). A flag back
    # within FAULT_EXCUSE_FRAMES of that request-0 frame continues the episode, so that release can never excuse it
    if self.frame - self._fault_last_frame > FAULT_EXCUSE_FRAMES + 1:  # a new episode
      self._fault_frames = 0
      self._fault_excused = self.frame - self._request_off_frame <= FAULT_EXCUSE_FRAMES
    self._fault_frames += 1
    self._fault_last_frame = self.frame
    if not self._fault_excused or self._fault_frames > FAULT_EXCUSE_FRAMES:
      self._trip(TorqueCapState.endedFault, frames=self._fault_frames, excused=self._fault_excused)

  def _trip(self, state, **detail) -> None:
    self.ended = True
    self.state = state
    cloudlog.event("torque_cap_ended", state=str(state), limit=self.limit, frame=self.frame, **detail)
    # TEMPORARY (answer 9 of the r86 plan; removed once a raised value is proven): store 1500, so neither an onroad cycle nor
    # the next car start brings the raise back before the logs are read. One write per drive. put() without block=True is
    # the non-blocking write (common/params.py; this Params has no put_nonblocking). A failed write must not take controlsd
    # down: the drive is already back at 1.0.
    try:
      self.params.put(TORQUE_CAP_PARAM, TORQUE_CAP_BASE)
    except Exception:
      cloudlog.exception("torque_cap: storing 1500 failed")

  def _apply_limits(self) -> None:
    # the same two calls, in the same order, as controlsd's refresh: v0 in lateral-acceleration space, then the jerk-aware
    # PID in torque space (with LJTC on it is the same PID, adopted by the extension)
    self._lac.update_limits()
    self._lac.extension.update_limits()

  def _clip_integral(self) -> None:
    # pid.set_limits never touches the integral (common/pid.py). The base PID is the one that carries it in every set-up cap 1
    # attaches to (plain v0, and LJTC, which adopts it); the extension's own PID is never stepped there.
    pid = self._lac.pid
    pid.i = np.clip(pid.i, pid.neg_limit, pid.pos_limit)

  def clip(self, torque: float) -> float:
    """The final clip of actuators.torque into [-right, +left]; the identity when inert."""
    if self.inert:
      return torque
    return min(max(torque, -self.right), self.left)

  def limited_by_safety(self, request: float, sent: float) -> bool:
    """steer_limited_by_safety while the setting is latched (controlsd.py, lateral active). `request` is this frame's
    actuators.torque, `sent` carOutput's, both in units of 1500; it remembers `sent` for the next call.
      - A climbing frame: the car controller is still raising the command at 1500 or more (|sent| at least 1.0, on the same
        side as the previous call's sent and more than half its rate-up step above it). It is limited and never counts as
        saturation, exactly like a rate-limited climb below 1500: the integrator holds and "Turn Exceeds" does not count.
      - Every other frame is judged on the part up to 1500 only, so a clip above 1500 does not freeze the integrator or hide
        the saturation alert: a request beyond a sent command at 1500 or more counts as saturation instead, through
        saturated() (the request pinned at the side limit, the command parked below it by the 350 motor-error rule when the
        motor clips, or held down by the ease)."""
    previous, self._sent_prev = self._sent_prev, sent
    if previous is not None and sent * previous > 0 and abs(sent) >= 1.0 and abs(sent) - abs(previous) > self._climb_min:
      self._clip_saturated = False
      return True
    self._clip_saturated = abs(sent) >= 1.0 and abs(request) > abs(sent) + LIMITED_TOLERANCE
    return abs(float(np.clip(request, -1.0, 1.0)) - float(np.clip(sent, -1.0, 1.0))) > LIMITED_TOLERANCE

  def saturated(self, torque: float) -> bool:
    """The torque v0 controller's saturation test while attached: `torque` (in actuators.torque sign) within the tolerance of
    the limit of the side it pushes, or the request beyond a sent command at 1500 or more on a frame that is not a climb
    (limited_by_safety)."""
    limit = self.left if torque > 0 else self.right
    return limit - abs(torque) < SATURATION_TOLERANCE or self._clip_saturated

  def published(self) -> dict:
    """CarControlSP.torqueCap, every frame."""
    return {'state': self.state, 'limit': self.limit, 'left': self.left, 'right': self.right}
