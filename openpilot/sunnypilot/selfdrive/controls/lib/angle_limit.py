"""
HL-FEAT(angle-limit): controlsd's side of the angle force limit (ToyotaAngleSteeringForce).

The limit itself is held by the panda and the car controller (opendbc sunnypilot/car/toyota/angle_limit.py). controlsd has no
torque to limit in angle mode. What is left for it is what the steering torque limit's controlsd side (torque_cap.py) also
does: say in carControlSP.torqueCap what this drive runs on, for selfdrived's notices, the car controller and the logs, and end
the raise after an EPS fault.

Two things end the raise for the rest of the drive and store 1500 as the setting, so the next start does not bring it back
before the log has been read:
- an EPS fault that begins while openpilot steers, or within a second of it. Any fault, whatever its cause: where this EPS
  faults in angle mode is not known, and a fast wheel or a hand may be what a higher force turns into a fault;
- the car controller says it ended the raise (carStateSP.angleLimitEnded): it sees the same faults, and also an EPS that quits
  without one, going to standby from a force above 1500 (opendbc angle_steer.py, the watchdog).
And the car controller ends it when it reads an ended state here. So whichever of the two sees it first, both stop.

It stands in TorqueCap's place on a drive latched to Angle Steering, with the same methods, and `inert` for controlsd's own
hooks: there is no torque to clip and no torque controller to take a limit.
"""
from opendbc.car.structs import CarControlSP
from opendbc.sunnypilot.car.toyota.angle_limit import ANGLE_LIMIT_BASE, latched_angle_limit
from opendbc.sunnypilot.car.toyota.angle_steer import RAISE_ENDED_STANDBY, RAISE_NOT_ENDED
from openpilot.common.swaglog import cloudlog

TorqueCapState = CarControlSP.TorqueCapState

ANGLE_LIMIT_PARAM = "ToyotaAngleSteeringForce"
STEERED_FRAMES = 100  # controlsd frames (1 s) after the last one with latActive in which a fault still counts as steering's


class AngleLimit:
  """Built once in controlsd_ext from CarParamsSP and Params, on a drive latched to Angle Steering. controlsd calls update()
  every frame; controlsd_ext publishes published() every frame."""

  inert = True  # controlsd's torque hooks are today's code (TorqueCap.inert)

  def __init__(self, CP_SP, params):
    self.params = params
    self.limit = latched_angle_limit(CP_SP)
    self.raised = self.limit > ANGLE_LIMIT_BASE
    self.active = self.raised  # controlsd_ext subscribes carStateSP for it (TorqueCap.active)
    self.ended = None          # the ended state this drive's raise came to
    self._since_steering = STEERED_FRAMES + 1
    self._fault_prev = False

  def attach(self, lac) -> None:
    """TorqueCap's hook for the torque controller: nothing to hand over."""

  def clip(self, torque: float) -> float:
    return torque

  def update(self, sm, lat_active: bool) -> None:
    """One controlsd frame. Reads the car's state only while the limit is raised. latActive is already off on the fault's
    own frame, so the fault is judged against the frames before it."""
    if not self.raised or self.ended is not None:
      return
    CS = sm['carState']
    fault = bool(CS.steerFaultTemporary or CS.steerFaultPermanent)
    if fault and not self._fault_prev and self._since_steering <= STEERED_FRAMES:
      self._end(TorqueCapState.endedFault)
    elif (why := sm['carStateSP'].angleLimitEnded) != RAISE_NOT_ENDED:
      self._end(TorqueCapState.endedStandby if why == RAISE_ENDED_STANDBY else TorqueCapState.endedFault)
    self._fault_prev = fault
    self._since_steering = 0 if lat_active else min(self._since_steering + 1, STEERED_FRAMES + 1)

  def _end(self, state) -> None:
    self.ended = state
    cloudlog.event("angle_limit_ended", state=str(state), limit=self.limit)
    # one write per drive, not blocking. A failed write must not take controlsd down: the drive is already back at 1500
    try:
      self.params.put(ANGLE_LIMIT_PARAM, ANGLE_LIMIT_BASE)
    except Exception:
      cloudlog.exception("angle_limit: storing 1500 failed")

  def published(self) -> dict:
    """CarControlSP.torqueCap, every frame: inert at 1500, as the torque limit is on this drive; raised; or ended."""
    if not self.raised:
      return {'state': TorqueCapState.inert, 'limit': ANGLE_LIMIT_BASE, 'left': 1.0, 'right': 1.0}
    share = self.limit / ANGLE_LIMIT_BASE if self.ended is None else 1.0
    return {'state': TorqueCapState.raised if self.ended is None else self.ended, 'limit': self.limit, 'left': share, 'right': share}
