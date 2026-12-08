"""
HL-FEAT(relaxed-follow): closed-loop check that the car really settles at 1.75 s behind a lead in Relaxed. Drives the REAL
stock planner and the REAL acados lead MPC through upstream's own Maneuver harness and pins the steady gap per
personality tightly enough to tell 1.75 s from 1.45 s. upstream's test_following_distance.py cannot: its tolerance
(20 % of the gap + 0.5 m) still passes with Relaxed fed 1.45 or even 1.25 (r73 review FT-2).
The solver is only built on the device: on the Mac this module skips. Plain functions, no fixtures: the on-device gate
runs it (its pytest shim's importorskip is a plain import, so a missing solver fails there instead of skipping).
Hermetic: every maneuver runs inside OpenpilotPrefix (fresh, empty params, removed on exit), so the device's stored settings
never reach the planner. Without it the gate failed on this car: UbloxAvailable=1 makes the planner read gpsLocationExternal,
which the Maneuver harness never sends (r73 final review F1), and Stop Assist read the owner's real settings.
"""
import contextlib
import io

import pytest

from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix

long_mpc = pytest.importorskip("openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc")
maneuver = pytest.importorskip("openpilot.selfdrive.test.longitudinal_maneuvers.maneuver")

P = log.LongitudinalPersonality
EXPECTED = {P.aggressive: 1.25, P.standard: 1.45, P.relaxed: 1.75}
TOL_S = 0.03


def _steady_gap(v, personality, t_end=80.0):
  man = maneuver.Maneuver('', duration=t_end, initial_speed=float(v), lead_relevancy=True,
                          initial_distance_lead=long_mpc.STOP_DISTANCE + 1.5 * v, speed_lead_values=[float(v)],
                          breakpoints=[0.], personality=personality)
  with OpenpilotPrefix(), contextlib.redirect_stdout(io.StringIO()):
    valid, out = man.evaluate()
  assert valid
  return float(out[-1, 2] - out[-1, 1])


def test_follow_time_table():
  assert {p: long_mpc.get_T_FOLLOW(p) for p in EXPECTED} == EXPECTED


def test_steady_gap_per_personality():
  for personality, t_follow in EXPECTED.items():
    for v in (10.0, 20.0, 30.0):
      held = (_steady_gap(v, personality) - long_mpc.STOP_DISTANCE) / v
      assert abs(held - t_follow) < TOL_S, (int(personality), v, held, t_follow)


def test_relaxed_holds_more_space_than_standard():
  v = 30.0
  extra = _steady_gap(v, P.relaxed) - _steady_gap(v, P.standard)
  assert abs(extra - 0.30 * v) < 1.0, extra  # 9 m more at 30 m/s (67 mph)
