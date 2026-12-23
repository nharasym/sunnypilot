"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(pass-accel): every number of the passing-acceleration rules, with where it comes from. "v4 x.y" is a section of
the specification (plan_passing_accel_v4.md, revision 4.1); "(S)" marks a number tested in the v3 or v4 simulation
review. Plain floats only: nothing here imports the planner or the solver.
"""
MPH_TO_MS = 0.44704              # exact

PARAM = "PassAccel"              # v4 8: the switch, PERSISTENT | BACKUP, BOOL, default "0"

# ---- start (v4 3.1)
START_SPEED = 50.0 * MPH_TO_MS   # v4 0: speed threshold 50 mph (Toyota's own number, owner's manual p. 261)
END_SPEED_DROP = 3.0 * MPH_TO_MS  # v4 3.3: hard end below the start speed minus 3 mph
END_SPEED = START_SPEED - END_SPEED_DROP
ROOM = 2.0 * MPH_TO_MS           # v4 0: effective target at least 2 mph above the current speed
TARGET_END_ROOM = 0.5 * MPH_TO_MS  # v4 3.4: soft end once vEgo >= target - 0.5 mph
TARGET_SET_TOL = 0.1             # m/s, v4 3.1 item 6: |target - set speed| below this = the target is the driver's set speed
BLINKER_QUIET_S = 1.5            # v4 3.1 item 2: no blinker of either side during the previous 1.5 s
START_LEAD_Y = 1.5               # m, v4 3.1 item 5: |leadOne.yRel| at the signal
START_PREV_OUT_MIN = -0.3        # m/s2, v4 3.1 item 8: the planner's previous output at the signal
MAX_AGE_S = 0.5                  # v4 3.1 item 10: radarState, carState, modelV2, carControl each not older than this
MODEL_GAP_S = 0.2                # v4 3.3: a gap in model frames over 0.2 s is a hard end
SERVICES = ("radarState", "carState", "modelV2", "carControl")  # v4 3.1 item 10

# ---- follow -> clear (v4 3.2)
HOLD_S = 0.3                     # the 0.3 s hold of every follow -> clear rule
CONT_RANGE_M = 4.0               # continuity: range within 4 m + 1 m/s x dt of the dead-reckoned range
CONT_RANGE_RATE = 1.0            # m/s
CONT_SPEED = 2.5                 # m/s: lead speed within 2.5 m/s + 1 m/s2 x dt of the last accepted sample's
CONT_SPEED_RATE = 1.0            # m/s2
CONT_LATERAL_M = 1.0             # lateral position within 1.0 m of the last accepted sample's
LEAD_OUT_Y = 2.0                 # m: |leadOne.yRel| above this for HOLD_S, only after the lane-change-started latch
LEAD_TWO_NEARER_M = 2.0          # leadTwo nearer than leadOne by more than this for HOLD_S
FOLLOW_CAP_LATCH_S = 5.0         # 5 s in follow with the latch set
FOLLOW_CAP_S = 4.0               # v4 3.4: 4 s in follow without the latch (soft end)
CLEAR_CAP_S = 2.0                # v4 3.4 (S): 2 s in clear
MODEL_FAIL_S = 1.0               # v4 3.4: in clear, the model conditions failed continuously for 1 s
PASS_MAX_S = 10.0                # v4 3.4: 10 s since the signal

# ---- ending (v4 3.4)
END_RAMP = 1.0                   # m/s3: the pass request ramps down at 1.0 m/s2 per second
END_MAX_S = 0.8                  # over after 0.8 s at the latest

# ---- the pass request (v4 4)
A_START_MIN = -0.3               # m/s2: start value = the planner's previous output limited to [-0.3, top]
A_TOP = 0.5                      # m/s2: Toyota's top at 60 mph and above (v4 1); also the post-condition's cap (v4 7)
TOP_GAIN = 0.3                   # 1/s: Toyota's set-speed command, about 0.3 m/s2 per m/s below the set speed (v4 1)
RISE_NEG = 0.5                   # m/s3 while the request is below 0: Toyota cancels mild braking at about 0.5 per second
RISE_POS = 0.3                   # m/s3 at or above 0: Toyota's rise, about 0.3 per second
RISE_CLEAR = 0.5                 # m/s3 in clear, throughout (S: the lead is gone; shortens the sag after the hand-over)

# ---- the lead lift envelope (v4 5.1)
ENV_GAP_MIN = 1.25               # s (S): raw time gap dRel / vEgo
ENV_A_LEAD_MIN = -0.5            # m/s2 (S): aLeadK must be above this
ENV_CLOSING_MAX = 2.0            # m/s (S): closing speed max(vEgo - vLead, 0)
GEQ_CLOSING_DIV = 3.5            # m/s2: g_eq = gap - closing / 3.5 (1 m/s of closing costs 0.29 s of gap)
G_REF_STOP_M = 6.0               # m: the planner's steady following gap is T + 6 / v0 (long_mpc STOP_DISTANCE)
G_REF_START_MIN = 1.40           # s (S), v4 3.1 item 9: no start with g_ref below this
BUDGET = 0.35                    # s (S): the lift may use this much braking-equivalent gap below the reference
FADE_W = 0.15                    # s (S): budget factor 1 at g_ref - BUDGET + FADE_W, 0 at g_ref - BUDGET
BUDGET_PAST = 0.07               # s (S): g_eq below g_ref - BUDGET - BUDGET_PAST moves the pass to clear
CLOSING_FADE_W = 0.5             # m/s (S): closing factor (ENV_CLOSING_MAX - closing) / 0.5
# the personality's gap T (long_mpc.get_T_FOLLOW; pinned against it by test_pass_real_planner), keyed by the raw value of
# log.LongitudinalPersonality (aggressive 0, standard 1, relaxed 2; pinned by test_pass_telemetry)
T_FOLLOW = {0: 1.25, 1: 1.45, 2: 1.75}

# ---- solver guards (v4 5.2)
SOLVER_MIN = -0.3                # m/s2 (S as a start gate): the unlifted solver request
PLAN_MIN = -0.6                  # m/s2 (S): lowest planned acceleration over the first PLAN_MIN_T of mpc.a_solution
PLAN_MIN_T = 2.0                 # s
PLAN_V0_TOL = 1.0                # m/s: the plan's first speed within this of the planner's speed state
# the solver's time grid, long_mpc.T_IDXS = 10 * (i / 12) ** 2 for i in 0..12 (pinned against the real one by
# test_pass_real_planner; long_mpc itself is never imported here: the Mac cannot import the compiled solver)
MPC_N = 12
MPC_MAX_T = 10.0
MPC_T_IDXS = tuple(MPC_MAX_T * (i / MPC_N) ** 2 for i in range(MPC_N + 1))

# ---- the model lift (v4 6)
MODEL_PLUS = 0.3                 # m/s2 (S): the lifted model request is at most raw + 0.3
MODEL_RAW_MIN = -0.2             # m/s2: raw = desiredAcceleration + curve_offset must be at least this
MODEL_PLAN_SLOW = -1.0           # m/s: the 10 s plan's filtered average speed not more than 1 m/s below the current speed
MODEL_PLAN_RC = 0.3              # s: the feature's own filter on plan_ahead() (as Acceleration Boost's PLAN_AHEAD_RC)
MODEL_BRAKE_PROB = 0.3           # brake-press probability at index 1 must be below this
MODEL_LAT_ACCEL = 1.5            # m/s2: |desiredCurvature| x vEgo^2 must be below this
