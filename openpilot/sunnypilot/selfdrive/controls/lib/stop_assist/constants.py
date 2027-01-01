"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(stop-assist): every tunable of Stop Assist phase 1 and where it comes from. Measured numbers are
from the owner's Highlander logs (~/rlogs/analysis_1126_stops/results/, 2026-11-26), open loop on older builds.
Units: m, s, m/s, m/s^2, m/s^3. Durations are measured on modelV2.logMonoTime, never by counting frames.
"""

# --- planned stop (stop_point.planned_stop) ---
LIGHTS_STOP_V = 1.0         # plan minimum below this is a planned stop: comma's own stop bar uses 1.0; 0.5 flickers on Light Speed v2
MAX_STOP_DIST = 100.0       # planned stops farther than this are ignored (the arm rule replayed over 21.6 moving hours used 100 m)
EOF_AGE_MAX_S = 0.2         # clip of the camera-frame age at plannerd: median 55 ms, max seen 157 ms

# --- stock stop/go thresholds (drive_helpers.should_stop, modeld action.shouldStop; pinned by test_pinned_constants) ---
STOP_V = 0.3                # below this speed a target under GO_ACCEL is a stop request
GO_ACCEL = 0.1              # a model action at or above this is the model asking to go

# --- arming (IDLE -> CONFIRM) ---
ARM_V_MIN = 3.0             # the arm rule's speed band (3-20 m/s); below it the plan minimum is mostly the car's own speed
ARM_V_MAX = 20.0
ARM_MODEL_ACCEL = -0.15     # arm only while the model is already braking (arm rule: 207 arms, 90 % then below 2 m/s within 20 s)
MAX_ARM_NEED = 2.2          # refuse stops already too late at arm (uncapped need above this) even at offset 0: the model and the driver handle those
MAX_ARM_NEED_MORE = 2.3     # HL-FEAT(stop-assist) r87: the same limit with Take More Stops on (StopAssistLightsMoreStops); the r87 study's 2.25 + margin
COMFORT_DECEL = 1.6         # the offset is used in full only if the stop it makes needs at most this; else it shrinks toward 0 (see comfort_offset).
                            # planted_steering's LIGHT_COMFORT_DECEL; his eGPU stops armed before his brake: 10 ft over 1.6 in 0/35, 20 ft in 3/35.
                            # closed-loop sim (2026-12-04, 11 m/s, 45 m): 10-20 ft peak 2.49 -> 2.09, short-of-room ends 2.35 -> 0.97
                            # r72 review: the room counts the build-up from the model's action at JERK_IN (onset_stop_distance);
                            # short slow stops at 10-20 ft peaked 1.84-2.44, now within ~0.2 of this (600-case sweep: none > 1.8 added)
MIN_EFF_M = 0.2             # floor of the effective distance in the need formula: keeps it finite at or past the target

# --- CONFIRM ---
CONFIRM_S = 0.5             # earliest confirm after arming, by time
CONFIRM_FRAMES = 10         # window: the last 10 model frames (0.5 s at 20 Hz) ...
CONFIRM_MIN = 8             # ... of which at least 8 must have a planned stop ...
CONFIRM_SPREAD = 3.0        # ... agreeing within 3.0 m after dropping the worst one (frame scatter 0.78 m SD, single steps to 4.4 m)

# --- tracker (stop_point.StopPointTracker) ---
MEDIAN_N = 7                # median of the last 7 raw points (frame scatter 0.44 m, jumps to 4.4 m): final error +0.14 m over 77 lights
FAR_FWD_RATE = 0.5          # beyond NEAR_M the target may move away from the car at most this fast: caps a retreat caused by our own braking
NEAR_M = 20.0               # within this remaining distance the target is anchored ...
NEAR_FWD = 1.0              # ... and may move at most +1.0 m away from the anchor ...
NEAR_BACK = 1.5             # ... or -1.5 m toward the car (median error drifts -0.85 m between 20-30 m and 2-6 m out)
FREEZE_M = 6.0              # freeze the target at this remaining distance ...
FREEZE_V = 2.5              # ... or below this speed: past that point the plan mostly reflects the car's own deceleration
NEW_STOP_M = 5.0            # a planned stop this far beyond the target ...
NEW_STOP_S = 0.5            # ... for this long is a different stop (the next light): ramp out
NEW_STOP_M_MORE = 20.0      # HL-FEAT(stop-assist) r87: NEW_STOP_M with Take More Stops on (NEW_STOP_S is the same); value from the r87 study

# --- control law ---
LAT_S = 0.25                # measured command-to-aEgo lag 0.21 s + a frame
RESERVE_M = 0.3             # longcontrol's stopping state engages with 0.02-0.13 m left
A_CAP = 2.5                 # deepest commanded deceleration: the owner's p90 peak
A_MAX = 2.0                 # no entry above ACCEL_MAX (opendbc car/interfaces.py)
JERK_IN = 1.0               # slew toward more braking: gentler than his own 1.4-1.7 m/s^3 (family comfort)
JERK_OUT = 2.0              # slew toward less braking
RAMP_OUT_JERK = 1.5         # RAMP_OUT rises at this rate instead of deleting a braking entry in one frame
RAMP_END_MARGIN = 0.05      # RAMP_OUT ends once the entry is this far above the stock minimum: it no longer sets the output, so no step
RAMP_FAST_MAX = 4.0         # a green in low-speed FINAL ramps out within GO_CONFIRM_S, at most this fast (Toyota's own accel rate limit);
                            # the dropout clamp also lifts the entry at most this fast (sim: 0.01 m/s lost after greens; 2.0 kept braking)

# --- plan dropout (no planned stop in a frame, or only one more than NEW_STOP_M beyond the target) during APPROACH/FINAL ---
DROP_CLAMP = 0.2            # once the plan has lost the stop, never brake harder than the model's action minus this (reached at RAMP_FAST_MAX)
DROP_GREEN_ACCEL = -0.2     # green needs the model no longer braking (action at or above this) ...
DROP_GREEN_S = 0.5          # ... and our stop missing this long ...
DROP_RISE = 0.1             # ... or the action risen this much since it went missing (alone not a green: the action eases ~0.5 m/s^3 at every stop's end)
DROP_MAX_S = 2.5            # stop lost: keep at most this long while the model still brakes

# --- low speed, hold and release ---
LOW_V_GO = 1.5              # below this the plan minimum is degenerate (accelerating model: 'no stop' 0.0 % at 0-0.3 m/s, 1.1 % at 0.3-1) ...
LOW_V_GO_S = 0.3            # ... so FINAL's green is the model's go held this long
HOLD_MIN_S = 1.0            # a hold lasts at least this long (it bridges the measured 50-100 ms stop-flag dropouts) ...
GO_CONFIRM_S = 0.5          # ... and releases once the model's go has held continuously this long ...
CREEP_GUARD_M = 10.0        # ... together with a plan that ends this far beyond the model's own stop point (position.x[-1] >= offset + 10 m):
                            # stopped up to 20 ft short of that point, a request to roll up to it is no go. Owner's logs (2026-12-06,
                            # k_measure2): 148 real gos, plan end at the go p10 24.6 / median 48 m; K 10 adds median 0 / p90 0 s, max
                            # 0.75 s (20 ft); K 12.5-15 delays more at 20 ft. At reds the car-at-the-line plan end is p95 12.8 / p99 18.6 m
RELEASED_TRAVEL_M = 10.0    # after a release or the accelerator, re-arm only after this much travel ...
RELEASED_V_MIN = 3.0        # ... at or above this speed ...
RELEASED_CLEAR_S = 0.5      # ... with no planned stop for this long (one stop per light)

# --- lead, model, faults ---
LEAD_MARGIN_M = 10.0        # a lead nearer than the model's own stop point + 10 m blocks: the lead planner owns that stop
LEAD_AWAY_VREL = 2.0        # ... unless it is pulling away by 2 m/s or more
LEAD_THROUGH_DECEL = 3.0    # r87, Take More Stops on: ... or it is driving through: braking at this (0.3 g) from now it would still come to rest
                            # beyond the model's point + LEAD_MARGIN_M (the most cautious value that lets the measured through-going car pass)
MODEL_GAP_S = 0.25          # model frames are 50 ms apart (max 68 ms seen, none over 75 ms): a longer gap drops to IDLE
MODEL_SWITCH_BLOCK_S = 2.0  # after modelV2.big changes, no arming for this long (the other model's plan is not yet trusted)
FAULT_ALERT_S = 3.0         # the "Stop Assist Off" alert shows this long after a fault

# --- settings (params_keys.h: StopAssistLights, StopAssistLightsOffsetFt, StopAssistLightsMoreStops) ---
OFFSET_MIN_FT = 0           # owner, 2026-11-26: the range must allow 0 ft
OFFSET_MAX_FT = 20          # owner, 2026-11-29: pull back up to 20 ft (r70: 10)
OFFSET_DEFAULT_FT = 10      # owner, 2026-11-29: "start at 10 ft" (r70: 3; never deployed)
FT_TO_M = 0.3048

# ======================================================================================================================
# HL-FEAT(stop-sign): "Stop Sign: Full Stop" (stop_sign.py). Measured on the owner's logs, 2026-12-19, open loop
# (~/rlogs/analysis_1220_stopsign/plan/plan_stop_sign.md): 277 camera stop-sign episodes, 13 of them not stops.
# ======================================================================================================================
SIGN_STOP_V = 2.0           # "the comma agrees": the plan's slowest point is at or below this (the model plans a ~2 m/s roll at
                            # stop signs). 2.0: 61/121 full stops taken, 0/13 non-stops, no agreement frame at the awkward junction;
                            # 2.5 and 3.0 take more with thinner margin (one frame from a false stop at 3.0)
SIGN_MAX_STOP_DIST = 60.0   # ... and lies within this distance
SIGN_CAM_AGE_S = 0.5        # carStateSP older than this at the planner is no camera reading (it is sent at 100 Hz)
SIGN_CONFIRM_S = 0.5        # both must agree in every model frame for this long (one failing frame restarts the clock) ...
SIGN_CONFIRM_MIN = 8        # ... over at least this many frames, with stop points that agree (CONFIRM_SPREAD)
SIGN_OFFSET_M = 1.0         # fixed pull-back (3 ft): without it the first-in-line stops sat a median 1.0 m past the owner's
SIGN_MAX_NEED = 2.0         # refuse stops that need more than this from the start (2.3 takes 12 more, 14 reach the cap)
SIGN_NEW_STOP_M = 20.0      # the replay tracked with NEW_STOP_M_MORE
SIGN_CAM_LOST_S = 2.0       # during the approach the camera may be silent this long (its message comes once a second) ...
                            # ... while more than FREEZE_M remain; nearer than that the stop is finished without it (the code
                            # dropped before the stop in 7 of 121 full stops, always within 3.2 m)

SIGN_FINAL_GAP_MAX_S = 2.0  # FINAL rides through a model-stream gap up to this long (the odometer is advanced by speed x gap); longer ends it

# --- the stop after a car ahead left (ToyotaStopSignStopQueue). Weak evidence: 6 logged cases, see stop_sign.py ---
SIGN_Q_LEAD_MAX = 10.0      # the car ahead stood at most this far ahead while we stood behind it ...
SIGN_Q_LEAD_STILL = 0.3     # ... slower than this
SIGN_Q_SAMPLES = 20         # its distance = the median of the last 20 such model frames (1 s) ...
SIGN_Q_SAMPLES_MIN = 10     # ... at least 10 of them
SIGN_Q_MEMORY_S = 4.0       # ... the newest at most this long before we move off
SIGN_Q_LEAD_LEN = 4.5       # assumed length of the car ahead: the line is taken to be where its front bumper stood. Logged:
                            # the owner's next stop was 1.5-7.5 m beyond that car's rear bumper (n=6, median 4.7)
SIGN_Q_V_MAX = 1.8          # creep no faster than this (the owner's own creeps peaked at 1.3-2.2 m/s)
SIGN_Q_DECEL = 0.8          # the speed allowed at each distance is what this deceleration can still stop
SIGN_Q_K = 1.5              # accel per m/s of speed error
SIGN_Q_A_MAX = 0.8          # the creep never accelerates harder than this
SIGN_Q_JERK = 3.0           # slew of the creep's command
SIGN_Q_HOLD_REM = 1.5       # a standstill within this of the target is our stop: hold. Farther off, something else stopped the car
SIGN_Q_MAX_S = 20.0         # a creep longer than this is given up
SIGN_Q_REQUEUE_S = 0.5      # the car ahead standing again this long, within SIGN_Q_LEAD_MAX: it only moved up one place
# ... and the same stop when we were still rolling up as it left. Measured 2026-12-25 (26 second-in-line cases since
# 12-20): it stood and we stood 10, it stood and we rolled 4 (the owner's own stop then 2.2 and 6.0 m beyond its rear
# bumper, inside the 1.5-7.5 m of the standing cases), it never stood 12 (no rule: nothing says where the line is)
SIGN_Q_ROLL_V = 4.5         # its standing spot is also remembered while we roll below this (10 mph) ...
SIGN_Q_LEFT_S = 0.3         # ... and, rolling, it has left once it has not stood for this long (a radar blink is shorter)
SIGN_Q_ROLL_NEED = 1.0      # a rolling start that would need more than this to stop at the spot is left alone, counted
SIGN_Q_ROLL_SLEW_S = 0.5    # ... after this much more travel: the entry starts at 0 or below and builds at SIGN_Q_JERK
                            # (review, 2026-12-25: with 1.5 and no allowance every start above 1.25 braked at the 2.5 cap)

# --- an armed stop carried through the turn mode (ToyotaStopSignStopTurn). Measured 2026-12-25 on the 109 camera
# sightings since 12-20: below its speed a turn signal gives the model a turn, and from that frame the plan's slowest
# point is the turn's (10-11 mph), not the roll at the sign (3-4 mph). Armed approaches without the turn mode: 31 of 32
# carried to the stop; with it 27 of 39 (5 lost to DROP_MAX_S, 7 to the green rule). On video 11 of those 12 are the
# stop sign at the junction the owner turned at (1 too dark to tell).
SIGN_TURN_AGE_S = 0.5        # modelDataV2SP older than this at the planner says nothing (it is sent with every model frame)
SIGN_TURN_PULLBACK = 0.07    # the target is the last one seen, often from 30 m or more. Seen from 30-40 m the stop point
SIGN_TURN_PULLBACK_MAX = 3.0 # later sat a median 2.2-2.5 m nearer (from 20 m: 1.4, from 12 m: 0.6; largest 5.5): pulled
                             # back once by this share of the distance still to go, at most this
SIGN_TURN_YAW_MAX = 0.6      # rad (34 deg). A kept stop is given up once the car has turned this far since the turn mode
                             # began: at a stop sign the stop comes before the turn, so a car that has turned went
                             # somewhere else (a driveway or side street short of the sign). Without it only the camera
                             # rule is left, 4.5 s after the camera lost the sign (review, 2026-12-25)

# --- the stop at the painted line (ToyotaStopSignStopLine, HL-FEAT(sign-line)). Measured 2026-12-28 on the finder's own log at
# 26 signs the camera reported (every accepted line was paint): with 0-6 m to go the plan's point (less SIGN_OFFSET_M) sat
# a median 0.4 m before the point the line gives, 10 to 90 %: 1.2 m before to 3.9 m past it (one junction: 4 m past, both
# times); with 20 m and more to go the line's own reading was up to 5 m too far, so it is not used out there ---
SIGN_LINE_AGE_S = 0.5       # stopLineSP older than this at the planner says nothing
SIGN_LINE_LOOKS_MIN = 2     # the trained model has looked at the line at least this often
SIGN_LINE_FRAMES = 4        # the line must be usable in this many model frames in a row before it is taken
SIGN_LINE_FAR_M = 20.0      # ... and its stop point at most this far ahead
SIGN_LINE_NEAR_M = 5.0      # ... and within this of the plan's: a line farther from it is some other line
SIGN_LINE_FWD_M = 2.0       # the law's point is never more than this beyond the plan's target of the same frame ...
SIGN_LINE_FWD_RATE = 1.0    # ... and goes away from the car no faster than this (m/s); toward it at once, but never into a stop that needs ...
SIGN_LINE_NEED = 1.7        # ... more than this (m/s^2), the time the braking takes to build included
SIGN_LINE_REST_M = 0.4      # the car comes to rest this much before the law's target (12 of 14 logged holds: 0.41 to 0.52 m): added, so that
                            # the setting is where the bumper really ends up
SIGN_LINE_GAP_M = 0.3       # what stopLineSP.wouldStopIn already leaves before the line (line_track.GAP_M, pinned by a test)
SIGN_LINE_FT_MIN = 0        # the setting ToyotaStopSignStopLineFt: how far before the middle of the line the front bumper stops
SIGN_LINE_FT_MAX = 6
SIGN_LINE_FT_DEFAULT = 1    # the owner's own stops: about 1 ft before it

# --- the painted line at a red light (RedLightStopLine, HL-FEAT(light-line)): the numbers above, and two of its own ---
LIGHT_LINE_BACK_M = 3.0     # a line more than this before the plan's own stop point is not used: a turn arrow before the line read as one 2 to
                            # 4 m short (2 of 38 lights, 2026-12-27). Logged at 10 lights (12-27 to 12-30): the plan's point was 5 m before to
                            # 1.2 m past the line's, median 1.6 m before, so 3 m leaves room for the stops this is for
LIGHT_LINE_MARGIN = 0.1     # m/s^2: with openpilot's stop past the line's, it acts once the line needs this much more braking than the planner asks

LIGHT_LINE_EASE_S = 0.25    # it does not start while the model is letting go of the brake: its action risen by more than ...
LIGHT_LINE_EASE = 0.15      # ... this over that time (a green; at the end of a normal stop it rises about 0.5 m/s^3, 0.13 here)

# --- one stop per sign (HL-FIX(sign-rearm)). In simulation a brake tap while pulling away wiped the memory of the stop, and
# the same sign, still reported, was taken again. Logged: the report ends 2-10 m past the stop, at most 16.3 ---
SIGN_SAME_START_M = 1.0     # the same sign: a report that was up before the car had moved this far from where the stop ended (seen on
                            # the road: the next sign's report began 3 m after a railway stop, that sign 25 m on) ...
SIGN_SAME_END_M = 17.0      # ... until this much travel, just past the longest report logged; a second sign nearer than about 25 m under one
                            # unbroken report is the driver's

# --- go after the accelerator at a stop sign (StopSign.go). Measured 2026-12: at 3 sign stops the hold was released by
# the accelerator, but stopped at the sign the model keeps its stop flag up, so the brake came back 0.15-0.25 s after
# the foot lifted (2-6 taps each). Once rolling the model itself asked to go (+0.4 m/s^2 by 0.7 m/s).
# Measured 2026-12-23 (and at both taps of 12-22): the go itself still let the brake come back. It started at 0.1 m/s^2
# and rose at 1 m/s^3, and while the foot was down the planner's cruise entry (in reset: the standing car's own accel, ~0)
# kept the planner's stop flag up. So the foot lifted onto a stop request (-2.0 for 0.07 s) and then onto a request below
# the hybrid's creep, which its PCM holds with the brake while PERMIT_BRAKING is set (it is below +0.3): 2,600 N for 0.4 s
# after a tap that had released the brake. The go accel is therefore asked in the first frame after the foot lifts, the
# cruise entry's stop flag is cleared while the planner is in reset, and the cruise law starts from the go accel ---
SIGN_GO_ACCEL = 1.2         # the model's entry is raised to at least this, at once. 0.6 until 2026-12-25: the owner pressed
                            # the accelerator again 0.8 s after the tap ("too gentle"); his own starts there are 1.0-2.6,
                            # the car's own start behind a car that moves off asked 1.55
SIGN_GO_TRAVEL_M = 3.0      # done after this much travel ...
SIGN_GO_V = 1.34            # ... at or above this speed (3 mph): the model drives on by itself from here
SIGN_GO_MAX_S = 5.0         # given up this long after the foot lifted if the car has not got there (something is in the way)
SIGN_GO_HELD_M = 1.5        # "this feature held the car here": within this of where the accelerator ended the hold
SIGN_GO_MODEL_BRAKE = 0.3   # the model braking harder than this ends it (standing at a sign it asks -0.1 to +0.1; rolling, +0.4 and up)
SIGN_GO_END_M = 6.0         # this much travel ends it whatever the speed (a foot held down at a crawl keeps no go alive)
SIGN_GO_ARM_BLOCK_M = 10.0  # a go taken on the camera alone: no arming for this much travel (as RELEASED_TRAVEL_M)
SIGN_GO_FADE_JERK = 1.5     # a go that ended by travel eases its floor out at this rate (1.2 -> 0 in 0.8 s)
SIGN_GO_CAM_PAST_M = 40.0   # after a go ended by travel the camera alone starts no new one for this much travel (its report
                            # outlived the sign by about 5 s / 15-20 m in the 2026-12 logs)
SIGN_GO_PAST_LEAD_M = 30.0  # ... and only while a car is ahead within this (the owner, 2026-12-20: with nobody ahead the second
                            # press after creeping up is a go; with someone ahead it is not)
