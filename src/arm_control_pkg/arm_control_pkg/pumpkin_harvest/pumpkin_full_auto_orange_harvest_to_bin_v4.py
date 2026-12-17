#!/usr/bin/env python3
"""Full-auto orange harvest v4 with selective arm speeds.

The newly re-taught bin poses are used exactly as saved.  Preparation and
normal arm transit run 1.5x faster than the v3 speed.  Moves into scan views
are servo-limit trapezoids and the post-scan return runs another 2.08x.  Bin hover,
bin descent and the open-gripper rise are timed from their joint change at
v2.TARGET_AVERAGE_JOINT_SPEED_DPS.  Pumpkin descent retains the v3
speed.  Gripper timing is unchanged.  After release, the gripper rises to bin
hover; the experimental non-last path can continue directly from there.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import numpy as np

from . import joint_trajectory
from . import pumpkin_auto_scan_count_orange_harvest as scan
from . import pumpkin_full_auto_orange_harvest_to_bin_v2 as v2


# v3 used 0.90 of the original duration.  Dividing that duration by 1.5 gives
# 0.60 of the original duration for all non-descent arm motions.
TRANSIT_DURATION_FACTOR = 0.60
# Post-scan return to centre (and cancel return) keep the 2.08x speed.
SCAN_EXTRA_SPEED_MULTIPLIER = 2.08
POST_SCAN_RETURN_SPEEDUP = 2.0
SCAN_ROTATION_DURATION_FACTOR = (
    TRANSIT_DURATION_FACTOR / SCAN_EXTRA_SPEED_MULTIPLIER
)
# Every move into a scan view (incl. the 120 deg -50 -> +70 crossing) is a
# trapezoid at 95 % of the servo profile (41.2 deg/s, 215 deg/s^2), so the
# servo follows without lag. The old quintic peaked at 1.875x its average:
# 30 deg 1.33 -> 0.96 s, 120 deg 5.33 -> 3.27 s, first -140 deg ~4.0 -> 3.78 s.
# Scan moves (incl. the first one from FOLDED/READY) are trapezoids led by
# joint1 at SCAN_TRAPEZOID_SPEED_DPS; the -50 -> +70 crossing (first positive
# view after a negative one) at SCAN_CROSSING_SPEED_DPS. joint1's servo
# profile is raised for each move to follow it (speed / SCAN_PROFILE_HEADROOM)
# and set back to the load phase's profile right after; every other joint
# stays under the load phase's profile (the move slows down if needed).
# 1.5x the previous 58 deg/s / 200 deg/s^2 sweep (time / 1.5): speed x1.5,
# acceleration x2.25 = 450 deg/s^2 (under the empty phase's 23 units).
# Crossing: speed x2 at the same acceleration (a full 2x in time would need
# 800 deg/s^2 = 38 units, far past the official 25 that tripped the supply).
# 30 deg 0.81 -> 0.54 s, crossing 2.36 -> 1.29 s, FOLDED -> -140 view ~1.85 s.
# Then 1.5x again in speed (130 / 174 deg/s) at the same 450 deg/s^2: the
# 30 deg steps are acceleration-bound (0.54 -> 0.52 s), the crossing
# 1.30 -> 1.08 s, FOLDED -> -140 view 1.85 -> 1.39 s.
# x1.2 x1.1 again for every scan move but the crossing (130 -> 171.6 deg/s;
# the 30 deg steps stay acceleration-bound).
# Now every scan move runs at 95 % of the motion profile (SCAN_* below
# MOTION_LOADS): was 171.6 / 174 deg/s at 450 deg/s^2.
SCAN_PROFILE_HEADROOM = 0.95
PROFILE_VELOCITY_UNIT_DPS = 1.374      # 0.229 rpm
PROFILE_ACCEL_UNIT_DPS2 = 21.46        # 214.577 rev/min^2
DESCENT_DURATION_FACTOR = 0.90
MIN_ROTATION_DURATION_SEC = 2.0

# Load-graded arm speed, everything but the descent to grasp (and the grasp
# itself). Each phase runs commanded move times `speedup` x faster on a
# raised servo profile of the 5 joints (not the gripper), but never faster
# than that profile allows: LoadAwareOmxFollower floors every quintic move at
# its peak speed (1.875 x average) and peak acceleration (5.77 x delta / T^2).
# Velocity rises with the speedup; acceleration stays at 23 units (494 deg/s^2,
# below the official 25 that tripped the supply, omx_f/config.py). So long
# moves get the full 2.25x (= 1.5 x 1.5), short ones stop at the acceleration
# floor. The descent keeps the default profile and timing.
# Units: velocity 1.374 deg/s, acceleration 21.46 deg/s^2.
# Profile Acceleration for every motion phase (21.46 deg/s^2 per unit).
# The official 25 once tripped the supply, so 23 was the ceiling; trying
# above it now. Power trip (servos go limp, arm drops) -> step back down:
# 25 = +4 %, 28 = +10 %, 32 = +18 % (28 and 32 ran clean), 40 = +32 % on
# acceleration-bound moves vs 23. Trip -> back to 32.
# 2026-11-08: every profile velocity below x SPEED_SCALE (user's call; 1.0 =
# the measured set: 140 was what joint1 really follows loaded, so above it
# the servo may lag / overshoot again - re-measure with
# tools.arm_vibration_measure). Capped at the Velocity Limit 265.
# 2026-11-08: x1.4 again (1.3 -> 1.82), with every profile acceleration
# x ACCEL_SCALE 1.4 (user's call; untested). Power trip / flung pumpkin /
# [미끄러짐] logs -> ACCEL_SCALE back to 1.0 first.
SPEED_SCALE = 1.82
ACCEL_SCALE = 1.4
# 2026-11-08: x1.3 more on top of ACCEL_SCALE for the scan ("empty" + scan
# joint1), the carry to the bin hover ("held" / "held_plus") and the empty
# arm to the next pumpkin ("transit") (user's call; untested). Trip / flung
# pumpkin / [미끄러짐] -> back to 1.0.
PHASE_ACCEL_SCALE = 1.3
# 2026-11-10 (user): the scan moves and the move to the first view x1.3
# (speed and acceleration). The speed is capped by the Velocity Limit 265
# (255 -> 265: joint1 under load tops out lower anyway), so the gain is
# mostly the acceleration. Settle timeouts / trip -> 1.0.
SCAN_SPEED_SCALE = 1.3  # 2026-11-10: x1.3 (the later x1.2 rolled back for the scan, user)
# 2026-11-10 (user): every move after the scan x1.5 (speed and acceleration):
# to the pumpkin, the descent, the lift and the carry to the bin hover
# (TRANSIT_*, PLUS_SIDE_HELD_ACCEL, FAST_DESCENT_*, FINAL_DESCENT_ACCEL). Not
# the release (held_plus_drop / held_slow) nor the scan / park. The speed is
# capped at the Velocity Limit 265, so the gain is the acceleration.
# Trip / flung pumpkin / [미끄러짐] -> 1.0.
POST_SCAN_SPEED_SCALE = 1.5 * 1.5 * 1.2 * 1.5 * 1.2 * 1.2  # 2026-11-10: x1.5, x1.5, x1.2, x1.5, x1.2, x1.2 (user)


def scaled_velocity(units: float) -> int:
    return int(min(265, round(units * SPEED_SCALE)))


def scaled_accel(units: float) -> int:
    return int(round(units * ACCEL_SCALE))


MOTION_ACCEL = scaled_accel(40 * PHASE_ACCEL_SCALE)  # "empty" (scan)


# Profile Velocity (1.374 deg/s per unit): 200 = 274.8 deg/s (130, 170 ran
# clean). XL430-W250 joints: Velocity Limit 265, ~57 rpm (249) unloaded at
# 12 V, so loaded they may lag here -> back to 170.
MOTION_VELOCITY = scaled_velocity(200)
MOTION_SPEEDUP = 6.0  # quintic moves: duration / 6, floored at the profile
# Carrying the pumpkin to the bin ("held") and the empty arm's moves after a
# release / to the next pumpkin ("transit"): most are acceleration-bound
# (76 deg: 0.61 s at 40), so these raise it (60: ~18 % shorter) and the
# velocity to the scan joint1's 250 (343 deg/s, below the Velocity Limit
# 265). The scan ("empty") and the descent to grasp keep 200 / 40. Power
# trip or a pumpkin flung from the gripper -> back to 200 / 40.
# 2026-11-07: raised to the Velocity Limit 265 (364 deg/s; XL430 tops out
# near 340 anyway), then accel 80 -> 160 (3434 deg/s^2; accel-bound moves
# ~30 % shorter than at 80). Untested above 250 / 60.
# 2026-11-07 vibration log: under load joint1 really tops out at ~190-200
# deg/s, not the 346 commanded at 265: it lagged 44 deg when the stream
# ended, then overshot ~1.9 deg and rang. 140 (183 deg/s at 95 %) is what it
# can follow, so it brakes on our trapezoid (real time about the same).
REAL_SPEED_VELOCITY = scaled_velocity(140)
TRANSIT_VELOCITY = scaled_velocity(140 * POST_SCAN_SPEED_SCALE)  # was REAL_SPEED_VELOCITY
TRANSIT_ACCEL = scaled_accel(175 * PHASE_ACCEL_SCALE * POST_SCAN_SPEED_SCALE)  # 2026-11-07: 160 -> 175
# Straight down from the stop above the pumpkin to +30 mm, and the +40 mm
# lift after the grasp: very fast (2026-11-07, untested). The last 30 mm
# down stays on "descent" (200 / 40).
# The descent to grasp is not POST_SCAN_SPEED_SCALE'd (2026-11-10, user:
# rolled back); the +40 mm lift is ("lift" below).
FAST_DESCENT_VELOCITY = REAL_SPEED_VELOCITY
FAST_DESCENT_ACCEL = scaled_accel(175)  # 2026-11-07: 200 -> 175
# The last 30 mm down to the grasp ("descent"; was MOTION_ACCEL 40, shared
# with the scan's "empty", which keeps 40).
FINAL_DESCENT_ACCEL = scaled_accel(80)
PLUS_SIDE_HELD_ACCEL = TRANSIT_ACCEL  # 2026-11-07: 120 -> 175; "held_plus": plus side carry (drop: held_plus_drop)
MOTION_LOADS = {
    # load: (speedup, Profile Velocity, Profile Acceleration)
    # 4.0: 130 = 178.6 deg/s, 494 deg/s^2 (was 2.97 / 90 = 123.7 deg/s).
    # Most moves are acceleration-bound; velocity speeds up the long ones.
    # The descent to grasp runs on the same fast profile (was 1.0 / 30 / 10);
    # its quintic still ends at zero speed on the pumpkin.
    "empty": (MOTION_SPEEDUP, MOTION_VELOCITY, MOTION_ACCEL),
    "held": (MOTION_SPEEDUP, TRANSIT_VELOCITY, TRANSIT_ACCEL),
    # Plus-side pumpkin (joint1 > 0 at the grasp) carried over Pinky: the
    # same moves at PLUS_SIDE_HELD_ACCEL (2026-11-07; now equal to TRANSIT_ACCEL).
    "held_plus": (MOTION_SPEEDUP, TRANSIT_VELOCITY, PLUS_SIDE_HELD_ACCEL),
    "transit": (MOTION_SPEEDUP, TRANSIT_VELOCITY, TRANSIT_ACCEL),
    "descent": (MOTION_SPEEDUP, MOTION_VELOCITY, FINAL_DESCENT_ACCEL),
    # stop above the pumpkin -> +30 mm, and the +40 mm lift (see FAST_DESCENT_*)
    "descent_fast": (MOTION_SPEEDUP, FAST_DESCENT_VELOCITY, FAST_DESCENT_ACCEL),
    # the +40 mm lift after the grasp: descent_fast x POST_SCAN_SPEED_SCALE
    "lift": (MOTION_SPEEDUP, TRANSIT_VELOCITY,
             scaled_accel(175 * POST_SCAN_SPEED_SCALE)),
    # FOLDED -> first scan view: descent_fast's profile x SCAN_SPEED_SCALE
    "first_view": (MOTION_SPEEDUP, scaled_velocity(140 * SCAN_SPEED_SCALE),
                   scaled_accel(175 * SCAN_SPEED_SCALE)),
    # ㉒ final park after the last pumpkin (Pinky already left): its planned
    # time (~5 s) on the driver's default profile, not the fast phases.
    "park": (1.0, scaled_velocity(30), scaled_accel(10)),
    # From v2.SLOW_LOAD_FROM_PUMPKIN on, the full bin bounces fast drops out:
    # only the descent hover -> drop at ~half the speed (the carry stays
    # "held"). Still bouncing -> lower further.
    "held_slow": (3.0, scaled_velocity(100), scaled_accel(20)),
    # The held pumpkin's last move, hover -> drop, at half speed, both sides
    # since 2026-11-07 (velocity x0.5, acceleration x0.25 = the same
    # trapezoid in 2x time). The name stays from when it was plus side only.
    "held_plus_drop": (MOTION_SPEEDUP, scaled_velocity(132), scaled_accel(40)),  # was 265 // 2, 160 // 4
    # The last cleanup (FINAL_PARK_LOAD; 2026-11-10, user: "transit" was too
    # fast, 179 deg in 0.54 s): 95 deg/s, 570 deg/s^2 -> ~2 s for 179 deg.
    "final_park": (MOTION_SPEEDUP, scaled_velocity(40), scaled_accel(20)),
}
# Scan moves are joint1-led trapezoids; only joint1 moves between views, so
# its profile is raised past the phase's for each move (move_to_scan_view)
# and set back after: 250 / 70 units -> 326 deg/s, 1427 deg/s^2 at 95 %
# (30 deg steps 0.29 s, the -50 -> +70 crossing 0.60 s; 230 / 50: 0.35 /
# 0.70 s; the 200 / 40 phase: 0.39 / 0.78 s). 250 ~ the XL430's unloaded
# 57 rpm at 12 V (Velocity Limit 265). Scan settle timeouts -> lower the
# acceleration (50); trip -> MOTION_VELOCITY / MOTION_ACCEL.
SCAN_JOINT1_VELOCITY = scaled_velocity(140 * SCAN_SPEED_SCALE)  # was REAL_SPEED_VELOCITY
# 70 ran 0.30 s steps but rang joints 2-4: settles 0.65-1.0 s (two timeouts).
# 2026-11-07: 100 anyway (user's call); watch the [스캔 안정] lines, back to
# 50 if the settles grow.
SCAN_JOINT1_ACCEL = scaled_accel(100 * PHASE_ACCEL_SCALE * SCAN_SPEED_SCALE)
# Frames per scan view (scan's 5 / 3 / 4): a pumpkin counts at a view when
# SCAN_MIN_VIEW_HITS of SCAN_FRAMES agree (1 = any single frame; the views and
# the cross-view merge still filter it), after SCAN_FLUSH_FRAMES stale ones
# (the capture buffer is 1 frame). ~0.15-0.2 s less per view. More false or
# missed pumpkins -> 5 / 3 / 4 again.
SCAN_FRAMES = 5  # 2026-11-09: 3 -> 5 (user)
SCAN_MIN_VIEW_HITS = 1  # 2026-11-10: 3 -> 2 -> 1 (user: any one frame counts)
SCAN_FLUSH_FRAMES = 1  # 2026-11-10: 2 -> 1 (user; the capture buffer is 1 frame)
# -60 deg sees the pumpkins near Pinky's side, often in that view only: 5
# frames there (still SCAN_MIN_VIEW_HITS of them), ~0.2 s more.
SCAN_FRAMES_BY_VIEW = {-60: 7, 70: 7}  # 2026-11-10: -60 and +70 at 7 (user)
SCAN_TRAPEZOID_SPEED_DPS = (
    SCAN_PROFILE_HEADROOM * SCAN_JOINT1_VELOCITY * PROFILE_VELOCITY_UNIT_DPS)
SCAN_CROSSING_SPEED_DPS = SCAN_TRAPEZOID_SPEED_DPS
SCAN_TRAPEZOID_ACCEL_DPS2 = (
    SCAN_PROFILE_HEADROOM * SCAN_JOINT1_ACCEL * PROFILE_ACCEL_UNIT_DPS2)

BIN_HOVER_MIN_DURATION_SEC = 1.0
BIN_DESCENT_MIN_DURATION_SEC = 1.0
OPEN_GRIPPER_RISE_MIN_DURATION_SEC = 1.9
# ㉑ cleanup keeps the fold on the shared 21.9 deg/s safety limit.
LAST_PUMPKIN_GRIPPER_RESTORE_DURATION_SEC = 1.5
LAST_PUMPKIN_FOLD_MIN_DURATION_SEC = 1.5
LAST_PUMPKIN_CENTER_RETURN_DURATION_SEC = 1.7
LAST_PUMPKIN_CENTER_SETTLE_SEC = 0.5
PARK_MIN_DURATION_SEC = 1.5
# The final park after the last pumpkin runs as a trapezoid on this load
# (2026-11-09; was the slow "park" load, ~8 s from the defect bin). None =
# the slow park again. Too violent at PARK -> "empty" (lower accel).
FINAL_PARK_LOAD = "final_park"  # was "transit" (2026-11-10: too fast)
FINAL_PARK_GRIPPER_SEC = 0.3  # its gripper close, during the fold (was 2.0 s)
LAST_PUMPKIN_CLEANUP_SPEEDUP = 3.0
DIRECT_LAST_FOLD_TO_PARK = True
DIRECT_LAST_HOVER_TO_PARK = True
BIN_FOLD_DURATION_SEC = 8.0 * TRANSIT_DURATION_FACTOR
NEXT_TARGET_GRIPPER_RESTORE_DURATION_SEC = 3.0 / 1.6
# After releasing a pumpkin, restore the gripper to its default width at twice
# the current speed. This applies to both intermediate and final pumpkins.
BIN_GRIPPER_RESTORE_EXTRA_SPEEDUP = 2.0
NEXT_TARGET_FOLD_SPEEDUP = 1.6
# Fruit-release wait after the gripper starts opening. 0: the arm rises while
# the gripper opens (RELEASE_WHILE_RISING); the pumpkin drops from ~50 mm.
BIN_SETTLE_SEC = 0.0
RELEASE_WHILE_RISING = True
# Short pause after an arm-motion waypoint.  The separate 0.7 s fruit-release
# wait remains unchanged so the pumpkin can clear the gripper.
BIN_WAYPOINT_SETTLE_SEC = 0.3
# Release right at the drop pose, no settle wait first (it drops into the
# bin; the arm's last fraction of a degree does not matter). Was the 0.3 s
# waypoint settle, which the faster held moves tended to use up.
BIN_DROP_SETTLE_SEC = 0.0
# v2.SLOW_LOAD_FROM_PUMPKIN on: release this much lower (v5 makes
# v2._BIN_SLOW_DROP_JOINTS; still above the taught drop pose), settle there,
# open fully, let the pumpkin land, only then rise (no rise-while-open).
SLOW_LOAD_DROP_LOWER_M = 0.020
SLOW_LOAD_DROP_SETTLE_SEC = 0.0  # the slow descent itself matters most
SLOW_LOAD_RELEASE_WAIT_SEC = 0.2
# Release opening from the base 3.0 s: 3.0 s / 12.0 = 0.25 s (was 0.75 s).
# The gripper servo's profile (30 / 10: 41 deg/s, 215 deg/s^2) could not
# follow even 0.75 s, so it is off (0 = no limit) for the release only and
# restored after; the gripper's current limit still bounds its force.
BIN_RELEASE_GRIPPER_SPEEDUP = 15.84  # 0.189 s (14.4 = 0.208 s, 12.0 = 0.25 s)
BIN_RELEASE_GRIPPER_DURATION_SEC = (
    scan.grasp.GRIPPER_OPEN_DURATION_SEC / BIN_RELEASE_GRIPPER_SPEEDUP
)
DIRECT_NEXT_TARGET_FROM_BIN_HOVER = True
# ㉔ Pinky departs as soon as the LAST pumpkin's open gripper has risen to the
# bin hover pose and settled (⑲ + BIN_SETTLE_SEC): v5 sends one Action
# feedback status="departure_ready"; ㉑/㉒ continue while Pinky drives. Same
# name/meaning on Pinky (pinky_camera_drive.camera_straight_drive). False =
# Pinky departs on the final /harvest result as before.
ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE = True
# By request: send that departure_ready as soon as the LAST pumpkin's gripper
# has opened (before the 0.7 s drop wait and the rise). The gripper is then
# still ~11 cm down in the Pinky bin (drop pose 111.9 mm below bin hover):
# if Pinky's bin hits the arm, set False = after the rise + settle again.
DEPARTURE_AT_LAST_RELEASE = True
DIRECT_HOVER_BYPASS_APPROACH_DELTA_GUARD = True

# Pure pre-planning is enabled; feedback/collision-dependent experiments stay
# opt-in until they are verified on the real arm and camera.
# Feedback settles: continue once joints are stable, never wait longer than
# the old fixed time (no stable feedback = the old fixed wait).
ENABLE_ADAPTIVE_ARM_SETTLE = True
ENABLE_PRECOMPUTED_HARVEST_PLANS = False
ENABLE_JOINT_COST_TARGET_ORDER = False
ENABLE_ADAPTIVE_SCAN_SETTLE = True
ENABLE_ADAPTIVE_SCAN_EARLY_EXIT = False
ENABLE_CONTINUOUS_SAFE_APPROACH = False
ENABLE_DIRECT_FINAL_APPROACH = True
ENABLE_SKIP_HIGH_APPROACH = True
# Every pumpkin: stop at +80 mm above it (that travel is fast; only the
# descent from +80 mm stays 1x), the first one like the rest.
SPLIT_HOVER_TRAVEL_FROM_DESCENT = True
# Height of that stop (and of the grasp-miss rise) above the grasp: the
# descent starts here. Was 80 mm, then 50 mm, 60 mm; 2026-11-07: 120 mm, a
# safe travel height (the move there swept low over the other pumpkins),
# then straight down: fast to +30 mm (FAST_DESCENT_*), slow the last 30 mm.
# Out of reach at 120 mm (r > ~0.24 m): APPROACH_FALLBACK_HEIGHT_M.
# Above the 40 mm lift via (LIFT_TO_FOLD_VIA_CLEARANCE_M).
APPROACH_HEIGHT_M = 0.120
APPROACH_FALLBACK_HEIGHT_M = 0.060
# The 120 -> 30 mm step turns a joint up to ~57 deg (sum ~113): the descent
# IK-continuity guard (base, 25 / 65 for 30 mm steps) is widened to this.
# An elbow flip still changes joints by > 100 deg.
DESCENT_GUARD_SINGLE_DEG = 60.0
DESCENT_GUARD_TOTAL_DEG = 120.0
# The moves to the next pumpkin (the joint1 rotation, +80 mm above it) and
# the open-gripper rise back to bin hover are trapezoids at the load phase's
# servo profile, not quintics (which peak at 1.875x their average): the same
# joint-space paths, ~1.5x shorter (76 deg: 1.05 s; 100 deg rotation: ~1.3 s
# instead of ~2.0 s). The descent from +80 mm is unchanged.
HIGH_APPROACH_TRAPEZOID = True
# No extra cap: trapezoids run at 95 % of the phase's profile acceleration.
HIGH_APPROACH_ACCEL_DPS2 = math.inf
# Held pumpkin: rotate-to-hover and the descent to the drop pose in one
# blended move (hover passed in motion). The first pumpkin still stops at
# hover while the pre-scan waits for /harvest there.
ENABLE_CONTINUOUS_HELD_TRANSPORT = True
# From bin hover straight to +80 mm above the next pumpkin in one trapezoid
# (rotation and unfold together); no joint1 rotation stop first.
ENABLE_SKIP_PREALIGN_ROTATION = True
# Held pumpkin: grasp -> ~+40 mm -> fold -> bin hover -> drop as load-profile
# trapezoids (same waypoints; the quintics peak at 1.875x their average).
# The first pumpkin keeps v2's moves while the pre-scan waits at hover.
ENABLE_TRAPEZOID_HELD_TRANSPORT = True
# Also skip the fold pose: ~+40 mm straight to bin hover (~0.5 s shorter, but
# the held pumpkin passes lower over the field). Always, regardless of the map:
HELD_TRANSPORT_SKIP_FOLD = False
# Map-aware: skip the fold only when that +40 mm -> hover path keeps the held
# pumpkin clear of every pumpkin still on the field (scan XY, pumpkins as
# upright cylinders). Measured pumpkins: 35 mm across, 20 mm tall.
MAP_AWARE_FOLD_SKIP = True
# Shortcuts (this fold skip and ENABLE_SKIP_PREALIGN_ROTATION) only on the
# minus side (joint1 < 0): on the plus side the unfolded arm swings into
# Pinky, so it rotates folded first, as before.
MINUS_SIDE_SHORTCUTS_ONLY = True
# 2026-11-08: the minus side grasps the plus side's way too (user's call,
# steadier): rotate folded first, then +80 mm, and fold after the lift.
# False = no shortcuts on either side (~0.5-1 s more per minus pumpkin);
# True = the minus-side shortcuts above again.
MINUS_SIDE_SHORTCUTS = False
# Plus-side pumpkin carried back to the bin hit Pinky: its fold and the bin
# hover it swings to are passed this much higher (IK; see raised_pose), then
# it goes down to the usual hover / drop. 0 = off. Still hits -> raise it.
# 15 mm still hit Pinky's top (2026-11-07) -> 30 mm -> 45 mm.
PLUS_SIDE_HELD_RAISE_M = 0.045
# Plus side, between the raised fold and the raised bin hover: a via pose at
# the middle joint1, the smaller of their reaches, this much above the higher
# of the two (2026-11-07, still hitting Pinky). 0 = off. A taught one
# (tools.pumpkin_new_bin_pose_teach --plus-mid) replaces it while its file
# exists.
PLUS_SIDE_MID_RAISE_M = 0.020
# Plus side: hold still this long at the bin hover before going down to the
# drop (the slow load's descent too), so the swing settles. 0 = off.
PLUS_SIDE_HOVER_PAUSE_SEC = 0.15  # 2026-11-08: 0.5 -> 0.2 -> 0.3 -> 0.15
MINUS_SIDE_HOVER_PAUSE_SEC = 0.15  # minus-side pumpkins (0.3 -> 0.2 -> 0.3 -> 0.15)
PLUS_MID_POSE_PATH = Path(__file__).with_name("pumpkin_plus_mid_pose.json")
# A raised pose whose IK moves a joint more than this is not used (elbow
# flip / unreachable): the usual pose then.
RAISE_MAX_JOINT_CHANGE_DEG = 20.0
# Plus-side pumpkins (joint1 > 0 at the grasp) are loaded this far off the
# taught bin poses (hover, drop, slow drop, all moved the same; arm frame
# m: -y = to the arm's right looking out along +x). (0, 0, 0) = off.
# 2026-11-07: 1 cm -> 3 cm -> back 2 cm left = 1 cm (the drop poses may need
# the wrist flatter, RAISE_PITCH_OFFSETS_DEG, within RAISE_MAX_JOINT_CHANGE_DEG).
PLUS_SIDE_BIN_SHIFT_M = (0.0, -0.010, 0.0)
PUMPKIN_RADIUS_M = 0.0175
PUMPKIN_HEIGHT_M = 0.020
FIELD_CLEARANCE_M = 0.020   # added both sideways and above
PATH_CHECK_SAMPLES = 40
# Empty-arm travel to +60 mm vs the pumpkins still on the field (2026-11-07,
# it brushed the ones on its way). Blocked: the tool comes within
# PATH_OBSTACLE_REACH_M (xy) of one while lower than
# PATH_OBSTACLE_TOP_ABOVE_GRASP_M above the grasp height (pumpkin + stem +
# open fingers; the 20 mm PUMPKIN_HEIGHT_M above is too small for this).
# The last stretch straight above the target (PATH_TARGET_ZONE_M) is not
# checked. Then it goes via the first of SAFE_TRANSFER_RAISES_M higher above
# the target whose path is clear, and down from there. Tune on the field.
PATH_OBSTACLE_REACH_M = 0.060
PATH_OBSTACLE_TOP_ABOVE_GRASP_M = 0.070
PATH_TARGET_ZONE_M = 0.020
SAFE_TRANSFER_RAISES_M = (0.040, 0.080)
# Order (after the first pumpkin): next the first one whose direct path from
# the bin hover is clear of the others (approach_path_blocker); none -> as is.
ENABLE_CLEAR_PATH_ORDER = True
ENABLE_CONTINUOUS_APPROACH_TO_GRASP = False
ENABLE_DIRECT_LIFT_TO_ESCAPE = True
# Rotate to the bin and unfold to bin hover in one move (no stop between).
ENABLE_ROTATE_TO_HOVER = True
# Start harvesting at the last scan view (no centre return); the first target
# is the ripe pumpkin closest in joint1 to it, the rest stay in distance order.
ENABLE_HARVEST_FROM_LAST_SCAN_VIEW = True

ARM_SETTLE_MIN_SEC = 0.10
ARM_SETTLE_STABLE_WINDOW_SEC = 0.15
ARM_SETTLE_POSITION_TOLERANCE_DEG = 0.5
ARM_SETTLE_VELOCITY_TOLERANCE_DPS = 0.5
# Scan views only. One encoder tick (0.088 deg) per 50 ms sample reads as
# 1.76 deg/s, so the 0.5 deg/s / 50 ms check above never passed at a scan view
# (every view waited the full 1.0 s). Sample every 0.15 s: one tick of jitter
# = 0.59 deg/s passes, real motion > 1 deg/s does not.
# Now sampled every 0.03 s with the velocity still taken over >= 0.15 s
# (same jitter rejection), held stable for 0.10 s: the settle ends at
# ~0.25 s instead of stepping 0.46 / 0.61 / 0.76 s on the 0.15 s grid.
SCAN_SETTLE_SAMPLE_PERIOD_SEC = 0.03
SCAN_SETTLE_VELOCITY_BASELINE_SEC = 0.15
SCAN_SETTLE_STABLE_WINDOW_SEC = 0.10
# 2026-11-10: 1.0 -> 2.5 (user): the settle mostly waited on joint1 at
# ~1.1 deg/s. 2.5 deg/s = 0.08 deg per 30 fps frame (~0.3 mm at 0.2 m).
SCAN_SETTLE_VELOCITY_TOLERANCE_DPS = 2.5
# Joints 2-4 (and the wrist) may still ring this fast at a view: 3 deg/s is
# 0.1 deg per 30 fps frame, nothing in the image; joint1 (the scan geometry)
# keeps 1 deg/s.
SCAN_SETTLE_OTHER_VELOCITY_TOLERANCE_DPS = 3.0
# Position is checked on joint1 only: field logs showed joint3 holding a
# constant ~2.3 deg sag at every view (also present when calibrated), which
# kept every view at the 1.0 s timeout. Joint1 is what the scan geometry
# measures; all joints must still be still (velocity check).
SCAN_SETTLE_POSITION_TOLERANCE_DEG = 1.0
SCAN_SETTLE_POSITION_JOINTS = (0,)

_ORIGINAL_MOVEMENT_DURATION = scan.multi.movement_duration
# Pre-scan only (v5 sets it per run): called once, holding the first pumpkin
# at bin hover, until Pinky's /harvest arrives. False = the wait was dropped
# (server restart/stop): keep holding with torque on, never move or release.
wait_at_hover_before_first_drop = None
_direct_hover_pending = False
_last_pumpkin_cleanup_completed = False
_direct_last_park_pending = False
_direct_last_park_duration = None


def reset_direct_hover_state() -> None:
    global _direct_hover_pending, _last_pumpkin_cleanup_completed
    global _direct_last_park_pending, _direct_last_park_duration
    _direct_hover_pending = False
    _last_pumpkin_cleanup_completed = False
    _direct_last_park_pending = False
    _direct_last_park_duration = None
    v2._precomputed_harvest_plans.clear()
    v2._held_at_bin_hover = False
    v2._held_at_bin_drop = False


def complete_direct_hover_transition() -> None:
    global _direct_hover_pending
    _direct_hover_pending = False


def should_bypass_direct_hover_approach_delta_guard() -> bool:
    """Bypass only the folded-pose soft guard during a real hover transfer."""
    return bool(
        DIRECT_NEXT_TARGET_FROM_BIN_HOVER
        and DIRECT_HOVER_BYPASS_APPROACH_DELTA_GUARD
        and _direct_hover_pending
    )


def should_use_continuous_safe_approach() -> bool:
    return bool(ENABLE_CONTINUOUS_SAFE_APPROACH)


def should_use_direct_final_approach() -> bool:
    return bool(ENABLE_DIRECT_FINAL_APPROACH)


def should_skip_high_approach() -> bool:
    # Skipping the +80 mm stop merged the move to the pumpkin with the descent,
    # all at the descent's 1x. Every pumpkin (the first from the scan view,
    # the rest from bin hover) stops at +80 mm (fast trapezoid), then
    # descends at 1x.
    if SPLIT_HOVER_TRAVEL_FROM_DESCENT:
        return False
    return bool(ENABLE_SKIP_HIGH_APPROACH)


def should_use_continuous_approach_to_grasp() -> bool:
    return bool(ENABLE_CONTINUOUS_APPROACH_TO_GRASP)


def shortcut_allowed(joints) -> bool:
    """MINUS_SIDE_SHORTCUTS_ONLY: a shortcut only for a minus-side pumpkin;
    MINUS_SIDE_SHORTCUTS False: none on either side (plus-side way)."""
    if not MINUS_SIDE_SHORTCUTS:
        return False
    return not MINUS_SIDE_SHORTCUTS_ONLY or float(joints[0]) < 0.0


def should_skip_prealign_rotation(prealign=None) -> bool:
    return bool(ENABLE_SKIP_PREALIGN_ROTATION) and (
        prealign is None or shortcut_allowed(prealign))


def should_rotate_to_hover() -> bool:
    return bool(ENABLE_ROTATE_TO_HOVER)


def should_use_direct_lift_to_escape() -> bool:
    return bool(ENABLE_DIRECT_LIFT_TO_ESCAPE)


# Same pumpkin (a re-scan's new cluster of one in hand / in the bin) when
# closer than this. Not scan.DUPLICATE_DISTANCE_M (50 mm): touching pumpkins
# sit ~45-50 mm apart, and at 50 mm the target's own neighbours vanished from
# the grasp-roll and path checks (3 touching pumpkins, 2026-11-09).
FIELD_SAME_PUMPKIN_M = 0.030


def field_obstacle_clusters() -> list:
    """The pumpkins still on the field: the scan's, minus the one in hand
    and those in the bin (and anything within FIELD_SAME_PUMPKIN_M of them:
    a re-scan finds the same pumpkin as a new cluster)."""
    gone = [c for c in [v2._current_target, *v2._harvested] if c is not None]
    return [
        c for c in v2._field_clusters
        if not any(math.hypot(c.x - g.x, c.y - g.y) <= FIELD_SAME_PUMPKIN_M
                   for g in gone)
    ]


def field_obstacles() -> list[tuple[float, float]]:
    """XY of field_obstacle_clusters()."""
    return [(c.x, c.y) for c in field_obstacle_clusters()]


def held_path_is_clear(arm, grasp, start, end) -> bool:
    """The joint-space line start -> end (a trapezoid's path) keeps the held
    pumpkin's bottom clear of every field pumpkin. Its bottom is taken as the
    floor at `grasp` (flat field): height above the floor = tool z - grasp z.
    No kinematics or no scan map: False (keep the fold)."""
    kin = getattr(arm, "kin", None)
    if kin is None or not v2._field_clusters:
        return False
    obstacles = field_obstacles()
    z0 = float(kin.forward(grasp)[2])
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    reach = 2.0 * PUMPKIN_RADIUS_M + FIELD_CLEARANCE_M
    for s in np.linspace(0.0, 1.0, PATH_CHECK_SAMPLES):
        x, y, z = kin.forward(start + s * (end - start))
        if z - z0 >= PUMPKIN_HEIGHT_M + FIELD_CLEARANCE_M:
            continue
        for ox, oy in obstacles:
            if math.hypot(x - ox, y - oy) < reach:
                print(f"[경로] 접힘 유지: 호박 ({ox:+.3f}, {oy:+.3f}) 위를 "
                      f"{(z - z0) * 1000:.0f}mm 높이로 지납니다.")
                return False
    print(f"[경로] 접힘 생략: +40mm→상공 경로에 호박이 없습니다 "
          f"(남은 호박 {len(obstacles)}개).")
    return True


def shifted_pose(arm, joints, dxyz_m, *, keep_joint1: bool = False,
                 pitch_offsets_deg=(0.0,)):
    """`joints` with the tool moved by dxyz_m, same wrist roll and pitch (or
    the first of pitch_offsets_deg that works); None when there is no
    kinematics or no close IK solution."""
    kin = getattr(arm, "kin", None)
    if kin is None:
        return None
    q0 = np.asarray(joints, dtype=float)
    xyz = np.asarray(kin.forward(q0), dtype=float)[:3] + np.asarray(dxyz_m, dtype=float)
    problem = ""
    for offset in pitch_offsets_deg:
        try:
            q = np.asarray(kin.inverse(
                tuple(xyz), q0, pitch=kin.tool_pitch(q0) + math.radians(offset),
                roll=float(q0[4])), dtype=float)
        except ValueError as error:
            problem = f"IK 실패: {error}"
            continue
        q[4] = q0[4]
        if keep_joint1:
            q[0] = q0[0]
        change = float(np.max(np.abs(np.degrees(q - q0))))
        if change > RAISE_MAX_JOINT_CHANGE_DEG:
            problem = f"관절 변화 {change:.1f}도"
            continue
        return q
    print(f"[자세 이동] {problem}, 기존 자세 사용")
    return None


# Near the arm's reach (the bin poses) the same pitch rises only ~20 mm or
# needs > RAISE_MAX_JOINT_CHANGE_DEG for the plus-side bin shift: then the
# tool tilts up to 30 deg flatter (it still carries the pumpkin).
RAISE_PITCH_OFFSETS_DEG = (0.0, -5.0, -10.0, -15.0, -20.0, -25.0, -30.0)


def raised_pose(arm, joints, dz_m: float):
    """`joints` with the tool dz_m higher (same joint1 and roll; the same
    pitch if it reaches, else the least flatter one in RAISE_PITCH_OFFSETS_DEG)."""
    return shifted_pose(arm, joints, (0.0, 0.0, dz_m), keep_joint1=True,
                        pitch_offsets_deg=RAISE_PITCH_OFFSETS_DEG)


# Bin poses as loaded (v5: reset_bin_side_poses) and their plus-side shift.
_bin_base_poses = None
_bin_plus_poses = None


def reset_bin_side_poses() -> None:
    global _bin_base_poses, _bin_plus_poses
    _bin_base_poses = (v2._BIN_HOVER_JOINTS, v2._BIN_DROP_JOINTS,
                       v2._BIN_SLOW_DROP_JOINTS)
    _bin_plus_poses = None


def select_bin_side(arm, plus: bool) -> None:
    """At the grasp: this pumpkin's bin poses (PLUS_SIDE_BIN_SHIFT_M)."""
    global _bin_plus_poses
    if _bin_base_poses is None:
        return
    poses = _bin_base_poses
    if plus and any(PLUS_SIDE_BIN_SHIFT_M):
        if _bin_plus_poses is None:
            shifted = tuple(None if q is None else shifted_pose(
                arm, q, PLUS_SIDE_BIN_SHIFT_M, pitch_offsets_deg=RAISE_PITCH_OFFSETS_DEG)
                            for q in _bin_base_poses)
            ok = all(s is not None for s, q in zip(shifted, _bin_base_poses) if q is not None)
            _bin_plus_poses = shifted if ok else _bin_base_poses
            dx, dy, dz = (np.asarray(PLUS_SIDE_BIN_SHIFT_M) * 1000).tolist()
            print(f"[플러스 적재 위치] 적재함 자세 이동 ({dx:+.0f}, {dy:+.0f}, {dz:+.0f}) mm"
                  if ok else "[플러스 적재 위치] IK 실패: 기존 적재 위치 사용")
        poses = _bin_plus_poses
    v2._BIN_HOVER_JOINTS, v2._BIN_DROP_JOINTS, v2._BIN_SLOW_DROP_JOINTS = poses


def held_return_poses(arm, prealign):
    """(fold, raised bin hover or None) for carrying the held pumpkin back:
    plus side (joint1 > 0) both PLUS_SIDE_HELD_RAISE_M higher."""
    if (PLUS_SIDE_HELD_RAISE_M <= 0.0 or float(prealign[0]) <= 0.0
            or v2._BIN_HOVER_JOINTS is None):
        return np.asarray(prealign, dtype=float), None
    fold = raised_pose(arm, prealign, PLUS_SIDE_HELD_RAISE_M)
    hover = raised_pose(arm, v2._BIN_HOVER_JOINTS, PLUS_SIDE_HELD_RAISE_M)
    if fold is None or hover is None:
        return np.asarray(prealign, dtype=float), None
    print(f"[플러스 운반 높임] 접힘·적재함 상공을 "
          f"{PLUS_SIDE_HELD_RAISE_M * 1000:.0f}mm 높여 지나갑니다.")
    return fold, hover


def plus_side_mid_pose(arm, fold, hover):
    """The taught PLUS_MID_POSE_PATH pose, else the PLUS_SIDE_MID_RAISE_M via
    pose between `fold` and `hover` (see there); None when off, no
    kinematics or no IK."""
    if PLUS_MID_POSE_PATH.is_file():
        taught = json.loads(PLUS_MID_POSE_PATH.read_text(encoding="utf-8"))
        return v2.checked_vector(taught.get("joints_rad"), 5, "joints_rad")
    kin = getattr(arm, "kin", None)
    if PLUS_SIDE_MID_RAISE_M <= 0.0 or kin is None:
        return None
    fold, hover = np.asarray(fold, dtype=float), np.asarray(hover, dtype=float)
    a, b = (np.asarray(kin.forward(q), dtype=float)[:3] for q in (fold, hover))
    angle = 0.5 * (fold[0] + hover[0])
    reach = min(math.hypot(a[0], a[1]), math.hypot(b[0], b[1]))
    xyz = (reach * math.cos(angle), reach * math.sin(angle),
           max(a[2], b[2]) + PLUS_SIDE_MID_RAISE_M)
    seed = 0.5 * (fold + hover)
    for offset in RAISE_PITCH_OFFSETS_DEG:
        try:
            q = np.asarray(kin.inverse(
                xyz, seed, pitch=kin.tool_pitch(fold) + math.radians(offset),
                roll=float(seed[4])), dtype=float)
        except ValueError:
            continue
        q[4] = seed[4]
        return q
    print("[플러스 중간 자세] IK 실패: 중간 자세 없이 갑니다.")
    return None


def cross_at_scan_height(arm, cluster) -> None:
    """Empty arm at the bin hover (v4's direct next move) heading for a
    pumpkin on the other side of joint1 = 0 (in front, over Pinky): first
    fold to the scan pose height where it is, so it crosses folded (the
    next approach plans from the fold: rotate folded, then +120 mm). Same
    side: the direct move as before. (2026-11-07; the carry to the bin is
    not affected.)"""
    global _direct_hover_pending
    if not _direct_hover_pending or v2._BIN_FOLDED_JOINTS is None:
        return
    start = np.asarray(arm.joints(), dtype=float)
    azimuth = math.atan2(float(cluster.y), float(cluster.x))
    if float(start[0]) * azimuth >= 0.0:
        return
    fold = np.asarray(v2._BIN_FOLDED_JOINTS, dtype=float).copy()
    fold[0] = start[0]
    move_on_profile(arm, fold, v2.duration_for_target_joint_speed(
        start, fold, min_duration=0.3), "스캔 높이로 접기 (반대편 이동)")
    _direct_hover_pending = False


def slow_down_if_slipped(arm) -> bool:
    """The slip watch marked a slip: the carry's next moves on "held_slow"
    (2026-11-09 slip reflex). True = slowed."""
    if not scan.grip_slipped():
        return False
    if getattr(arm, "load", None) != "held_slow":
        print("[미끄러짐 대응] 남은 운반을 저속(held_slow)으로 바꿉니다.")
        v2.set_motion_load(arm, "held_slow")
    return True


def trapezoid_held_transport(arm, prealign, joints_stages) -> bool:
    """ENABLE_TRAPEZOID_HELD_TRANSPORT: grasp to the bin drop pose; False =
    flag off. The first pumpkin (/harvest wait) takes the same path but stops
    at hover (v2._held_at_bin_hover); the deposit descends after the wait."""
    if (not ENABLE_TRAPEZOID_HELD_TRANSPORT
            or v2._BIN_HOVER_JOINTS is None or v2._BIN_DROP_JOINTS is None):
        return False
    stop_at_hover = v2._slow_load or wait_at_hover_before_first_drop is not None
    grasp = np.asarray(arm.joints(), dtype=float)
    plus30, plus80 = (np.asarray(joints_stages[i], dtype=float) for i in (1, 0))
    via40 = plus30 + v2.lift_via_ratio() * (plus80 - plus30)
    path = [("+40mm 리프트", via40)]
    skip_fold = HELD_TRANSPORT_SKIP_FOLD or (
        MAP_AWARE_FOLD_SKIP
        and shortcut_allowed(grasp)
        and held_path_is_clear(arm, grasp, via40, v2._BIN_HOVER_JOINTS))
    fold, hover_up = held_return_poses(arm, prealign)
    if not skip_fold:
        path.append(("수확 방향 접힘", fold))
    if hover_up is not None:
        mid = plus_side_mid_pose(arm, fold, hover_up)
        if mid is not None:
            path.append(("플러스 중간 자세", mid))
        path.append(("적재함 상공 (높임)", hover_up))
    if stop_at_hover:  # slow / first pumpkin: the deposit descends from hover
        path.append(("적재함 상공", v2._BIN_HOVER_JOINTS))
    else:  # a raised hover goes straight down to the drop pose
        if hover_up is None:
            path.append(("적재함 상공", v2._BIN_HOVER_JOINTS))
        path.append(("적재함 놓기", v2._BIN_DROP_JOINTS))
    plus = float(prealign[0]) > 0.0
    pause = PLUS_SIDE_HOVER_PAUSE_SEC if plus else MINUS_SIDE_HOVER_PAUSE_SEC
    carry_load = getattr(arm, "load", None)
    for label, target in path:
        if label == "+40mm 리프트":
            v2.set_motion_load(arm, "lift")  # fast straight up
        elif slow_down_if_slipped(arm):
            pass  # the rest of the carry on held_slow
        elif carry_load is not None and getattr(arm, "load", None) == "lift":
            v2.set_motion_load(arm, carry_load)  # back to held / held_plus
        if label == "적재함 놓기":
            if pause > 0.0:
                time.sleep(pause)  # settle at hover first
            if not scan.grip_slipped():
                v2.set_motion_load(arm, "held_plus_drop")  # half speed, both sides
        move_on_profile(arm, target, v2.duration_for_target_joint_speed(
            np.asarray(arm.joints(), dtype=float), target, min_duration=0.3),
            label)
        if label == "+40mm 리프트":
            scan.check_grip_after_lift(arm)  # slipping out: GraspLost
    if v2._slow_load and pause > 0.0:  # stops at hover; slow descent follows
        time.sleep(pause)
    v2._held_at_bin_hover = stop_at_hover
    return True


def hover_to_drop_blend_duration(hover, drop):
    """The deposit's own hover -> drop time, or None to stop at hover
    (flag off, or the first pumpkin's /harvest wait is still pending)."""
    if (not ENABLE_CONTINUOUS_HELD_TRANSPORT or wait_at_hover_before_first_drop
            or v2._slow_load):
        return None
    return v2.duration_for_target_joint_speed(
        hover, drop, min_duration=BIN_DESCENT_MIN_DURATION_SEC)


def last_cleanup_duration_3x(
    start_joints,
    target_joints,
    *,
    current_duration: float,
    minimum_duration: float = 0.0,
) -> float:
    """Shorten only a last-pumpkin cleanup move within quintic limits."""
    delta_deg = float(np.max(np.abs(np.degrees(
        np.asarray(target_joints, dtype=float)
        - np.asarray(start_joints, dtype=float)
    ))))
    velocity_floor = (
        delta_deg * v2.QUINTIC_PEAK_VELOCITY_FACTOR
        / v2.SERVO_PROFILE_VELOCITY_DPS
    )
    acceleration_floor = np.sqrt(
        v2.QUINTIC_PEAK_ACCELERATION_FACTOR * delta_deg
        / v2.SERVO_PROFILE_ACCELERATION_DPS2
    )
    return max(
        float(current_duration) / LAST_PUMPKIN_CLEANUP_SPEEDUP,
        velocity_floor,
        acceleration_floor,
        float(minimum_duration),
    )


def plan_direct_last_fold_to_park(arm) -> tuple[np.ndarray, float]:
    """Validate direct folded -> PARK from feedback before skipping centre."""
    actual_fold = v2.checked_vector(
        arm.joints(), 5, "마지막 접힘 실제 관절"
    )
    park_target = v2.checked_vector(
        scan.omx_robot.FOLDED, 5, "PARK 목표 관절"
    )
    park_target = arm.check_limits(park_target, actual_fold)
    duration = last_cleanup_duration_3x(
        actual_fold,
        park_target,
        current_duration=v2.duration_for_target_joint_speed(
            actual_fold,
            park_target,
            min_duration=PARK_MIN_DURATION_SEC,
        ),
        minimum_duration=PARK_MIN_DURATION_SEC,
    )
    v2.joint_trajectory.plan(
        actual_fold,
        [park_target],
        [duration],
        [],
        float(getattr(arm, "hz", 100.0)),
    )
    return actual_fold, duration


def plan_direct_last_hover_to_park(arm) -> tuple[np.ndarray, float]:
    """Validate bin-hover -> PARK from feedback before skipping the fold."""
    actual_hover = v2.checked_vector(
        arm.joints(), 5, "마지막 적재함 상공 실제 관절"
    )
    park_target = v2.checked_vector(
        scan.omx_robot.FOLDED, 5, "PARK 목표 관절"
    )
    park_target = arm.check_limits(park_target, actual_hover)
    duration = last_cleanup_duration_3x(
        actual_hover,
        park_target,
        current_duration=v2.duration_for_target_joint_speed(
            actual_hover,
            park_target,
            min_duration=PARK_MIN_DURATION_SEC,
        ),
        minimum_duration=PARK_MIN_DURATION_SEC,
    )
    v2.joint_trajectory.plan(
        actual_hover,
        [park_target],
        [duration],
        [],
        float(getattr(arm, "hz", 100.0)),
    )
    return actual_hover, duration


def settle_after_arm_move(
    arm,
    target_joints,
    max_settle_sec: float,
    cancel_callback=None,
) -> bool:
    """Use feedback settling when enabled, otherwise preserve fixed sleep."""
    if not ENABLE_ADAPTIVE_ARM_SETTLE:
        time.sleep(float(max_settle_sec))
        return False
    return v2.wait_until_arm_settled(
        arm,
        target_joints,
        min_settle_sec=ARM_SETTLE_MIN_SEC,
        max_settle_sec=max_settle_sec,
        position_tolerance_deg=ARM_SETTLE_POSITION_TOLERANCE_DEG,
        velocity_tolerance_dps=ARM_SETTLE_VELOCITY_TOLERANCE_DPS,
        stable_window_sec=ARM_SETTLE_STABLE_WINDOW_SEC,
        cancel_callback=cancel_callback,
    )


def scan_settle_velocity_tolerances() -> tuple[float, ...]:
    """Per joint: joint1 SCAN_SETTLE_VELOCITY_TOLERANCE_DPS, the rest
    SCAN_SETTLE_OTHER_VELOCITY_TOLERANCE_DPS."""
    return (SCAN_SETTLE_VELOCITY_TOLERANCE_DPS,) + (
        SCAN_SETTLE_OTHER_VELOCITY_TOLERANCE_DPS,) * 4


def scan_settle_report(settled: bool) -> str:
    """One line: what the scan settle waited on last (v2.last_settle)."""
    info = v2.last_settle
    head = (f"[스캔 안정] {'완료' if settled else '시간 초과'} "
            f"{info.get('elapsed', 0.0):.2f}초")
    blocker = info.get("blocker")
    if blocker is None:
        return head + " / 처음부터 안정"
    kind, joint, value, tolerance, at = blocker
    unit = "deg/s" if kind == "velocity" else "deg"
    what = "속도" if kind == "velocity" else "목표 오차"
    return (f"{head} / 마지막으로 기다린 것: joint{joint + 1} {what} "
            f"{value:.2f} {unit} (기준 {tolerance:.1f}) @ {at:.2f}초")


def settle_after_scan_move(
    arm,
    target_joints,
    max_settle_sec: float,
    cancel_callback=None,
) -> bool:
    """Settle joint1 before the existing multi-frame observation window."""
    if not ENABLE_ADAPTIVE_SCAN_SETTLE:
        time.sleep(float(max_settle_sec))
        return False
    settled = v2.wait_until_arm_settled(
        arm,
        target_joints,
        min_settle_sec=ARM_SETTLE_MIN_SEC,
        max_settle_sec=max_settle_sec,
        position_tolerance_deg=SCAN_SETTLE_POSITION_TOLERANCE_DEG,
        velocity_tolerance_dps=scan_settle_velocity_tolerances(),
        stable_window_sec=SCAN_SETTLE_STABLE_WINDOW_SEC,
        sample_period_sec=SCAN_SETTLE_SAMPLE_PERIOD_SEC,
        velocity_baseline_sec=SCAN_SETTLE_VELOCITY_BASELINE_SEC,
        cancel_callback=cancel_callback,
        position_joint_indices=SCAN_SETTLE_POSITION_JOINTS,
    )
    print(scan_settle_report(settled))
    if not settled:
        # Field diagnosis: which joint kept the scan settle at its timeout.
        try:
            error = np.degrees(
                np.asarray(arm.joints(), dtype=float)
                - np.asarray(target_joints, dtype=float))
            print("[스캔 안정 대기] 시간 초과, 관절별 목표 오차 [deg]:",
                  np.round(error, 2))
        except Exception:  # noqa: BLE001 - diagnostics only
            pass
    return settled


def prepare_optimized_harvest_targets(
    arm,
    calibration,
    clusters: list[scan.PumpkinCluster],
) -> list[scan.PumpkinCluster]:
    """Pre-validate targets and optionally order by predicted joint time."""
    distance_order = sorted(
        clusters,
        key=lambda cluster: np.hypot(cluster.x, cluster.y),
    )
    if ENABLE_HARVEST_FROM_LAST_SCAN_VIEW and distance_order:
        distance_order = first_nearest_in_joint1(arm, distance_order)
    distance_order = order_clear_paths(arm, calibration, distance_order)
    if not ENABLE_PRECOMPUTED_HARVEST_PLANS:
        return distance_order

    plans = v2.precompute_harvest_plans(
        arm,
        calibration,
        distance_order,
        bypass_high_delta_guard=(
            should_bypass_direct_hover_approach_delta_guard()
        ),
    )
    v2._precomputed_harvest_plans = {
        id(plan.cluster): plan for plan in plans
    }
    for index, plan in enumerate(plans, start=1):
        if not plan.valid:
            print(
                f"[수확 사전계획 제외] {index}번: "
                f"{plan.rejection_reason}"
            )
    ordered = v2.order_precomputed_harvest_plans(
        plans,
        optimize_joint_cost=ENABLE_JOINT_COST_TARGET_ORDER,
    )
    print(
        f"[수확 사전계획] {len(plans)}개 목표 중 "
        f"{len(ordered)}개 접근 가능"
    )
    if ENABLE_JOINT_COST_TARGET_ORDER and ordered:
        costs = " → ".join(
            f"#{plan.original_index + 1}({plan.predicted_joint_cost:.2f}초)"
            for plan in ordered
        )
        print("[수확 순서 최적화] 예상 관절시간순을 사용합니다.")
        print(f"[수확 순서] {costs}")
    return [plan.cluster for plan in ordered]


# First pumpkin (2026-11-07): the rightmost one in this scan view's image
# (image right = smaller azimuth: 84 / 66 / 46 deg at u 150 / 320 / 490 for
# +70). None, or nothing seen there: the one nearest the arm's joint1.
FIRST_TARGET_VIEW_DEG = 70


def first_nearest_in_joint1(arm, clusters):
    """Move the first pumpkin to the front: the rightmost seen in the
    FIRST_TARGET_VIEW_DEG view (smallest azimuth of its detection there),
    else the one whose azimuth is closest to the arm's joint1.

    atan2(y, x) tracks the IK joint1 within a few degrees, enough to pick
    the target that needs the least rotation from the last scan view.
    """
    if FIRST_TARGET_VIEW_DEG is not None:
        seen = [
            (min(math.atan2(d.xy[1], d.xy[0]) for d in cluster.observations
                 if round(d.commanded_offset_deg) == FIRST_TARGET_VIEW_DEG),
             index)
            for index, cluster in enumerate(clusters)
            if any(round(d.commanded_offset_deg) == FIRST_TARGET_VIEW_DEG
                   for d in cluster.observations)
        ]
        if seen:
            first = clusters[min(seen)[1]]
            print(f"[첫 호박] {FIRST_TARGET_VIEW_DEG:+d}도 화면에서 가장 오른쪽: "
                  f"XY=({first.x:+.3f}, {first.y:+.3f})")
            return [first] + [cluster for cluster in clusters if cluster is not first]
    joint1 = float(np.asarray(arm.joints(), dtype=float)[0])

    def rotation(cluster):
        azimuth = math.atan2(cluster.y, cluster.x)
        return abs(math.remainder(azimuth - joint1, math.tau))

    first = min(clusters, key=rotation)
    return [first] + [cluster for cluster in clusters if cluster is not first]


def should_end_scan_early(
    clusters: list[scan.PumpkinCluster],
    target_count: int | None,
) -> bool:
    """Only explicit-count runs may use the disabled-by-default early exit."""
    if not ENABLE_ADAPTIVE_SCAN_EARLY_EXIT or target_count is None:
        return False
    confirmed = [
        cluster
        for cluster in clusters
        if cluster.label() == "ORANGE"
        and len({
            int(round(item.commanded_offset_deg))
            for item in cluster.observations
        }) >= 2
    ]
    return len(confirmed) >= target_count


def recover_direct_hover_for_cleanup(arm) -> bool:
    """Fold from the actual pose before the existing cancel/park cleanup."""
    global _direct_hover_pending
    if not _direct_hover_pending:
        return False
    if v2._BIN_FOLDED_JOINTS is None:
        raise RuntimeError("적재함 방향 접힘 자세가 준비되지 않았습니다.")
    print("[안전 복구] 직행 대기 상공 자세에서 적재함 방향으로 팔을 접습니다.")
    current_joints = np.asarray(arm.joints(), dtype=float)
    arm.move_joints(
        v2._BIN_FOLDED_JOINTS,
        duration=v2.duration_with_safe_speedup(
            current_joints,
            v2._BIN_FOLDED_JOINTS,
            min_duration=BIN_FOLD_DURATION_SEC,
            speedup=NEXT_TARGET_FOLD_SPEEDUP,
        ),
    )
    _direct_hover_pending = False
    return True


def wait_for_manual_departure_signal() -> None:
    """Debug-only manual gate; needs a terminal (stdin), never the server."""
    input(
        "\n[주행 출발 준비] 마지막 호박 "
        + ("그리퍼가 열렸습니다. " if DEPARTURE_AT_LAST_RELEASE
           else "적재와 그리퍼 상승이 완료됐습니다. ")
        + "주행 출발 신호 시점을 확인하려면 Enter: "
    )
    print("[주행 출발 신호] Enter 확인 완료. 로봇팔 정리를 계속합니다.")


def continue_without_departure_signal() -> None:
    """Default with no ROS run: no keyboard, nothing sent (v5 sends ㉔)."""
    print(
        "\n[주행 출발 준비] 마지막 호박 "
        + ("그리퍼가 열렸습니다. " if DEPARTURE_AT_LAST_RELEASE
           else "적재와 그리퍼 상승이 완료됐습니다. ")
        + "자동으로 로봇팔 정리를 계속합니다."
    )


# Fully automatic by default. v5.run_harvest(require_departure_confirmation=
# True) switches to the manual Enter gate for interactive debugging only.
departure_signal_gate = continue_without_departure_signal


def transit_rotation_duration(delta_deg: float) -> float:
    return max(
        MIN_ROTATION_DURATION_SEC,
        float(_ORIGINAL_MOVEMENT_DURATION(delta_deg))
        * TRANSIT_DURATION_FACTOR,
    )


def scan_rotation_duration(delta_deg: float) -> float:
    """Run scan rotations 2.08x faster than the existing transit speed."""
    return (
        float(_ORIGINAL_MOVEMENT_DURATION(delta_deg))
        * SCAN_ROTATION_DURATION_FACTOR
    )


def post_scan_return_rotation_duration(delta_deg: float) -> float:
    """⑧ only: request 2x speed, capped by OMX velocity/acceleration."""
    delta = abs(float(delta_deg))
    requested = scan_rotation_duration(delta) / POST_SCAN_RETURN_SPEEDUP
    velocity_floor = (
        delta * v2.QUINTIC_PEAK_VELOCITY_FACTOR
        / v2.SERVO_PROFILE_VELOCITY_DPS
    )
    acceleration_floor = (
        v2.QUINTIC_PEAK_ACCELERATION_FACTOR * delta
        / v2.SERVO_PROFILE_ACCELERATION_DPS2
    ) ** 0.5
    return max(requested, velocity_floor, acceleration_floor)


def is_scan_crossing(commanded_deg, delta_deg) -> bool:
    """The move into the first positive view from a negative one (-60 -> +70)."""
    if commanded_deg is None or delta_deg is None:
        return False
    return commanded_deg > 0.0 > commanded_deg - delta_deg


def scan_move_plan(start_joints, view_joints, joint1_speed_dps,
                   other_speed_dps, other_accel_dps2):
    """(lead speed, lead accel, joint1 speed, joint1 accel) of the trapezoid
    (it runs on the joint that changes most; the rest follow in proportion):
    joint1 at joint1_speed_dps / SCAN_TRAPEZOID_ACCEL_DPS2, every other
    joint under other_*. None when nothing moves."""
    d = np.abs(np.degrees(
        np.asarray(view_joints, dtype=float) - np.asarray(start_joints, dtype=float)))
    lead = float(np.max(d))
    if lead <= 0.0:
        return None
    speed = accel = math.inf
    if d[0] > 0.0:
        speed = joint1_speed_dps * lead / d[0]
        accel = SCAN_TRAPEZOID_ACCEL_DPS2 * lead / d[0]
    for change in d[1:]:
        if change > 0.0:
            speed = min(speed, other_speed_dps * lead / change)
            accel = min(accel, other_accel_dps2 * lead / change)
    return speed, accel, speed * d[0] / lead, accel * d[0] / lead


def active_profile(arm) -> tuple[int, int]:
    """The servo profile the arm's load phase set (driver default if none)."""
    from omx_f import config as omx_config

    load = MOTION_LOADS.get(getattr(arm, "load", None))
    if load is None:
        return omx_config.PROFILE_VELOCITY, omx_config.PROFILE_ACCELERATION
    return load[1], load[2]


def move_to_scan_view(arm, view_joints, commanded_deg, delta_deg) -> None:
    velocity, acceleration = active_profile(arm)
    joint1_speed = (SCAN_CROSSING_SPEED_DPS if is_scan_crossing(commanded_deg, delta_deg)
                    else SCAN_TRAPEZOID_SPEED_DPS)
    plan = scan_move_plan(
        arm.joints(), view_joints, joint1_speed,
        SCAN_PROFILE_HEADROOM * velocity * PROFILE_VELOCITY_UNIT_DPS,
        SCAN_PROFILE_HEADROOM * acceleration * PROFILE_ACCEL_UNIT_DPS2)
    if plan is None:
        return
    speed, accel, joint1_speed, joint1_accel = plan
    # (- 1e-9: 300.219 / 0.95 / 1.374 is 230.000...1, not 231)
    joint1_profile = (
        max(velocity, math.ceil(
            joint1_speed / SCAN_PROFILE_HEADROOM / PROFILE_VELOCITY_UNIT_DPS
            - 1e-9)),
        max(acceleration, math.ceil(
            joint1_accel / SCAN_PROFILE_HEADROOM / PROFILE_ACCEL_UNIT_DPS2
            - 1e-9)),
    )
    raised = joint1_profile != (velocity, acceleration)
    if raised:
        arm.set_profile(*joint1_profile, joints="joint1")
    try:
        joint_trajectory.move_joints_trapezoid(
            arm, view_joints, speed, accel,
            max_speed_dps=speed, max_accel_dps2=accel)
    finally:
        if raised:  # later moves assume the load phase's profile again
            arm.set_profile(velocity, acceleration, joints="joint1")


def move_on_profile(arm, target, duration: float, label: str) -> None:
    """A trapezoid at 95 % of the load phase's servo profile instead of the
    quintic (which peaks at 1.875x its average): the same joint-space path.
    An arm without a load phase (no known profile) keeps the quintic."""
    if not HIGH_APPROACH_TRAPEZOID or MOTION_LOADS.get(getattr(arm, "load", None)) is None:
        arm.move_joints(target, duration=duration)
        return
    velocity, acceleration = active_profile(arm)
    speed_dps = SCAN_PROFILE_HEADROOM * velocity * PROFILE_VELOCITY_UNIT_DPS
    accel_dps2 = min(HIGH_APPROACH_ACCEL_DPS2,
                     SCAN_PROFILE_HEADROOM * acceleration * PROFILE_ACCEL_UNIT_DPS2)
    lead = float(np.max(np.abs(np.degrees(
        np.asarray(target, dtype=float) - np.asarray(arm.joints(), dtype=float)))))
    peak = min(speed_dps, math.sqrt(lead * accel_dps2))  # triangle if short
    seconds = lead / peak + peak / accel_dps2 if lead > 0 else 0.0
    print(f"[{label}] 사다리꼴 이동: 최대 관절 변화 {lead:.1f}도, "
          f"약 {seconds:.2f}초 (기존 quintic {duration:.2f}초)")
    joint_trajectory.move_joints_trapezoid(
        arm, target, speed_dps, accel_dps2,
        max_speed_dps=speed_dps, max_accel_dps2=accel_dps2)


def approach_path_blocker(arm, start, target, obstacles):
    """(x, y) of the first obstacle the joint-space line start -> target (the
    +60 mm pose) passes too close/low over, or None (see PATH_OBSTACLE_*)."""
    kin = getattr(arm, "kin", None)
    if kin is None or not obstacles:
        return None
    start, target = np.asarray(start, dtype=float), np.asarray(target, dtype=float)
    end = np.asarray(kin.forward(target), dtype=float)[:3]
    top = float(end[2]) - APPROACH_HEIGHT_M + PATH_OBSTACLE_TOP_ABOVE_GRASP_M
    for s in np.linspace(0.0, 1.0, PATH_CHECK_SAMPLES):
        x, y, z = np.asarray(kin.forward(start + s * (target - start)))[:3]
        if z >= top or math.hypot(x - end[0], y - end[1]) <= PATH_TARGET_ZONE_M:
            continue
        for ox, oy in obstacles:
            if math.hypot(x - ox, y - oy) < PATH_OBSTACLE_REACH_M:
                return ox, oy
    return None


def approach_path_closest(arm, start, target, obstacles):
    """(ox, oy, xy distance, tool height above the grasp there) for the
    obstacle the path start -> target passes nearest (outside the target
    zone), or None: the numbers to tune PATH_OBSTACLE_* with."""
    kin = getattr(arm, "kin", None)
    if kin is None or not obstacles:
        return None
    start, target = np.asarray(start, dtype=float), np.asarray(target, dtype=float)
    end = np.asarray(kin.forward(target), dtype=float)[:3]
    grasp_z = float(end[2]) - APPROACH_HEIGHT_M
    best = None
    for s in np.linspace(0.0, 1.0, PATH_CHECK_SAMPLES):
        x, y, z = np.asarray(kin.forward(start + s * (target - start)))[:3]
        if math.hypot(x - end[0], y - end[1]) <= PATH_TARGET_ZONE_M:
            continue
        for ox, oy in obstacles:
            d = math.hypot(x - ox, y - oy)
            if best is None or d < best[2]:
                best = (ox, oy, d, float(z) - grasp_z)
    return best


def move_to_high_approach(arm, target, duration: float) -> None:
    """+60 mm above the pumpkin (HIGH_APPROACH_TRAPEZOID); if the direct move
    passes over another pumpkin, via a higher point above the target."""
    obstacles = field_obstacles()
    if not obstacles or getattr(arm, "kin", None) is None:
        move_on_profile(arm, target, duration, "상공 이동")
        return
    start = np.asarray(arm.joints(), dtype=float)
    near = approach_path_closest(arm, start, target, obstacles)
    if near is not None:
        print(f"[경로 여유] 가장 가까이 지나는 호박 ({near[0]:+.3f}, {near[1]:+.3f}): "
              f"수평 {near[2] * 1000:.0f}mm, 집기 높이 위 {near[3] * 1000:.0f}mm "
              f"(우회 기준: 수평 < {PATH_OBSTACLE_REACH_M * 1000:.0f} 이고 "
              f"높이 < {PATH_OBSTACLE_TOP_ABOVE_GRASP_M * 1000:.0f})")
    hit = approach_path_blocker(arm, start, target, obstacles)
    if hit is not None:
        for dz in SAFE_TRANSFER_RAISES_M:
            safe = raised_pose(arm, target, dz)
            if safe is not None and approach_path_blocker(arm, start, safe, obstacles) is None:
                print(f"[경로 우회] 호박 ({hit[0]:+.3f}, {hit[1]:+.3f}) 위를 피해 "
                      f"목표 위 +{(APPROACH_HEIGHT_M + dz) * 1000:.0f}mm로 갔다가 내려갑니다.")
                move_on_profile(arm, safe, duration, "상공 이동 (높게 우회)")
                break
        else:
            print(f"[경로 우회] 호박 ({hit[0]:+.3f}, {hit[1]:+.3f}) 위를 피할 "
                  "경유점이 없습니다: 그대로 갑니다.")
    move_on_profile(arm, target, duration, "상공 이동")


def order_clear_paths(arm, calibration, ordered):
    """ENABLE_CLEAR_PATH_ORDER: keep the first; then each time the first one
    in `ordered` whose direct path from the bin hover misses the pumpkins
    still on the field (else the next in order)."""
    start = v2._BIN_HOVER_JOINTS
    if (not ENABLE_CLEAR_PATH_ORDER or len(ordered) < 3 or start is None
            or getattr(arm, "kin", None) is None):
        return ordered
    field = list(v2._field_clusters) or list(ordered)
    done, remaining = [ordered[0]], list(ordered[1:])

    def clear(cluster):
        gone = done + [cluster]
        obstacles = [
            (c.x, c.y) for c in field
            if not any(math.hypot(c.x - g.x, c.y - g.y) <= scan.DUPLICATE_DISTANCE_M
                       for g in gone)]
        try:
            stages = v2.solve_harvest_approach(
                arm, calibration, cluster, start, bypass_high_delta_guard=True)[5]
        except (ValueError, RuntimeError):
            return False
        return approach_path_blocker(arm, start, stages[0], obstacles) is None

    while remaining:
        pick = next((c for c in remaining if clear(c)), remaining[0])
        done.append(pick)
        remaining.remove(pick)
    if done != list(ordered):
        print("[수확 순서] 경로에 다른 호박이 없는 순서로 바꿨습니다.")
    return done


def fast_descent_to_plus30(arm, joints_stages) -> None:
    """Stop above the pumpkin -> +30 mm straight down on "descent_fast"."""
    v2.set_motion_load(arm, "descent_fast")
    target = np.asarray(joints_stages[1], dtype=float)
    move_on_profile(arm, target, v2.duration_for_target_joint_speed(
        np.asarray(arm.joints(), dtype=float), target, min_duration=0.2),
        "빠른 하강 (+30mm)")


# Start-up (2026-11-07): the gripper opens in INITIAL_GRIPPER_DURATION_SEC
# (scan: 1.5 s, the arm then stood ~0.9 s at the first view waiting), and a
# FOLDED arm goes to the first scan view on "descent_fast" (265 / 200 for
# every joint): the 134 deg joint1 turn ~0.47 s (was ~0.59 s; ~0.37 s is
# the XL430's top speed alone, so 0.4 s is out of reach).
INITIAL_GRIPPER_DURATION_SEC = 0.4
FAST_FIRST_VIEW_LOAD = "first_view"  # was "descent_fast" (2026-11-10: x1.3)


def initialize_arm_fast(arm, camera_joints, first_view_joints=None) -> float:
    """scan.initialize_arm_for_scan with the fast first move above; any
    other start (not FOLDED / no first view) is the scan's own."""
    if not (scan.DIRECT_READY_TO_FIRST_VIEW and scan.DIRECT_FOLDED_TO_FIRST_VIEW
            and first_view_joints is not None and scan.starts_folded(arm)
            and getattr(arm, "set_load", None) is not None):
        return _scan_initialize(arm, camera_joints, first_view_joints)
    arm.gripper(scan.omx_robot.GRIPPER_READY,
                duration=scan.INITIAL_GRIPPER_DURATION_SEC, wait=False)
    print("접힘 자세에서 첫 스캔 각도로 바로 이동합니다 (READY 생략, 빠르게).")
    previous = arm.load
    v2.set_motion_load(arm, FAST_FIRST_VIEW_LOAD)
    try:
        target = np.asarray(first_view_joints, dtype=float)
        move_on_profile(arm, target, 0.3, "첫 스캔 각도")
    finally:
        v2.set_motion_load(arm, previous or "empty")
    while arm.gripper_busy():
        time.sleep(0.01)
    return scan.checked_ready_gripper_value(arm)


_scan_initialize = scan.initialize_arm_for_scan


def plan_with_approach_fallback(arm, xyz_stages, current_joints, pitch_rad,
                                roll_rad, *, bypass_high_delta_guard=False):
    """multi.plan_fixed_pose_stages_from_folded_pose; when the stop above
    the pumpkin is out of reach, again at APPROACH_FALLBACK_HEIGHT_M."""
    try:
        return _base_plan(arm, xyz_stages, current_joints, pitch_rad, roll_rad,
                          bypass_high_delta_guard=bypass_high_delta_guard)
    except (ValueError, RuntimeError) as error:
        stages = [np.asarray(xyz, dtype=float).copy() for xyz in xyz_stages]
        low = float(stages[-1][2]) + APPROACH_FALLBACK_HEIGHT_M
        if float(stages[0][2]) <= low + 1e-6:
            raise
        stages[0][2] = low
        print(f"[접근 높이] +{APPROACH_HEIGHT_M * 1000:.0f}mm 불가({error}); "
              f"+{APPROACH_FALLBACK_HEIGHT_M * 1000:.0f}mm로 접근합니다.")
        return _base_plan(arm, stages, current_joints, pitch_rad, roll_rad,
                          bypass_high_delta_guard=bypass_high_delta_guard)


_base_plan = scan.multi.plan_fixed_pose_stages_from_folded_pose


def move_to_prealign(arm, target, duration: float) -> None:
    """joint1 rotation toward the pumpkin (HIGH_APPROACH_TRAPEZOID)."""
    move_on_profile(arm, target, duration, "방향 회전")


class LoadAwareOmxFollower(scan.OmxFollower):
    """OmxFollower whose move_joints (also park/ready) runs at the load
    phase's speedup on the matching servo profile; see MOTION_LOADS."""

    load = None
    time_scale = 1.0

    def connect(self, *args, **kwargs):
        super().connect(*args, **kwargs)  # writes the driver default profile
        self.load = None
        self.set_load("empty")
        return self

    def set_load(self, load: str) -> None:
        if load == self.load:
            return
        speedup, velocity, acceleration = MOTION_LOADS[load]
        self.set_profile(velocity, acceleration,
                         joints=list(scan.omx_robot.JOINT_IDS))
        self.load, self.time_scale = load, speedup
        self.speed_limit_dps = velocity * PROFILE_VELOCITY_UNIT_DPS
        self.accel_limit_dps2 = acceleration * PROFILE_ACCEL_UNIT_DPS2
        joint_trajectory.set_profile_limits(
            self.speed_limit_dps, self.accel_limit_dps2)
        print(f"[속도] {load}: x{speedup:.2f} "
              f"(Profile 속도 {velocity} / 가속 {acceleration})")

    def move_joints(self, q_goal, duration=None, *, speed=None):
        if self.time_scale == 1.0:
            return super().move_joints(q_goal, duration, speed=speed)
        delta = float(np.max(np.abs(
            np.asarray(q_goal, dtype=float) - np.asarray(self.joints(), dtype=float))))
        if not duration:
            default = scan.omx_robot.MAX_VEL_DEG_S if speed is None else speed
            duration = scan.omx_robot.duration_for(
                [delta], math.radians(default))  # what the driver would use
        delta_deg = math.degrees(delta)
        duration = max(  # never past the profile: quintic peak speed / accel
            float(duration) / self.time_scale,
            v2.QUINTIC_PEAK_VELOCITY_FACTOR * delta_deg / self.speed_limit_dps,
            math.sqrt(v2.QUINTIC_PEAK_ACCELERATION_FACTOR * delta_deg
                      / self.accel_limit_dps2),
            0.01,
        )
        return super().move_joints(q_goal, duration)


def install_load_aware_arm() -> None:
    """scan.main connects a LoadAwareOmxFollower. Only replaces the real
    driver class: a substituted (test/fake) arm is kept."""
    if scan.OmxFollower is LoadAwareOmxFollower.__base__:
        scan.OmxFollower = LoadAwareOmxFollower


def configure_selective_speed() -> None:
    """Speed up non-descent arm motions; preserve descents and gripper."""
    scan.grasp.APPROACH_CLEARANCES_M = (
        (APPROACH_HEIGHT_M,) + tuple(scan.grasp.APPROACH_CLEARANCES_M[1:]))
    scan.SCAN_FRAME_COUNT = SCAN_FRAMES
    scan.MIN_VIEW_HITS = SCAN_MIN_VIEW_HITS
    scan.SCAN_FLUSH_FRAMES = SCAN_FLUSH_FRAMES
    scan.SCAN_FRAMES_BY_VIEW = dict(SCAN_FRAMES_BY_VIEW)
    scan.base.CAMERA_MOVE_DURATION_SEC *= TRANSIT_DURATION_FACTOR

    # 80 mm high approach is a free-space transit motion.
    scan.grasp.HIGH_MOVE_DURATION_SEC *= TRANSIT_DURATION_FACTOR

    # 80 -> 30 -> 10 -> 0 mm pumpkin descent keeps the v3 speed.
    scan.grasp.LOWER_MOVE_DURATION_SEC *= DESCENT_DURATION_FACTOR

    # Base free-space speed; v2 applies the additional held-load 2x factor
    # only after the gripper has closed.
    scan.grasp.LIFT_STEP_DURATION_SEC *= TRANSIT_DURATION_FACTOR
    scan.grasp.RETURN_DURATION_SEC *= TRANSIT_DURATION_FACTOR

    # Keep preparation and folded transport at the existing 1.5x speed.
    scan.multi.movement_duration = transit_rotation_duration

    # Return to centre after the sweep is another 2.08x faster; moves into
    # each scan view are servo-limit trapezoids.
    scan.scan_movement_duration = scan_rotation_duration
    scan.post_scan_return_duration = post_scan_return_rotation_duration
    scan.move_to_scan_view = move_to_scan_view
    install_load_aware_arm()

    scan.park_arm = park_at_target_speed
    scan.reset_harvest_motion_state = reset_direct_hover_state
    scan.prepare_arm_for_cleanup = recover_direct_hover_for_cleanup
    scan.wait_for_scan_settle = settle_after_scan_move
    scan.prepare_harvest_targets = prepare_optimized_harvest_targets
    scan.should_end_scan_early = should_end_scan_early
    v2.next_target_approach_completed = complete_direct_hover_transition
    v2.direct_hover_approach_delta_guard_bypass_enabled = (
        should_bypass_direct_hover_approach_delta_guard
    )
    v2.continuous_safe_approach_enabled = (
        should_use_continuous_safe_approach
    )
    v2.direct_final_approach_enabled = should_use_direct_final_approach
    v2.skip_high_approach_enabled = should_skip_high_approach
    v2.move_to_high_approach = move_to_high_approach
    v2.move_to_prealign = move_to_prealign
    v2.continuous_approach_to_grasp_enabled = (
        should_use_continuous_approach_to_grasp
    )
    v2.direct_lift_to_escape_enabled = should_use_direct_lift_to_escape
    v2.rotate_to_hover_enabled = should_rotate_to_hover
    v2.skip_prealign_rotation_enabled = should_skip_prealign_rotation
    v2.held_transport_to_drop = trapezoid_held_transport
    v2.held_return_poses = held_return_poses
    v2.fast_descent_to_plus30 = fast_descent_to_plus30
    scan.INITIAL_GRIPPER_DURATION_SEC = INITIAL_GRIPPER_DURATION_SEC
    scan.initialize_arm_for_scan = initialize_arm_fast
    scan.multi.plan_fixed_pose_stages_from_folded_pose = plan_with_approach_fallback
    scan.base.MAX_LOWER_SINGLE_JOINT_CHANGE_DEG = max(
        scan.base.MAX_LOWER_SINGLE_JOINT_CHANGE_DEG, DESCENT_GUARD_SINGLE_DEG)
    scan.base.MAX_LOWER_TOTAL_JOINT_CHANGE_DEG = max(
        scan.base.MAX_LOWER_TOTAL_JOINT_CHANGE_DEG, DESCENT_GUARD_TOTAL_DEG)
    v2.before_next_approach = cross_at_scan_height
    v2.select_bin_side = select_bin_side
    v2.hover_to_drop_blend_duration = hover_to_drop_blend_duration
    scan.HARVEST_FROM_LAST_SCAN_VIEW = ENABLE_HARVEST_FROM_LAST_SCAN_VIEW


def after_last_target(_successes) -> None:
    """Every target done, before the park (v5 targets_done): 8th sends its
    pending defect_done here. Nothing in v4/v5."""


def park_at_target_speed(arm) -> None:
    """㉒: omx_f park() order (gripper, then FOLDED); only the fold is timed."""
    global _last_pumpkin_cleanup_completed
    global _direct_last_park_pending, _direct_last_park_duration
    current_joints = np.asarray(arm.joints(), dtype=float)
    current_duration = v2.duration_for_target_joint_speed(
        current_joints,
        scan.omx_robot.FOLDED,
        min_duration=PARK_MIN_DURATION_SEC,
    )
    duration = current_duration
    if _direct_last_park_pending:
        duration = float(_direct_last_park_duration)
    elif _last_pumpkin_cleanup_completed:
        duration = last_cleanup_duration_3x(
            current_joints,
            scan.omx_robot.FOLDED,
            current_duration=current_duration,
            minimum_duration=PARK_MIN_DURATION_SEC,
        )
    final = _direct_last_park_pending or _last_pumpkin_cleanup_completed
    try:
        if final and FINAL_PARK_LOAD is not None:
            # After the last pumpkin: omx_f park()'s order, the fold as a
            # trapezoid on FINAL_PARK_LOAD (was quintic ~8 s on "park").
            # The gripper closes during the fold (was 2.0 s before it), fast
            # with its profile off; the context waits for it at the end.
            v2.set_motion_load(arm, FINAL_PARK_LOAD)
            with v2.gripper_profile_off(arm):
                arm.gripper(scan.omx_robot.GRIPPER_PARK,
                            duration=FINAL_PARK_GRIPPER_SEC,
                            stall_guard=False, wait=False)
                move_on_profile(arm, scan.omx_robot.FOLDED, duration, "마지막 PARK")
        else:
            v2.set_motion_load(arm, "park")
            arm.park(duration=duration)
    finally:
        _last_pumpkin_cleanup_completed = False
        _direct_last_park_pending = False
        _direct_last_park_duration = None


def release_gripper(arm, value: float, wait: bool = True) -> None:
    """Open to `value` in BIN_RELEASE_GRIPPER_DURATION_SEC with the gripper
    servo's profile off (0 = no limit). wait=False: opens in the background;
    the caller's own v2.gripper_profile_off restores the profile after it."""
    if not wait:
        arm.gripper(value, duration=BIN_RELEASE_GRIPPER_DURATION_SEC,
                    stall_guard=True, wait=False)
        return
    with v2.gripper_profile_off(arm):
        arm.gripper(value, duration=BIN_RELEASE_GRIPPER_DURATION_SEC,
                    stall_guard=True, wait=True)


def deposit_open_then_rise(
    arm,
    calibration,
    default_gripper_value: float,
    is_last: bool,
) -> None:
    global _last_pumpkin_cleanup_completed
    global _direct_last_park_pending, _direct_last_park_duration
    global wait_at_hover_before_first_drop
    if (
        v2._BIN_HOVER_JOINTS is None
        or v2._BIN_DROP_JOINTS is None
        or v2._BIN_FOLDED_JOINTS is None
    ):
        raise RuntimeError("새 적재함 자세가 준비되지 않았습니다.")

    v2.validate_bin_limits(
        arm,
        ("적재함 상공", v2._BIN_HOVER_JOINTS),
        ("적재함 놓기", v2._BIN_DROP_JOINTS),
        ("적재함 방향 접힘", v2._BIN_FOLDED_JOINTS),
    )

    already_at_drop = v2._held_at_bin_drop  # transport blended hover -> drop
    v2._held_at_bin_drop = False
    if already_at_drop or v2._held_at_bin_hover:  # transport ended at hover
        v2._held_at_bin_hover = False
    else:
        print("[적재] 호박을 든 채 적재함 상공으로 이동합니다.")
        current_hover_duration = max(
            BIN_HOVER_MIN_DURATION_SEC,
            v2.duration_with_safe_speedup(
                v2._BIN_FOLDED_JOINTS,
                v2._BIN_HOVER_JOINTS,
                min_duration=BIN_HOVER_MIN_DURATION_SEC,
                speedup=v2.HELD_BIN_MOVE_SPEEDUP,
            ),
        )
        arm.move_joints(
            v2._BIN_HOVER_JOINTS,
            duration=v2.held_segment_duration_2x(
                v2._BIN_FOLDED_JOINTS,
                v2._BIN_HOVER_JOINTS,
                current_duration=current_hover_duration,
                minimum_duration=BIN_HOVER_MIN_DURATION_SEC,
            ),
        )
    # No settle at bin hover: the descent below starts from rest on a slow
    # quintic, and the pre-scan gate (first pumpkin) waits here anyway.
    # Saves BIN_WAYPOINT_SETTLE_SEC (0.3 s) per pumpkin; the settles at the
    # drop pose (before release) and after the rise are kept.

    gate, wait_at_hover_before_first_drop = (
        wait_at_hover_before_first_drop, None)
    if gate is not None:
        print("[Pinky 대기] 첫 호박을 든 채 적재함 상공에서 /harvest를 기다립니다.")
        if not gate():
            scan.keep_torque_on_exit = True
            raise RuntimeError(
                "Pinky 대기가 취소되었습니다(서버 재시작/종료). "
                "호박을 든 자세 그대로 토크를 유지합니다.")
        print("[Pinky 도착] /harvest 수신. 바로 적재합니다.")

    slow = v2._slow_load and not already_at_drop
    drop = v2._BIN_DROP_JOINTS
    if slow:
        drop = (v2._BIN_DROP_JOINTS if v2._BIN_SLOW_DROP_JOINTS is None
                else v2._BIN_SLOW_DROP_JOINTS)
        v2.validate_bin_limits(arm, ("적재함 저속 놓기", drop))
        v2.set_motion_load(arm, "held_slow")
    if not already_at_drop and gate is not None and not slow \
            and ENABLE_TRAPEZOID_HELD_TRANSPORT:
        # First pumpkin, after the /harvest wait: the same hover -> drop as
        # the rest (trapezoid_held_transport's 적재함 놓기).
        pause = (PLUS_SIDE_HOVER_PAUSE_SEC if float(drop[0]) > 0.0
                 else MINUS_SIDE_HOVER_PAUSE_SEC)
        if pause > 0.0:
            time.sleep(pause)
        v2.set_motion_load(arm, "held_plus_drop")
        move_on_profile(arm, drop, v2.duration_for_target_joint_speed(
            np.asarray(arm.joints(), dtype=float), drop, min_duration=0.3),
            "적재함 놓기")
    elif not already_at_drop:
        print("[적재] 새로 저장한 놓기 자세로 하강합니다."
              + (f" (저속, {SLOW_LOAD_DROP_LOWER_M * 1000:.0f}mm 낮게)" if slow else ""))
        arm.move_joints(
            drop,
            duration=v2.duration_for_target_joint_speed(
                v2._BIN_HOVER_JOINTS,
                drop,
                min_duration=BIN_DESCENT_MIN_DURATION_SEC,
            ),
        )
    drop_settle = max(BIN_DROP_SETTLE_SEC, SLOW_LOAD_DROP_SETTLE_SEC if slow else 0.0)
    if drop_settle > 0.0:
        settle_after_arm_move(arm, drop, drop_settle)

    print("[적재] 그리퍼를 열어 주황 호박을 놓습니다." + (" (저속 적재)" if slow else ""))
    with v2.gripper_profile_off(arm):  # restored once the opening has ended
        if RELEASE_WHILE_RISING and not slow:
            release_gripper(arm, default_gripper_value, wait=False)
        else:
            release_gripper(arm, default_gripper_value)
        if is_last and DEPARTURE_AT_LAST_RELEASE:
            departure_signal_gate()  # Pinky departs now (see the flag)
        # This wait is for fruit release, not joint settling; keep it fixed.
        time.sleep(SLOW_LOAD_RELEASE_WAIT_SEC if slow else BIN_SETTLE_SEC)
        v2.set_motion_load(arm, "transit")  # released: the empty-arm speed again

        # Keep the gripper open until it has cleared the robot/bin obstacles.
        print("[적재] 열린 그리퍼 그대로 적재함 상공 자세로 먼저 복귀합니다.")
        move_on_profile(
            arm,
            v2._BIN_HOVER_JOINTS,
            v2.duration_for_target_joint_speed(
                drop,
                v2._BIN_HOVER_JOINTS,
                min_duration=OPEN_GRIPPER_RISE_MIN_DURATION_SEC,
            ),
            "적재함 상공 복귀",
        )
    v2.cycle_timer.lap("놓기·상공 복귀")
    direct_next = not is_last and DIRECT_NEXT_TARGET_FROM_BIN_HOVER
    # Straight on to the next pumpkin: its rotation starts from rest anyway,
    # so no settle here. The last pumpkin keeps it (departure_ready follows).
    if not direct_next:
        settle_after_arm_move(
            arm, v2._BIN_HOVER_JOINTS, BIN_WAYPOINT_SETTLE_SEC
        )

    if direct_next:
        global _direct_hover_pending
        _direct_hover_pending = True
        print(
            "[다음 목표 직행] 적재함 상공에서 접힘 자세를 생략하고 "
            "다음 호박으로 이동합니다."
        )
        return

    if is_last and not DEPARTURE_AT_LAST_RELEASE:
        # Reached only after ⑱ release, ⑲ open-gripper rise and its settle all
        # returned normally; any failure raised above and skips this.
        departure_signal_gate()
        # Pinky may now be driving away. Everything below stays at the arm's
        # station: gripper width restore in place, then the taught fold from
        # bin hover (base joint unchanged), centre return and ㉒ PARK. The
        # open gripper already cleared the bin at hover, so none of these
        # motions reaches down into the Pinky bin.

    if not is_last:
        print("[다음 목표 준비] 기본 폭을 재확인하고 적재함 방향에서 팔을 접습니다.")

    print("[적재] 상공에서 시작 당시 기본 그리퍼 폭으로 정리합니다.")
    arm.gripper(
        default_gripper_value,
        duration=(
            LAST_PUMPKIN_GRIPPER_RESTORE_DURATION_SEC
            / LAST_PUMPKIN_CLEANUP_SPEEDUP
            / BIN_GRIPPER_RESTORE_EXTRA_SPEEDUP
            if is_last
            else NEXT_TARGET_GRIPPER_RESTORE_DURATION_SEC
            / BIN_GRIPPER_RESTORE_EXTRA_SPEEDUP
        ),
        stall_guard=False,
        wait=True,
    )

    use_direct_hover_park = False
    if is_last and DIRECT_LAST_HOVER_TO_PARK:
        try:
            actual_hover, direct_duration = plan_direct_last_hover_to_park(
                arm
            )
            max_delta = float(np.max(np.abs(np.degrees(
                scan.omx_robot.FOLDED - actual_hover
            ))))
            print(
                "[마지막 정리 직행] 적재함 상공에서 접힘 자세를 "
                f"생략하고 PARK로 이동합니다. 최대 변화 "
                f"{max_delta:.1f}도 / duration {direct_duration:.2f}초"
            )
            _direct_last_park_pending = True
            _direct_last_park_duration = direct_duration
            use_direct_hover_park = True
        except (AttributeError, TypeError, ValueError, RuntimeError) as error:
            print(
                f"[마지막 정리 hover fallback] {error}; 기존 접힘 "
                "경로를 사용합니다."
            )

    if not use_direct_hover_park:
        print("[다음 목표 준비] 적재함 방향에서 팔을 접습니다. (1.5배)")
        last_fold_current_duration = v2.duration_for_target_joint_speed(
            v2._BIN_HOVER_JOINTS,
            v2._BIN_FOLDED_JOINTS,
            min_duration=LAST_PUMPKIN_FOLD_MIN_DURATION_SEC,
        )
        arm.move_joints(
            v2._BIN_FOLDED_JOINTS,
            duration=(
                last_cleanup_duration_3x(
                    v2._BIN_HOVER_JOINTS,
                    v2._BIN_FOLDED_JOINTS,
                    current_duration=last_fold_current_duration,
                    minimum_duration=LAST_PUMPKIN_FOLD_MIN_DURATION_SEC,
                )
                if is_last
                else v2.duration_with_safe_speedup(
                    v2._BIN_HOVER_JOINTS,
                    v2._BIN_FOLDED_JOINTS,
                    min_duration=BIN_FOLD_DURATION_SEC,
                    speedup=NEXT_TARGET_FOLD_SPEEDUP,
                )
            ),
        )

    if is_last:
        center_joints = np.asarray(calibration["camera_joints"], dtype=float)
        use_direct_park = use_direct_hover_park
        if not use_direct_park and DIRECT_LAST_FOLD_TO_PARK:
            try:
                actual_fold, direct_duration = plan_direct_last_fold_to_park(
                    arm
                )
                max_delta = float(np.max(np.abs(np.degrees(
                    scan.omx_robot.FOLDED - actual_fold
                ))))
                print(
                    "[마지막 정리 직행] 중앙 안전 자세를 생략하고 "
                    f"접힘 자세에서 PARK로 이동합니다. 최대 변화 "
                    f"{max_delta:.1f}도 / duration {direct_duration:.2f}초"
                )
                _direct_last_park_pending = True
                _direct_last_park_duration = direct_duration
                use_direct_park = True
            except (AttributeError, TypeError, ValueError, RuntimeError) as error:
                print(
                    f"[마지막 정리 fallback] {error}; 기존 중앙 안전 "
                    "자세를 거쳐 PARK합니다."
                )

        if not use_direct_park:
            print("[수확 완료] 마지막 과실이므로 중앙 안전 자세로 복귀합니다.")
            arm.move_joints(
                center_joints,
                duration=last_cleanup_duration_3x(
                    v2._BIN_FOLDED_JOINTS,
                    center_joints,
                    current_duration=LAST_PUMPKIN_CENTER_RETURN_DURATION_SEC,
                ),
            )
            settle_after_arm_move(
                arm,
                calibration["camera_joints"],
                LAST_PUMPKIN_CENTER_SETTLE_SEC,
            )
        _last_pumpkin_cleanup_completed = True
    else:
        print("[다음 목표 준비] 중앙 자세를 거치지 않고 다음 과실로 진행합니다.")


def main() -> None:
    configure_selective_speed()

    # The collision-aware poses were just re-taught.  Use the saved drop pose
    # exactly, without the older v2/v3 additional height interpolation.
    v2.DROP_RAISE_M = 0.0
    (
        v2._BIN_HOVER_JOINTS,
        v2._BIN_DROP_JOINTS,
        saved_drop_m,
    ) = v2.load_adjusted_bin_poses()

    calibration = scan.base.load_calibrations()
    v2._BIN_FOLDED_JOINTS = np.asarray(
        calibration["camera_joints"], dtype=float
    ).copy()
    v2._BIN_FOLDED_JOINTS[0] = v2._BIN_HOVER_JOINTS[0]

    # v2's harvest action looks up the deposit function from its module at
    # runtime, so replace only that stage with the safer ordering above.
    v2.deposit_and_prepare_next = deposit_open_then_rise

    print("새 적재함 자세를 그대로 불러왔습니다:", v2.BIN_POSE_PATH)
    print("적재함 상공 [deg]:", np.round(np.degrees(v2._BIN_HOVER_JOINTS), 1))
    print("적재함 놓기 [deg]:", np.round(np.degrees(v2._BIN_DROP_JOINTS), 1))
    print(f"저장된 상공→놓기 하강량: {saved_drop_m * 1000:.1f} mm")
    print("일반 준비·이동: v3보다 1.5배")
    print("접근·상승·접기·적재함 이동·하강·상승: 관절 평균 21.9°/s 기준")
    print("호박 집기 하강·그리퍼: v3 속도 유지")
    print("호박 배출 후 열린 그리퍼로 상공 복귀한 다음 그리퍼를 정리합니다.")

    scan.require_start = v2.require_full_auto_start
    scan.add_global_track = v2.add_global_track_one_to_one
    scan.print_summary = v2.print_summary_with_requested_names
    scan.harvest_one = v2.harvest_one_direct
    scan.AUTO_COUNTDOWN_SEC = 0
    scan.main()


if __name__ == "__main__":
    main()
