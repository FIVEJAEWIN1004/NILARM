#!/usr/bin/env python3
"""Improved full-auto orange pumpkin harvest-to-bin pipeline.

Changes from v1:
- release 5 mm above the taught drop pose;
- print exact Orange/Green totals before harvesting;
- prevent two tracks from the same camera angle merging into one pumpkin;
- move bin -> next target directly through a folded transport pose, without
  returning to the central camera angle between pumpkins.
"""

from __future__ import annotations

from collections import Counter
from contextlib import contextmanager
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

import numpy as np

from vision_pkg.pumpkin_detection import spatial_tracking

from . import joint_trajectory
from . import pumpkin_auto_scan_count_orange_harvest as scan


BIN_POSE_PATH = Path(__file__).with_name("pumpkin_new_bin_pose.json")
DROP_RAISE_M = 0.005
BIN_HOVER_DURATION_SEC = 8.0
BIN_DROP_DURATION_SEC = 3.0
BIN_FOLD_DURATION_SEC = 8.0
BIN_SETTLE_SEC = 0.7
# The normal scan step (③) averages 22.53 deg/s.  21.9 deg/s keeps the
# quintic peak (x1.875 = 41.06 deg/s) under the ~41.2 deg/s servo Profile
# Velocity.  Each floor keeps short moves gentle; held moves are stricter.
TARGET_AVERAGE_JOINT_SPEED_DPS = 21.9
SERVO_PROFILE_VELOCITY_DPS = 41.2
SERVO_PROFILE_ACCELERATION_DPS2 = 215.0
QUINTIC_PEAK_VELOCITY_FACTOR = 1.875
QUINTIC_PEAK_ACCELERATION_FACTOR = 5.7735
SAFE_APPROACH_SPEEDUP = 2.0
HELD_BIN_MOVE_SPEEDUP = 2.0
SAFE_APPROACH_PREALIGN_MIN_DURATION_SEC = 1.2
SAFE_APPROACH_HIGH_MIN_DURATION_SEC = 1.4
LIFT_STEP_MIN_DURATION_SEC = 0.8
LIFT_EARLY_SPEEDUP = 1.7
LIFT_EARLY_MIN_DURATION_SEC = 0.50
HELD_FOLD_MIN_DURATION_SEC = 1.0
HELD_BIN_ROTATION_MIN_DURATION_SEC = 1.0
HELD_MOVE_SPEEDUP = 2.0
FINAL_APPROACH_DURATIONS_SEC = (2.5, 2.0, 2.0)
# 6.5 s / 4.0 = 1.6 s: about the servo-profile floor of a typical descent.
DIRECT_FINAL_APPROACH_SPEEDUP = 4.0
DIRECT_FINAL_APPROACH_MIN_DURATION_SEC = 0.5
# current-limited: stops on the pumpkin. Runs with the gripper servo profile
# off (gripper_profile_off): the profile alone needed ~0.9 s to close.
GRIPPER_CLOSE_DURATION_SEC = 0.4
# Lift approximately 40 mm clear of the floor, then pass that waypoint without
# stopping as the arm folds in the pumpkin's direction.
LIFT_TO_FOLD_VIA_CLEARANCE_M = 0.040
# The direct lift (grasp -> ~+40 mm) runs this much faster again, on top of
# the held phase's speedup: its requested time and its 0.8 s floor are both
# divided; the servo-profile floors stay, so it never exceeds the profile.
LIFT_EXTRA_SPEEDUP = 1.5
LIFT_TO_FOLD_VIA_SPEED_DPS = 5.0

_BIN_HOVER_JOINTS: np.ndarray | None = None
_BIN_DROP_JOINTS: np.ndarray | None = None
# The drop pose from SLOW_LOAD_FROM_PUMPKIN on (v5: 20 mm below the usual).
_BIN_SLOW_DROP_JOINTS: np.ndarray | None = None
# True while the held pumpkin is one of those (set at the grasp).
_slow_load = False
_BIN_FOLDED_JOINTS: np.ndarray | None = None
_ORIGINAL_PRINT_SUMMARY = scan.print_summary
_precomputed_harvest_plans: dict[int, "HarvestPlan"] = {}
# True once move_held_pumpkin_to_bin already ended at bin hover.
_held_at_bin_hover = False
# True once it passed bin hover without stopping and ended at the drop pose.
_held_at_bin_drop = False
# Joint speed cap while passing bin hover on the way down to the drop pose
# (joints that reverse there still stop). Tune on the real arm.
HOVER_TO_DROP_VIA_SPEED_DPS = 20.0


# The scan's pumpkins (all labels), the one being harvested and those already
# in the bin: what is still on the field (v4's map-aware fold skip).
_field_clusters: list = []
_current_target = None
_harvested: list = []

# [시간] per harvest stage; harvest_one_direct resets it per pumpkin.
cycle_timer = scan.PhaseTimer()


@contextmanager
def gripper_profile_off(arm):
    """Gripper moves inside run at their trajectory's speed: the gripper
    servo's profile is off (0 = no limit) and restored once any async gripper
    move has ended. Its current limit still bounds the force."""
    from omx_f import config as omx_config

    set_profile = getattr(arm, "set_profile", None)
    gripper = scan.omx_robot.GRIPPER
    if set_profile is not None:
        set_profile(0, 0, joints=gripper)
    try:
        yield
    finally:
        busy = getattr(arm, "gripper_busy", None)
        while busy is not None and busy():
            time.sleep(0.005)
        if set_profile is not None:
            set_profile(omx_config.PROFILE_VELOCITY,
                        omx_config.PROFILE_ACCELERATION, joints=gripper)


# The bin fills up: from this pumpkin on (1-based count of loaded ones) it
# is carried as fast as before, but stops at bin hover and descends on v4's
# gentler "held_slow" load to _BIN_SLOW_DROP_JOINTS, so it does not bounce
# out. 0 = never.
SLOW_LOAD_FROM_PUMPKIN = 7


def set_motion_load(arm, load: str) -> None:
    """Load-graded speed: "empty" (scan) / "transit" / "held" / "descent" (v4's
    LoadAwareOmxFollower); any other arm ignores it."""
    set_load = getattr(arm, "set_load", None)
    if set_load is not None:
        set_load(load)


def move_to_prealign(arm, target, duration: float) -> None:
    """joint1 rotation toward the pumpkin; v4 installs a faster one."""
    arm.move_joints(target, duration=duration)


def move_to_high_approach(arm, target, duration: float) -> None:
    """The move to +80 mm above the pumpkin; v4 installs a faster one."""
    arm.move_joints(target, duration=duration)


def next_target_approach_completed() -> None:
    """Notify an optional wrapper after the next pre-alignment completes."""


def direct_hover_approach_delta_guard_bypass_enabled() -> bool:
    """Keep the normal folded-pose approach guards unless v4 opts in."""
    return False


def continuous_safe_approach_enabled() -> bool:
    """Keep the verified stop-to-stop approach unless v4 opts in."""
    return False


def direct_final_approach_enabled() -> bool:
    """Keep the verified staged descent unless the competition wrapper opts in."""
    return False


def skip_high_approach_enabled() -> bool:
    """Keep the +80 mm approach waypoint unless the wrapper opts in."""
    return False


def continuous_approach_to_grasp_enabled() -> bool:
    """Keep the staged ⑫~⑬ path unless the competition wrapper opts in."""
    return False


def direct_lift_to_escape_enabled() -> bool:
    """Keep staged ⑮ unless the competition wrapper enables direct lift."""
    return False


def rotate_to_hover_enabled() -> bool:
    """Keep rotate-folded then unfold unless the wrapper merges them."""
    return False


def skip_prealign_rotation_enabled(prealign=None) -> bool:
    """Keep the joint1 rotation stop before +80 mm unless the wrapper opts in
    (for the pumpkin whose rotation pose is `prealign`)."""
    return False


def held_transport_to_drop(arm, prealign_joints, joints_stages) -> bool:
    """Grasp -> bin drop pose by the wrapper's own moves; False (the default,
    nothing moved) = the moves below."""
    return False


def hover_to_drop_blend_duration(hover, drop) -> float | None:
    """Hover -> drop time to blend into the rotate-to-hover move; None keeps
    the stop at bin hover (the default, and whenever the wrapper needs it)."""
    return None


def lift_via_ratio() -> float:
    """Where LIFT_TO_FOLD_VIA_CLEARANCE_M lies between the +30 mm stage and
    the top approach stage (scan.grasp.APPROACH_CLEARANCES_M[0])."""
    top, plus30 = scan.grasp.APPROACH_CLEARANCES_M[:2]
    return min(1.0, (LIFT_TO_FOLD_VIA_CLEARANCE_M - plus30) / (top - plus30))


def select_bin_side(arm, plus: bool) -> None:
    """At the grasp: set the bin poses for this pumpkin; v4 shifts plus side."""


def fast_descent_to_plus30(arm, joints_stages) -> None:
    """After the stop above the pumpkin, before the final descent; v4 goes
    down to +30 mm fast (the final descent then starts there)."""


def before_next_approach(arm, cluster) -> None:
    """Before planning the approach to `cluster` from where the arm is; v4
    goes via the plus-side mid pose from the bin hover."""


def held_return_poses(arm, prealign):
    """(fold, raised bin hover or None); v4 raises the plus side."""
    return np.asarray(prealign, dtype=float), None


def plan_direct_lift_to_escape(arm, actual_start, joints_stages, prealign):
    """Plan grasp -> approximately +40 mm -> folded without stopping."""
    start = checked_vector(actual_start, 5, "직접 리프트 실제 시작 관절")
    lift_targets = []
    previous = start
    for label, target in zip(
        ("+10mm 리프트", "+30mm 리프트", "+80mm 리프트"),
        (joints_stages[2], joints_stages[1], joints_stages[0]),
    ):
        target = checked_vector(target, 5, label)
        previous = arm.check_limits(target, previous)
        lift_targets.append(previous)

    staged_durations = []
    previous = start
    for index, target in enumerate(lift_targets):
        if index < 2:
            current_duration = early_lift_duration(previous, target)
            minimum_duration = LIFT_EARLY_MIN_DURATION_SEC
        else:
            current_duration = duration_for_target_joint_speed(
                previous,
                target,
                min_duration=LIFT_STEP_MIN_DURATION_SEC,
            )
            minimum_duration = LIFT_STEP_MIN_DURATION_SEC
        staged_durations.append(held_segment_duration_2x(
            previous,
            target,
            current_duration=current_duration,
            minimum_duration=minimum_duration,
        ))
        previous = target

    plus30, plus80 = lift_targets[1], lift_targets[2]
    via40 = arm.check_limits(
        plus30 + lift_via_ratio() * (plus80 - plus30), plus30)
    folded = arm.check_limits(
        checked_vector(prealign, 5, "수확 방향 접힘"), via40
    )

    delta_deg = float(np.max(np.abs(np.degrees(via40 - start))))
    requested = sum(staged_durations) / 2.0
    velocity_floor = (
        delta_deg * QUINTIC_PEAK_VELOCITY_FACTOR
        / SERVO_PROFILE_VELOCITY_DPS
    )
    acceleration_floor = math.sqrt(
        QUINTIC_PEAK_ACCELERATION_FACTOR * delta_deg
        / SERVO_PROFILE_ACCELERATION_DPS2
    )
    duration = max(
        requested / LIFT_EXTRA_SPEEDUP,
        velocity_floor,
        acceleration_floor,
        LIFT_STEP_MIN_DURATION_SEC / LIFT_EXTRA_SPEEDUP,
    )
    fold_duration = max(
        HELD_FOLD_MIN_DURATION_SEC,
        duration_with_safe_speedup(
            via40,
            folded,
            min_duration=HELD_FOLD_MIN_DURATION_SEC,
            speedup=HELD_BIN_MOVE_SPEEDUP,
        ),
    )
    requested_fold = held_segment_duration_2x(
        via40,
        folded,
        current_duration=fold_duration,
        minimum_duration=HELD_FOLD_MIN_DURATION_SEC,
    )
    rounded, velocities, _coefficients = joint_trajectory.plan(
        start,
        [via40, folded],
        [duration, requested_fold],
        [LIFT_TO_FOLD_VIA_SPEED_DPS],
        float(getattr(arm, "hz", 100.0)),
    )
    if np.allclose(velocities[1], 0.0):
        raise ValueError("+40mm 연결점에서 전 관절이 정지하는 경로입니다.")
    return {
        "segments": [(via40, rounded[0]), (folded, rounded[1])],
        "via_speed_caps_dps": (LIFT_TO_FOLD_VIA_SPEED_DPS,),
        "previous_total_duration": sum(staged_durations),
        "requested_total_duration": requested,
        "actual_total_duration": sum(rounded),
    }


def plan_continuous_approach_to_grasp(
    arm,
    actual_start,
    prealign,
    high_approach,
    final_grasp,
    staged_durations,
):
    """Plan current -> prealign -> +80 mm -> grasp at up to 2x speed."""
    start = checked_vector(actual_start, 5, "연속 접근 시작 관절")
    targets = []
    previous = start
    for label, target in (
        ("prealign", prealign),
        ("+80mm 접근", high_approach),
        ("최종 파지", final_grasp),
    ):
        target = checked_vector(target, 5, label)
        previous = arm.check_limits(target, previous)
        targets.append(previous)

    baseline = [float(value) for value in staged_durations]
    previous_total = sum(baseline)
    if previous_total <= 0.0:
        raise ValueError("기존 단계형 접근 시간이 유효하지 않습니다.")
    requested = [value / 2.0 for value in baseline]
    via_caps = (
        TARGET_AVERAGE_JOINT_SPEED_DPS,
        TARGET_AVERAGE_JOINT_SPEED_DPS,
    )
    hz = float(getattr(arm, "hz", 100.0))

    # The whole path is checked before the first write. Increase every segment
    # together only when the requested 2x timing exceeds a trajectory limit.
    scale = 1.0
    last_error = None
    while scale <= 8.0 + 1e-9:
        candidate = [value * scale for value in requested]
        try:
            rounded, velocities, _coefficients = joint_trajectory.plan(
                start, targets, candidate, via_caps, hz
            )
            if any(np.allclose(velocity, 0.0) for velocity in velocities[1:-1]):
                raise RuntimeError(
                    "prealign 또는 +80mm에서 전 관절이 정지하는 "
                    "경로입니다."
                )
            return {
                "segments": list(zip(targets, rounded)),
                "via_speed_caps_dps": via_caps,
                "previous_total_duration": previous_total,
                "requested_total_duration": previous_total / 2.0,
                "actual_total_duration": sum(rounded),
            }
        except ValueError as error:
            last_error = error
            scale += 0.02
    raise ValueError(f"안전한 연속 접근 시간을 찾지 못했습니다: {last_error}")


def direct_final_approach_duration(start_joints, target_joints) -> float:
    """Return the fastest requested direct descent within quintic limits."""
    delta_deg = float(np.max(np.abs(np.degrees(
        np.asarray(target_joints, dtype=float)
        - np.asarray(start_joints, dtype=float)
    ))))
    requested = sum(FINAL_APPROACH_DURATIONS_SEC) / DIRECT_FINAL_APPROACH_SPEEDUP
    velocity_floor = (
        delta_deg * QUINTIC_PEAK_VELOCITY_FACTOR
        / SERVO_PROFILE_VELOCITY_DPS
    )
    acceleration_floor = math.sqrt(
        QUINTIC_PEAK_ACCELERATION_FACTOR * delta_deg
        / SERVO_PROFILE_ACCELERATION_DPS2
    )
    return max(
        requested,
        velocity_floor,
        acceleration_floor,
        DIRECT_FINAL_APPROACH_MIN_DURATION_SEC,
    )


@dataclass
class HarvestPlan:
    """Pre-harvest feasibility and estimated approach cost for one cluster."""

    cluster: scan.PumpkinCluster
    observation: scan.Detection | None
    corrected_target: dict | None
    prealign_joints: np.ndarray | None
    joints_stages: list[np.ndarray] | None
    approach_deltas: list | None
    predicted_approach_duration: float
    predicted_joint_cost: float
    valid: bool
    rejection_reason: str = ""
    original_index: int = 0


# The last wait_until_arm_settled: elapsed seconds and the last thing it
# waited on ("velocity" / "position", joint index, value, tolerance, at
# seconds); None if it was never unsettled after the first velocity sample.
last_settle: dict = {}


def wait_until_arm_settled(
    arm,
    target_joints,
    *,
    min_settle_sec: float,
    max_settle_sec: float,
    position_tolerance_deg: float = 0.5,
    velocity_tolerance_dps: float = 0.5,
    stable_window_sec: float = 0.15,
    sample_period_sec: float = 0.05,
    cancel_callback=None,
    position_joint_indices=None,
    velocity_baseline_sec: float = 0.0,
) -> bool:
    """Return early on stable feedback, falling back to the original timeout.

    position_joint_indices limits the position check to those joints (None =
    all); the velocity check always covers every joint, against
    velocity_tolerance_dps (one value, or one per joint).
    velocity_baseline_sec > 0: velocity is taken against the newest sample at
    least that old, so a fast sample period does not turn one encoder tick of
    jitter into a large speed (0 = against the previous sample).
    """
    started = time.monotonic()
    deadline = started + float(max_settle_sec)
    target = np.asarray(target_joints, dtype=float)
    history: list[tuple[float, np.ndarray]] = []  # (time, joints), oldest first
    stable_since = None
    last_settle.clear()
    last_settle.update(elapsed=0.0, blocker=None)

    while True:
        if cancel_callback is not None and cancel_callback():
            raise scan.ScanCancelled
        now = time.monotonic()
        remaining = deadline - now
        if remaining <= 0.0:
            last_settle["elapsed"] = now - started
            return False
        time.sleep(min(float(sample_period_sec), remaining))
        now = time.monotonic()
        try:
            current = np.asarray(arm.joints(), dtype=float)
            if current.shape != target.shape or not np.all(np.isfinite(current)):
                raise ValueError("invalid joint feedback")
        except (AttributeError, TypeError, ValueError, RuntimeError):
            remaining = deadline - now
            if remaining > 0.0:
                time.sleep(remaining)
            return False

        baseline = [(t, q) for t, q in history
                    if now - t >= float(velocity_baseline_sec)]
        if not baseline:
            velocity_ok = False
        else:
            previous_time, previous = baseline[-1]
            dt = max(now - float(previous_time), 1e-6)
            velocity = np.abs(np.degrees(current - previous)) / dt
            tolerance = np.broadcast_to(
                np.asarray(velocity_tolerance_dps, dtype=float), velocity.shape)
            velocity_ok = bool(np.all(velocity <= tolerance))
            if not velocity_ok:
                worst = int(np.argmax(velocity / tolerance))
                last_settle["blocker"] = (
                    "velocity", worst, float(velocity[worst]),
                    float(tolerance[worst]), now - started)
        position_diff = current - target
        if position_joint_indices is not None:
            position_diff = position_diff[list(position_joint_indices)]
        position_error = float(np.max(np.abs(np.degrees(position_diff))))
        elapsed = now - started
        if baseline and position_error > float(position_tolerance_deg):
            joints = (list(position_joint_indices)
                      if position_joint_indices is not None
                      else list(range(len(target))))
            worst = joints[int(np.argmax(np.abs(position_diff)))]
            last_settle["blocker"] = (
                "position", worst, position_error,
                float(position_tolerance_deg), elapsed)
        stable = (
            elapsed >= float(min_settle_sec)
            and position_error <= float(position_tolerance_deg)
            and velocity_ok
        )
        if stable:
            if stable_since is None:
                stable_since = now
            if now - stable_since >= float(stable_window_sec):
                last_settle["elapsed"] = now - started
                return True
        else:
            stable_since = None
        history.append((now, current))
        if len(baseline) > 1:  # keep only the newest sample old enough
            del history[:len(baseline) - 1]


def duration_for_target_joint_speed(
    start_joints,
    target_joints,
    *,
    min_duration: float,
    target_speed_dps: float = TARGET_AVERAGE_JOINT_SPEED_DPS,
) -> float:
    """Time a joint move [rad] so its largest joint averages <= target speed."""
    delta = np.asarray(target_joints, dtype=float) - np.asarray(
        start_joints, dtype=float
    )
    max_delta_deg = float(np.max(np.abs(np.degrees(delta))))
    return max(float(min_duration), max_delta_deg / target_speed_dps)


def duration_with_safe_speedup(
    start_joints,
    target_joints,
    *,
    min_duration: float,
    speedup: float,
) -> float:
    """Shorten a move by the requested factor within OMX profile limits."""
    delta = np.asarray(target_joints, dtype=float) - np.asarray(
        start_joints, dtype=float
    )
    max_delta_deg = float(np.max(np.abs(np.degrees(delta))))
    current = duration_for_target_joint_speed(
        start_joints,
        target_joints,
        min_duration=min_duration,
    )
    velocity_floor = (
        max_delta_deg * QUINTIC_PEAK_VELOCITY_FACTOR
        / SERVO_PROFILE_VELOCITY_DPS
    )
    acceleration_floor = (
        QUINTIC_PEAK_ACCELERATION_FACTOR * max_delta_deg
        / SERVO_PROFILE_ACCELERATION_DPS2
    ) ** 0.5
    return max(current / float(speedup), velocity_floor, acceleration_floor)


def early_lift_duration(start_joints, target_joints) -> float:
    """Speed up only the first two lift segments, with a final 0.50 s floor."""
    return max(
        LIFT_EARLY_MIN_DURATION_SEC,
        duration_with_safe_speedup(
            start_joints,
            target_joints,
            min_duration=LIFT_STEP_MIN_DURATION_SEC,
            speedup=LIFT_EARLY_SPEEDUP,
        ),
    )


def held_segment_duration_2x(
    start_joints,
    target_joints,
    *,
    current_duration: float,
    minimum_duration: float,
) -> float:
    """Halve one ⑮/⑯ move without crossing its existing or servo floors."""
    delta_deg = float(np.max(np.abs(np.degrees(
        np.asarray(target_joints, dtype=float)
        - np.asarray(start_joints, dtype=float)
    ))))
    velocity_floor = (
        delta_deg * QUINTIC_PEAK_VELOCITY_FACTOR
        / SERVO_PROFILE_VELOCITY_DPS
    )
    acceleration_floor = math.sqrt(
        QUINTIC_PEAK_ACCELERATION_FACTOR * delta_deg
        / SERVO_PROFILE_ACCELERATION_DPS2
    )
    return max(
        float(current_duration) / HELD_MOVE_SPEEDUP,
        velocity_floor,
        acceleration_floor,
        float(minimum_duration),
    )


def require_full_auto_start() -> None:
    angles = ", ".join(f"{angle:+d}" for angle in scan.SCAN_OFFSETS_DEG)
    print("\n이 프로그램은 각도 입력 없이 대회용 선택 각도를 자동 스캔합니다.")
    print(f"자동 스캔 각도: {angles}도")
    print("전체 호박을 중복 제거해 집계한 뒤 주황 호박만 자동 수확합니다.")
    print("초록·UNKNOWN 호박에는 접근하지 않습니다.")
    print("사람·케이블을 치우고 적재함을 티칭·검증한 위치에 고정하세요.")
    while True:
        answer = input("자동 스캔을 시작하려면 HARVEST_ORANGE 입력: ").strip()
        if answer == "HARVEST_ORANGE":
            return
        if answer.upper() == "Q":
            raise scan.ScanCancelled
        print("HARVEST_ORANGE를 정확히 입력해야 시작합니다. 취소는 Q입니다.")


def checked_vector(value, size: int, label: str) -> np.ndarray:
    vector = np.asarray(value, dtype=float)
    if vector.shape != (size,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{label}에 유효한 {size}개 값이 없습니다.")
    return vector


def load_adjusted_bin_poses() -> tuple[np.ndarray, np.ndarray, float]:
    """Return hover and a joint-interpolated drop pose about 5 mm higher."""
    if not BIN_POSE_PATH.is_file():
        raise FileNotFoundError(
            f"새 적재함 자세 파일이 없습니다: {BIN_POSE_PATH}\n"
            "먼저 pumpkin_new_bin_pose_teach.py에서 SAVE까지 완료하세요."
        )

    data = json.loads(BIN_POSE_PATH.read_text(encoding="utf-8"))
    hover_data = data.get("hover", {})
    drop_data = data.get("drop", {})
    hover_joints = checked_vector(hover_data.get("joints_rad"), 5, "hover.joints_rad")
    taught_drop_joints = checked_vector(drop_data.get("joints_rad"), 5, "drop.joints_rad")

    hover_pose = np.asarray(hover_data.get("tool_pose"), dtype=float)
    drop_pose = np.asarray(drop_data.get("tool_pose"), dtype=float)
    if (
        hover_pose.size < 3
        or drop_pose.size < 3
        or not np.all(np.isfinite(hover_pose[:3]))
        or not np.all(np.isfinite(drop_pose[:3]))
    ):
        raise ValueError("적재함 JSON에 상공·놓기 tool_pose가 없습니다.")

    taught_drop_m = float(hover_pose[2] - drop_pose[2])
    if taught_drop_m <= DROP_RAISE_M:
        raise ValueError(
            f"저장된 하강량이 {taught_drop_m * 1000:.1f}mm라서 "
            f"{DROP_RAISE_M * 1000:.1f}mm 높일 수 없습니다."
        )

    adjusted_drop_m = taught_drop_m - DROP_RAISE_M
    interpolation = adjusted_drop_m / taught_drop_m
    adjusted_drop_joints = hover_joints + interpolation * (
        taught_drop_joints - hover_joints
    )
    return hover_joints, adjusted_drop_joints, adjusted_drop_m


def track_view_angle(track: scan.ViewTrack) -> int:
    return int(round(track.best_detection().commanded_offset_deg))


def cluster_has_view_angle(cluster: scan.PumpkinCluster, angle: int) -> bool:
    return any(
        int(round(observation.commanded_offset_deg)) == angle
        for observation in cluster.observations
    )


# Positive Z is upward.  These competition-only residuals adjust the complete
# approach stack and final grasp height for the selected observation angle.
ANGLE_GRASP_Z_OFFSET_M = scan.multi.DEFAULT_ANGLE_GRASP_Z_OFFSET_M
# Field trim added on top of whatever the calibration gives (spatial or
# per-angle), every pumpkin whose height correction angle is the key.
# -130: grasped too low (+2 mm up). Recalibrated that angle -> remove it.
# 2026-11-09: every plus view (70/100/130) 2 mm lower, then 2 mm more (user's field calls).
# 2026-11-09: -130 2 mm lower again (+2 -> 0), then 2 mm more (-> -2; 0 mm in all with GRASP_Z_TRIM_M).
ANGLE_GRASP_Z_TRIM_M = {-130: -0.002, 70: -0.004, 100: -0.004, 130: -0.004}
# Field trim for every angle, added on top of the per-angle one above
# (-130: +2 + 2 = +4 mm in all). Positive = grasp higher.
GRASP_Z_TRIM_M = 0.002


def apply_angle_grasp_z_offset(target: dict, commanded_offset_deg: float) -> dict:
    """Return a copied target with the verified per-angle grasp-Z residual."""
    angle = int(round(float(commanded_offset_deg)))
    spatial_z = target.get("spatial_grasp_z_residual_m")
    if spatial_z is None:
        saved_z_offsets = scan.multi.load_angle_z_residuals()
        z_offset = saved_z_offsets.get(
            angle, ANGLE_GRASP_Z_OFFSET_M.get(angle, 0.0)
        )
    else:
        z_offset = float(spatial_z)
    z_offset += GRASP_Z_TRIM_M + ANGLE_GRASP_Z_TRIM_M.get(angle, 0.0)
    result = dict(target)
    result["angle_grasp_z_offset_m"] = z_offset
    result["planned_grasp_z"] = float(target["planned_grasp_z"]) + z_offset
    result["xyz_stages"] = [
        np.asarray(stage, dtype=float).copy() for stage in target["xyz_stages"]
    ]
    for stage in result["xyz_stages"]:
        stage[2] += z_offset
    return result


def select_grasp_z_correction_angle(
    cluster: scan.PumpkinCluster,
    selected_angle: int,
) -> int:
    """Use a unique calibrated view even when another view supplies XY."""
    observed_angles = {
        int(round(item.commanded_offset_deg)) for item in cluster.observations
    }
    calibrated_angles = set(ANGLE_GRASP_Z_OFFSET_M)
    calibrated_angles.update(scan.multi.load_angle_z_residuals())
    calibrated_observations = observed_angles.intersection(
        calibrated_angles
    )
    if len(calibrated_observations) == 1:
        return calibrated_observations.pop()
    return selected_angle


def corrected_target_for_cluster(
    cluster: scan.PumpkinCluster,
) -> tuple[scan.Detection, dict, int]:
    """Build the same corrected target used by the real harvest path."""
    observation = cluster.best_orange()
    if observation is None:
        raise ValueError("수확 가능한 주황 관측이 없습니다.")
    selected_angle = int(round(observation.commanded_offset_deg))
    correction_angle = select_grasp_z_correction_angle(
        cluster,
        selected_angle,
    )
    target = scan.make_original_height_target(observation.target)
    target = apply_angle_grasp_z_offset(target, correction_angle)
    return observation, target, correction_angle


def solve_harvest_approach(
    arm,
    calibration,
    cluster: scan.PumpkinCluster,
    current_joints,
    *,
    bypass_high_delta_guard: bool,
):
    """Reuse production corrections and IK for pre-plan and live re-plan."""
    observation, target, correction_angle = corrected_target_for_cluster(
        cluster
    )
    prealign, prealign_delta, joints_stages, deltas = (
        scan.multi.plan_fixed_pose_stages_from_folded_pose(
            arm,
            target["xyz_stages"],
            np.asarray(current_joints, dtype=float),
            calibration["pitch_rad"],
            calibration["roll_rad"],
            bypass_high_delta_guard=bypass_high_delta_guard,
        )
    )
    prealign_duration = max(
        SAFE_APPROACH_PREALIGN_MIN_DURATION_SEC,
        duration_with_safe_speedup(
            current_joints,
            prealign,
            min_duration=SAFE_APPROACH_PREALIGN_MIN_DURATION_SEC,
            speedup=SAFE_APPROACH_SPEEDUP,
        ),
    )
    high_duration = max(
        SAFE_APPROACH_HIGH_MIN_DURATION_SEC,
        duration_with_safe_speedup(
            prealign,
            joints_stages[0],
            min_duration=SAFE_APPROACH_HIGH_MIN_DURATION_SEC,
            speedup=SAFE_APPROACH_SPEEDUP,
        ),
    )
    return (
        observation,
        target,
        correction_angle,
        prealign,
        prealign_delta,
        joints_stages,
        deltas,
        prealign_duration,
        high_duration,
    )


def precompute_harvest_plans(
    arm,
    calibration,
    clusters: list[scan.PumpkinCluster],
    *,
    bypass_high_delta_guard: bool,
) -> list[HarvestPlan]:
    """Validate every target before motion and estimate its approach cost."""
    current_joints = np.asarray(arm.joints(), dtype=float)
    plans = []
    for original_index, cluster in enumerate(clusters):
        try:
            (
                observation,
                target,
                _correction_angle,
                prealign,
                _prealign_delta,
                joints_stages,
                deltas,
                prealign_duration,
                high_duration,
            ) = solve_harvest_approach(
                arm,
                calibration,
                cluster,
                current_joints,
                bypass_high_delta_guard=bypass_high_delta_guard,
            )
            plans.append(HarvestPlan(
                cluster=cluster,
                observation=observation,
                corrected_target=target,
                prealign_joints=prealign,
                joints_stages=joints_stages,
                approach_deltas=deltas,
                predicted_approach_duration=(
                    prealign_duration + high_duration
                ),
                predicted_joint_cost=prealign_duration + high_duration,
                valid=True,
                original_index=original_index,
            ))
        except (ValueError, RuntimeError) as error:
            plans.append(HarvestPlan(
                cluster=cluster,
                observation=cluster.best_orange(),
                corrected_target=None,
                prealign_joints=None,
                joints_stages=None,
                approach_deltas=None,
                predicted_approach_duration=float("inf"),
                predicted_joint_cost=float("inf"),
                valid=False,
                rejection_reason=str(error),
                original_index=original_index,
            ))
    return plans


def order_precomputed_harvest_plans(
    plans: list[HarvestPlan],
    *,
    optimize_joint_cost: bool,
) -> list[HarvestPlan]:
    """Return feasible plans deterministically, optionally by motion cost."""
    valid = [plan for plan in plans if plan.valid]
    if optimize_joint_cost:
        valid.sort(key=lambda plan: (
            plan.predicted_joint_cost,
            math.hypot(plan.cluster.x, plan.cluster.y),
            plan.original_index,
        ))
    else:
        valid.sort(key=lambda plan: (
            math.hypot(plan.cluster.x, plan.cluster.y),
            plan.original_index,
        ))
    return valid


def add_global_track_one_to_one(
    clusters: list[scan.PumpkinCluster],
    track: scan.ViewTrack,
) -> None:
    """Merge across views, never two pumpkins detected in the same view."""
    angle = track_view_angle(track)
    nearest = spatial_tracking.nearest_within(
        clusters,
        (track.x, track.y),
        scan.DUPLICATE_DISTANCE_M,
        eligible=lambda cluster: not cluster_has_view_angle(cluster, angle),
    )
    if nearest is not None:
        nearest.add_view(track)
        return

    clusters.append(
        scan.PumpkinCluster(
            x=track.x,
            y=track.y,
            observations=[track.best_detection()],
        )
    )


def record_field(clusters) -> None:
    """A new scan: every pumpkin it found is on the field, none harvested."""
    _field_clusters[:] = clusters
    _harvested.clear()


def print_summary_with_requested_names(
    clusters: list[scan.PumpkinCluster],
) -> list[scan.PumpkinCluster]:
    ripe = _ORIGINAL_PRINT_SUMMARY(clusters)
    record_field(clusters)
    counts = Counter(cluster.label() for cluster in clusters)
    print("\n========== Pumpkin Count ==========")
    print(f"Orange Pumpkin - {counts['ORANGE']}")
    print(f"Green Pumpkin - {counts['GREEN']}")
    if counts["UNKNOWN"]:
        print(f"Unknown Pumpkin - {counts['UNKNOWN']}")
    print("===================================")
    if ripe:
        input(
            "로봇팔이 중앙 기본 자세에 있습니다. 주변을 확인한 뒤 "
            "익은 과실 수확을 시작하려면 Enter: "
        )
    return ripe


def validate_bin_limits(arm, *poses: tuple[str, np.ndarray]) -> None:
    joint_names = ("joint1", "joint2", "joint3", "joint4", "joint5")
    kin = getattr(arm, "kin", None)
    limits = getattr(kin, "joint_limits", {}) if kin is not None else {}
    for label, joints in poses:
        bad = []
        for name, value in zip(joint_names, joints):
            if name in limits:
                lo, hi = limits[name]
                if not (float(lo) <= float(value) <= float(hi)):
                    bad.append(name)
        if bad:
            raise ValueError(f"{label} 자세의 {', '.join(bad)} 관절이 한계 밖입니다.")


def move_held_pumpkin_to_bin(
    arm,
    prealign_joints: np.ndarray,
    joints_stages: list[np.ndarray],
) -> None:
    """Lift, fold at the fruit angle, then rotate directly to the bin angle."""
    global _held_at_bin_hover, _held_at_bin_drop
    if _BIN_FOLDED_JOINTS is None:
        raise RuntimeError("적재함 운반 자세가 준비되지 않았습니다.")
    if held_transport_to_drop(arm, prealign_joints, joints_stages):
        if _slow_load or _held_at_bin_hover:  # stopped at hover (slow / first)
            _held_at_bin_hover = True
        else:
            _held_at_bin_drop = True
        return
    prealign_joints, hover_up = held_return_poses(arm, prealign_joints)

    # All lift IK stages remain validated even when only +80 mm is commanded.
    lift_path = [np.asarray(arm.joints(), dtype=float)] + [
        joints_stages[index] for index in (2, 1, 0)
    ]
    use_direct_lift = direct_lift_to_escape_enabled()
    if use_direct_lift:
        try:
            direct_plan = plan_direct_lift_to_escape(
                arm,
                np.asarray(arm.joints(), dtype=float),
                joints_stages,
                prealign_joints,
            )
            print(
                "[연속 리프트·접힘] 약 +40mm를 정지 없이 통과해 "
                "수확 방향 접힘 자세로 이동합니다. "
                f"기존 {direct_plan['previous_total_duration']:.2f}초 / "
                f"요청 {direct_plan['requested_total_duration']:.2f}초 / "
                f"전체 적용 {direct_plan['actual_total_duration']:.2f}초"
            )
            joint_trajectory.move_joints_continuous(
                arm,
                direct_plan["segments"],
                direct_plan["via_speed_caps_dps"],
            )
        except (AttributeError, TypeError, ValueError, RuntimeError) as error:
            print(
                f"[직접 리프트 fallback] {error}; 기존 +10/+30/+80mm "
                "단계형 리프트를 사용합니다."
            )
            use_direct_lift = False

    if not use_direct_lift:
        for index, (start, target) in enumerate(
            zip(lift_path, lift_path[1:])
        ):
            if index < 2:
                current_duration = early_lift_duration(start, target)
                minimum_duration = LIFT_EARLY_MIN_DURATION_SEC
            else:
                current_duration = duration_for_target_joint_speed(
                    start,
                    target,
                    min_duration=LIFT_STEP_MIN_DURATION_SEC,
                )
                minimum_duration = LIFT_STEP_MIN_DURATION_SEC
            arm.move_joints(
                target,
                duration=held_segment_duration_2x(
                    start,
                    target,
                    current_duration=current_duration,
                    minimum_duration=minimum_duration,
                ),
            )

    current_fold_duration = max(
        HELD_FOLD_MIN_DURATION_SEC,
        duration_with_safe_speedup(
            joints_stages[0],
            prealign_joints,
            min_duration=HELD_FOLD_MIN_DURATION_SEC,
            speedup=HELD_BIN_MOVE_SPEEDUP,
        ),
    )
    if not use_direct_lift:
        print("[운반 준비] +10/+30/+80 mm를 순서대로 완료한 뒤 팔을 접습니다.")
        arm.move_joints(
            prealign_joints,
            duration=held_segment_duration_2x(
                joints_stages[0],
                prealign_joints,
                current_duration=current_fold_duration,
                minimum_duration=HELD_FOLD_MIN_DURATION_SEC,
            ),
        )

    if rotate_to_hover_enabled() and _BIN_HOVER_JOINTS is not None:
        # Rotation moves joint1, the unfold joints 2-4: one move does both
        # instead of stopping at the folded bin pose in between.
        print("[운반] 적재함 방향 회전과 상공 자세 펼치기를 동시에 합니다.")
        current_duration = max(
            HELD_BIN_ROTATION_MIN_DURATION_SEC,
            duration_with_safe_speedup(
                prealign_joints,
                _BIN_HOVER_JOINTS,
                min_duration=HELD_BIN_ROTATION_MIN_DURATION_SEC,
                speedup=HELD_BIN_MOVE_SPEEDUP,
            ),
        )
        hover_duration = held_segment_duration_2x(
            prealign_joints,
            _BIN_HOVER_JOINTS,
            current_duration=current_duration,
            minimum_duration=HELD_BIN_ROTATION_MIN_DURATION_SEC,
        )
        if hover_up is not None:  # plus side: swing over Pinky higher
            arm.move_joints(hover_up, duration=hover_duration)
            arm.move_joints(_BIN_HOVER_JOINTS, duration=duration_for_target_joint_speed(
                hover_up, _BIN_HOVER_JOINTS, min_duration=LIFT_STEP_MIN_DURATION_SEC))
            _held_at_bin_hover = True
            return
        drop_duration = (
            None if _BIN_DROP_JOINTS is None or _slow_load
            else hover_to_drop_blend_duration(_BIN_HOVER_JOINTS, _BIN_DROP_JOINTS)
        )
        if drop_duration is not None:
            # Hover is still reached exactly, and on the way down every joint
            # stays between its hover and drop values (plan() rejects
            # overshoot), like the stop-at-hover descent.
            try:
                joint_trajectory.move_joints_continuous(
                    arm,
                    ((_BIN_HOVER_JOINTS, hover_duration),
                     (_BIN_DROP_JOINTS, drop_duration)),
                    (HOVER_TO_DROP_VIA_SPEED_DPS,),
                )
                print("[운반] 적재함 상공을 멈추지 않고 지나 놓기 자세에 도착했습니다.")
                _held_at_bin_drop = True
                return
            except ValueError as error:
                print(f"[상공 연속 하강 fallback] {error}; 상공에서 멈춥니다.")
        arm.move_joints(_BIN_HOVER_JOINTS, duration=hover_duration)
        _held_at_bin_hover = True
        return

    print("[운반] 중앙 기본 각도를 거치지 않고 접힌 상태로 적재함 방향에 이동합니다.")
    current_rotation_duration = max(
        HELD_BIN_ROTATION_MIN_DURATION_SEC,
        duration_with_safe_speedup(
            prealign_joints,
            _BIN_FOLDED_JOINTS,
            min_duration=HELD_BIN_ROTATION_MIN_DURATION_SEC,
            speedup=HELD_BIN_MOVE_SPEEDUP,
        ),
    )
    arm.move_joints(
        _BIN_FOLDED_JOINTS,
        duration=held_segment_duration_2x(
            prealign_joints,
            _BIN_FOLDED_JOINTS,
            current_duration=current_rotation_duration,
            minimum_duration=HELD_BIN_ROTATION_MIN_DURATION_SEC,
        ),
    )


def deposit_and_prepare_next(
    arm,
    calibration,
    default_gripper_value: float,
    is_last: bool,
) -> None:
    if (
        _BIN_HOVER_JOINTS is None
        or _BIN_DROP_JOINTS is None
        or _BIN_FOLDED_JOINTS is None
    ):
        raise RuntimeError("새 적재함 자세가 준비되지 않았습니다.")

    validate_bin_limits(
        arm,
        ("적재함 상공", _BIN_HOVER_JOINTS),
        ("5mm 상향 놓기", _BIN_DROP_JOINTS),
        ("적재함 방향 접힘", _BIN_FOLDED_JOINTS),
    )

    print("[적재] 새 적재함 상공 자세로 이동합니다.")
    arm.move_joints(_BIN_HOVER_JOINTS, duration=BIN_HOVER_DURATION_SEC)
    time.sleep(BIN_SETTLE_SEC)

    print("[적재] 기존 놓기 위치보다 약 5mm 높은 자세로 하강합니다.")
    arm.move_joints(_BIN_DROP_JOINTS, duration=BIN_DROP_DURATION_SEC)
    time.sleep(BIN_SETTLE_SEC)

    print("[적재] 그리퍼를 열어 주황 호박을 놓습니다.")
    arm.open_gripper(
        duration=scan.grasp.GRIPPER_OPEN_DURATION_SEC,
        stall_guard=True,
        wait=True,
    )
    time.sleep(BIN_SETTLE_SEC)

    print("[적재] 시작 당시 기본 그리퍼 폭으로 복원합니다.")
    arm.gripper(
        default_gripper_value,
        duration=scan.RESTORE_GRIPPER_DURATION_SEC,
        stall_guard=False,
        wait=True,
    )

    print("[적재] 적재함 상공 자세로 복귀합니다.")
    arm.move_joints(_BIN_HOVER_JOINTS, duration=BIN_DROP_DURATION_SEC)
    time.sleep(BIN_SETTLE_SEC)

    print("[다음 목표 준비] 적재함 방향에서 팔을 접습니다.")
    arm.move_joints(_BIN_FOLDED_JOINTS, duration=BIN_FOLD_DURATION_SEC)

    if is_last:
        rotation_deg = float(
            np.degrees(
                calibration["camera_joints"][0] - _BIN_FOLDED_JOINTS[0]
            )
        )
        print("[수확 완료] 마지막 과실이므로 중앙 안전 자세로 복귀합니다.")
        arm.move_joints(
            calibration["camera_joints"],
            duration=scan.multi.movement_duration(rotation_deg),
        )
        time.sleep(scan.base.SETTLE_TIME_SEC)
    else:
        print("[다음 목표 준비] 중앙 자세로 돌아가지 않고 다음 과실로 진행합니다.")


def harvest_one_direct(
    arm,
    calibration,
    cluster: scan.PumpkinCluster,
    default_gripper_value: float,
    harvest_index: int,
    harvest_total: int,
):
    global _current_target, _slow_load
    set_motion_load(arm, "transit")  # nothing held before the grasp
    cycle_timer.reset()
    _current_target = cluster
    before_next_approach(arm, cluster)
    current_joints = np.asarray(arm.joints(), dtype=float)
    bypass_high_delta_guard = bool(
        direct_hover_approach_delta_guard_bypass_enabled()
    )
    try:
        (
            observation,
            target,
            z_correction_angle,
            prealign,
            _prealign_delta,
            joints_stages,
            _deltas,
            prealign_duration,
            high_approach_duration,
        ) = solve_harvest_approach(
            arm,
            calibration,
            cluster,
            current_joints,
            bypass_high_delta_guard=bypass_high_delta_guard,
        )
    except (ValueError, RuntimeError) as error:
        print(f"[수확 건너뜀] {harvest_index}번 IK 실패: {error}")
        return False

    observed_angles = sorted(
        {int(round(item.commanded_offset_deg)) for item in cluster.observations}
    )
    selected_angle = int(round(observation.commanded_offset_deg))

    print(
        f"\n[주황 호박 자동 수확 {harvest_index}/{harvest_total}] "
        f"XY=({target['world_target_xy'][0]:+.4f}, "
        f"{target['world_target_xy'][1]:+.4f}) m / "
        f"집기 z={target['planned_grasp_z']:+.4f} m"
    )
    z_offset_mm = target["angle_grasp_z_offset_m"] * 1000.0
    print(
        f"[각도별 높이 보정] 관측각={observed_angles}, "
        f"XY 선택각={selected_angle:+d}도, "
        f"높이 보정각={z_correction_angle:+d}도, Z={z_offset_mm:+.1f} mm"
    )
    print("집기 전 그리퍼를 최대로 열지 않고 기본 폭을 유지합니다.")

    if bypass_high_delta_guard:
        # Keep a 10 ms safety margin above a profile-limit floor instead of
        # rounding a calculated 3.463... seconds down in the command/log.
        high_approach_duration = (
            np.ceil(high_approach_duration * 100.0) / 100.0
        )
        max_delta_deg = float(
            np.max(np.abs(np.degrees(joints_stages[0] - prealign)))
        )
        print(
            "[직행 접근] 상공 직행 모드이므로 +80mm 접근 변화량 "
            "소프트 제한을 생략합니다."
        )
        print(
            f"[직행 접근] 최대 관절 변화 {max_delta_deg:.1f}도, "
            f"안전 duration {high_approach_duration:.2f}초"
        )

    use_continuous_to_grasp = continuous_approach_to_grasp_enabled()
    if use_continuous_to_grasp:
        try:
            actual_start = checked_vector(
                arm.joints(), 5, "연속 접근 실제 시작 관절"
            )
            approach_plan = plan_continuous_approach_to_grasp(
                arm,
                actual_start,
                prealign,
                joints_stages[0],
                joints_stages[3],
                (
                    prealign_duration,
                    high_approach_duration,
                    sum(FINAL_APPROACH_DURATIONS_SEC),
                ),
            )
            print(
                "[연속 파지 접근] 실제 자세→prealign→+80mm→0mm를 "
                "하나의 검증된 궤적으로 이동합니다. "
                f"기존 {approach_plan['previous_total_duration']:.2f}초 / "
                f"요청 {approach_plan['requested_total_duration']:.2f}초 / "
                f"적용 {approach_plan['actual_total_duration']:.2f}초"
            )
            set_motion_load(arm, "descent")  # this path ends at the grasp
            joint_trajectory.move_joints_continuous(
                arm,
                approach_plan["segments"],
                via_speed_caps_dps=approach_plan["via_speed_caps_dps"],
            )
            next_target_approach_completed()
        except ValueError as error:
            print(
                f"[연속 파지 접근 fallback] {error}; 기존 정지형 "
                "⑫~⑬ 접근을 사용합니다."
            )
            set_motion_load(arm, "transit")
            use_continuous_to_grasp = False

    high_approach_was_commanded = False
    skip_high_approach = bool(
        not use_continuous_to_grasp
        and not continuous_safe_approach_enabled()
        and direct_final_approach_enabled()
        and skip_high_approach_enabled()
    )
    if not use_continuous_to_grasp and continuous_safe_approach_enabled():
        try:
            joint_trajectory.move_joints_continuous(
                arm,
                (
                    (prealign, prealign_duration),
                    (joints_stages[0], high_approach_duration),
                ),
                via_speed_caps_dps=(0.0,),
            )
            next_target_approach_completed()
            print("[연속 접근] prealign과 +80mm waypoint 검증 경로를 완료했습니다.")
            high_approach_was_commanded = True
        except ValueError as error:
            print(f"[연속 접근 fallback] {error}; 기존 정지형 접근을 사용합니다.")
            arm.move_joints(prealign, duration=prealign_duration)
            next_target_approach_completed()
            arm.move_joints(
                joints_stages[0],
                duration=high_approach_duration,
            )
            high_approach_was_commanded = True
    elif not use_continuous_to_grasp:
        # Skipping the rotation stop needs the +80 mm move to do the rotation.
        if skip_high_approach or not skip_prealign_rotation_enabled(prealign):
            move_to_prealign(arm, prealign, prealign_duration)
        next_target_approach_completed()
        if not skip_high_approach:
            move_to_high_approach(arm, joints_stages[0], high_approach_duration)
            high_approach_was_commanded = True
    use_staged_final_approach = not use_continuous_to_grasp
    cycle_timer.lap(f"{harvest_index}번 회전·상공 이동")
    if high_approach_was_commanded:
        fast_descent_to_plus30(arm, joints_stages)
    # The descent to grasp keeps the default speed and servo profile.
    set_motion_load(arm, "descent")
    if use_staged_final_approach and direct_final_approach_enabled():
        try:
            # Read feedback after the actual direct-descent start pose. The
            # planned prealign or pre-approach pose must never seed this time.
            direct_start = checked_vector(
                arm.joints(), 5, "직행 하강 시작 관절"
            )
            direct_target = checked_vector(
                joints_stages[3], 5, "최종 파지 관절"
            )
            direct_target = arm.check_limits(direct_target, direct_start)
            direct_duration = direct_final_approach_duration(
                direct_start, direct_target
            )
            # Validate the same rest-to-rest quintic used by move_joints before
            # sending the direct command.  Intermediate IK stages were already
            # calculated and checked by solve_harvest_approach().
            joint_trajectory.plan(
                direct_start,
                [direct_target],
                [direct_duration],
                [],
                float(getattr(arm, "hz", 100.0)),
            )
            print(
                "[직접 접근] 실제 출발 자세에서 최종 파지 자세로 "
                f"직접 이동합니다. duration={direct_duration:.2f}초"
            )
            arm.move_joints(direct_target, duration=direct_duration)
            use_staged_final_approach = False
        except (AttributeError, TypeError, ValueError, RuntimeError) as error:
            print(
                f"[직접 접근 fallback] {error}; 기존 +30/+10/0mm "
                "단계형 접근을 사용합니다."
            )
            if skip_high_approach and not high_approach_was_commanded:
                arm.move_joints(
                    joints_stages[0],
                    duration=high_approach_duration,
                )
                high_approach_was_commanded = True

    if use_staged_final_approach:
        for index, duration in zip(
            (1, 2, 3),
            FINAL_APPROACH_DURATIONS_SEC,
        ):
            arm.move_joints(
                joints_stages[index],
                duration=duration,
            )

    cycle_timer.lap(f"{harvest_index}번 하강")
    print("[집기] 전류 제한을 사용해 그리퍼를 닫고 계속 쥡니다.")
    with gripper_profile_off(arm):
        scan.force_grasp(arm, GRIPPER_CLOSE_DURATION_SEC)
    cycle_timer.lap(f"{harvest_index}번 집기")
    if scan.grasp_missed(arm):
        # Shut on nothing: open again, rise back to +80 mm (the descent's path
        # reversed, still at its speed) and let the caller look again.
        print(f"[집기 실패] {harvest_index}번: 그리퍼가 완전히 닫혔습니다 "
              "(호박 없음). 열고 +80mm로 올라갑니다.")
        arm.gripper(default_gripper_value,
                    duration=scan.grasp.GRIPPER_OPEN_DURATION_SEC / 4.0,
                    stall_guard=False, wait=True)
        arm.move_joints(
            joints_stages[0],
            duration=duration_for_target_joint_speed(
                np.asarray(arm.joints(), dtype=float), joints_stages[0],
                min_duration=LIFT_STEP_MIN_DURATION_SEC),
        )
        set_motion_load(arm, "empty")
        return scan.GRASP_MISSED
    _slow_load = 0 < SLOW_LOAD_FROM_PUMPKIN <= harvest_index
    plus_side = float(np.asarray(arm.joints(), dtype=float)[0]) > 0.0
    select_bin_side(arm, plus_side)
    # v4: the plus side (over Pinky) carries with a gentler acceleration
    set_motion_load(arm, "held_plus" if plus_side else "held")

    holding = True
    try:
        try:
            move_held_pumpkin_to_bin(arm, prealign, joints_stages)
        except scan.GraspLost as lost:
            # Slipping out after the lift (scan.check_grip_after_lift): put
            # it back down here, rise to +80 mm, missed-grasp retry.
            print(f"[리프트 중 미끄러짐] {harvest_index}번: {lost}. "
                  "내려놓고 +80mm로 올라가 다시 찾습니다.")
            arm.gripper(default_gripper_value,
                        duration=scan.grasp.GRIPPER_OPEN_DURATION_SEC / 4.0,
                        stall_guard=False, wait=True)
            arm.move_joints(
                joints_stages[0],
                duration=duration_for_target_joint_speed(
                    np.asarray(arm.joints(), dtype=float), joints_stages[0],
                    min_duration=LIFT_STEP_MIN_DURATION_SEC),
            )
            set_motion_load(arm, "empty")
            return scan.GRASP_MISSED
        cycle_timer.lap(f"{harvest_index}번 들어올림·운반")
        deposit_and_prepare_next(
            arm,
            calibration,
            default_gripper_value,
            is_last=(harvest_index == harvest_total),
        )
        holding = False
    except Exception:
        if holding:
            print("\n[중요] 오류 시점에 그리퍼가 호박을 잡고 있을 수 있습니다.")
            print("자동으로 그리퍼를 열거나 정리 자세로 이동하지 않습니다.")
            print("호박과 로봇팔을 직접 받친 뒤 상태를 확인하세요.")
        raise

    _harvested.append(cluster)
    print(f"[완료] {harvest_index}번 주황 호박을 새 적재함에 넣었습니다.")
    return True


def main() -> None:
    global _BIN_HOVER_JOINTS, _BIN_DROP_JOINTS, _BIN_FOLDED_JOINTS

    (
        _BIN_HOVER_JOINTS,
        _BIN_DROP_JOINTS,
        adjusted_drop_m,
    ) = load_adjusted_bin_poses()

    # A folded transport posture at the bin's joint1 angle.  The remaining
    # joints are filled after the normal calibration is loaded inside scan.main;
    # use the saved camera calibration here through the same loader.
    calibration = scan.base.load_calibrations()
    _BIN_FOLDED_JOINTS = np.asarray(
        calibration["camera_joints"], dtype=float
    ).copy()
    _BIN_FOLDED_JOINTS[0] = _BIN_HOVER_JOINTS[0]

    print("새 적재함 자세를 불러왔습니다:", BIN_POSE_PATH)
    print("적재함 상공 [deg]:", np.round(np.degrees(_BIN_HOVER_JOINTS), 1))
    print("5mm 상향 놓기 [deg]:", np.round(np.degrees(_BIN_DROP_JOINTS), 1))
    print(f"조정된 예상 하강량: {adjusted_drop_m * 1000:.1f} mm")
    print("과실 사이에는 중앙 기본 각도를 거치지 않는 접힘 운반 경로를 사용합니다.")

    scan.require_start = require_full_auto_start
    scan.add_global_track = add_global_track_one_to_one
    scan.print_summary = print_summary_with_requested_names
    scan.harvest_one = harvest_one_direct
    scan.AUTO_COUNTDOWN_SEC = 0
    scan.main()


if __name__ == "__main__":
    main()
