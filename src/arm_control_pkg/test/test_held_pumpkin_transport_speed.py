"""Held-pumpkin lift/transport/bin timing tests without hardware."""

import math

import numpy as np
import pytest

from arm_control_pkg.pumpkin_harvest import (
    pumpkin_full_auto_orange_harvest_to_bin_v2 as transport,
)
from arm_control_pkg.pumpkin_harvest import (
    pumpkin_full_auto_orange_harvest_to_bin_v4 as speed,
)

SPEED = 21.9
SERVO_PROFILE_VELOCITY_DPS = 30 * 0.229 * 6.0  # 41.2 deg/s
SERVO_PROFILE_ACCEL_DPS2 = 215.0
HZ = 100.0

@pytest.fixture(autouse=True)
def fixed_settle_sleeps(monkeypatch):
    """Sequence tests expect the fixed settle sleeps; the feedback settle
    (on in competition) has its own tests in test_harvest_optimizations."""
    monkeypatch.setattr(speed, "ENABLE_ADAPTIVE_ARM_SETTLE", False)
    monkeypatch.setattr(speed, "ENABLE_ADAPTIVE_SCAN_SETTLE", False)



@pytest.fixture(autouse=True)
def no_stream_sleep(monkeypatch):
    speed.reset_direct_hover_state()
    monkeypatch.setattr(
        transport.joint_trajectory, "stream",
        lambda path, write, _hz: [write(point) for point in path] and 0)
    yield
    speed.reset_direct_hover_state()


class RecordingArm:
    hz = HZ

    def __init__(self, start=None):
        self.moves = []
        self.events = []
        self.streamed = []
        self.grippers = []
        self.gripper_calls = []
        self.parks = []
        self.kin = None
        self.start = start

    def joints(self):
        return self.start

    def check_limits(self, q, _current=None):
        return np.asarray(q, dtype=float)

    def _write(self, q):
        self.streamed.append(np.asarray(q, dtype=float))

    def move_joints(self, joints, duration):
        self.moves.append((np.asarray(joints, dtype=float), float(duration)))
        self.events.append("move")

    def open_gripper(self, **_kwargs):
        self.events.append("open")

    def gripper(self, value, duration, **_kwargs):
        self.grippers.append((value, duration))
        self.gripper_calls.append((value, duration, _kwargs))
        self.events.append(
            "release_gripper"
            if _kwargs.get("stall_guard")
            else "restore_gripper"
        )

    def park(self, duration):
        self.parks.append(duration)


class FeedbackArm(RecordingArm):
    def move_joints(self, joints, duration):
        super().move_joints(joints, duration)
        self.start = np.asarray(joints, dtype=float).copy()


def deg_joints(*values):
    return np.radians(np.asarray(values, dtype=float))


def peak_dps(start, target, duration):
    delta = np.max(np.abs(np.degrees(np.asarray(target) - np.asarray(start))))
    return delta / duration * 1.875


def test_common_target_speed_stays_under_servo_limit():
    assert transport.TARGET_AVERAGE_JOINT_SPEED_DPS == pytest.approx(SPEED)
    assert SPEED * 1.875 == pytest.approx(41.0625)
    assert SPEED * 1.875 <= SERVO_PROFILE_VELOCITY_DPS
    # Largest joint decides; the floor wins for short moves.
    start = deg_joints(0, 0, 0, 0, 0)
    assert transport.duration_for_target_joint_speed(
        start, deg_joints(10, -43.8, 5, 0, 0), min_duration=1.0
    ) == pytest.approx(2.0)
    assert transport.duration_for_target_joint_speed(
        start, deg_joints(1, 0, 0, 0, 0), min_duration=1.0
    ) == pytest.approx(1.0)


def streamed_speed_dps(points, k):
    return np.degrees(points[k + 1] - points[k - 1]) * HZ / 2.0


def test_lift_and_bin_transport_keep_staged_waypoints_and_safe_2x(monkeypatch):
    # Signed joint changes from the real IK at azimuth -130 deg.
    grasp = deg_joints(-126.4, 10, 20, 30, 0)
    plus10 = grasp + deg_joints(0, -3.4, -0.6, 4.0, 0)
    plus30 = plus10 + deg_joints(0, -5.8, -2.1, 7.9, 0)
    plus80 = plus30 + deg_joints(0, -8.5, -10.5, 19.0, 0)
    stages = [plus80, plus30, plus10, grasp]
    prealign = plus80 + deg_joints(0, -26.0, -4.4, -2.8, -14.4)
    folded = prealign.copy()
    folded[0] = np.radians(-23.55)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    arm = RecordingArm(grasp)

    transport.move_held_pumpkin_to_bin(arm, prealign, stages)

    assert len(arm.moves) == 5
    expected_targets = [plus10, plus30, plus80, prealign, folded]
    for (target, _duration), expected in zip(arm.moves, expected_targets):
        np.testing.assert_array_equal(target, expected)

    starts = [grasp, plus10, plus30, plus80, prealign]
    minimums = [0.5, 0.5, 0.8, 1.0, 1.0]
    for start, (target, duration), minimum in zip(
        starts, arm.moves, minimums
    ):
        assert duration >= minimum
        delta = np.max(np.abs(np.degrees(target - start)))
        assert delta / duration * 1.875 <= SERVO_PROFILE_VELOCITY_DPS
        assert (
            delta / duration**2 * transport.QUINTIC_PEAK_ACCELERATION_FACTOR
            <= SERVO_PROFILE_ACCEL_DPS2
        )

    # Short lift segments retain their established stability floor; larger
    # moves are limited by the servo-safe quintic time rather than forced 2x.
    assert [duration for _target, duration in arm.moves[:2]] == pytest.approx(
        [0.50, 0.50]
    )
    assert arm.moves[2][1] == pytest.approx(
        19.0 * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS
    )
    assert arm.moves[4][1] == pytest.approx(
        102.85 * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS
    )


def test_direct_lift_skips_intermediate_commands_and_stops_at_escape(
    monkeypatch,
):
    grasp = deg_joints(-126.4, 10, 20, 30, 0)
    plus10 = grasp + deg_joints(0, -3.4, -0.6, 4.0, 0)
    plus30 = plus10 + deg_joints(0, -5.8, -2.1, 7.9, 0)
    plus80 = plus30 + deg_joints(0, -8.5, -10.5, 19.0, 0)
    stages = [plus80, plus30, plus10, grasp]
    prealign = plus80 + deg_joints(0, -26.0, -4.4, -2.8, -14.4)
    folded = prealign.copy()
    folded[0] = np.radians(-23.55)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    monkeypatch.setattr(
        transport, "direct_lift_to_escape_enabled", lambda: True
    )
    arm = RecordingArm(grasp)

    expected_plan = transport.plan_direct_lift_to_escape(
        arm, grasp, stages, prealign
    )
    transport.move_held_pumpkin_to_bin(arm, prealign, stages)

    assert len(arm.moves) == 1
    np.testing.assert_array_equal(arm.moves[0][0], folded)
    assert arm.streamed
    np.testing.assert_allclose(arm.streamed[-1], prealign)
    via40 = expected_plan["segments"][0][0]
    expected_via40 = plus30 + 0.2 * (plus80 - plus30)
    np.testing.assert_allclose(via40, expected_via40)
    assert not any(np.array_equal(point, plus80) for point in arm.streamed)


def test_direct_lift_plan_failure_restores_all_staged_waypoints(monkeypatch):
    grasp = deg_joints(-126.4, 10, 20, 30, 0)
    plus10 = grasp + deg_joints(0, -3.4, -0.6, 4.0, 0)
    plus30 = plus10 + deg_joints(0, -5.8, -2.1, 7.9, 0)
    plus80 = plus30 + deg_joints(0, -8.5, -10.5, 19.0, 0)
    stages = [plus80, plus30, plus10, grasp]
    prealign = plus80.copy()
    folded = prealign.copy()
    folded[0] = np.radians(-23.55)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    monkeypatch.setattr(
        transport, "direct_lift_to_escape_enabled", lambda: True
    )
    monkeypatch.setattr(
        transport,
        "plan_direct_lift_to_escape",
        lambda *_args, **_kwargs: (_ for _ in ()).throw(
            ValueError("직접 리프트 검증 실패")
        ),
    )
    arm = RecordingArm(grasp)

    transport.move_held_pumpkin_to_bin(arm, prealign, stages)

    for (target, _duration), expected in zip(
        arm.moves[:3], (plus10, plus30, plus80)
    ):
        np.testing.assert_array_equal(target, expected)


def test_held_floors():
    assert transport.HELD_MOVE_SPEEDUP == pytest.approx(2.0)
    assert transport.LIFT_STEP_MIN_DURATION_SEC == pytest.approx(0.8)
    assert transport.LIFT_EARLY_SPEEDUP == pytest.approx(1.7)
    assert transport.LIFT_EARLY_MIN_DURATION_SEC == pytest.approx(0.5)
    assert transport.HELD_BIN_MOVE_SPEEDUP == pytest.approx(2.0)
    assert transport.HELD_FOLD_MIN_DURATION_SEC == pytest.approx(1.0)
    assert transport.HELD_BIN_ROTATION_MIN_DURATION_SEC == pytest.approx(1.0)
    assert speed.BIN_HOVER_MIN_DURATION_SEC == pytest.approx(1.0)
    assert speed.BIN_DESCENT_MIN_DURATION_SEC == pytest.approx(1.0)
    assert speed.OPEN_GRIPPER_RISE_MIN_DURATION_SEC == pytest.approx(1.9)


def test_early_lift_uses_longer_duration_for_large_joint_change():
    start = deg_joints(0, 0, 0, 0, 0)
    target = deg_joints(0, 20, 0, 0, 0)

    duration = transport.early_lift_duration(start, target)

    assert duration > transport.LIFT_EARLY_MIN_DURATION_SEC
    assert peak_dps(start, target, duration) <= SERVO_PROFILE_VELOCITY_DPS
    peak_acceleration = (
        20.0 / duration**2 * transport.QUINTIC_PEAK_ACCELERATION_FACTOR
    )
    assert peak_acceleration <= SERVO_PROFILE_ACCEL_DPS2


def test_bin_rotation_is_independent_of_safe_approach_rotation(monkeypatch):
    monkeypatch.setattr(transport, "SAFE_APPROACH_PREALIGN_MIN_DURATION_SEC", 9.0)
    monkeypatch.setattr(
        transport.scan.multi, "movement_duration", lambda _delta: 99.0)
    stages = [deg_joints(0, 0, 0, 0, 0)] * 4
    arm = RecordingArm(stages[0])
    folded = deg_joints(10, 0, 0, 0, 0)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)

    transport.move_held_pumpkin_to_bin(arm, stages[0], stages)

    assert arm.moves[-1][1] == pytest.approx(1.0)


def test_deposit_with_taught_bin_poses(monkeypatch):
    assert speed.BIN_RELEASE_GRIPPER_SPEEDUP == pytest.approx(15.84)
    assert speed.BIN_RELEASE_GRIPPER_DURATION_SEC == pytest.approx(3.0 / 15.84)
    assert speed.BIN_GRIPPER_RESTORE_EXTRA_SPEEDUP == pytest.approx(2.0)
    monkeypatch.setattr(speed, "DIRECT_NEXT_TARGET_FROM_BIN_HOVER", False)
    monkeypatch.setattr(transport, "DROP_RAISE_M", 0.0)
    hover, drop, _drop_m = transport.load_adjusted_bin_poses()
    camera = transport.scan.base.load_calibrations()["camera_joints"]
    folded = np.asarray(camera, dtype=float).copy()
    folded[0] = hover[0]
    monkeypatch.setattr(transport, "_BIN_HOVER_JOINTS", hover)
    monkeypatch.setattr(transport, "_BIN_DROP_JOINTS", drop)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    sleeps = []
    arm = RecordingArm()
    monkeypatch.setattr(
        speed.time,
        "sleep",
        lambda seconds: (
            sleeps.append(seconds),
            arm.events.append(("sleep", seconds)),
        ),
    )

    default_gripper_value = 0.37
    speed.deposit_open_then_rise(
        arm, {"camera_joints": camera}, default_gripper_value, False)
    assert arm.grippers == [
        (default_gripper_value, speed.BIN_RELEASE_GRIPPER_DURATION_SEC),
        (default_gripper_value, 0.9375),
    ]
    assert arm.gripper_calls[0] == (
        default_gripper_value,
        speed.BIN_RELEASE_GRIPPER_DURATION_SEC,
        {"stall_guard": True, "wait": False},  # opens while the arm rises
    )
    assert arm.gripper_calls[1][2] == {
        "stall_guard": False,
        "wait": True,
    }

    hover_s, descent_s, rise_s, fold_s = [d for _j, d in arm.moves]
    # ⑯c is already velocity-limited, so 1.3x is capped near 4.14 s.
    assert hover_s == pytest.approx(
        np.max(np.abs(np.degrees(hover - folded)))
        * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS)
    assert descent_s == pytest.approx(1.95, abs=0.01)  # ⑰ j2 42.63 deg, above the 1.0 s floor
    assert rise_s == pytest.approx(1.95, abs=0.01)  # ⑲ j2 42.63 deg
    # Requested 3.0 s would exceed 41.2 deg/s; use the safe velocity floor.
    assert fold_s == pytest.approx(
        np.max(np.abs(np.degrees(folded - hover)))
        * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS)
    for start, (target, duration) in zip(
        (folded, hover, drop), arm.moves[:3]
    ):
        assert peak_dps(start, target, duration) <= (
            transport.SERVO_PROFILE_VELOCITY_DPS + 1e-9)
    # No pause at bin hover (e76218b) or at the drop pose (release at once);
    # no fruit-release wait (the arm rises while the gripper opens), the rise
    # keeps its 0.3 s settle.
    assert sleeps == pytest.approx([0.0, 0.3])
    assert arm.events == [
        "move",
        "move",
        "release_gripper", ("sleep", 0.0),
        "move", ("sleep", 0.3),
        "restore_gripper", "move",
    ]


def test_direct_next_target_returns_at_bin_hover(monkeypatch):
    monkeypatch.setattr(speed, "DIRECT_NEXT_TARGET_FROM_BIN_HOVER", True)
    monkeypatch.setattr(transport, "DROP_RAISE_M", 0.0)
    hover, drop, _drop_m = transport.load_adjusted_bin_poses()
    camera = transport.scan.base.load_calibrations()["camera_joints"]
    folded = np.asarray(camera, dtype=float).copy()
    folded[0] = hover[0]
    monkeypatch.setattr(transport, "_BIN_HOVER_JOINTS", hover)
    monkeypatch.setattr(transport, "_BIN_DROP_JOINTS", drop)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    sleeps = []
    monkeypatch.setattr(speed.time, "sleep", sleeps.append)
    arm = RecordingArm(hover)

    speed.deposit_open_then_rise(
        arm, {"camera_joints": camera}, 0.37, False)

    assert len(arm.gripper_calls) == 1
    assert arm.gripper_calls[0][0] == pytest.approx(0.37)
    assert len(arm.moves) == 3
    np.testing.assert_array_equal(arm.moves[-1][0], hover)
    assert all(not np.array_equal(target, folded) for target, _d in arm.moves)
    assert sleeps == pytest.approx([0.0])  # release wait; no settle: next pumpkin
    assert speed._direct_hover_pending


def test_direct_hover_cleanup_folds_from_actual_pose(monkeypatch):
    hover, folded, _camera = install_taught_bin(monkeypatch)
    arm = RecordingArm(hover)
    speed._direct_hover_pending = True

    recovered = speed.recover_direct_hover_for_cleanup(arm)

    assert recovered
    np.testing.assert_array_equal(arm.moves[-1][0], folded)
    assert not speed._direct_hover_pending


def test_cleanup_without_direct_hover_is_a_noop():
    arm = RecordingArm(deg_joints(0, 0, 0, 0, 0))

    recovered = speed.recover_direct_hover_for_cleanup(arm)

    assert not recovered
    assert arm.moves == []


def install_taught_bin(monkeypatch):
    monkeypatch.setattr(transport, "DROP_RAISE_M", 0.0)
    hover, drop, _drop_m = transport.load_adjusted_bin_poses()
    camera = np.asarray(
        transport.scan.base.load_calibrations()["camera_joints"], dtype=float)
    folded = camera.copy()
    folded[0] = hover[0]
    monkeypatch.setattr(transport, "_BIN_HOVER_JOINTS", hover)
    monkeypatch.setattr(transport, "_BIN_DROP_JOINTS", drop)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    monkeypatch.setattr(speed.time, "sleep", lambda _s: None)
    return hover, folded, camera


@pytest.mark.parametrize("direct_mode", [True, False])
def test_last_pumpkin_cleanup_uses_safe_dedicated_sequence(
    monkeypatch, direct_mode,
):
    monkeypatch.setattr(speed, "DIRECT_LAST_HOVER_TO_PARK", False)
    monkeypatch.setattr(
        speed, "DIRECT_NEXT_TARGET_FROM_BIN_HOVER", direct_mode)
    hover, folded, camera = install_taught_bin(monkeypatch)
    monkeypatch.setattr(speed, "departure_signal_gate", lambda: None)
    sleeps = []
    monkeypatch.setattr(speed.time, "sleep", sleeps.append)
    arm = RecordingArm()

    default_gripper_value = 0.37
    speed.deposit_open_then_rise(
        arm, {"camera_joints": camera}, default_gripper_value, True)

    assert speed.LAST_PUMPKIN_GRIPPER_RESTORE_DURATION_SEC == pytest.approx(1.5)
    assert speed.LAST_PUMPKIN_FOLD_MIN_DURATION_SEC == pytest.approx(1.5)
    assert speed.LAST_PUMPKIN_CENTER_RETURN_DURATION_SEC == pytest.approx(1.7)
    assert speed.LAST_PUMPKIN_CENTER_SETTLE_SEC == pytest.approx(0.5)
    assert speed.LAST_PUMPKIN_CLEANUP_SPEEDUP == pytest.approx(3.0)
    assert arm.grippers == [
        (default_gripper_value, speed.BIN_RELEASE_GRIPPER_DURATION_SEC),
        (default_gripper_value, 0.25),
    ]
    assert arm.gripper_calls[0][2] == {
        "stall_guard": True,
        "wait": False,
    }
    (fold_joints, fold_s), (center_joints, center_s) = arm.moves[-2:]
    np.testing.assert_array_equal(fold_joints, folded)
    np.testing.assert_array_equal(center_joints, camera)
    fold_delta = np.max(np.abs(np.degrees(folded - hover)))
    center_delta = np.max(np.abs(np.degrees(camera - folded)))
    assert fold_s == pytest.approx(
        fold_delta * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS
    )
    assert center_s == pytest.approx(
        center_delta * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS
    )
    assert sleeps[-1] == pytest.approx(0.5)
    assert arm.events.index("restore_gripper") < len(arm.events) - 2
    assert peak_dps(hover, folded, 2.3) > SERVO_PROFILE_VELOCITY_DPS
    assert peak_dps(hover, folded, fold_s) <= SERVO_PROFILE_VELOCITY_DPS
    assert 5.7735 * fold_delta / fold_s**2 <= SERVO_PROFILE_ACCEL_DPS2
    assert peak_dps(folded, camera, center_s) <= SERVO_PROFILE_VELOCITY_DPS
    assert 5.7735 * center_delta / center_s**2 <= SERVO_PROFILE_ACCEL_DPS2


def test_park_keeps_omx_park_and_times_only_the_fold(monkeypatch):
    monkeypatch.setattr(speed, "FINAL_PARK_LOAD", None)  # the slow park's timing
    camera = np.radians([-3.6, -51.94, 31.55, 70.22, -12.39])
    arm = RecordingArm(camera)
    speed._last_pumpkin_cleanup_completed = True

    speed.park_at_target_speed(arm)

    folded = speed.scan.omx_robot.FOLDED
    delta = np.max(np.abs(np.degrees(folded - camera)))  # j3 61.45 deg
    assert speed.PARK_MIN_DURATION_SEC == pytest.approx(1.5)
    assert arm.parks == [pytest.approx(
        delta * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS
    )]
    assert arm.parks[0] == pytest.approx(2.797, abs=0.01)
    assert 5.7735 * delta / arm.parks[0] ** 2 <= SERVO_PROFILE_ACCEL_DPS2

    arm = RecordingArm(folded)
    speed._last_pumpkin_cleanup_completed = True
    speed.park_at_target_speed(arm)
    assert arm.parks == [pytest.approx(1.5)]


def test_direct_last_fold_to_park_uses_actual_fold_feedback(monkeypatch):
    hover, folded, camera = install_taught_bin(monkeypatch)
    monkeypatch.setattr(speed, "DIRECT_LAST_HOVER_TO_PARK", False)
    monkeypatch.setattr(speed, "DIRECT_LAST_FOLD_TO_PARK", True)
    monkeypatch.setattr(speed, "departure_signal_gate", lambda: None)
    monkeypatch.setattr(speed, "FINAL_PARK_LOAD", None)  # the slow park's timing
    arm = FeedbackArm(hover)

    speed.deposit_open_then_rise(
        arm, {"camera_joints": camera}, 0.37, True
    )

    np.testing.assert_array_equal(arm.moves[-1][0], folded)
    assert all(not np.array_equal(target, camera) for target, _ in arm.moves)
    assert speed._direct_last_park_pending
    expected = speed.last_cleanup_duration_3x(
        folded,
        speed.scan.omx_robot.FOLDED,
        current_duration=transport.duration_for_target_joint_speed(
            folded,
            speed.scan.omx_robot.FOLDED,
            min_duration=speed.PARK_MIN_DURATION_SEC,
        ),
        minimum_duration=speed.PARK_MIN_DURATION_SEC,
    )
    assert speed._direct_last_park_duration == pytest.approx(expected)

    speed.park_at_target_speed(arm)

    assert arm.parks == [pytest.approx(expected)]
    assert not speed._direct_last_park_pending


@pytest.mark.parametrize("direct_enabled", [False, True])
def test_direct_last_park_disabled_or_invalid_uses_center_fallback(
    monkeypatch, direct_enabled,
):
    hover, folded, camera = install_taught_bin(monkeypatch)
    monkeypatch.setattr(speed, "DIRECT_LAST_HOVER_TO_PARK", False)
    monkeypatch.setattr(speed, "DIRECT_LAST_FOLD_TO_PARK", direct_enabled)
    monkeypatch.setattr(speed, "departure_signal_gate", lambda: None)
    if direct_enabled:
        monkeypatch.setattr(
            speed,
            "plan_direct_last_fold_to_park",
            lambda _arm: (_ for _ in ()).throw(
                ValueError("직접 PARK 검증 실패")
            ),
        )
    arm = FeedbackArm(hover)

    speed.deposit_open_then_rise(
        arm, {"camera_joints": camera}, 0.37, True
    )

    np.testing.assert_array_equal(arm.moves[-2][0], folded)
    np.testing.assert_array_equal(arm.moves[-1][0], camera)
    assert not speed._direct_last_park_pending


def test_non_last_or_error_park_keeps_existing_duration():
    camera = np.radians([-3.6, -51.94, 31.55, 70.22, -12.39])
    arm = RecordingArm(camera)
    speed._last_pumpkin_cleanup_completed = False

    speed.park_at_target_speed(arm)

    assert arm.parks == [pytest.approx(
        transport.duration_for_target_joint_speed(
            camera,
            speed.scan.omx_robot.FOLDED,
            min_duration=speed.PARK_MIN_DURATION_SEC,
        )
    )]


def test_rotate_to_hover_ends_at_hover_in_one_move_within_servo_limits(
        monkeypatch):
    grasp = deg_joints(-126.4, 10, 20, 30, 0)
    plus10 = grasp + deg_joints(0, -3.4, -0.6, 4.0, 0)
    plus30 = plus10 + deg_joints(0, -5.8, -2.1, 7.9, 0)
    plus80 = plus30 + deg_joints(0, -8.5, -10.5, 19.0, 0)
    stages = [plus80, plus30, plus10, grasp]
    prealign = plus80 + deg_joints(0, -26.0, -4.4, -2.8, -14.4)
    folded = prealign.copy()
    folded[0] = np.radians(-23.55)
    hover = folded + deg_joints(0, 40, -30, -20, 0)
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", folded)
    monkeypatch.setattr(transport, "_BIN_HOVER_JOINTS", hover)
    monkeypatch.setattr(transport, "_held_at_bin_hover", False)
    monkeypatch.setattr(transport, "rotate_to_hover_enabled", lambda: True)
    arm = RecordingArm(grasp)

    transport.move_held_pumpkin_to_bin(arm, prealign, stages)

    # No stop at the folded bin pose: the last move goes straight to hover.
    target, duration = arm.moves[-1]
    np.testing.assert_array_equal(target, hover)
    assert not any(np.array_equal(t, folded) for t, _d in arm.moves)
    assert transport._held_at_bin_hover
    delta = np.max(np.abs(np.degrees(hover - prealign)))
    assert delta / duration * 1.875 <= SERVO_PROFILE_VELOCITY_DPS + 1e-9
    assert (delta / duration**2 * transport.QUINTIC_PEAK_ACCELERATION_FACTOR
            <= SERVO_PROFILE_ACCEL_DPS2 + 1e-9)


def test_deposit_skips_hover_move_when_transport_ended_there(monkeypatch):
    hover, folded, _camera = install_taught_bin(monkeypatch)
    monkeypatch.setattr(transport, "_held_at_bin_hover", True)
    monkeypatch.setattr(speed, "DIRECT_NEXT_TARGET_FROM_BIN_HOVER", True)
    monkeypatch.setattr(speed.time, "sleep", lambda _s: None)
    arm = RecordingArm(hover)

    speed.deposit_open_then_rise(
        arm, {"camera_joints": np.zeros(5)}, 0.3, is_last=False)

    # First move is the descent from hover, not a move to hover.
    np.testing.assert_array_equal(arm.moves[0][0], transport._BIN_DROP_JOINTS)
    assert not transport._held_at_bin_hover


def held_transport_to_bin(monkeypatch, gate):
    """Rotate-to-hover from the fruit's fold pose, v4 hooks installed."""
    hover, _folded, _camera = install_taught_bin(monkeypatch)
    drop = transport._BIN_DROP_JOINTS
    prealign = hover + deg_joints(60, -30, 25, 15, 0)
    monkeypatch.setattr(transport, "rotate_to_hover_enabled", lambda: True)
    monkeypatch.setattr(transport, "hover_to_drop_blend_duration",
                        speed.hover_to_drop_blend_duration)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", gate)
    arm = FeedbackArm(prealign)
    monkeypatch.setattr(arm, "start", prealign)
    # direct lift off: only the fold + rotate-to-hover part runs
    monkeypatch.setattr(transport, "direct_lift_to_escape_enabled", lambda: False)
    stages = [prealign] * 4
    transport.move_held_pumpkin_to_bin(arm, prealign, stages)
    return arm, hover, drop


def test_held_transport_passes_hover_in_motion_and_ends_at_drop(monkeypatch):
    arm, hover, drop = held_transport_to_bin(monkeypatch, gate=None)

    assert transport._held_at_bin_drop and not transport._held_at_bin_hover
    assert not any(np.array_equal(t, hover) for t, _d in arm.moves)
    path = np.asarray(arm.streamed)
    np.testing.assert_array_equal(path[-1], drop)
    assert any(np.array_equal(p, hover) for p in path)  # hover reached exactly
    # below hover every joint stays between its hover and drop values
    after_hover = path[next(i for i, p in enumerate(path)
                            if np.array_equal(p, hover)):]
    assert np.all(after_hover >= np.minimum(hover, drop) - 1e-9)
    assert np.all(after_hover <= np.maximum(hover, drop) + 1e-9)

    # The deposit then releases at once: no hover move, no second descent.
    arm.moves.clear()
    arm.start = drop
    speed.deposit_open_then_rise(
        arm, {"camera_joints": np.zeros(5)}, 0.3, is_last=False)
    assert not any(np.array_equal(t, drop) for t, _d in arm.moves)
    assert not transport._held_at_bin_drop


def test_held_transport_stops_at_hover_while_first_harvest_wait_pending(
        monkeypatch):
    arm, hover, _drop = held_transport_to_bin(monkeypatch, gate=lambda: True)

    assert transport._held_at_bin_hover and not transport._held_at_bin_drop
    np.testing.assert_array_equal(arm.moves[-1][0], hover)


def test_direct_lift_runs_extra_1_5x_within_the_profile_floors(monkeypatch):
    grasp = deg_joints(-126.4, 10, 20, 30, 0)
    plus10 = grasp + deg_joints(0, -3.4, -0.6, 4.0, 0)
    plus30 = plus10 + deg_joints(0, -5.8, -2.1, 7.9, 0)
    plus80 = plus30 + deg_joints(0, -8.5, -10.5, 19.0, 0)
    stages = [plus80, plus30, plus10, grasp]
    prealign = plus80 + deg_joints(0, -26.0, -4.4, -2.8, -14.4)
    arm = RecordingArm(grasp)

    def lift_seconds(extra):
        monkeypatch.setattr(transport, "LIFT_EXTRA_SPEEDUP", extra)
        plan = transport.plan_direct_lift_to_escape(arm, grasp, stages, prealign)
        return plan["segments"][0][1]

    before, after = lift_seconds(1.0), lift_seconds(1.5)
    delta = float(np.max(np.abs(np.degrees(
        plus30 + 0.2 * (plus80 - plus30) - grasp))))
    floor = max(delta * 1.875 / transport.SERVO_PROFILE_VELOCITY_DPS,
                math.sqrt(5.7735 * delta / transport.SERVO_PROFILE_ACCELERATION_DPS2))
    # 1.5x faster, unless the servo-profile floor stops it first
    assert after == pytest.approx(max(before / 1.5, floor), abs=0.011)
    assert after < before
    assert transport.LIFT_EXTRA_SPEEDUP == pytest.approx(1.5)


def test_gripper_profile_is_restored_only_after_an_async_move_ends(monkeypatch):
    from omx_f import config as omx_config

    events, busy = [], [True, True, False]

    class Arm:
        def set_profile(self, v, a, joints=None):
            events.append(("profile", v, a))

        def gripper_busy(self):
            events.append("busy?")
            return busy.pop(0)

    monkeypatch.setattr(transport.time, "sleep", lambda _s: None)
    with transport.gripper_profile_off(Arm()):
        events.append("work")
    assert events == [
        ("profile", 0, 0), "work", "busy?", "busy?", "busy?",
        ("profile", omx_config.PROFILE_VELOCITY, omx_config.PROFILE_ACCELERATION),
    ]


def record_profile_moves(monkeypatch, arm):
    def trapezoid(_arm, target, *_a, **_k):
        arm.streamed.append(np.asarray(target, dtype=float))
        arm.start = np.asarray(target, dtype=float)
    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid", trapezoid)
    arm.load = "held"


def test_held_transport_is_profile_trapezoids_through_the_same_waypoints(
        monkeypatch):
    hover, _folded, _camera = install_taught_bin(monkeypatch)
    drop = transport._BIN_DROP_JOINTS
    stages = [deg_joints(0, 10, 0, 0, 0) * k for k in (3, 2, 1, 0)]
    prealign = deg_joints(5, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(transport, "held_transport_to_drop",
                        speed.trapezoid_held_transport)
    arm = RecordingArm(stages[3])
    record_profile_moves(monkeypatch, arm)

    transport.move_held_pumpkin_to_bin(arm, prealign, stages)

    via40 = stages[1] + 0.2 * (stages[0] - stages[1])
    for got, want in zip(arm.streamed, (via40, prealign, hover, drop)):
        np.testing.assert_allclose(got, want)
    assert len(arm.streamed) == 4 and arm.moves == []
    assert transport._held_at_bin_drop

    # first pumpkin: the same trapezoid path, but it stops at hover (the
    # pre-scan waits there; the deposit descends after it)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", lambda: True)
    arm.streamed.clear()
    assert speed.trapezoid_held_transport(arm, prealign, stages)
    np.testing.assert_allclose(arm.streamed[-1], hover)
    assert transport._held_at_bin_hover



class XyzKin:
    """forward(q) = q[:3]: joint values read as tool x, y, z [m]."""

    @staticmethod
    def forward(q):
        return np.asarray(q, dtype=float)[:3]


def field(monkeypatch, *xy, current=None, harvested=()):
    import types
    clusters = [types.SimpleNamespace(x=x, y=y) for x, y in xy]
    monkeypatch.setattr(transport, "_field_clusters", clusters)
    monkeypatch.setattr(transport, "_harvested", [clusters[i] for i in harvested])
    monkeypatch.setattr(transport, "_current_target",
                        None if current is None else clusters[current])


def test_map_aware_fold_skip_checks_the_held_pumpkin_against_the_field(
        monkeypatch):
    arm = RecordingArm()
    arm.kin = XyzKin()
    grasp = np.zeros(5)
    low = np.array([0.0, 0.0, 0.03, 0.0, 0.0])        # +30 mm: below a
    far_low = np.array([0.3, 0.0, 0.03, 0.0, 0.0])    # 20 mm pumpkin + 20 mm
    far_high = np.array([0.3, 0.0, 0.30, 0.0, 0.0])

    field(monkeypatch, (0.15, 0.0))                   # right under the path
    assert not speed.held_path_is_clear(arm, grasp, low, far_low)
    field(monkeypatch, (0.15, 0.06))                  # off to the side (> 55 mm)
    assert speed.held_path_is_clear(arm, grasp, low, far_low)
    # rising: low only near the start, where nothing is
    field(monkeypatch, (0.28, 0.0))
    assert speed.held_path_is_clear(arm, grasp, low, far_high)
    # the pumpkin in hand and those in the bin are not obstacles (nor a
    # re-scan's copy of them within DUPLICATE_DISTANCE_M)
    field(monkeypatch, (0.0, 0.0), (0.15, 0.0), (0.16, 0.01), current=0,
          harvested=(1,))
    assert speed.held_path_is_clear(arm, grasp, low, far_low)
    # no scan map or no kinematics: keep the fold
    field(monkeypatch)
    assert not speed.held_path_is_clear(arm, grasp, low, far_low)
    field(monkeypatch, (0.15, 0.20))
    arm.kin = None
    assert not speed.held_path_is_clear(arm, grasp, low, far_low)


@pytest.mark.parametrize(("joint1_deg", "moves"), [(-80.0, 3), (100.0, 4)])
def test_fold_skip_only_on_the_minus_side(monkeypatch, joint1_deg, moves):
    monkeypatch.setattr(speed, "MINUS_SIDE_SHORTCUTS", True)  # shortcut mode
    install_taught_bin(monkeypatch)
    stages = [deg_joints(joint1_deg, 10 * k, 0, 0, 0) for k in (3, 2, 1, 0)]
    prealign = deg_joints(joint1_deg, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(speed, "held_path_is_clear", lambda *_a: True)
    arm = RecordingArm(stages[3])
    record_profile_moves(monkeypatch, arm)

    assert speed.trapezoid_held_transport(arm, prealign, stages)
    assert len(arm.streamed) == moves  # plus side keeps the fold (Pinky)


def test_approach_height_sets_the_top_stage_and_the_lift_via(monkeypatch):
    monkeypatch.setattr(speed, "APPROACH_HEIGHT_M", 0.050)
    monkeypatch.setattr(transport.scan, "OmxFollower", transport.scan.OmxFollower)
    speed.configure_selective_speed()
    assert transport.scan.grasp.APPROACH_CLEARANCES_M == (0.050, 0.030, 0.010, 0.0)
    # +40 mm lies half way between +30 and +50 (was 0.2 of +30 -> +80)
    assert transport.lift_via_ratio() == pytest.approx(0.5)
    monkeypatch.setattr(speed, "APPROACH_HEIGHT_M", 0.035)  # below the via
    speed.configure_selective_speed()
    assert transport.lift_via_ratio() == pytest.approx(1.0)


def test_final_park_runs_slow_on_its_own_profile():
    events = []

    class Arm(RecordingArm):
        def set_load(self, load):
            events.append(("load", load))

        def park(self, duration):
            events.append(("park", duration))

    arm = Arm(deg_joints(-23.6, -15.4, -21.5, 98.4, 78.5))
    speed.park_at_target_speed(arm)
    assert [e[0] for e in events] == ["load", "park"]
    assert events[0] == ("load", "park")
    assert speed.MOTION_LOADS["park"][0] == 1.0  # planned time, no speedup


def test_final_park_after_the_last_pumpkin_is_a_fast_trapezoid(monkeypatch):
    events = []

    class Arm(RecordingArm):
        def set_load(self, load):
            events.append(("load", load))

        def gripper(self, value, duration=None, stall_guard=True, wait=True):
            events.append(("gripper", value, duration, wait))

        def park(self, duration):
            events.append(("park", duration))

    monkeypatch.setattr(speed, "move_on_profile",
                        lambda arm, q, d, label: events.append(("trapezoid", label)))
    monkeypatch.setattr(speed, "_last_pumpkin_cleanup_completed", True)
    speed.park_at_target_speed(Arm(deg_joints(179.0, -15.4, -21.5, 98.4, 78.5)))
    assert events == [("load", speed.FINAL_PARK_LOAD),
                      ("gripper", speed.scan.omx_robot.GRIPPER_PARK,  # closes
                       speed.FINAL_PARK_GRIPPER_SEC, False),         # during the fold
                      ("trapezoid", "마지막 PARK")]
    assert not speed._last_pumpkin_cleanup_completed  # reset for the next run


# --- plus side: the held pumpkin swings back over Pinky 30 mm higher ---------

@pytest.fixture(autouse=True)
def no_taught_plus_mid(monkeypatch, tmp_path):
    """The field's taught mid pose file must not steer these tests."""
    monkeypatch.setattr(speed, "PLUS_MID_POSE_PATH", tmp_path / "no_plus_mid.json")


def test_raised_pose_lifts_the_tool_straight_up_with_the_same_pitch():
    import json
    import types
    kinematics = pytest.importorskip("omx_f.kinematics")
    kin = kinematics.Kinematics()
    hover = np.asarray(json.loads(transport.BIN_POSE_PATH.read_text())
                       ["hover"]["joints_rad"], dtype=float)
    q = speed.raised_pose(types.SimpleNamespace(kin=kin), hover, 0.015)
    a, b = kin.forward(hover), kin.forward(q)
    assert b[2] - a[2] == pytest.approx(0.015, abs=5e-4)
    assert np.hypot(*(b[:2] - a[:2])) < 1e-3
    assert kin.tool_pitch(q) == pytest.approx(kin.tool_pitch(hover), abs=1e-3)
    assert q[0] == hover[0] and q[4] == hover[4]


def test_raised_hover_30mm_flattens_the_wrist_only_as_needed():
    import json
    import types
    kinematics = pytest.importorskip("omx_f.kinematics")
    kin = kinematics.Kinematics()
    hover = np.asarray(json.loads(transport.BIN_POSE_PATH.read_text())
                       ["hover"]["joints_rad"], dtype=float)
    q = speed.raised_pose(types.SimpleNamespace(kin=kin), hover, 0.030)
    assert q is not None  # same pitch reaches only ~20 mm here
    a, b = kin.forward(hover), kin.forward(q)
    assert b[2] - a[2] == pytest.approx(0.030, abs=5e-4)
    assert np.hypot(*(b[:2] - a[:2])) < 1e-3
    flatter = np.degrees(kin.tool_pitch(hover) - kin.tool_pitch(q))
    assert 0.0 < flatter <= 30.0 + 1e-6
    assert np.max(np.abs(np.degrees(q - hover))) <= speed.RAISE_MAX_JOINT_CHANGE_DEG


@pytest.mark.parametrize("slow", [False, True])
@pytest.mark.parametrize("joint1_deg", [100.0, -80.0])
def test_plus_side_held_return_passes_raised_fold_and_hover(
        monkeypatch, slow, joint1_deg):
    hover, _folded, _camera = install_taught_bin(monkeypatch)
    drop = transport._BIN_DROP_JOINTS
    stages = [deg_joints(joint1_deg, 10 * k, 0, 0, 0) for k in (3, 2, 1, 0)]
    prealign = deg_joints(joint1_deg, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(speed, "held_path_is_clear", lambda *_a: False)
    monkeypatch.setattr(speed, "raised_pose", lambda _arm, q, dz: np.asarray(q) + dz)
    monkeypatch.setattr(transport, "_slow_load", slow)
    arm = RecordingArm(stages[3])
    record_profile_moves(monkeypatch, arm)

    assert speed.trapezoid_held_transport(arm, prealign, stages)
    up = speed.PLUS_SIDE_HELD_RAISE_M
    plus = joint1_deg > 0
    want = [prealign + up, hover + up] if plus else [prealign, hover]
    want = want + ([hover] if slow and plus else [] if slow else [drop])
    for got, expected in zip(arm.streamed[1:], want):
        np.testing.assert_allclose(got, expected)
    assert len(arm.streamed) == 1 + len(want)


@pytest.mark.parametrize("joint1_deg", [100.0, -80.0])
def test_hover_to_drop_runs_at_half_speed_both_sides(monkeypatch, joint1_deg):
    install_taught_bin(monkeypatch)
    stages = [deg_joints(joint1_deg, 10 * k, 0, 0, 0) for k in (3, 2, 1, 0)]
    prealign = deg_joints(joint1_deg, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(speed, "held_path_is_clear", lambda *_a: False)
    monkeypatch.setattr(speed, "raised_pose", lambda _arm, q, dz: np.asarray(q) + dz)
    monkeypatch.setattr(transport, "_slow_load", False)
    loads = []
    monkeypatch.setattr(transport, "set_motion_load", lambda _arm, load: loads.append(load))
    labels = []
    monkeypatch.setattr(speed, "move_on_profile",
                        lambda _arm, _q, _d, label: labels.append((label, list(loads))))
    arm = RecordingArm(stages[3])

    assert speed.trapezoid_held_transport(arm, prealign, stages)
    assert labels[-1][0] == "적재함 놓기"
    assert labels[-1][1][-1] == "held_plus_drop"  # both sides: half speed
    assert labels[0] == ("+40mm 리프트", ["lift"])  # fast straight up
    assert all("held_plus_drop" not in load for _label, load in labels[:-1])
    assert speed.MOTION_LOADS["held_plus_drop"][1:] == (speed.scaled_velocity(132), speed.scaled_accel(40))


def test_plus_side_pumpkins_use_the_shifted_bin_poses(monkeypatch):
    base = (np.full(5, 1.0), np.full(5, 2.0), np.full(5, 3.0))
    monkeypatch.setattr(transport, "_BIN_HOVER_JOINTS", base[0])
    monkeypatch.setattr(transport, "_BIN_DROP_JOINTS", base[1])
    monkeypatch.setattr(transport, "_BIN_SLOW_DROP_JOINTS", base[2])
    calls = []
    monkeypatch.setattr(speed, "shifted_pose",
                        lambda _arm, q, d, **_kw: calls.append(1) or np.asarray(q) + d[1])
    speed.reset_bin_side_poses()
    current = lambda: (transport._BIN_HOVER_JOINTS, transport._BIN_DROP_JOINTS,
                       transport._BIN_SLOW_DROP_JOINTS)

    speed.select_bin_side(None, True)
    dy = speed.PLUS_SIDE_BIN_SHIFT_M[1]
    for got, q in zip(current(), base):
        np.testing.assert_allclose(got, q + dy)
    speed.select_bin_side(None, False)  # minus side: the taught poses again
    assert all(got is q for got, q in zip(current(), base))
    speed.select_bin_side(None, True)
    assert len(calls) == 3  # IK once, cached


def test_plus_side_shift_3cm_reaches_drop_poses_with_a_flatter_wrist():
    import json
    import types
    kinematics = pytest.importorskip("omx_f.kinematics")
    kin = kinematics.Kinematics()
    arm = types.SimpleNamespace(kin=kin)
    data = json.loads(transport.BIN_POSE_PATH.read_text())
    hover = np.asarray(data["hover"]["joints_rad"], dtype=float)
    drop = np.asarray(data["drop"]["joints_rad"], dtype=float)
    drop40 = hover + (drop - hover) * 0.6  # ~40-50 mm above the taught drop
    for q in (hover, drop40):
        shifted = speed.shifted_pose(arm, q, speed.PLUS_SIDE_BIN_SHIFT_M,
                                     pitch_offsets_deg=speed.RAISE_PITCH_OFFSETS_DEG)
        assert shifted is not None
        moved = np.asarray(kin.forward(shifted))[:3] - np.asarray(kin.forward(q))[:3]
        assert np.allclose(moved, speed.PLUS_SIDE_BIN_SHIFT_M, atol=5e-4)


@pytest.mark.parametrize("joint1_deg, load", [(100.0, "held_plus"), (-80.0, "held")])
def test_plus_side_carry_uses_its_own_acceleration(monkeypatch, joint1_deg, load):
    import io
    import sys
    from test_departure_signal_gate import FakeOmx, install_fake_hardware, scan, v5

    events = []
    install_fake_hardware(monkeypatch, events, [(0.10, 0.10)])
    monkeypatch.setattr(sys, "stdin", io.StringIO(""))
    loads = []

    class SideOmx(FakeOmx):
        def joints(self):
            return np.radians([joint1_deg, 0, 0, 0, 0])

        def set_load(self, name):
            loads.append(name)

    monkeypatch.setattr(scan, "OmxFollower", lambda: SideOmx(events))
    v5.run_harvest(require_departure_confirmation=False)
    assert load in loads and ({"held", "held_plus"} - {load}).isdisjoint(loads)
    assert speed.MOTION_LOADS["held_plus"][2] == speed.PLUS_SIDE_HELD_ACCEL == speed.scaled_accel(
        175 * speed.PHASE_ACCEL_SCALE * speed.POST_SCAN_SPEED_SCALE)


def test_plus_side_mid_pose_is_higher_and_between(monkeypatch):
    import json
    import math
    import types
    kinematics = pytest.importorskip("omx_f.kinematics")
    kin = kinematics.Kinematics()
    arm = types.SimpleNamespace(kin=kin)
    hover = np.asarray(json.loads(transport.BIN_POSE_PATH.read_text())
                       ["hover"]["joints_rad"], dtype=float)
    fold = np.radians([100.0, -51.9, 31.6, 70.2, -12.4])  # field camera fold
    mid = speed.plus_side_mid_pose(arm, fold, hover)
    assert mid is not None
    f, m, h = (np.asarray(kin.forward(q))[:3] for q in (fold, mid, hover))
    assert m[2] == pytest.approx(max(f[2], h[2]) + speed.PLUS_SIDE_MID_RAISE_M, abs=5e-4)
    assert math.hypot(*m[:2]) == pytest.approx(min(math.hypot(*f[:2]), math.hypot(*h[:2])), abs=5e-4)
    # tool azimuth vs joint1 differ by the arm's small side offset
    assert abs(np.degrees(mid[0] - 0.5 * (fold[0] + hover[0]))) < 3.0
    # neither leg dips below the lower end pose
    for a, b in ((fold, mid), (mid, hover)):
        low = min(kin.forward(a)[2], kin.forward(b)[2])
        assert min(kin.forward(a + s * (b - a))[2] for s in np.linspace(0, 1, 21)) >= low - 1e-3


def test_plus_side_path_goes_through_the_mid_pose(monkeypatch):
    install_taught_bin(monkeypatch)
    stages = [deg_joints(100.0, 10 * k, 0, 0, 0) for k in (3, 2, 1, 0)]
    prealign = deg_joints(100.0, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(speed, "held_path_is_clear", lambda *_a: False)
    monkeypatch.setattr(speed, "raised_pose", lambda _arm, q, dz: np.asarray(q) + dz)
    monkeypatch.setattr(speed, "plus_side_mid_pose", lambda _arm, f, h: np.full(5, 7.0))
    monkeypatch.setattr(transport, "_slow_load", False)
    labels = []
    monkeypatch.setattr(speed, "move_on_profile", lambda _arm, _q, _d, label: labels.append(label))
    assert speed.trapezoid_held_transport(RecordingArm(stages[3]), prealign, stages)
    assert labels == ["+40mm 리프트", "수확 방향 접힘", "플러스 중간 자세",
                      "적재함 상공 (높임)", "적재함 놓기"]


def test_taught_plus_mid_pose_replaces_the_computed_one(monkeypatch, tmp_path):
    import json
    path = tmp_path / "pumpkin_plus_mid_pose.json"
    monkeypatch.setattr(speed, "PLUS_MID_POSE_PATH", path)
    assert speed.plus_side_mid_pose(object(), np.zeros(5), np.zeros(5)) is None  # no kin
    path.write_text(json.dumps({"joints_rad": [0.1, 0.2, 0.3, 0.4, 0.5]}))
    np.testing.assert_allclose(
        speed.plus_side_mid_pose(object(), np.zeros(5), np.zeros(5)),
        [0.1, 0.2, 0.3, 0.4, 0.5])


@pytest.mark.parametrize("slow", [False, True])
@pytest.mark.parametrize("joint1_deg", [100.0, -80.0])
def test_pauses_at_hover_before_going_down(monkeypatch, slow, joint1_deg):
    install_taught_bin(monkeypatch)
    stages = [deg_joints(joint1_deg, 10 * k, 0, 0, 0) for k in (3, 2, 1, 0)]
    prealign = deg_joints(joint1_deg, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(speed, "held_path_is_clear", lambda *_a: False)
    monkeypatch.setattr(speed, "raised_pose", lambda _arm, q, dz: np.asarray(q) + dz)
    monkeypatch.setattr(speed, "plus_side_mid_pose", lambda *_a: None)
    monkeypatch.setattr(transport, "_slow_load", slow)
    steps = []
    monkeypatch.setattr(speed.time, "sleep", lambda sec: steps.append(("sleep", sec)))
    monkeypatch.setattr(speed, "move_on_profile", lambda _a, _q, _d, label: steps.append(label))
    assert speed.trapezoid_held_transport(RecordingArm(stages[3]), prealign, stages)
    plus = joint1_deg > 0
    pause = ("sleep", speed.PLUS_SIDE_HOVER_PAUSE_SEC if plus
             else speed.MINUS_SIDE_HOVER_PAUSE_SEC)
    hover = "적재함 상공 (높임)" if plus and not slow else "적재함 상공"
    if slow:
        assert steps[-2:] == ["적재함 상공", pause]
    else:
        assert steps[-3:] == [hover, pause, "적재함 놓기"]
    assert steps.count(pause) == 1


def test_first_pumpkin_is_the_rightmost_in_the_plus70_view(monkeypatch):
    import types
    from test_departure_signal_gate import fake_track, scan

    def cluster(x, y, view):
        track = fake_track(x, y)
        track.detections[0].commanded_offset_deg = float(view)
        return scan.PumpkinCluster(x, y, [track.best_detection()])

    left = cluster(0.02, 0.16, 70)    # azimuth ~83 deg: image left
    right = cluster(0.12, 0.13, 70)   # azimuth ~47 deg: image right
    other = cluster(-0.10, 0.15, 130)  # nearest the +130 view, not seen at +70
    arm = types.SimpleNamespace(joints=lambda: np.radians([126.0, 0, 0, 0, 0]))
    assert speed.first_nearest_in_joint1(arm, [left, other, right])[0] is right
    # nothing seen at +70: the old rule (nearest the arm's joint1)
    assert speed.first_nearest_in_joint1(arm, [other, cluster(0.2, -0.1, -60)])[0] is other
    monkeypatch.setattr(speed, "FIRST_TARGET_VIEW_DEG", None)
    assert speed.first_nearest_in_joint1(arm, [left, other, right])[0] is other


# --- empty-arm travel to +60 mm vs the pumpkins still on the field ----------

def _kin_arm():
    import types
    kinematics = pytest.importorskip("omx_f.kinematics")
    kin = kinematics.Kinematics()
    return types.SimpleNamespace(kin=kin)


def _plus60(arm, xy, seed):
    import math
    return np.asarray(arm.kin.inverse((xy[0], xy[1], 0.012 + speed.APPROACH_HEIGHT_M),
                                      seed, pitch=math.radians(83.0), roll=0.0))


def test_path_blocker_flags_a_pumpkin_under_a_low_pass(monkeypatch):
    arm = _kin_arm()
    import json
    hover = np.asarray(json.loads(transport.BIN_POSE_PATH.read_text())
                       ["hover"]["joints_rad"], dtype=float)
    target = _plus60(arm, (0.00, -0.14), hover)
    assert speed.approach_path_blocker(arm, hover, target, [(0.30, 0.30)]) is None
    monkeypatch.setattr(speed, "PATH_OBSTACLE_TOP_ABOVE_GRASP_M", 0.20)  # "tall"
    path_mid = np.asarray(arm.kin.forward(0.5 * (hover + target)))[:2]
    assert speed.approach_path_blocker(arm, hover, target, [tuple(path_mid)]) == tuple(path_mid)
    near = speed.approach_path_closest(arm, hover, target, [tuple(path_mid)])
    assert near[2] < 0.01 and near[3] > 0.0


def test_blocked_travel_goes_via_a_higher_point(monkeypatch):
    import types
    calls = []
    monkeypatch.setattr(speed, "field_obstacles", lambda: [(0.1, 0.1)])
    blocked = {"n": 0}

    def blocker(_arm, _start, target, _obstacles):
        blocked["n"] += 1
        return (0.1, 0.1) if blocked["n"] == 1 else None  # direct blocked, safe clear

    monkeypatch.setattr(speed, "approach_path_blocker", blocker)
    monkeypatch.setattr(speed, "approach_path_closest", lambda *_a: None)
    monkeypatch.setattr(speed, "raised_pose", lambda _arm, q, dz: np.asarray(q) + dz)
    monkeypatch.setattr(speed, "move_on_profile",
                        lambda _arm, q, _d, label: calls.append((label, np.asarray(q))))
    arm = types.SimpleNamespace(joints=lambda: np.zeros(5), kin=object())
    speed.move_to_high_approach(arm, np.ones(5), 1.0)
    assert [c[0] for c in calls] == ["상공 이동 (높게 우회)", "상공 이동"]
    np.testing.assert_allclose(calls[0][1], np.ones(5) + speed.SAFE_TRANSFER_RAISES_M[0])


def test_clear_path_order_puts_unblocked_targets_first(monkeypatch):
    import types
    a, b, c = (types.SimpleNamespace(x=x, y=0.1) for x in (0.1, 0.2, 0.3))
    monkeypatch.setattr(transport, "_BIN_HOVER_JOINTS", np.zeros(5))
    monkeypatch.setattr(transport, "_field_clusters", [a, b, c])
    monkeypatch.setattr(transport, "solve_harvest_approach",
                        lambda _arm, _cal, cl, _s, **_k: (None,) * 5 + ([np.full(5, cl.x)],))
    # b's path is blocked while c is still on the field
    monkeypatch.setattr(speed, "approach_path_blocker",
                        lambda _arm, _s, t, obs: (0.3, 0.1) if t[0] == 0.2 and (0.3, 0.1) in obs else None)
    arm = types.SimpleNamespace(kin=object())
    assert speed.order_clear_paths(arm, None, [a, b, c]) == [a, c, b]



def test_lift_fast_then_back_to_the_carry_load(monkeypatch):
    install_taught_bin(monkeypatch)
    stages = [deg_joints(-80.0, 10 * k, 0, 0, 0) for k in (3, 2, 1, 0)]
    prealign = deg_joints(-80.0, 40, 0, 0, 0)
    monkeypatch.setattr(speed, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(speed, "held_path_is_clear", lambda *_a: False)
    monkeypatch.setattr(transport, "_slow_load", False)
    arm = RecordingArm(stages[3])
    arm.load = "held"
    monkeypatch.setattr(transport, "set_motion_load",
                        lambda a, load: setattr(a, "load", load))
    seen = []
    monkeypatch.setattr(speed, "move_on_profile",
                        lambda a, _q, _d, label: seen.append((label, a.load)))
    assert speed.trapezoid_held_transport(arm, prealign, stages)
    assert seen[0] == ("+40mm 리프트", "lift")
    assert seen[1][1] == "held"  # the carry itself is back on its own load
    assert speed.MOTION_LOADS["descent_fast"][1:] == (
        speed.FAST_DESCENT_VELOCITY, speed.FAST_DESCENT_ACCEL)


def test_fast_descent_goes_to_plus30_on_its_own_load(monkeypatch):
    import types
    loads, moves = [], []
    monkeypatch.setattr(transport, "set_motion_load", lambda _a, load: loads.append(load))
    monkeypatch.setattr(speed, "move_on_profile",
                        lambda _a, q, _d, label: moves.append((label, np.asarray(q))))
    stages = [np.full(5, float(i)) for i in range(4)]
    speed.fast_descent_to_plus30(types.SimpleNamespace(joints=lambda: stages[0]), stages)
    assert loads == ["descent_fast"]
    assert moves[0][0] == "빠른 하강 (+30mm)"
    np.testing.assert_allclose(moves[0][1], stages[1])


def test_out_of_reach_stop_falls_back_to_60mm(monkeypatch):
    calls = []

    def base(_arm, xyz, *_a, **_k):
        calls.append(float(xyz[0][2]))
        if xyz[0][2] > 0.1:
            raise ValueError("도달 불가")
        return "plan"

    monkeypatch.setattr(speed, "_base_plan", base)
    xyz = [np.array([0.25, 0.0, 0.012 + c]) for c in (0.12, 0.03, 0.01, 0.0)]
    assert speed.plan_with_approach_fallback(None, xyz, None, 0.0, 0.0) == "plan"
    assert calls == pytest.approx([0.132, 0.072])



@pytest.mark.parametrize("pending, start_j1, y, folds", [
    (True, -30.0, 0.15, True),    # bin hover (minus) -> plus pumpkin: crosses
    (True, -30.0, -0.15, False),  # same side: direct as before
    (True, 30.0, -0.15, True),    # plus -> minus crosses too
    (False, -30.0, 0.15, False),  # already folded (first / after a fold)
])
def test_empty_arm_crosses_the_front_folded_at_scan_height(
        monkeypatch, pending, start_j1, y, folds):
    import types
    monkeypatch.setattr(speed, "_direct_hover_pending", pending)
    scan_fold = np.radians([-3.6, -51.9, 31.6, 70.2, -12.4])
    monkeypatch.setattr(transport, "_BIN_FOLDED_JOINTS", scan_fold)
    moves = []
    monkeypatch.setattr(speed, "move_on_profile",
                        lambda _a, q, _d, label: moves.append((label, np.asarray(q))))
    start = np.radians([start_j1, -20.0, -20.0, 95.0, 78.0])
    arm = types.SimpleNamespace(joints=lambda: start)
    speed.cross_at_scan_height(arm, types.SimpleNamespace(x=0.1, y=y))
    if folds:
        assert moves[0][0] == "스캔 높이로 접기 (반대편 이동)"
        np.testing.assert_allclose(moves[0][1][1:], scan_fold[1:])  # scan pose
        assert moves[0][1][0] == start[0]          # folds where it is
        assert speed._direct_hover_pending is False  # then plans from the fold
    else:
        assert moves == [] and speed._direct_hover_pending is pending
