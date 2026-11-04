"""Selective competition scan-speed tests."""

import numpy as np
import pytest

from arm_control_pkg.pumpkin_harvest import (
    pumpkin_auto_scan_count_orange_harvest as scan,
)
from arm_control_pkg.pumpkin_harvest import (
    pumpkin_full_auto_orange_harvest_to_bin_v4 as speed,
)


def trapezoid_points(delta_deg, hz=100.0):
    q1 = np.radians([delta_deg, 0.0, 0.0, 0.0, 0.0])
    return list(speed.joint_trajectory.trapezoid_path(
        np.zeros(5), q1, speed.SCAN_TRAPEZOID_SPEED_DPS,
        speed.SCAN_TRAPEZOID_ACCEL_DPS2, hz)), q1


@pytest.mark.parametrize(
    ("delta_deg", "seconds"),
    # 87 deg/s, 450 deg/s^2 (was 58 / 200: 0.81 / 2.36 / 2.71 s)
    [(30, 0.54), (-120, 1.58), (-140, 1.81), (3, 0.17)],
)
def test_scan_view_trapezoid_time_limits_and_exact_end(delta_deg, seconds):
    points, q1 = trapezoid_points(delta_deg)
    path = np.degrees(np.asarray([np.zeros(5)] + points))
    velocity = np.diff(path, axis=0) * 100.0
    acceleration = np.diff(velocity, axis=0) * 100.0

    assert len(points) / 100.0 == pytest.approx(seconds, abs=0.011)
    np.testing.assert_array_equal(points[-1], q1)
    assert np.max(np.abs(velocity)) <= speed.SCAN_TRAPEZOID_SPEED_DPS + 1e-6
    # discrete 100 Hz differencing smears the ramp corners by one sample
    assert np.max(np.abs(acceleration)) <= speed.SCAN_TRAPEZOID_ACCEL_DPS2 * 1.01
    assert np.all(np.diff(path[:, 0]) * np.sign(delta_deg) >= -1e-9)  # monotonic


def test_scan_trapezoid_stays_inside_servo_profile():
    # joint1 profile raised for the move; the move itself stays under it
    assert speed.SCAN_TRAPEZOID_SPEED_DPS == pytest.approx(58.0 * 1.5)
    assert speed.SCAN_CROSSING_SPEED_DPS == pytest.approx(58.0 * 2.0)
    assert speed.SCAN_TRAPEZOID_ACCEL_DPS2 == pytest.approx(200.0 * 1.5 ** 2)
    # never past the empty phase's acceleration (below the 25 that tripped)
    assert speed.SCAN_TRAPEZOID_ACCEL_DPS2 <= (
        speed.SCAN_PROFILE_HEADROOM * speed.MOTION_LOADS["empty"][2]
        * speed.PROFILE_ACCEL_UNIT_DPS2)
    with pytest.raises(ValueError):  # default profile still caps everything else
        speed.joint_trajectory.move_joints_trapezoid(
            object(), np.zeros(5), 50.0, 200.0)


class ProfileArm:
    def __init__(self, joints_deg, load=None):
        self.q = np.radians(joints_deg)
        self.events = []
        self.load = load

    def joints(self):
        return self.q

    def set_profile(self, velocity, acceleration, joints=None):
        self.events.append(("profile", velocity, acceleration, joints))


CAMERA = [-51.9, 31.6, 70.2, -12.4]


def record_trapezoid(monkeypatch, arm):
    def trapezoid(*args, **kwargs):
        arm.events.append(("move", round(args[2], 1), round(args[3]),
                           round(kwargs["max_speed_dps"], 1)))

    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid", trapezoid)


@pytest.mark.parametrize(("commanded", "delta", "joint1_speed", "velocity"), [
    (-110.0, 30.0, 87.0, 67),   # normal step: 87 deg/s -> Profile 67
    (70.0, 120.0, 116.0, 89),   # -50 -> +70 crossing: 116 deg/s -> Profile 89
    (100.0, 30.0, 87.0, 67),
])
def test_scan_views_raise_joint1_for_the_move_then_restore(
        monkeypatch, commanded, delta, joint1_speed, velocity):
    monkeypatch.setattr(scan, "move_to_scan_view", scan.move_to_scan_view)
    monkeypatch.setattr(scan, "OmxFollower", scan.OmxFollower)  # restore after
    speed.configure_selective_speed()
    start = commanded - delta
    arm = ProfileArm([start] + CAMERA, load="empty")  # 46 / 23
    record_trapezoid(monkeypatch, arm)
    scan.move_to_scan_view(arm, np.radians([commanded] + CAMERA), commanded, delta)
    assert arm.events == [
        ("profile", velocity, 23, "joint1"),
        ("move", joint1_speed, 450, joint1_speed),
        ("profile", 46, 23, "joint1"),
    ]


def test_scan_crossing_is_only_the_negative_to_positive_move():
    assert speed.is_scan_crossing(70.0, 120.0)
    assert not speed.is_scan_crossing(100.0, 30.0)
    assert not speed.is_scan_crossing(-140.0, -140.0)  # first view
    assert not speed.is_scan_crossing(None, None)


def test_scan_profile_is_restored_when_the_move_fails(monkeypatch):
    arm = ProfileArm([0.0] * 5, load="empty")

    def broken(*_args, **_kwargs):
        raise RuntimeError("bus error")

    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid", broken)
    with pytest.raises(RuntimeError):
        speed.move_to_scan_view(arm, np.radians([30.0, 0, 0, 0, 0]), 30.0, 30.0)
    assert arm.events[-1] == ("profile", 46, 23, "joint1")


@pytest.mark.parametrize("start", ["READY", "FOLDED"])
def test_first_view_keeps_other_joints_under_the_load_profile(start):
    view = np.radians([-143.6] + CAMERA)  # calibrated -140 view
    other = 0.95 * 46 * 1.374  # empty phase, every joint but joint1
    lead_speed, _accel, joint1_speed, _a1 = speed.scan_move_plan(
        getattr(scan.omx_robot, start), view, 87.0, other, 1000.0)
    assert joint1_speed == pytest.approx(87.0) == lead_speed
    changes = np.abs(np.degrees(view - np.asarray(getattr(scan.omx_robot, start))))
    assert np.max(changes[1:]) * 87.0 / changes[0] <= other  # joint4 42 / joint3 37


def test_move_led_by_another_joint_slows_to_its_profile(monkeypatch):
    arm = ProfileArm([0.0] * 5)  # driver default 30 / 10 (descent)
    record_trapezoid(monkeypatch, arm)
    speed.move_to_scan_view(arm, np.radians([10.0, 0, 0, 40.0, 0]), 10.0, 10.0)
    other = 0.95 * 30 * 1.374
    # joint4 leads at the default profile; joint1 follows at 1/4 of it, so
    # its profile is never raised
    assert arm.events == [("move", round(other, 1), round(0.95 * 10 * 21.46),
                           round(other, 1))]


def test_speed_configuration_separates_scan_from_other_rotations(monkeypatch):
    monkeypatch.setattr(scan.base, "CAMERA_MOVE_DURATION_SEC", 6.0)
    monkeypatch.setattr(scan.grasp, "HIGH_MOVE_DURATION_SEC", 12.0)
    monkeypatch.setattr(scan.grasp, "LOWER_MOVE_DURATION_SEC", 8.0)
    monkeypatch.setattr(scan.grasp, "LIFT_STEP_DURATION_SEC", 4.0)
    monkeypatch.setattr(scan.grasp, "RETURN_DURATION_SEC", 12.0)
    monkeypatch.setattr(scan.multi, "movement_duration", lambda _delta: 999.0)
    monkeypatch.setattr(scan, "scan_movement_duration", lambda _delta: 999.0)
    monkeypatch.setattr(scan, "park_arm", scan.park_arm)
    # configure installs these too: restore them for later tests' fake arms
    monkeypatch.setattr(scan, "move_to_scan_view", scan.move_to_scan_view)
    monkeypatch.setattr(scan, "OmxFollower", scan.OmxFollower)

    speed.configure_selective_speed()

    assert scan.base.CAMERA_MOVE_DURATION_SEC == pytest.approx(3.6)
    assert scan.multi.movement_duration is speed.transit_rotation_duration
    assert scan.scan_movement_duration is speed.scan_rotation_duration
    assert scan.park_arm is speed.park_at_target_speed


@pytest.mark.parametrize("direct", [True, False])
def test_omx_initialize_uses_dedicated_six_second_sequence(monkeypatch, direct):
    monkeypatch.setattr(scan, "DIRECT_READY_TO_FIRST_VIEW", direct)
    events = []
    camera_joints = np.arange(5, dtype=float)

    class RecordingArm:
        busy_polls = 2

        def gripper(self, value, duration, wait=True):
            events.append(("gripper", value, duration, wait))

        def move_joints(self, joints, duration):
            events.append(("move", tuple(np.asarray(joints)), duration))

        def gripper_busy(self):
            # gripper still finishing after READY: wait before remembering it
            self.busy_polls -= 1
            return self.busy_polls >= 0

    monkeypatch.setattr(
        scan,
        "normalized_gripper_value",
        lambda _arm: events.append(("remember_gripper",)) or 0.35,
    )
    monkeypatch.setattr(
        scan.time,
        "sleep",
        lambda duration: events.append(("settle", duration)),
    )

    value = scan.initialize_arm_for_scan(RecordingArm(), camera_joints)

    assert value == pytest.approx(0.35)
    assert events == [
        (
            "gripper",
            scan.omx_robot.GRIPPER_READY,
            scan.INITIAL_GRIPPER_DURATION_SEC,
            False,  # runs during the READY move
        ),
        (
            "move",
            tuple(np.asarray(scan.omx_robot.READY)),
            scan.INITIAL_READY_DURATION_SEC,
        ),
        ("settle", 0.01),
        ("settle", 0.01),
        ("remember_gripper",),
    ] + ([] if direct else [  # direct: READY -> first scan view in one move
        (
            "move",
            tuple(camera_joints),
            scan.INITIAL_CAMERA_MOVE_DURATION_SEC,
        ),
        ("settle", scan.INITIAL_CAMERA_SETTLE_TIME_SEC),
    ])
    assert scan.DIRECT_READY_TO_FIRST_VIEW is True or not direct
    assert scan.INITIAL_GRIPPER_DURATION_SEC == pytest.approx(1.5)
    assert scan.INITIAL_READY_DURATION_SEC == pytest.approx(2.3)
    assert scan.INITIAL_CAMERA_MOVE_DURATION_SEC == pytest.approx(1.7)
    assert scan.INITIAL_CAMERA_SETTLE_TIME_SEC == pytest.approx(0.5)
    assert sum((
        scan.INITIAL_GRIPPER_DURATION_SEC,
        scan.INITIAL_READY_DURATION_SEC,
        scan.INITIAL_CAMERA_MOVE_DURATION_SEC,
        scan.INITIAL_CAMERA_SETTLE_TIME_SEC,
    )) == pytest.approx(6.0)


def test_scan_and_return_timings():
    assert scan.base.SETTLE_TIME_SEC == pytest.approx(1.0)


def test_post_scan_return_to_centre_caps_requested_2x_at_servo_limit():
    assert speed.SCAN_EXTRA_SPEED_MULTIPLIER == pytest.approx(2.08)
    assert speed.scan_rotation_duration(130) == pytest.approx(7.5)
    assert speed.POST_SCAN_RETURN_SPEEDUP == pytest.approx(2.0)
    duration = speed.post_scan_return_rotation_duration(130)
    assert duration == pytest.approx(
        130 * speed.v2.QUINTIC_PEAK_VELOCITY_FACTOR
        / speed.v2.SERVO_PROFILE_VELOCITY_DPS
    )
    assert duration == pytest.approx(5.916, abs=0.001)
    assert 130 / duration * 1.875 <= 41.2
    assert speed.scan_rotation_duration(30) == pytest.approx(1.730769, rel=1e-5)


def test_scan_settle_passes_one_tick_jitter_and_reports_timeout(monkeypatch, capsys):
    clock = {"t": 0.0}
    monkeypatch.setattr(speed.v2.time, "monotonic", lambda: clock["t"])
    monkeypatch.setattr(
        speed.v2.time, "sleep", lambda s: clock.__setitem__("t", clock["t"] + s))
    tick = np.radians(0.088)
    target = np.zeros(5)

    class JitterArm:  # stopped at the target, joint1 flips one encoder tick
        n = 0

        def joints(self):
            self.n += 1
            return np.array([tick * (self.n % 2), 0, 0, 0, 0], dtype=float)

    assert speed.settle_after_scan_move(JitterArm(), target, 1.0) is True
    assert clock["t"] <= 0.61  # 3-4 samples; was the full 1.0 s (50 ms / 0.5 deg/s)

    class SaggingArm:  # field log: still, joint3 holds a constant 2.3 deg sag
        def joints(self):
            return np.radians([0.45, 0.44, 2.3, 0.09, 0.26])

    clock["t"] = 0.0
    assert speed.settle_after_scan_move(SaggingArm(), target, 1.0) is True
    assert clock["t"] <= 0.61

    class Joint1ShortArm:  # still, but joint1 has not reached the view
        def joints(self):
            return np.radians([2.0, 0, 0, 0, 0])

    clock["t"] = 0.0
    assert speed.settle_after_scan_move(Joint1ShortArm(), target, 1.0) is False
    assert "관절별 목표 오차" in capsys.readouterr().out


class StartArm:
    """Records the init sequence; joints() = where the arm starts."""

    def __init__(self, start):
        self.start = np.asarray(start, dtype=float)
        self.events = []

    def joints(self):
        return self.start

    def gripper(self, value, duration, wait=True):
        self.events.append(("gripper", wait))

    def move_joints(self, joints, duration):
        self.events.append(("move", tuple(np.round(np.degrees(joints), 1))))

    def gripper_busy(self):
        return False


@pytest.mark.parametrize(("start_offset_deg", "direct"), [(0.0, True), (4.0, True), (8.0, False)])
def test_folded_start_goes_straight_to_first_view(monkeypatch, start_offset_deg, direct):
    monkeypatch.setattr(scan, "normalized_gripper_value", lambda _arm: 0.35)
    views = []
    monkeypatch.setattr(scan, "move_to_scan_view",
                        lambda _arm, joints, *_: views.append(np.degrees(joints)))
    start = np.asarray(scan.omx_robot.FOLDED, dtype=float) + np.radians(start_offset_deg)
    arm = StartArm(start)
    first_view = np.radians([-143.6, -51.9, 31.6, 70.2, -12.4])
    assert scan.initialize_arm_for_scan(arm, first_view, first_view) == pytest.approx(0.35)
    ready = ("move", tuple(np.round(np.degrees(scan.omx_robot.READY), 1)))
    if direct:  # no READY; the gripper (async) runs during the first-view move
        assert arm.events == [("gripper", False)] and len(views) == 1
        np.testing.assert_allclose(views[0], np.degrees(first_view))
    else:  # not parked: the known-safe READY first, as before
        assert arm.events == [("gripper", False), ready] and views == []


def test_scan_view_joints_respects_joint1_safe_limit():
    camera = np.radians([-3.6, -51.9, 31.6, 70.2, -12.4])
    view = scan.scan_view_joints(camera, -3.6, -140)
    assert np.degrees(view[0]) == pytest.approx(-143.6)
    np.testing.assert_allclose(view[1:], camera[1:])
    assert scan.scan_view_joints(camera, -3.6, -400) is None


# --- load-graded speed (everything but the descent to grasp) ---------------

@pytest.mark.parametrize("load", ["empty", "held", "descent"])
def test_motion_load_profiles_cover_their_speedup(load):
    speedup, velocity, acceleration = speed.MOTION_LOADS[load]
    # the servo profile must follow the time-scaled moves (descent = default)
    if load != "descent":
        assert velocity * 1.374 >= speedup * 41.2 - 1e-6
        assert acceleration * 21.46 >= speedup ** 2 * 215.0 - 1e-6
    # graded by load; acceleration stays below the official 25 that tripped
    assert acceleration < 25


def test_motion_load_grading():
    from omx_f import config as omx_config

    # grasp -> bin -> release and release -> next hover: both 1.5x
    assert speed.MOTION_LOADS["empty"][0] == pytest.approx(1.5)
    assert speed.MOTION_LOADS["held"][0] == pytest.approx(1.5)
    assert speed.MOTION_LOADS["descent"] == (
        1.0, omx_config.PROFILE_VELOCITY, omx_config.PROFILE_ACCELERATION)


@pytest.fixture
def load_arm(monkeypatch):
    """A LoadAwareOmxFollower with no bus: base moves and profiles recorded."""
    calls = []
    base = speed.LoadAwareOmxFollower.__base__
    monkeypatch.setattr(base, "move_joints",
                        lambda self, q, duration=None, *, speed=None:
                        calls.append(("move", duration, speed)))
    for name in ("MAX_JOINT_SPEED_DPS", "MAX_JOINT_ACCEL_DPS2"):
        monkeypatch.setattr(speed.joint_trajectory, name,
                            getattr(speed.joint_trajectory, name))
    arm = object.__new__(speed.LoadAwareOmxFollower)
    arm.set_profile = lambda v, a, joints=None: calls.append(("profile", v, a, tuple(joints)))
    arm.calls = calls
    return arm


def test_load_aware_arm_scales_moves_and_profile(load_arm):
    load_arm.set_load("empty")
    load_arm.move_joints(np.zeros(5), duration=3.0)
    load_arm.move_joints(np.zeros(5))  # driver default speed, also scaled
    load_arm.set_load("empty")         # same phase: no bus writes
    load_arm.set_load("descent")
    load_arm.move_joints(np.zeros(5), duration=3.0)
    joints = ("joint1", "joint2", "joint3", "joint4", "joint5")  # never the gripper
    assert load_arm.calls == [
        ("profile", 46, 23, joints),
        ("move", pytest.approx(2.0), None),
        ("move", None, pytest.approx(30.0)),
        ("profile", 30, 10, joints),
        ("move", 3.0, None),
    ]
    assert speed.joint_trajectory.MAX_JOINT_SPEED_DPS == pytest.approx(41.2)


def test_held_phase_raises_trajectory_limits_by_speedup(load_arm):
    load_arm.set_load("held")
    s = speed.MOTION_LOADS["held"][0]
    assert speed.joint_trajectory.MAX_JOINT_SPEED_DPS == pytest.approx(41.2 * s)
    assert speed.joint_trajectory.MAX_JOINT_ACCEL_DPS2 == pytest.approx(215.0 * s * s)


def test_continuous_moves_follow_the_load_speedup(monkeypatch):
    seen = {}

    def fake_plan(_start, _targets, durations, caps, _hz):
        seen["durations"], seen["caps"] = durations, caps
        return durations, None, None

    monkeypatch.setattr(speed.joint_trajectory, "plan", fake_plan)
    monkeypatch.setattr(speed.joint_trajectory, "stream", lambda *_a: 0)
    monkeypatch.setattr(speed.joint_trajectory, "sample_path", lambda *_a: [])

    class Arm:
        hz = 100.0
        time_scale = 1.5

        def joints(self):
            return np.zeros(5)

        def check_limits(self, q, _current):
            return np.asarray(q, dtype=float)

        def _write(self, _q):
            pass

    speed.joint_trajectory.move_joints_continuous(
        Arm(), [(np.ones(5), 3.0), (np.zeros(5), 1.5)], [10.0])
    assert seen == {"durations": [2.0, 1.0], "caps": [15.0]}


def test_scan_view_on_the_descent_profile_raises_and_restores_both(monkeypatch):
    arm = ProfileArm([-50.0] + CAMERA, load="descent")  # 30 / 10
    record_trapezoid(monkeypatch, arm)
    speed.move_to_scan_view(arm, np.radians([70.0] + CAMERA), 70.0, 120.0)
    assert arm.events[0] == ("profile", 89, 23, "joint1")
    assert arm.events[-1] == ("profile", 30, 10, "joint1")


def test_load_aware_arm_replaces_only_the_real_driver(monkeypatch):
    fake = object()
    monkeypatch.setattr(scan, "OmxFollower", fake)
    speed.install_load_aware_arm()
    assert scan.OmxFollower is fake  # tests' fake arms are never replaced
    monkeypatch.setattr(scan, "OmxFollower", speed.LoadAwareOmxFollower.__base__)
    speed.install_load_aware_arm()
    assert scan.OmxFollower is speed.LoadAwareOmxFollower
