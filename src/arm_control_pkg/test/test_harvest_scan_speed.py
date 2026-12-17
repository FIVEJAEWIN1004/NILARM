"""Selective competition scan-speed tests."""

import math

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
    # joint1 140 / 100: 182.7 deg/s (the real top speed), 2039 deg/s^2
    # (250 / 100: 0.25 / 0.53 / 0.59 / 0.08 s, but the servo lagged)
    # x SPEED_SCALE 1.3 (182 units, 237.6 deg/s): 0.25 / 0.63 / 0.71 / 0.08
    # x1.82 / accel x1.4 (255 / 140): 0.21 / 0.48 / 0.54 / 0.08
    # scan accel x1.3 more (255 / 182): 0.18 / 0.46 / 0.52 / 0.06
    # 2026-11-10 scan x1.3 again (265 / 237): 0.16 / 0.42 / 0.48 / 0.06
    [(30, 0.16), (-120, 0.42), (-140, 0.48), (3, 0.06)],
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
    # 95 % of joint1's own scan profile, the crossing too
    assert speed.SCAN_TRAPEZOID_SPEED_DPS == pytest.approx(
        0.95 * speed.SCAN_JOINT1_VELOCITY * 1.374)
    assert speed.SCAN_CROSSING_SPEED_DPS == speed.SCAN_TRAPEZOID_SPEED_DPS
    assert speed.SCAN_TRAPEZOID_ACCEL_DPS2 == pytest.approx(
        0.95 * speed.SCAN_JOINT1_ACCEL * 21.46)
    # what joint1 can really follow (2026-11-07 log), inside the Velocity Limit
    assert speed.SCAN_JOINT1_VELOCITY >= speed.REAL_SPEED_VELOCITY  # x1.3, capped
    assert speed.SCAN_JOINT1_ACCEL >= speed.MOTION_ACCEL
    assert speed.SCAN_JOINT1_VELOCITY <= 265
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
EMPTY_V = speed.MOTION_LOADS["empty"][1]  # 200 = 274.8 deg/s
LOW_V = 130  # a phase profile below the scan's joint1 need (132 / 134)
ACC = speed.MOTION_ACCEL
PROFILE_A = 0.95 * ACC * 21.46  # trapezoid acceleration on the phase profile


@pytest.fixture
def slow_phase(monkeypatch):
    """Phases at Profile Velocity 130: the scan must raise joint1 for a view."""
    for load in ("empty", "descent"):
        monkeypatch.setitem(speed.MOTION_LOADS, load, (4.0, LOW_V, ACC))


def record_trapezoid(monkeypatch, arm):
    def trapezoid(*args, **kwargs):
        arm.events.append(("move", round(args[2], 1), round(args[3]),
                           round(kwargs["max_speed_dps"], 1)))

    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid", trapezoid)


SCAN_V = round(speed.SCAN_TRAPEZOID_SPEED_DPS, 1)   # 326.3 deg/s
SCAN_A = round(speed.SCAN_TRAPEZOID_ACCEL_DPS2)     # 1019 deg/s^2


@pytest.mark.parametrize(("commanded", "delta"), [
    (-110.0, 30.0),   # normal step
    (70.0, 120.0),    # -50 -> +70 crossing (same speed now)
    (100.0, 30.0),
])
def test_scan_views_raise_joint1_for_the_move_then_restore(
        monkeypatch, slow_phase, commanded, delta):
    monkeypatch.setattr(scan, "move_to_scan_view", scan.move_to_scan_view)
    monkeypatch.setattr(scan, "OmxFollower", scan.OmxFollower)  # restore after
    speed.configure_selective_speed()
    start = commanded - delta
    arm = ProfileArm([start] + CAMERA, load="empty")  # 130 / ACC
    record_trapezoid(monkeypatch, arm)
    scan.move_to_scan_view(arm, np.radians([commanded] + CAMERA), commanded, delta)
    # joint1 raised to its scan profile for the move, then the phase's again
    assert arm.events == [
        ("profile", max(LOW_V, speed.SCAN_JOINT1_VELOCITY), speed.SCAN_JOINT1_ACCEL,
         "joint1"),
        ("move", SCAN_V, SCAN_A, SCAN_V),
        ("profile", LOW_V, ACC, "joint1"),
    ]


def test_scan_views_raise_joint1_past_the_fast_phase_profile(monkeypatch):
    arm = ProfileArm([-50.0] + CAMERA, load="empty")  # 200 / ACC
    record_trapezoid(monkeypatch, arm)
    speed.move_to_scan_view(arm, np.radians([70.0] + CAMERA), 70.0, 120.0)
    assert arm.events == [
        ("profile", max(EMPTY_V, speed.SCAN_JOINT1_VELOCITY), speed.SCAN_JOINT1_ACCEL,
         "joint1"),
        ("move", SCAN_V, SCAN_A, SCAN_V),
        ("profile", EMPTY_V, ACC, "joint1"),
    ]


def test_scan_crossing_is_only_the_negative_to_positive_move():
    assert speed.is_scan_crossing(70.0, 120.0)
    assert not speed.is_scan_crossing(100.0, 30.0)
    assert not speed.is_scan_crossing(-140.0, -140.0)  # first view
    assert not speed.is_scan_crossing(None, None)


def test_scan_profile_is_restored_when_the_move_fails(monkeypatch, slow_phase):
    arm = ProfileArm([0.0] * 5, load="empty")

    def broken(*_args, **_kwargs):
        raise RuntimeError("bus error")

    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid", broken)
    with pytest.raises(RuntimeError):
        speed.move_to_scan_view(arm, np.radians([30.0, 0, 0, 0, 0]), 30.0, 30.0)
    assert arm.events[-1] == ("profile", LOW_V, ACC, "joint1")


@pytest.mark.parametrize("start", ["READY", "FOLDED"])
def test_first_view_keeps_other_joints_under_the_load_profile(start):
    view = np.radians([-143.6] + CAMERA)  # calibrated -140 view
    other = 0.95 * 90 * 1.374  # empty phase, every joint but joint1
    lead_speed, _accel, joint1_speed, _a1 = speed.scan_move_plan(
        getattr(scan.omx_robot, start), view, 171.6, other, 1000.0)
    assert joint1_speed == pytest.approx(171.6) == lead_speed
    changes = np.abs(np.degrees(view - np.asarray(getattr(scan.omx_robot, start))))
    assert np.max(changes[1:]) * 171.6 / changes[0] <= other  # joint4 84 / joint3 73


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


@pytest.mark.parametrize(("start_offset_deg", "direct"), [(0.0, True), (12.0, True), (18.0, False)])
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

@pytest.mark.parametrize("load", ["empty", "transit", "held", "descent"])
def test_motion_load_profiles_cover_their_speedup(load):
    speedup, velocity, acceleration = speed.MOTION_LOADS[load]
    # velocity follows the speedup, except where capped at what the servo
    # can really follow (the arm floors each move at the profile anyway)
    assert (velocity * 1.374 >= speedup * 41.2 - 1e-6
            or velocity == speed.REAL_SPEED_VELOCITY)
    assert acceleration in (speed.MOTION_ACCEL, speed.TRANSIT_ACCEL,
                            speed.FINAL_DESCENT_ACCEL)
    assert velocity <= 265  # XL430 Velocity Limit


def test_motion_load_grading():
    from omx_f import config as omx_config

    # the scan phase; the last 30 mm to the grasp: same speed, own accel
    assert speed.MOTION_LOADS["empty"] == (
        speed.MOTION_SPEEDUP, speed.MOTION_VELOCITY, speed.MOTION_ACCEL)
    assert speed.MOTION_LOADS["descent"] == (
        speed.MOTION_SPEEDUP, speed.MOTION_VELOCITY, speed.FINAL_DESCENT_ACCEL)
    # carry and the empty arm's moves between pumpkins: faster than the scan
    assert speed.MOTION_LOADS["held"] == speed.MOTION_LOADS["transit"] == (
        speed.MOTION_SPEEDUP, speed.TRANSIT_VELOCITY, speed.TRANSIT_ACCEL)
    assert speed.TRANSIT_ACCEL > speed.MOTION_ACCEL
    # still faster than the driver default it replaces
    assert speed.MOTION_LOADS["descent"][1] > omx_config.PROFILE_VELOCITY


@pytest.fixture
def load_arm(monkeypatch):
    """A LoadAwareOmxFollower with no bus: base moves and profiles recorded."""
    calls = []
    base = speed.LoadAwareOmxFollower.__base__
    monkeypatch.setattr(base, "move_joints",
                        lambda self, q, duration=None, *, speed=None:
                        calls.append(("move", round(duration, 3), speed)))
    for name in ("MAX_JOINT_SPEED_DPS", "MAX_JOINT_ACCEL_DPS2"):
        monkeypatch.setattr(speed.joint_trajectory, name,
                            getattr(speed.joint_trajectory, name))
    arm = object.__new__(speed.LoadAwareOmxFollower)
    arm.set_profile = lambda v, a, joints=None: calls.append(("profile", v, a, tuple(joints)))
    arm.joints = lambda: np.zeros(5)
    arm.calls = calls
    return arm


def deg(joint1):
    return np.radians([joint1, 0, 0, 0, 0])


def test_load_aware_arm_scales_moves_and_floors_them_at_the_profile(load_arm):
    load_arm.set_load("empty")
    load_arm.move_joints(deg(60), duration=6.0)   # long: full 6x
    load_arm.move_joints(deg(10), duration=0.5)   # short: acceleration floor
    load_arm.move_joints(deg(60))                 # driver default speed, scaled
    load_arm.set_load("empty")                    # same phase: no bus writes
    load_arm.set_load("descent")                  # its own acceleration
    load_arm.move_joints(deg(60), duration=6.0)
    joints = ("joint1", "joint2", "joint3", "joint4", "joint5")  # never the gripper
    accel_floor = round(math.sqrt(5.7735 * 10 / (ACC * 21.46)), 3)
    default = 60 / 20.0 * 1.875  # omx_f duration_for at 20 deg/s
    assert load_arm.calls == [
        ("profile", EMPTY_V, ACC, joints),
        ("move", 1.0, None),
        ("move", accel_floor, None),
        ("move", round(default / 6.0, 3), None),
        ("profile", EMPTY_V, speed.FINAL_DESCENT_ACCEL, joints),
        ("move", 1.0, None),
    ]
    assert speed.joint_trajectory.MAX_JOINT_SPEED_DPS == pytest.approx(EMPTY_V * 1.374)


def test_load_aware_arm_never_exceeds_the_profile_speed(load_arm):
    load_arm.set_load("held")
    load_arm.move_joints(deg(150), duration=2.0)   # 2.0 / 6 would be too fast
    (_p, (_m, seconds, _s)) = load_arm.calls
    assert seconds == pytest.approx(
        1.875 * 150 / (speed.TRANSIT_VELOCITY * 1.374), abs=2e-3)


def test_held_phase_trajectory_limits_follow_the_profile(load_arm):
    load_arm.set_load("held")
    assert speed.joint_trajectory.MAX_JOINT_SPEED_DPS == pytest.approx(
        speed.TRANSIT_VELOCITY * 1.374)
    assert speed.joint_trajectory.MAX_JOINT_ACCEL_DPS2 == pytest.approx(
        speed.TRANSIT_ACCEL * 21.46)


def test_continuous_moves_follow_the_load_speedup(monkeypatch):
    seen = {}

    def fake_plan(_start, _targets, durations, caps, _hz):
        seen["durations"], seen["caps"] = durations, caps
        return durations, None, None

    monkeypatch.setattr(speed.joint_trajectory, "plan", fake_plan)
    monkeypatch.setattr(speed.joint_trajectory, "stream", lambda *_a: 0)
    monkeypatch.setattr(speed.joint_trajectory, "sample_path", lambda *_a: [])
    # limits far above these moves: every segment keeps the full speedup
    monkeypatch.setattr(speed.joint_trajectory, "MAX_JOINT_SPEED_DPS", 1e6)
    monkeypatch.setattr(speed.joint_trajectory, "MAX_JOINT_ACCEL_DPS2", 1e6)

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


def test_scan_view_on_the_descent_profile_raises_and_restores_both(
        monkeypatch, slow_phase):
    arm = ProfileArm([-50.0] + CAMERA, load="descent")  # 130 / ACC
    record_trapezoid(monkeypatch, arm)
    speed.move_to_scan_view(arm, np.radians([70.0] + CAMERA), 70.0, 120.0)
    assert arm.events[0] == (
        "profile", speed.SCAN_JOINT1_VELOCITY, speed.SCAN_JOINT1_ACCEL, "joint1")
    assert arm.events[-1] == ("profile", LOW_V, ACC, "joint1")


def test_load_aware_arm_replaces_only_the_real_driver(monkeypatch):
    fake = object()
    monkeypatch.setattr(scan, "OmxFollower", fake)
    speed.install_load_aware_arm()
    assert scan.OmxFollower is fake  # tests' fake arms are never replaced
    monkeypatch.setattr(scan, "OmxFollower", speed.LoadAwareOmxFollower.__base__)
    speed.install_load_aware_arm()
    assert scan.OmxFollower is speed.LoadAwareOmxFollower


@pytest.mark.parametrize(("from_bin_hover", "split", "skip"), [
    (True, True, False),    # after a release: stop at +80 mm (fast), then descend (1x)
    (False, True, False),   # the first pumpkin (from the scan view): the same
    (True, False, True),    # split turned off: the old merged move
])
def test_every_pumpkin_stops_at_plus80_before_the_descent(
        monkeypatch, from_bin_hover, split, skip):
    monkeypatch.setattr(speed, "_direct_hover_pending", from_bin_hover)
    monkeypatch.setattr(speed, "SPLIT_HOVER_TRAVEL_FROM_DESCENT", split)
    monkeypatch.setattr(speed, "ENABLE_SKIP_HIGH_APPROACH", True)
    assert speed.should_skip_high_approach() is skip


def test_release_opens_with_the_gripper_profile_off_then_restores(monkeypatch):
    from omx_f import config as omx_config

    events = []

    class Arm:
        def set_profile(self, v, a, joints=None):
            events.append(("profile", v, a, joints))

        def gripper(self, value, duration, stall_guard, wait):
            events.append(("gripper", value, duration, stall_guard, wait))

    speed.release_gripper(Arm(), 0.37)
    assert events == [
        ("profile", 0, 0, "gripper"),          # 0 = no profile limit
        ("gripper", 0.37, pytest.approx(3.0 / 15.84), True, True),
        ("profile", omx_config.PROFILE_VELOCITY, omx_config.PROFILE_ACCELERATION,
         "gripper"),
    ]
    assert speed.BIN_DROP_SETTLE_SEC == 0.0  # no wait at the drop pose


def test_release_restores_the_gripper_profile_on_error():
    events = []

    class Arm:
        def set_profile(self, v, a, joints=None):
            events.append((v, a))

        def gripper(self, *_a, **_k):
            raise RuntimeError("bus error")

    with pytest.raises(RuntimeError):
        speed.release_gripper(Arm(), 0.37)
    assert events[-1] != (0, 0)


def test_high_approach_is_a_trapezoid_on_the_load_profile(monkeypatch):
    calls = []
    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid",
                        lambda arm, target, s, a, **k: calls.append((s, a, k)))
    arm = ProfileArm([0.0] * 5, load="empty")  # 130 / 23
    speed.move_to_high_approach(arm, np.radians([10.0, 75.9, 0, 0, 0]), 3.46)
    (s, a, limits), = calls
    assert s == pytest.approx(0.95 * EMPTY_V * 1.374)   # 261.1 deg/s
    assert a == pytest.approx(PROFILE_A)                 # 95 % of the profile
    assert limits == {"max_speed_dps": s, "max_accel_dps2": a}
    assert arm.events == []  # no profile change: it stays in the phase's limits
    # 75.9 deg at 200 / 40 units: triangle 2 * sqrt(75.9 / 815.5) = 0.61 s
    # (170 / 32: 0.68 s, 130 / 28: 0.75 s)
    peak = min(s, math.sqrt(75.9 * a))
    # x1.82 / accel x1.4: 0.52 s
    assert 75.9 / peak + peak / a == pytest.approx(0.452, abs=0.01)  # scan accel x1.3: 0.45 s


def test_high_approach_quintic_when_trapezoid_is_off(monkeypatch):
    monkeypatch.setattr(speed, "HIGH_APPROACH_TRAPEZOID", False)
    moves = []

    class Arm:
        def move_joints(self, target, duration):
            moves.append(duration)

    speed.move_to_high_approach(Arm(), np.zeros(5), 3.46)
    assert moves == [3.46]


def test_continuous_move_steps_down_until_its_plan_fits(monkeypatch):
    tried = []

    def fake_plan(_start, _targets, durations, caps, _hz):
        tried.append(round(3.0 / durations[0], 3))
        if len(tried) == 1 or durations[0] < 2.0:  # per-segment try fails,
            raise ValueError("too fast")           # then > 1.5x is too fast
        return durations, None, None

    monkeypatch.setattr(speed.joint_trajectory, "plan", fake_plan)
    monkeypatch.setattr(speed.joint_trajectory, "stream", lambda *_a: 0)
    monkeypatch.setattr(speed.joint_trajectory, "sample_path", lambda *_a: [])

    class Arm:
        hz = 100.0
        time_scale = 2.25

        def joints(self):
            return np.zeros(5)

        def check_limits(self, q, _current):
            return np.asarray(q, dtype=float)

        def _write(self, _q):
            pass

    speed.joint_trajectory.move_joints_continuous(Arm(), [(np.ones(5), 3.0)], [])
    # per-segment first, then shared steps from 2.25 down to the fastest fit
    assert tried[1] == 2.25 and tried[-1] == 1.5


def test_short_lift_does_not_slow_the_long_fold_after_it(monkeypatch):
    jt = speed.joint_trajectory
    monkeypatch.setattr(jt, "MAX_JOINT_SPEED_DPS", 68 * 1.374)
    monkeypatch.setattr(jt, "MAX_JOINT_ACCEL_DPS2", 23 * 21.46)
    start = np.zeros(5)
    lift = np.radians([0, 0, 0, 15.7, 0])     # short: acceleration floor 0.43 s
    fold = lift + np.radians([0, 32.8, 0, 0, 0])  # long: speed floor 0.66 s
    s_lift, s_fold = jt.segment_speedups(start, [lift, fold], [0.72, 1.5], 2.25)
    assert s_fold == pytest.approx(2.25)       # the fold keeps the full speedup
    assert 1.0 < s_lift < 2.25                 # the lift stops at its floor
    assert 0.72 / s_lift == pytest.approx(
        math.sqrt(5.7735 * 15.7 / (23 * 21.46)), abs=1e-6)


def test_prealign_rotation_is_a_trapezoid_on_the_load_profile(monkeypatch):
    calls = []
    monkeypatch.setattr(speed.joint_trajectory, "move_joints_trapezoid",
                        lambda arm, target, s, a, **k: calls.append((s, a)))
    arm = ProfileArm([-23.6, -15.4, -21.5, 98.4, 78.5], load="empty")  # bin hover
    target = np.radians([-123.6, -15.4, -21.5, 98.4, 78.5])  # 100 deg rotation
    speed.move_to_prealign(arm, target, 4.5)
    (s, a), = calls
    assert s == pytest.approx(0.95 * EMPTY_V * 1.374) and a == pytest.approx(PROFILE_A)
    # 100 deg at 200 / 40 units: ~0.70 s (170 / 32: 0.79 s, 130 / 28: 0.89 s)
    # x1.82 / accel x1.4: 0.59 s
    assert 100 / s + s / a == pytest.approx(0.522, abs=0.01)  # scan accel x1.3: 0.52 s


def test_arm_without_a_load_phase_keeps_the_quintic():
    moves = []

    class Arm:  # e.g. a plain OmxFollower: its profile is not known here
        def move_joints(self, target, duration):
            moves.append(duration)

    speed.move_on_profile(Arm(), np.zeros(5), 2.0, "test")
    assert moves == [2.0]


@pytest.mark.parametrize(("readings", "expected", "retries"), [
    ([0.348], 0.348, 0),          # normal prep
    ([0.104, 0.349], 0.349, 1),   # missed status packet: reopened once
    ([0.104, 0.104], 0.35, 1),    # still off: GRIPPER_READY, never 0.104
])
def test_ready_gripper_width_never_keeps_a_failed_prep(monkeypatch, readings, expected, retries):
    values = iter(readings)
    monkeypatch.setattr(scan, "normalized_gripper_value", lambda _arm: next(values))
    calls = []

    class Arm:
        def gripper(self, value, duration, wait=True):
            calls.append((value, wait))

    assert scan.checked_ready_gripper_value(Arm()) == pytest.approx(expected)
    assert calls == [(scan.omx_robot.GRIPPER_READY, True)] * retries


@pytest.mark.parametrize(("opening", "missed"), [
    (0.0, True), (0.05, True),     # shut on nothing
    (0.16, False), (0.35, False),  # stopped on a pumpkin
])
def test_grasp_missed_reads_the_closed_gripper(monkeypatch, opening, missed):
    monkeypatch.setattr(scan, "normalized_gripper_value", lambda _arm: opening)
    assert scan.grasp_missed(object()) is missed


def test_grasp_check_unreadable_carries_on_as_holding(monkeypatch):
    def broken(_arm):
        raise RuntimeError("bus error")

    monkeypatch.setattr(scan, "normalized_gripper_value", broken)
    assert scan.grasp_missed(object()) is False
    monkeypatch.setattr(scan, "GRASP_RETRY_ON_MISS", False)
    monkeypatch.setattr(scan, "normalized_gripper_value", lambda _arm: 0.0)
    assert scan.grasp_missed(object()) is False  # feature off


@pytest.mark.parametrize(("seen", "views"), [
    (-130, [-130, -100, -60]),
    (-100, [-130, -100, -60]),
    (-60, [-60, -100, -130]),   # starts from the nearer end
    (70, [70, 100, 130]),
    (130, [130, 100, 70]),
])
def test_rescan_covers_the_side_that_saw_the_pumpkin(seen, views):
    assert scan.rescan_offsets(seen) == views


def fake_cluster(x, y, ripe=True):
    import types as _t
    return _t.SimpleNamespace(
        x=x, y=y, label=lambda: "ORANGE" if ripe else "GREEN",
        best_orange=lambda: object() if ripe else None)


def test_rescan_finds_a_bumped_pumpkin_but_never_a_queued_target():
    moved = fake_cluster(0.10 + 0.12, 0.10)    # bumped 12 cm (old limit 5 cm)
    queued = fake_cluster(0.10, 0.10 + 0.07)   # the next target, nearer
    green = fake_cluster(0.10, 0.10 + 0.01, ripe=False)
    found = [moved, queued, green]
    pick = scan.nearest_ripe_cluster(
        found, 0.10, 0.10, scan.GRASP_RETRY_MATCH_DISTANCE_M,
        pending=[fake_cluster(0.10, 0.17)])
    assert pick is moved
    # nothing ripe within 30 cm: not found
    assert scan.nearest_ripe_cluster(
        [fake_cluster(0.50, 0.10)], 0.10, 0.10,
        scan.GRASP_RETRY_MATCH_DISTANCE_M) is None
    assert scan.GRASP_RETRY_MATCH_DISTANCE_M == pytest.approx(0.30)


def test_scan_views_use_the_configured_frames_and_hits(monkeypatch):
    monkeypatch.setattr(scan, "OmxFollower", scan.OmxFollower)
    speed.configure_selective_speed()
    assert (scan.SCAN_FRAME_COUNT, scan.MIN_VIEW_HITS, scan.SCAN_FLUSH_FRAMES) == (
        speed.SCAN_FRAMES, speed.SCAN_MIN_VIEW_HITS, speed.SCAN_FLUSH_FRAMES)
    assert 1 <= scan.MIN_VIEW_HITS <= scan.SCAN_FRAME_COUNT  # 2026-11-10: 1 of 5 (user)


def test_start_up_gripper_04s_and_fast_first_view(monkeypatch):
    import types
    events = []
    arm = types.SimpleNamespace(load="empty")
    arm.gripper = lambda value, duration, wait: events.append(("gripper", duration))
    arm.gripper_busy = lambda: False
    arm.set_load = lambda name: (events.append(("load", name)), setattr(arm, "load", name))
    monkeypatch.setattr(speed.scan, "starts_folded", lambda _arm: True)
    monkeypatch.setattr(speed.scan, "checked_ready_gripper_value", lambda _arm: 0.3)
    monkeypatch.setattr(speed.scan, "INITIAL_GRIPPER_DURATION_SEC", speed.INITIAL_GRIPPER_DURATION_SEC)
    monkeypatch.setattr(speed, "move_on_profile",
                        lambda a, q, _d, label: events.append(("move", label, a.load)))
    first = np.radians([-133.6, -51.9, 31.6, 70.2, -12.4])
    assert speed.initialize_arm_fast(arm, np.zeros(5), first) == 0.3
    assert events == [("gripper", 0.4), ("load", "first_view"),
                      ("move", "첫 스캔 각도", "first_view"), ("load", "empty")]
