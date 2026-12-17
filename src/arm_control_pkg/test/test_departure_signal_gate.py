"""Departure gate tests (automatic by default) without robot hardware."""

import numpy as np
import pytest

from arm_control_pkg.pumpkin_harvest import (
    pumpkin_full_auto_orange_harvest_to_bin_v2 as poses,
)
from arm_control_pkg.pumpkin_harvest import (
    pumpkin_full_auto_orange_harvest_to_bin_v4 as deposit,
)


@pytest.fixture(autouse=True)
def fixed_settle_sleeps(monkeypatch):
    """Sequence tests expect the fixed settle sleeps; the feedback settle
    (on in competition) has its own tests in test_harvest_optimizations."""
    monkeypatch.setattr(deposit, "ENABLE_ADAPTIVE_ARM_SETTLE", False)
    monkeypatch.setattr(deposit, "ENABLE_ADAPTIVE_SCAN_SETTLE", False)


class RecordingArm:
    hz = 100.0

    def __init__(self, events):
        self.events = events
        self.kin = None

    def check_limits(self, q, _current=None):
        return np.asarray(q, dtype=float)

    def _write(self, _q):
        pass

    def move_joints(self, joints, duration):
        self.events.append(("move", tuple(np.asarray(joints)), duration))

    def open_gripper(self, **_kwargs):
        self.events.append(("open",))

    def gripper(self, *_args, **_kwargs):
        self.events.append((
            "open" if _kwargs.get("stall_guard") else "restore_gripper",
        ))


def install_poses(monkeypatch):
    monkeypatch.setattr(deposit, "DIRECT_LAST_HOVER_TO_PARK", False)
    monkeypatch.setattr(poses, "_BIN_HOVER_JOINTS", np.full(5, 1.0))
    monkeypatch.setattr(poses, "_BIN_DROP_JOINTS", np.full(5, 2.0))
    monkeypatch.setattr(poses, "_BIN_FOLDED_JOINTS", np.full(5, 3.0))
    monkeypatch.setattr(deposit.time, "sleep", lambda _seconds: None)


@pytest.mark.parametrize("at_release", [True, False])
def test_last_pumpkin_gate_position(monkeypatch, at_release):
    events = []
    install_poses(monkeypatch)
    monkeypatch.setattr(deposit, "DEPARTURE_AT_LAST_RELEASE", at_release)
    monkeypatch.setattr(
        deposit,
        "departure_signal_gate",
        lambda: events.append(("departure_gate",)),
    )
    arm = RecordingArm(events)
    calibration = {"camera_joints": np.zeros(5)}

    deposit.deposit_open_then_rise(
        arm,
        calibration,
        default_gripper_value=0.3,
        is_last=True,
    )

    names = [event[0] for event in events]
    if at_release:  # right after the gripper opened, before the rise
        assert names[:5] == ["move", "move", "open", "departure_gate", "move"]
    else:           # after the open-gripper rise to bin hover
        assert names[:5] == ["move", "move", "open", "move", "departure_gate"]
    assert names[5] == "restore_gripper"
    assert names.count("departure_gate") == 1


def test_non_last_pumpkin_does_not_wait_for_departure(monkeypatch):
    events = []
    install_poses(monkeypatch)
    monkeypatch.setattr(
        deposit,
        "departure_signal_gate",
        lambda: events.append(("departure_gate",)),
    )
    arm = RecordingArm(events)

    deposit.deposit_open_then_rise(
        arm,
        {"camera_joints": np.zeros(5)},
        default_gripper_value=0.3,
        is_last=False,
    )

    assert "departure_gate" not in [event[0] for event in events]


# --- Non-interactive (server) runs: stdin has no terminal, input() -> EOF ---

import io  # noqa: E402
import sys  # noqa: E402

from arm_control_pkg.pumpkin_harvest import (  # noqa: E402
    harvest_action_server as server,
)
from arm_control_pkg.pumpkin_harvest import (  # noqa: E402
    pumpkin_full_auto_orange_harvest_to_bin_v5 as v5,
)

scan = poses.scan


def no_stdin(monkeypatch):
    # Same as the SSH/background server: any input() raises EOFError.
    monkeypatch.setattr(sys, "stdin", io.StringIO(""))


def test_default_gate_never_reads_stdin(monkeypatch):
    events = []
    install_poses(monkeypatch)
    no_stdin(monkeypatch)
    assert deposit.departure_signal_gate is (
        deposit.continue_without_departure_signal)

    deposit.deposit_open_then_rise(
        RecordingArm(events),
        {"camera_joints": np.zeros(5)},
        default_gripper_value=0.3,
        is_last=True,
    )

    names = [event[0] for event in events]
    assert names == [
        "move", "move", "open", "move", "restore_gripper", "move", "move"]


class FakeOmx(RecordingArm):
    """Whole OMX surface used by scan.main / harvest_one_direct."""

    def connect(self):
        return self

    def ready(self, **_kwargs):
        pass

    def joints(self):
        return np.zeros(5)

    def close_gripper(self, **_kwargs):
        self.events.append(("close",))

    def gripper_busy(self):
        return False

    def park(self, duration=None):
        self.events.append(("park",))

    def disconnect(self, torque_off=True):
        if not torque_off:
            self.events.append(("disconnect_torque_on",))


def fake_track(x, y):
    detection = scan.Detection(
        target={"world_target_xy": [x, y], "planned_grasp_z": 0.02},
        label="ORANGE",
        orange_ratio=0.9,
        green_ratio=0.0,
        confidence=0.9,
        image_margin_px=50.0,
        commanded_offset_deg=float(scan.SCAN_OFFSETS_DEG[0]),
        measured_offset_deg=float(scan.SCAN_OFFSETS_DEG[0]),
    )
    return scan.ViewTrack(x=x, y=y, detections=[detection])


def install_fake_hardware(monkeypatch, events, pumpkins):
    """Real v5/scan/v2/v4 logic; only camera, YOLO, IK and OMX are fake."""
    zeros = np.zeros(5)
    monkeypatch.setattr(v5, "_SPEED_CONFIGURED", True)  # keep real speeds
    for module, name in (
        (scan, "require_start"), (scan, "add_global_track"),
        (scan, "print_summary"), (scan, "harvest_one"),
        (scan, "AUTO_COUNTDOWN_SEC"), (poses, "DROP_RAISE_M"),
        (poses, "deposit_and_prepare_next"), (poses, "_BIN_HOVER_JOINTS"),
        (poses, "_BIN_DROP_JOINTS"), (poses, "_BIN_FOLDED_JOINTS"),
        (deposit, "departure_signal_gate"), (scan, "park_arm"),
        (scan, "keep_torque_on_exit"),
    ):  # run_harvest rewires these; restore them after the test
        monkeypatch.setattr(module, name, getattr(module, name))
    monkeypatch.setattr(scan.time, "sleep", lambda _s: None)
    monkeypatch.setattr(
        poses.joint_trajectory, "stream",
        lambda path, write, _hz: [write(point) for point in path] and 0)
    monkeypatch.setattr(scan.cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(scan.base, "load_calibrations", lambda: {
        "camera_joints": zeros, "pitch_rad": 0.0, "roll_rad": 0.0})
    monkeypatch.setattr(scan.multi, "load_angle_residuals", lambda: {
        angle: (0.0, 0.0) for angle in scan.SCAN_OFFSETS_DEG})
    monkeypatch.setattr(scan.base, "find_model_path", lambda: "fake.pt")
    monkeypatch.setattr(scan, "YOLO", lambda _path: object())
    monkeypatch.setattr(scan.base, "validate_model", lambda _model: None)

    class FakeCap:
        def release(self):
            pass

    monkeypatch.setattr(scan.base, "open_camera", FakeCap)
    monkeypatch.setattr(scan, "OmxFollower", lambda: FakeOmx(events))
    monkeypatch.setattr(scan, "normalized_gripper_value", lambda _arm: 0.3)

    def observe(_model, cap, *_args):
        first_view = _args[-2] == float(scan.SCAN_OFFSETS_DEG[0])
        tracks = [fake_track(x, y) for x, y in pumpkins] if first_view else []
        return tracks, cap

    monkeypatch.setattr(scan, "observe_angle", observe)
    monkeypatch.setattr(
        scan.multi, "plan_fixed_pose_stages_from_folded_pose",
        lambda *_args, **_kwargs: (
            zeros, 10.0, [np.full(5, i, dtype=float) for i in range(4)], None),
    )


def test_server_flow_counts_last_pumpkin_and_succeeds_without_stdin(
        monkeypatch):
    events = []
    feedback = []
    pumpkins = [(0.10, 0.10), (0.20, 0.10), (0.10, -0.20), (0.25, -0.20)]
    install_fake_hardware(monkeypatch, events, pumpkins)
    no_stdin(monkeypatch)

    # Exactly the arguments harvest_action_server passes with
    # harvest_all_detected=true (target_count=None).
    result = v5.run_harvest(
        target_count=None,
        require_start_confirmation=False,
        require_harvest_confirmation=False,
        require_departure_confirmation=False,
        feedback_callback=lambda count, status: feedback.append(
            (count, status)),
        cancel_callback=lambda: False,
    )

    assert result.detected_ripe_count == 4
    assert result.attempted_count == 4
    assert result.harvested_count == 4  # the last pumpkin is counted
    assert not result.cancelled
    assert (4, "placing") in feedback
    assert feedback[-1] == (4, "completed")
    assert [event[0] for event in events].count("open") == 4
    assert server._is_harvest_success(
        True, 1, result.detected_ripe_count, result.attempted_count,
        result.harvested_count)


def test_manual_departure_gate_is_opt_in_only(monkeypatch):
    install_fake_hardware(monkeypatch, [], [(0.10, 0.10)])
    no_stdin(monkeypatch)

    # Explicit debug option keeps the old Enter gate; with no terminal it
    # still fails exactly like the original bug, proving the default is off.
    try:
        v5.run_harvest(require_departure_confirmation=True)
    except scan.HarvestExecutionError as error:
        assert "EOF" in str(error)
        assert error.harvested_count == 0
    else:
        raise AssertionError("manual gate did not read stdin")


# --- ㉔ departure_ready: Pinky leaves after the last ⑲ rise + settle ---------

FOUR = [(0.10, 0.10), (0.20, 0.10), (0.10, -0.20), (0.25, -0.20)]


def run_recorded(
    monkeypatch,
    pumpkins=FOUR,
    cancel=lambda: False,
    departure_enabled=True,
    **kwargs,
):
    """Real v5 run; arm events, sleeps and feedback in one ordered list."""
    events = []
    monkeypatch.setattr(
        deposit,
        "ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE",
        departure_enabled,
    )
    install_fake_hardware(monkeypatch, events, pumpkins)
    no_stdin(monkeypatch)
    monkeypatch.setattr(scan.time, "sleep",
                        lambda seconds: events.append(("sleep", seconds)))
    kwargs.setdefault("require_departure_confirmation", False)
    try:
        result = v5.run_harvest(
            target_count=None,
            feedback_callback=lambda count, status: events.append(
                ("fb", count, status)),
            cancel_callback=cancel,
            **kwargs,
        )
    except scan.HarvestExecutionError as error:
        result = error
    return events, result


def departures(events):
    return [i for i, e in enumerate(events) if e[:1] == ("fb",)
            and e[2] == "departure_ready"]


def test_departure_ready_once_right_at_the_last_release(monkeypatch):
    events, result = run_recorded(monkeypatch)
    assert result.harvested_count == 4
    (at,) = departures(events)  # exactly once, for the 4-pumpkin run
    assert events[at] == ("fb", 4, "departure_ready")
    # ⑱ the last release, then ㉔ at once (DEPARTURE_AT_LAST_RELEASE)
    assert events[at - 1][0] == "open"
    # Pumpkins 1-3 were all released before, without any departure_ready.
    assert [e[0] for e in events[:at]].count("open") == 4
    # Then the 0.7 s drop wait, ⑲ rise + 0.3 s settle, ㉑ gripper restore and
    # direct ㉒ park while Pinky drives; result feedback before PARK.
    after = [e[0] for e in events[at + 1:]]
    assert after == ["sleep", "move", "sleep", "restore_gripper", "fb", "fb", "park"]
    assert events[at + 1][1] == deposit.BIN_SETTLE_SEC
    assert events[at + 3][1] == deposit.BIN_WAYPOINT_SETTLE_SEC
    assert ("fb", 4, "completed") in events[at + 1:]
    assert events.index(("fb", 4, "placing")) > at  # counted after ⑲


def test_single_pumpkin_is_also_last(monkeypatch):
    events, _ = run_recorded(monkeypatch, pumpkins=[(0.10, 0.10)])
    assert [events[i] for i in departures(events)] == [("fb", 1, "departure_ready")]


def test_flag_off_keeps_result_based_departure(monkeypatch):
    events, result = run_recorded(monkeypatch, departure_enabled=False)
    assert departures(events) == [] and result.harvested_count == 4
    assert ("fb", 4, "completed") in events


def test_missed_pumpkin_still_signals_departure_at_the_last(monkeypatch):
    # 2nd pumpkin's IK fails: 3 of 4 harvested. The run shrinks to 3, so the
    # real last one still sends departure_ready (Pinky departs on a partial
    # harvest anyway, server._is_harvest_success).
    events = []
    install_fake_hardware(monkeypatch, events, FOUR)
    no_stdin(monkeypatch)
    fake_plan = scan.multi.plan_fixed_pose_stages_from_folded_pose
    calls = []

    def plan(*args, **kwargs):
        calls.append(1)
        if len(calls) == 2:
            raise ValueError("unreachable")
        return fake_plan(*args, **kwargs)

    monkeypatch.setattr(scan.multi, "plan_fixed_pose_stages_from_folded_pose", plan)
    feedback = []
    result = v5.run_harvest(
        feedback_callback=lambda c, s: feedback.append((c, s)))
    assert result.harvested_count == 3 and result.attempted_count == 4
    assert [c for c, s in feedback if s == "departure_ready"] == [3]
    assert feedback[-1] == (3, "failed")  # still reported as not all


@pytest.mark.parametrize(("fail_at", "at_release"), [
    ("release", True), ("release", False),
    ("rise", False), ("settle", False),   # old point: after the rise + settle
    ("rise", True), ("settle", True),     # already departed at the release
])
def test_departure_signal_around_failures(monkeypatch, fail_at, at_release):
    monkeypatch.setattr(deposit, "DEPARTURE_AT_LAST_RELEASE", at_release)
    original_gripper = FakeOmx.gripper
    original_move = FakeOmx.move_joints
    hits = {"open": 0}

    def gripper(self, *args, **kwargs):
        if kwargs.get("stall_guard"):
            hits["open"] += 1
            if fail_at == "release" and hits["open"] == 4:
                raise RuntimeError("gripper comm error")
        return original_gripper(self, *args, **kwargs)

    def move_joints(self, joints, duration):
        # After the 4th release the next move is the ⑲ rise.
        if fail_at == "rise" and hits["open"] == 4 and self.events[-1][0] == "sleep":
            raise RuntimeError("joint limit")
        return original_move(self, joints, duration)

    monkeypatch.setattr(FakeOmx, "gripper", gripper)
    monkeypatch.setattr(FakeOmx, "move_joints", move_joints)
    if fail_at == "settle":
        real_settle = deposit.settle_after_arm_move

        def settle(arm, target, seconds, *rest):
            if hits["open"] == 4:
                raise RuntimeError("settle feedback lost")
            return real_settle(arm, target, seconds, *rest)
        monkeypatch.setattr(deposit, "settle_after_arm_move", settle)
    events, result = run_recorded(monkeypatch)
    assert isinstance(result, scan.HarvestExecutionError)
    assert result.harvested_count == 3
    # a failed release never lets Pinky go; after it, only the release point did
    departed = at_release and fail_at != "release"
    assert len(departures(events)) == (1 if departed else 0)
    assert ("fb", 3, "failed") in events


def test_cancel_requested_before_gate_never_signals(monkeypatch):
    seen = {"open": 0}

    def cancel():
        return seen["open"] >= 4

    original = FakeOmx.gripper

    def gripper(self, *args, **kwargs):
        if kwargs.get("stall_guard"):
            seen["open"] += 1
        return original(self, *args, **kwargs)

    monkeypatch.setattr(FakeOmx, "gripper", gripper)
    events, result = run_recorded(monkeypatch, cancel=cancel)
    assert departures(events) == []
    assert result.cancelled


def test_manual_gate_signals_once_after_enter(monkeypatch):
    events = []
    install_fake_hardware(monkeypatch, events, FOUR)
    monkeypatch.setattr(sys, "stdin", io.StringIO("\n"))
    monkeypatch.setattr(
        deposit, "ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE", True
    )
    feedback = []
    result = v5.run_harvest(
        require_departure_confirmation=True,
        feedback_callback=lambda c, s: feedback.append((c, s)))
    assert result.harvested_count == 4
    assert [f for f in feedback if f[1] == "departure_ready"] == [(4, "departure_ready")]


def test_server_forwards_departure_ready_as_action_feedback(monkeypatch):
    """The real Action server sends it as Feedback(status=departure_ready)."""
    class GoalHandle:
        is_cancel_requested = False

        def __init__(self):
            self.request = server.Harvest.Goal(target_count=1)
            self.feedback = []
            self.state = None

        def publish_feedback(self, message):
            self.feedback.append((message.current_count, message.status))

        def succeed(self):
            self.state = "succeeded"

        def abort(self):
            self.state = "aborted"

    def fake_run(**kwargs):
        kwargs["feedback_callback"](2, "departure_ready")
        kwargs["feedback_callback"](2, "completed")
        return scan.HarvestRunResult(2, 2, 2)

    import rclpy
    rclpy.init()
    try:
        node = server.HarvestActionServer()
        node.set_parameters([rclpy.parameter.Parameter(
            "harvest_all_detected", value=True)])
        monkeypatch.setattr(node._prescan, "harvest", fake_run)
        handle = GoalHandle()
        result = node._execute_callback(handle)
        node.destroy_node()
    finally:
        rclpy.shutdown()
    assert handle.feedback == [(2, "departure_ready"), (2, "completed")]
    assert handle.state == "succeeded" and result.success  # result unchanged


# --- Pre-scan: wait at bin hover holding the FIRST pumpkin -----------------

def test_prescan_waits_at_bin_hover_holding_first_pumpkin(monkeypatch):
    def gate():
        scan.time.sleep("gate")  # run_recorded logs it as ("sleep", "gate")
        return True

    events, result = run_recorded(monkeypatch, before_harvest=gate)
    assert result.harvested_count == 4
    assert events.count(("sleep", "gate")) == 1  # first pumpkin only
    names = [e[0] for e in events]
    at = events.index(("sleep", "gate"))
    assert names[:at].count("close") == 1  # first pumpkin is held
    assert "open" not in names[:at]        # nothing released before /harvest
    assert names[at - 2] == "move"         # just reached bin hover (+settle)
    assert names[at + 1:].index("move") < names[at + 1:].index("open")


def test_dropped_prescan_wait_keeps_pumpkin_held_with_torque(monkeypatch):
    events, result = run_recorded(monkeypatch, before_harvest=lambda: False)
    names = [e[0] for e in events]
    assert isinstance(result, scan.HarvestExecutionError)
    assert names.count("close") == 1 and "open" not in names
    assert "park" not in names
    assert names[-1] == "disconnect_torque_on"


# --- Harvest starts at the last scan view; first target nearest in joint1 ---

def test_first_target_is_nearest_in_joint1_rest_keep_distance_order():
    class At:
        def joints(self):
            return np.radians([126.4, 0, 0, 0, 0])

    near = scan.PumpkinCluster(x=0.05, y=0.05)      # closest to the base
    mid = scan.PumpkinCluster(x=0.0788, y=-0.1371)  # azimuth -60 deg
    side = scan.PumpkinCluster(x=-0.1164, y=0.1144)  # azimuth +135 deg, far
    ordered = deposit.first_nearest_in_joint1(At(), [near, mid, side])
    assert ordered == [side, near, mid]


def run_with_return_sentinel(monkeypatch, pumpkins):
    monkeypatch.setattr(scan, "HARVEST_FROM_LAST_SCAN_VIEW", True)
    monkeypatch.setattr(scan, "post_scan_return_duration", lambda _deg: 99.0)
    events, _result = run_recorded(monkeypatch, pumpkins=pumpkins)
    return [e for e in events if e[0] == "move" and e[2] == 99.0]


def test_ripe_targets_skip_the_centre_return(monkeypatch):
    assert run_with_return_sentinel(monkeypatch, FOUR) == []


def test_no_ripe_target_still_returns_to_centre(monkeypatch):
    assert len(run_with_return_sentinel(monkeypatch, [])) == 1


# --- load-graded speed: phases switch around the descent / grasp / release ---

def test_load_phases_wrap_descent_held_and_release(monkeypatch):
    events = []
    install_fake_hardware(monkeypatch, events, FOUR)
    no_stdin(monkeypatch)

    class LoadFakeOmx(FakeOmx):
        def set_load(self, load):
            events.append(("load", load))

    monkeypatch.setattr(scan, "OmxFollower", lambda: LoadFakeOmx(events))
    result = v5.run_harvest(target_count=None)
    assert result.harvested_count == 4

    kinds = [e[1] if e[0] == "load" else e[0] for e in events]
    closes = [i for i, k in enumerate(kinds) if k == "close"]
    assert len(closes) == 4
    for close in closes:
        # the descent (default speed) runs right before the grasp ...
        last_load = max(i for i in range(close) if events[i][0] == "load")
        assert kinds[last_load] == "descent"
        # ... the held phase starts right after it and lasts until release
        assert kinds[close + 1] == "held"
        release = kinds.index("open", close)
        assert "transit" not in kinds[close + 1:release]
        assert kinds[release + 1] == "transit"


def test_slow_load_from_the_nth_pumpkin(monkeypatch):
    """Pumpkins 3, 4 (SLOW_LOAD_FROM_PUMPKIN = 3): carried on "held" as
    before, only the bin descent switches to "held_slow"."""
    events = []
    install_fake_hardware(monkeypatch, events, FOUR)
    no_stdin(monkeypatch)
    monkeypatch.setattr(poses, "SLOW_LOAD_FROM_PUMPKIN", 3)

    class LoadFakeOmx(FakeOmx):
        def set_load(self, load):
            events.append(("load", load))

    monkeypatch.setattr(scan, "OmxFollower", lambda: LoadFakeOmx(events))
    assert v5.run_harvest(target_count=None).harvested_count == 4
    held = [e[1] for e in events if e[0] == "load" and e[1].startswith("held")]
    assert held == ["held", "held", "held", "held_slow", "held", "held_slow"]
    assert poses._BIN_SLOW_DROP_JOINTS is not None


@pytest.mark.parametrize("slow", [False, True])
def test_slow_load_descends_lower_and_releases_before_rising(monkeypatch, slow):
    events, sleeps, release_waits, loads = [], [], [], []
    install_poses(monkeypatch)
    monkeypatch.setattr(poses, "_slow_load", slow)
    monkeypatch.setattr(poses, "_BIN_SLOW_DROP_JOINTS", np.full(5, 2.5))
    monkeypatch.setattr(deposit.time, "sleep", sleeps.append)
    monkeypatch.setattr(deposit, "departure_signal_gate", lambda: None)
    monkeypatch.setattr(deposit, "release_gripper",
                        lambda _arm, _v, wait=True: release_waits.append(wait))
    monkeypatch.setattr(deposit, "move_on_profile",
                        lambda _arm, *_a: events.append(("rise",)))
    monkeypatch.setattr(poses, "set_motion_load", lambda _arm, load: loads.append(load))
    arm = RecordingArm(events)
    deposit.deposit_open_then_rise(arm, {"camera_joints": np.zeros(5)},
                                   default_gripper_value=0.3, is_last=False)
    descents = [e[1] for e in events if e[0] == "move"]
    assert descents[-1] == tuple(np.full(5, 2.5 if slow else 2.0))
    assert release_waits == [slow]  # slow: wait for the full opening
    assert loads == (["held_slow", "transit"] if slow else ["transit"])
    assert (deposit.SLOW_LOAD_RELEASE_WAIT_SEC in sleeps) == slow


# --- grasp miss: look again from the view that saw it, retry once -----------

def run_with_misses(monkeypatch, misses, find_again=True):
    """misses: the close calls (1-based) that shut on nothing."""
    closes = {"n": 0}

    def missed(_arm):
        closes["n"] += 1
        return closes["n"] in misses

    monkeypatch.setattr(scan, "grasp_missed", missed)
    looks = []
    real_nearest = scan.nearest_ripe_cluster

    def nearest(clusters, x, y, distance, pending=()):
        looks.append((x, y, len(pending)))
        return real_nearest(clusters, x, y, distance, pending) if find_again else None

    monkeypatch.setattr(scan, "nearest_ripe_cluster", nearest)
    events, result = run_recorded(monkeypatch)
    return events, result, closes["n"], looks


def test_missed_grasp_looks_again_and_the_retry_harvests_it(monkeypatch):
    events, result, closes, looks = run_with_misses(monkeypatch, {2})
    assert result.harvested_count == 4 and result.attempted_count == 4
    assert closes == 5 and len(looks) == 1   # pumpkin 2: miss, look, grasp again
    # found at the first re-scan view: the other two views are skipped
    assert looks[0][2] == 2  # pumpkins 3 and 4 are still queued: never picked
    assert [e[0] for e in events].count("open") == 4  # 4 releases into the bin
    assert ("fb", 4, "completed") in events


def test_second_miss_skips_that_pumpkin(monkeypatch):
    events, result, closes, looks = run_with_misses(monkeypatch, {2, 3})
    assert result.harvested_count == 3 and result.attempted_count == 4
    assert closes == 5 and len(looks) == 1   # retried once only
    assert [e[0] for e in events].count("open") == 3  # nothing released for it
    assert ("fb", 3, "failed") in events


def test_missed_pumpkin_not_found_again_is_skipped(monkeypatch):
    events, result, closes, looks = run_with_misses(monkeypatch, {2}, find_again=False)
    # not found: every view of that side is looked at (one check per view)
    assert result.harvested_count == 3 and closes == 4 and len(looks) == 3
    assert ("fb", 3, "failed") in events


def test_miss_threshold_between_closed_and_holding():
    # empty close reaches ~0.0; holding a pumpkin it stops near 0.16
    assert 0.0 < scan.GRASP_MISS_MAX_OPENING < 0.16


@pytest.mark.parametrize("angle,trim", [(-130, 0.004), (-100, 0.002)])
def test_angle_z_trim_raises_the_whole_stack(monkeypatch, angle, trim):
    monkeypatch.setattr(poses, "GRASP_Z_TRIM_M", 0.002)
    monkeypatch.setattr(poses, "ANGLE_GRASP_Z_TRIM_M", {-130: 0.002})
    target = {"spatial_grasp_z_residual_m": -0.007, "planned_grasp_z": 0.010,
              "xyz_stages": [np.array([0.1, 0.1, 0.09]), np.array([0.1, 0.1, 0.04])]}
    out = poses.apply_angle_grasp_z_offset(target, angle)
    assert out["planned_grasp_z"] == pytest.approx(0.010 - 0.007 + trim)
    assert out["xyz_stages"][1][2] == pytest.approx(0.04 - 0.007 + trim)
    assert target["planned_grasp_z"] == 0.010  # the input is not changed


def test_skipped_pumpkin_still_lets_the_last_one_send_departure(monkeypatch):
    events = []
    feedback = []
    install_fake_hardware(monkeypatch, events, [(0.10, 0.10), (0.20, 0.10), (0.25, -0.20)])
    no_stdin(monkeypatch)
    zeros = np.zeros(5)

    def plan(_arm, xyz_stages, *_args, **_kwargs):
        if abs(float(xyz_stages[0][0]) - 0.20) < 1e-6:  # the middle one: IK fails
            raise ValueError("unreachable")
        return zeros, 10.0, [np.full(5, i, dtype=float) for i in range(4)], None

    monkeypatch.setattr(scan.multi, "plan_fixed_pose_stages_from_folded_pose", plan)
    result = v5.run_harvest(
        target_count=None, require_departure_confirmation=False,
        feedback_callback=lambda count, status: feedback.append((count, status)))

    assert result.harvested_count == 2 and result.attempted_count == 3
    assert (2, "departure_ready") in feedback  # sent at the real last release


def test_rescan_finding_an_unlisted_pumpkin_loads_it_too(monkeypatch):
    """Miss on pumpkin 2: its re-scan also sees (0.30, 0.00), which the first
    scan never listed. It joins the targets and is loaded (5 of 4 detected)."""
    closes = {"n": 0}

    def missed(_arm):
        closes["n"] += 1
        return closes["n"] == 2

    real_install = install_fake_hardware

    def install_with_rescan(mp, events, pumpkins):
        real_install(mp, events, pumpkins)
        views = {"n": 0}

        def observe(_model, cap, *args):
            if args[-2] != float(scan.SCAN_OFFSETS_DEG[0]):
                return [], cap
            views["n"] += 1
            seen = pumpkins if views["n"] == 1 else pumpkins[1:] + [(0.30, 0.00)]
            return [fake_track(x, y) for x, y in seen], cap

        mp.setattr(scan, "observe_angle", observe)

    monkeypatch.setattr(scan, "grasp_missed", missed)
    monkeypatch.setattr(__import__(__name__), "install_fake_hardware", install_with_rescan)
    events, result = run_recorded(monkeypatch)
    assert result.harvested_count == 5
    assert [e[0] for e in events].count("open") == 5
    assert ("fb", 5, "completed") in events


def test_rescan_extras_skip_pumpkins_still_expected():
    found = [scan.PumpkinCluster(0.10, 0.10, []), scan.PumpkinCluster(0.30, 0.0, [])]
    for c in found:
        c.label = lambda: "ORANGE"
        c.best_orange = lambda: object()
    expected = [scan.PumpkinCluster(0.12, 0.11, [])]  # 22 mm: the same pumpkin
    assert scan.rescan_extras(found, expected) == [found[1]]


# --- 2026-11-09: loss check after the lift, slip reflex ---------------------

def test_pumpkin_slipping_out_at_the_lift_is_put_down_and_retried(monkeypatch):
    carries = {"n": 0}
    real = poses.move_held_pumpkin_to_bin

    def carry(*args):
        carries["n"] += 1
        if carries["n"] == 2:  # pumpkin 2 slips out during its lift
            raise scan.GraspLost("test")
        return real(*args)

    monkeypatch.setattr(poses, "move_held_pumpkin_to_bin", carry)
    events, result, closes, looks = run_with_misses(monkeypatch, set())
    assert result.harvested_count == 4 and result.attempted_count == 4
    assert closes == 5 and len(looks) == 1   # put down, looked again, regrasped
    assert [e[0] for e in events].count("open") == 4  # 4 releases into the bin


def test_trapezoid_carry_checks_the_grip_right_after_the_lift(monkeypatch):
    calls = []
    monkeypatch.setattr(deposit, "move_on_profile",
                        lambda arm, q, d, label: calls.append(label))
    monkeypatch.setattr(scan, "check_grip_after_lift",
                        lambda _arm: calls.append("check"))
    monkeypatch.setattr(deposit, "ENABLE_TRAPEZOID_HELD_TRANSPORT", True)
    monkeypatch.setattr(deposit, "wait_at_hover_before_first_drop", None)
    monkeypatch.setattr(poses, "_BIN_HOVER_JOINTS", np.zeros(5))
    monkeypatch.setattr(poses, "_BIN_DROP_JOINTS", np.zeros(5))
    monkeypatch.setattr(poses, "_BIN_FOLDED_JOINTS", np.zeros(5))
    monkeypatch.setattr(poses, "_slow_load", False)
    monkeypatch.setattr(deposit, "HELD_TRANSPORT_SKIP_FOLD", True)
    monkeypatch.setattr(deposit, "held_return_poses", lambda arm, p: (np.zeros(5), None))
    monkeypatch.setattr(poses, "set_motion_load", lambda arm, name: None)
    monkeypatch.setattr(deposit.time, "sleep", lambda _s: None)
    arm = type("A", (), {"joints": lambda self: np.zeros(5), "load": "held"})()
    stages = [np.full(5, 0.1)] * 4
    assert deposit.trapezoid_held_transport(arm, np.zeros(5), stages)
    assert calls[:2] == ["+40mm 리프트", "check"]


class GripBus:
    def __init__(self, ticks):
        self.ticks = ticks

    def read(self, _id, item):
        return self.ticks if item == scan.omx_robot.ct.PRESENT_POSITION else 500


def test_lift_check_flags_a_pumpkin_closing_past_the_limit(monkeypatch):
    arm = type("A", (), {"grip_closed": 1900, "grip_open": 2700})()
    monkeypatch.setattr(scan, "normalized_gripper_value", lambda _a: 0.15)
    monkeypatch.setitem(scan._grip, "held", 2169)
    arm.bus = GripBus(2169 - 20)              # settled a little: keep carrying
    scan.check_grip_after_lift(arm)
    arm.bus = GripBus(2169 - scan.GRASP_LIFT_LOST_TICKS)
    with pytest.raises(scan.GraspLost):
        scan.check_grip_after_lift(arm)


def test_slip_mark_turns_the_rest_of_the_carry_slow(monkeypatch):
    loads = []
    arm = type("A", (), {"load": "held"})()
    monkeypatch.setattr(deposit.v2, "set_motion_load",
                        lambda a, name: loads.append(name) or setattr(a, "load", name))
    monkeypatch.setitem(scan._grip, "slipped", False)
    assert not deposit.slow_down_if_slipped(arm) and loads == []
    monkeypatch.setitem(scan._grip, "slipped", True)
    assert deposit.slow_down_if_slipped(arm) and deposit.slow_down_if_slipped(arm)
    assert loads == ["held_slow"]             # switched once
