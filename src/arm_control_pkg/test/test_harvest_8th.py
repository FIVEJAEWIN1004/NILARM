"""8th KSAM: green pumpkins go to the defect bin, ripe ones to the usual bin."""

import json
from types import SimpleNamespace

from omx_f.kinematics import Kinematics

import numpy as np
import pytest

from arm_control_pkg.pumpkin_harvest import harvest_8th as h8
from arm_control_pkg.pumpkin_harvest import harvest_action_server as server
from arm_control_pkg.pumpkin_harvest import (
    pumpkin_auto_scan_count_orange_harvest as scan,
    pumpkin_full_auto_orange_harvest_to_bin_v2 as v2,
    pumpkin_full_auto_orange_harvest_to_bin_v4 as v4,
    pumpkin_full_auto_orange_harvest_to_bin_v5 as v5,
)
from test_departure_signal_gate import (
    fake_track, install_fake_hardware, no_stdin,
)

ORANGE = [(0.10, 0.10), (0.20, -0.20)]
GREEN = [(0.15, 0.25), (0.25, -0.05)]  # one per side


def green_track(x, y):
    track = fake_track(x, y)
    detection = track.detections[0]
    detection.label, detection.orange_ratio, detection.green_ratio = (
        "GREEN", 0.0, 0.9)
    return track


@pytest.fixture
def defect_bin(tmp_path, monkeypatch):
    """Behind the robot like the field one: hover joint1 +181.1 deg, drop
    +179.9 deg."""
    data = json.loads(v2.BIN_POSE_PATH.read_text(encoding="utf-8"))
    data["hover"]["joints_rad"][0] = np.radians(181.1)
    data["drop"]["joints_rad"][0] = np.radians(179.9)
    path = tmp_path / "pumpkin_defect_bin_pose.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    monkeypatch.setattr(h8, "DEFECT_BIN_POSE_PATH", path)
    return data


def run_8th(monkeypatch, events, slow_from=7, display=None, feedback=None,
            before_harvest=None, leading_greens=1):
    # the field has 2 greens: 1 leading keeps one green after the ripe ones
    monkeypatch.setattr(h8, "LEADING_GREENS", leading_greens)
    install_fake_hardware(monkeypatch, events, [])
    no_stdin(monkeypatch)
    tracks = [fake_track(*xy) for xy in ORANGE] + [green_track(*xy) for xy in GREEN]
    monkeypatch.setattr(scan, "observe_angle", lambda _m, cap, *args: (
        list(tracks) if args[-2] == float(scan.SCAN_OFFSETS_DEG[0]) else [], cap))
    monkeypatch.setattr(v2, "SLOW_LOAD_FROM_PUMPKIN", slow_from)
    loads = []
    real = v2.harvest_one_direct

    def spy(arm, calibration, cluster, gripper, index, total):
        loads.append((cluster.label(), float(v2._BIN_HOVER_JOINTS[0]),
                      float(v2._BIN_FOLDED_JOINTS[0]),
                      0 < v2.SLOW_LOAD_FROM_PUMPKIN <= index,
                      cluster.y, v2._BIN_HOVER_JOINTS.copy(),
                      v2._BIN_DROP_JOINTS.copy(),
                      v2._BIN_SLOW_DROP_JOINTS.copy()))
        return real(arm, calibration, cluster, gripper, index, total)

    monkeypatch.setattr(v2, "harvest_one_direct", spy)
    result = h8.run_harvest(
        target_count=None, require_start_confirmation=False,
        require_harvest_confirmation=False,
        require_departure_confirmation=False, before_harvest=before_harvest,
        display_result_callback=None if display is None else display.append,
        feedback_callback=None if feedback is None else (
            lambda count, status: feedback.append((count, status, len(loads)))))
    return result, loads


def test_green_pumpkins_go_to_the_defect_bin(monkeypatch, defect_bin):
    events = []
    result, loads = run_8th(monkeypatch, events)

    assert result.harvested_count == 4 and result.detected_ripe_count == 4
    assert server._is_harvest_success(True, 1, 4, 4, 4)
    # the green nearest the scan's end first, then the ripe, then the other green
    assert [load[0] for load in loads] == ["GREEN", "ORANGE", "ORANGE", "GREEN"]
    for label, hover_j1, folded_j1, _slow, y, hover, drop, _slow_drop in loads:
        if label == "GREEN":  # its side of +-180, within the servo's reach
            assert np.degrees(hover_j1) == pytest.approx(179.9 if y > 0 else -178.9)
            # the taught hover, DEFECT_RELEASE_LOWER_M lower (same joint1/roll)
            kin = Kinematics()
            taught = np.asarray(defect_bin["hover"]["joints_rad"])
            dz = kin.forward(hover)[2] - kin.forward(taught)[2]
            assert dz == pytest.approx(-h8.DEFECT_RELEASE_LOWER_M, abs=5e-4)
            dr = (np.hypot(*kin.forward(hover)[:2])
                  - np.hypot(*kin.forward(taught)[:2]))
            assert dr == pytest.approx(-h8.DEFECT_RELEASE_INWARD_M, abs=5e-4)
            assert np.allclose(hover, drop)  # released at the hover
        else:
            assert abs(np.degrees(hover_j1)) < 150.0
        assert folded_j1 == pytest.approx(hover_j1)  # fold faces that bin
    assert [e[0] for e in events].count("open") == 4
    # ripe: released 25 mm above the taught drop (7th: 50 mm)
    monkeypatch.setattr(v2, "DROP_RAISE_M", h8.BIN_DROP_RAISE_M)
    expected_drop = v2.load_adjusted_bin_poses()[1]
    orange_drops = [load[6] for load in loads if load[0] == "ORANGE"]
    assert any(np.allclose(d, expected_drop) for d in orange_drops)
    monkeypatch.setattr(v2, "DROP_RAISE_M", 0.030)  # slow load: v5's 30 mm
    slow_drop = v2.load_adjusted_bin_poses()[1]
    assert any(np.allclose(load[7], slow_drop) for load in loads if load[0] == "ORANGE")
    # v5 is back to the 7th behaviour afterwards
    assert v5.BIN_DROP_RAISE_M == 0.050
    assert v5.COMPETITION_TITLE == "제7회 본선 출력"
    assert v2.harvest_one_direct.__name__ == "spy"


def test_slow_load_counts_ripe_only(monkeypatch, defect_bin):
    _result, loads = run_8th(monkeypatch, [], slow_from=2)

    assert [load[3] for load in loads if load[0] == "ORANGE"] == [False, True]
    # green: released at the hover, nothing to slow down
    assert [load[3] for load in loads if load[0] == "GREEN"] == [False, False]
    assert v2.SLOW_LOAD_FROM_PUMPKIN == 2


def test_missing_defect_bin_fails_before_the_arm_moves(monkeypatch, tmp_path):
    events = []
    install_fake_hardware(monkeypatch, events, ORANGE)
    monkeypatch.setattr(h8, "DEFECT_BIN_POSE_PATH", tmp_path / "none.json")
    with pytest.raises(FileNotFoundError, match="--defect"):
        h8.run_harvest(require_departure_confirmation=False)
    assert events == []


def test_green_retry_matches_only_a_green_pumpkin(monkeypatch):
    monkeypatch.setattr(h8, "_state", {"defect": True})
    orange = scan.PumpkinCluster(0.10, 0.10, [fake_track(0.10, 0.10).best_detection()])
    green = scan.PumpkinCluster(0.20, 0.10, [green_track(0.20, 0.10).best_detection()])

    match = h8.nearest_same_kind([orange, green], 0.10, 0.10, 0.30)

    assert match is green and isinstance(match, h8.DefectCluster)
    assert match.best_orange().label == "GREEN"


def test_joint1_limit_widened_to_reach_behind():
    arm = SimpleNamespace(
        soft_limits={"joint1": (-2.6, 2.6), "joint2": (-1.0, 1.0)},
        kin=SimpleNamespace(joint_limits={"joint1": (-2.6, 2.6)}))
    h8.widen_joint1_limit(arm)
    limit = np.radians(h8.DEFECT_JOINT1_LIMIT_DEG)
    assert arm.soft_limits["joint1"] == (-limit, limit)
    assert arm.kin.joint_limits["joint1"] == (-limit, limit)
    assert arm.soft_limits["joint2"] == (-1.0, 1.0)


def test_server_harvest_version_picks_the_module():
    assert server._harvest_module(8) is h8
    assert server._harvest_module(5) is v5


def test_main_starts_without_typed_word_or_enter(monkeypatch):
    calls = []
    monkeypatch.setattr(h8, "run_harvest", lambda **kw: calls.append(kw))
    monkeypatch.setattr("builtins.input", lambda *_a: pytest.fail("asked for input"))
    h8.main()
    assert calls == [{"target_count": None}]  # v5 defaults: no confirmations


def test_grasp_joint1_side_picks_the_defect_bin_side(monkeypatch, defect_bin):
    poses = h8.load_defect_bin_poses()
    folded = np.zeros(5)
    monkeypatch.setattr(h8, "_state", {
        "defect": True, "defect_poses": poses,
        "bins": {"orange": [None, None, folded]}})
    monkeypatch.setattr(v2, "_BIN_FOLDED_JOINTS", folded)
    for plus, expected in ((True, 179.9), (False, -178.9)):
        h8.select_bin_for_pumpkin(None, plus)
        assert np.degrees(v2._BIN_HOVER_JOINTS[0]) == pytest.approx(expected)
        assert v2._BIN_FOLDED_JOINTS[0] == v2._BIN_HOVER_JOINTS[0]
    assert folded[0] == 0.0  # the normal bin's fold is untouched


def test_orange_and_green_side_by_side_stay_two_pumpkins(monkeypatch):
    def track(xy, angle, colour):
        t = green_track(*xy) if colour == "GREEN" else fake_track(*xy)
        t.detections[0].commanded_offset_deg = float(angle)
        return t

    clusters = []
    h8.add_global_track_same_colour(clusters, track((0.20, 0.10), 70, "ORANGE"))
    h8.add_global_track_same_colour(clusters, track((0.23, 0.10), 100, "GREEN"))
    h8.add_global_track_same_colour(clusters, track((0.21, 0.10), 130, "ORANGE"))
    assert sorted(c.label() for c in clusters) == ["GREEN", "ORANGE"]
    assert [len(c.observations) for c in clusters] == [2, 1]


def test_grasp_turned_90_deg_about_the_tool_same_position(monkeypatch):
    from omx_f import OmxFollower
    from arm_control_pkg.pumpkin_harvest import (
        pumpkin_multiangle_approach_validation as multi)

    arm = OmxFollower()  # kinematics only, never connected
    folded = np.radians([-3.6, -51.9, 31.6, 70.2, -12.4])  # field camera pose
    pitch, roll = np.radians(83.0), np.radians(2.0)
    stages = [np.array([0.10, 0.20, z]) for z in (0.09, 0.05, 0.03, 0.01)]
    plain = multi.plan_fixed_pose_stages_from_folded_pose(
        arm, stages, folded, pitch, roll, bypass_high_delta_guard=True)
    monkeypatch.setattr(h8, "_state", {
        "plan": multi.plan_fixed_pose_stages_from_folded_pose})

    # guard on (first pumpkin from the folded pose): joint5's ~76 deg turn
    # must not reject it
    prealign, _d, turned, _ = h8.plan_with_grasp_roll(arm, stages, folded, pitch, roll)

    assert np.allclose(prealign[1:], plain[0][1:])  # the fold is not turned
    assert abs(np.degrees(prealign[0] - plain[0][0])) < 1.0  # (83 deg pitch)
    for a, b in zip(turned, plain[2]):
        assert np.degrees(a[4] - b[4]) == pytest.approx(h8.GRASP_ROLL_OFFSET_DEG, abs=2)
        assert np.allclose(arm.kin.forward(a)[:3], arm.kin.forward(b)[:3], atol=1e-3)


@pytest.mark.parametrize("start_j5, grasp_j5", [(-12.4, -88.0), (78.5, 92.0)])
def test_grasp_roll_side_turns_joint5_the_short_way(monkeypatch, start_j5, grasp_j5):
    from omx_f import OmxFollower
    from arm_control_pkg.pumpkin_harvest import (
        pumpkin_multiangle_approach_validation as multi)

    arm = OmxFollower()  # kinematics only, never connected
    # folded scan pose (-12.4) / the usual bin hover (+78.5), joint5 only differs
    start = np.radians([-3.6, -51.9, 31.6, 70.2, start_j5])
    monkeypatch.setattr(h8, "_state", {
        "plan": multi.plan_fixed_pose_stages_from_folded_pose})
    stages = h8.plan_with_grasp_roll(
        arm, [np.array([0.10, 0.20, z]) for z in (0.09, 0.05, 0.03, 0.01)],
        start, np.radians(83.0), np.radians(2.0), bypass_high_delta_guard=True)[2]
    assert np.degrees(stages[3][4]) == pytest.approx(grasp_j5, abs=2)
    assert abs(np.degrees(stages[0][4]) - start_j5) < 110  # never ~180


def test_nearest_green_then_ripe_then_greens_fastest_first(monkeypatch):
    def cluster(x, y, green):
        c = scan.PumpkinCluster(x, y, [])
        if green:
            h8.mark_defect(c)
        return c

    green_plus = cluster(-0.05, 0.2, True)    # az +104: nearest the arm (+120)
    green_minus = cluster(0.2, -0.2, True)    # az -45
    green_minus_far = cluster(-0.1, -0.2, True)  # az -117
    ripe_a = cluster(0.2, 0.05, False)        # az +14
    ripe_b = cluster(0.2, -0.1, False)        # az -27: nearest the bin (-24)
    poses = (np.radians([180.0, 0, 0, 0, 0]),) * 3
    monkeypatch.setattr(h8, "_state", {
        "prepare": lambda _a, _c, cl: list(cl), "defect_poses": poses})
    monkeypatch.setattr(v2, "_BIN_HOVER_JOINTS", np.radians([-24.0, 0, 0, 0, 0]))
    monkeypatch.setattr(h8, "LEADING_GREENS", 2)  # the knob (default 1: the flow tests)
    arm = SimpleNamespace(joints=lambda: np.radians([120.0, 0, 0, 0, 0]))
    order = h8.defect_ripe_defects(
        arm, None, [ripe_a, green_minus, ripe_b, green_plus, green_minus_far])
    # 2 greens first: +104 (nearest +120), then from its bin (+179.9) the
    # nearest other green without wrapping, -45; then the ripe from that
    # bin (-179.9): -27, then (bin -24) +14; then the last green -117
    assert order == [green_plus, green_minus, ripe_b, ripe_a, green_minus_far]


def test_green_transport_and_leaving_stay_folded_without_waits(
        monkeypatch, defect_bin):
    events = []
    moves = []
    real = h8.v4.move_on_profile
    monkeypatch.setattr(h8.v4, "move_on_profile",
                        lambda arm, q, d, label: moves.append(label) or real(arm, q, d, label))
    waits = []
    monkeypatch.setattr(h8.v4, "settle_after_arm_move",
                        lambda arm, q, sec: waits.append(sec))
    run_8th(monkeypatch, events)
    folded = [i for i, m in enumerate(moves) if m == "불량 적재함 방향 접힘"]
    # to the bin twice (lift -> fold -> folded at bin -> hover) and away
    # from it once, between the two greens
    assert [moves[i + 1] for i in folded].count("불량 적재함 상공") == 2
    away = [i for i in folded if moves[i - 1] == "적재함 상공 복귀"]
    assert len(away) == 1
    assert h8.v4.DIRECT_NEXT_TARGET_FROM_BIN_HOVER is True  # never turned off
    assert all(sec <= 0.3 for sec in waits) and len(waits) <= 1  # last park only



def test_8th_output_line_is_zone_ripe_defective(monkeypatch, defect_bin):
    shown = []
    run_8th(monkeypatch, [], display=shown)
    # ripe A (0.10, 0.10) / B (0.20, -0.20); green A (0.15, 0.25) / B (0.25, -0.05)
    assert shown == ["A-1-1 / B-1-1"]


def test_competition_line_format():
    def c(y):
        return scan.PumpkinCluster(0.1, y, [])

    assert h8.competition_line([c(0.1), c(0.2), c(-0.1)], [c(0.3), c(-0.2), c(-0.3)]) \
        == "A-2-1 / B-1-2"
    assert h8.competition_line([], []) == "A-0-0 / B-0-0"



def test_pinky_departs_after_the_last_ripe_then_greens_follow(monkeypatch, defect_bin):
    feedback = []
    result, loads = run_8th(monkeypatch, [], feedback=feedback)
    departures = [f for f in feedback if f[1] == "departure_ready"]
    # once, with the 2 ripe loaded, before the last green was started
    assert departures == [(2, "departure_ready", 3)]
    # once, at the last green one's release (Pinky's ⑫), after the departure
    done = [i for i, f in enumerate(feedback) if f[1] == "defect_done"]
    assert len(done) == 1 and done[0] > feedback.index(departures[0])
    assert feedback[done[0]][2] == 4  # during the 4th (last) load
    assert [load[0] for load in loads] == ["GREEN", "ORANGE", "ORANGE", "GREEN"]
    assert result.harvested_count == 4
    assert h8.v4.ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE is True  # restored


def test_last_ripe_skipped_pinky_still_departs_before_the_greens(monkeypatch, defect_bin):
    install_fake_hardware(monkeypatch, [], [])  # (run_8th installs it again)
    fake = scan.multi.plan_fixed_pose_stages_from_folded_pose

    def plan(arm, xyz_stages, *args, **kwargs):
        if abs(float(xyz_stages[0][0]) - 0.20) < 1e-6:  # ripe (0.20, -0.20): IK fails
            raise ValueError("unreachable")
        return fake(arm, xyz_stages, *args, **kwargs)

    real_install = install_fake_hardware

    def install_then_break(mp, events, pumpkins):
        real_install(mp, events, pumpkins)
        mp.setattr(scan.multi, "plan_fixed_pose_stages_from_folded_pose", plan)

    monkeypatch.setattr(__import__(__name__), "install_fake_hardware", install_then_break)
    feedback = []
    result, loads = run_8th(monkeypatch, [], feedback=feedback)
    departures = [f for f in feedback if f[1] == "departure_ready"]
    assert len(departures) == 1 and departures[0][0] == 1  # 1 ripe loaded
    last_green = len(loads) - 1 - [load[0] for load in loads][::-1].index("GREEN")
    assert departures[0][2] <= last_green + 1  # sent as the remaining greens start
    assert result.harvested_count == 3


def test_green_pumpkin_moves_use_accel_200_then_back(monkeypatch):
    written = []
    arm = SimpleNamespace(load="transit")
    arm.set_load = lambda name: (written.append((name, h8.v4.MOTION_LOADS[name][2])),
                                 setattr(arm, "load", name))
    saved = {n: h8.v4.MOTION_LOADS[n] for n in h8.DEFECT_MOVE_LOADS}
    monkeypatch.setattr(h8, "_state", {"loads": dict(saved)})
    h8.use_defect_loads(arm, True)
    assert {n: h8.v4.MOTION_LOADS[n][2] for n in h8.DEFECT_MOVE_LOADS} == {
        **{name: round(230 * h8.v4.POST_SCAN_SPEED_SCALE)
           for name in ("transit", "held", "held_plus")}, "descent": 60}
    assert written[-1] == ("transit", h8.DEFECT_LOAD_ACCELS["transit"])  # rewritten even with the same name
    h8.use_defect_loads(arm, False)
    assert {n: h8.v4.MOTION_LOADS[n] for n in h8.DEFECT_MOVE_LOADS} == saved
    assert written[-1] == ("transit", saved["transit"][2])


@pytest.mark.parametrize("where, expect_abs_offset", [("tangential", 90), ("radial", 0)])
def test_grasp_roll_turns_the_fingers_away_from_a_neighbour(monkeypatch, where, expect_abs_offset):
    from omx_f import OmxFollower
    from arm_control_pkg.pumpkin_harvest import (
        pumpkin_multiangle_approach_validation as multi)

    arm = OmxFollower()  # kinematics only, never connected
    target = np.array([0.10, 0.15])
    radial = target / np.linalg.norm(target)
    tangential = np.array([-radial[1], radial[0]])
    neighbour = target + 0.06 * (tangential if where == "tangential" else radial)
    monkeypatch.setattr(h8.v4, "field_obstacle_clusters",
                        lambda: [SimpleNamespace(x=neighbour[0], y=neighbour[1], observations=[])])
    monkeypatch.setattr(h8, "_state", {"plan": multi.plan_fixed_pose_stages_from_folded_pose})
    monkeypatch.setattr(h8.base, "MAX_LOWER_SINGLE_JOINT_CHANGE_DEG", h8.v4.DESCENT_GUARD_SINGLE_DEG)
    monkeypatch.setattr(h8.base, "MAX_LOWER_TOTAL_JOINT_CHANGE_DEG", h8.v4.DESCENT_GUARD_TOTAL_DEG)
    stages = [np.array([*target, z]) for z in (0.13, 0.04, 0.02, 0.01)]
    start = np.radians([-3.6, -51.9, 31.6, 70.2, -12.4])
    grasp = h8.plan_with_grasp_roll(arm, stages, start, np.radians(83.0), 0.0,
                                    bypass_high_delta_guard=True)[2][3]
    # fingers close along the tool's local y: tangential at roll 0, so a
    # sideways neighbour needs +-90 and one in line with the arm needs 0
    assert abs(abs(np.degrees(grasp[4])) - expect_abs_offset) < 1.0
    # to the neighbour's edge (default radius 25 mm): 60 mm centre - 25 mm
    assert h8.finger_clearance(arm, grasp, target, [(*neighbour, 0.025)]) >= 0.034


def test_no_neighbour_keeps_the_plus_minus_90_rule(monkeypatch):
    from omx_f import OmxFollower
    from arm_control_pkg.pumpkin_harvest import (
        pumpkin_multiangle_approach_validation as multi)

    arm = OmxFollower()
    monkeypatch.setattr(h8.v4, "field_obstacle_clusters",
                        lambda: [SimpleNamespace(x=0.5, y=0.5, observations=[])])  # far away
    monkeypatch.setattr(h8, "_state", {"plan": multi.plan_fixed_pose_stages_from_folded_pose})
    monkeypatch.setattr(h8.base, "MAX_LOWER_SINGLE_JOINT_CHANGE_DEG", h8.v4.DESCENT_GUARD_SINGLE_DEG)
    monkeypatch.setattr(h8.base, "MAX_LOWER_TOTAL_JOINT_CHANGE_DEG", h8.v4.DESCENT_GUARD_TOTAL_DEG)
    stages = [np.array([0.10, 0.15, z]) for z in (0.13, 0.04, 0.02, 0.01)]
    start = np.radians([-3.6, -51.9, 31.6, 70.2, -12.4])
    grasp = h8.plan_with_grasp_roll(arm, stages, start, np.radians(83.0), 0.0,
                                    bypass_high_delta_guard=True)[2][3]
    assert np.degrees(grasp[4]) == pytest.approx(-90.0, abs=1.0)



def test_neighbour_radius_from_the_measured_box_width():
    def det(width):
        return SimpleNamespace(diameter_m=width)

    assert h8.pumpkin_radius(SimpleNamespace(observations=[det(0.05), det(0.07), det(0.06)])) \
        == pytest.approx(0.03)
    assert h8.pumpkin_radius(SimpleNamespace(observations=[det(0.0)])) \
        == h8.GRASP_NEIGHBOR_DEFAULT_RADIUS_M  # unknown width


def test_a_bigger_neighbour_decides_the_roll(monkeypatch):
    from omx_f import OmxFollower
    from arm_control_pkg.pumpkin_harvest import (
        pumpkin_multiangle_approach_validation as multi)

    arm = OmxFollower()
    target = np.array([0.10, 0.15])
    radial = target / np.linalg.norm(target)
    tangential = np.array([-radial[1], radial[0]])
    small = target + 0.07 * tangential   # small pumpkin beside
    big = target + 0.07 * radial         # big pumpkin in line, same distance

    def cluster(xy, width):
        return SimpleNamespace(x=xy[0], y=xy[1], observations=[SimpleNamespace(diameter_m=width)])

    monkeypatch.setattr(h8.v4, "field_obstacle_clusters",
                        lambda: [cluster(small, 0.02), cluster(big, 0.08)])
    monkeypatch.setattr(h8, "_state", {"plan": multi.plan_fixed_pose_stages_from_folded_pose})
    monkeypatch.setattr(h8.base, "MAX_LOWER_SINGLE_JOINT_CHANGE_DEG", h8.v4.DESCENT_GUARD_SINGLE_DEG)
    monkeypatch.setattr(h8.base, "MAX_LOWER_TOTAL_JOINT_CHANGE_DEG", h8.v4.DESCENT_GUARD_TOTAL_DEG)
    stages = [np.array([*target, z]) for z in (0.13, 0.04, 0.02, 0.01)]
    start = np.radians([-3.6, -51.9, 31.6, 70.2, -12.4])
    grasp = h8.plan_with_grasp_roll(arm, stages, start, np.radians(83.0), 0.0,
                                    bypass_high_delta_guard=True)[2][3]
    # as points the two tie; as circles the big one is nearer: the fingers
    # turn tangential (roll ~0), away from it
    assert abs(np.degrees(grasp[4])) < 46.0


@pytest.mark.parametrize("defect, skipped", [(False, True), (True, False)])
def test_green_pumpkins_skip_the_80mm_joint_change_guard(monkeypatch, defect, skipped):
    big = np.radians([0.0, 70.0, 0.0, 0.0, 0.0])  # shoulder 70 deg > 65 limit
    plan = lambda *a, **k: (np.zeros(5), 0.0, [big, big, big, big], [])
    monkeypatch.setattr(h8, "_state", {"plan": plan, "defect": defect})
    monkeypatch.setattr(h8.v4, "field_obstacle_clusters", lambda: [])
    stages = [np.array([-0.09, -0.20, 0.08])]
    if skipped:
        with pytest.raises(ValueError, match="단일 관절 변화"):
            h8.plan_with_grasp_roll(None, stages, np.zeros(5), 0.0, 0.0)
    else:
        assert h8.plan_with_grasp_roll(None, stages, np.zeros(5), 0.0, 0.0)[2][0] is big


def test_touching_pumpkins_stay_neighbours_of_the_target(monkeypatch):
    target = scan.PumpkinCluster(0.0801, 0.1942, [])
    touching = [scan.PumpkinCluster(0.0870, 0.1448, []),   # 49.9 mm away
                scan.PumpkinCluster(0.0342, 0.1747, [])]   # 49.9 mm away
    monkeypatch.setattr(v2, "_field_clusters", [target, *touching])
    monkeypatch.setattr(v2, "_current_target", target)
    monkeypatch.setattr(v2, "_harvested", [])
    assert len(h8.grasp_neighbors((target.x, target.y))) == 2


def test_rescan_extras_add_greens_and_skip_ripe_after_departure(monkeypatch):
    green = green_track(0.30, 0.10)
    found = [scan.PumpkinCluster(0.30, 0.0, []), scan.PumpkinCluster(0.30, 0.10, [])]
    found[0].label = lambda: "ORANGE"
    found[0].best_orange = lambda: object()
    found[1].label = lambda: "GREEN"
    found[1].observations = [green.best_detection()]
    monkeypatch.setattr(v2, "_field_clusters", [])
    state = {"rescan_extras": scan.rescan_extras, "departure_sent": True,
             "ripe_left": set(), "defects_left": {1, 2}}
    monkeypatch.setattr(h8, "_state", state)
    extras = h8.rescan_extras_with_greens(found, [])
    assert extras == [found[1]] and isinstance(found[1], h8.DefectCluster)
    assert state["defects_left"] == {1, 2, id(found[1])} and v2._field_clusters == [found[1]]
    state["departure_sent"] = False                 # before departure: ripe joins
    assert h8.rescan_extras_with_greens(found[:1], []) == found[:1]
    assert id(found[0]) in state["ripe_left"]


def test_rescan_retry_match_pushed_away_is_not_an_extra_green(monkeypatch):
    # 2026-11-09: the missed green was pushed 47 mm; look_again now passes the
    # match as expected, so it is no extra green target.
    green = green_track(0.30, 0.10)
    match = scan.PumpkinCluster(-0.0350, -0.2085, [])
    match.label = lambda: "GREEN"
    match.observations = [green.best_detection()]
    monkeypatch.setattr(v2, "_field_clusters", [])
    state = {"rescan_extras": scan.rescan_extras, "departure_sent": True,
             "ripe_left": set(), "defects_left": set()}
    monkeypatch.setattr(h8, "_state", state)
    first_seen = scan.PumpkinCluster(0.0067, -0.1866, [])
    assert h8.rescan_extras_with_greens([match], [first_seen, match]) == []
    assert state["defects_left"] == set()


def test_defect_done_at_last_green_release_even_after_a_skipped_green(monkeypatch):
    # 2026-11-09: two missed greens were skipped (never loaded); the last
    # green's release must still send defect_done, not the end of the run.
    sent = []
    monkeypatch.setattr(scan, "emit_feedback", lambda cb, n, status: sent.append(status))
    skipped, last = object(), object()
    state = {"release": lambda *a, **k: None, "defect": True, "defect_done_sent": False,
             "defects_left": {id(skipped), id(last)}, "loaded": {"orange": 7, "defect": 4},
             "feedback": None}
    monkeypatch.setattr(h8, "_state", state)
    state["defects_left"].discard(id(skipped))    # its attempt started, then skipped
    state["defects_left"].discard(id(last))       # the last green's attempt
    h8.release_and_signal_last_defect(None, 0.5)
    assert sent == ["defect_done"]


def test_last_green_missed_twice_still_sends_defect_done_before_the_park(
        monkeypatch, defect_bin):
    # 2026-11-09: the last green one missed, retried, missed again -> skipped.
    # defect_done went out only with the result (after a slow ~8 s park).
    closes = {"n": 0}

    def missed(_arm):
        closes["n"] += 1
        return closes["n"] >= 4          # the 4th grasp (last green) and its retry

    monkeypatch.setattr(scan, "grasp_missed", missed)
    parks = []
    monkeypatch.setattr(scan, "park_arm", lambda _arm: parks.append(
        h8.v4._last_pumpkin_cleanup_completed))
    feedback = []
    result, _loads = run_8th(monkeypatch, [], feedback=feedback)
    statuses = [f[1] for f in feedback]
    assert result.harvested_count == 3
    assert statuses.count("defect_done") == 1
    assert statuses.index("defect_done") < statuses.index("failed")  # before the end
    assert parks == [True]                                         # fast final park


def test_only_green_pumpkins_are_grasped_2mm_lower(monkeypatch):
    def original(cluster):
        return "obs", {"planned_grasp_z": 0.020,
                       "xyz_stages": [np.array([0.1, 0.1, 0.10])]}, -60

    monkeypatch.setattr(h8, "_state", {"corrected_target": original})
    orange = scan.PumpkinCluster(0.10, 0.10, [fake_track(0.10, 0.10).best_detection()])
    green = scan.PumpkinCluster(0.20, 0.10, [green_track(0.20, 0.10).best_detection()])
    h8.mark_defect(green)
    _o, ripe, _a = h8.corrected_target_lower_for_defects(orange)
    _o, low, angle = h8.corrected_target_lower_for_defects(green)
    assert ripe["planned_grasp_z"] == pytest.approx(0.020)
    assert low["planned_grasp_z"] == pytest.approx(0.018)
    assert low["xyz_stages"][0][2] == pytest.approx(0.098) and angle == -60


@pytest.mark.parametrize("loaded, turns", [(5, False), (6, True)])
def test_tall_defect_pile_parks_up_turn_then_down(monkeypatch, loaded, turns):
    hover = np.radians([-178.0, -20.0, 10.0, 90.0, 0.0])
    arm = SimpleNamespace(joints=lambda: moves[-1][1] if moves else hover)
    moves, parked = [], []
    monkeypatch.setattr(v2, "_BIN_HOVER_JOINTS", hover)
    monkeypatch.setattr(v2, "set_motion_load", lambda *_a: None)
    monkeypatch.setattr(v4, "raised_pose", lambda _arm, q, dz: q + [0, -0.1, 0, 0, 0])
    monkeypatch.setattr(v4, "move_on_profile",
                        lambda _arm, q, _d, label: moves.append((label, np.asarray(q))))
    monkeypatch.setattr(v4, "_direct_last_park_pending", False)
    monkeypatch.setattr(h8, "_state", {
        "after_defect": True, "loaded": {"defect": loaded},
        "park": lambda a: parked.append(np.asarray(a.joints()))})
    h8.park_over_defect_pile(arm)
    assert len(parked) == 1
    if not turns:
        assert moves == []
        return
    assert [label for label, _q in moves] == ["불량 적재함 위로", "위에서 회전"]
    up, turned = moves[0][1], moves[1][1]
    assert up[0] == pytest.approx(hover[0]) and up[1] < hover[1]  # up, same joint1
    assert turned[0] == pytest.approx(scan.omx_robot.FOLDED[0])
    assert np.allclose(turned[1:], up[1:])  # turned at that height
    assert np.allclose(parked[0], turned)  # park (down) starts from there


def test_a_first_green_skips_the_pinky_wait_and_the_ripe_path(monkeypatch, defect_bin):
    moves, gate_at = [], []
    real = h8.v4.move_on_profile
    monkeypatch.setattr(h8.v4, "move_on_profile",
                        lambda arm, q, d, label: moves.append(label) or real(arm, q, d, label))
    loads_box = {}

    def gate():
        gate_at.append((len(loads_box["loads"]), list(moves)))
        return True

    orig_spy = v2.harvest_one_direct
    loads = loads_box["loads"] = []

    def spy(arm, calibration, cluster, gripper, index, total):
        loads.append(cluster.label())
        return orig_spy(arm, calibration, cluster, gripper, index, total)

    monkeypatch.setattr(v2, "harvest_one_direct", spy)
    result, _ = run_8th(monkeypatch, [], before_harvest=gate)
    assert loads[0] == "GREEN"
    # waited once, holding the first ripe one (2nd pumpkin) at the bin hover
    assert len(gate_at) == 1 and gate_at[0][0] == 2
    first_green = gate_at[0][1]
    assert "플러스 중간 자세" not in first_green[:first_green.index("불량 적재함 상공")]
    assert result.harvested_count == 4


def test_scan_overlaps_each_views_detection_with_the_next_move(monkeypatch, defect_bin):
    import threading
    install_fake_hardware(monkeypatch, [], [])
    no_stdin(monkeypatch)
    tracks = [fake_track(*xy) for xy in ORANGE] + [green_track(*xy) for xy in GREEN]
    views = [float(v) for v in scan.SCAN_OFFSETS_DEG]
    captured = {v: threading.Event() for v in views}
    overlapped = []

    def capture(cap, deg):
        captured[deg].set()
        return ["frame"], cap

    def detect(_model, frames, _cal, _res, deg, _measured):
        later = views[views.index(deg) + 1:]
        # a view's detection still runs while the next view is captured
        # (sequential: that capture could only come after this returns)
        overlapped.append(not later or captured[later[0]].wait(2.0))
        return (list(tracks) if deg == views[0] else []), None

    monkeypatch.setattr(scan, "capture_angle", capture)
    monkeypatch.setattr(scan, "detect_angle", detect)
    monkeypatch.setattr(scan, "show_scan_display", lambda _d: None)
    monkeypatch.setattr(scan, "observe_angle", scan._observe_angle)  # the real one
    result = h8.run_harvest(
        target_count=None, require_start_confirmation=False,
        require_harvest_confirmation=False, require_departure_confirmation=False)
    assert overlapped == [True] * len(views)
    assert result.harvested_count == 4


def test_two_greens_first_then_the_pinky_wait_at_the_first_ripe(monkeypatch, defect_bin):
    gate_at, loads_box = [], {"loads": []}
    orig = v2.harvest_one_direct

    def spy(arm, calibration, cluster, gripper, index, total):
        loads_box["loads"].append(cluster.label())
        return orig(arm, calibration, cluster, gripper, index, total)

    monkeypatch.setattr(v2, "harvest_one_direct", spy)
    result, _ = run_8th(monkeypatch, [], leading_greens=2,
                        before_harvest=lambda: gate_at.append(len(loads_box["loads"])) or True)
    assert loads_box["loads"] == ["GREEN", "GREEN", "ORANGE", "ORANGE"]
    assert gate_at == [3]  # waited once, holding the first ripe one
    assert result.harvested_count == 4
