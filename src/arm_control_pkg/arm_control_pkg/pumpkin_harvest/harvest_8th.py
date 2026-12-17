#!/usr/bin/env python3
"""8th KSAM: the verified v5 flow, plus green (defective) pumpkins into the
defect bin.

Ripe (ORANGE) pumpkins go to the usual bin (pumpkin_new_bin_pose.json), green
ones to the defect bin (pumpkin_defect_bin_pose.json, taught with
``python3 -m arm_control_pkg.pumpkin_harvest.tools.pumpkin_new_bin_pose_teach
--defect``), hover then drop like the usual bin. It sits behind the robot
(joint1 ~180 deg), so joint1's soft limit is widened to
DEFECT_JOINT1_LIMIT_DEG for these runs, and the bin is reached on the
pumpkin's side: the joint1 sign at the grasp picks +180 or -180, so the
held pumpkin never swings round through the front. Order: the green
pumpkins (LEADING_GREENS) nearest the arm's pose at the scan's end, then every ripe one, then
the other green ones, each group fastest first (least joint1 turn from the
last bin). Near the defect bin the arm
moves only folded: to it lift -> fold -> rotate folded to the bin -> hover
(release there: no descent), away from it one trapezoid from hover to the fold at the bin, then
the next pumpkin (the direct hover move swept into the bin's wall). No
extra settle or gripper wait. Views are merged only within one colour: an orange and a
green pumpkin side by side never become one pumpkin. The gripper grasps
turned GRASP_ROLL_OFFSET_DEG about its own axis (joint5), so its fingers no
longer hit the stem on top while going down. No typed start word and no
Enter: the run starts and harvests at once. Pinky departs once the ripe
ones are all loaded (send_departure_after_ripe); the green ones go into the
defect bin after that, and at the last one's release defect_done tells Pinky
to run ⑫. Everything else (scan, grasp, speeds, pre-scan) is
v5 unchanged; v5 stays the 7th version.

    python3 -m arm_control_pkg.pumpkin_harvest.harvest_8th
"""

from __future__ import annotations

import json
import math
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import pumpkin_auto_scan_count_orange_harvest as scan
from . import pumpkin_detected_approach_validation as base
from . import pumpkin_full_auto_orange_harvest_to_bin_v2 as v2
from . import pumpkin_full_auto_orange_harvest_to_bin_v4 as v4
from . import pumpkin_full_auto_orange_harvest_to_bin_v5 as v5


DEFECT_BIN_POSE_PATH = Path(__file__).with_name("pumpkin_defect_bin_pose.json")
COMPETITION_TITLE = "제8회 본선 출력"
# Ripe pumpkins are released this far above the taught drop pose (v5 / 7th:
# 50 mm; 8th 40 -> 25 mm on 2026-11-07). The slow load from the 7th one
# stays v5's 30 mm.
BIN_DROP_RAISE_M = 0.025
# omx_f's own joint1 limit is +-150 deg (joint1 is in extended-position mode;
# the servo's 0..4095 ticks still cap a command at about +-180 deg, so a
# defect bin pose is clamped to +-DEFECT_JOINT1_REACH_DEG).
DEFECT_JOINT1_LIMIT_DEG = 181.0
DEFECT_JOINT1_REACH_DEG = 179.9
# The defect bin release pose (= where the arm goes and opens) is the taught
# hover moved down this much (IK, same joint1). 0 = the taught hover.
DEFECT_RELEASE_LOWER_M = 0.010
# ... and this much horizontally toward the arm base (2026-11-10: 15 mm, then 5 mm back out -> 10 mm).
DEFECT_RELEASE_INWARD_M = 0.010
# Added to a green (defect) pumpkin's grasp height and its approach stages
# (2026-11-10, user: green ones 2 mm more, on top of the all-grasp -2 mm).
DEFECT_GRASP_Z_OFFSET_M = -0.002
# With DEFECT_PILE_COUNT or more green pumpkins in the defect bin they stick
# out of it, and the final park (one move from the bin hover to FOLDED) hit
# them. Then the park goes: up DEFECT_PILE_RISE_M at the bin -> joint1 turned
# to FOLDED's at that height -> down into FOLDED (2026-11-10, user).
DEFECT_PILE_COUNT = 6
DEFECT_PILE_RISE_M = 0.050
# Wrist roll added at the +80/+30/+15 mm approach and the grasp (joint5;
# the tool position is unchanged). Turned in the move to +80 mm and back in
# the fold after the lift. The gripper is symmetric, so this or this + 180
# (joint5 about -88 or +92 deg), whichever turns joint5 less from where the
# arm starts: -88 from the folded scan pose (-12), +92 from the usual bin
# hover (+78).
GRASP_ROLL_OFFSET_DEG = -90.0
# Green pumpkins only: the empty arm's move to it, its carry to the defect
# bin and the fold away from there run at this acceleration (ripe ones keep
# v4's TRANSIT_ACCEL / PLUS_SIDE_HELD_ACCEL).
DEFECT_MOVE_ACCEL = 230  # 2026-11-07: 200 -> 230
# ... and its last 30 mm down to the grasp ("descent"; ripe: v4's 80).
DEFECT_FINAL_DESCENT_ACCEL = 60
DEFECT_LOAD_ACCELS = {  # x v4.POST_SCAN_SPEED_SCALE like the ripe ones (2026-11-10)
    **{name: round(DEFECT_MOVE_ACCEL * v4.POST_SCAN_SPEED_SCALE)
       for name in ("transit", "held", "held_plus")},
    "descent": DEFECT_FINAL_DESCENT_ACCEL}  # the descent to grasp: not scaled
DEFECT_MOVE_LOADS = tuple(DEFECT_LOAD_ACCELS)

_state: dict = {}


class DefectCluster(scan.PumpkinCluster):
    """A GREEN cluster harvested like a ripe one: best_orange() (the grasp
    observation everywhere in scan/v2/v4) is its GREEN view nearest the
    middle of the calibration box, as for ripe ones."""

    def best_orange(self):
        greens = [d for d in self.observations if d.label == "GREEN"]
        return max(
            greens,
            key=lambda d: (d.image_margin_px, d.green_ratio, d.confidence),
            default=None,
        )


def mark_defect(cluster) -> None:
    # In place: v2/v4 track targets by identity (plans, harvested, field map).
    cluster.__class__ = DefectCluster


def load_defect_bin_poses():
    """(hover, drop, slow drop) of the defect bin: all its taught hover
    DEFECT_RELEASE_LOWER_M lower. The gripper opens there (no descent); the
    taught drop is unused."""
    if not DEFECT_BIN_POSE_PATH.is_file():
        raise FileNotFoundError(
            f"불량 적재함 자세 파일이 없습니다: {DEFECT_BIN_POSE_PATH}\n"
            "먼저 python3 -m arm_control_pkg.pumpkin_harvest.tools."
            "pumpkin_new_bin_pose_teach --defect 에서 SAVE까지 완료하세요."
        )
    data = json.loads(DEFECT_BIN_POSE_PATH.read_text(encoding="utf-8"))
    hover = v2.checked_vector(
        data.get("hover", {}).get("joints_rad"), 5, "hover.joints_rad")
    if DEFECT_RELEASE_LOWER_M > 0.0 or DEFECT_RELEASE_INWARD_M > 0.0:
        from omx_f.kinematics import Kinematics
        kin = Kinematics()
        x, y = np.asarray(kin.forward(hover), dtype=float)[:2]
        r = math.hypot(x, y) or 1.0
        lowered = v4.shifted_pose(
            SimpleNamespace(kin=kin), hover,
            (-DEFECT_RELEASE_INWARD_M * x / r, -DEFECT_RELEASE_INWARD_M * y / r,
             -DEFECT_RELEASE_LOWER_M), keep_joint1=True,
            pitch_offsets_deg=v4.RAISE_PITCH_OFFSETS_DEG)
        if lowered is None:
            raise ValueError("불량 적재함 놓는 위치를 "
                             f"{DEFECT_RELEASE_LOWER_M * 1000:.0f}mm 낮추고 "
                             f"{DEFECT_RELEASE_INWARD_M * 1000:.0f}mm 당길 수 없습니다.")
        hover = lowered
    return hover, hover.copy(), hover.copy()


def corrected_target_lower_for_defects(cluster):
    """v2.corrected_target_for_cluster, DEFECT_GRASP_Z_OFFSET_M added to a
    green pumpkin's grasp z and approach stages."""
    observation, target, angle = _state["corrected_target"](cluster)
    if isinstance(cluster, DefectCluster) and DEFECT_GRASP_Z_OFFSET_M:
        target = dict(target)
        target["planned_grasp_z"] = (
            float(target["planned_grasp_z"]) + DEFECT_GRASP_Z_OFFSET_M)
        target["xyz_stages"] = [
            np.asarray(stage, dtype=float) + (0.0, 0.0, DEFECT_GRASP_Z_OFFSET_M)
            for stage in target["xyz_stages"]]
    return observation, target, angle


def park_over_defect_pile(arm) -> None:
    """scan.park_arm (v4.park_at_target_speed); after a green pumpkin with the defect bin
    holding DEFECT_PILE_COUNT or more: rise, turn, then park from above."""
    hover = v2._BIN_HOVER_JOINTS
    current = np.asarray(arm.joints(), dtype=float)
    if (_state.get("after_defect") and hover is not None
            and _state["loaded"]["defect"] >= DEFECT_PILE_COUNT
            and np.allclose(current, hover, atol=math.radians(5.0))):
        print(f"[불량 적재함 정리] {_state['loaded']['defect']}개 적재: "
              f"{DEFECT_PILE_RISE_M * 1000:.0f}mm 올린 뒤 돌려서 위에서 접습니다.")
        raised = v4.raised_pose(arm, current, DEFECT_PILE_RISE_M)
        if raised is None:  # out of reach: turn at the hover height
            raised = current.copy()
        turned = raised.copy()
        turned[0] = float(scan.omx_robot.FOLDED[0])
        v2.set_motion_load(arm, v4.FINAL_PARK_LOAD or "transit")  # the slow cleanup
        for label, target in (("불량 적재함 위로", raised), ("위에서 회전", turned)):
            v4.move_on_profile(arm, target, v2.duration_for_target_joint_speed(
                np.asarray(arm.joints(), dtype=float), target, min_duration=0.3),
                label)
        if v4._direct_last_park_pending:  # its duration was for the hover move
            v4._direct_last_park_duration = v2.duration_for_target_joint_speed(
                np.asarray(arm.joints(), dtype=float), scan.omx_robot.FOLDED,
                min_duration=v4.PARK_MIN_DURATION_SEC)
    _state["park"](arm)


def defect_bin_poses(poses, plus: bool):
    """The defect bin poses with joint1 on the pumpkin's side, within reach."""
    reach = math.radians(DEFECT_JOINT1_REACH_DEG)
    out = []
    for pose in poses:
        pose = np.asarray(pose, dtype=float).copy()
        if plus:
            pose[0] = min(pose[0] % math.tau, reach)
        else:
            pose[0] = max(-((-pose[0]) % math.tau), -reach)
        out.append(pose)
    return tuple(out)


def widen_joint1_limit(arm) -> None:
    limit = math.radians(DEFECT_JOINT1_LIMIT_DEG)
    for limits in (getattr(arm, "soft_limits", None),
                   getattr(getattr(arm, "kin", None), "joint_limits", None)):
        if isinstance(limits, dict) and "joint1" in limits:
            lo, hi = limits["joint1"]
            limits["joint1"] = (min(lo, -limit), max(hi, limit))


def competition_line(ripe, defects) -> str:
    """8th KSAM output: [zone]-[ripe]-[defective], e.g. A-2-1 / B-1-2
    (zones as v5: A = +Y, B = -Y)."""
    def count(clusters, zone):
        return sum(v5.zone_for_cluster(c) == zone for c in clusters)

    return " / ".join(f"{zone}-{count(ripe, zone)}-{count(defects, zone)}"
                      for zone in ("A", "B"))


def summary_with_defects(clusters, require_confirmation=False,
                         display_result_callback=None):
    """v5's summary with the 8th output line (A-ripe-defective / B-...) on
    the screen and the LCD, then green pumpkins as targets too."""
    ripe = v2._ORIGINAL_PRINT_SUMMARY(clusters)
    v2.record_field(clusters)  # v4's map-aware fold skip / path checks
    counts = Counter(cluster.label() for cluster in clusters)
    defects = [c for c in clusters if c.label() == "GREEN"]
    print("\n========== Pumpkin Count ==========")
    print(f"Orange Pumpkin - {counts['ORANGE']}")
    print(f"Green Pumpkin - {counts['GREEN']}")
    if counts["UNKNOWN"]:
        print(f"Unknown Pumpkin - {counts['UNKNOWN']}")
    print("===================================")
    display_result = competition_line(ripe, defects)
    print(f"\n========== {COMPETITION_TITLE} ==========")
    print(display_result)
    print("======================================")
    if display_result_callback is not None:
        try:
            display_result_callback(display_result)
        except Exception as error:
            print(f"[경고] LCD 결과 publish 실패(수확은 계속): {error}")
    for cluster in defects:
        mark_defect(cluster)
    print(f"익은 과실 → 적재함: {len(ripe)}개 / "
          f"불량(초록) 과실 → 불량 적재함: {len(defects)}개")
    targets = ripe + defects
    return targets  # no Enter: the harvest starts right away


def nearest_same_kind(clusters, x, y, max_distance_m, pending=()):
    """Missed-grasp retry: a green target is matched only to a green pumpkin."""
    if not _state["defect"]:
        return _state["nearest"](clusters, x, y, max_distance_m, pending)
    best, best_distance = None, float(max_distance_m)
    for cluster in clusters:
        if cluster.label() != "GREEN":
            continue
        if any(math.hypot(cluster.x - other.x, cluster.y - other.y)
               <= scan.DUPLICATE_DISTANCE_M for other in pending):
            continue
        distance = math.hypot(cluster.x - x, cluster.y - y)
        if distance <= best_distance:
            best, best_distance = cluster, distance
    if best is not None:
        mark_defect(best)
    return best


# Neighbour-aware wrist roll (bin-picking style, 2026-11-07): with other
# pumpkins within GRASP_NEIGHBOR_RADIUS_M of the target, try the calibration
# roll + each of GRASP_ROLL_CANDIDATES_DEG and take the one whose two open
# finger pads (GRASP_FINGER_HALF_SPAN_M either side of the target along the
# tool's local y axis, the fingers' closing axis: tangential at roll 0) stay
# farthest from them (ties: less joint5 turn). None near: GRASP_ROLL_OFFSET_DEG
# or +180 as before. Tune the span to the real open fingers.
GRASP_NEIGHBOR_RADIUS_M = 0.12
GRASP_SELF_RADIUS_M = 0.03      # closer than this = the target itself
# The fingers open to the fixed start width, around the target pumpkin: their
# pads sit beyond its edge (~35 mm radius), not 30 mm in. At 30 mm the rolls
# scored nearly alike and +60/+75 beat 90 by 1 mm while hitting the neighbour
# on the field (2026-11-09). Measured: 73 mm between the open tips (inside)
# -> 36.5 mm, + ~5 mm for the finger's own thickness (its outer face hits).
GRASP_FINGER_HALF_SPAN_M = 0.042
GRASP_ROLL_CANDIDATES_DEG = tuple(range(-90, 91, 15))
# Neighbours are circles (2026-11-07): the clearance is to their edge, their
# radius half the median box width measured at the scan (Detection.diameter_m),
# else this default.
GRASP_NEIGHBOR_DEFAULT_RADIUS_M = 0.025


def pumpkin_radius(cluster) -> float:
    widths = [float(getattr(d, "diameter_m", 0.0)) for d in getattr(cluster, "observations", [])]
    widths = [w for w in widths if w > 0.0]
    return 0.5 * float(np.median(widths)) if widths else GRASP_NEIGHBOR_DEFAULT_RADIUS_M


def grasp_neighbors(target_xy):
    """(x, y, radius) of the other pumpkins still on the field near the target."""
    tx, ty = (float(v) for v in target_xy)
    return [(c.x, c.y, pumpkin_radius(c)) for c in v4.field_obstacle_clusters()
            if GRASP_SELF_RADIUS_M < math.hypot(c.x - tx, c.y - ty) <= GRASP_NEIGHBOR_RADIUS_M]


def finger_clearance(arm, q, target_xy, neighbors) -> float:
    """Smallest XY distance from the two open finger pads at grasp pose q
    to the neighbours' edges ((x, y, radius); inf if the closing axis is
    vertical / no frame)."""
    from omx_f import kinematics as omx_kinematics
    kin = getattr(arm, "kin", None)
    robot = getattr(kin, "robot", None)
    if robot is None:
        return math.inf
    kin._set(q)
    axis = np.asarray(robot.get_T_world_frame(omx_kinematics.TOOL_FRAME))[:2, 1]
    norm = float(np.hypot(*axis))
    if norm < 1e-6:
        return math.inf
    axis = axis / norm
    target = np.asarray(target_xy, dtype=float)
    pads = (target + GRASP_FINGER_HALF_SPAN_M * axis,
            target - GRASP_FINGER_HALF_SPAN_M * axis)
    return min(float(np.hypot(pad[0] - n[0], pad[1] - n[1])) - float(n[2])
               for pad in pads for n in neighbors)


def plan_with_grasp_roll(arm, xyz_stages, current_joints, pitch_rad, roll_rad,
                         *, bypass_high_delta_guard=False):
    """multi.plan_fixed_pose_stages_from_folded_pose at the grasp roll: the
    neighbour-aware one (see GRASP_NEIGHBOR_RADIUS_M) or, with nobody near,
    the one of +-90 that turns joint5 less. Its +80 mm joint-change guard
    skips joint5: that turn is this roll."""
    start_j5 = float(np.asarray(current_joints, dtype=float)[4])
    target_xy = np.asarray(xyz_stages[-1], dtype=float)[:2]
    neighbors = grasp_neighbors(target_xy)
    offsets = (GRASP_ROLL_CANDIDATES_DEG if neighbors
               else (GRASP_ROLL_OFFSET_DEG, GRASP_ROLL_OFFSET_DEG + 180.0))
    results, error = [], None
    for offset in offsets:
        offset = math.degrees(math.remainder(math.radians(offset), math.tau))
        try:
            results.append((offset, _state["plan"](
                arm, xyz_stages, current_joints, pitch_rad,
                float(roll_rad) + math.radians(offset),
                bypass_high_delta_guard=True)))
        except (ValueError, RuntimeError) as failed:
            error = failed
    if not results:
        raise error

    def turn(item):
        return abs(float(item[1][2][0][4]) - start_j5)

    if neighbors:
        scored = [(round(finger_clearance(arm, r[2][3], target_xy, neighbors), 3),
                   -turn((o, r)), o, r) for o, r in results]
        clearance, _t, offset, result = max(scored, key=lambda s: (s[0], s[1]))
        key = (round(float(target_xy[0]), 3), round(float(target_xy[1]), 3), offset)
        if _state.get("roll_log") != key:
            _state["roll_log"] = key
            print(f"[집기 각도] 이웃 {len(neighbors)}개: 손목 {offset:+.0f}도, "
                  f"손가락-이웃 표면 최소 {clearance * 1000:.0f}mm")
    else:
        result = min(results, key=turn)[1]
    # Green ones start from the defect bin's fold (never v4's direct hover,
    # which skips this guard) and the move is a speed-capped trapezoid: the
    # guard only dropped far green pumpkins (69.6 deg at r 0.22 m, 2026-11-09).
    if not bypass_high_delta_guard and not _state.get("defect"):
        prealign, _delta, stages, _deltas = result
        change = np.abs(np.degrees(np.asarray(stages[0]) - prealign))[:4]
        if float(change.max()) > base.MAX_HIGH_SINGLE_JOINT_CHANGE_DEG:
            raise ValueError(f"80mm 접근 단일 관절 변화 {change.max():.1f}도")
        if float(change.sum()) > base.MAX_HIGH_TOTAL_JOINT_CHANGE_DEG:
            raise ValueError(f"80mm 접근 전체 관절 변화 {change.sum():.1f}도")
    return result


def colours_clash(a: str, b: str) -> bool:
    return {a, b} == {"ORANGE", "GREEN"}


def add_global_track_same_colour(clusters, track) -> None:
    """v2.add_global_track_one_to_one, never merging ORANGE with GREEN."""
    angle = v2.track_view_angle(track)
    label = track.label()
    nearest = v2.spatial_tracking.nearest_within(
        clusters,
        (track.x, track.y),
        scan.DUPLICATE_DISTANCE_M,
        eligible=lambda cluster: (
            not v2.cluster_has_view_angle(cluster, angle)
            and not colours_clash(cluster.label(), label)),
    )
    if nearest is not None:
        nearest.add_view(track)
        return
    clusters.append(scan.PumpkinCluster(
        x=track.x, y=track.y, observations=[track.best_detection()]))


def azimuth(cluster) -> float:
    """~ the IK joint1 at this pumpkin."""
    return math.atan2(float(cluster.y), float(cluster.x))


def bin_joint1(cluster) -> float:
    """joint1 of the bin this pumpkin goes to (where the arm is after it)."""
    if isinstance(cluster, DefectCluster) and _state.get("defect_poses"):
        return float(defect_bin_poses(_state["defect_poses"],
                                      float(cluster.y) >= 0.0)[0][0])
    hover = v2._BIN_HOVER_JOINTS
    return 0.0 if hover is None else float(hover[0])


def nearest_first(group, joint1: float):
    """Fastest order: each next pumpkin the least joint1 turn from where the
    arm is (the previous one's bin). Returns (order, joint1 after)."""
    left, out = list(group), []
    while left:
        pick = min(left, key=lambda c: abs(azimuth(c) - joint1))
        left.remove(pick)
        out.append(pick)
        joint1 = bin_joint1(pick)
    return out, joint1


# Green pumpkins loaded before the ripe ones.
LEADING_GREENS = 1  # 2026-11-10: 1 -> 2 -> 1 (user: 1 is better)


def defect_ripe_defects(arm, calibration, clusters):
    """2026-11-10 (user): LEADING_GREENS green pumpkins first (the one
    nearest the scan's end pose, then the next nearest), then every ripe
    one, then the other green ones; each group in the fastest order
    (nearest_first), no more safety reordering."""
    ordered = _state["prepare"](arm, calibration, clusters)  # reachable ones
    ripe = [c for c in ordered if not isinstance(c, DefectCluster)]
    greens = [c for c in ordered if isinstance(c, DefectCluster)]
    _state["ripe_left"] = {id(c) for c in ripe}  # see send_departure_after_ripe
    _state["defects_left"] = {id(c) for c in greens}  # see release_and_signal_last_defect
    joint1 = float(np.asarray(arm.joints(), dtype=float)[0])
    first, joint1 = nearest_first(greens, joint1)
    first = first[:LEADING_GREENS]
    ripe, joint1 = nearest_first(ripe, bin_joint1(first[-1]) if first else joint1)
    rest, _ = nearest_first([c for c in greens if c not in first], joint1)
    order = first + ripe + rest
    print("[수확 순서] " + " → ".join(
        f"{'불량' if isinstance(c, DefectCluster) else '익음'}"
        f"({c.x:+.2f},{c.y:+.2f})" for c in order))
    return order


def fold_away_from_defect_bin(arm) -> None:
    """After a green pumpkin (arm left at the defect bin hover for v4's
    direct next move): one trapezoid to the fold at the bin first; the next
    approach then starts folded."""
    if not (_state["after_defect"] and v4._direct_hover_pending):
        return
    v4.move_on_profile(arm, v2._BIN_FOLDED_JOINTS, v2.duration_for_target_joint_speed(
        np.asarray(arm.joints(), dtype=float), v2._BIN_FOLDED_JOINTS,
        min_duration=0.3), "불량 적재함 방향 접힘")
    v4._direct_hover_pending = False


def held_transport_folded_to_defect_bin(arm, prealign, joints_stages) -> bool:
    """v4.trapezoid_held_transport; a green pumpkin always goes lift -> fold
    -> folded at the bin's joint1 -> hover (-> drop): no unfolded swing."""
    if not _state["defect"] or not v4.ENABLE_TRAPEZOID_HELD_TRANSPORT:
        return _state["held_transport"](arm, prealign, joints_stages)
    plus30, plus80 = (np.asarray(joints_stages[i], dtype=float) for i in (1, 0))
    fold, _hover_up = v2.held_return_poses(arm, prealign)
    path = [
        ("+40mm 리프트", plus30 + v2.lift_via_ratio() * (plus80 - plus30)),
        ("수확 방향 접힘", fold),
        ("불량 적재함 방향 접힘", v2._BIN_FOLDED_JOINTS),
        ("불량 적재함 상공", v2._BIN_HOVER_JOINTS),  # = its drop: release here
    ]
    for label, target in path:
        if label != "+40mm 리프트":
            v4.slow_down_if_slipped(arm)
        v4.move_on_profile(arm, target, v2.duration_for_target_joint_speed(
            np.asarray(arm.joints(), dtype=float), target, min_duration=0.3),
            label)
        if label == "+40mm 리프트":
            scan.check_grip_after_lift(arm)  # slipping out: GraspLost
    return True


def select_bin_for_pumpkin(arm, plus: bool) -> None:
    """At the grasp (v2 passes joint1 > 0): a green pumpkin's defect bin
    poses on that side; a ripe one keeps v4's bin side selection."""
    if not _state["defect"]:
        return _state["select_bin_side"](arm, plus)
    poses = defect_bin_poses(_state["defect_poses"], plus)
    folded = _state["bins"]["orange"][2].copy()
    folded[0] = poses[0][0]
    _state["bins"]["defect"] = [poses, poses, folded]
    v2._BIN_HOVER_JOINTS, v2._BIN_DROP_JOINTS, v2._BIN_SLOW_DROP_JOINTS = poses
    v2._BIN_FOLDED_JOINTS = folded


def send_departure_after_ripe() -> None:
    """Pinky's bin holds the ripe pumpkins only: once they are all loaded,
    departure_ready goes out (once) and the green ones follow into the
    defect bin while Pinky drives on. (v5's signal at the very last pumpkin
    is off for 8th runs.)"""
    if _state["departure_sent"] or _state["loaded"]["orange"] < 1:
        return
    _state["departure_sent"] = True
    print("[출발 허가] 주황 호박 적재 완료. Pinky 출발을 허가하고 "
          "초록 호박을 불량 적재함에 넣습니다.")
    scan.emit_feedback(_state["feedback"], _state["loaded"]["orange"],
                       "departure_ready")


def rescan_extras_with_greens(found, expected):
    """scan.rescan_extras plus green extras (defect bin). A ripe extra after
    departure_ready went out is left: Pinky's bin has driven off. Extras join
    the field map, the departure count and the defect_done count."""
    def unmatched(c):
        return not any(math.hypot(c.x - e.x, c.y - e.y) <= scan.RESCAN_EXTRA_MATCH_M
                       for e in expected)
    ripe = _state["rescan_extras"](found, expected)
    if ripe and _state["departure_sent"]:
        print(f"[재스캔 추가] 주황 {len(ripe)}개는 Pinky가 이미 출발해 싣지 않습니다.")
        ripe = []
    greens = [c for c in found if c.label() == "GREEN" and unmatched(c)]
    for cluster in greens:
        mark_defect(cluster)
    greens = [c for c in greens if c.best_orange() is not None]
    _state["ripe_left"].update(id(c) for c in ripe)
    _state["defects_left"].update(id(c) for c in greens)
    v2._field_clusters.extend(ripe + greens)
    return ripe + greens


def release_and_signal_last_defect(arm, value, wait=True) -> None:
    """v4.release_gripper, and at the last green pumpkin's release
    defect_done goes out (once): Pinky runs ⑫ from there. Last = no green
    target left untried (a skipped miss leaves the set at its attempt, like
    ripe_left), so a missed green no longer holds the signal to the end."""
    _state["release"](arm, value, wait=wait)
    if (_state["defect"] and not _state["defect_done_sent"]
            and not _state["defects_left"]):
        _state["defect_done_sent"] = True
        print("[불량 적재 완료] 마지막 초록 호박을 놓았습니다. Pinky ⑫ 출발.")
        scan.emit_feedback(_state["feedback"], _state["loaded"]["orange"],
                           "defect_done")


def signal_after_last_target(_successes) -> None:
    """Every target done (the last green one skipped: no release sent it):
    departure_ready / defect_done still owed go out now, before the park,
    so Pinky does not wait for the /harvest result."""
    send_departure_after_ripe()
    if not _state["defect_done_sent"] and _state["departure_sent"]:
        _state["defect_done_sent"] = True
        print("[불량 적재 완료] 남은 초록 호박을 못 잡고 끝났습니다. Pinky ⑫ 출발.")
        scan.emit_feedback(_state["feedback"], _state["loaded"]["orange"],
                           "defect_done")


def use_defect_loads(arm, on: bool) -> None:
    """Swap DEFECT_MOVE_LOADS to DEFECT_LOAD_ACCELS (on) or back (off), and
    make the next set_load write the profile even for the same load name."""
    for name in DEFECT_MOVE_LOADS:
        speedup, velocity, accel = _state["loads"][name]
        v4.MOTION_LOADS[name] = (speedup, velocity, DEFECT_LOAD_ACCELS[name] if on else accel)
    if hasattr(arm, "load"):
        current = arm.load
        arm.load = None
        if current is not None:
            v2.set_motion_load(arm, current)


def harvest_one_to_its_bin(arm, calibration, cluster, gripper, index, total):
    """v2.harvest_one_direct with this pumpkin's bin poses swapped in. The
    slow load (v2.SLOW_LOAD_FROM_PUMPKIN) counts ripe pumpkins only."""
    if isinstance(cluster, DefectCluster):  # last ripe one skipped: send now
        send_departure_after_ripe()
        _state["defects_left"].discard(id(cluster))
        use_defect_loads(arm, True)  # also for the fold away below
    else:
        _state["ripe_left"].discard(id(cluster))
    try:
        return _harvest_one_in_bin(arm, calibration, cluster, gripper, index, total)
    finally:
        if isinstance(cluster, DefectCluster):
            use_defect_loads(arm, False)


def _harvest_one_in_bin(arm, calibration, cluster, gripper, index, total):
    fold_away_from_defect_bin(arm)  # still the defect bin's fold here
    bins = _state["bins"]
    if not bins:  # first pumpkin: v5 has just loaded the normal bin
        bins["orange"] = [v4._bin_base_poses, None, v2._BIN_FOLDED_JOINTS]
        widen_joint1_limit(arm)
    defect = isinstance(cluster, DefectCluster)
    key = "defect" if defect else "orange"
    if defect:  # its +Y/-Y side until the grasp picks it (select_bin_for_pumpkin)
        poses = defect_bin_poses(_state["defect_poses"], float(cluster.y) >= 0.0)
        folded = bins["orange"][2].copy()
        folded[0] = poses[0][0]
        bins["defect"] = [poses, poses, folded]
    entry = bins[key]
    v4._bin_base_poses, v4._bin_plus_poses, v2._BIN_FOLDED_JOINTS = entry
    v2._BIN_HOVER_JOINTS, v2._BIN_DROP_JOINTS, v2._BIN_SLOW_DROP_JOINTS = entry[0]
    if defect:
        print(f"[불량 과실] {index}번은 초록 호박: 불량 적재함에 넣습니다.")

    slow_from = v2.SLOW_LOAD_FROM_PUMPKIN
    if defect:  # released at the hover: no descent to slow down
        v2.SLOW_LOAD_FROM_PUMPKIN = 0
    elif slow_from > 0:  # v2 tests `slow_from <= index`: make it this bin's count
        in_bin = _state["loaded"][key] + 1
        v2.SLOW_LOAD_FROM_PUMPKIN = index if in_bin >= slow_from else index + 1
    _state["defect"] = _state["after_defect"] = defect
    # The pre-scan /harvest wait (Pinky at the bin) is for the first ripe
    # pumpkin: a green one first goes straight into the defect bin, on the
    # folded path (it took the ripe path to the bin's +Y mid pose and back,
    # 2026-11-10). Only green ones left: it stays as before.
    gate = v4.wait_at_hover_before_first_drop
    if defect and _state["ripe_left"]:
        v4.wait_at_hover_before_first_drop = None
    try:
        result = _state["harvest_one"](arm, calibration, cluster, gripper,
                                       index, total)
    finally:
        if defect and _state["ripe_left"]:
            v4.wait_at_hover_before_first_drop = gate
        v2.SLOW_LOAD_FROM_PUMPKIN = slow_from
        entry[1] = v4._bin_plus_poses
    if result is True:
        _state["loaded"][key] += 1
        if not defect and not _state["ripe_left"]:  # the last ripe one
            send_departure_after_ripe()
    return result


def run_harvest(**kwargs) -> scan.HarvestRunResult:
    """v5.run_harvest (same arguments) with green pumpkins harvested too."""
    defect_poses = load_defect_bin_poses()  # before the arm moves
    if not v5._SPEED_CONFIGURED:  # it sets the hooks patched below: first
        v4.configure_selective_speed()
        v5._SPEED_CONFIGURED = True
    _state.clear()
    _state.update(
        bins={}, loaded={"orange": 0, "defect": 0}, defect=False,
        after_defect=False, ripe_left=set(), departure_sent=False,
        defects_left=set(), defect_done_sent=False, release=v4.release_gripper,
        rescan_extras=scan.rescan_extras,
        feedback=kwargs.get("feedback_callback"),
        loads={name: v4.MOTION_LOADS[name] for name in DEFECT_MOVE_LOADS},
        defect_poses=defect_poses,
        nearest=scan.nearest_ripe_cluster,
        harvest_one=v2.harvest_one_direct,
        select_bin_side=v2.select_bin_side,
        prepare=scan.prepare_harvest_targets,
        plan=scan.multi.plan_fixed_pose_stages_from_folded_pose,
        held_transport=v2.held_transport_to_drop,
        corrected_target=v2.corrected_target_for_cluster,
        park=scan.park_arm,
    )
    patches = {
        (v5, "print_competition_summary"): summary_with_defects,
        (v5, "BIN_DROP_RAISE_M"): BIN_DROP_RAISE_M,
        (scan, "nearest_ripe_cluster"): nearest_same_kind,
        (v2, "harvest_one_direct"): harvest_one_to_its_bin,
        (v4, "release_gripper"): release_and_signal_last_defect,
        (v4, "after_last_target"): signal_after_last_target,
        (scan, "rescan_extras"): rescan_extras_with_greens,
        (v4, "ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE"): False,  # see above
        (v2, "select_bin_side"): select_bin_for_pumpkin,
        (v2, "add_global_track_one_to_one"): add_global_track_same_colour,
        (scan, "prepare_harvest_targets"): defect_ripe_defects,
        (v2, "held_transport_to_drop"): held_transport_folded_to_defect_bin,
        (scan.multi, "plan_fixed_pose_stages_from_folded_pose"): plan_with_grasp_roll,
        (v2, "corrected_target_for_cluster"): corrected_target_lower_for_defects,
        (scan, "park_arm"): park_over_defect_pile,
    }
    saved = {key: getattr(*key) for key in patches}
    for (module, name), value in patches.items():
        setattr(module, name, value)
    print("불량 적재함 자세를 불러왔습니다:", DEFECT_BIN_POSE_PATH)
    try:
        return v5.run_harvest(**kwargs)
    finally:
        for (module, name), value in saved.items():
            setattr(module, name, value)
        print(f"[8회] 적재함 {_state['loaded']['orange']}개 / "
              f"불량 적재함 {_state['loaded']['defect']}개")


def main() -> None:
    # No HARVEST_ORANGE word and no Enter: starts scanning at once.
    run_harvest(target_count=None)


if __name__ == "__main__":
    main()
