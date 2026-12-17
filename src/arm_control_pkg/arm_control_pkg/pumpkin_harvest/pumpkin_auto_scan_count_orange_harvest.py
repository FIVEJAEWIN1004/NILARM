#!/usr/bin/env python3
"""Automatically scan selected joint1 views, count, and harvest orange pumpkins.

The folded camera pose sweeps the competition views that provide useful
coverage. Detections are converted to fixed OMX-base XY coordinates and merged
across frames and views. Only clusters classified ORANGE are grasped. Higher
level v2/v4/v5 entry points replace the default harvest step with bin delivery.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
import math
from pathlib import Path
import threading
import time
from typing import Callable

import cv2
import numpy as np
from ultralytics import YOLO

from omx_f import OmxFollower
import omx_f.robot as omx_robot
from . import pumpkin_detected_approach_validation as base
from . import pumpkin_multiangle_approach_validation as multi
from vision_pkg.pumpkin_detection import color_classifier as hsv_filter
from vision_pkg.pumpkin_detection import spatial_tracking
from vision_pkg.pumpkin_detection import yolo_detector
from . import pumpkin_orange_auto_grasp_validation as grasp


# Competition scan views.  Keep ALLOWED_OFFSETS_DEG unchanged so calibration
# and manual validation can still address every previously measured angle.
# Right side (minus) -130 / -100 / -60 (was -140 / -110 / -80 / -50, then
# -70: it missed side pumpkins); the left side (plus) is unchanged. Every view
# needs its per-angle XY calibration.
SCAN_OFFSETS_DEG = (-130, -100, -60, 70, 100, 130)
# v5/v4 replace this scan-only timing function without changing harvest
# pre-alignment or folded transport rotation timing.
scan_movement_duration = multi.movement_duration
post_scan_return_duration = scan_movement_duration
# v5/v4 replace this target-aware wrapper so only entry into the first -140
# degree view can be accelerated independently from the remaining sweep.
scan_target_movement_duration = (
    lambda _commanded_deg, delta_deg: scan_movement_duration(delta_deg)
)


def move_to_scan_view(arm, view_joints, commanded_deg, delta_deg) -> None:
    """Default quintic move into a scan view; v4 installs a faster one."""
    arm.move_joints(
        view_joints,
        duration=scan_target_movement_duration(commanded_deg, delta_deg),
    )


def reset_harvest_motion_state() -> None:
    """Reset optional motion state installed by a competition wrapper."""


def prepare_arm_for_cleanup(_arm) -> bool:
    """Run optional wrapper cleanup and report whether parking is safe."""
    return False


def wait_for_scan_settle(
    _arm,
    _target_joints,
    max_settle_sec: float,
    _cancel_callback=None,
) -> bool:
    """Default scan settling; v4 may install feedback-based settling."""
    time.sleep(float(max_settle_sec))
    return False


def prepare_harvest_targets(
    _arm,
    _calibration,
    clusters: list[PumpkinCluster],
) -> list[PumpkinCluster]:
    """Default deterministic distance ordering; v4 may pre-plan and reorder."""
    return sorted(clusters, key=lambda cluster: math.hypot(cluster.x, cluster.y))


def should_end_scan_early(
    _clusters: list[PumpkinCluster],
    _target_count: int | None,
) -> bool:
    """Competition default always completes all calibrated scan views."""
    return False


# YOLO threshold for the scan only (the calibration tools keep base.CONFIDENCE
# 0.70). 2026-11-10: a ripe pumpkin at +70 scored 0.54 and was dropped; the
# saved views' false boxes scored <= 0.33. False pumpkins -> back up to 0.6.
SCAN_CONFIDENCE = 0.50
# 2026-11-10: a view's detection (YOLO + colour, ~0.3-0.5 s) runs in a worker
# thread while the arm moves to and settles at the next view; only the raw
# frames are taken at the view. False = capture and detect at the view.
SCAN_OVERLAP_DETECTION = True
SCAN_FRAME_COUNT = 5  # MIN_VIEW_HITS of them must agree
SCAN_FLUSH_FRAMES = 4
# Per-view frame count override {commanded offset deg: frames}.
SCAN_FRAMES_BY_VIEW: dict[int, int] = {}
# Diagnostics: each view's last annotated frame is saved here as <angle>.jpg
# (overwritten every scan; None = off), and its dropped YOLO boxes are logged.
SCAN_VIEW_DIR = next(
    (parent / ".nilarm_logs" / "scan_views" for parent in Path(__file__).resolve().parents
     if (parent / "src" / "arm_control_pkg").is_dir()), None)
_view_rejects: list[str] = []
CAMERA_REOPEN_ATTEMPTS = 5
CAMERA_REOPEN_DELAY_SEC = 1.0
CAMERA_RECOVERIES_PER_ANGLE = 2
MIN_VIEW_HITS = 3
VIEW_MATCH_DISTANCE_M = 0.030
DUPLICATE_DISTANCE_M = 0.050
RESTORE_GRIPPER_DURATION_SEC = 3.0
AUTO_COUNTDOWN_SEC = 3
# Set by v4 when a pre-scan wait is dropped while holding a pumpkin: main()
# then skips cleanup and disconnects with torque ON so the pumpkin stays held.
# It stays set for this process: every later run refuses to touch the arm
# (its start-up would open the gripper) until the server is restarted.
keep_torque_on_exit = False
# v4 turns this on: with ripe targets (and no centre gate) the harvest starts
# from the last scan view instead of returning to the central pose first.
HARVEST_FROM_LAST_SCAN_VIEW = False
INITIAL_GRIPPER_DURATION_SEC = 1.5
INITIAL_READY_DURATION_SEC = 2.3
INITIAL_CAMERA_MOVE_DURATION_SEC = 1.7
INITIAL_CAMERA_SETTLE_TIME_SEC = 0.5


class PhaseTimer:
    """Print '[시간] label X.XX초' per phase and the running scan total.

    reset() drops time spent waiting for a person (START_AUTO input).
    """

    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.start = self.last = time.monotonic()

    def lap(self, label: str) -> None:
        now = time.monotonic()
        print(f"[시간] {label}: {now - self.last:.2f}초 "
              f"(누적 {now - self.start:.2f}초)")
        self.last = now


class ScanCancelled(Exception):
    """Raised when Q is pressed during the automatic scan."""


@dataclass(frozen=True)
class HarvestRunResult:
    """Outcome returned to CLI and ROS action adapters."""

    harvested_count: int
    detected_ripe_count: int
    attempted_count: int = 0
    cancelled: bool = False


class HarvestExecutionError(RuntimeError):
    """Preserve the number harvested before an unexpected failure."""

    def __init__(self, message: str, harvested_count: int):
        super().__init__(message)
        self.harvested_count = int(harvested_count)


FeedbackCallback = Callable[[int, str], None]
CancelCallback = Callable[[], bool]


def emit_feedback(
    callback: FeedbackCallback | None,
    current_count: int,
    status: str,
) -> None:
    if callback is not None:
        try:
            callback(int(current_count), status)
        except Exception as error:
            print(f"feedback 전송을 건너뜁니다: {error}")


def raise_if_cancelled(callback: CancelCallback | None) -> None:
    if callback is not None and callback():
        raise ScanCancelled


@dataclass
class Detection:
    target: dict
    label: str
    orange_ratio: float
    green_ratio: float
    confidence: float
    image_margin_px: float
    commanded_offset_deg: float
    measured_offset_deg: float
    # Box width on the field plane (its left/right edges at its centre row
    # through the same calibration); 0.0 = unknown.
    diameter_m: float = 0.0

    @property
    def xy(self) -> np.ndarray:
        return np.asarray(self.target["world_target_xy"], dtype=float)


@dataclass
class ViewTrack:
    x: float
    y: float
    hits: int = 1
    detections: list[Detection] = field(default_factory=list)

    def add(self, detection: Detection) -> None:
        count = self.hits + 1
        self.x = (self.x * self.hits + float(detection.xy[0])) / count
        self.y = (self.y * self.hits + float(detection.xy[1])) / count
        self.hits = count
        self.detections.append(detection)

    def label(self) -> str:
        counts = Counter(item.label for item in self.detections)
        if not counts:
            return "UNKNOWN"
        ordered = counts.most_common()
        if len(ordered) > 1 and ordered[0][1] == ordered[1][1]:
            return "UNKNOWN"
        return ordered[0][0]

    def best_detection(self) -> Detection:
        majority = self.label()
        candidates = [d for d in self.detections if d.label == majority]
        if not candidates:
            candidates = list(self.detections)
        return max(
            candidates,
            key=lambda d: (
                d.orange_ratio if majority == "ORANGE" else d.green_ratio,
                d.image_margin_px,
                d.confidence,
            ),
        )


@dataclass
class PumpkinCluster:
    x: float
    y: float
    observations: list[Detection] = field(default_factory=list)

    def add_view(self, track: ViewTrack) -> None:
        views = len(self.observations)
        self.x = (self.x * views + track.x) / (views + 1)
        self.y = (self.y * views + track.y) / (views + 1)
        self.observations.append(track.best_detection())

    def label(self) -> str:
        counts = Counter(item.label for item in self.observations)
        orange = counts["ORANGE"]
        green = counts["GREEN"]
        unknown = counts["UNKNOWN"]
        if orange > green and orange > unknown:
            return "ORANGE"
        if green > orange and green > unknown:
            return "GREEN"
        return "UNKNOWN"

    def best_orange(self) -> Detection | None:
        """The ORANGE view nearest the middle of its calibration box (the
        deepest inside it); its XY/Z correction is used. 2026-11-10 (user):
        was the highest orange ratio first."""
        candidates = [d for d in self.observations if d.label == "ORANGE"]
        if not candidates:
            return None
        return max(
            candidates,
            key=lambda d: (d.image_margin_px, d.orange_ratio, d.confidence),
        )


def require_start() -> None:
    print("\n이 프로그램은 각도 입력 없이 전 범위를 스캔한 뒤 자동으로 움직입니다.")
    print("주황 호박은 30mm 들어 올렸다가 같은 자리에 내려놓습니다.")
    print("사람·케이블을 치우고 로봇 주변을 완전히 비우세요.")
    while input("자동 스캔·집기를 시작하려면 START_AUTO 입력: ").strip() != "START_AUTO":
        print("START_AUTO를 정확히 입력해야 시작합니다.")


def normalized_gripper_value(arm) -> float:
    """Read and remember the gripper opening present at program start."""
    position = float(
        arm.bus.read(omx_robot.GRIPPER_ID, omx_robot.ct.PRESENT_POSITION)
    )
    denominator = float(arm.grip_open - arm.grip_closed)
    if abs(denominator) < 1.0:
        raise RuntimeError("그리퍼 열림·닫힘 보정 범위가 올바르지 않습니다.")
    value = (position - float(arm.grip_closed)) / denominator
    if not np.isfinite(value):
        raise RuntimeError("현재 기본 그리퍼 폭을 계산하지 못했습니다.")
    return min(1.0, max(0.0, float(value)))


def warm_up_detector(model) -> None:
    """Run the slow first YOLO inference (~1.5 s) off the scan path."""
    try:
        blank = np.zeros(
            (base.CAMERA_HEIGHT, base.CAMERA_WIDTH, 3), dtype=np.uint8)
        yolo_detector.detect_pumpkin_boxes(
            model,
            blank,
            confidence=base.CONFIDENCE,
            image_size=base.YOLO_IMAGE_SIZE,
            target_names=base.TARGET_CLASS_NAMES,
        )
    except Exception as error:  # the real first frame simply pays it instead
        print(f"[YOLO 예열 생략] {error}")


# READY -> first scan view in one move: no stop at the central camera pose.
# The camera pose and its settle only run when this is False.
DIRECT_READY_TO_FIRST_VIEW = True
# Starting parked (FOLDED, within the tolerance on every joint): skip READY
# too and go straight to the first scan view (both are folded poses). Any
# other start pose still passes READY first.
DIRECT_FOLDED_TO_FIRST_VIEW = True
# 2026-11-10: 5 -> 15. At 5 the direct start never ran (0 times in the log):
# the parked arm, torque off between runs, sits a few degrees off FOLDED, so
# every run took the READY detour (~0.5 s). [접힘 시작] logs the real error.
FOLDED_START_TOLERANCE_DEG = 15.0


def scan_view_joints(camera_joints, base_joint1_deg, commanded_deg):
    """The scan view at commanded_deg, or None outside the joint1 safe range."""
    target_joint1_deg = base_joint1_deg + commanded_deg
    if abs(target_joint1_deg) > multi.JOINT1_SAFE_LIMIT_DEG:
        return None
    view_joints = np.array(camera_joints, dtype=float)
    view_joints[0] = np.radians(target_joint1_deg)
    return view_joints


def starts_folded(arm) -> bool:
    error = np.degrees(np.asarray(arm.joints(), dtype=float)
                       - np.asarray(omx_robot.FOLDED, dtype=float))
    folded = bool(np.max(np.abs(error)) <= FOLDED_START_TOLERANCE_DEG)
    print(f"[접힘 시작] FOLDED와 차이 {np.round(error, 1)}도 -> "
          + ("첫 스캔 각도로 바로" if folded
             else f"READY 경유 (기준 {FOLDED_START_TOLERANCE_DEG:.0f}도)"))
    return folded


# Grasp miss: the current-limited close found nothing (the gripper shut to
# GRASP_MISS_MAX_OPENING or less; holding a pumpkin it stops near 0.16).
# harvest_one then opens, rises to +80 mm and returns GRASP_MISSED; the arm
# re-scans the side that saw it (plus or minus views) and retries it once on
# the ripe pumpkin nearest its old spot within GRASP_RETRY_MATCH_DISTANCE_M,
# skipping any still waiting in the queue (within DUPLICATE_DISTANCE_M of
# one): a pumpkin bumped well away (was 5 cm) is still found and retried.
GRASP_RETRY_ON_MISS = True
GRASP_MISS_MAX_OPENING = 0.06
GRASP_RETRY_MATCH_DISTANCE_M = 0.30
GRASP_MISSED = object()  # harvest_one result: nothing in the gripper


def grasp_missed(arm) -> bool:
    if not GRASP_RETRY_ON_MISS:
        return False
    try:
        opening = normalized_gripper_value(arm)
    except Exception as error:  # cannot tell: carry on as holding (as before)
        print(f"[집기 확인 생략] 그리퍼 위치를 읽지 못했습니다: {error}")
        return False
    return opening <= GRASP_MISS_MAX_OPENING


# Force-hold grasp (Robotiq 2F / OnRobot RG / Franka Hand style): the gripper
# (current-based position mode) keeps its goal at fully closed, so it keeps
# squeezing the pumpkin at GRASP_HOLD_CURRENT_MA all the way to the bin.
# stall_guard=True moved the goal onto the contact point instead = almost no
# grip force, so the pumpkin slipped (and only sometimes: the 0.4 s close
# often ended before contact, leaving the guard unarmed).
GRASP_HOLD_CURRENT_MA = 600       # XL330 Goal Current [mA]; <= Current Limit 600
# Robotiq "object detected": lift only once the squeeze has built up (current
# >= this share of the hold current) or the fingers shut (miss), at most
# GRASP_SETTLE_TIMEOUT_SEC after the close trajectory ends.
GRASP_SETTLE_CURRENT_RATIO = 0.8
GRASP_SETTLE_TIMEOUT_SEC = 0.3
# Slip watch while carrying (read-only): the squeezing fingers follow a
# slipping pumpkin inwards, so closing further than this from the settled
# width is logged as slip; the watch ends when the gripper opens to release.
GRASP_SLIP_WARN_TICKS = 30
GRASP_WATCH_PERIOD_SEC = 0.1
GRASP_WATCH_MAX_SEC = 40.0
# 2026-11-09 (Robotiq-style loss check / slip reflex):
# - right after the +40 mm lift the width is read once: closed this much
#   past the settled width (or down to GRASP_MISS_MAX_OPENING) = the pumpkin
#   is slipping out -> GraspLost: it is put back down and the missed-grasp
#   retry runs (re-scan, grasp again) before the carry swings it away.
#   Holding ~1300 ticks per unit width; carry slips seen 30-167 ticks.
# - the watch thread marks a slip of GRASP_SLIP_WARN_TICKS (grip_slipped());
#   the carry's remaining moves then run on the gentle "held_slow" load.
GRASP_LIFT_LOST_TICKS = 80
_grip = {"generation": 0, "held": None, "slipped": False}


class GraspLost(RuntimeError):
    """The pumpkin slipped out during the lift (see GRASP_LIFT_LOST_TICKS)."""


def grip_slipped() -> bool:
    return bool(_grip["slipped"])


def _slip_ticks(arm, held) -> int:
    closing = 1 if arm.grip_closed < arm.grip_open else -1  # ticks fall
    return (held - _gripper_read(arm, omx_robot.ct.PRESENT_POSITION)) * closing


def check_grip_after_lift(arm) -> None:
    """Raise GraspLost if the lift pulled the pumpkin out of the fingers."""
    held = _grip["held"]
    if held is None or getattr(arm, "bus", None) is None:  # test doubles
        return
    slip = _slip_ticks(arm, held)
    opening = normalized_gripper_value(arm)
    print(f"[리프트 확인] 집은 뒤 {slip:+d} tick, 폭 {opening:.3f}")
    if slip >= GRASP_LIFT_LOST_TICKS or opening <= GRASP_MISS_MAX_OPENING:
        raise GraspLost(f"리프트 중 {slip} tick 더 닫힘 (폭 {opening:.3f})")


def _gripper_read(arm, item) -> int:
    return int(arm.bus.read(omx_robot.GRIPPER_ID, item))


def force_grasp(arm, duration: float) -> None:
    """Close and keep squeezing; returns once the grip has settled."""
    _grip["generation"] += 1  # an older watch thread stops marking slip
    _grip.update(held=None, slipped=False)
    bus = getattr(arm, "bus", None)
    if bus is not None:
        bus.write(omx_robot.GRIPPER_ID, omx_robot.ct.GOAL_CURRENT,
                  int(GRASP_HOLD_CURRENT_MA))
    arm.close_gripper(duration=duration, stall_guard=False, wait=True)
    if bus is None:  # test doubles
        return
    need = GRASP_SETTLE_CURRENT_RATIO * GRASP_HOLD_CURRENT_MA
    deadline = time.monotonic() + GRASP_SETTLE_TIMEOUT_SEC
    while True:
        current = abs(_gripper_read(arm, omx_robot.ct.PRESENT_CURRENT))
        if (current >= need or normalized_gripper_value(arm)
                <= GRASP_MISS_MAX_OPENING or time.monotonic() >= deadline):
            break
        time.sleep(0.01)
    opening = normalized_gripper_value(arm)
    print(f"[집기] 쥐는 전류 {current} mA (목표 {GRASP_HOLD_CURRENT_MA} mA), "
          f"폭 {opening:.3f} (tick {_gripper_read(arm, omx_robot.ct.PRESENT_POSITION)}, "
          f"실패 기준 <= {GRASP_MISS_MAX_OPENING:.3f})")
    if opening > GRASP_MISS_MAX_OPENING:
        _grip["held"] = _gripper_read(arm, omx_robot.ct.PRESENT_POSITION)
        threading.Thread(target=_watch_slip, args=(arm, _grip["generation"]),
                         daemon=True).start()


def _watch_slip(arm, generation) -> None:
    """Log slip while the pumpkin is carried and mark it (grip_slipped).
    Read-only on the bus: never writes the gripper, so it cannot race the
    release; the carry itself reacts to the mark."""
    try:
        held = _grip["held"]
        worst = 0
        end = time.monotonic() + GRASP_WATCH_MAX_SEC
        while time.monotonic() < end and _grip["generation"] == generation:
            time.sleep(GRASP_WATCH_PERIOD_SEC)
            slip = _slip_ticks(arm, held)
            if slip < -100:  # opening: released
                break
            if slip >= GRASP_SLIP_WARN_TICKS and _grip["generation"] == generation:
                _grip["slipped"] = True
            if slip >= GRASP_SLIP_WARN_TICKS and slip > worst + 10:
                worst = slip
                print(f"[미끄러짐] 들고 가는 중 그리퍼가 {slip} tick 더 "
                      "닫혔습니다 (호박이 미끄러짐).")
    except Exception as error:  # watch only; never stop the harvest
        print(f"[미끄러짐 감시 중단] {error}")


def rescan_offsets(seen_deg):
    """The scan views on the side that saw the pumpkin (plus: 70/100/130,
    minus: -130/-100/-60), from the end nearer to seen_deg."""
    side = [a for a in SCAN_OFFSETS_DEG if (a > 0) == (seen_deg > 0)]
    if abs(side[-1] - seen_deg) < abs(side[0] - seen_deg):
        side.reverse()
    return side


# A missed grasp's re-scan (2026-11-09): what it finds that matches no
# pumpkin of the first scan (or an earlier extra) within this distance is an
# extra target (missed by the first scan, or knocked loose) and is loaded
# too. Spots already loaded count as known: a pumpkin seen there again is a
# ghost, never a second grasp. Smaller than DUPLICATE_DISTANCE_M: a pumpkin
# touching another sits ~45-50 mm from it.
RESCAN_EXTRA_MATCH_M = 0.040


def rescan_extras(found, expected):
    """The ripe clusters in `found` matching nobody in `expected`."""
    return [c for c in found
            if c.label() == "ORANGE" and c.best_orange() is not None
            and not any(math.hypot(c.x - e.x, c.y - e.y) <= RESCAN_EXTRA_MATCH_M
                        for e in expected)]


def insert_rescan_extras(targets, position, extras) -> None:
    """Ripe extras before the first GREEN target still ahead (8th: ripe ones
    first), green ones at the end."""
    ahead = range(position + 1, len(targets))
    first_green = next((i for i in ahead if targets[i].label() == "GREEN"),
                       len(targets))
    ripe = [c for c in extras if c.label() != "GREEN"]
    targets[first_green:first_green] = ripe
    targets.extend(c for c in extras if c.label() == "GREEN")


def nearest_ripe_cluster(clusters, x, y, max_distance_m, pending=()):
    """The ripe (ORANGE) cluster nearest (x, y) within max_distance_m that is
    not one of `pending` (another target still to harvest)."""
    best, best_distance = None, float(max_distance_m)
    for cluster in clusters:
        if cluster.label() != "ORANGE" or cluster.best_orange() is None:
            continue
        if any(math.hypot(cluster.x - other.x, cluster.y - other.y)
               <= DUPLICATE_DISTANCE_M for other in pending):
            continue
        distance = math.hypot(cluster.x - x, cluster.y - y)
        if distance <= best_distance:
            best, best_distance = cluster, distance
    return best


# The gripper prep runs in the driver's background thread, which swallows a
# bus error (a missed status packet once left it at 0.104, so every release
# "opened" to nearly closed). Off GRIPPER_READY by more than this: retry it
# in this thread; still off: remember GRIPPER_READY, never the failed width.
GRIPPER_READY_TOLERANCE = 0.05


def checked_ready_gripper_value(arm) -> float:
    value = normalized_gripper_value(arm)
    target = float(omx_robot.GRIPPER_READY)
    if abs(value - target) <= GRIPPER_READY_TOLERANCE:
        return value
    print(f"[그리퍼] 준비 폭 {value:.3f} (목표 {target:.3f}): 다시 엽니다")
    arm.gripper(target, duration=INITIAL_GRIPPER_DURATION_SEC, wait=True)
    value = normalized_gripper_value(arm)
    if abs(value - target) <= GRIPPER_READY_TOLERANCE:
        return value
    print(f"[그리퍼] 다시 열어도 {value:.3f}: 기본 폭은 목표 {target:.3f}로 둡니다")
    return target


def initialize_arm_for_scan(arm, camera_joints, first_view_joints=None) -> float:
    """Prepare the gripper and arm for the competition scan.

    The gripper (1.5 s) runs in the driver's background thread during the
    READY move (2.3 s; the bus is locked per transfer), then is awaited before
    its width is remembered. With DIRECT_READY_TO_FIRST_VIEW the arm stays at
    READY: the first scan move goes straight to its view. With
    DIRECT_FOLDED_TO_FIRST_VIEW and a FOLDED start, the arm moves straight to
    first_view_joints instead (the gripper runs during that move).
    """
    arm.gripper(
        omx_robot.GRIPPER_READY,
        duration=INITIAL_GRIPPER_DURATION_SEC,
        wait=False,
    )
    direct = (DIRECT_READY_TO_FIRST_VIEW and DIRECT_FOLDED_TO_FIRST_VIEW
              and first_view_joints is not None and starts_folded(arm))
    if direct:
        print("접힘 자세에서 첫 스캔 각도로 바로 이동합니다 (READY 생략).")
        move_to_scan_view(arm, first_view_joints,
                          SCAN_OFFSETS_DEG[0], SCAN_OFFSETS_DEG[0])
    else:
        arm.move_joints(omx_robot.READY, duration=INITIAL_READY_DURATION_SEC)
    while arm.gripper_busy():
        time.sleep(0.01)
    default_gripper_value = checked_ready_gripper_value(arm)
    if DIRECT_READY_TO_FIRST_VIEW:
        return default_gripper_value
    arm.move_joints(
        camera_joints,
        duration=INITIAL_CAMERA_MOVE_DURATION_SEC,
    )
    time.sleep(INITIAL_CAMERA_SETTLE_TIME_SEC)
    return default_gripper_value


def add_view_detection(tracks: list[ViewTrack], detection: Detection) -> None:
    nearest = spatial_tracking.nearest_within(
        tracks,
        detection.xy,
        VIEW_MATCH_DISTANCE_M,
    )
    if nearest is not None:
        nearest.add(detection)
    else:
        tracks.append(
            ViewTrack(
                x=float(detection.xy[0]),
                y=float(detection.xy[1]),
                detections=[detection],
            )
        )


def add_global_track(clusters: list[PumpkinCluster], track: ViewTrack) -> None:
    nearest = spatial_tracking.nearest_within(
        clusters,
        (track.x, track.y),
        DUPLICATE_DISTANCE_M,
    )
    if nearest is not None:
        nearest.add_view(track)
    else:
        clusters.append(
            PumpkinCluster(
                x=track.x,
                y=track.y,
                observations=[track.best_detection()],
            )
        )


def detect_frame(
    model: YOLO,
    frame: np.ndarray,
    calibration,
    angle_residuals,
    commanded_offset_deg: float,
    measured_offset_deg: float,
):
    _, pumpkin_boxes = yolo_detector.detect_pumpkin_boxes(
        model,
        frame,
        confidence=SCAN_CONFIDENCE,
        image_size=base.YOLO_IMAGE_SIZE,
        target_names=base.TARGET_CLASS_NAMES,
    )
    display = frame.copy()
    boundary = cv2.convexHull(
        calibration["image_points"].astype(np.int32).reshape(-1, 1, 2)
    )
    cv2.polylines(display, [boundary], True, (255, 255, 0), 2)
    detections: list[Detection] = []

    for box in pumpkin_boxes:
        xyxy = box.xyxy
        x1, y1, x2, y2 = hsv_filter.clamp_box(
            xyxy, frame.shape[1], frame.shape[0]
        )
        u = (float(xyxy[0]) + float(xyxy[2])) / 2.0
        v = (float(xyxy[1]) + float(xyxy[3])) / 2.0
        _inside, margin_px = base.inside_hull((u, v), calibration["image_points"])
        colour = hsv_filter.classify_pumpkin_hsv(frame, xyxy)
        label = colour["label"]
        draw_colour = hsv_filter.label_color(label)
        cv2.rectangle(display, (x1, y1), (x2, y2), draw_colour, 2)
        cv2.putText(
            display,
            f"{label} O:{colour['orange_ratio'] * 100:.0f}% "
            f"G:{colour['green_ratio'] * 100:.0f}%",
            (x1, max(22, y1 - 7)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.50,
            draw_colour,
            2,
            cv2.LINE_AA,
        )
        if margin_px < -multi.HULL_EXPAND_PX:
            _view_rejects.append(f"({u:.0f},{v:.0f}) 9점 영역 밖 {-margin_px:.0f}px")
            continue
        try:
            target = multi.build_rotated_target(
                calibration,
                (u, v),
                commanded_offset_deg,
                measured_offset_deg,
                angle_residuals,
            )
        except (ValueError, RuntimeError) as error:
            _view_rejects.append(f"({u:.0f},{v:.0f}) {error}")
            cv2.putText(
                display,
                "OUTSIDE CALIBRATION",
                (x1, min(frame.shape[0] - 8, y2 + 18)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
            continue
        try:
            edges = [np.asarray(multi.build_rotated_target(
                calibration, (edge_u, v), commanded_offset_deg,
                measured_offset_deg, angle_residuals)["world_target_xy"], dtype=float)
                for edge_u in (float(xyxy[0]), float(xyxy[2]))]
            diameter_m = float(np.hypot(*(edges[1] - edges[0])))
        except (ValueError, RuntimeError):  # an edge outside the calibration
            diameter_m = 0.0
        detections.append(
            Detection(
                target=target,
                diameter_m=diameter_m,
                label=label,
                orange_ratio=float(colour["orange_ratio"]),
                green_ratio=float(colour["green_ratio"]),
                confidence=box.confidence,
                image_margin_px=float(margin_px),
                commanded_offset_deg=float(commanded_offset_deg),
                measured_offset_deg=float(measured_offset_deg),
            )
        )
    return display, detections


def capture_angle(cap, commanded_offset_deg):
    """The raw frames of one view, reopening a renumbered Innomaker camera
    if needed: (frames, cap)."""
    for _ in range(SCAN_FLUSH_FRAMES):
        cap.read()
    frames = []
    recovery_count = 0
    frame_count = SCAN_FRAMES_BY_VIEW.get(
        int(round(commanded_offset_deg)), SCAN_FRAME_COUNT)
    while len(frames) < frame_count:
        ok, frame = cap.read()
        if not ok or frame is None:
            if recovery_count >= CAMERA_RECOVERIES_PER_ANGLE:
                raise RuntimeError(
                    "팔 카메라가 반복 분리되어 프레임을 읽지 못했습니다."
                )
            recovery_count += 1
            cap = reopen_arm_camera(cap, recovery_count)
            # A reconnect starts a fresh observation window so hits from
            # different device sessions are never mixed.
            frames.clear()
            for _ in range(SCAN_FLUSH_FRAMES):
                cap.read()
            continue
        frames.append(frame)
    return frames, cap


def detect_angle(model, frames, calibration, angle_residuals,
                 commanded_offset_deg, measured_offset_deg):
    """YOLO + colour on one view's frames: (tracks, last display frame).
    No GUI calls: it may run in a worker thread (SCAN_OVERLAP_DETECTION)."""
    tracks: list[ViewTrack] = []
    _view_rejects.clear()
    display = None
    for index, frame in enumerate(frames):
        display, detections = detect_frame(
            model,
            frame,
            calibration,
            angle_residuals,
            commanded_offset_deg,
            measured_offset_deg,
        )
        for detection in detections:
            add_view_detection(tracks, detection)
        cv2.putText(
            display,
            f"AUTO SCAN {commanded_offset_deg:+.0f} deg "
            f"{index + 1}/{len(frames)}",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
    report_view(commanded_offset_deg, display, tracks, len(frames))
    return [track for track in tracks if track.hits >= MIN_VIEW_HITS], display


def show_scan_display(display) -> None:
    """The view's last frame in the scan window; Q / Esc cancels the scan."""
    if display is None:
        return
    cv2.putText(
        display,
        "Q: cancel automatic scan",
        (12, display.shape[0] - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (0, 0, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.imshow("Pumpkin full auto scan", display)
    key = cv2.waitKey(1) & 0xFF
    if key in (ord("q"), ord("Q"), 27):
        raise ScanCancelled


def observe_angle(
    model,
    cap,
    calibration,
    angle_residuals,
    commanded_offset_deg,
    measured_offset_deg,
):
    """Observe one angle (capture, then detect): (tracks, cap)."""
    frames, cap = capture_angle(cap, commanded_offset_deg)
    tracks, display = detect_angle(
        model, frames, calibration, angle_residuals,
        commanded_offset_deg, measured_offset_deg)
    show_scan_display(display)
    return tracks, cap


_observe_angle = observe_angle  # tests replace observe_angle: then no overlap


def report_view(commanded_offset_deg, display, tracks, frame_count) -> None:
    """Log what this view dropped (and save its last frame) so a missed
    pumpkin can be told apart: never detected / outside the calibration /
    seen too few times."""
    angle = int(round(commanded_offset_deg))
    for reason, count in Counter(_view_rejects).most_common(6):
        print(f"[{angle:+d}도 버림] {reason} x{count}")
    for track in tracks:
        if track.hits < MIN_VIEW_HITS:
            print(f"[{angle:+d}도 미달] XY=({track.x:+.4f}, {track.y:+.4f}) m "
                  f"{track.hits}/{frame_count}프레임 (기준 {MIN_VIEW_HITS})")
    if SCAN_VIEW_DIR is None or display is None:
        return
    try:
        SCAN_VIEW_DIR.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(SCAN_VIEW_DIR / f"{angle:+d}.jpg"), display)
    except (OSError, cv2.error) as error:
        print(f"[스캔 화면 저장 실패] {error}")


def reopen_arm_camera(cap, recovery_count: int):
    """Release a dead node and rediscover the re-enumerated arm camera."""
    cap.release()
    last_error = None
    for attempt in range(1, CAMERA_REOPEN_ATTEMPTS + 1):
        print(
            "[카메라 복구] USB 재연결 감지: "
            f"새 Innomaker 장치 검색 {attempt}/{CAMERA_REOPEN_ATTEMPTS} "
            f"(이번 각도 복구 {recovery_count}/{CAMERA_RECOVERIES_PER_ANGLE})"
        )
        try:
            recovered = base.open_camera()
        except RuntimeError as error:
            last_error = error
            if attempt < CAMERA_REOPEN_ATTEMPTS:
                time.sleep(CAMERA_REOPEN_DELAY_SEC)
            continue
        print("[카메라 복구] 새 장치로 다시 열었습니다. 현재 각도를 재관측합니다.")
        return recovered
    raise RuntimeError(
        "팔 카메라 USB 재연결 후 새 capture 장치를 열지 못했습니다: "
        f"{last_error}"
    ) from last_error


def print_summary(clusters: list[PumpkinCluster]) -> list[PumpkinCluster]:
    ripe = []
    counts = Counter(cluster.label() for cluster in clusters)
    print("\n========== 자동 전 범위 스캔 결과 ==========")
    print(f"중복 제거 전체 호박: {len(clusters)}개")
    print(f"주황(수확 대상): {counts['ORANGE']}개")
    print(f"초록(수확 제외): {counts['GREEN']}개")
    print(f"불확실(안전상 제외): {counts['UNKNOWN']}개")
    for index, cluster in enumerate(clusters, start=1):
        label = cluster.label()
        offsets = sorted(
            {int(round(item.commanded_offset_deg)) for item in cluster.observations}
        )
        print(
            f"{index:02d}. {label:7s} "
            f"XY=({cluster.x:+.4f}, {cluster.y:+.4f}) m "
            f"관측각={offsets}"
        )
        if label == "ORANGE" and cluster.best_orange() is not None:
            ripe.append(cluster)
    print("============================================")
    return ripe


def make_original_height_target(target: dict) -> dict:
    """Build approach stages from the saved grasp z with no extra height bias."""
    grasp_z = float(target["planned_grasp_z"])
    x, y = (float(value) for value in target["world_target_xy"])
    result = dict(target)
    result["xyz_stages"] = [
        np.asarray([x, y, grasp_z + clearance], dtype=float)
        for clearance in grasp.APPROACH_CLEARANCES_M
    ]
    return result


def park_arm(arm) -> None:
    """㉒ final park; v4/v5 replace this with joint-speed timing."""
    arm.park()


def harvest_one(
    arm,
    calibration,
    cluster: PumpkinCluster,
    default_gripper_value: float,
    harvest_index: int,
    harvest_total: int,
):
    observation = cluster.best_orange()
    if observation is None:
        return False
    target = make_original_height_target(observation.target)
    current_joints = np.asarray(arm.joints(), dtype=float)
    try:
        prealign, prealign_delta, joints_stages, _deltas = (
            multi.plan_fixed_pose_stages_from_folded_pose(
                arm,
                target["xyz_stages"],
                current_joints,
                calibration["pitch_rad"],
                calibration["roll_rad"],
            )
        )
    except (ValueError, RuntimeError) as error:
        print(f"[수확 건너뜀] {harvest_index}번 IK 실패: {error}")
        return False

    print(
        f"\n[자동 수확 {harvest_index}/{harvest_total}] "
        f"XY=({target['world_target_xy'][0]:+.4f}, "
        f"{target['world_target_xy'][1]:+.4f}) m / "
        f"집기 z={target['planned_grasp_z']:+.4f} m"
    )
    arm.move_joints(prealign, duration=multi.movement_duration(prealign_delta))
    arm.move_joints(joints_stages[0], duration=grasp.HIGH_MOVE_DURATION_SEC)
    current_stage = 0
    for index in (1, 2, 3):
        arm.move_joints(joints_stages[index], duration=grasp.LOWER_MOVE_DURATION_SEC)
        current_stage = index

    force_grasp(arm, grasp.GRIPPER_CLOSE_DURATION_SEC)
    arm.move_joints(joints_stages[2], duration=grasp.LIFT_STEP_DURATION_SEC)
    current_stage = 2
    arm.move_joints(joints_stages[1], duration=grasp.LIFT_STEP_DURATION_SEC)
    current_stage = 1
    print("30mm 상승 완료.")
    time.sleep(2.0)

    arm.move_joints(joints_stages[2], duration=grasp.LIFT_STEP_DURATION_SEC)
    current_stage = 2
    arm.move_joints(joints_stages[3], duration=grasp.LIFT_STEP_DURATION_SEC)
    current_stage = 3
    arm.open_gripper(
        duration=grasp.GRIPPER_OPEN_DURATION_SEC,
        stall_guard=True,
        wait=True,
    )
    grasp.retreat_to_central(
        arm,
        calibration,
        prealign,
        joints_stages,
        current_stage,
    )
    arm.gripper(
        default_gripper_value,
        duration=RESTORE_GRIPPER_DURATION_SEC,
        stall_guard=False,
        wait=True,
    )
    print("원위치 복귀 및 시작 시 기본 그리퍼 폭 복원 완료.")
    return True


# Server warm start (2026-11-09): the YOLO model (loaded + first inference),
# the arm camera and the OMX connection are made at server start (the
# ksam_nilarm_ready check), so the next run (Pinky's pre-scan) moves at once
# (~1.9 s saved). The run takes them; later runs open their own. Failure
# here: the run simply opens them itself as before.
_warm: dict = {}
_warm_lock = threading.Lock()


def warm_start() -> None:
    with _warm_lock:
        try:
            model = YOLO(str(base.find_model_path()))
            base.validate_model(model)
            warm_up_detector(model)
            _warm["model"] = model
            _warm["cap"] = base.open_camera()
            _warm["arm"] = OmxFollower().connect()
            print("[미리 준비] YOLO 모델·팔 카메라·OMX 연결 완료")
        except Exception as error:
            print(f"[미리 준비 생략] 수확 시작 때 다시 엽니다: {error}")


def take_warm_arm():
    """The warm OMX connection if it still answers (else None)."""
    arm = _warm.pop("arm", None)
    if arm is None:
        return None
    try:
        arm.joints()  # still powered and answering
        if hasattr(arm, "set_load"):  # profile again (servo RAM may be reset)
            arm.load = None
            arm.set_load("empty")
        return arm
    except Exception as error:
        print(f"[미리 연결 무효] 다시 연결합니다: {error}")
        try:
            arm.disconnect()
        except Exception:
            pass
        return None


# Called once every target is done (harvested or skipped), before the
# cleanup park: v5 sends a departure signal the run still owes (the last
# target was skipped, so no release sent it). None = nothing.
on_targets_done = None


def main(
    target_count: int | None = None,
    feedback_callback: FeedbackCallback | None = None,
    cancel_callback: CancelCallback | None = None,
    before_harvest: Callable[[], bool] | None = None,
) -> HarvestRunResult:
    """Scan, then harvest. ``before_harvest`` runs between the two with the
    arm at the central camera pose; False abandons the harvest. (The v5
    pre-scan gates at bin hover with the first pumpkin instead, via v4.)"""
    if target_count is not None and target_count <= 0:
        raise ValueError("target_count must be positive when specified")

    arm = None
    cap = None
    camera_opener = None
    camera_box: dict = {}
    calibration = None
    safe_to_park = False
    current_scan_offset = 0.0
    successes = 0
    detected_ripe_count = 0
    attempted_count = 0
    reset_harvest_motion_state()

    try:
        if keep_torque_on_exit:
            raise RuntimeError(
                "이전 실행이 호박을 든 채 멈춰 있습니다. 호박을 직접 빼낸 뒤 "
                "수확 서버를 재시작하세요.")
        raise_if_cancelled(cancel_callback)
        emit_feedback(feedback_callback, successes, "searching")
        timer = PhaseTimer()
        calibration = base.load_calibrations()
        angle_residuals = multi.load_angle_residuals()
        missing = [angle for angle in SCAN_OFFSETS_DEG if angle not in angle_residuals]
        if missing:
            formatted = ", ".join(f"{angle:+d}" for angle in missing)
            raise ValueError(
                "자동 수확에 필요한 각도별 XY 보정이 없습니다: " + formatted
            )
        with _warm_lock:  # a warm start still running finishes first
            model = _warm.pop("model", None)
            warm_cap = _warm.pop("cap", None)
        if model is None:
            model_path = base.find_model_path()
            print(f"YOLO 모델: {model_path}")
            model = YOLO(str(model_path))
            base.validate_model(model)
        timer.lap("보정 파일·YOLO 모델 로드")

        # The arm camera (~1.2 s) opens while the OMX connects and moves to
        # the camera pose: its first frame is needed only at the first view.
        def open_camera_async():
            try:
                camera_box["cap"] = warm_cap or base.open_camera()
            except BaseException as error:  # re-raised before the first view
                camera_box["error"] = error

        camera_opener = threading.Thread(
            target=open_camera_async, name="arm_camera_open", daemon=True)
        camera_opener.start()
        # The first inference runs while the arm initializes, not at -140 deg.
        detector_warmup = threading.Thread(
            target=warm_up_detector, args=(model,), daemon=True)
        detector_warmup.start()
        require_start()
        raise_if_cancelled(cancel_callback)
        timer.reset()  # START_AUTO 입력 대기 시간은 빼고 잰다

        arm = take_warm_arm()
        if arm is None:
            print("OMX 로봇팔에 연결합니다.")
            arm = OmxFollower().connect()
        timer.lap("OMX 연결")
        camera_joints = calibration["camera_joints"]
        base_joint1_deg = float(np.degrees(camera_joints[0]))
        default_gripper_value = initialize_arm_for_scan(
            arm, camera_joints,
            scan_view_joints(camera_joints, base_joint1_deg, SCAN_OFFSETS_DEG[0]))
        print(f"시작 시 기본 그리퍼 폭 저장: {default_gripper_value:.3f}")
        timer.lap("준비 동작 (그리퍼 + 접힘→첫 각도 또는 READY)")
        safe_to_park = True
        camera_opener.join()
        camera_opener = None
        if "error" in camera_box:
            raise camera_box["error"]
        cap = camera_box.pop("cap")
        timer.lap("팔 카메라 열기 대기")

        detector_warmup.join()
        timer.lap("YOLO 워밍업 대기")
        clusters: list[PumpkinCluster] = []
        emit_feedback(feedback_callback, successes, "scanning")
        overlap = SCAN_OVERLAP_DETECTION and observe_angle is _observe_angle
        pending = None  # (commanded, worker, result box) of the last view

        def finish_pending() -> bool:
            """Join the previous view's detection; True = end the scan early."""
            nonlocal pending
            if pending is None:
                return False
            view, worker, box = pending
            pending = None
            worker.join()
            if "error" in box:
                raise box["error"]
            view_tracks, display = box["result"]
            show_scan_display(display)
            print(f"{view:+d}도 안정 검출: {len(view_tracks)}개")
            for track in view_tracks:
                add_global_track(clusters, track)
            return should_end_scan_early(clusters, target_count)

        def detect_in_background(box, *args):
            try:
                box["result"] = detect_angle(*args)
            except BaseException as error:  # re-raised by finish_pending
                box["error"] = error

        for commanded in SCAN_OFFSETS_DEG:
            raise_if_cancelled(cancel_callback)
            view_joints = scan_view_joints(camera_joints, base_joint1_deg, commanded)
            if view_joints is None:
                print(f"[스캔 건너뜀] {commanded:+d}도: joint1 안전 범위 밖")
                continue
            delta = commanded - current_scan_offset
            print(f"\n[자동 스캔] offset {commanded:+d}도로 이동")
            safe_to_park = False
            # The direct FOLDED start already ends at the first view. 3 deg:
            # joint3 sags ~2.3 deg at every view; views are >= 30 deg apart.
            already_there = np.allclose(
                np.asarray(arm.joints(), dtype=float), view_joints,
                atol=np.radians(3.0))
            if not already_there:
                move_to_scan_view(arm, view_joints, commanded, delta)
            current_scan_offset = float(commanded)
            timer.lap(f"{commanded:+d}도 이동")
            wait_for_scan_settle(
                arm,
                view_joints,
                base.SETTLE_TIME_SEC,
                cancel_callback,
            )
            timer.lap(f"{commanded:+d}도 안정 대기")
            measured = np.asarray(arm.joints(), dtype=float)
            measured_offset = float(np.degrees(measured[0])) - base_joint1_deg
            if overlap:
                frames, cap = capture_angle(cap, float(commanded))
                timer.lap(f"{commanded:+d}도 촬영")
                end_early = finish_pending()  # the previous view, detected meanwhile
                box: dict = {}
                worker = threading.Thread(
                    target=detect_in_background, name="scan_detect", daemon=True,
                    args=(box, model, frames, calibration, angle_residuals,
                          float(commanded), measured_offset))
                worker.start()
                pending = (commanded, worker, box)
                raise_if_cancelled(cancel_callback)
                if end_early:
                    print("[적응형 스캔] 보수적 종료 조건을 충족해 남은 각도를 생략합니다.")
                    break
                continue
            tracks, cap = observe_angle(
                model,
                cap,
                calibration,
                angle_residuals,
                float(commanded),
                measured_offset,
            )
            raise_if_cancelled(cancel_callback)
            timer.lap(f"{commanded:+d}도 촬영·검출")
            print(f"{commanded:+d}도 안정 검출: {len(tracks)}개")
            for track in tracks:
                add_global_track(clusters, track)
            if should_end_scan_early(clusters, target_count):
                print("[적응형 스캔] 보수적 종료 조건을 충족해 남은 각도를 생략합니다.")
                break

        finish_pending()  # the last view's detection
        timer.lap("마지막 각도 검출 대기")
        print("\n전 범위 스캔 완료.")
        cap.release()
        cap = None
        cv2.destroyAllWindows()
        timer.lap("카메라 해제 (여기까지 = 연결~스캔 끝)")

        raise_if_cancelled(cancel_callback)
        ripe_clusters = print_summary(clusters)
        timer.reset()  # 수확 시작 확인(Enter) 대기 시간은 빼고 잰다
        detected_ripe_count = len(ripe_clusters)
        if (ripe_clusters and HARVEST_FROM_LAST_SCAN_VIEW
                and before_harvest is None):
            # Same folded camera pose, only joint1 differs: the first
            # prealign rotates straight from here.
            print("중앙 복귀 없이 마지막 스캔 위치에서 바로 수확합니다.")
        else:
            print("중앙 접힘 자세로 복귀합니다.")
            arm.move_joints(
                camera_joints,
                duration=post_scan_return_duration(current_scan_offset),
            )
            current_scan_offset = 0.0
        safe_to_park = True
        if not ripe_clusters:
            print("수확 가능한 주황 호박이 없습니다.")
            emit_feedback(feedback_callback, successes, "failed")
            return HarvestRunResult(
                successes,
                detected_ripe_count,
                attempted_count,
            )
        timer.lap("스캔 후 복귀")
        ripe_clusters = prepare_harvest_targets(
            arm,
            calibration,
            ripe_clusters,
        )
        timer.lap("수확 목표 사전 계산 (IK)")
        # Pre-scan: hold here (camera released, arm at the central pose)
        # until Pinky's /harvest goal arrives; the scan is never repeated.
        if before_harvest is not None and not before_harvest():
            raise ScanCancelled
        print(f"{AUTO_COUNTDOWN_SEC}초 후 주황 호박 자동 집기를 시작합니다.")
        for remaining in range(AUTO_COUNTDOWN_SEC, 0, -1):
            raise_if_cancelled(cancel_callback)
            print(f"자동 집기 시작까지 {remaining}초")
            time.sleep(1.0)

        field = list(clusters)  # every pumpkin seen (+ re-scan extras)
        extra_found: list = []

        def look_again(cluster, pending=()):
            """Re-scan the side (plus or minus views) that saw `cluster`, from
            the view that saw it: the ripe cluster still there (new position),
            or None. Stops at the first view that finds it (2026-11-09: no
            more views, straight to the grasp), else ends folded at the
            side's last view."""
            seen = float(cluster.best_orange().commanded_offset_deg)
            views = [(angle, scan_view_joints(camera_joints, base_joint1_deg, angle))
                     for angle in rescan_offsets(seen)]
            views = [(angle, view) for angle, view in views if view is not None]
            if not views:
                return None
            print("[재스캔] " + ", ".join(f"{a:+d}" for a, _v in views)
                  + "도에서 다시 찾습니다.")
            found = []
            previous = None
            look_cap = None
            match = None
            try:
                for angle, view in views:
                    raise_if_cancelled(cancel_callback)
                    move_to_scan_view(arm, view, angle,
                                      angle if previous is None else angle - previous)
                    previous = angle
                    if look_cap is None:  # opens during the first move's settle
                        look_cap = base.open_camera()
                    wait_for_scan_settle(arm, view, base.SETTLE_TIME_SEC, cancel_callback)
                    measured = np.asarray(arm.joints(), dtype=float)
                    tracks, look_cap = observe_angle(
                        model, look_cap, calibration, angle_residuals, float(angle),
                        float(np.degrees(measured[0])) - base_joint1_deg)
                    for track in tracks:
                        add_global_track(found, track)
                    match = nearest_ripe_cluster(
                        found, cluster.x, cluster.y, GRASP_RETRY_MATCH_DISTANCE_M,
                        pending)
                    if match is not None:
                        if angle != views[-1][0]:
                            print(f"[재스캔] {angle:+d}도에서 찾음: 남은 각도는 "
                                  "생략하고 바로 집습니다.")
                        break
            finally:
                if look_cap is not None:
                    look_cap.release()
                cv2.destroyAllWindows()
            if match is None:
                print(f"[재스캔] 원래 자리 {GRASP_RETRY_MATCH_DISTANCE_M * 100:.0f}cm "
                      "안에서 남은 목표가 아닌 익은 호박을 찾지 못했습니다.")
            else:
                print(f"[재스캔] 다시 찾음: XY=({match.x:+.4f}, {match.y:+.4f}) m "
                      f"(처음 {cluster.x:+.4f}, {cluster.y:+.4f})")
            # The match counts as expected: a pumpkin pushed by the miss
            # (> RESCAN_EXTRA_MATCH_M) is not an extra too (8th counted it as
            # one more green, so defect_done never went out).
            extra_found[:] = rescan_extras(
                found, field + ([match] if match is not None else []))
            for extra in extra_found:
                print(f"[재스캔 추가] 남은 목록에 없던 {extra.label()} 호박 발견: "
                      f"XY=({extra.x:+.4f}, {extra.y:+.4f}) m -> 수확 목록에 추가")
            return match

        harvest_total = (
            target_count if target_count is not None else len(ripe_clusters))
        for position, cluster in enumerate(ripe_clusters):
            if target_count is not None and successes >= target_count:
                break
            raise_if_cancelled(cancel_callback)
            harvest_index = successes + 1
            emit_feedback(feedback_callback, successes, "grasping")
            safe_to_park = False
            attempted_count += 1
            harvested = harvest_one(
                arm,
                calibration,
                cluster,
                default_gripper_value,
                harvest_index,
                harvest_total,
            )
            if harvested is GRASP_MISSED:
                # Missed (gripper shut on nothing; arm open at +80 mm): look
                # again and retry that pumpkin once.
                raise_if_cancelled(cancel_callback)
                retry = look_again(cluster, ripe_clusters[position + 1:])
                if extra_found:
                    insert_rescan_extras(ripe_clusters, position, extra_found)
                    field.extend(extra_found)
                    if target_count is None:
                        harvest_total += len(extra_found)
                    extra_found.clear()
                harvested = False
                if retry is not None:
                    raise_if_cancelled(cancel_callback)
                    harvested = harvest_one(
                        arm,
                        calibration,
                        retry,
                        default_gripper_value,
                        harvest_index,
                        harvest_total,
                    )
                if harvested is GRASP_MISSED:
                    print(f"[집기 실패] {harvest_index}번 호박을 다시 놓쳤습니다. 건너뜁니다.")
                    angle = rescan_offsets(
                        float(cluster.best_orange().commanded_offset_deg))[-1]
                    fold_view = scan_view_joints(camera_joints, base_joint1_deg, angle)
                    if fold_view is not None:  # from +80 mm back to a folded view
                        move_to_scan_view(arm, fold_view, angle, angle)
                    harvested = False
            # harvest_one returns only after staying at, or returning to, the
            # calibrated central folded pose. Exceptions keep this flag false.
            safe_to_park = True
            if harvested:
                successes += 1
                emit_feedback(feedback_callback, successes, "placing")
            elif target_count is None:
                # Skipped: one fewer in the run, so the real last pumpkin
                # still gets is_last (index == total): the departure signal
                # at its release and the fast last cleanup / park.
                harvest_total -= 1
            raise_if_cancelled(cancel_callback)
        print(
            f"\n자동 집기 검증 완료: 주황 {len(ripe_clusters)}개 중 "
            f"{successes}개 성공"
        )
        if on_targets_done is not None:  # before the cleanup park (finally)
            on_targets_done(successes)
        completed = (
            successes >= len(ripe_clusters)  # (+ re-scan extras)
            if target_count is None
            else successes >= target_count
        )
        emit_feedback(
            feedback_callback,
            successes,
            "completed" if completed else "failed",
        )
        return HarvestRunResult(
            successes,
            detected_ripe_count,
            attempted_count,
        )

    except ScanCancelled:
        print("사용자가 자동 스캔을 취소했습니다. 수확하지 않습니다.")
        if arm is not None and calibration is not None:
            prepare_arm_for_cleanup(arm)
            arm.move_joints(
                calibration["camera_joints"],
                duration=scan_movement_duration(current_scan_offset),
            )
            safe_to_park = True
        emit_feedback(feedback_callback, successes, "cancelled")
        return HarvestRunResult(
            successes,
            detected_ripe_count,
            attempted_count,
            cancelled=True,
        )
    except KeyboardInterrupt:
        safe_to_park = False
        print("\n사용자가 중단했습니다. 자동 추가 이동을 생략합니다.")
        print("로봇과 호박을 직접 받치고 상태를 확인하세요.")
        emit_feedback(feedback_callback, successes, "cancelled")
        return HarvestRunResult(
            successes,
            detected_ripe_count,
            attempted_count,
            cancelled=True,
        )
    except Exception as error:
        emit_feedback(feedback_callback, successes, "failed")
        raise HarvestExecutionError(str(error), successes) from error
    finally:
        if camera_opener is not None:  # failed before the first view
            camera_opener.join()
            cap = camera_box.pop("cap", cap)
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()
        if arm is not None and keep_torque_on_exit:
            print("호박을 든 채 토크를 유지하고 연결만 종료합니다. "
                  "호박을 직접 받친 뒤 로봇팔 전원을 끄세요.")
            try:
                arm.disconnect(torque_off=False)
            except Exception as error:
                print(f"연결 종료 중 오류: {error}")
        elif arm is not None:
            try:
                recovered_for_cleanup = prepare_arm_for_cleanup(arm)
                if recovered_for_cleanup:
                    safe_to_park = True
                if safe_to_park:
                    print("정리 자세로 이동합니다.")
                    park_arm(arm)
                else:
                    print("자동 정리 자세를 생략합니다. 로봇 상태를 직접 확인하세요.")
            finally:
                try:
                    arm.disconnect()
                except Exception as error:
                    print(f"연결 종료 중 오류: {error}")
                print("로봇팔 연결을 종료했습니다.")


if __name__ == "__main__":
    main()
