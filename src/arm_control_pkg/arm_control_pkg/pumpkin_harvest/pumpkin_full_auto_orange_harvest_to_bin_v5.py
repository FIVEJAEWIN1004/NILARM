#!/usr/bin/env python3
"""Competition-output version of the v4 full-auto orange harvester.

After full-angle scanning and duplicate removal, ripe pumpkins are divided by
OMX base Y: positive Y is zone A and negative Y is zone B.  The mandatory
competition line is printed exactly as ``A-N / B-N`` before Enter starts the
harvest.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable

import numpy as np

from . import pumpkin_auto_scan_count_orange_harvest as scan
from . import pumpkin_full_auto_orange_harvest_to_bin_v2 as v2
from . import pumpkin_full_auto_orange_harvest_to_bin_v4 as v4


# Existing A/B convention: +joint1 / +robot-Y side is A, -Y side is B.
A_IS_POSITIVE_Y = True
COMPETITION_TITLE = "제7회 본선 출력"  # harvest_8th swaps it during its runs
# Ripe bin release height above the taught drop pose (harvest_8th: 0.040).
# The slow load (from the 7th pumpkin) stays 30 mm whatever this is.
BIN_DROP_RAISE_M = 0.050
_SPEED_CONFIGURED = False


def zone_for_cluster(cluster: scan.PumpkinCluster) -> str:
    if A_IS_POSITIVE_Y:
        return "A" if float(cluster.y) >= 0.0 else "B"
    return "A" if float(cluster.y) <= 0.0 else "B"


def print_competition_summary(
    clusters: list[scan.PumpkinCluster],
    require_confirmation: bool = True,
    display_result_callback: Callable[[str], None] | None = None,
) -> list[scan.PumpkinCluster]:
    """Print maturity totals and the required A-N / B-N ripe-fruit line."""
    ripe = v2._ORIGINAL_PRINT_SUMMARY(clusters)
    v2.record_field(clusters)  # v4's map-aware fold skip
    maturity_counts = Counter(cluster.label() for cluster in clusters)

    a_ripe = sum(zone_for_cluster(cluster) == "A" for cluster in ripe)
    b_ripe = sum(zone_for_cluster(cluster) == "B" for cluster in ripe)

    print("\n========== Pumpkin Count ==========")
    print(f"Orange Pumpkin - {maturity_counts['ORANGE']}")
    print(f"Green Pumpkin - {maturity_counts['GREEN']}")
    if maturity_counts["UNKNOWN"]:
        print(f"Unknown Pumpkin - {maturity_counts['UNKNOWN']}")
    print("===================================")

    display_result = f"A-{a_ripe} / B-{b_ripe}"
    print(f"\n========== {COMPETITION_TITLE} ==========")
    print(display_result)
    print("======================================")

    if display_result_callback is not None:
        try:
            display_result_callback(display_result)
        except Exception as error:
            print(f"[경고] LCD 결과 publish 실패(수확은 계속): {error}")

    if ripe and require_confirmation:
        input(
            "로봇팔이 접힌 스캔 자세에 있습니다. 주변을 확인한 뒤 "
            "익은 과실 수확을 시작하려면 Enter: "
        )
    return ripe


def run_harvest(
    target_count: int | None = None,
    require_start_confirmation: bool = False,
    require_harvest_confirmation: bool = False,
    feedback_callback: scan.FeedbackCallback | None = None,
    cancel_callback: scan.CancelCallback | None = None,
    display_result_callback: Callable[[str], None] | None = None,
    require_departure_confirmation: bool = False,
    before_harvest: Callable[[], bool] | None = None,
) -> scan.HarvestRunResult:
    """Run the verified v5 flow with optional ROS-facing controls."""
    global _SPEED_CONFIGURED
    if not _SPEED_CONFIGURED:
        v4.configure_selective_speed()
        _SPEED_CONFIGURED = True

    # Set on every run: the server process reuses this module across goals.
    # harvest_one records which pumpkin is in hand; the gate (v4 calls it only
    # for is_last, after ⑲ rise + settle) sends ㉔ departure_ready once.
    in_hand = {"index": 0, "total": 0, "sent": False}

    def harvest_one(arm, calibration, cluster, gripper, index, total):
        in_hand.update(index=index, total=total)
        return v2.harvest_one_direct(
            arm, calibration, cluster, gripper, index, total)

    def departure_gate() -> None:
        if require_departure_confirmation:
            v4.wait_for_manual_departure_signal()
        else:
            v4.continue_without_departure_signal()
        # is_last means index == total, so harvested_count == total here.
        if (
            not v4.ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE
            or in_hand["sent"]
            or in_hand["index"] != in_hand["total"]
            or (cancel_callback is not None and cancel_callback())
        ):
            return
        in_hand["sent"] = True
        print("[출발 허가] 마지막 호박 "
              + ("그리퍼 열림" if v4.DEPARTURE_AT_LAST_RELEASE else "상승 완료")
              + ". Pinky 출발을 허가합니다.")
        scan.emit_feedback(feedback_callback, in_hand["index"], "departure_ready")
        print("[로봇팔 정리] Pinky 출발 후 마지막 정리 자세를 계속 수행합니다.")

    def targets_done(successes) -> None:
        # The last target was skipped (missed / not found again): no release
        # sent the signal, so Pinky departs now instead of after the park.
        if (v4.ENABLE_PINKY_DEPARTURE_AFTER_LAST_RISE and not in_hand["sent"]
                and successes > 0
                and not (cancel_callback is not None and cancel_callback())):
            in_hand["sent"] = True
            print("[출발 허가] 남은 호박을 못 잡고 끝났습니다. 정리 전에 Pinky "
                  "출발을 허가합니다.")
            scan.emit_feedback(feedback_callback, successes, "departure_ready")
        v4.after_last_target(successes)
        v4._last_pumpkin_cleanup_completed = True  # the fast final park too

    v4.departure_signal_gate = departure_gate
    scan.on_targets_done = targets_done
    # Pre-scan: grasp the first pumpkin, then wait at bin hover for /harvest.
    v4.wait_at_hover_before_first_drop = before_harvest

    # Release 50 mm above the taught drop pose: the pumpkin falls into the
    # bin, the arm descends and rises 50 mm less (0.0 = the taught pose).
    # From v2.SLOW_LOAD_FROM_PUMPKIN on: release lower (the pumpkin falls
    # less into the filling bin), still 30 mm above the taught pose.
    v2.DROP_RAISE_M = 0.050 - v4.SLOW_LOAD_DROP_LOWER_M  # not BIN_DROP_RAISE_M
    _, v2._BIN_SLOW_DROP_JOINTS, _ = v2.load_adjusted_bin_poses()
    v2.DROP_RAISE_M = BIN_DROP_RAISE_M
    (
        v2._BIN_HOVER_JOINTS,
        v2._BIN_DROP_JOINTS,
        saved_drop_m,
    ) = v2.load_adjusted_bin_poses()
    v4.reset_bin_side_poses()  # plus side: shifted per pumpkin at the grasp

    calibration = scan.base.load_calibrations()
    v2._BIN_FOLDED_JOINTS = np.asarray(
        calibration["camera_joints"], dtype=float
    ).copy()
    v2._BIN_FOLDED_JOINTS[0] = v2._BIN_HOVER_JOINTS[0]

    # Preserve v4's safer release sequence:
    # open -> rise to hover -> restore gripper width -> fold.
    v2.deposit_and_prepare_next = v4.deposit_open_then_rise

    print("새 적재함 자세를 그대로 불러왔습니다:", v2.BIN_POSE_PATH)
    print("적재함 상공 [deg]:", np.round(np.degrees(v2._BIN_HOVER_JOINTS), 1))
    print("적재함 놓기 [deg]:", np.round(np.degrees(v2._BIN_DROP_JOINTS), 1))
    print(f"저장된 상공→놓기 하강량: {saved_drop_m * 1000:.1f} mm")
    print("A 구역: 로봇 기준 +Y / B 구역: 로봇 기준 -Y")
    print("본선 출력 형식: A-[익은 과실 수] / B-[익은 과실 수]")

    if require_start_confirmation:
        scan.require_start = v2.require_full_auto_start
    else:
        scan.require_start = lambda: None
    scan.add_global_track = v2.add_global_track_one_to_one
    scan.print_summary = lambda clusters: print_competition_summary(
        clusters,
        require_confirmation=require_harvest_confirmation,
        display_result_callback=display_result_callback,
    )
    scan.harvest_one = harvest_one
    scan.AUTO_COUNTDOWN_SEC = 0
    return scan.main(
        target_count=target_count,
        feedback_callback=feedback_callback,
        cancel_callback=cancel_callback,
    )


def main() -> None:
    run_harvest(
        target_count=None,
        require_start_confirmation=True,
        require_harvest_confirmation=True,
    )


if __name__ == "__main__":
    main()
