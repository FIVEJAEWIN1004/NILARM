"""Competition scan-angle selection tests."""

from arm_control_pkg.pumpkin_harvest import (
    pumpkin_auto_scan_count_orange_harvest as scan,
)
from arm_control_pkg.pumpkin_harvest import (
    pumpkin_multiangle_approach_validation as multi,
)


def test_competition_scan_uses_only_required_views():
    assert scan.SCAN_OFFSETS_DEG == (-130, -100, -60, 70, 100, 130)


def test_skipped_views_remain_available_for_calibration():
    skipped = {-140, -110, -80, -70, -50, -20, 0, 10, 40, 140}  # old right views too
    assert skipped.isdisjoint(scan.SCAN_OFFSETS_DEG)
    assert skipped.issubset(multi.ALLOWED_OFFSETS_DEG)
    assert set(scan.SCAN_OFFSETS_DEG).issubset(multi.ALLOWED_OFFSETS_DEG)


def test_calibration_tool_offers_exactly_the_scan_views():
    from arm_control_pkg.pumpkin_harvest.tools import (
        pumpkin_multiangle_xy_micro_adjust as tool,
    )
    assert tuple(tool.CALIBRATION_OFFSETS_DEG) == scan.SCAN_OFFSETS_DEG
    assert set(tool.CALIBRATION_OFFSETS_DEG).issubset(multi.ALLOWED_OFFSETS_DEG)
