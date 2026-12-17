"""LAPTOP read-only arm checks for `ksam_check` (via run_harvest_server.sh).

Prints one line per check: ``OK|WARN|FAIL<TAB>item<TAB>detail``.
Never enables torque, moves the arm, or opens a camera stream: servos are
only pinged / read (hardware error, input voltage), the camera is found by
its V4L2 name and formats.

    python3 -m arm_control_pkg.pumpkin_harvest.preflight
"""

from __future__ import annotations

import sys

from omx_f import config as omx_config
from omx_f.bus import DynamixelBus

from . import arm_camera
from . import pumpkin_auto_scan_count_orange_harvest as scan
from . import pumpkin_detected_approach_validation as base
from . import pumpkin_multiangle_approach_validation as multi

SERVO_IDS = (*omx_config.JOINT_IDS.values(), omx_config.GRIPPER_ID)
PRESENT_INPUT_VOLTAGE = (144, 2)  # X-series, 0.1 V
ERROR_BITS = {0: "입력 전압", 2: "과열", 3: "엔코더", 4: "전기 충격", 5: "과부하"}


def line(status: str, item: str, detail: str) -> str:
    return f"{status}\t{item}\t{detail}"


def check_calibration() -> list[str]:
    try:
        base.load_calibrations()
        residuals = multi.load_angle_residuals()
        spatial = multi.load_angle_spatial_samples()
    except Exception as error:  # noqa: BLE001 - report every failure
        return [line("FAIL", "팔 캘리브레이션", f"보정 파일 오류: {error}")]
    missing = [a for a in scan.SCAN_OFFSETS_DEG if a not in residuals]
    if missing:
        return [line("FAIL", "팔 캘리브레이션",
                     f"스캔 각도 보정 없음: {missing} (수확 시작 시 바로 실패)")]
    cells = ", ".join(f"{a:+d}:{len(spatial.get(a, []))}" for a in scan.SCAN_OFFSETS_DEG)
    return [line("OK", "팔 캘리브레이션", f"9점·각도별 보정 정상 (화면 보정칸 {cells})")]


def check_defect_bin() -> list[str]:
    """8th KSAM (harvest_8th) defect bin; WARN only: the 7th run needs none."""
    try:
        from . import harvest_8th
        harvest_8th.load_defect_bin_poses()
    except Exception as error:  # noqa: BLE001 - report every failure
        return [line("WARN", "불량 적재함 (8회)",
                     f"{str(error).splitlines()[0]} -> "
                     "pumpkin_new_bin_pose_teach --defect (ksam_nilarm_8th 수확 시작 시 실패)")]
    return [line("OK", "불량 적재함 (8회)", "자세 파일 정상")]


def check_model() -> list[str]:
    try:
        return [line("OK", "YOLO 모델", str(base.find_model_path()))]
    except FileNotFoundError as error:
        return [line("FAIL", "YOLO 모델", str(error).splitlines()[0])]


def check_camera(find=arm_camera.find_arm_camera) -> list[str]:
    try:
        device, name = find()
    except Exception as error:  # noqa: BLE001
        return [line("FAIL", "팔 카메라",
                     f"{str(error).splitlines()[0]} -> USB 케이블/허브 확인")]
    return [line("OK", "팔 카메라", f"{device} ({name})")]


def check_servos(bus_factory=DynamixelBus, port=omx_config.PORT) -> list[str]:
    bus = bus_factory(port)
    try:
        bus.connect()
    except Exception as error:  # noqa: BLE001
        text = str(error)
        if "다른 프로세스" in text:
            return [line("WARN", "팔 서보",
                         f"{port} 사용 중 (수확/prescan 진행 중이면 정상). "
                         "멈춰 있을 때 다시 점검하세요")]
        return [line("FAIL", "팔 서보", text.replace("\n", " ") +
                     " -> OMX USB 케이블 확인")]
    try:
        found = bus.scan(SERVO_IDS)
        missing = [i for i in SERVO_IDS if i not in found]
        if missing:
            return [line("FAIL", "팔 서보",
                         f"응답 없는 서보 ID {missing} -> 팔 전원(어댑터) 켜졌는지, "
                         "서보 케이블 확인")]
        errors = bus.alerting(SERVO_IDS)
        volts = bus.read(SERVO_IDS[0], PRESENT_INPUT_VOLTAGE) / 10.0
    finally:
        bus.disconnect()
    if errors:
        detail = ", ".join(
            f"ID {i}: " + "/".join(n for b, n in ERROR_BITS.items() if v >> b & 1)
            for i, v in errors.items())
        return [line("FAIL", "팔 서보",
                     f"하드웨어 에러 {detail} -> 팔 전원을 껐다 켜세요")]
    return [line("OK", "팔 서보", f"6개 응답, 에러 없음, 입력 전압 {volts:.1f} V")]


def main() -> int:
    lines = check_calibration() + check_defect_bin() + check_model() + check_camera() + check_servos()
    print("\n".join(lines))
    return 1 if any(item.startswith("FAIL") for item in lines) else 0


if __name__ == "__main__":
    sys.exit(main())
