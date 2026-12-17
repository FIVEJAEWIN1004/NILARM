#!/usr/bin/env python3
"""Measure the arm tip's residual vibration after a fast move (for the ZV
input shaper, joint_trajectory.SHAPER_FREQ_HZ / SHAPER_DAMPING).

The arm swings joint1 between two folded scan-height poses (the calibrated
camera pose at JOINT1_A_DEG / JOINT1_B_DEG) on the "transit" profile, then
records for RECORD_SEC: the wrist camera image shift (phase correlation:
it also sees link flex and gear backlash) and the joint encoders. It prints
the dominant frequency and damping ratio, and with --compare repeats the
swing with the ZV shaper at that frequency to show the residual amplitude
before / after. Nothing else moves; the gripper is not used.

    python3 -m arm_control_pkg.pumpkin_harvest.tools.arm_vibration_measure [--compare]
"""

from __future__ import annotations

import math
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

JOINT1_A_DEG = 40.0
JOINT1_B_DEG = 100.0
RECORD_SEC = 2.0
# The servo may still be moving when the command ends (it lagged 44 deg at
# 2026-11-07: commanded 346 deg/s, real ~195): analyse only after it is
# within SETTLE_BAND_DEG of its final angle.
SETTLE_BAND_DEG = 0.3
SWINGS = 3                 # per setting, results averaged
FREQ_BAND_HZ = (1.5, 14.0)  # camera ~30 fps: below its Nyquist
LOG_DIR = Path(__file__).resolve().parents[5] / ".nilarm_logs"


def dominant_mode(t, x, band=FREQ_BAND_HZ):
    """(frequency Hz, damping ratio, peak-to-peak) of a decaying signal x(t)
    (uneven samples): resampled, detrended to its final value, FFT peak in
    `band`, damping from the log decrement of successive same-sign peaks."""
    t, x = np.asarray(t, dtype=float), np.asarray(x, dtype=float)
    if len(t) < 8 or t[-1] - t[0] < 0.3:
        return None
    rate = 200.0
    grid = np.arange(t[0], t[-1], 1.0 / rate)
    y = np.interp(grid, t, x)
    y = y - np.mean(y[-max(3, len(y) // 5):])
    ptp = float(np.ptp(y))
    n = 1 << int(math.ceil(math.log2(len(y) * 8)))
    spectrum = np.abs(np.fft.rfft(y * np.hanning(len(y)), n))
    freqs = np.fft.rfftfreq(n, 1.0 / rate)
    mask = (freqs >= band[0]) & (freqs <= band[1])
    if not np.any(mask) or ptp <= 0.0:
        return None
    freq = float(freqs[mask][np.argmax(spectrum[mask])])
    period = int(round(rate / freq))
    peaks = [i for i in range(1, len(y) - 1)
             if y[i] >= y[i - 1] and y[i] > y[i + 1] and y[i] > 0.0]
    peaks = [p for k, p in enumerate(peaks) if k == 0 or p - peaks[k - 1] > period // 2]
    damping = 0.05
    if len(peaks) >= 2 and y[peaks[1]] > 0.0:
        cycles = max(1, round((peaks[-1] - peaks[0]) / period))
        decrement = math.log(y[peaks[0]] / max(y[peaks[-1]], 1e-9)) / cycles
        damping = decrement / math.sqrt(4.0 * math.pi ** 2 + decrement ** 2)
    return freq, min(max(damping, 0.0), 0.5), ptp


class CameraRecorder:
    """Frames -> cumulative image shift (px) with timestamps, in a thread."""

    def __init__(self, cap):
        import cv2
        self.cv2, self.cap = cv2, cap
        self.samples = []
        self.running = False

    def _run(self):
        cv2 = self.cv2
        previous, position = None, np.zeros(2)
        while self.running:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                continue
            now = time.monotonic()
            gray = np.float32(cv2.cvtColor(cv2.resize(frame, (320, 240)), cv2.COLOR_BGR2GRAY))
            if previous is not None:
                (dx, dy), _response = cv2.phaseCorrelate(previous, gray)
                position = position + (dx, dy)
                self.samples.append((now, *position))
            previous = gray

    def start(self):
        self.samples, self.running = [], True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)
        return self.samples


def swing_and_record(arm, recorder, pose_from, pose_to, log_rows, label):
    from .. import pumpkin_full_auto_orange_harvest_to_bin_v4 as v4

    v4.move_on_profile(arm, pose_from, 0.3, "측정 준비")
    time.sleep(1.0)  # let the previous vibration die
    v4.move_on_profile(arm, pose_to, 0.3, f"측정 이동 ({label})")
    stop = time.monotonic()
    recorder.start()
    joints = []
    while time.monotonic() - stop < RECORD_SEC:
        joints.append((time.monotonic(), *np.degrees(np.asarray(arm.joints(), dtype=float))))
    camera = recorder.stop()
    for row in camera:
        log_rows.append((label, "camera", *row))
    for row in joints:
        log_rows.append((label, "joints", *row))
    results = {}
    settled_at = stop
    if len(joints) >= 8:
        jnt = np.asarray(joints)
        j1 = jnt[:, 1]
        near = np.flatnonzero(np.abs(j1 - j1[-1]) < SETTLE_BAND_DEG)
        first = int(near[0]) if len(near) else 0
        settled_at = float(jnt[first, 0])
        direction = np.sign(j1[-1] - j1[0]) or 1.0
        results["lag_deg"] = float(abs(j1[-1] - j1[0]))
        results["overshoot_deg"] = float(max(0.0, np.max((j1 - j1[-1]) * direction)))
        speed = np.abs(np.gradient(j1, jnt[:, 0]))
        results["real_speed_dps"] = float(np.percentile(speed[:first + 1], 90)) if first else 0.0
        for j in range(1, 5):
            results[f"joint{j}"] = dominant_mode(jnt[first:, 0], jnt[first:, j])
    if len(camera) >= 8:
        cam = np.asarray(camera)
        cam = cam[cam[:, 0] >= settled_at]
        if len(cam) >= 8:
            axis = 1 + int(np.argmax(np.ptp(cam[:, 1:], axis=0)))
            results["camera"] = dominant_mode(cam[:, 0], cam[:, axis])
    return results


def summarize(name, runs):
    modes = [r[name] for r in runs if r.get(name)]
    if not modes:
        return None
    f = float(np.median([m[0] for m in modes]))
    z = float(np.median([m[1] for m in modes]))
    p = float(np.median([m[2] for m in modes]))
    return f, z, p


def main() -> int:
    from .. import joint_trajectory
    from .. import pumpkin_auto_scan_count_orange_harvest as scan
    from .. import pumpkin_full_auto_orange_harvest_to_bin_v4 as v4

    compare = "--compare" in sys.argv[1:]
    v4.configure_selective_speed()
    calibration = scan.base.load_calibrations()
    camera_joints = np.asarray(calibration["camera_joints"], dtype=float)
    pose_a, pose_b = camera_joints.copy(), camera_joints.copy()
    pose_a[0], pose_b[0] = math.radians(JOINT1_A_DEG), math.radians(JOINT1_B_DEG)
    print("로봇팔 끝 진동 측정: 접힌 스캔 자세에서 joint1을 "
          f"{JOINT1_A_DEG:+.0f}° ↔ {JOINT1_B_DEG:+.0f}°로 빠르게 돌립니다 (transit 프로파일).")
    print("팔 주변을 비우세요. 그리퍼는 움직이지 않습니다.")
    input("시작하려면 Enter (취소 Ctrl+C): ")
    arm = cap = None
    log_rows = []
    try:
        cap = scan.base.open_camera()
        recorder = CameraRecorder(cap)
        arm = scan.OmxFollower().connect()
        v2 = v4.v2
        v2.set_motion_load(arm, "empty")
        arm.move_joints(pose_a, duration=3.0)
        v2.set_motion_load(arm, "transit")
        joint_trajectory.SHAPER_FREQ_HZ = None
        runs = []
        for k in range(SWINGS):
            a, b = (pose_a, pose_b) if k % 2 == 0 else (pose_b, pose_a)
            runs.append(swing_and_record(arm, recorder, a, b, log_rows, f"plain{k}"))
        print("\n========== 셰이퍼 없이 ==========")
        for key, label in (("lag_deg", "명령 끝날 때 남은 각도"),
                           ("real_speed_dps", "실제 joint1 속도"),
                           ("overshoot_deg", "목표 지나침")):
            values = [r[key] for r in runs if key in r]
            if values:
                print(f"{label}: {np.median(values):.1f}")
        for name in ("joint1", "joint2", "joint3", "joint4", "camera"):
            mode = summarize(name, runs)
            if mode:
                unit = "px (카메라 ~16 fps: 참고용)" if name == "camera" else "deg"
                print(f"{name:8s}: {mode[0]:5.2f} Hz, 감쇠비 {mode[1]:.3f}, "
                      f"흔들림 {mode[2]:.2f} {unit}")
        best = summarize("joint1", runs)
        if best is None:
            print("진동을 찾지 못했습니다 (흔들림이 작거나 카메라 영상이 없음).")
            return 1
        print(f"\n추천: joint_trajectory.SHAPER_FREQ_HZ = {best[0]:.2f}, "
              f"SHAPER_DAMPING = {best[1]:.3f}")
        if compare:
            joint_trajectory.SHAPER_FREQ_HZ = best[0]
            joint_trajectory.SHAPER_DAMPING = best[1]
            shaped = []
            for k in range(SWINGS):
                a, b = (pose_a, pose_b) if k % 2 == 0 else (pose_b, pose_a)
                shaped.append(swing_and_record(arm, recorder, a, b, log_rows, f"shaped{k}"))
            print("\n========== 셰이퍼 적용 ==========")
            for name in ("joint1", "camera"):
                before, after = summarize(name, runs), summarize(name, shaped)
                if before and after:
                    print(f"{name:8s}: 흔들림 {before[2]:.2f} → {after[2]:.2f} "
                          f"({(1 - after[2] / before[2]) * 100:+.0f}% 감소)")
        return 0
    finally:
        joint_trajectory.SHAPER_FREQ_HZ = None
        if log_rows:
            LOG_DIR.mkdir(parents=True, exist_ok=True)
            path = LOG_DIR / f"vibration_{datetime.now():%Y%m%d_%H%M%S}.csv"
            with path.open("w", encoding="utf-8") as out:
                for row in log_rows:
                    out.write(",".join(str(v) for v in row) + "\n")
            print(f"기록: {path}")
        if cap is not None:
            cap.release()
        if arm is not None:
            try:
                v4.v2.set_motion_load(arm, "empty")
                arm.move_joints(camera_joints, duration=3.0)
                arm.park()
            finally:
                arm.disconnect()
                print("로봇팔 연결을 종료했습니다.")


if __name__ == "__main__":
    sys.exit(main())
