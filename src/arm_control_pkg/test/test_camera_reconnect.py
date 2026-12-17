"""Camera reconnect tests without opening hardware."""

from types import SimpleNamespace

import numpy as np
import pytest

from arm_control_pkg.pumpkin_harvest import (
    pumpkin_auto_scan_count_orange_harvest as scan,
)


class FakeCapture:
    def __init__(self, frames):
        self.frames = list(frames)
        self.released = False

    def read(self):
        if not self.frames:
            return False, None
        return self.frames.pop(0)

    def release(self):
        self.released = True


def test_reopen_releases_dead_node_and_returns_new_capture(monkeypatch):
    dead = FakeCapture([])
    recovered = FakeCapture([])
    monkeypatch.setattr(scan.base, "open_camera", lambda: recovered)

    assert scan.reopen_arm_camera(dead, 1) is recovered
    assert dead.released


def test_observe_angle_restarts_on_reconnected_camera(monkeypatch):
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    dead = FakeCapture([(False, None)] * (scan.SCAN_FLUSH_FRAMES + 1))
    recovered = FakeCapture(
        [(True, frame)] * (scan.SCAN_FLUSH_FRAMES + scan.SCAN_FRAME_COUNT)
    )
    monkeypatch.setattr(scan.base, "open_camera", lambda: recovered)
    monkeypatch.setattr(scan, "detect_frame", lambda *_args: (frame.copy(), []))
    monkeypatch.setattr(scan.cv2, "imshow", lambda *_args: None)
    monkeypatch.setattr(scan.cv2, "waitKey", lambda _delay: -1)

    tracks, active = scan.observe_angle(
        SimpleNamespace(),
        dead,
        {},
        {},
        -140.0,
        -139.5,
    )

    assert tracks == []
    assert active is recovered
    assert dead.released


def test_reopen_failure_is_bounded(monkeypatch):
    dead = FakeCapture([])
    monkeypatch.setattr(scan, "CAMERA_REOPEN_ATTEMPTS", 2)
    monkeypatch.setattr(scan, "CAMERA_REOPEN_DELAY_SEC", 0.0)

    def fail_open():
        raise RuntimeError("not connected")

    monkeypatch.setattr(scan.base, "open_camera", fail_open)

    with pytest.raises(RuntimeError, match="새 capture 장치를 열지 못했습니다"):
        scan.reopen_arm_camera(dead, 1)
    assert dead.released


@pytest.mark.parametrize("offset,frames", [(-70.0, 5), (-100.0, 3)])
def test_observe_angle_reads_the_per_view_frame_count(monkeypatch, offset, frames):
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    cap = FakeCapture([(True, frame)] * 20)
    seen = []
    monkeypatch.setattr(scan, "SCAN_FRAME_COUNT", 3)
    monkeypatch.setattr(scan, "SCAN_FLUSH_FRAMES", 2)
    monkeypatch.setattr(scan, "SCAN_FRAMES_BY_VIEW", {-70: 5})
    monkeypatch.setattr(scan, "detect_frame",
                        lambda *_a: (seen.append(1), (frame.copy(), []))[1])
    monkeypatch.setattr(scan.cv2, "imshow", lambda *_args: None)
    monkeypatch.setattr(scan.cv2, "waitKey", lambda _delay: -1)
    scan.observe_angle(SimpleNamespace(), cap, {}, {}, offset, offset)
    assert len(seen) == frames


@pytest.mark.parametrize("outside_px,kept", [(10.0, True), (40.0, False)])
def test_detection_just_outside_the_hull_is_kept(monkeypatch, outside_px, kept):
    """Hull = the square 0..100 px; a box centred outside_px left of it is
    kept within HULL_EXPAND_PX (25)."""
    calib = {"image_points": np.array(
        [[0, 0], [100, 0], [0, 100], [100, 100]], dtype=float)}
    u = -outside_px
    box = SimpleNamespace(xyxy=(u - 10, 40, u + 10, 60), confidence=0.9)
    monkeypatch.setattr(scan.yolo_detector, "detect_pumpkin_boxes",
                        lambda *_a, **_k: (None, [box]))
    monkeypatch.setattr(scan.hsv_filter, "classify_pumpkin_hsv",
                        lambda *_a: {"label": "ORANGE", "orange_ratio": 1.0,
                                     "green_ratio": 0.0})
    built = []

    def build(*_a, **_k):
        built.append(1)
        raise ValueError("stop here")

    monkeypatch.setattr(scan.multi, "build_rotated_target", build)
    scan.detect_frame(SimpleNamespace(), np.zeros((120, 160, 3), np.uint8),
                      calib, {}, -70.0, -70.0)
    assert bool(built) == kept
