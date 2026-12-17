"""Server warm start: a warm OMX connection is reused only if it answers."""
from arm_control_pkg.pumpkin_harvest import pumpkin_auto_scan_count_orange_harvest as scan


class FakeArm:
    def __init__(self, alive):
        self.alive, self.loads, self.closed, self.load = alive, [], False, "held"

    def joints(self):
        if not self.alive:
            raise OSError("no answer")
        return [0.0] * 5

    def set_load(self, load):
        self.loads.append(load)

    def disconnect(self):
        self.closed = True


def test_warm_arm_reused_once_and_dropped_if_dead(monkeypatch):
    monkeypatch.setattr(scan, "_warm", {"arm": FakeArm(True)})
    arm = scan.take_warm_arm()
    assert arm.loads == ["empty"] and scan.take_warm_arm() is None  # once
    dead = FakeArm(False)
    monkeypatch.setattr(scan, "_warm", {"arm": dead})
    assert scan.take_warm_arm() is None and dead.closed
