"""force_grasp keeps squeezing (no stall guard) and waits for the grip."""
from arm_control_pkg.pumpkin_harvest import (
    pumpkin_auto_scan_count_orange_harvest as scan,
)

ct = scan.omx_robot.ct


class FakeBus:
    def __init__(self, position, current):
        self.position, self.current, self.writes = position, current, []

    def write(self, _id, item, value):
        self.writes.append((item, value))

    def read(self, _id, item):
        return self.position if item == ct.PRESENT_POSITION else self.current


class FakeArm:
    grip_closed, grip_open = 1949, 3262

    def __init__(self, position, current):
        self.bus = FakeBus(position, current)
        self.closes = []

    def close_gripper(self, **kwargs):
        self.closes.append(kwargs)


def test_holds_force_and_settles_on_current(monkeypatch):
    starts = []
    monkeypatch.setattr(scan.threading, "Thread",
                        lambda **kw: type("T", (), {"start": lambda s: starts.append(kw)})())
    arm = FakeArm(position=2160, current=550)  # holding a pumpkin (~0.16)
    scan.force_grasp(arm, 0.4)
    assert arm.closes == [{"duration": 0.4, "stall_guard": False, "wait": True}]
    assert (ct.GOAL_CURRENT, scan.GRASP_HOLD_CURRENT_MA) in arm.bus.writes
    assert len(starts) == 1  # slip watch started


def test_miss_returns_without_watch(monkeypatch):
    starts = []
    monkeypatch.setattr(scan.threading, "Thread",
                        lambda **kw: type("T", (), {"start": lambda s: starts.append(kw)})())
    arm = FakeArm(position=1960, current=0)  # shut on nothing
    scan.force_grasp(arm, 0.4)
    assert starts == []
