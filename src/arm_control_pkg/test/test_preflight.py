"""Laptop arm preflight: servo checks are read-only and explain failures."""

from arm_control_pkg.pumpkin_harvest import preflight


class FakeBus:
    def __init__(self, found=preflight.SERVO_IDS, errors=None, fail=None):
        self.found, self.errors, self.fail = found, errors or {}, fail
        self.calls = []

    def __call__(self, _port):
        return self

    def connect(self):
        if self.fail:
            raise RuntimeError(self.fail)

    def scan(self, ids):
        return {i: 1060 for i in ids if i in self.found}

    def alerting(self, _ids):
        return self.errors

    def read(self, _dxl_id, item):
        self.calls.append(("read", item))
        return 116

    def write(self, *_args):  # a preflight must never write (torque, goal)
        raise AssertionError("preflight wrote to a servo")

    def disconnect(self):
        self.calls.append(("disconnect",))


def test_all_servos_ok_reports_voltage_and_disconnects():
    bus = FakeBus()
    [line] = preflight.check_servos(bus)
    assert line == "OK\t팔 서보\t6개 응답, 에러 없음, 입력 전압 11.6 V"
    assert bus.calls[-1] == ("disconnect",)


def test_missing_servo_points_at_arm_power():
    [line] = preflight.check_servos(FakeBus(found=preflight.SERVO_IDS[:5]))
    assert line.startswith("FAIL\t팔 서보\t응답 없는 서보 ID [16]")
    assert "팔 전원" in line


def test_hardware_error_is_named():
    [line] = preflight.check_servos(FakeBus(errors={13: 0b100000}))
    assert "ID 13: 과부하" in line and line.startswith("FAIL")


def test_port_held_by_running_harvest_is_only_a_warning():
    bus = FakeBus(fail="/dev/ttyACM0 열기 실패\n  -> 포트를 다른 프로세스(ROS 노드 등)가 잡고 있는지 확인하세요.")
    [line] = preflight.check_servos(bus)
    assert line.startswith("WARN\t팔 서보")


def test_missing_camera_is_a_fail_with_hint():
    def no_camera():
        raise RuntimeError("Innomaker 팔 카메라 없음\n- (V4L2 장치 없음)")

    [line] = preflight.check_camera(find=no_camera)
    assert line.startswith("FAIL\t팔 카메라\tInnomaker 팔 카메라 없음")
    assert "USB" in line
