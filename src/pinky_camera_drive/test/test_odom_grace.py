"""An odom gap while standing still holds the robot; while moving it faults."""
import types

from rclpy.time import Time

from pinky_camera_drive.camera_straight_drive import CameraStraightDrive, DriveState


def make_node(state):
    node = types.SimpleNamespace(
        state=state, last_odom_time=Time(nanoseconds=0), odom_gap_since=None,
        odom_timeout=0.5, odom_wait_timeout=3.0, logs=[], stops=0, faults=[])
    node.get_logger = lambda: types.SimpleNamespace(warning=node.logs.append)
    node._is_stale = CameraStraightDrive._is_stale
    node._publish_stop = lambda: setattr(node, "stops", node.stops + 1)
    node._enter_fault = node.faults.append
    return node


def at(seconds):
    return Time(nanoseconds=int(seconds * 1e9))


def test_gap_at_the_station_holds_then_goes_on():
    node = make_node(DriveState.STATION_LOAD_WAIT)
    assert CameraStraightDrive._odom_ok(node, at(1.0)) is False  # 1 s gap
    assert node.faults == [] and node.stops == 1
    node.last_odom_time = at(1.9)                                # odom back
    assert CameraStraightDrive._odom_ok(node, at(2.0)) is True
    assert node.odom_gap_since is None and "odom back" in node.logs[-1]


def test_long_gap_at_the_station_still_faults():
    node = make_node(DriveState.STATION_LOAD_WAIT)
    assert CameraStraightDrive._odom_ok(node, at(3.5)) is False
    assert node.faults == ["odom timeout"]


def test_gap_while_driving_faults_at_once():
    node = make_node(DriveState.STATION_TO_NEXT_STOP)
    assert CameraStraightDrive._odom_ok(node, at(0.6)) is False
    assert node.faults == ["odom timeout"]


def test_fresh_odom_passes():
    node = make_node(DriveState.CAMERA_DRIVING)
    assert CameraStraightDrive._odom_ok(node, at(0.2)) is True
    assert node.faults == [] and node.stops == 0
