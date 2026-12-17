"""station_direct_mode: after ③ one curve to STATION on ⑦'s settings
(station_curve_*), instead of the old 0.04 m/s / 0.15 rad/s defaults."""
import math

from pinky_camera_drive import camera_straight_drive as drive
from test_final_next_stop_route import Drive, Stamp, first_curve_node

TARGET = (0.1952, -0.3120, -109.0)  # ② pose (0,0,0) -> STATION


def direct_node(x, y, yaw_deg=0.0, progress=0, **extra):
    node = first_curve_node(x, y, yaw_deg=yaw_deg, progress=progress)
    node.state = drive.DriveState.STATION_MOVE
    node.curve_target_x, node.curve_target_y = TARGET[:2]
    node.curve_target_yaw = math.radians(TARGET[2])
    settings = dict(
        station_direct_mode=True, waypoint_station_mode=False,
        station_curve_linear_speed=0.15, station_curve_max_angular_z=0.50,
        station_curve_hard_stop=True, station_curve_brake_lead=0.011,
        station_timeout=25.0, station_max_travel=0.85,
        station_overshoot_tolerance=0.01, station_final_approach_enabled=False)
    settings.update(extra)
    for key, value in settings.items():
        setattr(node, key, value)
    node.station_finished = []
    node._finish_station = lambda path_complete=False: node.station_finished.append(path_complete)
    node._enter_fault = lambda reason: node.station_finished.append(f"FAULT {reason}")
    Drive._build_bezier_trajectory(node, 0.15, 0.10)
    return node


def test_direct_curve_is_a_station_curve_only_in_direct_mode():
    node = direct_node(0.0, 0.0)
    assert drive.is_station_curve(node) and drive.is_hard_stop_leg(node)
    assert drive.hard_stop_brake_lead(node) == 0.011
    node.station_direct_mode = False  # legacy STATION_MOVE keeps its old behaviour
    assert not drive.is_station_curve(node) and not drive.is_hard_stop_leg(node)


def test_direct_curve_drives_on_the_station_curve_speed():
    node = direct_node(0.0, 0.0)
    Drive._control_curve(node, Stamp())
    command = node.published[-1]
    assert command.linear.x > 0.04 + 1e-6          # not the old curve_linear_speed
    assert command.linear.x <= 0.15
    assert abs(command.angular.z) <= 0.50 + 1e-9
    assert abs(command.angular.z) > 0.15 or command.linear.x > 0.10


def test_direct_curve_hard_stops_at_its_brake_lead():
    yaw = math.radians(TARGET[2])
    x = TARGET[0] - 0.008 * math.cos(yaw)   # 8 mm short on the target heading
    y = TARGET[1] - 0.008 * math.sin(yaw)
    node = direct_node(x, y, yaw_deg=TARGET[2] + 10.0, progress=118)  # yaw off 10 deg
    Drive._control_curve(node, Stamp())
    assert node.station_finished == [True] and node.published == []
