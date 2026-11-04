#!/usr/bin/env python3
"""ROS 2 Harvest action adapter for the verified OMX harvest flow."""

import threading

import rclpy
from interfaces_pkg.action import Harvest
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .prescan import PrescanCoordinator


def _run_v5_harvest(**kwargs):
    # Deliberately deferred: the OMX/YOLO harvest stack is imported only when
    # an accepted goal or a pre-scan actually runs.
    from .pumpkin_full_auto_orange_harvest_to_bin_v5 import run_harvest

    return run_harvest(
        require_start_confirmation=False,
        require_harvest_confirmation=False,
        # Server stdin is not a terminal: never wait for Enter.
        require_departure_confirmation=False,
        **kwargs,
    )


def _is_harvest_success(
    harvest_all_detected: bool,
    target_count: int,
    detected_ripe_count: int,
    attempted_count: int,
    harvested_count: int,
) -> bool:
    if harvest_all_detected:
        return (
            detected_ripe_count > 0
            and attempted_count == detected_ripe_count
            and harvested_count == detected_ripe_count
        )
    return harvested_count >= target_count


class HarvestActionServer(Node):
    """Accept one harvest goal and defer all hardware work until execution."""

    def __init__(self):
        super().__init__('harvest_action_server')
        self.declare_parameter('harvest_all_detected', False)
        # 0 = wait for /harvest forever: the pre-scan waits holding the first
        # pumpkin at bin hover, and must never time out into a park move.
        self.declare_parameter('prescan_ready_timeout_sec', 0.0)
        self._prescan = PrescanCoordinator(
            _run_v5_harvest,
            ready_timeout_sec=float(
                self.get_parameter('prescan_ready_timeout_sec').value),
            log=lambda text: self.get_logger().warning(text),
        )
        self._goal_lock = threading.Lock()
        self._goal_active = False
        display_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._display_result_publisher = self.create_publisher(
            String,
            '/harvest/display_result',
            display_qos,
        )
        self._action_server = ActionServer(
            self,
            Harvest,
            '/harvest',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        # Pinky (nilarm-start) calls this as it departs: scan while it drives.
        self.create_service(
            Trigger, '/harvest/prescan', self._prescan_callback)
        self.get_logger().info(
            'Harvest Action Server READY - waiting for goal')

    def _prescan_callback(self, _request, response):
        if not bool(self.get_parameter('harvest_all_detected').value):
            response.success = False
            response.message = 'pre-scan needs harvest_all_detected:=true'
        else:
            with self._goal_lock:
                goal_active = self._goal_active
            if goal_active:
                response.success = False
                response.message = 'harvest goal active; pre-scan refused'
            else:
                response.success, response.message = (
                    self._prescan.request_prescan())
        if response.success:
            self.get_logger().warning(f'Pre-scan request: {response.message}')
        else:
            self.get_logger().error(f'Pre-scan request: {response.message}')
        return response

    def _goal_callback(self, goal_request):
        if goal_request.target_count <= 0:
            self.get_logger().warning(
                'Rejecting Harvest goal: target_count must be positive')
            return GoalResponse.REJECT
        with self._goal_lock:
            if self._goal_active:
                self.get_logger().warning(
                    'Rejecting Harvest goal: another harvest is active')
                return GoalResponse.REJECT
            self._goal_active = True
        self.get_logger().info(
            f'Accepting Harvest goal: target_count={goal_request.target_count}')
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        self.get_logger().warning(
            'Harvest cancel requested; stopping at the next safe checkpoint')
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle):
        target_count = int(goal_handle.request.target_count)
        harvest_all_detected = bool(
            self.get_parameter('harvest_all_detected').value)
        run_target_count = None if harvest_all_detected else target_count
        harvested_count = 0
        result = Harvest.Result()

        def publish_feedback(current_count: int, status: str) -> None:
            feedback = Harvest.Feedback()
            feedback.current_count = int(current_count)
            feedback.status = status
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(
                f'Harvest feedback: current_count={current_count}, '
                f'status={status}')

        def publish_display_result(display_result: str) -> None:
            try:
                message = String()
                message.data = display_result
                self._display_result_publisher.publish(message)
                self.get_logger().info(
                    f'Harvest display result published: {display_result}')
            except Exception as error:
                self.get_logger().error(
                    'Harvest display result publish failed; '
                    f'harvest will continue: {error}')

        try:
            self.get_logger().warning(
                'Harvest execution started: '
                f'target_count={target_count}, '
                f'harvest_all_detected={harvest_all_detected}')
            # Uses a ready/running pre-scan, else the normal scan -> harvest.
            run_result = self._prescan.harvest(
                target_count=run_target_count,
                feedback_callback=publish_feedback,
                cancel_callback=lambda: goal_handle.is_cancel_requested,
                display_result_callback=publish_display_result,
            )
            harvested_count = int(run_result.harvested_count)
            detected_ripe_count = int(run_result.detected_ripe_count)
            attempted_count = int(run_result.attempted_count)

            if run_result.cancelled or goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                result.harvested_count = harvested_count
                self.get_logger().warning(
                    'Harvest canceled safely: '
                    f'harvested_count={harvested_count}')
                return result

            result.success = _is_harvest_success(
                harvest_all_detected,
                target_count,
                detected_ripe_count,
                attempted_count,
                harvested_count,
            )
            result.harvested_count = harvested_count
            if result.success:
                goal_handle.succeed()
                self.get_logger().info(
                    'Harvest succeeded: '
                    f'detected_ripe_count={detected_ripe_count}, '
                    f'attempted_count={attempted_count}, '
                    f'harvested_count={harvested_count}')
            else:
                publish_feedback(harvested_count, 'failed')
                goal_handle.abort()
                self.get_logger().error(
                    'Harvest completion condition not met: '
                    f'harvest_all_detected={harvest_all_detected}, '
                    f'target_count={target_count}, '
                    f'detected_ripe_count={detected_ripe_count}, '
                    f'attempted_count={attempted_count}, '
                    f'harvested_count={harvested_count}')
            return result
        except Exception as error:
            harvested_count = int(
                getattr(error, 'harvested_count', harvested_count))
            try:
                publish_feedback(harvested_count, 'failed')
            except Exception:
                pass
            goal_handle.abort()
            result.success = False
            result.harvested_count = harvested_count
            self.get_logger().error(
                f'Harvest execution failed: {error}; '
                f'harvested_count={harvested_count}')
            return result
        finally:
            with self._goal_lock:
                self._goal_active = False

    def destroy_node(self):
        self._prescan.shutdown()
        self._action_server.destroy()
        return super().destroy_node()


def _preload_harvest_stack():
    # The import (torch/ultralytics, ~1 s+) stays out of the server start and
    # READY, but is done before the first pre-scan: Python's import lock makes
    # a pre-scan arriving meanwhile simply wait for it. Failure: the pre-scan
    # imports (and reports) it again.
    try:
        from . import pumpkin_full_auto_orange_harvest_to_bin_v5  # noqa: F401
    except Exception:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = HarvestActionServer()
    threading.Thread(target=_preload_harvest_stack, daemon=True).start()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
