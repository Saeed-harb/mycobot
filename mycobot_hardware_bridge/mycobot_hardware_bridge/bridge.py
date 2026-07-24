"""ROS 2 FollowJointTrajectory server backed by a pymycobot socket client."""

import math
import threading
import time

from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from .trajectory import sample_linear, validate_and_reorder


DEFAULT_JOINTS = [
    'link1_to_link2',
    'link2_to_link3',
    'link3_to_link4',
    'link4_to_link5',
    'link5_to_link6',
    'link6_to_link6_flange',
]
DEFAULT_LOWER = [-2.9321, -2.4434, -2.6179, -2.6179, -2.7052, -3.14159]
DEFAULT_UPPER = [2.9321, 2.4434, 2.6179, 2.6179, 2.7925, 3.14159]


class MyCobotTrajectoryBridge(Node):
    """Expose a MyCobot socket server as a MoveIt trajectory controller."""

    def __init__(self):
        super().__init__('mycobot_trajectory_bridge')
        self.declare_parameter('server_host', '192.168.10.10')
        self.declare_parameter('server_port', 9000)
        self.declare_parameter('action_name', '/arm_controller/follow_joint_trajectory')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('joint_names', DEFAULT_JOINTS)
        self.declare_parameter('joint_lower_limits', DEFAULT_LOWER)
        self.declare_parameter('joint_upper_limits', DEFAULT_UPPER)
        self.declare_parameter('feedback_rate', 10.0)
        self.declare_parameter('joint_state_publish_rate', 10.0)
        self.declare_parameter('command_rate', 10.0)
        self.declare_parameter('command_speed', 20)
        self.declare_parameter('state_timeout', 1.0)
        self.declare_parameter('goal_tolerance', 0.05)
        self.declare_parameter('goal_time_tolerance', 2.0)
        self.declare_parameter('stop_on_cancel', True)

        self._joint_names = list(self.get_parameter('joint_names').value)
        self._lower = list(self.get_parameter('joint_lower_limits').value)
        self._upper = list(self.get_parameter('joint_upper_limits').value)
        if not (len(self._joint_names) == len(self._lower) == len(self._upper) == 6):
            raise ValueError('joint_names and joint limit arrays must each contain six values')

        self._io_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._goal_reserved = False
        self._positions = None
        self._velocities = []
        self._state_monotonic = 0.0
        self._last_measurement = None
        self._last_connection_error = ''

        self._client = self._make_socket_client()
        self._joint_state_publisher = self.create_publisher(
            JointState, self.get_parameter('joint_state_topic').value, 10)
        feedback_rate = max(1.0, float(self.get_parameter('feedback_rate').value))
        publish_rate = max(
            1.0, float(self.get_parameter('joint_state_publish_rate').value))
        # Socket feedback can take longer than its timer period. Keep polling
        # mutually exclusive so slow get_angles() calls cannot queue up across
        # every executor thread and starve the joint-state publisher.
        state_poll_group = MutuallyExclusiveCallbackGroup()
        joint_state_publish_group = MutuallyExclusiveCallbackGroup()
        action_group = ReentrantCallbackGroup()
        self._state_timer = self.create_timer(
            1.0 / feedback_rate, self._poll_state,
            callback_group=state_poll_group)
        self._joint_state_timer = self.create_timer(
            1.0 / publish_rate, self._publish_joint_state,
            callback_group=joint_state_publish_group)
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            self.get_parameter('action_name').value,
            execute_callback=self._execute,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=action_group,
        )
        self.get_logger().info(
            'MyCobot socket bridge ready: %s:%d -> %s' % (
                self.get_parameter('server_host').value,
                self.get_parameter('server_port').value,
                self.get_parameter('action_name').value))

    def _make_socket_client(self):
        try:
            from pymycobot import MyCobot280Socket
            client_type = MyCobot280Socket
        except ImportError:
            try:
                from pymycobot import MyCobotSocket
                client_type = MyCobotSocket
            except ImportError as exc:
                raise RuntimeError(
                    'pymycobot with MyCobot280Socket support is required') from exc
        host = str(self.get_parameter('server_host').value)
        port = int(self.get_parameter('server_port').value)
        client = client_type(host, port)
        # Fresh/refresh mode makes a new angle command replace the previous command.
        try:
            client.set_fresh_mode(1)
        except (AttributeError, OSError, TypeError):
            self.get_logger().warning('Could not enable pymycobot fresh mode')
        return client

    def _read_angles(self):
        with self._io_lock:
            degrees = self._client.get_angles()
        if not isinstance(degrees, (list, tuple)) or len(degrees) != 6:
            raise RuntimeError(f'invalid get_angles response: {degrees!r}')
        positions = [math.radians(float(value)) for value in degrees]
        if not all(math.isfinite(value) for value in positions):
            raise RuntimeError('get_angles returned a non-finite value')
        return positions

    def _poll_state(self):
        try:
            positions = self._read_angles()
            now_monotonic = time.monotonic()
            with self._state_lock:
                if self._last_measurement is None:
                    velocities = []
                else:
                    previous_time, previous_positions = self._last_measurement
                    elapsed = now_monotonic - previous_time
                    velocities = (
                        [(current - previous) / elapsed
                         for current, previous in zip(positions, previous_positions)]
                        if elapsed > 0.0 else [])
                self._positions = positions
                self._velocities = velocities
                self._state_monotonic = now_monotonic
                self._last_measurement = (now_monotonic, positions)
            self._last_connection_error = ''
        except Exception as exc:  # Hardware/API failures must not kill the timer.
            error = str(exc)
            if error != self._last_connection_error:
                self.get_logger().error(f'MyCobot feedback failed: {error}')
                self._last_connection_error = error

    def _publish_joint_state(self):
        """Publish the latest cached measurement independently of socket reads."""
        with self._state_lock:
            if self._positions is None:
                return
            positions = list(self._positions)
            velocities = list(self._velocities)

        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = self._joint_names
        message.position = positions
        message.velocity = velocities
        self._joint_state_publisher.publish(message)

    def _current_state(self):
        with self._state_lock:
            positions = None if self._positions is None else list(self._positions)
            age = time.monotonic() - self._state_monotonic
        timeout = float(self.get_parameter('state_timeout').value)
        if positions is None or age > timeout:
            raise RuntimeError(f'hardware joint state is unavailable or older than {timeout:.2f}s')
        return positions

    def _goal_callback(self, request):
        try:
            validate_and_reorder(
                request.trajectory, self._joint_names, self._lower, self._upper)
        except ValueError as exc:
            self.get_logger().warning(f'Rejecting trajectory: {exc}')
            return GoalResponse.REJECT
        with self._goal_lock:
            if self._goal_reserved:
                self.get_logger().warning('Rejecting trajectory: another goal is active')
                return GoalResponse.REJECT
            self._goal_reserved = True
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _send_positions(self, positions):
        degrees = [round(math.degrees(value), 3) for value in positions]
        speed = int(self.get_parameter('command_speed').value)
        speed = min(100, max(1, speed))
        with self._io_lock:
            response = self._client.send_angles(degrees, speed)
        if response in (-1, False):
            raise RuntimeError(f'send_angles failed with response {response!r}')

    def _stop_robot(self):
        with self._io_lock:
            response = self._client.stop()
        if response in (-1, False):
            self.get_logger().error(f'MyCobot stop failed with response {response!r}')

    @staticmethod
    def _result(code, message=''):
        result = FollowJointTrajectory.Result()
        result.error_code = code
        result.error_string = message
        return result

    def _goal_tolerances(self, request):
        default = float(self.get_parameter('goal_tolerance').value)
        values = {name: default for name in self._joint_names}
        for tolerance in request.goal_tolerance:
            if tolerance.name in values and tolerance.position > 0.0:
                values[tolerance.name] = tolerance.position
        return [values[name] for name in self._joint_names]

    def _publish_feedback(self, goal_handle, desired, actual, elapsed):
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.joint_names = self._joint_names
        feedback.desired = JointTrajectoryPoint()
        feedback.actual = JointTrajectoryPoint()
        feedback.error = JointTrajectoryPoint()
        feedback.desired.positions = desired
        feedback.actual.positions = actual
        feedback.error.positions = [want - have for want, have in zip(desired, actual)]
        seconds = int(max(0.0, elapsed))
        nanoseconds = int((max(0.0, elapsed) - seconds) * 1.0e9)
        feedback.actual.time_from_start.sec = seconds
        feedback.actual.time_from_start.nanosec = nanoseconds
        goal_handle.publish_feedback(feedback)

    def _execute(self, goal_handle):
        request = goal_handle.request
        try:
            points = validate_and_reorder(
                request.trajectory, self._joint_names, self._lower, self._upper)
            deadline = time.monotonic() + max(
                2.0, 2.0 * float(self.get_parameter('state_timeout').value))
            while True:
                try:
                    initial = self._current_state()
                    break
                except RuntimeError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(0.05)

            command_period = 1.0 / max(
                1.0, float(self.get_parameter('command_rate').value))
            start = time.monotonic()
            trajectory_duration = points[-1][0]
            while True:
                elapsed = time.monotonic() - start
                if goal_handle.is_cancel_requested:
                    if bool(self.get_parameter('stop_on_cancel').value):
                        self._stop_robot()
                    goal_handle.canceled()
                    return self._result(FollowJointTrajectory.Result.SUCCESSFUL, 'goal canceled')
                desired = sample_linear(points, elapsed, initial)
                self._send_positions(desired)
                actual = self._current_state()
                self._publish_feedback(goal_handle, desired, actual, elapsed)
                if elapsed >= trajectory_duration:
                    break
                time.sleep(min(command_period, max(0.0, trajectory_duration - elapsed)))

            final = points[-1][1]
            tolerances = self._goal_tolerances(request)
            requested_slack = (
                float(request.goal_time_tolerance.sec) +
                float(request.goal_time_tolerance.nanosec) * 1.0e-9)
            slack = requested_slack if requested_slack > 0.0 else float(
                self.get_parameter('goal_time_tolerance').value)
            finish_deadline = time.monotonic() + max(0.0, slack)
            while True:
                actual = self._current_state()
                errors = [abs(want - have) for want, have in zip(final, actual)]
                self._publish_feedback(goal_handle, final, actual, time.monotonic() - start)
                if all(error <= tolerance for error, tolerance in zip(errors, tolerances)):
                    goal_handle.succeed()
                    return self._result(FollowJointTrajectory.Result.SUCCESSFUL)
                if goal_handle.is_cancel_requested:
                    if bool(self.get_parameter('stop_on_cancel').value):
                        self._stop_robot()
                    goal_handle.canceled()
                    return self._result(FollowJointTrajectory.Result.SUCCESSFUL, 'goal canceled')
                if time.monotonic() >= finish_deadline:
                    goal_handle.abort()
                    return self._result(
                        FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                        'hardware did not reach the final joint tolerance')
                self._send_positions(final)
                time.sleep(command_period)
        except Exception as exc:
            self.get_logger().error(f'Trajectory execution failed: {exc}')
            try:
                self._stop_robot()
            except Exception as stop_exc:
                self.get_logger().error(f'Emergency stop command failed: {stop_exc}')
            goal_handle.abort()
            return self._result(FollowJointTrajectory.Result.INVALID_GOAL, str(exc))
        finally:
            with self._goal_lock:
                self._goal_reserved = False


def main(args=None):
    rclpy.init(args=args)
    node = MyCobotTrajectoryBridge()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
