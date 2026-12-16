"""Readable relative-position PID controller for the Gazebo Classic practice model."""
import math
import time

CMD = '/X3/gazebo/command/twist'
ODOM = '/model/x3/odometry'


def rotate_world_to_body(vector, quaternion):
    """Rotate a world-frame vector into body coordinates using xyzw quaternion."""
    norm = math.sqrt(sum(v * v for v in quaternion))
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError('Invalid orientation quaternion')
    x, y, z, w = (v / norm for v in quaternion)
    a, b, c = vector
    return (a * (1 - 2*y*y - 2*z*z) + 2*b*(x*y + w*z) + 2*c*(x*z - w*y),
            2*a*(x*y - w*z) + b*(1 - 2*x*x - 2*z*z) + 2*c*(y*z + w*x),
            2*a*(x*z + w*y) + 2*b*(y*z - w*x) + c*(1 - 2*x*x - 2*y*y))


class PID:
    """Velocity-output PID with filtered derivative and conditional integration."""
    def __init__(self, kp, ki, kd, limit, integral_limit, derivative_tau):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.limit, self.integral_limit, self.derivative_tau = limit, integral_limit, derivative_tau
        self.integral = 0.0
        self.derivative = 0.0
        self.previous_error = None

    def reset(self):
        self.integral = self.derivative = 0.0
        self.previous_error = None

    def step(self, error, dt):
        if dt > 0.0 and self.previous_error is not None:
            raw = (error - self.previous_error) / dt
            alpha = dt / (self.derivative_tau + dt)
            self.derivative += alpha * (raw - self.derivative)
        self.previous_error = error
        proposed_i = max(-self.integral_limit, min(self.integral_limit,
                                                  self.integral + self.ki * error * dt))
        unsaturated = self.kp * error + proposed_i + self.kd * self.derivative
        # Integrate only when unsaturated, or when error would unwind saturation.
        if abs(unsaturated) <= self.limit or error * unsaturated < 0.0:
            self.integral = proposed_i
        return max(-self.limit, min(self.limit,
                                    self.kp * error + self.integral + self.kd * self.derivative))


class HoldTimer:
    def __init__(self, tolerance):
        self.tolerance = tolerance
        self.started_ns = None

    def update(self, stamp_ns, errors):
        if any(abs(e) > self.tolerance for e in errors):
            self.started_ns = None
        elif self.started_ns is None:
            self.started_ns = stamp_ns
        return 0.0 if self.started_ns is None else (stamp_ns - self.started_ns) * 1e-9


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Point, Twist, TwistStamped, Vector3Stamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    class Hover(Node):
        def __init__(self):
            super().__init__('hover_pid')
            def parameter(name, value):
                return self.declare_parameter(name, value).value

            self.offset = [float(parameter('target_' + axis, default))
                           for axis, default in zip('xyz', (2.0, 2.0, 3.0))]
            self.gains = [list(parameter(axis + '.gains', gains)) for axis, gains in
                          zip('xyz', ([0.5, 0.0, 0.1], [0.5, 0.0, 0.1], [0.8, 0.0, 0.1]))]
            self.limit = float(parameter('max_velocity', 1.0))
            self.tolerance = float(parameter('tolerance', 0.2))
            self.max_gap = float(parameter('max_odom_gap', 0.25))
            self.stale_timeout = float(parameter('stale_timeout', 1.0))
            self.body_frame = bool(parameter('body_frame_commands', True))
            self.integral_limit = float(parameter('integral_limit', 1.0))
            self.derivative_tau = float(parameter('derivative_filter_tau', 0.08))
            scalars = [self.limit, self.tolerance, self.max_gap, self.stale_timeout,
                       self.integral_limit, self.derivative_tau]
            if (len(self.offset) != 3 or not all(math.isfinite(float(x)) for x in self.offset) or
                    any(len(g) != 3 or not all(math.isfinite(float(x)) for x in g) for g in self.gains) or
                    not all(math.isfinite(x) and x > 0 for x in scalars)):
                raise ValueError('Invalid target, gains or controller limits')
            self.axes = [PID(*g, self.limit, self.integral_limit, self.derivative_tau) for g in self.gains]
            self.cmd_pub = self.create_publisher(Twist, CMD, 10)
            self.rel_pub = self.create_publisher(Vector3Stamped, '/hover/relative', 10)
            self.target_pub = self.create_publisher(Vector3Stamped, '/hover/target', 10)
            self.error_pub = self.create_publisher(Vector3Stamped, '/hover/error', 10)
            self.command_pub = self.create_publisher(TwistStamped, '/hover/command', 10)
            self.status_pub = self.create_publisher(String, '/hover/status', 10)
            self.create_subscription(Point, '/hover/set_target', self.set_target, 1)
            self.create_subscription(Odometry, ODOM, self.on_odometry, qos_profile_sensor_data)
            self.origin = self.last_ns = self.frames = None
            self.last_wall = None
            self.hold = HoldTimer(self.tolerance)
            self.passed = False
            self.stale = False
            self.last_conflict_publishers = None
            self.create_timer(0.2, self.watchdog)
            self.publish_status('WAITING_FOR_ODOMETRY')
            self.get_logger().info('Waiting for valid odometry; origin captured on first valid sample.')

        def set_target(self, point):
            goal = [point.x, point.y, point.z]
            if not all(map(math.isfinite, goal)) or point.z < 0:
                self.get_logger().warning('Rejected invalid target')
                return
            # Keep the launch origin and discard derivative history across the step.
            self.offset = goal
            for axis in self.axes:
                axis.reset()
            self.hold.started_ns = None
            self.passed = False
            self.publish_status('TARGET_ACCEPTED')
            self.get_logger().info(f'New target from launch origin (m) {goal}')

        def publish_status(self, value):
            message = String()
            message.data = value
            self.status_pub.publish(message)

        @staticmethod
        def vector_message(header, xyz):
            msg = Vector3Stamped()
            msg.header = header
            msg.vector.x, msg.vector.y, msg.vector.z = xyz
            return msg

        def zero_and_reset(self, status):
            self.cmd_pub.publish(Twist())
            for controller in self.axes:
                controller.reset()
            self.hold.started_ns = None
            self.passed = False
            self.publish_status(status)

        def watchdog(self):
            if self.last_wall is not None and time.monotonic() - self.last_wall > self.stale_timeout:
                if not self.stale:
                    self.zero_and_reset('STALE_ODOMETRY')
                    self.get_logger().error('Odometry is stale: publishing zero command.')
                self.stale = True

        def on_odometry(self, msg):
            # More than one command publisher means teleop/another controller is active.
            publishers = self.get_publishers_info_by_topic(CMD)
            if len(publishers) > 1:
                names = sorted({f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                                for info in publishers})
                conflict = ', '.join(names)
                if conflict != self.last_conflict_publishers:
                    self.get_logger().error(
                        f'CONTROL_CONFLICT on {CMD}: publishers are [{conflict}]. '
                        'Stop the extra teleop/controller process; this PID will publish zero.')
                    self.last_conflict_publishers = conflict
                self.zero_and_reset('CONTROL_CONFLICT')
                return
            self.last_conflict_publishers = None
            stamp = msg.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            position = (p.x, p.y, p.z)
            if stamp_ns <= 0 or not all(math.isfinite(x) for x in position):
                return
            frames = (msg.header.frame_id, msg.child_frame_id)
            if not all(frames[0:1]) or not frames[1]:
                self.zero_and_reset('INVALID_FRAME')
                return
            q_values = (q.x, q.y, q.z, q.w)
            if not all(math.isfinite(x) for x in q_values) or sum(x*x for x in q_values) < 1e-12:
                self.zero_and_reset('INVALID_ORIENTATION')
                return
            if self.last_ns is not None and stamp_ns < self.last_ns:
                self.zero_and_reset('BACKWARD_TIMESTAMP')
                self.last_ns = None
                return
            if stamp_ns == self.last_ns:
                return
            if self.origin is None:
                self.origin, self.frames = position, frames
                target = [a + b for a, b in zip(self.origin, self.offset)]
                self.get_logger().info(f'Captured origin {self.origin}; target in {frames[0]}: {target}')
            elif frames != self.frames:
                self.zero_and_reset('FRAME_CHANGED')
                return
            dt = 0.0 if self.last_ns is None else (stamp_ns - self.last_ns) * 1e-9
            if dt > self.max_gap:
                for controller in self.axes:
                    controller.reset()
                self.hold.started_ns = None
                self.passed = False
                dt = 0.0
                self.get_logger().warning('Odometry gap; controller history and success timer reset.')
            self.last_ns, self.last_wall, self.stale = stamp_ns, time.monotonic(), False
            relative = [a - b for a, b in zip(position, self.origin)]
            error = [a - b for a, b in zip(self.offset, relative)]
            velocity_world = [pid.step(e, dt) for pid, e in zip(self.axes, error)]
            try:
                velocity = (rotate_world_to_body(velocity_world, q_values)
                            if self.body_frame else velocity_world)
            except ValueError:
                self.zero_and_reset('INVALID_ORIENTATION')
                return
            # Rotation can increase a component, so enforce the vehicle command bounds last.
            velocity = [max(-self.limit, min(self.limit, component)) for component in velocity]
            cmd = Twist()
            # Clamp each axis independently: diagonal motion may have magnitude > max_velocity.
            cmd.linear.x, cmd.linear.y, cmd.linear.z = velocity
            self.cmd_pub.publish(cmd)
            target = self.offset
            self.rel_pub.publish(self.vector_message(msg.header, relative))
            self.target_pub.publish(self.vector_message(msg.header, target))
            self.error_pub.publish(self.vector_message(msg.header, error))
            command = TwistStamped()
            command.header = msg.header
            command.twist = cmd
            self.command_pub.publish(command)
            held = self.hold.update(stamp_ns, error)
            if held >= 10.0 and not self.passed:
                self.passed = True
                self.publish_status('PASS_HOLDING')
                self.get_logger().info('PASS: all axes remained within tolerance for 10 simulation seconds; continuing to hold.')
            elif held < 10.0:
                self.passed = False
                self.publish_status('HOLDING' if held > 0 else 'TRACKING')
            else:
                self.publish_status('PASS_HOLDING')

    rclpy.init(args=args)
    node = Hover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
