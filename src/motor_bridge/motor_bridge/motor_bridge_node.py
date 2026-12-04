
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

import serial
import math
import time


class MotorBridge(Node):

    def __init__(self):
        super().__init__('motor_bridge')

        # --------------------------------
        # Robot parameters
        # --------------------------------
        self.wheel_radius = 0.03409
        self.wheel_base = 0.2391
        self.max_rpm = 200.0
        # Exploration defaults; navigation overrides these at startup.
        self.declare_parameter('min_rpm', 30.0)
        self.declare_parameter('allow_min_rpm_boost', True)
        self.min_rpm = self.get_parameter('min_rpm').value
        self.allow_min_rpm_boost = self.get_parameter(
            'allow_min_rpm_boost'
        ).value
        self.stop_deadband_rpm = 6.0   # ~0.02 m/s; collision_monitor's approach fade ends here
        self.ramp_rpm_per_tick = 30.0  # 0->100 RPM in 0.4 s; limits wheel slip that smears SLAM

        # STM32 RPM feedback interval
        self.rpm_sample_dt = 0.1

        # --------------------------------
        # Serial communication
        # --------------------------------
        self.serial_port = serial.Serial(
            '/dev/ttyACM0',
            115200,
            timeout=0
        )

        self.serial_buffer = bytearray()

        # --------------------------------
        # Robot position
        # --------------------------------
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # --------------------------------
        # Target RPM
        # --------------------------------
        self.left_target_rpm = 0.0
        self.right_target_rpm = 0.0
        self.left_sent_rpm = 0.0
        self.right_sent_rpm = 0.0

        # Command safety timeout
        self.cmd_timeout = 0.5
        self.last_cmd_time = time.monotonic()

        # Feedback timeout
        self.last_feedback_time = time.monotonic()
        self.feedback_timeout = 0.5

        # --------------------------------
        # Odometry publisher
        # --------------------------------
        self.odom_publisher = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # --------------------------------
        # Velocity command subscriber
        # --------------------------------
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Send motor commands every 100 ms
        self.command_timer = self.create_timer(
            0.1,
            self.send_motor_command
        )

        # Read serial feedback every 20 ms
        self.feedback_timer = self.create_timer(
            0.02,
            self.read_serial
        )

        # Display actual robot parameters
        self.get_logger().info(
            f'Motor bridge started. '
            f'Radius={self.wheel_radius:.5f} m, '
            f'Wheelbase={self.wheel_base:.4f} m, '
            f'Min RPM={self.min_rpm:.1f}, '
            f'RPM boost={self.allow_min_rpm_boost}'
        )

    # ------------------------------------
    # Convert cmd_vel into wheel RPM
    # ------------------------------------
    def cmd_vel_callback(self, msg):

        linear = msg.linear.x
        angular = msg.angular.z

        left_velocity = (
            linear - angular * self.wheel_base / 2.0
        )

        right_velocity = (
            linear + angular * self.wheel_base / 2.0
        )

        left_rpm = (
            left_velocity * 60.0
            / (2.0 * math.pi * self.wheel_radius)
        )

        right_rpm = (
            right_velocity * 60.0
            / (2.0 * math.pi * self.wheel_radius)
        )

        # Preserve left/right speed ratio
        peak = max(
            abs(left_rpm),
            abs(right_rpm)
        )

        if peak > self.max_rpm:
            scale = self.max_rpm / peak
            left_rpm *= scale
            right_rpm *= scale
        elif peak < self.stop_deadband_rpm:
            left_rpm = right_rpm = 0.0
        elif peak < self.min_rpm:
            if self.allow_min_rpm_boost:
                # Exploration: preserve the turn ratio while boosting RPM.
                scale = self.min_rpm / peak
                left_rpm *= scale
                right_rpm *= scale
            else:
                # Navigation: never boost a safety-limited command.
                left_rpm = right_rpm = 0.0

        self.left_target_rpm = left_rpm
        self.right_target_rpm = right_rpm

        self.last_cmd_time = time.monotonic()

    # ------------------------------------
    # Accelerate gradually; slowing down and stopping are never delayed
    # ------------------------------------
    def ramp(self, current, target):
        if current * target < 0:
            current = 0.0
        if abs(target) <= abs(current):
            return target
        return current + math.copysign(
            min(self.ramp_rpm_per_tick, abs(target) - abs(current)), target
        )

    # ------------------------------------
    # Send RPM commands to STM32
    # ------------------------------------
    def send_motor_command(self):

        now = time.monotonic()

        # Stop if cmd_vel is stale
        if now - self.last_cmd_time > self.cmd_timeout:
            self.left_target_rpm = 0.0
            self.right_target_rpm = 0.0

        # Stop if encoder feedback is lost
        if now - self.last_feedback_time > self.feedback_timeout:
            left = 0.0
            right = 0.0
        else:
            left = self.ramp(self.left_sent_rpm, self.left_target_rpm)
            right = self.ramp(self.right_sent_rpm, self.right_target_rpm)
        self.left_sent_rpm, self.right_sent_rpm = left, right

        command = f'{left:.1f},{right:.1f}\n'

        try:
            self.serial_port.write(command.encode())

        except serial.SerialException as error:
            self.get_logger().error(
                f'Serial write error: {error}'
            )

    # ------------------------------------
    # Read STM32 encoder RPM feedback
    # ------------------------------------
    def read_serial(self):

        try:
            available = self.serial_port.in_waiting

            if available <= 0:
                return

            data = self.serial_port.read(
                min(available, 4096)
            )

            self.serial_buffer.extend(data)

            if len(self.serial_buffer) > 8192:
                self.serial_buffer.clear()
                self.get_logger().warning(
                    'Serial buffer overflow'
                )
                return

            while b'\n' in self.serial_buffer:

                raw_line, _, remainder = (
                    self.serial_buffer.partition(b'\n')
                )

                self.serial_buffer = bytearray(remainder)

                line = raw_line.decode(
                    'utf-8',
                    errors='ignore'
                ).strip()

                if not line.startswith('RPM,'):
                    continue

                parts = line.split(',')

                if len(parts) != 3:
                    continue

                try:
                    left_rpm = float(parts[1])
                    right_rpm = float(parts[2])

                    if not (
                        math.isfinite(left_rpm)
                        and math.isfinite(right_rpm)
                    ):
                        continue

                except ValueError:
                    continue

                self.last_feedback_time = time.monotonic()

                self.update_odometry(
                    left_rpm,
                    right_rpm
                )

        except serial.SerialException as error:
            self.get_logger().error(
                f'Serial read error: {error}'
            )

    # ------------------------------------
    # Calculate odometry from encoder RPM
    # ------------------------------------
    def update_odometry(self, left_rpm, right_rpm):

        left_velocity = (
            left_rpm
            * 2.0
            * math.pi
            * self.wheel_radius
            / 60.0
        )

        right_velocity = (
            right_rpm
            * 2.0
            * math.pi
            * self.wheel_radius
            / 60.0
        )

        # Linear velocity
        linear_velocity = (
            left_velocity + right_velocity
        ) / 2.0

        # Angular velocity
        angular_velocity = (
            right_velocity - left_velocity
        ) / self.wheel_base

        # Approximate STM32 feedback interval
        dt = self.rpm_sample_dt

        # Midpoint integration
        delta_theta = angular_velocity * dt

        theta_mid = (
            self.theta + delta_theta / 2.0
        )

        distance = linear_velocity * dt

        self.x += distance * math.cos(theta_mid)
        self.y += distance * math.sin(theta_mid)

        self.theta += delta_theta

        # Normalize heading
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        self.publish_odometry(
            linear_velocity,
            angular_velocity
        )

    # ------------------------------------
    # Publish odometry and TF
    # ------------------------------------
    def publish_odometry(
        self,
        linear_velocity,
        angular_velocity
    ):

        current_time = self.get_clock().now()

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # Odometry message
        odom = Odometry()

        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = linear_velocity
        odom.twist.twist.angular.z = angular_velocity

        self.odom_publisher.publish(odom)

        # TF: odom -> base_link
        transform = TransformStamped()

        transform.header.stamp = current_time.to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'

        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(
            transform
        )

    # ------------------------------------
    # Stop motors safely
    # ------------------------------------
    def stop_motors(self):

        if self.serial_port.is_open:

            try:
                for _ in range(3):
                    self.serial_port.write(
                        b'0.0,0.0\n'
                    )
                    time.sleep(0.05)

            except serial.SerialException:
                pass


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = MotorBridge()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:

            node.stop_motors()

            if node.serial_port.is_open:
                node.serial_port.close()

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
