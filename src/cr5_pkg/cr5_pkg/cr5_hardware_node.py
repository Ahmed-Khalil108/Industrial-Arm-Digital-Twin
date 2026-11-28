#!/usr/bin/env python3
"""
cr5_hardware_node.py

Hardware Interface Node for Dobot CR5:
- Directly calls cr5_api.py methods.
- Enforces joint safety limits at 20 Hz.
- Publishes /joint_states (in RADIANS for MoveIt), /pose (mm, deg), and /robot_mode.
- Subscribes to:
    /cmd_speed       (std_msgs/Float32)
    /cmd_stop        (std_msgs/Bool)
    /cmd_move_to     (std_msgs/Float64MultiArray) -> [x, y, z, rx, ry, rz, linear]
    /cmd_move_by     (std_msgs/Float64MultiArray) -> [dx, dy, dz]
    /cmd_move_joints (trajectory_msgs/JointTrajectoryPoint) -> positions (deg)
"""

import math
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64MultiArray, Int32, String
from trajectory_msgs.msg import JointTrajectoryPoint

from .cr5_api import CR5, CR5ConnectionError, CR5Error, CR5LimitError


class CR5HardwareNode(Node):
    # Safety boundary limits [J1..J6] in degrees
    MIN_LIMITS = [-357.5, -80.0, -110.0, -85.0, -178.5, -357.5]
    MAX_LIMITS = [ 357.5,  80.0,  110.0,  85.0,  178.5,  357.5]

    # Matched to URDF and MoveIt SRDF
    JOINT_NAMES = [
        "arm1_joint1",
        "arm1_joint2",
        "arm1_joint3",
        "arm1_joint4",
        "arm1_joint5",
        "arm1_joint6",
    ]

    def __init__(self):
        super().__init__("cr5_hardware_node")

        # Parameters
        self.declare_parameter("ip", "192.168.5.1")
        self.declare_parameter("simulate", False)
        self.declare_parameter("publish_rate_hz", 20.0)

        ip = self.get_parameter("ip").get_parameter_value().string_value
        simulate = self.get_parameter("simulate").get_parameter_value().bool_value
        rate_hz = self.get_parameter("publish_rate_hz").get_parameter_value().double_value

        # Telemetry Publishers
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.pose_pub = self.create_publisher(Float64MultiArray, "/pose", 10)
        self.mode_pub = self.create_publisher(Int32, "/robot_mode", 10)
        self.warning_pub = self.create_publisher(String, "/warnings", 10)

        # Command Subscribers
        self.create_subscription(Float32, "/cmd_speed", self._callback_speed, 10)
        self.create_subscription(Bool, "/cmd_stop", self._callback_stop, 10)
        self.create_subscription(Float64MultiArray, "/cmd_move_to", self._callback_move_to, 10)
        self.create_subscription(Float64MultiArray, "/cmd_move_by", self._callback_move_by, 10)

        # Subscribes to JointTrajectoryPoint to match cr5_trajectory_server
        self.create_subscription(JointTrajectoryPoint, "/cmd_move_joints", self._callback_move_joints, 10)

        # Initialize API Connection
        self.robot = CR5(ip=ip, simulate=simulate, verbose=False)
        self.get_logger().info(f"Connecting to CR5 at {ip} (simulate={simulate})...")
        try:
            self.robot.connect(auto_enable=True)
            self.get_logger().info("CR5 hardware interface successfully initialized.")
        except CR5ConnectionError as e:
            self.get_logger().fatal(f"Failed to connect to CR5: {e}")
            sys.exit(1)

        # Polling & Safety Timer
        timer_period = 1.0 / max(rate_hz, 1.0)
        self.timer = self.create_timer(timer_period, self._poll_and_verify)
        self._emergency_latched = False

    def _poll_and_verify(self):
        try:
            joints_deg = self.robot.get_joints()
            pose_obj = self.robot.get_pose()
            robot_mode = self.robot.get_mode()
        except CR5Error as e:
            self.get_logger().error(f"Failed reading robot telemetry: {e}")
            return

        # 1. Enforce Safety Envelope with Hysteresis
        violations = []
        HYSTERESIS = 1.0

        for i in range(len(joints_deg)):
            angle = joints_deg[i]
            min_limit = self.MIN_LIMITS[i]
            max_limit = self.MAX_LIMITS[i]

            if not self._emergency_latched:
                if angle <= min_limit or angle >= max_limit:
                    joint_name = self.JOINT_NAMES[i].upper()
                    violations.append(f"{joint_name}={angle:.2f}° (Bounds: [{min_limit:.1f}°, {max_limit:.1f}°])")
            else:
                if angle <= (min_limit + HYSTERESIS) or angle >= (max_limit - HYSTERESIS):
                    violations.append(f"{self.JOINT_NAMES[i].upper()} pending recovery")

        if len(violations) > 0:
            if not self._emergency_latched:
                try:
                    self.robot.stop()
                except CR5Error as e:
                    self.get_logger().fatal(f"CR5 stop() failed: {e}")

                warn_msg = String()
                warn_msg.data = "SAFETY LIMIT TRIGGERED: Latched in stop. Violations: " + ", ".join(violations)
                self.warning_pub.publish(warn_msg)
                self.get_logger().error(warn_msg.data)
                self._emergency_latched = True
        else:
            if self._emergency_latched:
                self.get_logger().info("All axes returned to safe zone. Emergency latch CLEARED.")
                self._emergency_latched = False

        # 2. Publish /joint_states in RADIANS for MoveIt
        positions_rad = [math.radians(deg) for deg in joints_deg]
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        joint_state_msg.name = self.JOINT_NAMES
        joint_state_msg.position = positions_rad
        self.joint_pub.publish(joint_state_msg)

        # 3. Publish /pose [x, y, z, rx, ry, rz]
        rx = 0.0 if pose_obj.rx is None else pose_obj.rx
        ry = 0.0 if pose_obj.ry is None else pose_obj.ry
        rz = 0.0 if pose_obj.rz is None else pose_obj.rz

        pose_msg = Float64MultiArray()
        pose_msg.data = [pose_obj.x, pose_obj.y, pose_obj.z, rx, ry, rz]
        self.pose_pub.publish(pose_msg)

        # 4. Publish /robot_mode (5=Idle, 7=Running, 9=Error)
        mode_msg = Int32()
        mode_msg.data = int(robot_mode)
        self.mode_pub.publish(mode_msg)

    # Command Callbacks
    def _callback_speed(self, msg):
        percent = int(msg.data)
        try:
            self.robot.set_speed(percent)
        except CR5Error as e:
            self.get_logger().error(f"set_speed error: {e}")

    def _callback_stop(self, msg):
        if msg.data:
            self.get_logger().warn("Received STOP request from topic.")
            try:
                self.robot.stop()
            except CR5Error as e:
                self.get_logger().error(f"stop error: {e}")

    def _callback_move_to(self, msg):
        data = list(msg.data)
        if len(data) < 3:
            return

        x = float(data[0])
        y = float(data[1])
        z = float(data[2])
        rx, ry, rz = None, None, None
        is_linear = False

        if len(data) >= 7:
            is_linear = bool(data[6] >= 0.5)
            if is_linear:
                rx, ry, rz = float(data[3]), float(data[4]), float(data[5])
        elif len(data) == 6:
            rx, ry, rz = float(data[3]), float(data[4]), float(data[5])
        elif len(data) == 4:
            is_linear = bool(data[3] >= 0.5)

        try:
            self.robot.move_to(x, y, z, rx=rx, ry=ry, rz=rz, linear=is_linear, wait=False)
        except (CR5Error, CR5LimitError) as e:
            self.get_logger().error(f"move_to rejected: {e}")

    def _callback_move_joints(self, msg: JointTrajectoryPoint):
        # Extract angles from JointTrajectoryPoint.positions instead of msg.data
        angles = list(msg.positions)
        if len(angles) != 6:
            return

        for i in range(len(angles)):
            if angles[i] <= self.MIN_LIMITS[i] or angles[i] >= self.MAX_LIMITS[i]:
                self.get_logger().error(f"Refusing move_joints: Joint {i+1} out of bounds.")
                return

        try:
            self.robot.move_joints(angles, degrees=True, wait=False)
        except (CR5Error, CR5LimitError) as e:
            self.get_logger().error(f"move_joints rejected: {e}")

    def _callback_move_by(self, msg):
        data = list(msg.data)
        if len(data) < 3:
            return

        dx, dy, dz = float(data[0]), float(data[1]), float(data[2])
        try:
            self.robot.move_by(dx=dx, dy=dy, dz=dz, linear=True, wait=False)
        except (CR5Error, CR5LimitError) as e:
            self.get_logger().error(f"move_by rejected: {e}")

    def destroy_node(self):
        try:
            self.robot.stop()
            self.robot.close(disable=False)
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CR5HardwareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
