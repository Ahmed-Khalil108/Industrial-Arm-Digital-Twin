#!/usr/bin/env python3
"""
cr5_trajectory_server.py

Hybrid Digital Twin Server:
- Arm 2: Open-loop ideal simulation twin. Receives MoveIt trajectory directly.
- Physical Hardware: Paced JointTrajectoryPoint stream on /cmd_move_joints.
- Arm 1: Closed-loop shadow twin. Driven strictly by live encoder telemetry
  received from /joint_states.
- Pure synchronous implementation (no asyncio).
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState


class HybridDigitalTwinServer(Node):
    def __init__(self):
        super().__init__('cr5_trajectory_server')
        self._cbg = ReentrantCallbackGroup()

        self.arm1_names = [f'arm1_joint{i}' for i in range(1, 7)]
        self.arm2_names = [f'arm2_joint{i}' for i in range(1, 7)]

        # MoveIt Trajectory Action Server (cr5_arm)
        self._arm1_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/cr5_arm_controller/follow_joint_trajectory',
            execute_callback=self._execute_arm1_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cbg
        )

        # Hardware Waypoint Publisher (to Physical Arm HAL)
        self._hw_cmd_pub = self.create_publisher(JointTrajectoryPoint, '/cmd_move_joints', 10)

        # Gazebo Publishers
        self._gz_arm1_pub = self.create_publisher(JointTrajectory, '/arm1_controller/joint_trajectory', 10)
        self._gz_arm2_pub = self.create_publisher(JointTrajectory, '/arm2_controller/joint_trajectory', 10)

        # Telemetry Feedback Callback (Slaves Gazebo Arm 1 to physical /joint_states)
        self.create_subscription(
            JointState,
            '/joint_states',
            self._telemetry_feedback_callback,
            10,
            callback_group=self._cbg
        )

        self.get_logger().info('Hybrid Digital Twin Server Online.')
        self.get_logger().info('Arm 2: Open-Loop (Ideal) | Arm 1: Closed-Loop (Hardware Feedback)')

    def _goal_callback(self, goal_request):
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        self.get_logger().warn('Trajectory cancel requested.')
        return CancelResponse.ACCEPT

    def _telemetry_feedback_callback(self, msg: JointState):
        """Mirrors live physical encoder angles into Gazebo Arm 1."""
        pos_map = dict(zip(msg.name, msg.position))
        if not all(j in pos_map for j in self.arm1_names):
            return

        gz1_msg = JointTrajectory()
        gz1_msg.joint_names = self.arm1_names

        point = JointTrajectoryPoint()
        point.positions = [pos_map[j] for j in self.arm1_names]
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 40_000_000  # 40ms lookahead for smooth Gazebo spline interpolation

        gz1_msg.points = [point]
        self._gz_arm1_pub.publish(gz1_msg)

    def _execute_arm1_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        points = trajectory.points
        if not points:
            self.get_logger().warn('Received empty trajectory. Aborting.')
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        self.get_logger().info(f'Received trajectory with {len(points)} points from MoveIt.')

        # 1. ARM 2 (OPEN-LOOP): Dispatch full trajectory directly to Gazebo Arm 2
        gz2_msg = JointTrajectory()
        gz2_msg.joint_names = self.arm2_names
        gz2_msg.points = points
        self._gz_arm2_pub.publish(gz2_msg)
        self.get_logger().info('Pushed ideal trajectory to Gazebo Arm 2.')

        # 2. PHYSICAL HARDWARE: Stream waypoints using standard time.sleep pacing
        try:
            start_time = time.time()
            for idx, point in enumerate(points):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.get_logger().warn('Hardware streaming canceled mid-motion.')
                    result = FollowJointTrajectory.Result()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return result

                target_time = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
                elapsed = time.time() - start_time
                if target_time > elapsed:
                    time.sleep(target_time - elapsed)

                msg = JointTrajectoryPoint()
                msg.positions = [math.degrees(rad) for rad in point.positions]
                self._hw_cmd_pub.publish(msg)

            self.get_logger().info('Successfully streamed all trajectory points to hardware.')
            goal_handle.succeed()
            result = FollowJointTrajectory.Result()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            return result

        except Exception as e:
            self.get_logger().error(f'Error during hardware trajectory dispatch: {str(e)}')
            goal_handle.abort()
            return FollowJointTrajectory.Result()


def main(args=None):
    rclpy.init(args=args)
    node = HybridDigitalTwinServer()
    executor = MultiThreadedExecutor(num_threads=8)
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
