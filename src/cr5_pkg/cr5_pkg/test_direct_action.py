#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration


class FarMovementTester(Node):
    def __init__(self):
        super().__init__('far_movement_tester')

        self.current_joints = None
        self.joint_names = [
            'arm1_joint1',
            'arm1_joint2',
            'arm1_joint3',
            'arm1_joint4',
            'arm1_joint5',
            'arm1_joint6'
        ]

        # Target configuration (well clear of table, distinct from home [0,0,0,0,0,0]):
        # [J1: +30 deg, J2: -30 deg, J3: +60 deg, J4: 0 deg, J5: +45 deg, J6: 0 deg]
        self.target_joints = [0.5236, -0.5236, 1.0472, 0.0, 0.7854, 0.0]

        # 1. Subscribe to joint states to get current start pose
        self.js_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_cb,
            10
        )

        # 2. Action client connected to the digital twin trajectory server
        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/cr5_arm_controller/follow_joint_trajectory'
        )

        self.get_logger().info('Initializing Far Movement Tester...')

    def _joint_state_cb(self, msg):
        pos_map = dict(zip(msg.name, msg.position))
        if all(j in pos_map for j in self.joint_names):
            self.current_joints = [pos_map[j] for j in self.joint_names]

    def send_interpolated_trajectory(self):
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server /cr5_arm_controller/follow_joint_trajectory not reachable!')
            return

        # Wait for valid live positions from /joint_states
        self.get_logger().info('Polling /joint_states for current starting pose...')
        while self.current_joints is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)

        start_deg = [round(x * 57.2958, 1) for x in self.current_joints]
        target_deg = [round(x * 57.2958, 1) for x in self.target_joints]
        self.get_logger().info(f"Start Pose (deg):  {start_deg}")
        self.get_logger().info(f"Target Pose (deg): {target_deg}")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joint_names

        # Generate 40 smoothly interpolated points over 4.0 seconds (10 Hz)
        num_points = 40
        total_duration = 4.0

        for i in range(num_points + 1):
            alpha = i / float(num_points)
            t_sec = alpha * total_duration

            point = JointTrajectoryPoint()
            # Linear interpolation between current and target
            point.positions = [
                (1.0 - alpha) * self.current_joints[k] + alpha * self.target_joints[k]
                for k in range(6)
            ]
            sec = int(t_sec)
            nanosec = int((t_sec - sec) * 1e9)
            point.time_from_start = Duration(sec=sec, nanosec=nanosec)

            goal.trajectory.points.append(point)

        self.get_logger().info('Dispatching 40-point interpolated trajectory to trajectory server...')
        future = self._action_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal REJECTED by trajectory server!')
            return
        self.get_logger().info('Goal ACCEPTED. Motion streaming in progress...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        result = future.result().result
        self.get_logger().info(f'Execution finished with result error_code: {result.error_code}')
        rclpy.shutdown()


def main():
    rclpy.init()
    tester = FarMovementTester()
    # Allow subscriber pipeline to establish
    for _ in range(5):
        rclpy.spin_once(tester, timeout_sec=0.2)
    tester.send_interpolated_trajectory()
    rclpy.spin(tester)


if __name__ == '__main__':
    main()
