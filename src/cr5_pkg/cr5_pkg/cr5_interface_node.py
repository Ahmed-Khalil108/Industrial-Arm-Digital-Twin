#!/usr/bin/env python3
"""
cr5_interface_node.py

ROS 2 to MQTT (Mosquitto) Bridge for Dobot CR5:
- Subscribes to MQTT command topics:
    * cr5/cmd/joint_goal  -> {"joints": [j1, j2, j3, j4, j5, j6]}
    * cr5/cmd/cartesian   -> {"x": mm, "y": mm, "z": mm, "linear": bool, "move_by": bool}
    * cr5/cmd/home        -> {} or empty
    * cr5/cmd/stop        -> {} or empty
    * cr5/cmd/speed       -> {"speed": 50.0} or 50.0
- Publishes MQTT telemetry:
    * cr5/telemetry/state  (10 Hz JSON telemetry)
    * cr5/telemetry/status (State transitions and safety warnings)
- Connects to MoveIt 2 to execute collision-free paths.
"""

import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64MultiArray, Int32, String
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

import paho.mqtt.client as mqtt


class CR5InterfaceNode(Node):
    def __init__(self):
        super().__init__("cr5_interface_node")
        self._cbg = ReentrantCallbackGroup()

        # Joint Names
        self.arm1_joint_names = [f"arm1_joint{i}" for i in range(1, 7)]

        # Telemetry Cache
        self.current_joints_rad = [0.0] * 6
        self.current_joints_deg = [0.0] * 6
        self.current_velocities = [0.0] * 6
        self.current_pose_mm_deg = [0.0] * 6
        self.robot_mode = 5  # 5=Idle, 7=Running, 9=Error

        # ROS 2 Publishers
        self.pub_speed = self.create_publisher(Float32, "/cmd_speed", 10)
        self.pub_stop = self.create_publisher(Bool, "/cmd_stop", 10)

        # ROS 2 Subscriptions
        self.create_subscription(JointState, "/joint_states", self._callback_joint_states, 10, callback_group=self._cbg)
        self.create_subscription(Float64MultiArray, "/pose", self._callback_pose, 10, callback_group=self._cbg)
        self.create_subscription(Int32, "/robot_mode", self._callback_robot_mode, 10, callback_group=self._cbg)
        self.create_subscription(String, "/warnings", self._callback_warnings, 10, callback_group=self._cbg)

        # MoveIt 2 Action & Service Clients
        self._move_group_client = ActionClient(self, MoveGroup, "move_action", callback_group=self._cbg)
        self._execute_traj_client = ActionClient(self, ExecuteTrajectory, "execute_trajectory", callback_group=self._cbg)
        self._cartesian_path_client = self.create_client(GetCartesianPath, "compute_cartesian_path", callback_group=self._cbg)

        self._active_goal_handle = None

        # ---------------------------------------------------------------------
        # MQTT Client Initialization
        # ---------------------------------------------------------------------
        self.declare_parameter("mqtt_host", "localhost")
        self.declare_parameter("mqtt_port", 1883)
        self.mqtt_host = self.get_parameter("mqtt_host").get_parameter_value().string_value
        self.mqtt_port = self.get_parameter("mqtt_port").get_parameter_value().integer_value

        try:
            from paho.mqtt.enums import CallbackAPIVersion
            self.mqtt_client = mqtt.Client(CallbackAPIVersion.VERSION2, client_id="cr5_ros2_interface")
        except (ImportError, AttributeError):
            self.mqtt_client = mqtt.Client(client_id="cr5_ros2_interface")

        self.mqtt_client.on_connect = self._on_mqtt_connect
        self.mqtt_client.on_message = self._on_mqtt_message

        try:
            self.mqtt_client.connect(self.mqtt_host, self.mqtt_port, 60)
            self.mqtt_client.loop_start()
            self.get_logger().info(f"Connected to Mosquitto broker at {self.mqtt_host}:{self.mqtt_port}")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to MQTT broker: {str(e)}")

        # 10 Hz Telemetry Publisher Timer
        self._telemetry_timer = self.create_timer(0.1, self._publish_mqtt_telemetry, callback_group=self._cbg)
        self.get_logger().info("CR5 Interface Node online with Mosquitto bridge active.")

    # -------------------------------------------------------------------------
    # MQTT Callbacks
    # -------------------------------------------------------------------------
    def _on_mqtt_connect(self, client, userdata, flags, rc, *args):
        self.get_logger().info("MQTT Connected. Subscribing to command topics...")
        client.subscribe("cr5/cmd/#")
        self.mqtt_publish_status("CR5 ROS 2 Bridge connected to broker.")

    def _on_mqtt_message(self, client, userdata, msg):
        topic = msg.topic
        payload_str = msg.payload.decode("utf-8").strip()
        self.get_logger().info(f"[MQTT RX] Topic: {topic} | Payload: {payload_str}")

        try:
            data = json.loads(payload_str) if payload_str else {}
        except json.JSONDecodeError:
            data = payload_str

        if topic == "cr5/cmd/joint_goal":
            if isinstance(data, dict) and "joints" in data:
                self.send_joint_goal(data["joints"])
            elif isinstance(data, list):
                self.send_joint_goal(data)
            else:
                self.mqtt_publish_status("REJECTED: cr5/cmd/joint_goal requires a list or {'joints': [...]}")

        elif topic == "cr5/cmd/cartesian":
            if isinstance(data, dict) and all(k in data for k in ("x", "y", "z")):
                self.dispatch_cartesian_target(
                    x=float(data["x"]),
                    y=float(data["y"]),
                    z=float(data["z"]),
                    linear=bool(data.get("linear", False)),
                    move_by=bool(data.get("move_by", False))
                )
            else:
                self.mqtt_publish_status("REJECTED: cr5/cmd/cartesian requires {'x', 'y', 'z'}")

        elif topic == "cr5/cmd/home":
            self.ui_home()

        elif topic == "cr5/cmd/stop":
            self.ui_stop()

        elif topic == "cr5/cmd/speed":
            speed_val = data.get("speed", data) if isinstance(data, dict) else data
            try:
                self.ui_set_speed(float(speed_val))
            except ValueError:
                self.mqtt_publish_status("REJECTED: Invalid speed payload.")

    def mqtt_publish_status(self, message: str):
        self.mqtt_client.publish("cr5/telemetry/status", json.dumps({
            "timestamp": time.time(),
            "message": message
        }))

    def _publish_mqtt_telemetry(self):
        telemetry_payload = {
            "timestamp": time.time(),
            "joints_deg": [round(j, 2) for j in self.current_joints_deg],
            "joints_rad": [round(j, 4) for j in self.current_joints_rad],
            "velocities": [round(v, 3) for v in self.current_velocities],
            "pose_mm_deg": [round(p, 2) for p in self.current_pose_mm_deg],
            "robot_mode": self.robot_mode,
            "is_moving": self.is_robot_moving(),
            "has_active_goal": self._active_goal_handle is not None
        }
        self.mqtt_client.publish("cr5/telemetry/state", json.dumps(telemetry_payload))

    # -------------------------------------------------------------------------
    # Telemetry Callbacks (ROS 2)
    # -------------------------------------------------------------------------
    def _callback_robot_mode(self, msg: Int32):
        self.robot_mode = msg.data

    def _callback_joint_states(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        name_to_vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}

        for i, name in enumerate(self.arm1_joint_names):
            if name in name_to_pos:
                self.current_joints_rad[i] = name_to_pos[name]
                self.current_joints_deg[i] = math.degrees(name_to_pos[name])
            if name in name_to_vel:
                self.current_velocities[i] = name_to_vel[name]

    def _callback_pose(self, msg: Float64MultiArray):
        for i in range(min(6, len(msg.data))):
            self.current_pose_mm_deg[i] = msg.data[i]

    def _callback_warnings(self, msg: String):
        self.get_logger().warn(f"[SAFETY ALERT]: {msg.data}")
        self.mqtt_publish_status(f"SAFETY ALERT: {msg.data}")

    # -------------------------------------------------------------------------
    # Gatekeeper
    # -------------------------------------------------------------------------
    def is_robot_moving(self) -> bool:
        return self.robot_mode == 7 or self._active_goal_handle is not None

    def _can_accept_motion_command(self) -> bool:
        if self.is_robot_moving():
            self.get_logger().warn("Robot is actively moving. Command ignored.")
            self.mqtt_publish_status("REJECTED: Robot is currently in motion.")
            return False

        if self.robot_mode == 9:
            self.get_logger().error("Robot is in ERROR state (Mode 9). Clear alarms first.")
            self.mqtt_publish_status("REJECTED: Robot in error mode 9. Clear alarms.")
            return False

        return True

    # -------------------------------------------------------------------------
    # Commands
    # -------------------------------------------------------------------------
    def ui_set_speed(self, slider_val: float):
        clamped = max(1.0, min(100.0, float(slider_val)))
        scaled = round(clamped * 0.70)
        msg = Float32()
        msg.data = float(scaled)
        self.pub_speed.publish(msg)
        self.get_logger().info(f"Speed set: UI {clamped}% -> Hardware {scaled}%")
        self.mqtt_publish_status(f"Speed set to {scaled}%")

    def ui_stop(self):
        if self._active_goal_handle is not None:
            self.get_logger().warn("Aborting active MoveIt trajectory...")
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None

        stop_msg = Bool()
        stop_msg.data = True
        self.pub_stop.publish(stop_msg)
        self.get_logger().warn("STOP signal dispatched to hardware.")
        self.mqtt_publish_status("EMERGENCY STOP dispatched.")

    def ui_home(self):
        self.send_joint_goal([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def send_joint_goal(self, angles_deg):
        if not self._can_accept_motion_command():
            return

        if not self._move_group_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("MoveGroup action server ('move_action') not available.")
            self.mqtt_publish_status("ERROR: MoveGroup server not available.")
            return

        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = "cr5_arm"
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.start_state.is_diff = True
        goal_msg.planning_options.plan_only = False

        constraints = Constraints()
        for i, deg in enumerate(angles_deg):
            jc = JointConstraint()
            jc.joint_name = self.arm1_joint_names[i]
            jc.position = math.radians(deg)
            jc.tolerance_above = 0.05
            jc.tolerance_below = 0.05
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        goal_msg.request.goal_constraints.append(constraints)
        self.get_logger().info(f"Dispatching joint goal: {angles_deg}")
        self.mqtt_publish_status(f"Dispatching joint goal: {angles_deg}")

        future = self._move_group_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_callback)

    def dispatch_cartesian_target(self, x: float, y: float, z: float, linear: bool = False, move_by: bool = False):
        if not self._can_accept_motion_command():
            return

        if move_by:
            target_x_m = (self.current_pose_mm_deg[0] + x) / 1000.0
            target_y_m = (self.current_pose_mm_deg[1] + y) / 1000.0
            target_z_m = (self.current_pose_mm_deg[2] + z) / 1000.0
        else:
            target_x_m = x / 1000.0
            target_y_m = y / 1000.0
            target_z_m = z / 1000.0

        if linear:
            self._plan_and_execute_cartesian_path(target_x_m, target_y_m, target_z_m)
        else:
            self._plan_and_execute_pose_goal(target_x_m, target_y_m, target_z_m)

    def _plan_and_execute_pose_goal(self, x_m: float, y_m: float, z_m: float):
        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = "cr5_arm"
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.start_state.is_diff = True
        goal_msg.planning_options.plan_only = False

        pos_constraint = PositionConstraint()
        pos_constraint.header.frame_id = "world"
        pos_constraint.link_name = "arm1_tcp"

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.01, 0.01, 0.01]

        target_pose = Pose()
        target_pose.position.x = x_m
        target_pose.position.y = y_m
        target_pose.position.z = z_m
        target_pose.orientation.w = 1.0

        bv = BoundingVolume()
        bv.primitives.append(box)
        bv.primitive_poses.append(target_pose)
        pos_constraint.constraint_region = bv
        pos_constraint.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(pos_constraint)
        goal_msg.request.goal_constraints.append(constraints)

        self.get_logger().info(f"Planning path to ({x_m:.3f}, {y_m:.3f}, {z_m:.3f}) m")
        self.mqtt_publish_status(f"Planning path to ({x_m:.3f}, {y_m:.3f}, {z_m:.3f}) m")
        future = self._move_group_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_callback)

    def _plan_and_execute_cartesian_path(self, x_m: float, y_m: float, z_m: float):
        if not self._cartesian_path_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("Cartesian path service not available.")
            self.mqtt_publish_status("ERROR: Cartesian path service not available.")
            return

        req = GetCartesianPath.Request()
        req.header.frame_id = "world"
        req.group_name = "cr5_arm"
        req.link_name = "arm1_tcp"
        req.max_step = 0.01
        req.jump_threshold = 0.0
        req.avoid_collisions = True

        target_pose = Pose()
        target_pose.position.x = x_m
        target_pose.position.y = y_m
        target_pose.position.z = z_m
        target_pose.orientation.w = 1.0
        req.waypoints = [target_pose]

        self.get_logger().info(f"Computing linear straight line to ({x_m:.3f}, {y_m:.3f}, {z_m:.3f}) m")
        future = self._cartesian_path_client.call_async(req)
        future.add_done_callback(self._cartesian_path_response_callback)

    def _cartesian_path_response_callback(self, future):
        res = future.result()
        if res.fraction < 0.95:
            self.get_logger().error(f"Cartesian path blocked ({res.fraction*100:.1f}% achievable). Aborted.")
            self.mqtt_publish_status(f"REJECTED: Cartesian path blocked ({res.fraction*100:.1f}%)")
            return

        self.get_logger().info(f"Executing Cartesian path ({res.fraction*100:.1f}%)...")
        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = res.solution
        future_exec = self._execute_traj_client.send_goal_async(exec_goal)
        future_exec.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Motion goal rejected by MoveIt.")
            self.mqtt_publish_status("REJECTED: Motion goal rejected by MoveIt.")
            self._active_goal_handle = None
            return

        self.get_logger().info("MoveIt accepted goal. Execution in progress...")
        self.mqtt_publish_status("IN_PROGRESS: Motion executing.")
        self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        self._active_goal_handle = None
        self.get_logger().info("Motion execution complete.")
        self.mqtt_publish_status("SUCCESS: Motion execution completed.")

    def destroy_node(self):
        if hasattr(self, "mqtt_client"):
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CR5InterfaceNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
