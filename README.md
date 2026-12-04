# Industrial Arm Digital Twin

A ROS 2 Jazzy workspace for the **Dobot CR5** 6-DOF manipulator comprising URDF/Xacro robot descriptions and Gazebo Sim integration (`dobot_urdf`), MoveIt 2 motion planning (`moveit_pkg`), a TCP/simulation hardware abstraction layer, Hybrid Digital Twin trajectory server, and ROS 2–MQTT bridge (`cr5_pkg`), plus a browser control console (`cr5_dashboard`).

---

## System Architecture

### End-to-End Pipeline

```text
[cr5_dashboard/index.html]  (Paho MQTT over WebSockets :9001)
         │  cr5/cmd/{joint_goal,cartesian,home,stop,speed}
         ▼  cr5/telemetry/{state,status}
[Mosquitto Broker (:1883 TCP / :9001 WS)]
         │
         ▼
[cr5_interface_node] ── /cmd_speed, /cmd_stop ─────────────────────────┐
         │                                                             │
         │ MoveGroup (/move_action), GetCartesianPath,                 │
         │ ExecuteTrajectory (group: cr5_arm, tip: arm1_tcp)           │
         ▼                                                             │
[MoveIt 2 (move_group)]                                                │
         │  FollowJointTrajectory (/cr5_arm_controller/...)            │
         ▼                                                             ▼
[cr5_trajectory_server (Hybrid Digital Twin)]                [cr5_hardware_node]
   ├──► /arm2_controller/joint_trajectory (Gazebo Open-Loop)     │  TCP :29999/:30003
   ├──► /cmd_move_joints (Deg) ──────────────────────────────────┼─► Dobot CR5 / _SimBackend
   └──◄ /joint_states (Rad) ──► /arm1_controller/joint_trajectory│  (/pose, /robot_mode, /warnings)
                                (Gazebo Closed-Loop Shadow)
```

---

## Live Demos & Screenshots

### Hybrid Digital Twin & Web Console Demo

Shows `cr5_dashboard/index.html` dispatching a joint target, zooming into the Gazebo Sim `cr5_dual_system` viewport (`arm2` executing the planned MoveIt trajectory open-loop on the left table while `arm1` tracks live `/joint_states` closed-loop on the right table), and zooming back out to show the physical Dobot CR5 and simulated arms aligned at the final pose.

<img src="docs/media/this_one_digital_twin_demo.gif" alt="Hybrid Digital Twin and Web Console Demo" width="320">

[Watch full-resolution silent video (`this_one_digital_twin_demo.mp4`)](docs/media/this_one_digital_twin_demo.mp4)

### Dashboard, Gazebo & Physical CR5 Synchronization

Shows the Gazebo Sim dual-arm workstation on the wall display, live `cr5_dashboard/index.html` telemetry (`CONNECTED`, `RUNNING (7)`, `Motion Active: YES`, and real-time joint angles), and the physical Dobot CR5 arm moving to the commanded target.

<img src="docs/media/cr5_dashboard_gazebo_sync.gif" alt="Dashboard, Gazebo, and Physical CR5 Synchronization" width="320">

[Watch full-resolution silent video (`cr5_dashboard_gazebo_sync.mp4`)](docs/media/cr5_dashboard_gazebo_sync.mp4)

### Physical Dobot CR5 Trajectory Execution

Shows the physical Dobot CR5 arm mounted on the workstation table executing a multi-waypoint articulated motion sequence alongside the teach pendant.

<img src="docs/media/cr5_physical_motion_sequence.gif" alt="Physical Dobot CR5 Trajectory Execution" width="520">

[Watch full-resolution silent video (`cr5_physical_motion_sequence.mp4`)](docs/media/cr5_physical_motion_sequence.mp4)

### Physical Workstation Setup

Physical Dobot CR5 6-DOF manipulator mounted on the workstation table with its teach pendant:

<img src="docs/media/cr5_hardware_workstation.jpeg" alt="Dobot CR5 physical workstation and teach pendant" width="420">

### ROS 2 TF Frames Graph (`view_frames`)

Transform tree recorded across the dual-arm system (`world` → `table` → `arm1_base_link`..`arm1_tcp` and `world` → `arm2_table` → `arm2_base_link`..`arm2_tcp`):

<img src="docs/media/cr5_tf_frames_graph.png" alt="ROS 2 TF Frames Graph for Dual-Arm CR5 System" width="460">

### Single-Arm CR5 Simulation Preview

Early URDF visualization of the Dobot CR5 arm mounted on the workstation table:

<img src="docs/media/cr5_urdf_preview.png" alt="Dobot CR5 URDF Simulation View" width="320">

---

## Package & Component Breakdown

### 1. `dobot_urdf` (`src/dobot_urdf`, `ament_cmake`)
- **Dual-Workstation Xacro (`urdf/cr5_dual.urdf.xacro`)**: Instantiates `world` → `table` (`0.60 × 1.50 × 0.60 m`, tabletop at `z = +0.60 m`) with `arm1_`, and (when `dual_arm:=true`) `arm2_table` offset at `x = +1.20 m` with `arm2_`. When `sim_gazebo:=true`, configures `gz_ros2_control/GazeboSimSystem` and `libgz_ros2_control-system.so` with `config/ros2_controllers.yaml`.
- **CR5 Macro & Robot Models**: `urdf/cr5_macro.xacro` defines the 6-DOF CR5 chain (`${prefix}base_link`, `Link1`–`Link6`, `tcp`) using `meshes/cr5/*.STL`. Standalone `urdf/cr5_robot.urdf` and `urdf/me6_robot.urdf` plus STL mesh sets across Dobot CR/ME/Nova series are also included in `meshes/`.
- **Simulation Launches (`launch/gazebo.launch.py`, `launch/dobot_rviz.launch.py`)**: Both compile `cr5_dual.urdf.xacro` (`sim_gazebo:=true dual_arm:=true`), export `GZ_SIM_RESOURCE_PATH` and `GAZEBO_MODEL_PATH`, launch Gazebo Sim (`empty.sdf`), start `ros_gz_bridge` for `/clock`, run `robot_state_publisher` (`use_sim_time:=True`), spawn `cr5_dual_system`, and spawn `joint_state_broadcaster`, `arm1_controller`, and `arm2_controller`.
- **Joint State Relay (`dobot_rviz/joint_state_relay.py`)**: Utility script (`joint_state_relay <urdf_path> [--robot]`) relaying `/joint_states` (or `/joint_states_robot` in `--robot` bridge mode) to `/rsp_joint_states` (and `/joint_states`).

### 2. `moveit_pkg` (`src/moveit_pkg`, `ament_cmake`)
- **SRDF (`config/cr5_dual_system.srdf`)**: Defines planning groups `cr5_arm` (`arm1_base_link` → `arm1_tcp`), `arm2` (`arm2_base_link` → `arm2_tcp`), and `both_arms`, `home` group states, and disabled self/table collision pairs.
- **Kinematics & Controllers**: Uses `cached_ik_kinematics_plugin/CachedKDLKinematicsPlugin` (`config/kinematics.yaml`), `MoveItSimpleControllerManager` (`config/moveit_controllers.yaml`) targeting `cr5_arm_controller` and `cr5_arm2_controller` (`FollowJointTrajectory`), joint velocity/acceleration scaling (`0.1` default in `config/joint_limits.yaml`), Pilz Cartesian limits (`config/pilz_cartesian_limits.yaml`), and `mock_components/GenericSystem` (`config/cr5_dual_system.ros2_control.xacro`).
- **Launch Files**: `launch/demo.launch.py` brings up `robot_state_publisher`, `ros2_control_node`, controllers (`joint_state_broadcaster`, `cr5_arm_controller`, `cr5_arm2_controller`), `move_group`, `rviz2` (`config/moveit.rviz`), and static TF `world → table`. `launch/move_group.launch.py` runs `move_group` with `use_sim_time:=True`.

### 3. `cr5_pkg` (`src/cr5_pkg`, `ament_python`)
- **`cr5_api.py`**: Provides `CR5`, `CR5Spec`, `Pose`, `Joints`, `Wait`, `Output`, `_DobotTcpBackend` (Dobot V3/V4 TCP text protocols on dashboard port `29999` and motion port `30003`, default IP `192.168.5.1`), and `_SimBackend` (`CR5(simulate=True)` tracking joint angles and pose values directly in memory). Enforces `CR5Spec.JOINT_LIMITS_DEG` and `900.0 mm` spherical reach checks from `SHOULDER_HEIGHT_MM = 147.0`.
- **`cr5_hardware_node` (`cr5_hardware_node.py`)**: Parameters `ip` (`"192.168.5.1"`), `simulate` (`False`), `publish_rate_hz` (`20.0`). Polls `CR5` telemetry, enforces joint bounds (`[-357.5..357.5]`, `[-80..80]`, `[-110..110]`, `[-85..85]`, `[-178.5..178.5]`, `[-357.5..357.5]` deg) with `1.0°` hysteresis latching `stop()` and publishing `/warnings` (`std_msgs/String`). Publishes `/joint_states` (`sensor_msgs/JointState`, radians), `/pose` (`std_msgs/Float64MultiArray`, mm/deg), and `/robot_mode` (`std_msgs/Int32`: `5` Idle, `7` Running, `9` Error). Subscribes to `/cmd_speed` (`Float32`), `/cmd_stop` (`Bool`), `/cmd_move_to` (`Float64MultiArray`), `/cmd_move_by` (`Float64MultiArray`), and `/cmd_move_joints` (`trajectory_msgs/JointTrajectoryPoint`, degrees).
- **`cr5_trajectory_server` (`cr5_trajectory_server.py`)**: Serves `/cr5_arm_controller/follow_joint_trajectory` (`FollowJointTrajectory`). Pushes the incoming MoveIt trajectory to `/arm2_controller/joint_trajectory` for `arm2_joint1..6`, paces `time_from_start` waypoints in degrees to `/cmd_move_joints`, and mirrors live `/joint_states` for `arm1_joint1..6` onto `/arm1_controller/joint_trajectory` (`40 ms` lookahead).
- **`cr5_interface_node` (`cr5_interface_node.py`)**: Parameters `mqtt_host` (`"localhost"`), `mqtt_port` (`1883`). Bridges Mosquitto (`cr5/cmd/#`, `cr5/telemetry/state` at `10 Hz`, `cr5/telemetry/status`) to ROS 2 (`/cmd_speed` scaled by `0.70` of requested percentage, `/cmd_stop`, `/joint_states`, `/pose`, `/robot_mode`, `/warnings`) and MoveIt 2 (`move_action`, `execute_trajectory`, `compute_cartesian_path`).
- **`test_direct_action.py`**: Sends a 40-point, 4.0-second interpolated `FollowJointTrajectory` (`[30°, -30°, 60°, 0°, 45°, 0°]`) directly to `/cr5_arm_controller/follow_joint_trajectory`.

### 4. `cr5_dashboard` & Verification Scripts
- **`cr5_dashboard/index.html`**: Browser console using Paho MQTT (`mqttws31.min.js` loaded from `cdnjs.cloudflare.com`) over WebSockets (`ws://<host>:9001`). Displays broker status, robot mode/motion/goal badges, 6-DOF joint table, Cartesian pose, speed slider, joint target inputs, Load Greeting Pose (`[0, -30, 80, 0, 45, 0]`), Cartesian absolute/relative/linear target controls, and an event log.
- **`scripts/test_mqtt_cr5.py`**: Connects to Mosquitto (`localhost:1883`), sets speed to `60%`, commands ready pose `[0, -30, 80, 0, 45, 0]`, waves J4/J5 left and right, and commands home.
- **`scripts/test_fixed_motion.py`**: Instantiates `CR5InterfaceNode` (`use_sim_time:=true`) and executes joint goal `[-120, -40, 0, 0, 0, 0]`, linear Cartesian target `(-350.0, -200.0, 0.0)`, homing, E-stop interruption after `1.5 s`, and joint goal `[0, -30, 0, 30, 100, 0]`.

---

## Directory Structure

```text
module3_industrial_arm_dashboard/
├── .gitignore
├── README.md
├── cr5_dashboard/
│   └── index.html
├── docs/
│   └── media/
│       ├── cr5_dashboard_gazebo_sync.gif
│       ├── cr5_dashboard_gazebo_sync.mp4
│       ├── cr5_hardware_workstation.jpeg
│       ├── cr5_physical_motion_sequence.gif
│       ├── cr5_physical_motion_sequence.mp4
│       ├── cr5_tf_frames_graph.png
│       ├── cr5_urdf_preview.png
│       ├── this_one_digital_twin_demo.gif
│       └── this_one_digital_twin_demo.mp4
├── scripts/
│   ├── test_fixed_motion.py
│   └── test_mqtt_cr5.py
└── src/
    ├── cr5_pkg/
    │   ├── package.xml
    │   ├── setup.cfg
    │   ├── setup.py
    │   ├── resource/cr5_pkg
    │   ├── test/
    │   └── cr5_pkg/
    │       ├── __init__.py
    │       ├── cr5_api.py
    │       ├── cr5_hardware_node.py
    │       ├── cr5_interface_node.py
    │       ├── cr5_trajectory_server.py
    │       └── test_direct_action.py
    ├── dobot_urdf/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/ros2_controllers.yaml
    │   ├── dobot_rviz/joint_state_relay.py
    │   ├── launch/
    │   │   ├── dobot_rviz.launch.py
    │   │   └── gazebo.launch.py
    │   ├── meshes/
    │   ├── rviz/urdf.rviz
    │   └── urdf/
    │       ├── cr5_dual.urdf.xacro
    │       ├── cr5_macro.xacro
    │       ├── cr5_robot.urdf
    │       └── me6_robot.urdf
    └── moveit_pkg/
        ├── .setup_assistant
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/
        └── launch/
```

---

## Dependencies

Declared across `package.xml` files, launch configurations, and scripts:

- **ROS 2 & Control**: `rclpy`, `sensor_msgs`, `std_msgs`, `geometry_msgs`, `trajectory_msgs`, `control_msgs`, `moveit_msgs`, `shape_msgs`, `builtin_interfaces`, `tf2_ros`, `robot_state_publisher`, `joint_state_publisher`, `joint_state_publisher_gui`, `xacro`, `rviz2`, `ros2launch`, `ros2_control`, `ros2_controllers`, `controller_manager`, `joint_trajectory_controller`, `joint_state_broadcaster`
- **Simulation**: `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`
- **MoveIt 2**: `moveit_configs_utils`, `moveit_ros_move_group`, `moveit_kinematics`, `moveit_planners`, `moveit_simple_controller_manager`, `moveit_ros_visualization`, `moveit_ros_warehouse`, `moveit_setup_assistant`, `warehouse_ros_mongo`
- **MQTT & Web UI**: `mosquitto` (TCP `:1883` + WebSocket `:9001`), `paho-mqtt` (`paho.mqtt.client`), and browser network access for `cdnjs.cloudflare.com/ajax/libs/paho-mqtt/1.0.1/mqttws31.min.js`

---

## Build & Launch Instructions

### 1. Build the Workspace

```bash
source /opt/ros/jazzy/setup.bash
cd module3_industrial_arm_dashboard
colcon build --symlink-install
source install/setup.bash
```

*(If a separate Python virtual environment is active in `PATH`, deactivate it or pass `--cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`.)*

### 2. Configure Mosquitto (TCP + WebSockets)

```text
listener 1883
allow_anonymous true

listener 9001
protocol websockets
allow_anonymous true
```

### 3. Run Standalone MoveIt 2 + RViz Mock Demo

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch moveit_pkg demo.launch.py
```

### 4. Run Full Hybrid Digital Twin & MQTT Dashboard Pipeline

In separate terminals (`source /opt/ros/jazzy/setup.bash && source install/setup.bash`):

1. **Gazebo Sim (Dual CR5 World + Controllers)**:
   ```bash
   ros2 launch dobot_urdf gazebo.launch.py
   ```
2. **MoveIt 2 `move_group` (`use_sim_time:=True`)**:
   ```bash
   ros2 launch moveit_pkg move_group.launch.py
   ```
3. **Hybrid Digital Twin Trajectory Server**:
   ```bash
   ros2 run cr5_pkg cr5_trajectory_server
   ```
4. **CR5 Hardware / Simulation Node**:
   - Simulated backend:
     ```bash
     ros2 run cr5_pkg cr5_hardware_node --ros-args -p simulate:=true
     ```
   - Physical Dobot CR5 (`192.168.5.1`):
     ```bash
     ros2 run cr5_pkg cr5_hardware_node --ros-args -p ip:=192.168.5.1 -p simulate:=false
     ```
5. **ROS 2 ↔ MQTT Bridge**:
   ```bash
   ros2 run cr5_pkg cr5_interface_node
   ```
6. **Web Control Console**:
   Serve `cr5_dashboard/` over HTTP (for example `python3 -m http.server 8000` inside `cr5_dashboard/`) and open `http://localhost:8000`.

### 5. Verification Scripts

- **MQTT Verification** (with Mosquitto and ROS 2 pipeline active):
  ```bash
  python3 scripts/test_mqtt_cr5.py
  ```
- **Direct `CR5InterfaceNode` Verification** (with sourced workspace, `move_group`, and `cr5_trajectory_server` running):
  ```bash
  source install/setup.bash
  python3 scripts/test_fixed_motion.py
  ```
- **Direct `FollowJointTrajectory` Action Test**:
  ```bash
  source install/setup.bash
  python3 src/cr5_pkg/cr5_pkg/test_direct_action.py
  ```

---

## MQTT Topic Reference

| Direction | Topic | Payload |
| :--- | :--- | :--- |
| Dashboard → ROS | `cr5/cmd/joint_goal` | `{"joints": [0.0, -30.0, 80.0, 0.0, 45.0, 0.0]}` (degrees) |
| Dashboard → ROS | `cr5/cmd/cartesian` | `{"x": 250, "y": 0, "z": 300, "linear": false, "move_by": false}` (mm) |
| Dashboard → ROS | `cr5/cmd/home` | `{}` |
| Dashboard → ROS | `cr5/cmd/stop` | `{}` |
| Dashboard → ROS | `cr5/cmd/speed` | `{"speed": 50.0}` (scaled to `round(clamp(speed, 1, 100) * 0.70)`) |
| ROS → Dashboard | `cr5/telemetry/state` | `10 Hz` JSON (`timestamp`, `joints_deg`, `joints_rad`, `velocities`, `pose_mm_deg`, `robot_mode`, `is_moving`, `has_active_goal`) |
| ROS → Dashboard | `cr5/telemetry/status` | JSON event log (`timestamp`, `message`) |
