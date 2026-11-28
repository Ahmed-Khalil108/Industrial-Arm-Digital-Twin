# Dobot CR5 Dual-Arm Digital Twin & MQTT Remote Control Pipeline

An end-to-end ROS 2 Jazzy robotics stack for the **Dobot CR5** 6-DOF industrial manipulator, spanning URDF/Xacro modeling (`dobot_urdf`), MoveIt 2 motion planning (`moveit_pkg`), a hardware abstraction layer and Hybrid Digital Twin trajectory server (`cr5_pkg`), a Mosquitto MQTT bridge, and a browser-based remote control dashboard (`cr5_dashboard`).

---

## Project Overview & Objectives

This workspace implements a full remote-control and digital-twin pipeline for a Dobot CR5 robotic arm:

1. **Robot Description & Simulation (`dobot_urdf`)**: Dual-workstation Xacro assembly (`cr5_dual_system` with `arm1_` on `table` and `arm2_` on `arm2_table` offset at `x = +1.20 m`), STL meshes, `ros2_control` Gazebo Sim integration, and launch files.
2. **Motion Planning (`moveit_pkg`)**: MoveIt 2 configuration (`cr5_arm`, `arm2`, and `both_arms` planning groups, Cached KDL IK, OMPL/Pilz limits, SRDF self/table collision exclusions, and RViz visualization).
3. **Control, Hardware & Digital Twin Stack (`cr5_pkg`)**:
   - `cr5_api.py`: Python TCP/IP API (Dashboard port `29999`, Motion port `30003`, supports Dobot V3/V4 firmware protocols and a built-in `_SimBackend`).
   - `cr5_hardware_node`: Wraps `CR5`, enforces joint envelope safety boundaries with 1.0° hysteresis at 20 Hz, and exposes ROS 2 telemetry and command topics.
   - `cr5_trajectory_server`: `FollowJointTrajectory` action server implementing a **Hybrid Digital Twin** — driving Gazebo `arm2` open-loop with ideal MoveIt trajectories, streaming paced degree setpoints to physical hardware, and slaving Gazebo `arm1` closed-loop to live `/joint_states` feedback.
   - `cr5_interface_node`: Multi-threaded ROS 2 ↔ Mosquitto MQTT bridge connecting web/external MQTT clients to MoveIt 2 (`move_action`, `execute_trajectory`, `compute_cartesian_path`) and hardware safety/speed topics.
4. **Web Control Console (`cr5_dashboard`)**: Dark-themed browser UI communicating over MQTT WebSockets (`ws://localhost:9001`) for live 6-DOF joint/Cartesian telemetry, emergency stop, homing, speed scaling, joint targets, and Cartesian linear/relative moves.

---

## System Architecture & Directory Structure

### End-to-End Pipeline

```text
[cr5_dashboard/index.html]  (Browser UI, Paho MQTT over WS :9001)
         │  cr5/cmd/{joint_goal,cartesian,home,stop,speed}
         ▼  cr5/telemetry/{state,status}
[Mosquitto Broker (:1883 TCP / :9001 WS)]
         │
         ▼
[cr5_interface_node] ── /cmd_speed, /cmd_stop ───────────────────────┐
         │                                                           │
         │ MoveGroup (/move_action), GetCartesianPath,               │
         │ ExecuteTrajectory                                         │
         ▼                                                           │
[MoveIt 2 (move_group)]                                              │
         │  FollowJointTrajectory (/cr5_arm_controller/...)          │
         ▼                                                           ▼
[cr5_trajectory_server (Hybrid Digital Twin)]                [cr5_hardware_node]
   ├──► /arm2_controller/joint_trajectory (Gazebo Open-Loop)     │  TCP :29999/:30003
   ├──► /cmd_move_joints (Deg) ──────────────────────────────────┼─► Dobot CR5 / _SimBackend
   └──◄ /joint_states (Rad) ──► /arm1_controller/joint_trajectory│  (/pose, /robot_mode, /warnings)
                                (Gazebo Closed-Loop Shadow)
```

### Directory Structure

```text
module3_industrial_arm_dashboard/
├── .gitignore
├── README.md
├── cr5_dashboard/
│   └── index.html                     # Browser MQTT control & telemetry console
├── scripts/
│   ├── test_mqtt_cr5.py               # Standalone MQTT command & telemetry verification
│   └── test_fixed_motion.py           # Direct CR5InterfaceNode motion/E-stop test script
└── src/
    ├── cr5_pkg/
    │   ├── package.xml
    │   ├── setup.cfg
    │   ├── setup.py
    │   ├── resource/cr5_pkg
    │   ├── test/
    │   └── cr5_pkg/
    │       ├── __init__.py
    │       ├── cr5_api.py             # Dobot CR5 TCP v3/v4 API + _SimBackend
    │       ├── cr5_hardware_node.py   # 20 Hz safety-enforced hardware/sim ROS 2 node
    │       ├── cr5_interface_node.py  # ROS 2 <-> MQTT bridge & MoveIt 2 client
    │       ├── cr5_trajectory_server.py # Hybrid Digital Twin trajectory server
    │       └── test_direct_action.py  # Direct FollowJointTrajectory tester
    ├── dobot_urdf/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/ros2_controllers.yaml
    │   ├── dobot_rviz/joint_state_relay.py
    │   ├── launch/
    │   │   ├── dobot_rviz.launch.py
    │   │   └── gazebo.launch.py
    │   ├── meshes/                    # STL meshes (cr5, cr3, cr7, cr10, me6, nova, etc.)
    │   ├── rviz/urdf.rviz
    │   └── urdf/
    │       ├── cr5_dual.urdf.xacro
    │       ├── cr5_macro.xacro
    │       ├── cr5_robot.urdf
    │       └── me6_robot.urdf
    └── moveit_pkg/
        ├── CMakeLists.txt
        ├── package.xml
        ├── .setup_assistant
        ├── config/                    # SRDF, kinematics, joint_limits, controllers, moveit.rviz
        └── launch/                    # demo.launch.py, move_group.launch.py, etc.
```

---

## Prerequisites & Verified Dependencies

Verified in the development environment:

- **ROS 2**: Jazzy (`rclpy`, `sensor_msgs`, `std_msgs`, `geometry_msgs`, `trajectory_msgs`, `control_msgs`, `moveit_msgs`, `shape_msgs`, `builtin_interfaces`, `tf2_ros`)
- **Simulation**: Gazebo Sim `8.15.0`, `ros_gz` (`1.0.25`), `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control` (`1.2.20`)
- **MoveIt 2 & Control**: `moveit` (`2.12.4`), `moveit_configs_utils`, `moveit_ros_move_group`, `moveit_kinematics`, `moveit_planners_ompl`, `pilz_industrial_motion_planner`, `ros2_control` (`4.50.0`), `ros2_controllers` (`4.43.1`), `joint_trajectory_controller`, `joint_state_broadcaster`
- **Visualization & URDF**: `rviz2` (`14.1.24`), `urdf` (`2.10.1`), `xacro` (`2.1.1`), `check_urdf`, `robot_state_publisher`, `joint_state_publisher`, `joint_state_publisher_gui`
- **MQTT Stack**: `mosquitto` (`2.0.18`), `mosquitto-clients`, `python3-paho-mqtt` (`1.6.1`)
- **Web Dashboard**: Modern browser with access to `cdnjs.cloudflare.com` (for `mqttws31.min.js`) and Mosquitto WebSocket listener on port `9001`

---

## Build & Launch Instructions

### 1. Build the Workspace

> **Note:** Build using system Python (`/usr/bin/python3`) if a separate Python virtualenv (e.g., NumPy 2.x) is active in `PATH`.

```bash
source /opt/ros/jazzy/setup.bash
cd module3_industrial_arm_dashboard
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

### 2. Configure Mosquitto (TCP + WebSockets)

Ensure Mosquitto listens on both standard MQTT (`1883`) for `cr5_interface_node` and WebSockets (`9001`) for `cr5_dashboard/index.html` (for example, in a Mosquitto config):

```text
listener 1883
allow_anonymous true

listener 9001
protocol websockets
allow_anonymous true
```

### 3. Launch Options

#### Option A: Standalone MoveIt 2 + RViz Mock Demo (`mock_components/GenericSystem`)

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch moveit_pkg demo.launch.py
```

#### Option B: Full Hybrid Digital Twin + MQTT Dashboard Pipeline

Run each component in its own sourced terminal (`source /opt/ros/jazzy/setup.bash && source install/setup.bash`):

1. **Gazebo Sim (Dual CR5 World + Controllers)**:
   ```bash
   ros2 launch dobot_urdf gazebo.launch.py
   ```
2. **MoveIt 2 `move_group` (Sim Time)**:
   ```bash
   ros2 launch moveit_pkg move_group.launch.py
   ```
3. **Hybrid Digital Twin Trajectory Server**:
   ```bash
   ros2 run cr5_pkg cr5_trajectory_server
   ```
4. **CR5 Hardware / Sim Interface Node**:
   - Simulated backend (no physical robot):
     ```bash
     ros2 run cr5_pkg cr5_hardware_node --ros-args -p simulate:=true
     ```
   - Physical Dobot CR5 hardware (`192.168.5.1`):
     ```bash
     ros2 run cr5_pkg cr5_hardware_node --ros-args -p ip:=192.168.5.1 -p simulate:=false
     ```
5. **ROS 2 ↔ MQTT Bridge**:
   ```bash
   ros2 run cr5_pkg cr5_interface_node
   ```
6. **Open the Dashboard**:
   Serve or open `cr5_dashboard/index.html` in a browser (e.g., `python3 -m http.server 8000` inside `cr5_dashboard/` and visit `http://localhost:8000`).

### 4. Verification Scripts

- **MQTT End-to-End Verification** (with pipeline + Mosquitto running):
  ```bash
  python3 scripts/test_mqtt_cr5.py
  ```
- **Direct MoveIt Interface Test** (with `move_group` + trajectory server running):
  ```bash
  python3 scripts/test_fixed_motion.py
  ```

---

## MQTT Topic Reference

| Direction | Topic | Payload Example |
| :--- | :--- | :--- |
| Dashboard → ROS | `cr5/cmd/joint_goal` | `{"joints": [0.0, -30.0, 80.0, 0.0, 45.0, 0.0]}` |
| Dashboard → ROS | `cr5/cmd/cartesian` | `{"x": 250, "y": 0, "z": 300, "linear": false, "move_by": false}` |
| Dashboard → ROS | `cr5/cmd/home` | `{}` |
| Dashboard → ROS | `cr5/cmd/stop` | `{}` |
| Dashboard → ROS | `cr5/cmd/speed` | `{"speed": 50.0}` *(scaled by `0.70` in `cr5_interface_node`)* |
| ROS → Dashboard | `cr5/telemetry/state` | 10 Hz JSON (`joints_deg`, `joints_rad`, `velocities`, `pose_mm_deg`, `robot_mode`, `is_moving`, `has_active_goal`) |
| ROS → Dashboard | `cr5/telemetry/status` | JSON status & safety alert events (`timestamp`, `message`) |

---

## Known Limitations & Notes

- **Mosquitto WebSockets Required for Web UI:** Default Ubuntu Mosquitto installs only enable port `1883`; WebSocket listener `9001` must be explicitly configured for `cr5_dashboard/index.html` to connect.
- **Dashboard CDN Dependency:** `cr5_dashboard/index.html` loads `mqttws31.min.js` from `cdnjs.cloudflare.com`, requiring internet access (or replacing the `<script>` tag with a local copy for air-gapped operation).
- **`_SimBackend` Kinematics:** In `cr5_api.py`, `CR5(simulate=True)` tracks joint angles and Cartesian poses independently without running forward/inverse kinematics.
- **Launch File Naming in `dobot_urdf`:** `dobot_urdf/launch/dobot_rviz.launch.py` launches Gazebo Sim (`gz_sim`) rather than standalone RViz; use `moveit_pkg/launch/demo.launch.py` or `moveit_pkg/launch/moveit_rviz.launch.py` for RViz visualization.
- **`test_fixed_motion.py` Test 2 Log:** Line 42 logs `X=350mm, Y=0mm, Z=450mm` while dispatching `(-350.0, -200.0, 0.0)` with `linear=True`.
- **Default Hardware IP & Safety Scaling:** `cr5_hardware_node` defaults to `192.168.5.1` (`simulate:=false`) and enforces tighter joint bounds (`J2: ±80°`, `J3: ±110°`, `J4: ±85°`) than `CR5Spec`, while `cr5_interface_node` caps slider speed to `70%` of the requested value.
