import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("cr5_dual_system", package_name="moveit_pkg")
        .robot_description(file_path="config/cr5_dual_system.urdf.xacro")
        .robot_description_semantic(file_path="config/cr5_dual_system.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    pkg_share = get_package_share_directory("moveit_pkg")
    ros2_controllers_path = os.path.join(pkg_share, "config", "ros2_controllers.yaml")

    # 1. Robot State Publisher
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        respawn=True,
        output="screen",
        parameters=[moveit_config.robot_description],
    )

    # 2. ros2_control_node (Controller Manager)
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_config.robot_description,
            ros2_controllers_path,
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    # 3. Controller Spawners
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["cr5_arm_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    arm2_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["cr5_arm2_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # 4. MoveGroup
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    # 5. RViz2
    rviz_config_path = os.path.join(pkg_share, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.kinematics,
        ],
    )

    # 6. Static TF for World Anchor
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "table"],
    )

    return LaunchDescription([
        rsp_node,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        arm2_controller_spawner,
        move_group_node,
        rviz_node,
        static_tf,
    ])
