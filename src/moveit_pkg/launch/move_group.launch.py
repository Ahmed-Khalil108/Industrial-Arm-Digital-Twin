from launch import LaunchDescription
from launch_ros.actions import Node, SetParameter
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("cr5_dual_system", package_name="moveit_pkg").to_moveit_configs()
    move_group_params = moveit_config.to_dict()
    move_group_params["use_sim_time"] = True

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[move_group_params],
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=True),
        move_group_node,
    ])
