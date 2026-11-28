import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dobot_urdf = get_package_share_directory("dobot_urdf")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    # Parent directory of pkg_dobot_urdf resolves to: <workspace>/install/dobot_urdf/share
    gazebo_model_path = os.path.dirname(pkg_dobot_urdf)

    # 1. Environment variables to resolve STL meshes in Gazebo Sim
    current_gz_resource_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    current_gazebo_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")

    new_gz_resource = (
        f"{gazebo_model_path}:{current_gz_resource_path}"
        if current_gz_resource_path
        else gazebo_model_path
    )
    new_model_path = (
        f"{gazebo_model_path}:{current_gazebo_model_path}"
        if current_gazebo_model_path
        else gazebo_model_path
    )

    set_env_gz = SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=new_gz_resource)
    set_env_classic = SetEnvironmentVariable(name="GAZEBO_MODEL_PATH", value=new_model_path)

    # 2. Compile Xacro with sim_gazebo:=true and dual_arm:=true
    xacro_file = os.path.join(pkg_dobot_urdf, "urdf", "cr5_dual.urdf.xacro")

    # Raw command substitution for CLI flags
    robot_description_cmd = Command([
        "xacro ", xacro_file, " sim_gazebo:=true dual_arm:=true"
    ])

    # Wrapped string parameter value for node parameters
    robot_description_param = ParameterValue(robot_description_cmd, value_type=str)

    # 3. Launch Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    # 4. Bridge /clock topic from Gazebo to ROS 2
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    # 5. Robot State Publisher
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description_param,
            "use_sim_time": True,
        }],
    )

    # 6. Spawn robot in Gazebo Sim
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-string", robot_description_cmd,
            "-name", "cr5_dual_system",
            "-allow_renaming", "true",
            "-z", "0.0",
        ],
        output="screen",
    )

    # 7. Spawners for ros2_control
    spawner_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        output="screen",
    )

    spawner_arm1 = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm1_controller", "-c", "/controller_manager"],
        output="screen",
    )

    spawner_arm2 = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm2_controller", "-c", "/controller_manager"],
        output="screen",
    )

    return LaunchDescription([
        set_env_gz,
        set_env_classic,
        gazebo,
        clock_bridge,
        rsp_node,
        spawn_entity,
        spawner_jsb,
        spawner_arm1,
        spawner_arm2,
    ])
