import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dobot_urdf = get_package_share_directory("dobot_urdf")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    # The parent directory of pkg_dobot_urdf points to the 'share' directory:
    # <workspace>/install/dobot_urdf/share
    # This allows Gazebo to resolve 'model://dobot_urdf/meshes/...'
    gazebo_model_path = os.path.dirname(pkg_dobot_urdf)

    # 1. Export Model & Resource Paths for both modern GZ Sim and Gazebo Classic
    current_gz_resource_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    current_ign_resource_path = os.environ.get("IGN_GAZEBO_RESOURCE_PATH", "")
    current_gazebo_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    current_gazebo_resource_path = os.environ.get("GAZEBO_RESOURCE_PATH", "")

    new_gz_resource = (
        f"{gazebo_model_path}:{current_gz_resource_path}"
        if current_gz_resource_path
        else gazebo_model_path
    )
    new_ign_resource = (
        f"{gazebo_model_path}:{current_ign_resource_path}"
        if current_ign_resource_path
        else gazebo_model_path
    )
    new_model_path = (
        f"{gazebo_model_path}:{current_gazebo_model_path}"
        if current_gazebo_model_path
        else gazebo_model_path
    )
    new_resource_path = (
        f"{gazebo_model_path}:{current_gazebo_resource_path}"
        if current_gazebo_resource_path
        else gazebo_model_path
    )

    set_env_gz_resource = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH", value=new_gz_resource
    )
    set_env_ign_resource = SetEnvironmentVariable(
        name="IGN_GAZEBO_RESOURCE_PATH", value=new_ign_resource
    )
    set_env_gazebo_model = SetEnvironmentVariable(
        name="GAZEBO_MODEL_PATH", value=new_model_path
    )
    set_env_gazebo_resource = SetEnvironmentVariable(
        name="GAZEBO_RESOURCE_PATH", value=new_resource_path
    )

    # 2. Process Xacro with sim_gazebo:=true and dual_arm:=true
    xacro_file = os.path.join(pkg_dobot_urdf, "urdf", "cr5_dual.urdf.xacro")
    robot_description_content = Command([
        "xacro ", xacro_file, " sim_gazebo:=true dual_arm:=true"
    ])
    robot_description = {"robot_description": robot_description_content}

    # 3. Start Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    # 4. Clock Bridge (/clock from Gazebo -> ROS 2)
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
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # 6. Spawn Robot Entity in Gazebo
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-string", robot_description_content,
            "-name", "cr5_dual_system",
            "-allow_renaming", "true",
            "-z", "0.0"
        ],
        output="screen",
    )

    # 7. Controller Spawners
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
        # Environment variables must precede Gazebo launch execution
        set_env_gz_resource,
        set_env_ign_resource,
        set_env_gazebo_model,
        set_env_gazebo_resource,
        gazebo,
        clock_bridge,
        rsp_node,
        spawn_entity,
        spawner_jsb,
        spawner_arm1,
        spawner_arm2,
    ])
