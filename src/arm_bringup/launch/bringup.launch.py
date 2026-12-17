"""
Starts the whole sorting system with one command:
  ros2 launch arm_bringup bringup.launch.py
For tests (no windows):
  ros2 launch arm_bringup bringup.launch.py headless:=true use_rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")

    # 1. Gazebo + robot + controllers
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("arm_gazebo"), "launch", "sim.launch.py"])),
        launch_arguments={"headless": headless}.items(),
    )

    # 2. MoveIt (+ RViz if use_rviz is true)
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("arm_moveit_config"), "launch", "moveit_gz.launch.py"])),
        launch_arguments={"use_rviz": use_rviz}.items(),
    )

    # Same robot description as moveit_gz.launch.py, for our nodes that use MoveIt
    urdf_path = os.path.join(
        get_package_share_directory("arm_description"), "urdf", "sorting_arm.urdf.xacro")
    moveit_config = (
        MoveItConfigsBuilder("sorting_arm", package_name="arm_moveit_config")
        .robot_description(file_path=urdf_path, mappings={"sim_gz": "true"})
        .robot_description_semantic(file_path="config/sorting_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .to_moveit_configs()
    )
    moveit_params = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        {"use_sim_time": True},
    ]

    # 3. Our own nodes
    scene_setup = Node(package="arm_task_manager", executable="scene_setup",
                       parameters=moveit_params, output="screen")
    vision = Node(package="arm_vision", executable="ball_detector",
                  parameters=[{"use_sim_time": True}], output="screen")
    task_manager = Node(package="arm_task_manager", executable="task_manager",
                        parameters=moveit_params, output="screen")

    # Start in order, with waits (in seconds) so each part is ready for the next.
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        sim,
        TimerAction(period=10.0, actions=[moveit]),
        TimerAction(period=20.0, actions=[scene_setup, vision]),
        TimerAction(period=25.0, actions=[task_manager]),
    ])