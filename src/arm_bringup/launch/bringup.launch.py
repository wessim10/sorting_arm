"""
Start the whole sorting system with one command.

Usage:
  ros2 launch arm_bringup bringup.launch.py
For tests (no windows):
  ros2 launch arm_bringup bringup.launch.py headless:=true use_rviz:=false
With the balls moved to chosen spots before sorting starts:
  ros2 launch arm_bringup bringup.launch.py ball_positions:=ball_red_1:0.30:0.10,...
"""
import os

from ament_index_python.packages import get_package_share_directory
from arm_task_manager.sorting_logic import parse_positions
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    ball_positions = LaunchConfiguration('ball_positions').perform(context)
    positions = parse_positions(ball_positions)

    # 1. Gazebo + robot + controllers
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('arm_gazebo'), 'launch', 'sim.launch.py'])),
        launch_arguments={'headless': headless}.items(),
    )

    # 2. MoveIt (+ RViz if use_rviz is true)
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('arm_moveit_config'), 'launch', 'moveit_gz.launch.py'])),
        launch_arguments={'use_rviz': use_rviz}.items(),
    )

    # Same robot description as moveit_gz.launch.py, for our nodes that use MoveIt
    urdf_path = os.path.join(
        get_package_share_directory('arm_description'), 'urdf', 'sorting_arm.urdf.xacro')
    moveit_config = (
        MoveItConfigsBuilder('sorting_arm', package_name='arm_moveit_config')
        .robot_description(file_path=urdf_path, mappings={'sim_gz': 'true'})
        .robot_description_semantic(file_path='config/sorting_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .to_moveit_configs()
    )
    moveit_params = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        {'use_sim_time': True},
    ]

    # The task manager must know where the balls were placed (test mode only)
    task_params = list(moveit_params)
    if positions:
        task_params.append(
            {'ball_positions': ParameterValue(ball_positions, value_type=str)})

    # 3. Our own nodes
    scene_setup = Node(package='arm_task_manager', executable='scene_setup',
                       parameters=moveit_params, output='screen')
    vision = Node(package='arm_vision', executable='ball_detector',
                  parameters=[{'use_sim_time': True}], output='screen')
    task_manager = Node(package='arm_task_manager', executable='task_manager',
                        parameters=task_params, output='screen')

    # Start in order, with waits (in seconds) so each part is ready for the next.
    actions = [
        sim,
        TimerAction(period=10.0, actions=[moveit]),
        TimerAction(period=20.0, actions=[scene_setup, vision]),
    ]
    if positions:
        # Test mode: move the balls to their random spots (and check they got there),
        # then start the task manager.
        placer = Node(package='arm_bringup', executable='place_balls.py',
                      arguments=[ball_positions], output='screen')
        actions += [
            TimerAction(period=22.0, actions=[placer]),
            RegisterEventHandler(OnProcessExit(target_action=placer,
                                               on_exit=[task_manager])),
        ]
    else:
        actions.append(TimerAction(period=27.0, actions=[task_manager]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'ball_positions', default_value='',
            description='empty = normal spots; else name:x:y,name:x:y,... (arm frame)'),
        OpaqueFunction(function=launch_setup),
    ])
