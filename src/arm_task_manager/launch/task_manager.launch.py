from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Start after the simulation (arm_gazebo sim.launch.py), MoveIt
    # (arm_moveit_config moveit_gz.launch.py) and the ball detector.
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('arm_task_manager'), 'config', 'task_manager.yaml']),
            description='Task manager parameters'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='arm_task_manager',
            executable='task_manager',
            name='task_manager',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
    ])
