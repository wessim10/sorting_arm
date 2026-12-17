import os
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Use the same robot description as Gazebo (arm_description, sim_gz:=true)
    urdf_path = os.path.join(
        get_package_share_directory('arm_description'), 'urdf', 'sorting_arm.urdf.xacro')

    moveit_config = (
        MoveItConfigsBuilder('sorting_arm', package_name='arm_moveit_config')
        .robot_description(file_path=urdf_path, mappings={'sim_gz': 'true'})
        .robot_description_semantic(file_path='config/sorting_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(
            default_planning_pipeline='ompl',
            pipelines=['ompl', 'pilz_industrial_motion_planner'])
        .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True)
        .to_moveit_configs()
    )

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
    )

    rviz_config = os.path.join(
        get_package_share_directory('arm_moveit_config'), 'config', 'moveit.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='log',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        additional_env={'QT_QPA_PLATFORM': 'xcb'},
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        move_group,
        rviz,
    ])
