from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Robot description: xacro processed with sim_gz:=true (uses gz_ros2_control)
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("arm_description"), "urdf", "sorting_arm.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file, " sim_gz:=true"]),
        value_type=str,
    )

    # Gazebo Harmonic with the sorting world (table, boxes, balls, overhead camera)
    world_file = PathJoinSubstitution(
        [FindPackageShare("arm_gazebo"), "worlds", "sorting_world.sdf"]
    )
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={"gz_args": ["-r ", world_file]}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    # Spawn the robot from the /robot_description topic, standing on the table.
    # The table top is at z = 0.40 m (see worlds/sorting_world.sdf).
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "sorting_arm",
            "-world", "sorting_world",
            "-z", "0.40",
        ],
        output="screen",
    )

    # Bridge Gazebo -> ROS 2: simulation clock and the overhead camera image
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        ],
        output="screen",
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
            parameters=[{"use_sim_time": True}],
            output="screen",
        )

    joint_state_broadcaster = spawner("joint_state_broadcaster")
    arm_controller = spawner("arm_controller")
    gripper_controller = spawner("gripper_controller")

    # Start order: spawn robot -> joint_state_broadcaster -> arm + gripper controllers
    after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[joint_state_broadcaster])
    )
    after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[arm_controller, gripper_controller],
        )
    )

    return LaunchDescription(
        [
            gz_sim,
            gz_bridge,
            robot_state_publisher,
            spawn_robot,
            after_spawn,
            after_jsb,
        ]
    )