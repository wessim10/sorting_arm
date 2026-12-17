from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# Balls in worlds/sorting_world.sdf. Each has a DetachableJoint plugin in the URDF.
BALLS = ['ball_red_1', 'ball_red_2', 'ball_green_1', 'ball_green_2']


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
        # headless:=true -> Gazebo with no window (for tests).
    # --headless-rendering keeps the camera working without a screen.
    headless = LaunchConfiguration("headless")
    gz_launch = PythonLaunchDescriptionSource(
        PathJoinSubstitution(
            [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
        )
    )
    gz_sim = IncludeLaunchDescription(
        gz_launch,
        launch_arguments={"gz_args": ["-r ", world_file]}.items(),
        condition=UnlessCondition(headless),
    )
    gz_sim_headless = IncludeLaunchDescription(
        gz_launch,
        launch_arguments={"gz_args": ["-r -s --headless-rendering ", world_file]}.items(),
        condition=IfCondition(headless),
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

    # Bridge: clock and camera image Gazebo -> ROS 2,
    # attach/detach commands for the balls ROS 2 -> Gazebo
    bridge_args = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
    ]
    for ball in BALLS:
        bridge_args.append(f"/sorting_arm/{ball}/attach@std_msgs/msg/Empty]gz.msgs.Empty")
        bridge_args.append(f"/sorting_arm/{ball}/detach@std_msgs/msg/Empty]gz.msgs.Empty")
        bridge_args.append(f"/sorting_arm/{ball}/state@std_msgs/msg/String[gz.msgs.StringMsg")
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=bridge_args,
        output="screen",
    )

    # DetachableJoint starts attached: free every ball once all controllers are up.
    # (Sent right after the spawn, the command arrived too early and was ignored.)
    detach_balls = [
        ExecuteProcess(
            cmd=["gz", "topic", "-t", f"/sorting_arm/{ball}/detach",
                 "-m", "gz.msgs.Empty", "-p", "unused: true"],
            output="screen",
        )
        for ball in BALLS
    ]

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

    after_gripper = RegisterEventHandler(
        OnProcessExit(target_action=gripper_controller, on_exit=detach_balls)
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            gz_sim,
            gz_sim_headless,
            gz_bridge,
            robot_state_publisher,
            spawn_robot,
            after_spawn,
            after_jsb,
            after_gripper,
        ]
    )