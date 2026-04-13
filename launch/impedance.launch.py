from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controller_name = LaunchConfiguration("controller_name")
    namespace = LaunchConfiguration("namespace")
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "30"],
        output="screen",
    )
    franka_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        arguments=["franka_robot_state_broadcaster", "--controller-manager-timeout", "30"],
        output="screen",
    )
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        arguments=[controller_name, "--controller-manager-timeout", "30"],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip"),
            DeclareLaunchArgument("robot_type", default_value="fr3"),
            DeclareLaunchArgument("arm_prefix", default_value=""),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("load_gripper", default_value="false"),
            DeclareLaunchArgument("use_fake_hardware", default_value="false"),
            DeclareLaunchArgument("fake_sensor_commands", default_value="false"),
            DeclareLaunchArgument("joint_state_rate", default_value="30"),
            DeclareLaunchArgument("controller_name", default_value="cartesian_impedance_controller"),
            DeclareLaunchArgument(
                "controllers_yaml",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("serl_franka_controllers_ros2"),
                        "config",
                        "serl_franka_controllers.yaml",
                    ]
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("franka_bringup"), "launch", "franka.launch.py"]
                    )
                ),
                launch_arguments={
                    "robot_type": LaunchConfiguration("robot_type"),
                    "arm_prefix": LaunchConfiguration("arm_prefix"),
                    "namespace": namespace,
                    "robot_ip": LaunchConfiguration("robot_ip"),
                    "load_gripper": LaunchConfiguration("load_gripper"),
                    "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                    "fake_sensor_commands": LaunchConfiguration("fake_sensor_commands"),
                    "joint_state_rate": LaunchConfiguration("joint_state_rate"),
                    "controllers_yaml": LaunchConfiguration("controllers_yaml"),
                }.items(),
            ),
            joint_state_spawner,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_spawner,
                    on_exit=[franka_state_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=franka_state_spawner,
                    on_exit=[controller_spawner],
                )
            ),
        ]
    )
