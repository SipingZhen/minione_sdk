from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition, LaunchConfigurationNotEquals, UnlessCondition
from launch.substitutions import AllSubstitution, AnySubstitution, IfElseSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("minione_sdk"))
    urdf = (share / "urdf" / "Minione_21dof.urdf").read_text(encoding="utf-8")
    urdf = urdf.replace('filename="../meshes/', 'filename="package://minione_sdk/meshes/')
    hardware = LaunchConfiguration("hardware")
    gazebo = LaunchConfiguration("gazebo")
    sim_time = ParameterValue(gazebo, value_type=bool)
    imu_tf = LaunchConfiguration("imu_tf")
    return LaunchDescription(
        [
            DeclareLaunchArgument("hardware", default_value="false"),
            DeclareLaunchArgument("gazebo", default_value="false"),
            DeclareLaunchArgument("allow_effort", default_value="false"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("close_with_rviz", default_value="false"),
            DeclareLaunchArgument("config", default_value=str(share / "config" / "minione.yaml")),
            DeclareLaunchArgument("policy_model", default_value=""),
            DeclareLaunchArgument("policy_config", default_value=""),
            DeclareLaunchArgument("imu_topic", default_value="/imu/data"),
            DeclareLaunchArgument("imu_frame", default_value="waist_yaw_link"),
            DeclareLaunchArgument("imu_tf", default_value="false"),
            DeclareLaunchArgument("imu_port", default_value=""),
            DeclareLaunchArgument("imu_baud", default_value="460800"),
            DeclareLaunchArgument("imu_mount", default_value="0,0,0"),
            DeclareLaunchArgument("cmd_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("joystick_device", default_value=""),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": ParameterValue(urdf, value_type=str),
                             "use_sim_time": sim_time, "ignore_timestamp": sim_time}],
                output="screen",
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                condition=UnlessCondition(AnySubstitution(hardware, gazebo)),
                output="screen",
            ),
            Node(
                package="minione_sdk",
                executable="yesense_imu_node",
                condition=LaunchConfigurationNotEquals("imu_port", ""),
                parameters=[
                    {
                        "port": ParameterValue(LaunchConfiguration("imu_port"), value_type=str),
                        "frame_id": ParameterValue(LaunchConfiguration("imu_frame"), value_type=str),
                        "baudrate": ParameterValue(LaunchConfiguration("imu_baud"), value_type=int),
                        "mount_rpy_deg": ParameterValue(LaunchConfiguration("imu_mount"), value_type=str),
                    }
                ],
                remappings=[("imu/data", LaunchConfiguration("imu_topic"))],
                on_exit=Shutdown(reason="Minione IMU driver exited"),
                output="screen",
            ),
            Node(
                package="minione_sdk",
                executable="imu_orientation_tf",
                condition=IfCondition(imu_tf),
                parameters=[{"imu_frame": ParameterValue(LaunchConfiguration("imu_frame"), value_type=str)}],
                remappings=[("imu/data", LaunchConfiguration("imu_topic"))],
                on_exit=Shutdown(reason="IMU visualization exited"),
                output="screen",
            ),
            Node(
                package="minione_sdk",
                executable="minione_node",
                condition=IfCondition(AllSubstitution(hardware, NotSubstitution(gazebo))),
                additional_env={"MINIONE_ACTIVE_IMU_PORT": LaunchConfiguration("imu_port")},
                parameters=[
                    {
                        "config": LaunchConfiguration("config"),
                        "allow_effort": ParameterValue(LaunchConfiguration("allow_effort"), value_type=bool),
                        "policy_model": ParameterValue(LaunchConfiguration("policy_model"), value_type=str),
                        "policy_config": ParameterValue(LaunchConfiguration("policy_config"), value_type=str),
                        "imu_topic": ParameterValue(LaunchConfiguration("imu_topic"), value_type=str),
                        "imu_frame": ParameterValue(LaunchConfiguration("imu_frame"), value_type=str),
                        "cmd_topic": ParameterValue(LaunchConfiguration("cmd_topic"), value_type=str),
                        "joystick_device": ParameterValue(LaunchConfiguration("joystick_device"), value_type=str),
                    }
                ],
                on_exit=Shutdown(reason="Minione hardware node exited"),
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                parameters=[{"use_sim_time": sim_time}],
                arguments=["-d", str(share / "rviz" / "minione.rviz"),
                           "-f", IfElseSubstitution(AnySubstitution(imu_tf, gazebo), "world", "base_link")],
                on_exit=Shutdown(reason="RViz closed", condition=IfCondition(LaunchConfiguration("close_with_rviz"))),
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
        ]
    )
