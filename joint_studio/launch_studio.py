"""ROS 2 launch file for standalone Minione Joint Studio (sim or real)."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    studio_dir = Path(__file__).resolve().parent
    repo_root = studio_dir.parent
    urdf_path = repo_root / "assets" / "robot" / "Minione" / "urdf" / "Minione_21dof.urdf"
    urdf_text = urdf_path.read_text(encoding="utf-8").replace(
        'filename="../meshes/', 'filename="package://minione_sdk/meshes/'
    )
    rviz_cfg = studio_dir / "joint_studio.rviz"

    mode = LaunchConfiguration("mode")
    config = LaunchConfiguration("config")
    rviz = LaunchConfiguration("rviz")
    max_vel = LaunchConfiguration("max_vel")
    kp = LaunchConfiguration("kp")
    kd = LaunchConfiguration("kd")
    max_effort = LaunchConfiguration("max_effort")
    port = LaunchConfiguration("port")
    real_hw = LaunchConfiguration("real_hw")

    studio_cmd = [
        sys.executable,
        str(studio_dir / "joint_studio_node.py"),
        "--mode", mode,
        "--urdf", str(urdf_path),
        "--config", config,
        "--max-vel", max_vel,
        "--kp", kp,
        "--kd", kd,
        "--port", port,
    ]
    # max_effort is passed via env/arg only when non-empty; handled in run.sh or default URDF cap.
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="sim"),
            DeclareLaunchArgument("real_hw", default_value="false"),
            DeclareLaunchArgument("config", default_value=str(repo_root / "minione_sdk" / "config" / "minione.yaml")),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("max_vel", default_value="0.25"),
            DeclareLaunchArgument("kp", default_value="15.0"),
            DeclareLaunchArgument("kd", default_value="1.0"),
            DeclareLaunchArgument("max_effort", default_value="10.0"),
            DeclareLaunchArgument("port", default_value="8765"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": ParameterValue(urdf_text, value_type=str)}],
                output="screen",
            ),
            Node(
                package="minione_sdk",
                executable="minione_node",
                condition=IfCondition(real_hw),
                parameters=[
                    {
                        "config": config,
                        "allow_effort": True,
                    }
                ],
                on_exit=Shutdown(reason="minione_node exited"),
                output="screen",
            ),
            ExecuteProcess(
                cmd=studio_cmd + ["--max-effort", max_effort],
                output="screen",
                on_exit=Shutdown(reason="joint_studio_node exited"),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(rviz_cfg)],
                condition=IfCondition(rviz),
                on_exit=Shutdown(reason="RViz closed"),
                output="screen",
            ),
        ]
    )
