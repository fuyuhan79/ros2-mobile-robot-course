"""三模式互斥，候选路径/速度/转向均来自原版。"""

import os
import pathlib

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def select(context):
    mode = LaunchConfiguration("mode").perform(context)
    modes = {
        "original": ["ros2", "run", "trackroad", "trackroad"],
        "guarded": ["python3", "-m", "trackroad.timeout_guard"],
        "guarded_confidence": ["python3", "-m", "trackroad.confidence_guard"],
    }
    if mode not in modes:
        raise ValueError("未知控制模式")
    root = pathlib.Path(__file__).resolve().parents[1]
    return [
        ExecuteProcess(
            cmd=modes[mode] + ["--ros-args", "-r", "/camera:=/camera_control"],
            additional_env={
                "PYTHONPATH": str(root / "src/trackroad")
                + os.pathsep
                + os.environ.get("PYTHONPATH", "")
            },
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="guarded_confidence"),
            OpaqueFunction(function=select),
        ]
    )
