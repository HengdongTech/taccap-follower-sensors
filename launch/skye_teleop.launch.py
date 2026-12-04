"""TacCap end effectors on the existing Skye graph; does not launch or move the robot arms."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    driver = Path(get_package_share_directory("taccap_follower_sensors")) / "launch/followers.launch.py"
    args = {"skye_teleop": "true", "control": "false"}
    # Keep launch-time choices for sensors; standalone teleop only needs the MCU.
    defaults = {"wrist": "false", "tactile": "false", "inference": "false",
                "right_wrist_uvc_bytes": "1600", "image_hz": "60", "fast_rect_width": "200"}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(driver)),
                                 launch_arguments={**args, **{k: LaunchConfiguration(k)
                                                             for k in defaults}}.items())
    ])
