from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    options = [
        ("side", "both", "left, right or both"),
        ("control", "false", "Expose a gripper command service per side; does not enable motors"),
        ("skye_teleop", "false", "Enable the Apex VR hand input instead of manual control services"),
        ("apex_namespace", os.environ.get("APEX_ROS_NAMESPACE", "tj").strip("/"), "Apex graph namespace"),
        ("wrist", "true", "Publish XC wrist images"),
        ("tactile", "true", "Publish GSPS raw, rectified and difference images"),
        ("right_wrist_with_tactile", "true", "Request the right wrist too (false explicitly omits it)"),
        ("right_wrist_uvc_bytes", "0", "0: SDK V4L2; positive: right XC libuvc isochronous payload in bytes/microframe"),
        ("left_wrist_follows_right", "true", "Use the same capture backend and USB budget for the left XC; false keeps left on SDK/V4L2"),
        ("inference", "false", "Also run GSPS depth, flow and force inference"),
        ("image_hz", "40", "Tactile target (1..60 Hz); wrist native maximum 30 fps"),
        ("fast_rect_width", "0", "0: native; 80..400 in steps of 4: SDK fast profile, "
         "rectified width (height=width*7/4), native Raw unaffected"),
        ("mcu_hz", "50", "Requested motor and IMU rate per gripper (1..100 Hz)"),
        ("examples_dir", str(Path.home() / "Projects/taccap-gripper/python/examples"),
         "Installed TacCap SDK checkout's example helpers"),
        ("python_site", "", "Automatic GSPS venv and optional cu126 ONNX provider; "
                            "override with colon-separated Python 3.10 paths"),
    ]
    types = {"control": bool, "skye_teleop": bool, "wrist": bool, "tactile": bool, "right_wrist_with_tactile": bool,
             "inference": bool, "image_hz": int, "mcu_hz": int, "fast_rect_width": int,
             "right_wrist_uvc_bytes": int, "left_wrist_follows_right": bool}
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=types.get(k, str))
              for k, _, _ in options}
    driver = Node(package="taccap_follower_sensors", executable="publish_sensors",
                  parameters=[params], output="screen")
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v, description=d) for k, v, d in options],
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[
            EmitEvent(event=Shutdown(reason="sensor publisher exited"))
        ])),
        driver,
    ])
