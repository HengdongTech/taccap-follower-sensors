"""Preview Gento Skye v1 and both RS00 followers in RViz, without hardware."""

from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

URDF = Path(__file__).with_name("Gento_Skye_v1_rs00.urdf")


def display_model():
    """Keep per-mesh colours in RViz2 as in Xense's display.launch.py."""
    root = ET.parse(URDF).getroot()
    for link in root.findall("link"):
        for i, visual in enumerate(link.findall("visual")[1:], 1):
            link.remove(visual)
            name = f"{link.attrib['name']}__visual{i}"
            ET.SubElement(root, "link", name=name).append(visual)
            joint = ET.SubElement(root, "joint", name=name + "_joint", type="fixed")
            ET.SubElement(joint, "parent", link=link.attrib["name"])
            ET.SubElement(joint, "child", link=name)
    return ET.tostring(root, encoding="unicode")


def preview_pose():
    # Skye v1 home, with partially open CAD finger hinges (not motor angles).
    zeros = {"waist_joint_1": 0.66}
    for arm, sign in (("L", 1), ("R", -1)):
        angles = (1.57 * sign, -1.13, -1.18 * sign, -1.57, -0.423 * sign, -0.147, 0.298 * sign)
        zeros.update({f"Joint{i}_{arm}": q for i, q in enumerate(angles, 1)})
    for side in ("left", "right"):
        zeros[f"{side}_taccap_right_finger_joint"] = 0.31
    return zeros


def generate_launch_description():
    robot_description = ParameterValue(display_model(), value_type=str)
    rviz_config = str(URDF.with_suffix(".rviz"))
    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                parameters=[{"zeros": preview_pose()}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
            ),
        ]
    )
