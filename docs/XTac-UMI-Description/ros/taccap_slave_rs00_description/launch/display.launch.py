"""Show the TacCap G1 (RS00) slave in RViz with an interactive joint slider.

    ros2 launch taccap_slave_rs00_description display.launch.py side:=left [with_mount:=true]

The checked-in plain URDFs keep relative mesh paths, so this launch expands the
Xacro entry point instead: its mesh_root defaults to package://taccap_slave_rs00_description.
"""

import os
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def one_visual_per_link(urdf):
    """Move every visual after a link's first onto its own fixed child link.

    RViz2's RobotModel colours all visuals of a link with the first visual's
    material, so the per-material mesh parts would show in a single colour.
    Only this display copy is changed; the shipped models are not.
    """
    root = ET.fromstring(urdf)
    for link in list(root.findall("link")):
        for index, visual in enumerate(link.findall("visual")[1:], start=1):
            link.remove(visual)
            name = f"{link.get('name')}__visual{index}"
            ET.SubElement(root, "link", name=name).append(visual)
            joint = ET.SubElement(root, "joint", name=f"{name}_joint", type="fixed")
            ET.SubElement(joint, "parent", link=link.get("name"))
            ET.SubElement(joint, "child", link=name)
    return ET.tostring(root, encoding="unicode")


def launch_setup(context):
    share = get_package_share_directory("taccap_slave_rs00_description")
    xacro_file = os.path.join(share, "urdf", "taccap_g1_slave_rs00.urdf.xacro")

    side = LaunchConfiguration("side").perform(context)
    with_mount = LaunchConfiguration("with_mount").perform(context)
    prefix = LaunchConfiguration("prefix").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time")

    mappings = {"side": side, "with_mount": with_mount}
    if prefix:
        mappings["prefix"] = prefix
    robot_description = one_visual_per_link(
        xacro.process_file(xacro_file, mappings=mappings).toxml()
    )

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {"use_sim_time": use_sim_time, "robot_description": robot_description}
            ],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", os.path.join(share, "rviz", "taccap_g1_slave_rs00.rviz")],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "side",
                choices=["left", "right"],
                description="Which slave: the left- and right-arm RS00 slaves are distinct models",
            ),
            DeclareLaunchArgument(
                "with_mount",
                default_value="false",
                choices=["true", "false"],
                description="Load the Asm_link mounting-adapter variant",
            ),
            DeclareLaunchArgument(
                "prefix",
                default_value="",
                description="Prefix applied to links, joints and materials",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=launch_setup),
        ]
    )
