"""Opt-in bench check: real Apex VR reader + private loopback hand packets + real grippers.

Start skye_teleop.launch.py ONLY on localhost domain 86 first (see field guide).
No robot controller, IK, base or physical headset is part of this test.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64, Int32


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--move", action="store_true", required=True)
    parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "86" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Bench only: requires isolated domain 86 and ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    n = rclpy.create_node("skye_vr_delivery_test")
    enabled, opening, feedback, trigger, gates = {}, {}, {}, {}, {}
    for side, suffix in (("left", "L"), ("right", "R")):
        def watch(msgtype, topic, target, extract, s=side):
            n.create_subscription(msgtype, topic, lambda m: target.update({s: extract(m)}), qos_profile_sensor_data)
        watch(DiagnosticArray, f"/taccap/{side}/motor/status", enabled,
              lambda m: next(v.value == "1" for v in m.status[0].values if v.key == "enabled"))
        watch(Float64, f"/taccap/{side}/motor/opening", opening, lambda m: m.data)
        watch(Float32MultiArray, f"/tj/info/gripper_feedback_{suffix}", feedback, lambda m: m.data[0])
        watch(Float32, f"/tj/control/gripperValue{suffix}", trigger, lambda m: m.data)
        watch(Bool, f"/tj/control/enable{suffix}", gates, lambda m: m.data)
    mux = n.create_publisher(Int32, "/tj/info/ik_request_mux/active_source",
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    timer = time.monotonic

    def spin(duration):
        end = timer() + duration
        while timer() < end:
            rclpy.spin_once(n, timeout_sec=0.002)

    def require(ok, why):
        if not ok:
            raise RuntimeError(f"{why}: enabled={enabled}, opening={opening}, trigger={trigger}, gates={gates}")

    reader = None
    try:
        spin(1.2)
        allowed = {("sensor_driver", "/taccap"), ("follower_sensors", "/taccap/left"),
                   ("follower_sensors", "/taccap/right"), (n.get_name(), "/")}
        unexpected = [item for item in n.get_node_names_and_namespaces()
                      if tuple(item) not in allowed and not item[0].startswith("_ros2cli")]
        require(not unexpected, f"unexpected nodes in bench graph: {unexpected}")
        require(len(enabled) == 2 and not any(enabled.values()), "both grippers must start disabled")
        reader_bin = Path(get_package_prefix("marvin_teleop")) / "lib/marvin_teleop/controller_udp"
        args = [str(reader_bin), "--ros-args", "-r", "__ns:=/tj", "-r", "__node:=VR_reader",
                "-p", "enable_tcp:=false", "-p", "teleop_mux_source:=1"]
        for key, port in (("udp_port_left",24860), ("udp_port_right",24861),
                          ("udp_feedback_port_left",24862), ("udp_feedback_port_right",24863),
                          ("udp_port_body",24864), ("discovery_port",24865), ("tcp_port",24866)):
            args += ["-p", f"{key}:={port}"]
        reader = subprocess.Popen(args, start_new_session=True)
        mux.publish(Int32(data=1))
        spin(1.5)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            def hand(s, grip, value):
                payload = dict(px=0.45, py=0.3, pz=1.0, qw=1.0, grip=grip, triggerValue=value)
                udp.sendto(json.dumps(payload).encode(), ("127.0.0.1", 24860 if s == "left" else 24861))
            for s, other in (("left", "right"), ("right", "left")):
                start = opening[s]
                goal = start + 0.09 if start < 0.85 else start - 0.09
                for _ in range(10):
                    hand(s, False, 1-start)
                    spin(0.025)
                try:
                    for dest in (goal, start):
                        matched = 0
                        for _ in range(120):
                            hand(s, True, 1-dest)
                            spin(0.025)
                            require(not enabled[other], "other motor is enabled")
                            ok = (enabled[s] and abs(opening[s]-dest) < 0.012
                                  and abs(feedback[s]-(1-opening[s])) < 0.015)
                            matched = matched+1 if ok else 0
                            if matched >= 3:
                                break
                        require(matched >= 3, "VR trigger did not reach target")
                        print(f"{s}: trigger={trigger[s]:.4f}, actual opening={opening[s]:.4f}, "
                              f"target={dest:.4f}, Apex feedback={feedback[s]:.4f}; {other} disabled", flush=True)
                finally:
                    if s == "left":
                        for _ in range(6):
                            hand(s, False, 1-start)
                            spin(0.025)
                    spin(0.65)
                require(not enabled[s], "release or stream loss did not disable motor")
                print(f"{s}: {'grip release' if s == 'left' else 'stream loss'} disabled", flush=True)
    finally:
        if reader and reader.poll() is None:
            reader.send_signal(signal.SIGINT)
            reader.wait(timeout=10)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
