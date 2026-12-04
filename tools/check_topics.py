#!/usr/bin/python3
"""Verify ROS delivery from a separate process, without opening any hardware."""

import argparse
from collections import Counter
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=["left", "right", "both"], default="both")
    parser.add_argument("--timeout", type=float, default=60)
    parser.add_argument("--frames", type=int, default=2)
    parser.add_argument("--no-wrist", action="store_true")
    parser.add_argument("--no-tactile", action="store_true")
    parser.add_argument("--omit-right-wrist", action="store_true")
    parser.add_argument("--inference", action="store_true")
    parser.add_argument("--fast-rect-width", type=int, default=0,
                        help="also check actual DDS image geometry for the RS00 fast profile")
    opt = parser.parse_args()
    if opt.frames < 1 or opt.timeout <= 0:
        parser.error("--frames and --timeout must be positive")
    sides = ["left", "right"] if opt.side == "both" else [opt.side]
    required = set()
    for side in sides:
        topics = ["info", "imu/data_raw", "imu/mag", "imu/temperature", "motor/joint_state",
                  "motor/opening", "motor/temperature", "motor/status"]
        if not opt.no_wrist and (side != "right" or opt.no_tactile or not opt.omit_right_wrist):
            topics += ["wrist/image_raw"]
        if not opt.no_tactile:
            for finger in ["left", "right"]:
                kinds = ["image_raw", "image_rect", "image_difference"]
                if opt.inference:
                    kinds += ["depth", "flow", "force_field", "wrench"]
                topics += [f"tactile_{finger}/{kind}" for kind in kinds]
        required.update(f"/taccap/{side}/{t}" for t in topics)

    rclpy.init()
    node = Node("taccap_delivery_check")
    subscriptions, bad, counts = {}, {}, Counter()

    def observe(topic, msg):
        error = None
        if hasattr(msg, "encoding"):
            stride = {"bgr8": 3, "32FC1": 4, "32FC3": 12}.get(msg.encoding)
            if not (msg.width and msg.height and stride and msg.step == msg.width * stride
                    and len(msg.data) == msg.step * msg.height and msg.header.frame_id):
                error = "invalid image layout"
            if opt.fast_rect_width and "/tactile_" in topic:
                w = opt.fast_rect_width
                leaf = topic.rsplit("/", 1)[-1]
                expected = {"image_raw": (640, 480), "force_field": (20, 35)}.get(
                    leaf, (w, 7 * w // 4))
                if (msg.width, msg.height) != expected:
                    error = f"expected {expected}, received {(msg.width, msg.height)}"
        elif topic.endswith("/wrench"):
            if not all(math.isfinite(getattr(v, axis)) for v in (msg.wrench.force, msg.wrench.torque)
                       for axis in ("x", "y", "z")):
                error = "nonfinite tactile wrench"
        elif topic.endswith("/opening") and not 0 <= msg.data <= 1:
            error = "opening outside [0,1]"
        elif topic.endswith("/joint_state") and not (
            len(msg.position) == len(msg.velocity) == len(msg.effort) == 1
            and all(math.isfinite(v[0]) for v in (msg.position, msg.velocity, msg.effort))
        ):
            error = "invalid shaft state"
        if hasattr(msg, "header") and msg.header.stamp.sec <= 0:
            error = "missing timestamp"
        if error:
            bad[topic] = error
        counts[topic] += 1

    try:
        start = time.monotonic()
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        next_scan = start
        while time.monotonic() < start + opt.timeout:
            if time.monotonic() >= next_scan and len(subscriptions) < len(required):
                for topic, types in node.get_topic_names_and_types():
                    if topic in required and topic not in subscriptions and len(types) == 1:
                        subscriptions[topic] = node.create_subscription(
                            get_message(types[0]), topic, lambda m, t=topic: observe(t, m),
                            transient if topic.endswith("/info") else qos_profile_sensor_data)
                next_scan = time.monotonic() + 0.25
            rclpy.spin_once(node, timeout_sec=0.1)
            if bad or all(counts[t] >= (1 if t.endswith("/info") else opt.frames)
                          for t in required):
                break
        for topic in sorted(required):
            print(f"{counts[topic]:6d}  {topic}" + (f"  {bad[topic]}" if topic in bad else ""))
        passed = not bad and all(counts[t] >= (1 if t.endswith("/info") else opt.frames)
                                 for t in required)
        print(f"{'PASS' if passed else 'FAIL'}: {len(required)} topics, "
              f"{time.monotonic() - start:.1f} s")
        return 0 if passed else 1
    except ExternalShutdownException:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
