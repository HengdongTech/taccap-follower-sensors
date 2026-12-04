#!/usr/bin/python3
"""Verify both live ROS services and independent streaming feedback. Never enables a motor."""
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64
from taccap_follower_sensors.srv import GripperCommand


def main():
    rclpy.init()
    node = rclpy.create_node("taccap_control_probe")
    try:
        for side in ("left", "right"):
            base = f"/taccap/{side}"
            opening = []
            sub = node.create_subscription(Float64, base + "/motor/opening",
                                           lambda m: opening.append(m.data), qos_profile_sensor_data)
            client = node.create_client(GripperCommand, base + "/control/command")
            if not client.wait_for_service(timeout_sec=90):
                raise RuntimeError(base + ": service unavailable")

            def send(q):
                future = client.call_async(q)
                rclpy.spin_until_future_complete(node, future, timeout_sec=4)
                if not future.done():
                    raise TimeoutError(base)
                return future.result()

            deadline = time.monotonic() + 5
            while not opening and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            before = send(GripperCommand.Request())  # defaults to status
            assert before.success and before.feedback_valid and before.controller == "none", before
            assert opening and math.isclose(before.actual_opening, opening[-1], abs_tol=0.02), before
            rejected = send(GripperCommand.Request(command="position", opening=2.0))
            assert not rejected.success and "[0,1]" in rejected.message, rejected
            after = send(GripperCommand.Request())
            assert after.success and after.feedback_valid and after.motor_enabled == before.motor_enabled
            print(f"{base}: opening={after.actual_opening:.5f}, topic={opening[-1]:.5f}, "
                  f"enabled={after.motor_enabled}, controller={after.controller}, "
                  f"invalid request rejected: {rejected.message}", flush=True)
            node.destroy_client(client)
            node.destroy_subscription(sub)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
