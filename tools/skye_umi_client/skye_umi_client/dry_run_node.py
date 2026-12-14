"""Dry run of the UMI policy client for Skye. It reads, asks, checks and prints.

It has no publishers and no service clients, so it cannot move the robot.

    ros2 run skye_umi_client dry_run --ros-args -p convention:=mirrored-v1
    ros2 run skye_umi_client dry_run --ros-args -p convention:=mirrored-v1 \
        -p policy_host:=6.6.7.134 -p prompt:="..."

Once a second it prints the 20-D state the policy would get (both TCPs in
the configured UMI session, both gripper openings). With policy_host set it also sends that
state and the two wrist images to the server and reports on the returned chunk
of absolute TCP targets: how far each step moves, whether inverse kinematics
reaches every target, and whether the chunk would be sent or refused.

convention must be the tcp_frame_convention of the data the checkpoint was
trained on.
"""

import pathlib
import sys
import time

from cv_bridge import CvBridge
from marvin_msgs.msg import Jointfeedback
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64

from skye_umi_client import retarget as rt
from skye_umi_client.kinematics import Skye

# The client library and the vendored websockets and msgpack that
# openpi_client_gento.py already uses; the system Python has neither.
_OPENPI = pathlib.Path("/home/nvidia/Projects/openpi_tj_data_collector")
sys.path[:0] = [str(_OPENPI / "vla_client" / ".pydeps"), str(_OPENPI / "packages" / "openpi-client" / "src")]
from openpi_client import image_tools  # noqa: E402
from openpi_client import websocket_client_policy  # noqa: E402

STALE = 0.5  # seconds
LIFT_TOLERANCE = 0.005  # metres; check feedback, never override the measured FK input


class DryRun(Node):
    def __init__(self):
        super().__init__("skye_umi_dry_run")
        self.convention = self.declare_parameter("convention", "").value
        rt.flange_T_tcp("left", self.convention)  # raises on a missing or unknown convention
        host = self.declare_parameter("policy_host", "").value
        port = self.declare_parameter("policy_port", 8000).value
        self.prompt = self.declare_parameter("prompt", "").value
        # Per 1/30 s step, at the TCP. The fastest 1% of steps in the hello recording are 22 mm and 5 degrees.
        self.max_step = self.declare_parameter("max_step_m", 0.03).value
        self.max_turn = np.radians(self.declare_parameter("max_step_deg", 8.0).value)

        self.skye = Skye()
        self.lift = self.declare_parameter("fixed_lift_m", float(self.skye.home[0])).value
        self.skye.fixed_lift_start(self.lift)  # validate against MJCF limits
        placement = self.declare_parameter("umi_to_base", [0.0] * 4).value
        if len(placement) != 4:
            raise ValueError("umi_to_base must be [x_m, y_m, z_m, yaw_deg]")
        self.base_T_umi = rt.base_T_umi(placement[:3], placement[3])
        self.umi_T_base = np.linalg.inv(self.base_T_umi)
        if not any(placement):
            self.get_logger().warn("identity umi_to_base: sending base_link coordinates without UMI alignment")
        self.get_logger().info(f"fixed lift {self.lift:.3f} m; umi_to_base {list(placement)}")
        self.bridge = CvBridge()
        self.latest = {}
        self.inputs = ["joints", "left opening", "right opening"]
        self.listen(Jointfeedback, "/tj/info/joint_feedback", "joints")
        for side in rt.SIDES:
            self.listen(Float64, f"/taccap/{side}/motor/opening", f"{side} opening")
        self.policy = None
        if host:
            for side in rt.SIDES:
                self.listen(Image, f"/taccap/{side}/wrist/image_raw", f"{side} wrist")
                self.inputs.append(f"{side} wrist")
            self.get_logger().info(f"waiting for the policy server at {host}:{port}")
            self.policy = websocket_client_policy.WebsocketClientPolicy(host, port)
            self.get_logger().info(f"connected, server metadata: {self.policy.get_server_metadata()}")
        self.create_timer(1.0, self.tick)

    def listen(self, msg_type, topic, name):
        def store(msg):
            self.latest[name] = (time.monotonic(), msg)

        self.create_subscription(msg_type, topic, store, qos_profile_sensor_data)

    def tick(self):
        now = time.monotonic()
        missing = [n for n in self.inputs if n not in self.latest or now - self.latest[n][0] > STALE]
        if missing:
            self.get_logger().warn(f"no fresh data from: {', '.join(missing)}", throttle_duration_sec=5.0)
            return
        msg = {name: self.latest[name][1] for name in self.inputs}

        q = Skye.q_from_feedback(msg["joints"])
        if not np.isfinite(q[0]) or abs(q[0] - self.lift) > LIFT_TOLERANCE:
            self.get_logger().warn(
                f"lift {q[0]:.4f} m outside fixed {self.lift:.4f} ± {LIFT_TOLERANCE} m; skipping inference",
                throttle_duration_sec=5.0,
            )
            return
        opening = {side: msg[f"{side} opening"].data for side in rt.SIDES}
        state = rt.state_from_flanges(self.skye.flanges(q), opening, self.convention)
        if not np.isfinite(state).all():
            self.get_logger().warn("non-finite TCP state; skipping inference")
            return
        policy_state = rt.transform_tcp(state, self.umi_T_base)
        self.get_logger().info(
            "TCP base_link -> UMI: "
            + "  ".join(
                f"{side} {fmt(state[rt.TCP[side]][:3])} -> {fmt(policy_state[rt.TCP[side]][:3])} "
                f"opening {opening[side]:.2f}" for side in rt.SIDES
            )
        )
        if self.policy is None:
            return

        observation = {
            "state": policy_state.astype(np.float32),
            "images": {f"{side}_wrist": self.image(msg[f"{side} wrist"]) for side in rt.SIDES},
            "prompt": self.prompt,
        }
        start = time.monotonic()
        actions = np.asarray(self.policy.infer(observation)["actions"])
        self.get_logger().info(
            f"chunk {actions.shape} in {1000 * (time.monotonic() - start):.0f} ms\n" + self.report(q, state, actions)
        )

    def image(self, msg):
        """sensor_msgs/Image -> 3x224x224 uint8 RGB, as the XTac-UMI example client sends it."""
        rgb = self.bridge.imgmsg_to_cv2(msg, "rgb8")
        return image_tools.resize_with_pad(rgb[None], 224, 224)[0].transpose(2, 0, 1)

    def report(self, q, state, actions):
        # Server already decoded the chunk to absolute targets in the input state's frame.
        if actions.ndim != 2:
            return "  would REFUSE: expected a chunk of absolute UMI targets"
        try:
            actions = rt.transform_tcp(actions, self.base_T_umi)
        except ValueError as err:
            return f"  would REFUSE: {err}"
        lines, problems = [], []
        poses = np.vstack([state, actions])
        for side in rt.SIDES:
            tcp = [rt.pose9_to_T(p) for p in poses[:, rt.TCP[side]]]
            steps = np.array([rt.step_size(a, b) for a, b in zip(tcp[:-1], tcp[1:])])
            grip = actions[:, rt.GRIPPER[side]]
            lines.append(
                f"  {side}: first step {1000 * steps[0, 0]:.1f} mm {np.degrees(steps[0, 1]):.1f} deg, "
                f"largest step {1000 * steps[:, 0].max():.1f} mm {np.degrees(steps[:, 1].max()):.1f} deg, "
                f"ends at TCP {fmt(actions[-1, rt.TCP[side]][:3])}, opening {grip.min():.2f} to {grip.max():.2f}"
            )
            if steps[:, 0].max() > self.max_step or steps[:, 1].max() > self.max_turn:
                problems.append(f"{side} step above {1000 * self.max_step:.0f} mm or {np.degrees(self.max_turn):.0f} deg")

        missed, worst, waist = 0, 0.0, [q[:3]]
        for action in actions:
            q, _opening, errors = self.skye.solve_tcp(q, action, self.convention)
            missed += not Skye.reached(errors)
            worst = max(worst, *(position for position, _ in errors.values()))
            waist.append(q[:3])
        travel = np.ptp(waist, axis=0)
        lines.append(f"  TCP inverse kinematics: {len(actions) - missed} of {len(actions)} targets reached")
        lines.append(
            f"  whole-body IK moved lift {1000 * travel[0]:.0f} mm, "
            f"waist pitch {np.degrees(travel[1]):.1f} deg, waist yaw {np.degrees(travel[2]):.1f} deg"
        )
        if missed:
            problems.append(f"{missed} targets not reached, worst position error {1000 * worst:.0f} mm")
        lines.append("  would REFUSE: " + "; ".join(problems) if problems else "  would send")
        return "\n".join(lines)


def fmt(xyz):
    return "(" + ", ".join(f"{v:.3f}" for v in xyz) + ")"


def main():
    rclpy.init()
    node = DryRun()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
