#!/usr/bin/python3
"""Probe an already-running two-hand Skye bridge. Read-only unless --move is set."""

import argparse
from functools import partial
import math
import os
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64


SIDES = {"left": "L", "right": "R"}
PERIOD = 1 / 50               # Refresh both control inputs at 50 Hz.
FRESH = 0.35                  # Maximum age of the latest sample, seconds.
STEP, LIMIT = 0.06, 0.08      # Normalized commanded step and measured excursion limit.
STOP_TIMEOUT = 1.0            # Includes transport and hardware disable/readback.
clock = time.monotonic


def control(side, field):
    return f"/tj/control/{field}{SIDES[side]}"


def feedback(side):
    return f"/tj/info/gripper_feedback_{SIDES[side]}"


class Probe:
    def __init__(self, node):
        self.node = node
        self.last = {}
        self.count = {}
        self.pubs = {}
        self.anchor = {}
        self.active = None
        self.graph_due = 0.0
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for side in SIDES:
            base = f"/taccap/{side}/motor"
            for kind, topic, msg, qos in (
                ("feedback", feedback(side), Float32MultiArray, reliable),
                ("opening", base + "/opening", Float64, sensor),
                ("status", base + "/status", DiagnosticArray, sensor),
            ):
                node.create_subscription(msg, topic, partial(self.receive, side, kind), qos)

    def receive(self, side, kind, msg):
        if kind == "feedback":
            data = tuple(msg.data)
            if not (len(data) == 5 and 0 <= data[0] <= 1 and math.isfinite(data[1])
                    and math.isfinite(data[2]) and math.isnan(data[3]) and math.isfinite(data[4])):
                raise RuntimeError(f"{side}: invalid feedback [closure, velocity, torque, NaN, °C]: {data}")
        elif kind == "opening":
            data = msg.data
            if not 0 <= data <= 1:
                raise RuntimeError(f"{side}: invalid native opening {data}")
        else:
            stamp = msg.header.stamp
            age = (self.node.get_clock().now().nanoseconds -
                   (stamp.sec * 10**9 + stamp.nanosec)) / 1e9
            if not -0.05 <= age <= FRESH:
                raise RuntimeError(f"{side}: native status stamp age {age:.3f}s")
            matching = [d for d in msg.status if d.name == f"/taccap/{side}/motor/status"]
            if len(matching) != 1:
                raise RuntimeError(f"{side}: expected one native motor diagnostic, got {len(matching)}")
            diag = matching[0]
            bits = {kv.key: kv.value.lower() for kv in diag.values}
            if diag.level != DiagnosticStatus.OK or bits.get("enabled") not in ("0", "1", "false", "true"):
                raise RuntimeError(f"{side}: unhealthy/malformed motor/status: {diag.message} {bits}")
            data = bits["enabled"] in ("1", "true")
            if self.anchor and side != self.active and data:
                raise RuntimeError(f"{side}: non-commanded motor is enabled")
        key = (side, kind)
        self.last[key] = (clock(), data)
        self.count[key] = self.count.get(key, 0) + 1

    def get(self, side, kind):
        return self.last[side, kind][1]

    def graph(self, moving):
        services = dict(self.node.get_service_names_and_types())
        for side in SIDES:
            if f"/taccap/{side}/control/command" in services:
                raise RuntimeError(f"{side}: raw command service is exposed in teleop mode")
            if not moving:
                continue
            # Command inputs must lead only to the same native node that reports
            # this hand's motor state, not an Apex arm or another gripper driver.
            def owners(infos):
                return [(i.node_namespace, i.node_name) for i in infos]

            expected = owners(self.node.get_publishers_info_by_topic(f"/taccap/{side}/motor/status"))
            if len(expected) != 1 or owners(self.node.get_publishers_info_by_topic(feedback(side))) != expected:
                raise RuntimeError(f"{side}: feedback needs one identifiable native publisher")
            for field in ("gripperValue", "enable"):
                topic = control(side, field)
                subs = owners(self.node.get_subscriptions_info_by_topic(topic))
                pubs = owners(self.node.get_publishers_info_by_topic(topic))
                own = [(self.node.get_namespace(), self.node.get_name())] if topic in self.pubs else []
                if subs != expected or pubs != own:
                    raise RuntimeError(f"{topic}: not isolated (subscribers={subs}, publishers={pubs})")

    def guard(self):
        now = clock()
        for side in SIDES:
            for kind in ("feedback", "status", "opening"):
                if now - self.last[side, kind][0] > FRESH:
                    raise RuntimeError(f"{side}: stale {kind}")
            closure = self.get(side, "feedback")[0]
            native = 1 - self.get(side, "opening")
            if side in self.anchor:
                if max(abs(x - self.anchor[side]) for x in (closure, native)) > LIMIT:
                    raise RuntimeError(f"{side}: exceeded {LIMIT} travel from {self.anchor[side]:.4f}")
                if side != self.active and self.get(side, "status"):
                    raise RuntimeError(f"{side}: non-commanded motor is enabled")
        if now >= self.graph_due:
            self.graph(bool(self.pubs))
            self.graph_due = now + 0.4

    def phase(self, label, seconds, send=None, done=None):
        start = next_tick = clock()
        ticks = 0
        while rclpy.ok():
            self.guard()
            now = clock()
            if done and done():
                break
            if now >= start + seconds:
                if done:
                    raise RuntimeError(f"{label}: condition not observed within {seconds}s")
                break
            if send and now >= next_tick:
                send()
                ticks += 1
                # Never replay a burst of missed deadlines.
                next_tick = max(next_tick + PERIOD, now + PERIOD / 2)
            wake = min(start + seconds, next_tick if send else now + PERIOD)
            rclpy.spin_once(self.node, timeout_sec=max(0.0, wake - clock()))
        if not rclpy.ok():
            raise RuntimeError(f"{label}: ROS context stopped")
        elapsed = clock() - start
        if send and elapsed >= 0.2 and ticks / elapsed < 30:
            raise RuntimeError(f"{label}: stream averaged only {ticks / elapsed:.1f} Hz")
        return elapsed

    def discover(self, timeout, move):
        deadline = clock() + timeout
        reason = "waiting for fresh feedback, status and opening on both hands"
        while rclpy.ok() and clock() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if len(self.count) == 6 and min(self.count.values()) >= 3:
                try:
                    self.graph(move)
                    self.guard()
                except RuntimeError as err:
                    reason = str(err)
                else:
                    return
        raise RuntimeError(f"discovery timed out: {reason}; sample counts: {self.count}")

    def observe(self):
        before = self.count.copy()
        elapsed = self.phase("observe", 1.0)
        for side in SIDES:
            # Do not infer motion direction from velocity/torque at rest. Here
            # we check the absolute convention against the calibrated encoder.
            closure, vel, torque, _, temp = self.get(side, "feedback")
            opening = self.get(side, "opening")
            if abs(closure - (1 - opening)) > 0.025:
                raise RuntimeError(f"{side}: closure={closure:.4f} but native opening={opening:.4f}")
            hz = (self.count[side, "feedback"] - before[side, "feedback"]) / elapsed
            print(f"{side}: feedback {hz:.1f} Hz, closure={closure:.4f}, native opening={opening:.4f}, "
                  f"velocity={vel:.4f}, torque={torque:.4f}, temp={temp:.1f}, "
                  f"enabled={self.get(side, 'status')}", flush=True)

    def send(self, side, target=None, gate=None):
        if target is not None:
            if not 0 <= target <= 1 or abs(target - self.anchor[side]) > LIMIT:
                raise RuntimeError(f"{side}: target {target} outside local range")
            self.pubs[control(side, "gripperValue")].publish(Float32(data=target))
        if gate is not None:
            self.pubs[control(side, "enable")].publish(Bool(data=gate))

    def exercise(self, side):
        self.guard()
        start = self.get(side, "feedback")[0]
        sign = 1 if start <= 0.5 else -1
        end = start + sign * STEP
        self.active = side
        # Two short trips: verify explicit release on the outbound leg and
        # loss of one input stream (without sending False) on the return leg.
        for leg, target in enumerate((end, start)):
            here = self.get(side, "feedback")[0]
            self.phase("release before arm", 0.2, lambda: self.send(side, here, False))
            if self.get(side, "status"):
                raise RuntimeError(f"{side}: motor not disabled before arm")
            self.phase("arm at measured position", 2.5, lambda: self.send(side, here, True),
                       lambda: self.get(side, "status"))
            initial = self.get(side, "feedback")[0]
            opening = self.get(side, "opening")
            direction = sign if leg == 0 else -sign
            # On the return leg allow for the outward leg not fully settling.
            required = min(0.025, abs(target - initial) * 0.55)
            if required < 0.006:
                raise RuntimeError(f"{side}: insufficient local travel to test direction")
            seen = self.count[side, "feedback"]
            signed_speed = total_speed = 0.0

            def moved():
                nonlocal seen, signed_speed, total_speed
                if not self.get(side, "status"):
                    raise RuntimeError(f"{side}: disabled before reaching target")
                c, v, *_ = self.get(side, "feedback")
                if self.count[side, "feedback"] != seen:
                    seen = self.count[side, "feedback"]
                    signed_speed += direction * v
                    total_speed += abs(v)
                # Reject inverted velocity even if noise happens to have the
                # expected sign in a single frame.
                return (signed_speed > max(0.005, total_speed / 2)
                        and direction * (c - initial) >= required
                        and direction * (opening - self.get(side, "opening")) >= required)

            self.phase(f"{side} direction {direction:+d}", 3.0,
                       lambda: self.send(side, target, True), moved)
            if leg == 0:
                desc, inputs = "explicit deadman release", (target, False)
            elif side == "left":
                desc, inputs = "value stream lost (gate still true)", (None, True)
            else:
                desc, inputs = "gate stream lost (target still fresh)", (target, None)
            elapsed = self.phase(desc, STOP_TIMEOUT, lambda: self.send(side, *inputs),
                                 lambda: not self.get(side, "status"))
            self.active = None
            self.phase("verify stays disabled", 0.2, lambda: self.send(side, *inputs))
            print(f"{side}: direction {direction:+d} confirmed; {desc}: disabled in {elapsed:.3f}s",
                  flush=True)
            if leg == 0:
                self.active = side
        self.phase("release after watchdog", 0.2, lambda: self.send(side, gate=False))

    def move(self):
        self.graph(True)
        if any(self.get(side, "status") for side in SIDES):
            raise RuntimeError("both motors must be disabled initially")
        self.anchor = {side: self.get(side, "feedback")[0] for side in SIDES}
        for side in SIDES:
            for field, msg in (("gripperValue", Float32), ("enable", Bool)):
                topic = control(side, field)
                self.pubs[topic] = self.node.create_publisher(msg, topic, 1)
        # Wait for our own publisher announcements and QoS matches. No commands
        # are sent during discovery or on a graph with a competing input.
        until = clock() + 3
        while not all(pub.get_subscription_count() == 1 for pub in self.pubs.values()):
            if clock() >= until:
                raise RuntimeError("command publishers did not match the two-hand bridge")
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.graph(True)
        try:
            for side in SIDES:
                self.exercise(side)
        finally:
            if rclpy.ok():
                # Even on an assertion failure, release before tearing down DDS.
                # No values are sent during cleanup; both streams then go silent.
                for _ in range(5):
                    for side in SIDES:
                        self.send(side, gate=False)
                    time.sleep(PERIOD)
        # Completion requires new hardware readback for both motors, not merely
        # successful delivery of the final release.
        before = {s: self.count[s, "status"] for s in SIDES}
        self.phase("final disable readback", STOP_TIMEOUT, done=lambda: all(
            self.count[s, "status"] > before[s] and not self.get(s, "status") for s in SIDES))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--move", action="store_true", help="move left then right on an isolated test domain")
    parser.add_argument("--discovery-timeout", type=float, default=15, metavar="SECONDS")
    args = parser.parse_args()
    if not math.isfinite(args.discovery_timeout) or args.discovery_timeout <= 0:
        parser.error("--discovery-timeout must be finite and positive")
    domain = None
    if args.move:
        text = os.environ.get("ROS_DOMAIN_ID", "")
        if not text.isascii() or not text.isdecimal() or not 0 <= int(text) <= 232 or int(text) == 10:
            parser.error("--move requires an explicit isolated ROS_DOMAIN_ID (0..232, excluding production 10)")
        domain = int(text)
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node(f"skye_teleop_probe_{os.getpid()}", enable_rosout=False,
                             start_parameter_services=False)
    try:
        probe = Probe(node)
        probe.discover(args.discovery_timeout, args.move)
        probe.observe()
        if args.move:
            probe.move()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError) as error:
        sys.exit(f"FAIL: {error}")
