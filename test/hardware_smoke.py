#!/usr/bin/python3
"""Opt-in live DDS test; invoke explicitly, not as part of colcon test."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--side", choices=["left", "right", "both"], default="both")
    p.add_argument("--inference", action="store_true")
    p.add_argument("--omit-right-wrist", action="store_true")
    p.add_argument("--no-tactile", action="store_true")
    p.add_argument("--rates", action="store_true")
    p.add_argument("--image-hz", type=int, choices=range(1, 61), metavar="1..60")
    p.add_argument("--python-site", help="colon-separated paths for the vendor SDK/optional GPU runtime")
    p.add_argument("--fast-rect-width", type=int, default=0)
    p.add_argument("--right-wrist-uvc-bytes", type=int, default=0, choices=range(3061), metavar="0..3060")
    p.add_argument("--left-wrist-sdk", action="store_true", help="keep the left wrist on SDK/V4L2 instead of following the right")
    p.add_argument("--seconds", type=int, default=10, help="fixed rate measurement window")
    p.add_argument("--dot", type=Path)
    opt = p.parse_args()
    if opt.seconds < 1:
        p.error("--seconds must be positive")
    pkg = "taccap_follower_sensors"
    prefix = subprocess.check_output(["ros2", "pkg", "prefix", pkg], text=True).strip()
    lib = Path(prefix) / "lib" / pkg
    verify = [str(lib / "check_topics"), "--side", opt.side, "--timeout", "80",
              "--fast-rect-width", str(opt.fast_rect_width)]
    launch = ["ros2", "launch", pkg, "followers.launch.py", "side:=" + opt.side]
    if opt.image_hz is not None:
        launch.append("image_hz:=" + str(opt.image_hz))
    launch.append("fast_rect_width:=" + str(opt.fast_rect_width))
    launch.append("right_wrist_uvc_bytes:=" + str(opt.right_wrist_uvc_bytes))
    if opt.left_wrist_sdk:
        launch.append("left_wrist_follows_right:=false")
    if opt.python_site:
        launch.append("python_site:=" + opt.python_site)
    if opt.inference:
        verify.append("--inference")
        launch += ["inference:=true"]
    if opt.omit_right_wrist:
        verify.append("--omit-right-wrist")
        launch.append("right_wrist_with_tactile:=false")
    if opt.no_tactile:
        verify.append("--no-tactile")
        launch.append("tactile:=false")
    # Scope the check to this test's nodes; don't send signals to other ROS processes.
    with tempfile.TemporaryFile() as logs:
        driver = subprocess.Popen(launch, stdout=logs, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        checker = None
        ok = False
        try:
            checker = subprocess.Popen(verify)
            deadline = time.monotonic() + 85
            while time.monotonic() < deadline and driver.poll() is None:
                try:
                    ok = checker.wait(timeout=0.25) == 0
                    break
                except subprocess.TimeoutExpired:
                    pass
            if ok and opt.dot:
                # Export while an actual subscribing process is present.
                observer = subprocess.Popen(verify + ["--frames", "1000"], stdout=subprocess.DEVNULL,
                                            stderr=subprocess.DEVNULL)
                try:
                    graph = subprocess.check_output([lib / "export_graph", "--discovery-seconds", "3"])
                    if b"taccap_delivery_check" not in graph or b"image_difference" not in graph:
                        raise RuntimeError("Graph lacks a matched subscription or tactile topics")
                    opt.dot.write_bytes(graph)
                finally:
                    observer.terminate()
                    observer.wait(timeout=8)
            if ok and opt.rates:
                options = ["side:=" + opt.side, "seconds:=" + str(opt.seconds), "min_hz:=30.0",
                           "tactile:=" + str(not opt.no_tactile).lower(),
                           "inference:=" + str(opt.inference).lower(),
                           "right_wrist_with_tactile:=" + str(not opt.omit_right_wrist).lower()]
                args = [str(lib / "check_rates"), "--ros-args"]
                for v in options:
                    args += ["-p", v]
                ok = subprocess.run(args, timeout=55 + opt.seconds).returncode == 0
        finally:
            if checker and checker.poll() is None:
                checker.terminate()
                checker.wait(timeout=8)
            if driver.poll() is None:
                # Signal the launcher only: ROS launch forwards SIGINT to the child.
                driver.send_signal(signal.SIGINT)
            try:
                driver.wait(timeout=18)
            except subprocess.TimeoutExpired:
                ok = False
                os.killpg(driver.pid, signal.SIGKILL)
                driver.wait()
            logs.seek(0)
            text = logs.read().decode(errors="replace")
            print(text, flush=True)
            if "process has died" in text or "escalating to" in text or driver.returncode != 0:
                ok = False
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
