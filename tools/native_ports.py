#!/usr/bin/python3
"""Find distinct Tegra USB roots for the two single-cable RS00s on this rig."""

import argparse
from pathlib import Path
import re
import subprocess
import time


USB = Path("/sys/bus/usb/devices")
RIGS = {
    "左": ("XCA46A0005s", "GSPS01A47A0009", "GSPS01A47A0010", "5C96085931"),
    "右": ("XCA46A0006s", "GSPS01A47A0011", "GSPS01A47A0012", "5C96085970"),
}


def text(path):
    try:
        return path.read_text().strip()
    except OSError:  # Devices may be re-enumerating during a poll.
        return ""


def scan():
    devices, native = {}, set()
    for bus in USB.glob("usb[0-9]*"):
        host = bus.resolve().parent
        if (host / "driver").resolve().name != "tegra-xusb" or text(bus / "speed") != "480":
            continue
        count = text(bus / "maxchild")
        if count.isdigit():
            native.update(f"{bus.name[3:]}-{p}" for p in range(1, int(count) + 1))
    for p in USB.iterdir():
        if re.fullmatch(r"\d+-\d+(\.\d+)*", p.name):
            devices[p.name] = text(p / "serial")
    return devices, native


def describe(devices, native):
    where = {serial: path for path, serial in devices.items() if serial}
    out = ["Tegra USB 2 空闲逻辑根端口：" + (", ".join(sorted(native - devices.keys())) or "无")]
    roots = []
    for side, serials in RIGS.items():
        paths = [where.get(s) for s in serials]
        out.append(f"{side}爪（腕、两指、MCU）：" + ", ".join(p or "未连接" for p in paths))
        if not all(paths):
            continue
        hubs = {p.rpartition(".")[0] for p in paths}
        if len(hubs) == 1 and "" not in hubs:
            roots.append(paths[0].split(".", 1)[0])
    ready = len(set(roots)) == 2 and all(r in native for r in roots)
    out.append("候选接线已就绪（尚未测速）。" if ready else
               "候选接线未就绪：两爪需各用一根 USB 线、接到两个不同的 Tegra 根端口。")
    return ready, "\n".join(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait", type=int, metavar="SECONDS",
                        help="watch for both grippers, then run the full 44-topic ROS test once")
    args = parser.parse_args()
    if args.wait is not None and args.wait < 1:
        parser.error("--wait must be positive")
    deadline = time.monotonic() + (args.wait or 0)
    previous, stable = None, 0
    while True:
        ready, summary = describe(*scan())
        if summary != previous:
            print(summary, flush=True)
            stable = 0
        previous = summary
        if args.wait is None:
            return 0
        stable = stable + 1 if ready else 0
        if stable >= 2:
            return subprocess.run(["ros2", "run", "taccap_follower_sensors", "test_both_30hz"]).returncode
        if time.monotonic() >= deadline:
            print("等待接线超时：未启动 ROS，未测得频率。", flush=True)
            return 2
        time.sleep(1)


if __name__ == "__main__":
    raise SystemExit(main())
