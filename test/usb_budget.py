#!/usr/bin/env python3
"""Right-side-only V4L2 bandwidth experiment for this Orin (64-bit Linux, no SDK/root).

Run `python3 test/usb_budget.py single` for individual modes (by default requesting
30 fps), `matrix` for 2*4*4 modes and six start orders, or e.g.
`trial --modes M640 Y320 M320 --order WAB --seconds 12` (modes in W,A,B order).
JSON lines go to stdout; no frames are saved or republished. Run exclusively.
`trial` exits nonzero unless every requested stream supplies >=30 valid frames/s
in the fixed window. `single` and `matrix` are surveys; inspect their summary.
"""

import argparse
from collections import Counter
from contextlib import ExitStack
import errno
import fcntl
import itertools
import json
import mmap
import os
from pathlib import Path
import select
import signal
import struct
import sys
import time


SERIAL = {"W": "XCA46A0006s", "A": "GSPS01A47A0011", "B": "GSPS01A47A0012"}
MODES = {"W": ("M640", "M1920"), "A": ("Y320", "M320", "M640", "Y640")}
MODES["B"] = MODES["A"]
HEIGHT = {320: 240, 640: 480, 1920: 1080}
FMT = {"M": b"MJPG", "Y": b"YUYV"}


def emit(**event):
    print(json.dumps(event, separators=(",", ":"), allow_nan=False), flush=True)


def msg(size, *fields):
    data = bytearray(size)
    if fields:
        struct.pack_into("=" + "I" * len(fields), data, 0, *fields)
    return data


def vio(fd, nr, data):
    # Linux asm-generic ioctl encoding, LP64 videodev2.h structures.
    direction = 1 if nr in (18, 19) else 3
    fcntl.ioctl(fd, direction << 30 | len(data) << 16 | ord("V") << 8 | nr, data)
    return data


def unpack(data, offset, fmt="I"):
    return struct.unpack_from("=" + fmt, data, offset)


class Camera:
    def __init__(self, key):
        serial = SERIAL[key]
        self.node, = Path("/dev/v4l/by-id").glob(f"*_{serial}-video-index0")
        self.usb = (Path("/sys/class/video4linux") / self.node.resolve().name /
                    "device").resolve().parent
        if (self.usb / "serial").read_text().strip() != serial:
            raise RuntimeError(f"serial mismatch: {self.node}")
        self.interface = self.usb / (self.usb.name + ":1.1")
        # ep_81/wMaxPacketSize in sysfs masks the multiplier on this kernel:
        # e.g. alt 11 shows 0x03fc, while the actual descriptor is 0x13fc.
        raw = (self.usb / "descriptors").read_bytes()
        if len(raw) != 18 + unpack(raw, 20, "H")[0]:
            raise RuntimeError(f"incomplete/unexpected configuration on {serial}")
        pos, vs_alt, self.budget = 0, None, {}
        while pos < len(raw):
            size, kind = unpack(raw, pos, "BB")
            if size < 2 or pos + size > len(raw):
                raise RuntimeError(f"bad descriptor on {serial}")
            desc = raw[pos:pos + size]
            pos += size
            if kind == 4:
                vs_alt = desc[3] if desc[2] == 1 and desc[5:7] == b"\x0e\x02" else None
            if kind == 5 and vs_alt is not None and desc[2] == 0x81:
                if desc[3] & 3 != 1 or desc[6] != 1:
                    raise RuntimeError("expected HS isochronous EP81 every microframe")
                w, = unpack(desc, 4, "H")
                self.budget[vs_alt] = (w & 2047) * (1 + ((w >> 11) & 3))

    def open(self, stack):
        fd = os.open(self.node, os.O_RDWR | os.O_NONBLOCK)
        stack.callback(os.close, fd)
        return fd

    def alt(self):
        return int((self.interface / "bAlternateSetting").read_text())

    def reservation(self):
        alt = self.alt()
        return [alt, self.budget[alt]]

    @staticmethod
    def snapshot(fd):
        return vio(fd, 4, msg(208, 1)), vio(fd, 21, msg(204, 1))

    @staticmethod
    def mode(snapshot):
        fmt, parm = snapshot
        n, d = unpack(parm, 12, "II")
        w, h, pix = unpack(fmt, 8, "II4s")
        return [pix.decode(), w, h, n, d]

    @staticmethod
    def configure(fd, mode, requested_fps):
        w = int(mode[1:])
        fmt = msg(208, 1)
        struct.pack_into("=II4s", fmt, 8, w, HEIGHT[w], FMT[mode[0]])
        vio(fd, 5, fmt)
        parm = msg(204, 1)
        struct.pack_into("=II", parm, 12, 1, requested_fps)
        vio(fd, 22, parm)
        got = Camera.mode(Camera.snapshot(fd))
        if got[:3] != [FMT[mode[0]].decode(), w, HEIGHT[w]]:
            raise RuntimeError(f"format coerced: {mode} -> {got}")
        return got

    @staticmethod
    def restore(fd, snapshot):
        vio(fd, 5, bytearray(snapshot[0]))
        vio(fd, 22, bytearray(snapshot[1]))
        actual = Camera.snapshot(fd)
        if actual != snapshot:
            raise RuntimeError(f"restore mismatch: {Camera.mode(actual)} vs {Camera.mode(snapshot)}")


def vbuf(index=0):
    data = msg(88, index, 1)
    struct.pack_into("=I", data, 60, 1)  # memory = V4L2_MEMORY_MMAP
    return data


def queue(fd, stack):
    count, = unpack(vio(fd, 8, msg(20, 6, 1, 1)), 0)
    maps = []
    for i in range(count):
        buf = vio(fd, 9, vbuf(i))
        offset, = unpack(buf, 64)
        length, = unpack(buf, 72)
        maps.append(stack.enter_context(mmap.mmap(fd, length, flags=mmap.MAP_SHARED,
                                                  prot=mmap.PROT_READ, offset=offset)))
        vio(fd, 15, vbuf(i))
    return maps


def sample(streams, seconds):
    # Same monotonic acquisition window for every fd; ignore queued startup frames.
    start = time.monotonic() + 0.6
    end = start + seconds
    seen = {key: [] for key, _, _, _ in streams.values()}
    bad = Counter()
    pending = set(streams)
    while pending:
        # The timestamp can mark the beginning of a frame, before it is ready
        # for DQBUF. Drain those last frames without extending the time window.
        remaining = end + 0.5 - time.monotonic()
        if remaining <= 0:
            break
        for fd in select.select(list(pending), [], [], remaining)[0]:
            key, maps, mode, _ = streams[fd]
            try:
                buf = vio(fd, 17, vbuf())
            except BlockingIOError:
                continue
            i, _, size, flags = unpack(buf, 0, "IIII")
            seq, = unpack(buf, 56)
            sec, usec = unpack(buf, 24, "qq")
            ts = sec + usec * 1e-6
            if not flags & 0x2000:
                raise RuntimeError("expected monotonic DQBUF timestamps")
            if ts >= end:
                pending.discard(fd)
            if start <= ts < end:
                valid = not flags & 0x40 and 0 < size <= len(maps[i])
                if mode.startswith("Y"):
                    w = int(mode[1:])
                    valid &= size == 2 * w * HEIGHT[w]
                else:
                    valid &= maps[i][:2] == b"\xff\xd8"
                if valid and (not seen[key] or
                              (ts > seen[key][-1][0] and seq != seen[key][-1][1])):
                    seen[key].append((ts, seq, size))
                else:
                    bad[key] += 1
            vio(fd, 15, vbuf(i))
    stats = {}
    for key, frames in seen.items():
        n = len(frames)
        span = frames[-1][0] - frames[0][0] if n > 1 else 0
        stats[key] = dict(n=n, first_seq=frames[0][1] if n else None,
                          last_seq=frames[-1][1] if n else None, span_s=span,
                          fps=(n - 1) / span if span else None, count_per_s=n / seconds,
                          gaps=sum((b[1] - a[1] - 1) % 2**32 for a, b in zip(frames, frames[1:])),
                          bad=bad[key], mean_bytes=sum(x[2] for x in frames) / n if n else None)
    return stats


def passes_window(stats):
    return bool(stats) and all(s["count_per_s"] >= 30 and not s["bad"] and not s["gaps"]
                               for s in stats.values())


def trial(cams, modes, order, seconds, requested):
    result = dict(modes=modes, order=order, request_fps=requested, got={}, alt_bytes={})
    streams = {}
    with ExitStack() as stack:
        for key in order:
            cam = cams[key]
            fd = cam.open(stack)
            result["got"][key] = cam.configure(fd, modes[key], requested)
            maps = queue(fd, stack)
            try:
                vio(fd, 18, msg(4, 1))
            except OSError as exc:
                if exc.errno != errno.ENOSPC:
                    raise
                result.update(failed_key=key, ioctl="VIDIOC_STREAMON", errno=exc.errno)
                break
            stack.callback(vio, fd, 19, msg(4, 1))
            result["alt_bytes"][key] = cam.reservation()
            streams[fd] = key, maps, modes[key], cam
        else:
            result["dq"] = sample(streams, seconds)
    result["verified_ge30"] = passes_window(result.get("dq", {}))
    emit(**result)
    return "dq" in result, result["verified_ge30"]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("action", choices=("single", "matrix", "trial"))
    p.add_argument("--modes", nargs=3, metavar=("WRIST", "GSPS0011", "GSPS0012"),
                   default=["M640", "Y320", "Y320"])
    p.add_argument("--order", default="WAB", help="distinct keys from WAB; e.g. AB for fingers only")
    p.add_argument("--seconds", type=float, default=3)
    p.add_argument("--request-fps", type=int, default=30)
    args = p.parse_args()
    if (struct.calcsize("P") != 8 or sys.byteorder != "little" or
            not 0 < args.seconds < 3600 or not 1 <= args.request_fps <= 240 or
            not args.order or set(args.order) - set(SERIAL) or len(set(args.order)) != len(args.order)):
        p.error("requires little-endian LP64, valid duration/fps and distinct W,A,B keys")
    modes = dict(zip(SERIAL, args.modes))
    if any(v not in MODES[k] for k, v in modes.items()):
        p.error("unsupported mode for right camera")
    cams = {key: Camera(key) for key in SERIAL}
    if any(cam.alt() for cam in cams.values()):
        p.error("right stream already active; refusing to change it")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    with ExitStack() as cleanup:
        # Dedicated non-streaming fds hold snapshots; register restores only after
        # the initial read succeeds for all three. STREAMOFF/free buffers first.
        original = {}
        for key, cam in cams.items():
            fd = cam.open(cleanup)
            original[key] = (fd, cam.snapshot(fd))
        for key, (fd, snapshot) in original.items():
            cleanup.callback(Camera.restore, fd, snapshot)
            emit(key=key, serial=SERIAL[key], node=str(cams[key].node.resolve()),
                 usb=cams[key].usb.name, original=Camera.mode(snapshot), alt_bytes=cams[key].budget)
        if args.action == "trial":
            jobs = [(modes, args.order)]
        elif args.action == "single":
            jobs = [({k: m}, k) for k in SERIAL for m in MODES[k]]
        else:
            jobs = [(dict(zip(SERIAL, c)), "".join(o))
                    for c in itertools.product(*(MODES[k] for k in SERIAL))
                    for o in itertools.permutations(SERIAL)]
        results = [trial(cams, m, o, args.seconds, args.request_fps) for m, o in jobs]
    started, verified = map(sum, zip(*results))
    emit(attempts=len(jobs), all_requested_streams_started=started, verified_ge30=verified, restored=True)
    return int(args.action == "trial" and verified != 1)


if __name__ == "__main__":
    sys.exit(main())
