"""Can Skye's arms follow the hand trajectories of a UMI dataset? Offline, no ROS.

Place the first TCP midpoint at (x, 0, z) after an optional yaw, or reuse a
fixed --umi-to-base transform for all episodes of the same session.
Without either placement a grid of placements is scanned
on every 10th frame (about 3 minutes) and the placement whose neighbours are
also good is then checked on every frame.

    PYTHONPATH=<site-packages with pyarrow> ros2 run skye_umi_client check_reachability <dataset root>

"Reached" is a proof: a joint configuration inside the limits was found. A miss
is weaker: this solver, following on from the previous frame, did not find one.
Not checked: collisions (self, gripper-gripper, table) and what the Apex QP
controller does with the same targets. Lift is fixed, other body joints stay at home.
"""

import argparse
import json
import pathlib

import numpy as np

from skye_umi_client import retarget as rt
from skye_umi_client.kinematics import ARM, JOINTS, Skye

VELOCITY_LIMIT = 3.14  # rad/s, arm joints, marvin_qp_controller skye_v1/velocity_limits.json
BIG_STEP = 0.03  # metres of TCP travel between consecutive frames, reported and left out of joint speeds


def load(root, episode=None):
    """-> convention, fps, [(episode index, (n, 20) states)]."""
    import pyarrow.parquet as pq

    info = json.loads((root / "meta" / "info.json").read_text())
    states, episodes = [], []
    filters = None if episode is None else [("episode_index", "=", episode)]
    for path in sorted((root / "data").glob("*/*.parquet")):
        table = pq.read_table(path, columns=["observation.state", "episode_index"], filters=filters)
        states += table["observation.state"].to_pylist()
        episodes += table["episode_index"].to_pylist()
    if not states:
        raise SystemExit(f"no matching states under {root}/data (episode={episode})")
    states, episodes = np.array(states), np.array(episodes)
    if states.shape[1] not in (20, 29):  # 29: xtac_umi_g1, head pose appended
        raise SystemExit(f"unexpected state dimension {states.shape[1]}")
    states = states[:, : rt.STATE_DIM]
    return info["tcp_frame_convention"], info["fps"], [(e, states[episodes == e]) for e in np.unique(episodes)]


def flange_targets(states, convention, base_T_umi):
    """Use the same absolute-pose conversion as the dry-run policy client."""
    return [rt.flanges_from_action(row, convention)[0] for row in rt.transform_tcp(states, base_T_umi)]


def place(states, convention, x, z, yaw_deg=0.0):
    return flange_targets(states, convention, rt.align_midpoint(states[0], [x, 0, z], yaw_deg))


def track(skye, targets, lift_m=None):
    """Follow the targets with fixed lift. Returns q, reached per side, position errors."""
    q = skye.home if lift_m is None else skye.fixed_lift_start(lift_m)
    qs, reached, miss = [], [], []
    for i, target in enumerate(targets):
        q, errors = skye.solve_flanges(q, target, iterations=400 if i == 0 else 60)
        qs.append(q)
        reached.append([skye.reached({side: errors[side]}) for side in rt.SIDES])
        miss.append([errors[side][0] for side in rt.SIDES])
    return np.array(qs), np.array(reached), np.array(miss)


def tcp_errors(skye, qs, states, convention, base_T_umi):
    """Recompute TCP from solved joints in the policy frame. Shape (frames, hands, [m, rad])."""
    umi_T_base = np.linalg.inv(base_T_umi)
    offsets = {side: rt.flange_T_tcp(side, convention) for side in rt.SIDES}
    errors = np.empty((len(states), len(rt.SIDES), 2))
    for i, (q, row) in enumerate(zip(qs, states, strict=True)):
        flanges = skye.flanges(q)
        for j, side in enumerate(rt.SIDES):
            actual = umi_T_base @ flanges[side] @ offsets[side]
            errors[i, j] = rt.step_size(actual, rt.pose9_to_T(row[rt.TCP[side]]))
    return errors


def scan(skye, episodes, convention, xs, zs, yaw_deg=0.0, lift_m=None):
    """Fraction of (every 10th) frames where both hands are reached, per placement."""
    score = np.zeros((len(zs), len(xs)))
    for i, z in enumerate(zs):
        for j, x in enumerate(xs):
            both = [
                track(skye, place(states[::10], convention, x, z, yaw_deg), lift_m)[1].all(axis=1)
                for _, states in episodes
            ]
            score[i, j] = np.concatenate(both).mean()
    return score


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", type=pathlib.Path, help="LeRobot dataset root (holds meta/ and data/)")
    parser.add_argument("--x", type=float, help="base_link x of the hands' starting midpoint, metres")
    parser.add_argument("--z", type=float, help="base_link z of the hands' starting midpoint, metres")
    parser.add_argument("--episode", type=int, help="check a single episode")
    parser.add_argument("--lift-m", type=float, help="fixed waist_joint_1, metres (default: model home)")
    parser.add_argument("--yaw-deg", type=float, help="yaw from UMI to base_link for midpoint placement")
    parser.add_argument("--umi-to-base", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW_DEG"),
                        help="reuse a fixed UMI origin (metres) and yaw instead of re-anchoring")
    args = parser.parse_args()
    if (args.x is None) != (args.z is None):
        parser.error("give both --x and --z, or neither")
    if args.umi_to_base is not None and (args.x is not None or args.yaw_deg is not None):
        parser.error("--umi-to-base already includes translation and yaw; omit --x, --z and --yaw-deg")

    skye = Skye()
    lift = skye.home[0] if args.lift_m is None else args.lift_m
    try:
        skye.fixed_lift_start(lift)
    except ValueError as err:
        parser.error(str(err))
    convention, fps, episodes = load(args.dataset, args.episode)
    print(f"{args.dataset}: {len(episodes)} episodes, {fps} fps, tcp_frame_convention {convention}")

    x, z = args.x, args.z
    yaw = args.umi_to_base[3] if args.umi_to_base is not None else (args.yaw_deg or 0.0)
    if x is None and args.umi_to_base is None:
        xs, zs = np.arange(0.35, 0.901, 0.05), np.arange(0.70, 1.401, 0.05)
        score = scan(skye, episodes, convention, xs, zs, yaw, lift)
        print("\n% of frames with both hands reached, by starting midpoint (x forward, z up, metres)")
        print("  z \\ x " + "".join(f"{v:6.2f}" for v in xs))
        for i in reversed(range(len(zs))):
            print(f"  {zs[i]:5.2f} " + "".join(f"{100 * v:6.0f}" for v in score[i]))
        padded = np.pad(score, 1, mode="edge")
        around = sum(padded[a : a + len(zs), b : b + len(xs)] for a in range(3) for b in range(3))
        i, j = np.unravel_index(around.argmax(), around.shape)
        x, z = float(xs[j]), float(zs[i])

    print(f"\nfixed lift={lift:.3f} m, every frame")
    for episode, states in episodes:
        if args.umi_to_base is not None:
            transform = rt.base_T_umi(args.umi_to_base[:3], yaw)
        else:
            transform = rt.align_midpoint(states[0], [x, 0, z], yaw)
        targets = flange_targets(states, convention, transform)
        qs, reached, miss = track(skye, targets, lift)
        n = len(states)
        both = reached.all(axis=1)
        big = np.zeros(n - 1, bool)
        print(f"\nepisode {episode}: {n} frames")
        params = ", ".join(f"{v:.8f}" for v in [*transform[:3, 3], yaw])
        print(f"  dry_run: -p fixed_lift_m:={lift} -p 'umi_to_base:=[{params}]'")
        print(
            f"  reached: both hands {100 * both.mean():.1f}%, "
            f"left {100 * reached[:, 0].mean():.1f}%, right {100 * reached[:, 1].mean():.1f}%"
        )
        if both.any():
            errors = tcp_errors(skye, qs[both], states[both], convention, transform)
            p95, worst = np.percentile(errors, [95, 100], axis=(0, 1))
            print(
                f"  UMI TCP replay error (both reached), p95/max: {1000*p95[0]:.3f}/{1000*worst[0]:.3f} mm, "
                f"{np.degrees(p95[1]):.3f}/{np.degrees(worst[1]):.3f} deg"
            )
        for k, side in enumerate(rt.SIDES):
            bad = np.flatnonzero(~reached[:, k])
            if len(bad):
                runs = np.split(bad, np.flatnonzero(np.diff(bad) > 1) + 1)
                spans = ", ".join(f"{r[0]}-{r[-1]}" for r in runs[:8]) + (" ..." if len(runs) > 8 else "")
                print(f"  {side} missed frames {spans}; worst position error {1000 * miss[:, k].max():.0f} mm")
                at_limit = np.isclose(qs[bad][:, ARM[side]], skye.lower[ARM[side]]) | np.isclose(
                    qs[bad][:, ARM[side]], skye.upper[ARM[side]]
                )
                names = [f"{name} {100 * share:.0f}%" for name, share in zip(JOINTS[ARM[side]], at_limit.mean(axis=0)) if share > 0]
                print(f"    joints at a limit in those frames: {', '.join(names) or 'none'}")
            travel = np.linalg.norm(np.diff(states[:, rt.TCP[side]][:, :3], axis=0), axis=1)
            if (travel > BIG_STEP).any():
                frames = np.flatnonzero(travel > BIG_STEP).tolist()
                print(
                    f"  {side} TCP moves more than {1000 * BIG_STEP:.0f} mm in one frame after frames {frames}, "
                    f"largest {1000 * travel.max():.0f} mm"
                )
            big |= travel > BIG_STEP
        speed = np.abs(np.diff(qs[:, 5:], axis=0)) * fps
        ok = both[1:] & both[:-1] & ~big
        if ok.any():
            fast = (speed[ok] > VELOCITY_LIMIT).any(axis=1)
            print(
                f"  joint speed where reached (steps above {1000 * BIG_STEP:.0f} mm left out): max {speed[ok].max():.2f} rad/s, "
                f"{fast.sum()} steps above {VELOCITY_LIMIT} rad/s"
            )
        print(f"  first frame reached: {bool(both[0])}; arm joints there (L1..L7, R1..R7):")
        print("    " + " ".join(f"{v:.3f}" for v in qs[0, 5:]))


if __name__ == "__main__":
    main()
