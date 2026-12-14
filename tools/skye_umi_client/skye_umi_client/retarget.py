"""UMI TCP poses <-> Skye v1 flange frames. Pure NumPy.

The 20-D vector the policy server speaks, in order:

    left_tcp.x/y/z, left_tcp.r1..r6, left_gripper.pos,
    right_tcp.x/y/z, right_tcp.r1..r6, right_gripper.pos

r1..r3 is the first column of the rotation matrix and r4..r6 the second.
gripper.pos is 0 closed, 1 open. Derivation of the constants:
/home/nvidia/Projects/xense-grippers/umi-retarget.md
"""

import numpy as np

SIDES = ("left", "right")
TCP = {"left": slice(0, 9), "right": slice(10, 19)}
GRIPPER = {"left": 9, "right": 19}
STATE_DIM = 20

# left_tool / right_tool -> TCP translation in metres, the same on both sides.
TCP_OFFSET = (0.1783, 0.0, -0.0349)
RX180 = np.diag([1.0, -1.0, -1.0])
CONVENTIONS = ("same-axes", "mirrored-v1")


def base_T_umi(origin_xyz, yaw_deg):
    """UMI session frame in base_link. Both frames are gravity aligned."""
    origin = np.asarray(origin_xyz, dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all() or not np.isfinite(yaw_deg):
        raise ValueError("expected finite UMI origin (x, y, z) in metres and yaw in degrees")
    yaw = np.deg2rad(yaw_deg)
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = origin
    return T


def align_midpoint(umi_start, base_midpoint, yaw_deg):
    """One fixed transform for both hands; never re-anchor during a rollout."""
    start = np.asarray(umi_start, dtype=float)
    if start.shape != (STATE_DIM,) or not np.isfinite(start).all():
        raise ValueError("expected one finite 20-D UMI reference state")
    middle = (start[:3] + start[10:13]) / 2
    T = base_T_umi(base_midpoint, yaw_deg)
    T[:3, 3] -= T[:3, :3] @ middle
    return T


def transform_tcp(poses, dst_T_src):
    """Change reference frame of absolute (20,) state or (N,20) targets, not deltas."""
    out = np.array(poses, dtype=float, copy=True)
    if out.ndim not in (1, 2) or out.shape[-1] != STATE_DIM or not out.size or not np.isfinite(out).all():
        raise ValueError("expected finite absolute TCP poses of shape (20,) or (N, 20)")
    R, d = dst_T_src[:3, :3], dst_T_src[:3, 3]
    for sl in TCP.values():
        pose = out[..., sl]
        pose[..., :3] = pose[..., :3] @ R.T + d
        # The two columns are directions, not points. Preserve the local mirrored-v1 axes.
        pose[..., 3:6] = pose[..., 3:6] @ R.T
        pose[..., 6:9] = pose[..., 6:9] @ R.T
    return out


def tool_T_tcp(side, convention):
    """Original RS00 calibration in the Skye v1 Apex tool frame (legacy bags)."""
    if side not in SIDES:
        raise ValueError(f"side must be one of {SIDES}, got {side!r}")
    if convention not in CONVENTIONS:
        raise ValueError(f"convention must be one of {CONVENTIONS}, got {convention!r}")
    T = np.eye(4)
    T[:3, 3] = TCP_OFFSET
    if side == "left" and convention == "mirrored-v1":
        T[:3, :3] = RX180
    return T


# Re-express the existing RS00 calibration once, not at each FK/IK step.
# These are the fixed reference poses in Gento_Skye_v1_rs00.urdf.xacro,
# not a tool selected in the robot SDK. Keep the published MJCF rounding:
# replacing 3.14 and 1.57 by pi and pi/2 would change existing labels.
def _rs00_in_flange(roll):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(-1.57), np.sin(-1.57)
    reference = np.array([
        [cp, sp * sr, sp * cr, 0.0],
        [0.0, cr, -sr, 0.0],
        [-sp, cp * sr, cp * cr, 0.05],
        [0.0, 0.0, 0.0, 1.0],
    ])
    reference[:3, 3] += reference[:3, :3] @ TCP_OFFSET
    return reference


_FLANGE_T_RS00 = {"left": _rs00_in_flange(3.14), "right": _rs00_in_flange(-3.14)}


def flange_T_tcp(side, convention):
    """Closed RS00 fingertip in flange_L/R, metres. Mirror the axes, not the point."""
    if side not in SIDES or convention not in CONVENTIONS:
        raise ValueError(f"invalid side or TCP convention: {side!r}, {convention!r}")
    T = _FLANGE_T_RS00[side].copy()
    if side == "left" and convention == "mirrored-v1":
        T[:3, :3] = T[:3, :3] @ RX180
    return T


def pose9_to_T(p9):
    """x y z r1..r6 -> 4x4, re-orthonormalised."""
    p9 = np.asarray(p9, float)
    a, b = p9[3:6].copy(), p9[6:9].copy()
    a /= np.linalg.norm(a)
    b -= a * (a @ b)
    b /= np.linalg.norm(b)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = a, b, np.cross(a, b), p9[:3]
    return T


def T_to_pose9(T):
    return np.concatenate([T[:3, 3], T[:3, 0], T[:3, 1]])


def _state_from_frames(frames, opening, convention, frame_T_tcp):
    state = np.empty(STATE_DIM)
    for side in SIDES:
        state[TCP[side]] = T_to_pose9(frames[side] @ frame_T_tcp(side, convention))
        state[GRIPPER[side]] = opening[side]
    return state


def state_from_flanges(base_T_flange, opening, convention):
    """Left/right flange poses in base_link and openings -> 20-D TCP state."""
    return _state_from_frames(base_T_flange, opening, convention, flange_T_tcp)


def state_from_tools(base_T_tool, opening, convention):
    """Compatibility for callers supplying Apex tool poses, not flanges."""
    return _state_from_frames(base_T_tool, opening, convention, tool_T_tcp)


def _frames_from_action(action, convention, frame_T_tcp):
    action = np.asarray(action, float)
    if action.shape != (STATE_DIM,) or not np.all(np.isfinite(action)):
        raise ValueError(f"bad action: shape {action.shape}")
    frames = {
        side: pose9_to_T(action[TCP[side]]) @ np.linalg.inv(frame_T_tcp(side, convention))
        for side in SIDES
    }
    return frames, {side: float(action[GRIPPER[side]]) for side in SIDES}


def flanges_from_action(action, convention):
    """Absolute 20-D TCP action -> flange targets in base_link and openings."""
    return _frames_from_action(action, convention, flange_T_tcp)


def tools_from_action(action, convention):
    """Compatibility for the unmodified Apex QP, which tracks tool bodies."""
    return _frames_from_action(action, convention, tool_T_tcp)


def step_size(T_a, T_b):
    """Translation in metres and rotation angle in radians between two poses."""
    cos = (np.trace(T_a[:3, :3].T @ T_b[:3, :3]) - 1.0) / 2.0
    return float(np.linalg.norm(T_b[:3, 3] - T_a[:3, 3])), float(np.arccos(np.clip(cos, -1.0, 1.0)))
