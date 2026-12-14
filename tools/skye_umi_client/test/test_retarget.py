import numpy as np
import pytest

from skye_umi_client import kinematics as kin
from skye_umi_client import retarget as rt
from skye_umi_client.kinematics import Skye


def random_T(rng):
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    T = np.eye(4)
    T[:3, :3] = q * np.sign(np.linalg.det(q))
    T[:3, 3] = rng.normal(size=3)
    return T


@pytest.fixture(scope="module")
def skye():
    return Skye()


def test_pose9_round_trip():
    T = random_T(np.random.default_rng(0))
    assert np.allclose(rt.pose9_to_T(rt.T_to_pose9(T)), T)


@pytest.mark.parametrize("convention", rt.CONVENTIONS)
def test_state_action_round_trip(convention):
    rng = np.random.default_rng(1)
    tools = {side: random_T(rng) for side in rt.SIDES}
    opening = {"left": 0.25, "right": 0.75}
    back, back_opening = rt.tools_from_action(rt.state_from_tools(tools, opening, convention), convention)
    for side in rt.SIDES:
        assert np.allclose(back[side], tools[side])
    assert back_opening == opening


def test_mirrored_left_is_same_axes_with_second_column_negated():
    rng = np.random.default_rng(2)
    tools = {side: random_T(rng) for side in rt.SIDES}
    opening = {"left": 0.0, "right": 1.0}
    same = rt.state_from_tools(tools, opening, "same-axes")
    mirrored = rt.state_from_tools(tools, opening, "mirrored-v1")
    expected = same.copy()
    expected[6:9] *= -1.0  # left_tcp.r4..r6
    assert np.allclose(mirrored, expected)


@pytest.mark.parametrize("convention", rt.CONVENTIONS)
def test_tcp_frame_motion_gives_the_same_tool_target_in_any_base(convention):
    """Route A: the same TCP-frame motion, composed in two base frames, agrees."""
    rng = np.random.default_rng(3)
    tools = {side: random_T(rng) for side in rt.SIDES}
    delta = {side: random_T(rng) for side in rt.SIDES}
    M = random_T(rng)

    def target(tools_now):
        state = rt.state_from_tools(tools_now, {"left": 0.5, "right": 0.5}, convention)
        action = state.copy()
        for side in rt.SIDES:
            action[rt.TCP[side]] = rt.T_to_pose9(rt.pose9_to_T(state[rt.TCP[side]]) @ delta[side])
        return rt.tools_from_action(action, convention)[0]

    here = target(tools)
    there = target({side: M @ T for side, T in tools.items()})
    for side in rt.SIDES:
        assert np.allclose(M @ here[side], there[side])


def test_rotation_about_the_tcp_keeps_the_tcp_in_place():
    tool = np.eye(4)
    X = rt.tool_T_tcp("right", "same-axes")
    spin = np.eye(4)
    spin[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    target = tool @ X @ spin @ np.linalg.inv(X)
    assert np.allclose((target @ X)[:3, 3], (tool @ X)[:3, 3])
    assert not np.allclose(target[:3, 3], tool[:3, 3])


def test_rejects_unknown_convention_and_bad_action():
    with pytest.raises(ValueError):
        rt.tool_T_tcp("left", "left-handed")
    with pytest.raises(ValueError):
        rt.tools_from_action(np.full(20, np.nan), "same-axes")


def test_home_tool_positions(skye):
    tools = skye.tools(skye.home)
    assert np.allclose(tools["left"][:3, 3], [0.6255, 0.2386, 1.1232], atol=1e-3)
    assert np.allclose(tools["right"][:3, 3], [0.6255, -0.2386, 1.1233], atol=1e-3)


def test_solve_recovers_a_nearby_pose(skye):
    q_goal = skye.home.copy()
    q_goal[5:] += 0.1 * np.random.default_rng(4).uniform(-1, 1, 14)
    q, errors = skye.solve(skye.home, skye.tools(q_goal))
    assert skye.reached(errors)
    assert np.all(q >= skye.lower) and np.all(q <= skye.upper)
    assert np.allclose(q[:5], skye.home[:5])


def test_solve_reports_an_out_of_reach_target(skye):
    far = skye.tools(skye.home)
    far["left"][0, 3] += 2.0
    _, errors = skye.solve(skye.home, far)
    assert not skye.reached(errors)
    assert errors["left"][0] > 0.5


@pytest.mark.parametrize("convention", rt.CONVENTIONS)
def test_flange_state_preserves_recorded_tcp(skye, convention):
    rng = np.random.default_rng(74)
    opening = {"left": 0.25, "right": 0.75}
    for q in [skye.home, *rng.uniform(skye.lower, skye.upper, (100, 19))]:
        flanges = skye.flanges(q)
        state = rt.state_from_flanges(flanges, opening, convention)
        previous = rt.state_from_tools(skye.tools(q), opening, convention)
        np.testing.assert_allclose(state, previous, atol=1e-12, rtol=0)
        recovered, grip = rt.flanges_from_action(state, convention)
        assert grip == opening
        for side in rt.SIDES:
            np.testing.assert_allclose(recovered[side], flanges[side], atol=1e-12)


@pytest.mark.parametrize("convention", rt.CONVENTIONS)
def test_solve_tcp_reaches_the_fingertips(skye, convention):
    q_goal = skye.home.copy()
    q_goal[5:] += np.random.default_rng(8).uniform(-0.08, 0.08, 14)
    opening = {"left": 0.3, "right": 0.6}
    action = rt.state_from_flanges(skye.flanges(q_goal), opening, convention)
    q, solved_opening, errors = skye.solve_tcp(skye.home, action, convention, joints=kin.ARMS)
    assert solved_opening == opening
    assert skye.reached(errors)
    np.testing.assert_array_equal(q[:5], skye.home[:5])
    assert np.all((q >= skye.lower) & (q <= skye.upper))


@pytest.mark.parametrize("convention", rt.CONVENTIONS)
def test_whole_body_solve_tcp_moves_lift_and_waist(skye, convention):
    q_goal = skye.home.copy()
    q_goal[:3] = [0.45, -0.4, 0.25]
    q_goal[5:] += np.random.default_rng(9).uniform(-0.3, 0.3, 14)
    q_goal = np.clip(q_goal, skye.lower, skye.upper)
    action = rt.state_from_flanges(skye.flanges(q_goal), {"left": 0.0, "right": 1.0}, convention)

    _, _, arms_only = skye.solve_tcp(skye.home, action, convention, joints=kin.ARMS)
    assert not skye.reached(arms_only)

    q, _, errors = skye.solve_tcp(skye.home, action, convention)
    assert skye.reached(errors)
    np.testing.assert_array_equal(q[3:5], skye.home[3:5])
    assert np.all((q >= skye.lower) & (q <= skye.upper))


def test_ik_targets_actual_flange_bodies(skye):
    assert [skye.model.frames[skye.flange_frame[s]].name for s in rt.SIDES] == [
        "flange_L", "flange_R"
    ]
    goal = skye.home.copy()
    goal[5:] += np.random.default_rng(4).uniform(-0.1, 0.1, 14)
    # Independent targets from the previous TCP path, not from solve_flanges.
    action = rt.state_from_tools(skye.tools(goal), dict.fromkeys(rt.SIDES, 0.0), "mirrored-v1")
    targets, _ = rt.flanges_from_action(action, "mirrored-v1")
    q, errors = skye.solve_flanges(skye.home, targets)
    assert skye.reached(errors)
    np.testing.assert_array_equal(q[:5], skye.home[:5])
    assert np.all((q >= skye.lower) & (q <= skye.upper))
    actual = skye.flanges(q)
    for side in rt.SIDES:
        tcp = actual[side] @ rt.flange_T_tcp(side, "mirrored-v1")
        dist, angle = rt.step_size(tcp, rt.pose9_to_T(action[rt.TCP[side]]))
        assert dist < 1e-3 and angle < np.radians(0.5)


def test_flange_extrinsics_and_invalid_input():
    for side, sign in [("left", 1), ("right", -1)]:
        same = rt.flange_T_tcp(side, "same-axes")
        mirrored = rt.flange_T_tcp(side, "mirrored-v1")
        np.testing.assert_allclose(same[:3, 3] * 1000, [-34.758, sign * 0.0556, 228.3277], atol=1e-4)
        np.testing.assert_array_equal(same[:3, 3], mirrored[:3, 3])
        expected = rt.RX180 if side == "left" else np.eye(3)
        np.testing.assert_allclose(same[:3, :3].T @ mirrored[:3, :3], expected, atol=1e-12)
    with pytest.raises(ValueError):
        rt.flange_T_tcp("right", "unknown")
    with pytest.raises(ValueError):
        rt.flanges_from_action(np.full(20, np.nan), "same-axes")


def test_one_session_transform_for_both_hands_and_whole_chunk():
    rng = np.random.default_rng(13)
    states = np.stack([
        np.r_[rt.T_to_pose9(random_T(rng)), 0.1, rt.T_to_pose9(random_T(rng)), 0.8]
        for _ in range(5)
    ])
    original = states.copy()
    anchor = [0.5, 0.0, 1.10]
    B_T_W = rt.align_midpoint(states[0], anchor, 90.0)
    base = rt.transform_tcp(states, B_T_W)
    np.testing.assert_allclose((base[0, :3] + base[0, 10:13]) / 2, anchor, atol=1e-12)
    np.testing.assert_allclose(B_T_W[:3, 0], [0, 1, 0], atol=1e-12)
    np.testing.assert_array_equal(base[:, [9, 19]], states[:, [9, 19]])
    for before, after in zip(states, base):
        for sl in rt.TCP.values():
            np.testing.assert_allclose(rt.pose9_to_T(after[sl]), B_T_W @ rt.pose9_to_T(before[sl]), atol=1e-12)
    np.testing.assert_allclose(rt.transform_tcp(base, np.linalg.inv(B_T_W)), original, atol=1e-12)
    np.testing.assert_array_equal(states, original)


def test_fixed_lift_with_world_relative_rotation_and_absolute_policy_reply(skye):
    from skye_umi_client.check_reachability import flange_targets, tcp_errors, track

    B_T_W = rt.base_T_umi([0.31, -0.15, 1.52], -37)
    W_T_B = np.linalg.inv(B_T_W)
    for lift in [0.66, 0.51]:
        q = skye.fixed_lift_start(lift)
        q_next = q.copy()
        q_next[5:] += np.linspace(-0.02, 0.03, 14)
        poses = np.array([
            rt.state_from_flanges(skye.flanges(joints), {"left": 0.2, "right": 0.8}, "mirrored-v1")
            for joints in [q, q_next]
        ])
        state, target = rt.transform_tcp(poses, W_T_B)
        reply = state.copy()
        for sl in rt.TCP.values():
            now, future = rt.pose9_to_T(state[sl]), rt.pose9_to_T(target[sl])
            dR = future[:3, :3] @ now[:3, :3].T
            dp = future[:3, 3] - now[:3, 3]
            now[:3, :3] = dR @ now[:3, :3]
            now[:3, 3] += dp
            reply[sl] = rt.T_to_pose9(now)
        targets = flange_targets([state, reply], "mirrored-v1", B_T_W)
        for side in rt.SIDES:
            np.testing.assert_allclose(targets[1][side], skye.flanges(q_next)[side], atol=1e-12)
        qs, reached, _ = track(skye, targets, lift)
        assert reached.all()
        errors = tcp_errors(skye, qs, [state, target], "mirrored-v1", B_T_W)
        assert errors[..., 0].max() < 0.001
        assert errors[..., 1].max() < np.deg2rad(0.5)
        np.testing.assert_array_equal(qs[:, :5], np.tile(q[:5], (2, 1)))
    assert skye.home[0] == 0.66


def test_retarget_rejects_bad_calibrations_and_empty_chunks(skye):
    with pytest.raises(ValueError):
        skye.fixed_lift_start(skye.upper[0] + 0.01)
    with pytest.raises(ValueError):
        rt.base_T_umi([1.0, 2.0, np.nan], 0)
    for bad in (np.empty((0, 20)), np.zeros(29), np.full(20, np.inf)):
        with pytest.raises(ValueError):
            rt.transform_tcp(bad, np.eye(4))
