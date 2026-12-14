"""Forward and inverse kinematics of Gento Skye v1.

solve_tcp accepts the policy's absolute fingertip target. The arm model only
has flanges, so that target is converted with the fixed RS00 extrinsic first.

The inverse kinematics here only answers "can the robot get there". On the robot
the targets go to the Apex QP controller, which solves its own problem.
"""

import numpy as np
import pinocchio as pin

from skye_umi_client import retarget as rt

MJCF = (
    "/opt/kernelmind/apex/install/marvin_description/share/marvin_description"
    "/mjcf/Gento_Skye_v1/Gento_Skye_v1.xml"
)
JOINTS = (
    ["waist_joint_1", "waist_joint_2", "waist_joint_3", "Head_J1_Joint", "Head_J2_Joint"]
    + [f"Joint{i}_L" for i in range(1, 8)]
    + [f"Joint{i}_R" for i in range(1, 8)]
)
ARM = {"left": slice(5, 12), "right": slice(12, 19)}
FLANGE_BODY = {"left": "flange_L", "right": "flange_R"}
# The bodies, not left_tool_site / right_tool_site: pinocchio misplaces those
# sites (see the note in marvin_qp_controller config/skye_v1/ik_tasks.yaml).
TOOL_BODY = {"left": "left_tool", "right": "right_tool"}

LIFT = 0  # waist_joint_1, prismatic, metres
WAIST = [0, 1, 2]
ARMS = list(range(5, 19))
# The head joints 3 and 4 do not move either flange, so they are never solved.
WHOLE_BODY = WAIST + ARMS

POSITION_TOLERANCE = 1e-3  # metres
ROTATION_TOLERANCE = np.radians(0.5)
# Per-iteration trust region, not a motion limit: the solver keeps iterating.
MAX_JOINT_STEP = 0.5  # rad
MAX_LIFT_STEP = 0.1  # m
DAMPING = 1e-4


class Skye:
    def __init__(self, mjcf=MJCF):
        self.model = pin.buildModelFromMJCF(mjcf)
        if list(self.model.names)[1:] != JOINTS:
            raise RuntimeError(f"unexpected joint order in {mjcf}: {list(self.model.names)}")
        self.data = self.model.createData()
        self.frame = {side: self.model.getFrameId(name) for side, name in TOOL_BODY.items()}
        self.flange_frame = {}
        for side, name in FLANGE_BODY.items():
            if not self.model.existFrame(name, pin.FrameType.BODY):
                raise ValueError(f"missing Skye flange body: {name}")
            self.flange_frame[side] = self.model.getFrameId(name, pin.FrameType.BODY)
        self.lower = self.model.lowerPositionLimit.copy()
        self.upper = self.model.upperPositionLimit.copy()
        self.home = np.array(self.model.referenceConfigurations["home"])

    @staticmethod
    def q_from_feedback(msg):
        """marvin_msgs/Jointfeedback -> q in model order."""
        return np.concatenate([msg.body_positions[:3], msg.head_positions[:2], msg.arm_positions])

    def fixed_lift_start(self, lift_m):
        """Offline seed only. Joint 0 is waist_joint_1, the prismatic lift in metres."""
        if not self.lower[0] <= lift_m <= self.upper[0]:
            raise ValueError(f"lift must be in [{self.lower[0]}, {self.upper[0]}] m")
        q = self.home.copy()
        q[0] = lift_m
        return q

    def _poses(self, q, frames):
        pin.forwardKinematics(self.model, self.data, q)
        return {
            side: pin.updateFramePlacement(self.model, self.data, fid).homogeneous.copy()
            for side, fid in frames.items()
        }

    def flanges(self, q):
        """{side: 4x4 pose of flange_L/R in base_link}."""
        return self._poses(q, self.flange_frame)

    def tools(self, q):
        """Apex compatibility: left_tool/right_tool, not RS00 fingertips."""
        return self._poses(q, self.frame)

    def solve_flanges(self, q, base_T_flange, iterations=60, joints=ARMS, restarts=0):
        """Offline IK on flange_L/R. These targets are not Apex tool commands."""
        return self._solve(q, base_T_flange, self.flange_frame, iterations, joints, restarts)

    def solve_tcp(self, q, action, convention, iterations=100, joints=WHOLE_BODY, restarts=8):
        """Whole-body IK for one absolute 20-D TCP target in base_link.

        By default the lift, both waist joints and all 14 arm joints are solved
        together, because the waist is shared by both hands. Pass joints=ARMS to
        keep the waist at the supplied q. If the target is not reached from q,
        up to `restarts` random starts within the joint limits are tried and the
        closest result is kept. Returns the new q, both openings, and fingertip
        errors {side: (metres, radians)}. Openings are not solved as joints.
        """
        targets, opening = rt.flanges_from_action(action, convention)
        q, _flange_errors = self.solve_flanges(q, targets, iterations, joints, restarts)
        actual = self.flanges(q)
        errors = {}
        for side in rt.SIDES:
            fingertip = actual[side] @ rt.flange_T_tcp(side, convention)
            errors[side] = rt.step_size(fingertip, rt.pose9_to_T(np.asarray(action)[rt.TCP[side]]))
        return q, opening, errors

    def solve(self, q, base_T_tool, iterations=60):
        """Compatibility for callers passing Apex tool targets."""
        return self._solve(q, base_T_tool, self.frame, iterations, ARMS, 0)

    def _solve(self, q, targets, frames, iterations, joints, restarts, seed=0):
        """Solve all frame targets together over the listed joints.

        Returns the new q and {side: (position error m, rotation error rad)}.
        Joints not listed stay at q. Joint limits are respected, so an error
        above tolerance means no start that was tried reached the target.
        """
        joints = np.asarray(joints)
        targets = {side: pin.SE3(targets[side]) for side in frames}
        best = self._descend(q, targets, frames, joints, iterations)
        rng = np.random.default_rng(seed)
        for _ in range(restarts):
            if self.reached(best[1]):
                break
            start = np.array(q, float)
            start[joints] = rng.uniform(self.lower[joints], self.upper[joints])
            trial = self._descend(start, targets, frames, joints, iterations)
            if _cost(trial[1]) < _cost(best[1]):
                best = trial
        return best

    def _descend(self, q, targets, frames, joints, iterations):
        q = np.array(q, float)
        lower, upper = self.lower[joints], self.upper[joints]
        max_step = np.where(joints == LIFT, MAX_LIFT_STEP, MAX_JOINT_STEP)
        for _ in range(iterations):
            error, J = self._residual(q, targets, frames, joints)
            if all(
                np.linalg.norm(e[:3]) < 0.2 * POSITION_TOLERANCE
                and np.linalg.norm(e[3:]) < 0.2 * ROTATION_TOLERANCE
                for e in error.reshape(-1, 6)
            ):
                break
            # A joint sitting on a limit and pushed further out is dropped for
            # this step, so the others take over instead of the step being clipped.
            free = np.ones(len(joints), bool)
            for _ in range(len(joints)):
                Jf = J[:, free]
                dq = np.zeros(len(joints))
                dq[free] = Jf.T @ np.linalg.solve(Jf @ Jf.T + DAMPING * np.eye(len(error)), error)
                pinned = ((q[joints] <= lower) & (dq < 0)) | ((q[joints] >= upper) & (dq > 0))
                if not pinned.any():
                    break
                free &= ~pinned
            dq *= min(1.0, np.min(max_step / np.maximum(np.abs(dq), 1e-12)))
            q[joints] = np.clip(q[joints] + dq, lower, upper)

        pin.framesForwardKinematics(self.model, self.data, q)
        errors = {}
        for side, fid in frames.items():
            current, target = self.data.oMf[fid], targets[side]
            errors[side] = (
                float(np.linalg.norm(target.translation - current.translation)),
                float(np.linalg.norm(pin.log3(current.rotation.T @ target.rotation))),
            )
        return q, errors

    def _residual(self, q, targets, frames, joints):
        """Stacked 6-D local errors and Jacobians of every frame."""
        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        errors, jacobians = [], []
        for side, fid in frames.items():
            errors.append(pin.log6(self.data.oMf[fid].actInv(targets[side])).vector)
            jacobians.append(pin.getFrameJacobian(self.model, self.data, fid, pin.LOCAL)[:, joints])
        return np.concatenate(errors), np.vstack(jacobians)

    @staticmethod
    def reached(errors):
        return all(p < POSITION_TOLERANCE and r < ROTATION_TOLERANCE for p, r in errors.values())


def _cost(errors):
    return sum(p / POSITION_TOLERANCE + r / ROTATION_TOLERANCE for p, r in errors.values())
