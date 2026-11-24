#!/usr/bin/env python3
import numpy as np
import mujoco


class ExcavatorJacobianIK:
    """Closed-Loop Damped Least-Squares (DLS) Cartesian IK for MuJoCo Excavator."""

    ACTUATED_JOINTS = [
        ("Rotation", "chassis"),
        ("Boom", "chassis piston rod"),
        ("Arm", "boom piston rod"),
        ("Bucket", "arm piston rod"),
    ]

    def __init__(self, model: mujoco.MjModel, site_name: str = "bucket_tip", damping: float = 0.07):
        self.model = model
        self.damping = float(damping)
        self.site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
        if self.site_id == -1:
            raise ValueError(f"Site '{site_name}' not found in MuJoCo model.")

        self.names = [label for label, _ in self.ACTUATED_JOINTS]
        self.act_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, label) for label in self.names]
        self.qpos_ids = []
        self.dof_ids = []
        self.limits = []

        for _, jname in self.ACTUATED_JOINTS:
            j = model.joint(jname)
            self.qpos_ids.append(int(j.qposadr.item()))
            self.dof_ids.append(int(j.dofadr.item()))
            if bool(j.limited.item()):
                self.limits.append((float(j.range.item(0)), float(j.range.item(1))))
            else:
                self.limits.append((-np.pi, np.pi))

        self.jacp = np.zeros((3, model.nv), dtype=np.float64)
        self._scratch_data = mujoco.MjData(model)

    def get_bucket_pos(self, data: mujoco.MjData) -> np.ndarray:
        return data.site_xpos[self.site_id].copy()

    def _eval_closed_loop_tip(self, base_data: mujoco.MjData, target_q: list[float], settle_steps: int = 8) -> np.ndarray:
        d = self._scratch_data
        d.qpos[:] = base_data.qpos[:]
        d.qvel[:] = 0.0
        d.ctrl[:] = base_data.ctrl[:]
        for idx, q_val in enumerate(target_q):
            d.qpos[self.qpos_ids[idx]] = q_val
        mujoco.mj_forward(self.model, d)
        for _ in range(settle_steps):
            for idx, q_val in enumerate(target_q):
                err = q_val - float(d.qpos[self.qpos_ids[idx]])
                d.ctrl[self.act_ids[idx]] = 35.0 * err
            mujoco.mj_step(self.model, d)
        return d.site_xpos[self.site_id].copy()

    def compute_closed_loop_jacobian(self, data: mujoco.MjData, eps: float = 0.015) -> np.ndarray:
        J = np.zeros((3, 4), dtype=np.float64)

        self.jacp.fill(0.0)
        mujoco.mj_jacSite(self.model, data, self.jacp, None, self.site_id)
        chassis_dof = int(self.model.joint("chassis").dofadr.item())
        J[:, 0] = self.jacp[:, chassis_dof]

        q0 = [float(data.qpos[qid]) for qid in self.qpos_ids]
        for col in range(1, 4):
            lo, hi = self.limits[col]
            q_plus = list(q0)
            q_minus = list(q0)
            qp = min(hi, q0[col] + eps)
            qm = max(lo, q0[col] - eps)
            denom = qp - qm
            if denom < 1e-6:
                continue
            q_plus[col] = qp
            q_minus[col] = qm
            pos_plus = self._eval_closed_loop_tip(data, q_plus)
            pos_minus = self._eval_closed_loop_tip(data, q_minus)
            J[:, col] = (pos_plus - pos_minus) / denom

        return J

    def compute_step(
        self,
        data: mujoco.MjData,
        target_xyz: np.ndarray,
        current_targets: dict[str, float] | None = None,
        max_cart_step: float = 0.010,
        max_joint_step: float = 0.012,
    ) -> tuple[dict[str, float], float]:
        """Compute one trapezoidal-capped DLS IK step toward target_xyz."""
        curr_xyz = self.get_bucket_pos(data)
        err_vec = np.asarray(target_xyz, dtype=np.float64) - curr_xyz
        err_norm = float(np.linalg.norm(err_vec))

        if err_norm > max_cart_step:
            dx = err_vec * (max_cart_step / err_norm)
        else:
            dx = err_vec

        J = self.compute_closed_loop_jacobian(data)

        # Column weighting balances chassis rad (~5.5 m/rad) vs piston m (~0.2 m/m)
        W = np.diag([0.55, 1.0, 1.0, 1.0])
        Jw = J @ W
        JJT = Jw @ Jw.T + (self.damping ** 2) * np.eye(3)
        dq = W @ (Jw.T @ np.linalg.solve(JJT, dx))
        dq = np.clip(dq, -max_joint_step, max_joint_step)

        next_targets = {}
        for i, name in enumerate(self.names):
            base_q = float(data.qpos[self.qpos_ids[i]])
            lo, hi = self.limits[i]
            next_targets[name] = float(np.clip(base_q + dq[i], lo, hi))

        return next_targets, err_norm


if __name__ == "__main__":
    m = mujoco.MjModel.from_xml_path("model/excavator/excavator_flat.xml")
    d = mujoco.MjData(m)
    for _ in range(20):
        mujoco.mj_step(m, d)

    ik = ExcavatorJacobianIK(m)
    start_xyz = ik.get_bucket_pos(d)
    goal_xyz = start_xyz + np.array([-0.40, 0.35, -0.35])
    print(f"Start bucket_tip: {np.round(start_xyz, 3)}")
    print(f"Goal  bucket_tip: {np.round(goal_xyz, 3)}")

    act_ids = {m.actuator(i).name: i for i in range(m.nu)}
    targets = {name: float(d.qpos[ik.qpos_ids[i]]) for i, name in enumerate(ik.names)}

    for step in range(1200):
        if step % 5 == 0:
            targets, err = ik.compute_step(d, goal_xyz, current_targets=targets)
        for i, name in enumerate(ik.names):
            q_curr = float(d.qpos[ik.qpos_ids[i]])
            d.ctrl[act_ids[name]] = 18.0 * (targets[name] - q_curr)
        mujoco.mj_step(m, d)

    end_xyz = ik.get_bucket_pos(d)
    print(f"Final bucket_tip: {np.round(end_xyz, 3)} | Residual error: {np.linalg.norm(goal_xyz - end_xyz):.4f} m")
