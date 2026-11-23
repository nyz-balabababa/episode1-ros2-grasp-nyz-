"""Physics-only Episode1 backend: joint targets drive actuators, objects stay dynamic."""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
from pathlib import Path
import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 7))
ACTION_NAMES = (*JOINT_NAMES, "gripper_opening")
SCHEMA = "episode1.urdf.absolute_rad_gripper01.v1"


class Simulation:
    def __init__(self, scene, fps=30, image_size=224):
        self.model = mujoco.MjModel.from_xml_path(str(Path(scene).resolve()))
        self.data = mujoco.MjData(self.model)
        self.fps, self.image_size = fps, image_size
        self.substeps = round(1 / fps / self.model.opt.timestep)
        if abs(self.substeps * self.model.opt.timestep - 1 / fps) > 1e-8:
            # Use an exact integer number of physics steps per servo tick.
            self.model.opt.timestep = 1 / (fps * self.substeps)
        self.lower = self.model.jnt_range[:6, 0].copy()
        self.upper = self.model.jnt_range[:6, 1].copy()
        self.tcp_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        self.object_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "object")
        self.object_qadr = self.model.jnt_qposadr[self.model.body_jntadr[self.object_id]]
        self.renderer = None
        self.last_target = np.zeros(7)
        self.held_steps = 0
        self.reset()

    def ik(self, position, rotation=None, seed=None):
        scratch = mujoco.MjData(self.model)
        rotation = np.diag([1., -1., -1.]) if rotation is None else np.asarray(rotation)
        def error(q):
            scratch.qpos[:6] = q
            mujoco.mj_forward(self.model, scratch)
            current = scratch.site_xmat[self.tcp_id].reshape(3, 3)
            return np.r_[scratch.site_xpos[self.tcp_id] - position,
                         .12 * Rotation.from_matrix(rotation @ current.T).as_rotvec()]
        starts = [np.clip(seed if seed is not None else self.data.qpos[:6], self.lower + 1e-6, self.upper - 1e-6)]
        starts += [np.array([0, -.5, .5, 1.5, 0, 1.5]), np.array([0, .5, -.5, 3., 0, 3.])]
        best = None
        for start in starts:
            result = least_squares(error, start, bounds=(self.lower + 1e-6, self.upper - 1e-6), max_nfev=150)
            if best is None or np.linalg.norm(result.fun) < np.linalg.norm(best.fun):
                best = result
            if np.linalg.norm(result.fun) < 1e-5:
                break
        if np.linalg.norm(best.fun) > .004:
            raise ValueError(f"Unreachable pose: residual={np.linalg.norm(best.fun):.5f}, xyz={position}")
        return best.x

    def reset(self, seed=0):
        rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.model, self.data)
        self.object_xy = np.array([.24, 0]) + rng.uniform([-.025, -.04], [.025, .04])
        self.data.qpos[self.object_qadr:self.object_qadr + 3] = [*self.object_xy, .015]
        self.data.qpos[self.object_qadr + 3:self.object_qadr + 7] = [1, 0, 0, 0]
        self.data.qpos[:6] = self.ik([.22, -.08, .19])
        self.data.qpos[6:8] = .03
        self.data.ctrl[:6] = self.data.qpos[:6]
        self.data.ctrl[6:] = .03
        mujoco.mj_forward(self.model, self.data)
        self.last_target = self.state()
        self.held_steps = 0
        return self.state()

    def state(self):
        return np.r_[self.data.qpos[:6], np.mean(self.data.qpos[6:8]) / .03].copy()

    def step(self, target):
        target = np.asarray(target, dtype=float)
        if target.shape != (7,) or not np.isfinite(target).all():
            raise ValueError("Action must contain six finite radians and a normalized gripper opening")
        if np.any(target[:6] < self.lower) or np.any(target[:6] > self.upper) or not 0 <= target[6] <= 1:
            raise ValueError("Action exceeds Episode1 joint/gripper limits")
        # Simulation limits only; calibrated hardware limits must be separately verified.
        max_change = np.r_[np.full(6, 1.2), 2.] / self.fps
        limited = self.last_target + np.clip(target - self.last_target, -max_change, max_change)
        self.data.ctrl[:6] = limited[:6]
        self.data.ctrl[6:] = limited[6] * .03
        self.last_target = limited
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
        if not np.isfinite(self.data.qpos).all():
            raise RuntimeError("Physics state diverged")
        if self.object_height > .075 and self.finger_contacts() == {"left_pad", "right_pad"}:
            self.held_steps += 1
        else:
            self.held_steps = 0
        return self.state()

    def hold(self):
        # Freeze at measured joint angles, not at the end of a stale action chunk.
        q = self.state()
        # Preserve the gripper command: replacing it with the measured opening
        # would remove contact force and drop a held object during an inference gap.
        q[6] = self.last_target[6]
        self.last_target = q.copy()
        return self.step(q)

    @property
    def object_height(self):
        return float(self.data.xpos[self.object_id, 2])

    @property
    def success(self):
        return self.held_steps >= self.fps

    def finger_contacts(self):
        result = set()
        for c in self.data.contact[:self.data.ncon]:
            names = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, int(i)) for i in (c.geom1, c.geom2)}
            if "object_geom" in names:
                result |= names & {"left_pad", "right_pad"}
        return result

    def image(self, camera="front"):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, height=self.image_size, width=self.image_size)
        self.renderer.update_scene(self.data, camera=camera)
        return self.renderer.render().copy()

    def close(self):
        if self.renderer:
            self.renderer.close()
            self.renderer = None


def expert_trajectory(sim, support_height=0.):
    """Privileged IK demonstrator for DATA COLLECTION ONLY, never a VLA fallback.

    Uses object ground truth. Learned policy receives only cameras/state/language.
    Targets are sampled at servo rate; the simulated object is moved only by contacts.
    """
    q = sim.state()
    x, y = sim.object_xy
    waypoints = [([x, y, .12], 1., 2.), ([x, y, .022], 1., 2.),
                 ([x, y, .022], 0., 1.5), ([x, y, .14], 0., 2.5), ([x, y, .14], 0., 1.5)]
    for xyz, grip, seconds in waypoints:
        end = np.r_[sim.ik(np.asarray(xyz) + (0., 0., support_height), seed=q[:6]), grip]
        for alpha in np.linspace(0, 1, round(seconds * sim.fps), endpoint=False):
            weight = alpha * alpha * (3 - 2 * alpha)
            yield q + weight * (end - q)
        q = end
    yield q
