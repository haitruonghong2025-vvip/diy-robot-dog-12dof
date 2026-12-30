import os
import sys
if sys.platform == "win32":
    for _d in (sys.prefix, os.path.join(sys.prefix, "Scripts")):
        if os.path.isdir(_d):
            os.add_dll_directory(_d)
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces


class RobotDogWalkEnv(gym.Env):
    """Gymnasium environment for the 12-DOF DIY PVC Robot Dog in MuJoCo."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(self, xml_path: str | None = None, render_mode: str | None = None):
        super().__init__()
        if xml_path is None:
            xml_path = os.path.join(os.path.dirname(__file__), "robot_dog.xml")
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.render_mode = render_mode
        self._renderer = None

        self.home_ctrl = self.model.keyframe("home").ctrl.copy()
        self.action_scale = np.array([0.25, 0.45, 0.50] * 4, dtype=np.float32)

        # 12 actuators in [-1, 1]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(12,), dtype=np.float32)
        # obs: z(1) + quat(4) + linvel(3) + angvel(3) + qpos_rel(12) + qvel(12) + prev_act(12) = 47
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(47,), dtype=np.float32)

        self.dt_control = 0.02  # 50 Hz policy
        self.n_substeps = int(round(self.dt_control / self.model.opt.timestep))
        self.max_steps = 500  # 10 seconds per episode
        self.step_count = 0
        self.prev_action = np.zeros(12, dtype=np.float32)

    def _get_obs(self) -> np.ndarray:
        z = np.array([self.data.qpos[2]], dtype=np.float32)
        quat = self.data.qpos[3:7].astype(np.float32)
        linvel = self.data.qvel[0:3].astype(np.float32)
        angvel = self.data.qvel[3:6].astype(np.float32)
        qpos_rel = (self.data.qpos[7:19] - self.home_ctrl).astype(np.float32)
        qvel = (self.data.qvel[6:18] * 0.1).astype(np.float32)
        return np.concatenate([z, quat, linvel, angvel, qpos_rel, qvel, self.prev_action])

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        # Small domain randomization on initial joint angles
        if self.np_random is not None:
            self.data.qpos[7:19] += self.np_random.uniform(-0.03, 0.03, size=12)
        mujoco.mj_forward(self.model, self.data)
        self.step_count = 0
        self.prev_action = np.zeros(12, dtype=np.float32)
        return self._get_obs(), {}

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0).astype(np.float32)
        target_ctrl = self.home_ctrl + action * self.action_scale
        self.data.ctrl[:] = np.clip(
            target_ctrl,
            self.model.actuator_ctrlrange[:, 0],
            self.model.actuator_ctrlrange[:, 1],
        )

        x_before = float(self.data.qpos[0])
        for _ in range(self.n_substeps):
            mujoco.mj_step(self.model, self.data)
        x_after = float(self.data.qpos[0])

        self.step_count += 1
        vx = (x_after - x_before) / self.dt_control
        z = float(self.data.qpos[2])

        # Uprightness from body z-axis (mat[8] in 3x3 rotation matrix)
        rot_mat = np.zeros(9)
        mujoco.mju_quat2Mat(rot_mat, self.data.qpos[3:7])
        upright = float(rot_mat[8])

        # Reward shaping
        forward_rew = 2.0 * vx
        upright_rew = 0.5 * upright
        alive_rew = 0.2
        ctrl_cost = 0.01 * float(np.sum(np.square(action - self.prev_action)))
        lateral_cost = 0.2 * abs(float(self.data.qvel[1]))
        reward = forward_rew + upright_rew + alive_rew - ctrl_cost - lateral_cost

        terminated = bool(z < 0.08 or upright < 0.45)
        truncated = bool(self.step_count >= self.max_steps)

        self.prev_action = action
        return self._get_obs(), reward, terminated, truncated, {"vx": vx, "z": z}

    def render(self):
        if self.render_mode == "rgb_array":
            if self._renderer is None:
                self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self._renderer.update_scene(self.data, camera=-1)
            return self._renderer.render()
        return None

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
