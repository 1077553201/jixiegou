import sys
from pathlib import Path
import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

SIM_ENV_DIR = Path(__file__).resolve().parent.parent
if str(SIM_ENV_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_ENV_DIR))

from view_zsl1 import JOINT_ORDER, STAND_Q, build_mujoco_model, reset_robot


class Zsl1LocomotionEnv(gym.Env):
    """
    智身 ZSL-1 四足机器人 Gymnasium 强化学习训练环境
    观测空间 (45维):
      [0:3]   机体角速度 (wx, wy, wz)
      [3:6]   机体坐标系下的重力投影向量 (gx, gy, gz)
      [6:9]   目标速度指令 (vx_cmd, vy_cmd, wz_cmd)
      [9:21]  12 关节相对基准站姿的角度偏差 (q - STAND_Q)
      [21:33] 12 关节角速度 (dq)
      [33:45] 上一步动作 (last_action)
    动作空间 (12维):
      [-1, 1] 归一化关节目标偏移，缩放 0.35 rad 后叠加至 STAND_Q
    """

    metadata = {"render_modes": ["human"]}

    def __init__(self, control_dt: float = 0.02, max_episode_steps: int = 1000):
        super().__init__()
        self.model = build_mujoco_model()
        self.data = mujoco.MjData(self.model)

        self.sim_dt = float(self.model.opt.timestep)
        self.decimation = max(1, int(round(control_dt / self.sim_dt)))
        self.max_steps = max_episode_steps
        self.step_count = 0

        self.joint_qpos_ids = [
            self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jn)]
            for jn in JOINT_ORDER
        ]
        self.joint_dof_ids = [
            self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jn)]
            for jn in JOINT_ORDER
        ]

        self.action_scale = 0.35
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(12,), dtype=np.float32)
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(45,), dtype=np.float32)

        self.cmd_vel = np.array([0.4, 0.0, 0.0], dtype=np.float32)  # 默认目标: 0.4 m/s 前进
        self.last_action = np.zeros(12, dtype=np.float32)

    def _quat_rotate_inverse(self, q, v):
        w, x, y, z = q
        q_vec = np.array([x, y, z], dtype=np.float64)
        a = v * (2.0 * w * w - 1.0)
        b = np.cross(q_vec, v) * w * 2.0
        c = q_vec * np.dot(q_vec, v) * 2.0
        return a - b + c

    def _get_obs(self) -> np.ndarray:
        quat = self.data.qpos[3:7]
        body_gyro = self.data.qvel[3:6]
        projected_gravity = self._quat_rotate_inverse(quat, np.array([0.0, 0.0, -1.0]))

        q = np.array([self.data.qpos[i] for i in self.joint_qpos_ids], dtype=np.float64)
        dq = np.array([self.data.qvel[i] for i in self.joint_dof_ids], dtype=np.float64)

        obs = np.concatenate([
            body_gyro * 0.25,
            projected_gravity,
            self.cmd_vel,
            (q - STAND_Q),
            dq * 0.05,
            self.last_action,
        ]).astype(np.float32)
        return obs

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        reset_robot(self.model, self.data)
        self.step_count = 0
        self.last_action.fill(0.0)

        # 随机采样训练指令 (vx ∈ [0.0, 0.8], vy ∈ [-0.2, 0.2], wz ∈ [-0.5, 0.5])
        if options and "cmd_vel" in options:
            self.cmd_vel = np.array(options["cmd_vel"], dtype=np.float32)
        else:
            self.cmd_vel = np.array([
                self.np_random.uniform(0.0, 0.8),
                self.np_random.uniform(-0.2, 0.2),
                self.np_random.uniform(-0.5, 0.5),
            ], dtype=np.float32)

        return self._get_obs(), {}

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0).astype(np.float32)
        target_q = STAND_Q + self.action_scale * action

        for _ in range(self.decimation):
            self.data.ctrl[:] = target_q
            mujoco.mj_step(self.model, self.data)

        self.step_count += 1
        obs = self._get_obs()

        # 计算机体局部线速度
        quat = self.data.qpos[3:7]
        world_lin_vel = self.data.qvel[0:3]
        body_lin_vel = self._quat_rotate_inverse(quat, world_lin_vel)
        body_ang_vel = self.data.qvel[3:6]
        projected_gravity = obs[3:6]

        # 奖励函数设计：速度跟踪 + 姿态平稳 + 动作平滑 + 能量惩罚
        lin_vel_error = np.sum((body_lin_vel[:2] - self.cmd_vel[:2]) ** 2)
        ang_vel_error = (body_ang_vel[2] - self.cmd_vel[2]) ** 2

        r_track_lin = 2.0 * np.exp(-lin_vel_error / 0.25)
        r_track_ang = 1.0 * np.exp(-ang_vel_error / 0.25)
        r_upright = -2.5 * np.sum(projected_gravity[:2] ** 2)
        r_height = -5.0 * (float(self.data.qpos[2]) - 0.31) ** 2
        r_action_rate = -0.02 * np.sum((action - self.last_action) ** 2)
        r_torque = -1e-4 * np.sum(self.data.actuator_force ** 2)

        reward = float(r_track_lin + r_track_ang + r_upright + r_height + r_action_rate + r_torque)
        self.last_action = action.copy()

        # 摔倒检测（机身过低或倾角过大）
        fallen = (float(self.data.qpos[2]) < 0.14) or (projected_gravity[2] > -0.5)
        terminated = bool(fallen)
        truncated = bool(self.step_count >= self.max_steps)

        if fallen:
            reward -= 10.0

        info = {
            "body_vel": body_lin_vel.tolist(),
            "height": float(self.data.qpos[2]),
        }
        return obs, reward, terminated, truncated, info
