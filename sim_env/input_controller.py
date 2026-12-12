import threading
import time
from pathlib import Path
from typing import Callable, Optional

import numpy as np


def _quat_rotate_inverse(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    q_vec = np.array([x, y, z], dtype=np.float64)
    a = v * (2.0 * w * w - 1.0)
    b = np.cross(q_vec, v) * w * 2.0
    c = q_vec * np.dot(q_vec, v) * 2.0
    return a - b + c


class GamepadController:
    """后台手柄轮询器（基于 pygame.joystick），未安装 pygame 或未连接手柄时静默安全降级。"""

    def __init__(
        self,
        on_vel: Callable[[float, float, float], None],
        on_mode: Callable[[str], None],
        on_status: Callable[[str], None],
        deadzone: float = 0.12,
        poll_hz: float = 50.0,
    ):
        self.on_vel = on_vel
        self.on_mode = on_mode
        self.on_status = on_status
        self.deadzone = deadzone
        self.poll_dt = 1.0 / max(10.0, poll_hz)
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()

    def _apply_deadzone(self, val: float) -> float:
        if abs(val) < self.deadzone:
            return 0.0
        sign = 1.0 if val > 0 else -1.0
        return sign * (abs(val) - self.deadzone) / (1.0 - self.deadzone)

    def _run(self):
        try:
            import pygame
        except ImportError:
            self.on_status("未安装 pygame（仅键盘可用）")
            return

        try:
            pygame.init()
            pygame.joystick.init()
        except Exception as exc:
            self.on_status(f"手柄初始化失败: {exc}")
            return

        joy = None
        prev_buttons = {}
        btn_mode_map = {
            0: "stand",     # A
            1: "sit_down",  # B
            2: "greet",     # X
            3: "jump",      # Y
            4: "teleop",    # LB
            5: "estop",     # RB
        }

        while not self._stop_event.is_set():
            try:
                pygame.event.pump()
                count = pygame.joystick.get_count()
                if count == 0:
                    if joy is not None:
                        joy = None
                        prev_buttons.clear()
                        self.on_vel(0.0, 0.0, 0.0)
                    self.on_status("未检测到手柄（等待接入）")
                    time.sleep(0.5)
                    continue

                if joy is None:
                    joy = pygame.joystick.Joystick(0)
                    joy.init()
                    self.on_status(f"已连接: {joy.get_name()}")

                # 左摇杆 Y/X -> vx/vy，右摇杆 X (轴 2 或 3) -> wz
                num_axes = joy.get_numaxes()
                raw_lx = joy.get_axis(0) if num_axes > 0 else 0.0
                raw_ly = joy.get_axis(1) if num_axes > 1 else 0.0
                raw_rx = joy.get_axis(2) if num_axes > 2 else 0.0
                if num_axes > 3 and abs(raw_rx) < 0.01:
                    raw_rx = joy.get_axis(3)

                vx = self._apply_deadzone(-raw_ly) * 0.8
                vy = self._apply_deadzone(-raw_lx) * 0.35
                wz = self._apply_deadzone(-raw_rx) * 0.8
                self.on_vel(vx, vy, wz)

                # 边沿触发功能按键
                num_btns = joy.get_numbuttons()
                for idx, mode_key in btn_mode_map.items():
                    if idx < num_btns:
                        pressed = bool(joy.get_button(idx))
                        if pressed and not prev_buttons.get(idx, False):
                            self.on_mode(mode_key)
                        prev_buttons[idx] = pressed
            except Exception:
                joy = None
                self.on_vel(0.0, 0.0, 0.0)
                self.on_status("手柄读取异常，正在重连...")
                time.sleep(0.5)
                continue

            time.sleep(self.poll_dt)

        try:
            pygame.quit()
        except Exception:
            pass


class RLPolicyController:
    """
    RL 策略推理接口（与 rl_train/zsl1_gym_env.py 的 45 维观测空间与 12 维动作空间完全对齐）。
    支持加载 Stable-Baselines3 PPO 模型；未找到模型或未安装依赖时安全降级。
    """

    def __init__(self, stand_q: np.ndarray, action_scale: float = 0.35, control_dt: float = 0.02):
        self.stand_q = np.asarray(stand_q, dtype=np.float64).copy()
        self.action_scale = float(action_scale)
        self.control_dt = float(control_dt)
        self.model = None
        self.model_path: Optional[Path] = None
        self.last_action = np.zeros(12, dtype=np.float32)
        self.last_target_q = self.stand_q.copy()
        self._last_infer_time = -1.0

    @property
    def is_loaded(self) -> bool:
        return self.model is not None

    def reset(self):
        self.last_action.fill(0.0)
        self.last_target_q = self.stand_q.copy()
        self._last_infer_time = -1.0

    def find_latest_checkpoint(self, checkpoints_dir: Path) -> Optional[Path]:
        if not checkpoints_dir.exists():
            return None
        zips = sorted(checkpoints_dir.glob("*.zip"), key=lambda p: p.stat().st_mtime, reverse=True)
        return zips[0] if zips else None

    def load(self, model_path: Optional[Path] = None) -> tuple[bool, str]:
        if model_path is None:
            default_dir = Path(__file__).resolve().parent / "rl_train" / "checkpoints"
            model_path = self.find_latest_checkpoint(default_dir)
        if model_path is None or not Path(model_path).exists():
            self.model = None
            return False, "未找到 PPO 模型 (.zip)，请先在 rl_train/checkpoints 放入模型"

        try:
            from stable_baselines3 import PPO
        except ImportError:
            self.model = None
            return False, "未安装 stable_baselines3，无法加载 PPO 模型"

        try:
            self.model = PPO.load(str(model_path), device="cpu")
            self.model_path = Path(model_path)
            self.reset()
            return True, f"已加载策略: {self.model_path.name}"
        except Exception as exc:
            self.model = None
            return False, f"模型加载失败: {exc}"

    def compute_target_q(
        self,
        sim_time: float,
        quat: np.ndarray,
        body_gyro: np.ndarray,
        cmd_vel: np.ndarray,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> np.ndarray:
        if self.model is None:
            return self.stand_q.copy()

        # 按 control_dt (默认 50Hz) 执行一次策略推理，期间保持目标角
        if self._last_infer_time >= 0.0 and (sim_time - self._last_infer_time) < self.control_dt - 1e-6:
            return self.last_target_q.copy()

        projected_gravity = _quat_rotate_inverse(quat, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        obs = np.concatenate([
            body_gyro * 0.25,
            projected_gravity,
            np.asarray(cmd_vel, dtype=np.float64),
            (q - self.stand_q),
            dq * 0.05,
            self.last_action.astype(np.float64),
        ]).astype(np.float32)

        action, _ = self.model.predict(obs, deterministic=True)
        action = np.clip(np.asarray(action, dtype=np.float32).reshape(12), -1.0, 1.0)
        self.last_action = action.copy()
        self.last_target_q = self.stand_q + self.action_scale * action.astype(np.float64)
        self._last_infer_time = sim_time
        return self.last_target_q.copy()
