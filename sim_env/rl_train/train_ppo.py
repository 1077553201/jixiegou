import argparse
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import SubprocVecEnv, DummyVecEnv
from zsl1_gym_env import Zsl1LocomotionEnv

CKPT_DIR = Path(__file__).resolve().parent / "checkpoints"
CKPT_DIR.mkdir(parents=True, exist_ok=True)


def make_env(rank: int):
    def _init():
        env = Zsl1LocomotionEnv()
        env.reset(seed=100 + rank)
        return env
    return _init


def export_policy_to_onnx(model: PPO, onnx_path: Path):
    """导出纯策略网络至 ONNX（可直接部署到真机 RK3588S NPU 或 CPU 0-6 实时推理）"""
    policy = model.policy.to("cpu")
    policy.eval()

    class ActorWrapper(torch.nn.Module):
        def __init__(self, sb3_policy):
            super().__init__()
            self.mlp_extractor = sb3_policy.mlp_extractor
            self.action_net = sb3_policy.action_net

        def forward(self, obs):
            latent_pi, _ = self.mlp_extractor(obs)
            return torch.tanh(self.action_net(latent_pi))

    wrapper = ActorWrapper(policy)
    dummy_obs = torch.zeros((1, 45), dtype=torch.float32)
    torch.onnx.export(
        wrapper,
        dummy_obs,
        str(onnx_path),
        input_names=["obs"],
        output_names=["action"],
        opset_version=14,
    )
    print(f"ONNX 策略模型已导出至: {onnx_path}")


def main():
    parser = argparse.ArgumentParser(description="智身 ZSL-1 PPO 强化学习训练")
    parser.add_argument("--steps", type=int, default=500_000, help="总训练步数")
    parser.add_argument("--envs", type=int, default=4, help="并行仿真环境数量")
    args = parser.parse_args()

    vec_env = SubprocVecEnv([make_env(i) for i in range(args.envs)]) if args.envs > 1 else DummyVecEnv([make_env(0)])

    model = PPO(
        "MlpPolicy",
        vec_env,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=256,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.005,
        policy_kwargs=dict(net_arch=[256, 256, 128]),
        verbose=1,
    )

    print(f"开始训练 ZSL-1 步态策略（目标步数: {args.steps}）...")
    model.learn(total_timesteps=args.steps)

    zip_path = CKPT_DIR / "zsl1_ppo_latest.zip"
    model.save(str(zip_path))
    print(f"SB3 权重已保存: {zip_path}")

    export_policy_to_onnx(model, CKPT_DIR / "zsl1_policy.onnx")
    vec_env.close()


if __name__ == "__main__":
    main()
