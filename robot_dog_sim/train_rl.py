import argparse
import os
import sys
if sys.platform == "win32":
    for _d in (sys.prefix, os.path.join(sys.prefix, "Scripts")):
        if os.path.isdir(_d):
            os.add_dll_directory(_d)
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from env import RobotDogWalkEnv


def main():
    parser = argparse.ArgumentParser(description="Huấn luyện AI (PPO) cho Robot Dog 12-DOF")
    parser.add_argument("--timesteps", type=int, default=100_000, help="Tổng số bước huấn luyện")
    parser.add_argument("--n-envs", type=int, default=4, help="Số môi trường chạy song song")
    args = parser.parse_args()

    out_dir = os.path.dirname(__file__)
    # Tạo 4 môi trường mô phỏng chạy song song trên CPU
    vec_env = DummyVecEnv([lambda: RobotDogWalkEnv() for _ in range(args.n_envs)])

    # Khởi tạo thuật toán PPO với mạng nơ-ron MLP
    model = PPO(
        "MlpPolicy",
        vec_env,
        verbose=1,
        learning_rate=3e-4,
        n_steps=1024,
        batch_size=256,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
    )
    print(f"Bắt đầu train PPO cho Robot Dog 12-DOF ({args.timesteps} bước)...")
    model.learn(total_timesteps=args.timesteps)

    save_path = os.path.join(out_dir, "robot_dog_ppo")
    model.save(save_path)
    print(f"Đã lưu mô hình AI vào {save_path}.zip")


if __name__ == "__main__":
    main()
