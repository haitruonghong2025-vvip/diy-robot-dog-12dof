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
    parser = argparse.ArgumentParser(description="Train PPO RL policy for DIY Robot Dog 12-DOF")
    parser.add_argument("--timesteps", type=int, default=100_000, help="Total RL training timesteps")
    parser.add_argument("--n-envs", type=int, default=4, help="Parallel environments")
    args = parser.parse_args()

    out_dir = os.path.dirname(__file__)
    vec_env = DummyVecEnv([lambda: RobotDogWalkEnv() for _ in range(args.n_envs)])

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
    print(f"Training PPO on DIY Robot Dog 12-DOF for {args.timesteps} timesteps...")
    model.learn(total_timesteps=args.timesteps)

    save_path = os.path.join(out_dir, "robot_dog_ppo")
    model.save(save_path)
    print(f"Saved trained policy to {save_path}.zip")


if __name__ == "__main__":
    main()
