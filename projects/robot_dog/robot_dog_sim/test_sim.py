import argparse
import os
import sys
if sys.platform == "win32":
    for _d in (sys.prefix, os.path.join(sys.prefix, "Scripts")):
        if os.path.isdir(_d):
            os.add_dll_directory(_d)
import time
import numpy as np
import mujoco
import mujoco.viewer

L1 = 0.080  # Femur 8 cm
L2 = 0.100  # Tibia 10 cm


def leg_ik(x: float, z: float) -> tuple[float, float]:
    """Giải Động học ngược 2 bậc tự do: đầu vào (x tiến, z xuống < 0) -> góc (hip_pitch, knee)."""
    d2 = np.clip(x * x + z * z, 0.04**2, (L1 + L2 - 0.005) ** 2)
    # Góc gập gối (< 0 để đầu gối gập về phía trước)
    cos_k = np.clip((d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2), -0.999, 0.999)
    knee = -np.arccos(cos_k)
    # Góc hông = alpha (độ nghiêng đường d) + beta (bù góc gập gối)
    alpha = np.arctan2(-x, -z)
    beta = np.arctan2(L2 * np.sin(-knee), L1 + L2 * np.cos(-knee))
    hip_pitch = alpha + beta
    return float(hip_pitch), float(knee)


def trot_ctrl(t: float, speed_x: float = 0.032, step_h: float = 0.025, freq: float = 2.2) -> np.ndarray:
    """Tính góc 12 servo cho dáng đi Trot tiến thẳng (+X) tại thời điểm t."""
    ctrl = np.zeros(12, dtype=np.float64)
    if t < 0.4:
        # 0.4s đầu: đứng yên ổn định tại độ cao -145mm
        hp, kn = leg_ik(0.0, -0.145)
        for leg in range(4):
            ctrl[leg * 3 + 1] = hp
            ctrl[leg * 3 + 2] = kn
        return ctrl

    phase_base = (t - 0.4) * freq
    # Cặp chân chéo: FL(0) & RR(3) cùng pha 0.0; FR(1) & RL(2) lệch nửa chu kỳ 0.5
    offsets = [0.0, 0.5, 0.5, 0.0]
    for leg, off in enumerate(offsets):
        p = (phase_base + off) % 1.0
        if p < 0.5:
            # Pha nhấc chân (Swing): đưa bàn chân từ sau ra trước và nhấc cao hình sin
            u = p / 0.5
            fx = speed_x * (2.0 * u - 1.0)
            fz = -0.145 + step_h * np.sin(np.pi * u)
        else:
            # Pha chống đất (Stance): đẩy mặt đất từ trước ra sau để thân tiến tới
            u = (p - 0.5) / 0.5
            fx = speed_x * (1.0 - 2.0 * u)
            fz = -0.145
        hp, kn = leg_ik(fx, fz)
        ctrl[leg * 3 + 0] = 0.0
        ctrl[leg * 3 + 1] = hp
        ctrl[leg * 3 + 2] = kn
    return ctrl


def run_headless_smoke(model, data, steps=1500):
    mujoco.mj_resetDataKeyframe(model, data, 0)
    for i in range(steps):
        t = i * model.opt.timestep
        data.ctrl[:] = trot_ctrl(t)
        mujoco.mj_step(model, data)
    print(f"Headless trot test OK (3.0s): final trunk x={data.qpos[0]:+.3f}m, y={data.qpos[1]:+.3f}m, z={data.qpos[2]:.3f}m")


def run_viewer(model, data, use_ppo=False):
    ppo_path = os.path.join(os.path.dirname(__file__), "robot_dog_ppo.zip")
    if use_ppo and os.path.exists(ppo_path):
        from stable_baselines3 import PPO
        from env import RobotDogWalkEnv
        ppo_model = PPO.load(ppo_path)
        env = RobotDogWalkEnv()
        obs, _ = env.reset()
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = env.model.body("trunk").id
            viewer.cam.distance = 0.65
            while viewer.is_running():
                t0 = time.time()
                action, _ = ppo_model.predict(obs, deterministic=True)
                obs, _, term, trunc, _ = env.step(action)
                if term or trunc:
                    obs, _ = env.reset()
                viewer.sync()
                dt = env.dt_control - (time.time() - t0)
                if dt > 0:
                    time.sleep(dt)
        return

    mujoco.mj_resetDataKeyframe(model, data, 0)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = model.body("trunk").id
        viewer.cam.distance = 0.65
        while viewer.is_running():
            t0 = time.time()
            data.ctrl[:] = trot_ctrl(data.time)
            mujoco.mj_step(model, data)
            viewer.sync()
            dt = model.opt.timestep - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--ppo", action="store_true", help="Run trained PPO policy in viewer")
    args = parser.parse_args()

    xml_path = os.path.join(os.path.dirname(__file__), "robot_dog.xml")
    m = mujoco.MjModel.from_xml_path(xml_path)
    d = mujoco.MjData(m)
    if args.headless:
        run_headless_smoke(m, d)
    else:
        run_viewer(m, d, use_ppo=args.ppo)
