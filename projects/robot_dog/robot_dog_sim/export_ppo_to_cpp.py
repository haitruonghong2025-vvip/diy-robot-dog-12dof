import os
import sys
if sys.platform == "win32":
    for _d in (sys.prefix, os.path.join(sys.prefix, "Scripts")):
        if os.path.isdir(_d):
            os.add_dll_directory(_d)

import numpy as np
import torch
from stable_baselines3 import PPO


def format_array_1d(name: str, arr: np.ndarray) -> str:
    vals = ", ".join(f"{v:.7f}f" for v in arr.flatten())
    return f"static const float {name}[{arr.size}] = {{{vals}}};\n"


def format_array_2d(name: str, mat: np.ndarray) -> str:
    # mat co kich thuoc (out_dim, in_dim) trong PyTorch Linear
    rows, cols = mat.shape
    lines = [f"static const float {name}[{rows}][{cols}] = {{"]
    for r in range(rows):
        row_str = ", ".join(f"{v:.7f}f" for v in mat[r])
        lines.append(f"  {{{row_str}}},")
    lines.append("};\n")
    return "\n".join(lines)


def main():
    sim_dir = os.path.dirname(__file__)
    ppo_path = os.path.join(sim_dir, "robot_dog_ppo.zip")
    out_h = os.path.abspath(os.path.join(sim_dir, "..", "robot_dog_firmware", "include", "rl_policy.h"))

    model = PPO.load(ppo_path, device="cpu")
    policy = model.policy

    # Trich xuat 3 lop mang no-ron cua Actor (49 -> 64 -> 64 -> 12)
    l0 = policy.mlp_extractor.policy_net[0]
    l2 = policy.mlp_extractor.policy_net[2]
    l_out = policy.action_net

    w0 = l0.weight.detach().cpu().numpy()
    b0 = l0.bias.detach().cpu().numpy()
    w1 = l2.weight.detach().cpu().numpy()
    b1 = l2.bias.detach().cpu().numpy()
    w2 = l_out.weight.detach().cpu().numpy()
    b2 = l_out.bias.detach().cpu().numpy()

    in_dim = w0.shape[1]
    h1_dim = w0.shape[0]
    h2_dim = w1.shape[0]
    out_dim = w2.shape[0]

    os.makedirs(os.path.dirname(out_h), exist_ok=True)
    with open(out_h, "w", encoding="utf-8") as f:
        f.write("#pragma once\n#include <math.h>\n\n")
        f.write("// File tu dong sinh boi robot_dog_sim/export_ppo_to_cpp.py\n")
        f.write(f"// Kien truc mang AI: {in_dim} -> {h1_dim} (tanh) -> {h2_dim} (tanh) -> {out_dim}\n\n")
        f.write(format_array_2d("RL_W0", w0))
        f.write(format_array_1d("RL_B0", b0))
        f.write(format_array_2d("RL_W1", w1))
        f.write(format_array_1d("RL_B1", b1))
        f.write(format_array_2d("RL_W2", w2))
        f.write(format_array_1d("RL_B2", b2))

        f.write(f"""
// Chay suy luan AI tren ESP32-S3: nhan obs[{in_dim}] -> tra ve action[{out_dim}] trong [-1, 1]
inline void rl_predict(const float obs[{in_dim}], float out_action[{out_dim}]) {{
    float h1[{h1_dim}];
    float h2[{h2_dim}];

    // Lop 1: {in_dim} -> {h1_dim} + tanh
    for (int i = 0; i < {h1_dim}; ++i) {{
        float s = RL_B0[i];
        for (int j = 0; j < {in_dim}; ++j) s += RL_W0[i][j] * obs[j];
        h1[i] = tanhf(s);
    }}
    // Lop 2: {h1_dim} -> {h2_dim} + tanh
    for (int i = 0; i < {h2_dim}; ++i) {{
        float s = RL_B1[i];
        for (int j = 0; j < {h1_dim}; ++j) s += RL_W1[i][j] * h1[j];
        h2[i] = tanhf(s);
    }}
    // Lop ra: {h2_dim} -> {out_dim} (kep trong [-1, 1])
    for (int i = 0; i < {out_dim}; ++i) {{
        float s = RL_B2[i];
        for (int j = 0; j < {h2_dim}; ++j) s += RL_W2[i][j] * h2[j];
        if (s < -1.0f) s = -1.0f;
        if (s >  1.0f) s =  1.0f;
        out_action[i] = s;
    }}
}}
""")

    # Kiem tra doi chieu do chinh xac voi PyTorch/SB3
    test_obs = np.zeros((1, in_dim), dtype=np.float32)
    sb3_act, _ = model.predict(test_obs, deterministic=True)
    h1 = np.tanh(w0 @ test_obs[0] + b0)
    h2 = np.tanh(w1 @ h1 + b1)
    manual_act = np.clip(w2 @ h2 + b2, -1.0, 1.0)
    max_err = float(np.max(np.abs(sb3_act[0] - manual_act)))

    size_kb = os.path.getsize(out_h) / 1024.0
    print(f"Da xuat thanh cong: {out_h} ({size_kb:.1f} KB)")
    print(f"Kien truc: {in_dim} -> {h1_dim} -> {h2_dim} -> {out_dim} | Sai so toi da vs SB3: {max_err:.2e}")


if __name__ == "__main__":
    main()
