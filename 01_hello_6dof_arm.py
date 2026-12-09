"""
第 1 个串联机械臂验证脚本：6 自由度经典串联机械臂（Puma560）正逆运动学 + 轨迹规划 + 3D 仿真

运行方式（在 VS Code 中直接点击右上角 ▶ 运行按钮即可）：
- 默认会计算正逆运动学、规划一条平滑轨迹、保存关节曲线图，并在浏览器中打开 3D 机械臂动画。
- 如只想在终端快速验证（不弹出浏览器和图表窗口），可运行：
    python 01_hello_6dof_arm.py --no-gui
"""

import argparse
import os
import time
import numpy as np
import matplotlib

import roboticstoolbox as rtb
from spatialmath import SE3


def main(no_gui: bool = False):
    if no_gui:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # 1. 加载经典 6 自由度串联机械臂模型（Puma560，本地自带完整 3D 外观，无需联网）
    robot = rtb.models.Puma560()
    print("=" * 55)
    print("已加载 6 自由度串联机械臂模型：Puma560")
    print(robot)
    print("=" * 55)

    # 2. 正运动学（FK）：使用标准工作姿态 qn（6 个关节角，单位：弧度），求末端空间位姿
    q_start = robot.qn
    T_start = robot.fkine(q_start)
    print(f"\n[正运动学] 起始关节角 (deg): {np.round(np.rad2deg(q_start), 2)}")
    print(f"[正运动学] 起始末端坐标 (m) : {np.round(T_start.t, 4)}")

    # 3. 逆运动学（IK）：在基座标系下让末端平移 (+0.05, +0.25, -0.15) m，反解目标关节角
    T_target = SE3.Trans(0.05, 0.25, -0.15) * T_start* SE3.Rx(np.deg2rad(25))
    sol = robot.ikine_LM(T_target, q0=q_start)
    if not sol.success:
        raise RuntimeError(f"逆运动学求解失败：{sol.reason}")

    q_target = sol.q
    T_check = robot.fkine(q_target)
    pos_err_mm = np.linalg.norm(T_check.t - T_target.t) * 1000.0

    print(f"\n[逆运动学] 目标末端坐标 (m) : {np.round(T_target.t, 4)}")
    print(f"[逆运动学] 求解关节角 (deg) : {np.round(np.rad2deg(q_target), 2)}")
    print(f"[逆运动学] 正解回代位置误差 : {pos_err_mm:.6f} mm")

    # 4. 关节空间平滑轨迹规划（五次多项式插值，起止速度和加速度均为 0）
    steps = 80
    traj = rtb.jtraj(q_start, q_target, steps)

    # 绘制并保存 6 个关节的角度变化曲线
    out_img = os.path.join(os.path.dirname(os.path.abspath(__file__)), "puma560_joint_trajectory.png")
    fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    t_axis = np.linspace(0, 2.0, steps)
    for i in range(6):
        axes[0].plot(t_axis, np.rad2deg(traj.q[:, i]), label=f"Joint {i + 1}")
        axes[1].plot(t_axis, np.rad2deg(traj.qd[:, i]), label=f"Joint {i + 1}")

    axes[0].set_ylabel("Angle (deg)")
    axes[0].set_title("Puma560 6-DOF Serial Arm - Joint Trajectory & Velocity")
    axes[0].grid(True, linestyle="--", alpha=0.5)
    axes[0].legend(loc="upper right", ncol=3, fontsize=8)

    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Angular Velocity (deg/s)")
    axes[1].grid(True, linestyle="--", alpha=0.5)

    plt.tight_layout()
    plt.savefig(out_img, dpi=150)
    print(f"\n[轨迹规划] 已保存关节曲线图：{out_img}")

    if no_gui:
        print("\n[--no-gui 模式] 环境与算法验证全部通过！")
        return

    # 5. 在浏览器中启动 Swift 3D 实时仿真动画
    import swift

    print("\n[3D 仿真] 正在启动浏览器 3D 仿真（播放完后可按 Ctrl+C 结束）...")
    env = swift.Swift()
    env.launch(realtime=True)
    robot.q = q_start
    env.add(robot)

    # 往返演示 2 轮，方便观察机械臂平滑运动
    for _ in range(2):
        for q in traj.q:
            robot.q = q
            env.step(0.025)
        time.sleep(0.4)
        for q in traj.q[::-1]:
            robot.q = q
            env.step(0.025)
        time.sleep(0.4)

    plt.show()
    env.hold()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Puma560 6 自由度串联机械臂入门演示")
    parser.add_argument("--no-gui", action="store_true", help="仅验证计算与出图，不弹出窗口和浏览器")
    args = parser.parse_args()
    main(no_gui=args.no_gui)
