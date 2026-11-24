# -*- coding: utf-8 -*-
"""
=============================================================================
灵巧手 5 自由度运动学完整演练与功能验证
Example Usage: Forward Kinematics, Inverse Kinematics & Hardware Bridging
=============================================================================
"""

import os
import sys

# 自动将工程根目录与当前模块加入 Python 搜索路径，防止跨目录运行时找不到模块
CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
for p in (CURRENT_DIR, PROJECT_ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np
from hand_kinematics import DexterousHand5DoF


def main():
    print("=" * 70)
    print("      低自由度灵巧手 (3指5自由度) 运动学解算演示与测试程序")
    print("=" * 70)

    # 1. 初始化模型
    hand = DexterousHand5DoF(k_mid=1.0, k_tip=0.8)

    # -------------------------------------------------------------------------
    # 测试 1: 张手姿态 (Zero Position / Open Hand)
    # -------------------------------------------------------------------------
    print("\n[测试 1] 张手状态 (所有驱动关节均为 0 度):")
    q_zero = [0.0, 0.0, 0.0, 0.0, 0.0]  # [L_wave, L_bend, M_bend, R_wave, R_bend]
    res_zero = hand.forward_kinematics(q_zero, in_degrees=True)

    for finger, pos in res_zero['tips'].items():
        print(f"  * {finger.capitalize():5s} 指尖坐标: X={pos[0]*1000:+6.2f} mm, "
              f"Y={pos[1]*1000:+6.2f} mm, Z={pos[2]*1000:+6.2f} mm")

    # -------------------------------------------------------------------------
    # 测试 2: 对捏抓取姿态 (Pinch / Grasp Pose)
    # -------------------------------------------------------------------------
    print("\n[测试 2] 抓取姿态 (左右指向内侧摆 15 度, 三指弯曲 45 度):")
    q_grasp_deg = [-15.0, 45.0, 45.0, 15.0, 45.0]
    res_grasp = hand.forward_kinematics(q_grasp_deg, in_degrees=True)

    for finger, pos in res_grasp['tips'].items():
        print(f"  * {finger.capitalize():5s} 指尖坐标: X={pos[0]*1000:+6.2f} mm, "
              f"Y={pos[1]*1000:+6.2f} mm, Z={pos[2]*1000:+6.2f} mm")

    tip_L = res_grasp['tips']['left']
    tip_M = res_grasp['tips']['mid']
    tip_R = res_grasp['tips']['right']
    dist_LM = np.linalg.norm(tip_L - tip_M) * 1000.0
    dist_RM = np.linalg.norm(tip_R - tip_M) * 1000.0
    print(f"  >> 左-中 指尖空间开距: {dist_LM:.1f} mm")
    print(f"  >> 右-中 指尖空间开距: {dist_RM:.1f} mm")

    # -------------------------------------------------------------------------
    # 测试 3: 逆运动学求解 (Inverse Kinematics, IK)
    # -------------------------------------------------------------------------
    print("\n[测试 3] 逆运动学求解 (给定空间目标点, 反求 5 关节所需角度):")
    # 假设机械手想去抓取某个目标球表面, 左指尖期望触碰点为:
    target_left = np.array([0.026, -0.005, 0.200])  # 单位: 米
    target_mid  = np.array([0.009, -0.025, 0.198])
    target_right= np.array([-0.045, -0.010, 0.198])

    print(f"  目标左指尖位置: {[round(float(x)*1000, 1) for x in target_left]} mm")
    sol_L, ok_L, err_L = hand.ik_left_finger(target_left, in_degrees=True)
    print(f"  -> 解算结果: 侧摆 = {sol_L[0]:.2f}°, 弯曲 = {sol_L[1]:.2f}° "
          f"| 状态: {'成功' if ok_L else '超限'} | 残差: {err_L*1000:.3f} mm")

    print(f"  目标中指尖位置: {[round(float(x)*1000, 1) for x in target_mid]} mm")
    sol_M, ok_M, err_M = hand.ik_mid_finger(target_mid, in_degrees=True)
    print(f"  -> 解算结果: 弯曲 = {sol_M:.2f}° | 状态: {'成功' if ok_M else '超限'} | 残差: {err_M*1000:.3f} mm")

    print(f"  目标右指尖位置: {[round(float(x)*1000, 1) for x in target_right]} mm")
    sol_R, ok_R, err_R = hand.ik_right_finger(target_right, in_degrees=True)
    print(f"  -> 解算结果: 侧摆 = {sol_R[0]:.2f}°, 弯曲 = {sol_R[1]:.2f}° "
          f"| 状态: {'成功' if ok_R else '超限'} | 残差: {err_R*1000:.3f} mm")

    # -------------------------------------------------------------------------
    # 测试 4: 雅可比矩阵 (速度与力映射)
    # -------------------------------------------------------------------------
    print("\n[测试 4] 雅可比矩阵验证 (用于力控或笛卡尔速度驱动):")
    J_left = hand.jacobian_finger('left', [np.deg2rad(sol_L[0]), np.deg2rad(sol_L[1])])
    print(f"  左指当前位姿雅可比矩阵 J (3x2):\n{np.round(J_left, 4)}")

    # -------------------------------------------------------------------------
    # 测试 5: 硬件协议桥接 (打包为 USB 下发帧数据)
    # -------------------------------------------------------------------------
    print("\n[测试 5] 硬件协议转换 (生成可直接发给 low_master 的 targets 数组):")
    targets_payload = hand.angles_to_targets_array(
        left_bend_deg=sol_L[1],
        mid_bend_deg=sol_M,
        right_bend_deg=sol_R[1],
        left_wave_deg=sol_L[0],
        right_wave_deg=sol_R[0]
    )
    print(f"  -> 对应 CMD_TARGET_CTRL (11B) 的 targets 数组 (单位 0.01 度):")
    print(f"     targets = {targets_payload}")
    print(f"     [J1_Bend={targets_payload[0]}, J2_Bend={targets_payload[1]}, "
          f"J3_Bend={targets_payload[2]}, J4_Wave={targets_payload[3]}, J5_Wave={targets_payload[4]}]")

    # -------------------------------------------------------------------------
    # 测试 6: 绘制 3D 骨骼形态与空间目标点
    # -------------------------------------------------------------------------
    output_png = os.path.join(CURRENT_DIR, "hand_pose_3d.png")
    targets_dict = {'left': target_left, 'mid': target_mid, 'right': target_right}
    q_solved_rad = [np.deg2rad(sol_L[0]), np.deg2rad(sol_L[1]), np.deg2rad(sol_M),
                    np.deg2rad(sol_R[0]), np.deg2rad(sol_R[1])]
    hand.plot_hand_3d(q=q_solved_rad, targets=targets_dict, save_path=output_png, show=False)

    print("\n" + "=" * 70)
    print(f"  [SUCCESS] 运动学全链路验证完成！3D 渲染图已保存至:\n  {output_png}")
    print("=" * 70)


if __name__ == "__main__":
    main()
