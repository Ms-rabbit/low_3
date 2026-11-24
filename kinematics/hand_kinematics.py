# -*- coding: utf-8 -*-
"""
=============================================================================
低自由度三指灵巧手 (3-Finger 5-DoF) 运动学解算模块
Dexterous Hand Kinematics: Forward Kinematics (FK) & Inverse Kinematics (IK)
=============================================================================

机械结构说明:
- 手指分布:
  * 左指 (Left Finger, J1 Bend + J4 Wave): 2 自由度
  * 中指 (Mid Finger,  J2 Bend):          1 自由度 (对向布置, 专司对捏/抓取)
  * 右指 (Right Finger, J3 Bend + J5 Wave): 2 自由度
  * 总主动驱动自由度: 5 自由度
- 闭环传动机制:
  每根手指内部弯曲通过四杆联动机构驱动, 电机驱动近节指骨弯曲时, 中节与远节受机械
  连杆强约束联动。因此运动学上近节角度与中节、远节之间满足解析耦合关系:
    q_mid = k_mid * q_prox
    q_tip = k_tip * q_prox
"""

import numpy as np
from scipy.optimize import minimize
from typing import Dict, List, Tuple, Optional, Union
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D


def rot_x(theta: float) -> np.ndarray:
    """绕 X 轴旋转齐次变换矩阵 (4x4)"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [1.0, 0.0, 0.0, 0.0],
        [0.0,   c,  -s, 0.0],
        [0.0,   s,   c, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=float)


def rot_y(theta: float) -> np.ndarray:
    """绕 Y 轴旋转齐次变换矩阵 (4x4)"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [  c, 0.0,   s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [ -s, 0.0,   c, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=float)


def rot_z(theta: float) -> np.ndarray:
    """绕 Z 轴旋转齐次变换矩阵 (4x4)"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [  c,  -s, 0.0, 0.0],
        [  s,   c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=float)


def trans(xyz: Union[List[float], np.ndarray]) -> np.ndarray:
    """平移齐次变换矩阵 (4x4)"""
    T = np.eye(4, dtype=float)
    T[0:3, 3] = xyz
    return T


class DexterousHand5DoF:
    """
    3指5自由度灵巧手运动学解算核心类
    """

    def __init__(self, k_mid: float = 1.0, k_tip: float = 0.8):
        """
        初始化灵巧手机何参数 (直接提取自 3f-URDF.urdf 文件)
        :param k_mid: 近节与中节指骨连杆联动比例 (默认 1.0)
        :param k_tip: 近节与远节指骨连杆联动比例 (默认 0.8)
        """
        self.k_mid = k_mid
        self.k_tip = k_tip

        # -------------------------------------------------------------
        # 1. 左指结构参数 (Left Finger, J1 Bend + J4 Wave)
        # -------------------------------------------------------------
        self.L_base_wave = trans([0.0337, 0.014581, 0.0125])
        self.L_wave_prox = trans([0.0003, 0.0155, 0.1075])
        self.L_prox_mid  = trans([-0.01, -0.034649, 0.040888])
        self.L_mid_tip   = trans([0.0004, -0.018991, 0.022449])
        self.L_tip_end   = trans([0.0088, -0.015, 0.015])  # 指尖接触面质心偏移

        # -------------------------------------------------------------
        # 2. 右指结构参数 (Right Finger, J3 Bend + J5 Wave)
        # -------------------------------------------------------------
        self.R_base_wave = trans([-0.03462, 0.014862, 0.0125])
        self.R_wave_prox = trans([0.0012198, 0.015218, 0.10764])
        self.R_prox_mid  = trans([-0.01, -0.034068, 0.040465])
        self.R_mid_tip   = trans([0.0004, -0.019539, 0.022764])
        self.R_tip_end   = trans([-0.0088, -0.015, 0.015])

        # -------------------------------------------------------------
        # 3. 中指结构参数 (Middle Finger, J2 Bend, 对向固定布局)
        # -------------------------------------------------------------
        self.M_base_prox = trans([-0.0003, -0.058919, 0.11986])
        self.M_prox_mid  = trans([0.01, 0.033879, 0.040758])
        self.M_mid_tip   = trans([-0.0004, 0.019433, 0.022855])
        self.M_tip_end   = trans([0.0, 0.015, 0.015])

        # -------------------------------------------------------------
        # 4. 各驱动关节的运动学极限 (弧度 rad 与 角度 deg)
        # -------------------------------------------------------------
        self.joint_limits_rad = {
            'left_wave':  (-np.pi / 2, 0.0),       # -90° ~ 0° (向手心/外侧摆)
            'left_bend':  (0.0, np.deg2rad(70)),   # 0° ~ 70° (弯曲抓取)
            'mid_bend':   (0.0, np.deg2rad(70)),   # 0° ~ 70° (中指弯曲抓取)
            'right_wave': (0.0, np.pi / 2),        # 0° ~ 90° (对称侧摆)
            'right_bend': (0.0, np.deg2rad(70)),   # 0° ~ 70° (弯曲抓取)
        }

    # =========================================================================
    # 正运动学 (Forward Kinematics, FK)
    # =========================================================================

    def fk_left_finger(self, q_wave: float, q_bend: float) -> Tuple[np.ndarray, np.ndarray]:
        """
        左指正运动学
        :param q_wave: 侧摆角 (rad)
        :param q_bend: 弯曲主动角 (rad, 正值代表弯曲)
        :return: (指尖 3D 坐标 [x, y, z], 关节骨骼节点坐标列表 [5, 3])
        """
        # 1. 侧摆关节 (绕 Z 轴)
        T0 = self.L_base_wave @ rot_z(q_wave)
        p_wave = T0[:3, 3]

        # 2. 近节指骨 (绕 X 轴弯曲, URDF 坐标系下向内弯曲为负)
        T1 = T0 @ self.L_wave_prox @ rot_x(-q_bend)
        p_prox = T1[:3, 3]

        # 3. 中节指骨 (四杆联动耦合)
        T2 = T1 @ self.L_prox_mid @ rot_x(q_bend * self.k_mid)
        p_mid = T2[:3, 3]

        # 4. 末节指骨 (四杆联动耦合)
        T3 = T2 @ self.L_mid_tip @ rot_x(q_bend * self.k_tip)
        p_tip_joint = T3[:3, 3]

        # 5. 指尖接触面
        T4 = T3 @ self.L_tip_end
        p_tip = T4[:3, 3]

        skeleton = np.array([self.L_base_wave[:3, 3], p_wave, p_prox, p_mid, p_tip_joint, p_tip])
        return p_tip, skeleton

    def fk_right_finger(self, q_wave: float, q_bend: float) -> Tuple[np.ndarray, np.ndarray]:
        """
        右指正运动学
        :param q_wave: 侧摆角 (rad)
        :param q_bend: 弯曲主动角 (rad)
        :return: (指尖 3D 坐标 [x, y, z], 关节骨骼节点坐标列表 [5, 3])
        """
        T0 = self.R_base_wave @ rot_z(q_wave)
        p_wave = T0[:3, 3]

        T1 = T0 @ self.R_wave_prox @ rot_x(-q_bend)
        p_prox = T1[:3, 3]

        T2 = T1 @ self.R_prox_mid @ rot_x(q_bend * self.k_mid)
        p_mid = T2[:3, 3]

        T3 = T2 @ self.R_mid_tip @ rot_x(q_bend * self.k_tip)
        p_tip_joint = T3[:3, 3]

        T4 = T3 @ self.R_tip_end
        p_tip = T4[:3, 3]

        skeleton = np.array([self.R_base_wave[:3, 3], p_wave, p_prox, p_mid, p_tip_joint, p_tip])
        return p_tip, skeleton

    def fk_mid_finger(self, q_bend: float) -> Tuple[np.ndarray, np.ndarray]:
        """
        中指正运动学 (无侧摆, 1 自由度)
        :param q_bend: 弯曲主动角 (rad)
        :return: (指尖 3D 坐标 [x, y, z], 关节骨骼节点坐标列表 [4, 3])
        """
        # 中指对向布置, 近节绕 X 轴正向弯曲
        T0 = self.M_base_prox @ rot_x(q_bend)
        p_prox = T0[:3, 3]

        T1 = T0 @ self.M_prox_mid @ rot_x(-q_bend * self.k_mid)
        p_mid = T1[:3, 3]

        T2 = T1 @ self.M_mid_tip @ rot_x(-q_bend * self.k_tip)
        p_tip_joint = T2[:3, 3]

        T3 = T2 @ self.M_tip_end
        p_tip = T3[:3, 3]

        skeleton = np.array([self.M_base_prox[:3, 3], p_prox, p_mid, p_tip_joint, p_tip])
        return p_tip, skeleton

    def forward_kinematics(self,
                           q: Union[List[float], np.ndarray, Dict[str, float]],
                           in_degrees: bool = False) -> Dict[str, Union[Dict[str, np.ndarray], Dict[str, np.ndarray]]]:
        """
        整手 5 自由度正运动学求解
        :param q: 5 关节角度, 可以是列表 [q_L_wave, q_L_bend, q_M_bend, q_R_wave, q_R_bend]
                  或字典 {'left_wave': ..., 'left_bend': ..., ...}
        :param in_degrees: 输入角度单位是否为度数 (True=度, False=弧度)
        :return: 包含 3 个指尖坐标与骨骼点云的字典
        """
        if isinstance(q, dict):
            q_lw = q['left_wave']
            q_lb = q['left_bend']
            q_mb = q['mid_bend']
            q_rw = q['right_wave']
            q_rb = q['right_bend']
        else:
            q_lw, q_lb, q_mb, q_rw, q_rb = q

        if in_degrees:
            q_lw = np.deg2rad(q_lw)
            q_lb = np.deg2rad(q_lb)
            q_mb = np.deg2rad(q_mb)
            q_rw = np.deg2rad(q_rw)
            q_rb = np.deg2rad(q_rb)

        p_L, sk_L = self.fk_left_finger(q_lw, q_lb)
        p_R, sk_R = self.fk_right_finger(q_rw, q_rb)
        p_M, sk_M = self.fk_mid_finger(q_mb)

        return {
            'tips': {
                'left': p_L,
                'mid': p_M,
                'right': p_R
            },
            'skeletons': {
                'left': sk_L,
                'mid': sk_M,
                'right': sk_R
            }
        }

    # =========================================================================
    # 逆运动学 (Inverse Kinematics, IK)
    # =========================================================================

    def ik_left_finger(self,
                       target_pos: Union[List[float], np.ndarray],
                       init_q: Optional[List[float]] = None,
                       in_degrees: bool = False) -> Tuple[np.ndarray, bool, float]:
        """
        左指逆运动学 (2 自由度求解: 侧摆 + 弯曲)
        :param target_pos: 目标指尖 3D 空间坐标 [X, Y, Z] (米)
        :param init_q: 优化初值 [q_wave, q_bend]
        :param in_degrees: 返回角度是否以度数表示
        :return: (求解角度 [q_wave, q_bend], 是否成功 bool, 末端位置误差 norm (m))
        """
        target = np.array(target_pos, dtype=float)
        b_wave = self.joint_limits_rad['left_wave']
        b_bend = self.joint_limits_rad['left_bend']

        def cost(x):
            tip, _ = self.fk_left_finger(x[0], x[1])
            return float(np.sum((tip - target) ** 2))

        x0 = [-0.1, 0.3] if init_q is None else [init_q[0], init_q[1]]
        res = minimize(cost, x0, bounds=[b_wave, b_bend], method='L-BFGS-B', tol=1e-8)
        tip_solved, _ = self.fk_left_finger(res.x[0], res.x[1])
        err = float(np.linalg.norm(tip_solved - target))
        success = res.success and (err < 0.005)  # 误差小于 5mm 视作成功到达

        sol = np.rad2deg(res.x) if in_degrees else res.x
        return sol, success, err

    def ik_right_finger(self,
                        target_pos: Union[List[float], np.ndarray],
                        init_q: Optional[List[float]] = None,
                        in_degrees: bool = False) -> Tuple[np.ndarray, bool, float]:
        """
        右指逆运动学 (2 自由度求解)
        """
        target = np.array(target_pos, dtype=float)
        b_wave = self.joint_limits_rad['right_wave']
        b_bend = self.joint_limits_rad['right_bend']

        def cost(x):
            tip, _ = self.fk_right_finger(x[0], x[1])
            return float(np.sum((tip - target) ** 2))

        x0 = [0.1, 0.3] if init_q is None else [init_q[0], init_q[1]]
        res = minimize(cost, x0, bounds=[b_wave, b_bend], method='L-BFGS-B', tol=1e-8)
        tip_solved, _ = self.fk_right_finger(res.x[0], res.x[1])
        err = float(np.linalg.norm(tip_solved - target))
        success = res.success and (err < 0.005)

        sol = np.rad2deg(res.x) if in_degrees else res.x
        return sol, success, err

    def ik_mid_finger(self,
                      target_pos: Union[List[float], np.ndarray],
                      init_q: Optional[float] = None,
                      in_degrees: bool = False) -> Tuple[float, bool, float]:
        """
        中指逆运动学 (1 自由度求解: 弯曲)
        """
        target = np.array(target_pos, dtype=float)
        b_bend = self.joint_limits_rad['mid_bend']

        def cost(x):
            tip, _ = self.fk_mid_finger(x[0])
            return float(np.sum((tip - target) ** 2))

        x0 = [0.3] if init_q is None else [init_q]
        res = minimize(cost, x0, bounds=[b_bend], method='L-BFGS-B', tol=1e-8)
        tip_solved, _ = self.fk_mid_finger(res.x[0])
        err = float(np.linalg.norm(tip_solved - target))
        success = res.success and (err < 0.005)

        sol = float(np.rad2deg(res.x[0])) if in_degrees else float(res.x[0])
        return sol, success, err

    # =========================================================================
    # 雅可比矩阵 (Jacobian Matrix, 用于速度与力控)
    # =========================================================================

    def jacobian_finger(self, finger_name: str, q_joint: List[float]) -> np.ndarray:
        """
        计算指尖笛卡尔速度与关节角速度的雅可比矩阵 J: v = J * q_dot
        采用高精度中心差分数值法计算 (J 大小为 3 x N)
        """
        eps = 1e-6
        if finger_name == 'left':
            fk = lambda x: self.fk_left_finger(x[0], x[1])[0]
        elif finger_name == 'right':
            fk = lambda x: self.fk_right_finger(x[0], x[1])[0]
        elif finger_name == 'mid':
            fk = lambda x: self.fk_mid_finger(x[0])[0]
        else:
            raise ValueError(f"Unknown finger: {finger_name}")

        q0 = np.array(q_joint, dtype=float)
        n = len(q0)
        J = np.zeros((3, n), dtype=float)

        for i in range(n):
            q_plus = q0.copy()
            q_minus = q0.copy()
            q_plus[i] += eps
            q_minus[i] -= eps
            J[:, i] = (fk(q_plus) - fk(q_minus)) / (2.0 * eps)

        return J

    # =========================================================================
    # 软硬件通信桥接 (将运动学角度转换为物理板卡数据帧)
    # =========================================================================

    def angles_to_targets_array(self,
                                left_bend_deg: float,
                                mid_bend_deg: float,
                                right_bend_deg: float,
                                left_wave_deg: float,
                                right_wave_deg: float) -> List[int]:
        """
        将 5 关节角度转换为对应 low_master USB 协议的 CMD_TARGET_CTRL (11 字节) targets 数组
        协议规定:
          J1~J3 为弯曲关节, J4~J5 为侧摆关节
          单位: 0.01 度 (例如 35.00 度下发 3500)
        """
        # 注意: 左指侧摆在运动学中为负值, 在物理电机中需要根据标定转换为正转行程
        t0 = int(round(left_bend_deg * 100.0))
        t1 = int(round(mid_bend_deg * 100.0))
        t2 = int(round(right_bend_deg * 100.0))
        t3 = int(round(abs(left_wave_deg) * 100.0))   # J4: Left wave (绝对值角度)
        t4 = int(round(abs(right_wave_deg) * 100.0))  # J5: Right wave
        return [t0, t1, t2, t3, t4]

    def feedback_array_to_angles(self, cur_p_raw: List[int]) -> Dict[str, float]:
        """
        将主控板回传的 cur_p[5] (单位 0.01 度) 解析为运动学度数字典
        """
        return {
            'left_bend':  cur_p_raw[0] / 100.0,
            'mid_bend':   cur_p_raw[1] / 100.0,
            'right_bend': cur_p_raw[2] / 100.0,
            'left_wave': -abs(cur_p_raw[3] / 100.0),  # 左侧摆向外定义为负
            'right_wave': abs(cur_p_raw[4] / 100.0)
        }

    # =========================================================================
    # 3D 可视化绘图方法
    # =========================================================================

    def plot_hand_3d(self,
                     q: Optional[List[float]] = None,
                     targets: Optional[Dict[str, np.ndarray]] = None,
                     save_path: Optional[str] = None,
                     show: bool = True):
        """
        绘制整只手的三维骨骼与空间指尖姿态
        """
        if q is None:
            q = [0.0, 0.0, 0.0, 0.0, 0.0]

        res = self.forward_kinematics(q, in_degrees=False)
        skeletons = res['skeletons']
        tips = res['tips']

        fig = plt.figure(figsize=(9, 8))
        ax = fig.add_subplot(111, projection='3d')

        # 颜色配置
        colors = {'left': '#e74c3c', 'mid': '#2ecc71', 'right': '#3498db'}

        # 绘制手掌基座
        base_x = [self.L_base_wave[0, 3], self.M_base_prox[0, 3], self.R_base_wave[0, 3], self.L_base_wave[0, 3]]
        base_y = [self.L_base_wave[1, 3], self.M_base_prox[1, 3], self.R_base_wave[1, 3], self.L_base_wave[1, 3]]
        base_z = [self.L_base_wave[2, 3], self.M_base_prox[2, 3], self.R_base_wave[2, 3], self.L_base_wave[2, 3]]
        ax.plot(base_x, base_y, base_z, 'k--', linewidth=1.5, label='Palm Base')

        # 绘制三根手指
        for name, sk in skeletons.items():
            c = colors[name]
            ax.plot(sk[:, 0], sk[:, 1], sk[:, 2], color=c, linewidth=3.5, label=f'{name.capitalize()} Finger')
            ax.scatter(sk[:, 0], sk[:, 1], sk[:, 2], color=c, s=40)
            # 标示指尖
            tip = tips[name]
            ax.scatter([tip[0]], [tip[1]], [tip[2]], color='gold', s=120, edgecolors='black', zorder=10)

        # 绘制目标点 (如果提供了 IK 目标)
        if targets is not None:
            for name, tgt in targets.items():
                ax.scatter([tgt[0]], [tgt[1]], [tgt[2]], color='magenta', marker='x', s=140, linewidth=3,
                           label=f'{name.capitalize()} Target' if name == 'left' else "")

        ax.set_title("3-Finger 5-DoF Dexterous Hand 3D Pose", fontsize=14, fontweight='bold')
        ax.set_xlabel("X (m, Lateral)")
        ax.set_ylabel("Y (m, Sagittal)")
        ax.set_zlabel("Z (m, Height)")

        # 统一比例尺以防止视觉拉伸变形
        ax.set_xlim([-0.08, 0.08])
        ax.set_ylim([-0.08, 0.05])
        ax.set_zlim([0.0, 0.23])
        ax.view_init(elev=20, azim=45)
        ax.legend(loc='upper right')
        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=200)
            print(f"Figure saved to: {save_path}")

        if show:
            plt.show()
        else:
            plt.close()
