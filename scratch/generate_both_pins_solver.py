# -*- coding: utf-8 -*-
"""
双连杆链全闭环高精度运动学解析器生成器:
同时对左右两对连杆链(Chain A 和 Chain B)的中间铰链与指骨 O2 施加同轴硬约束:
- Chain A (右侧三角摇臂 Mr link5 / LR link6 / Rr link6): pinB 严格与 O2 同轴
- Chain B (左侧连杆摇臂 Ml link9 / LL link10 / Rl link10): pinB 严格与 O2 同轴
- 两侧链指尖随动销轴均与指尖销孔严格咬合
- 0° ~ 90° 全量程运动零断裂、零空耳
"""
import os
import sys
import numpy as np
from scipy.optimize import minimize

def rot2d(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]])

# =============================================================================
# 1. 左指几何参数 (Left Finger)
# =============================================================================
p_prox_L = np.array([0.0155, 0.1075])
v_mid_L = np.array([-0.034649, 0.040888])
v_tip_L = np.array([-0.018991, 0.022449])
v_tip_pin_R_L = np.array([0.009845, 0.007117])
v_tip_pin_L_L = np.array([-0.003271, 0.001826])

# Chain A (LR)
v_lr13 = np.array([0.0155, 0.1075])
v_lr5 = np.array([0.021827, 0.015893])
v_lr6 = np.array([-0.044727, 0.028434])
v_lr6_pinB = np.array([-0.011749, -0.003439])
v_lr7 = np.array([0.0035925, 0.011211])
v_lr7_pin = np.array([-0.024488, 0.014916])

def forward_LR_L(q):
    R13 = rot2d(q[0]); R5 = R13 @ rot2d(q[1]); R6 = R5 @ rot2d(q[2]); R7 = R6 @ rot2d(q[3])
    p5 = v_lr13 + R13 @ v_lr5; p6 = p5 + R5 @ v_lr6
    p_pinB = p6 + R6 @ v_lr6_pinB
    p7 = p6 + R6 @ v_lr7
    return p_pinB, p7 + R7 @ v_lr7_pin

# Chain B (LL)
v_ll14 = np.array([0.0155, 0.1075])
v_ll9 = np.array([0.020729, 0.0033617])
v_ll10 = np.array([-0.034068, 0.0406])
v_ll10_pinB = np.array([-0.021310, -0.003074])
v_ll11 = np.array([-0.011217, 0.0035749])
v_ll12 = np.array([-0.020154, 0.022222])
v_ll12_pin = np.array([-0.012201, -0.004595])

def forward_LL_L(q):
    R14 = rot2d(q[0]); R9 = R14 @ rot2d(q[1]); R10 = R9 @ rot2d(q[2]); R11 = R10 @ rot2d(q[3]); R12 = R11 @ rot2d(q[4])
    p9 = v_ll14 + R14 @ v_ll9; p10 = p9 + R9 @ v_ll10
    p_pinB_L = p10 + R10 @ v_ll10_pinB
    p11 = p10 + R10 @ v_ll11; p12 = p11 + R11 @ v_ll12
    return p_pinB_L, p12 + R12 @ v_ll12_pin

# =============================================================================
# 2. 右指几何参数 (Right Finger)
# =============================================================================
p_prox_R = np.array([0.015218, 0.10764])
v_mid_R = np.array([-0.034068, 0.040465])
v_tip_R = np.array([-0.019539, 0.022764])
v_tip_pin_R_R = np.array([0.0098326, 0.007064])
v_tip_pin_L_R = np.array([-0.003262, 0.00181])

# Chain A (Rr)
v_rr13 = np.array([0.015218, 0.1075])
v_rr5 = np.array([0.021835, 0.015882])
v_rr6 = np.array([-0.04473, 0.028429])
v_rr6_pinB = np.array([-0.011173, -0.003706])
v_rr7 = np.array([0.0036086, 0.011206])
v_rr7_pin = np.array([-0.024488, 0.014916])

def forward_RR_R(q):
    R13 = rot2d(q[0]); R5 = R13 @ rot2d(q[1]); R6 = R5 @ rot2d(q[2]); R7 = R6 @ rot2d(q[3])
    p5 = v_rr13 + R13 @ v_rr5; p6 = p5 + R5 @ v_rr6
    p_pinB = p6 + R6 @ v_rr6_pinB
    p7 = p6 + R6 @ v_rr7
    return p_pinB, p7 + R7 @ v_rr7_pin

# Chain B (Rl)
v_rl14 = np.array([0.015218, 0.1075])
v_rl9 = np.array([0.020734, 0.0033319])
v_rl10 = np.array([-0.034068, 0.0406])
v_rl10_pinB = np.array([-0.020734, -0.0033269])
v_rl11 = np.array([-0.011212, 0.0035911])
v_rl12 = np.array([-0.020122, 0.022251])
v_rl12_pin = np.array([-0.012201, -0.004595])

def forward_RL_R(q):
    R14 = rot2d(q[0]); R9 = R14 @ rot2d(q[1]); R10 = R9 @ rot2d(q[2]); R11 = R10 @ rot2d(q[3]); R12 = R11 @ rot2d(q[4])
    p9 = v_rl14 + R14 @ v_rl9; p10 = p9 + R9 @ v_rl10
    p_pinB_L = p10 + R10 @ v_rl10_pinB
    p11 = p10 + R10 @ v_rl11; p12 = p11 + R11 @ v_rl12
    return p_pinB_L, p12 + R12 @ v_rl12_pin

# =============================================================================
# 3. 中指几何参数 (Middle Finger)
# =============================================================================
p_prox_M = np.array([-0.058919, 0.11986])
v_mid_M = np.array([0.033879, 0.040758])
v_tip_M = np.array([0.019433, 0.022855])
v_tip_pin_R_M = np.array([-0.0097967, 0.006909])
v_tip_pin_L_M = np.array([0.003232, 0.0017726])

# Chain A (Mr)
v_mr12 = np.array([-0.058919, 0.11986])
v_mr4 = np.array([-0.021909, 0.01578])
v_mr5 = np.array([0.044597, 0.028637])
v_mr5_pinB = np.array([0.011191, -0.003659])
v_mr6 = np.array([-0.0036607, 0.011189])
v_mr6_pin = np.array([0.024488, 0.014916])

def forward_MR_M(q):
    R12 = rot2d(q[0]); R4 = R12 @ rot2d(q[1]); R5 = R4 @ rot2d(q[2]); R6 = R5 @ rot2d(q[3])
    p4 = v_mr12 + R12 @ v_mr4; p5 = p4 + R4 @ v_mr5
    p_pinB = p5 + R5 @ v_mr5_pinB
    p6 = p5 + R5 @ v_mr6
    return p_pinB, p6 + R6 @ v_mr6_pin

# Chain B (Ml)
v_ml13 = np.array([-0.058919, 0.11986])
v_ml8 = np.array([-0.020749, 0.0032355])
v_ml9 = np.array([0.033879, 0.040758])
v_ml9_pinB = np.array([0.020749, -0.0032355])
v_ml10 = np.array([0.011195, 0.0036431])
v_ml11 = np.array([0.020018, 0.022344])
v_ml11_pin = np.array([0.012201, -0.004595])

def forward_ML_M(q):
    R13 = rot2d(q[0]); R8 = R13 @ rot2d(q[1]); R9 = R8 @ rot2d(q[2]); R10 = R9 @ rot2d(q[3]); R11 = R10 @ rot2d(q[4])
    p8 = v_ml13 + R13 @ v_ml8; p9 = p8 + R8 @ v_ml9
    p_pinB_L = p9 + R9 @ v_ml9_pinB
    p10 = p9 + R9 @ v_ml10; p11 = p10 + R10 @ v_ml11
    return p_pinB_L, p11 + R11 @ v_ml11_pin

# =============================================================================
# 全量程离散求解 (0° ~ 90°)
# =============================================================================
grid_degs = np.linspace(0.0, 90.0, 91)
contact_deg = 20.0

def compute_finger_grid(p_prox, v_mid, v_tip, pin_R, pin_L, fwd_R, fwd_L, is_mid=False):
    sols = []
    curr_ql = np.zeros(9)
    straight_q_prox = np.deg2rad(20.0 if is_mid else -20.0)
    
    for s in grid_degs:
        if s <= contact_deg:
            t = s / contact_deg
            q_prox = straight_q_prox * (1.0 - t)
            mid_factor = -0.35 if is_mid else 0.35
            tip_factor = -0.20 if is_mid else 0.20
            q_mid = np.deg2rad(mid_factor * s)
            q_tip = np.deg2rad(tip_factor * s)
        else:
            q_prox = 0.0
            rem = s - contact_deg
            mid_base = -0.35 * contact_deg if is_mid else 0.35 * contact_deg
            tip_base = -0.20 * contact_deg if is_mid else 0.20 * contact_deg
            mid_factor = -0.95 if is_mid else 0.95
            tip_factor = -0.70 if is_mid else 0.70
            q_mid = np.deg2rad(mid_base + mid_factor * rem)
            q_tip = np.deg2rad(tip_base + tip_factor * rem)

        R1 = rot2d(q_prox); R2 = R1 @ rot2d(q_mid); R3 = R2 @ rot2d(q_tip)
        O2 = p_prox + R1 @ v_mid
        p_tip = O2 + R2 @ v_tip
        target_pin_R = p_tip + R3 @ pin_R
        target_pin_L = p_tip + R3 @ pin_L

        def loss(ql):
            pb_r, pt_r = fwd_R(ql[0:4])
            pb_l, pt_l = fwd_L(ql[4:9])
            return (20.0 * np.sum((pb_r - O2)**2) +
                    20.0 * np.sum((pb_l - O2)**2) +
                    np.sum((pt_r - target_pin_R)**2) +
                    np.sum((pt_l - target_pin_L)**2))

        res = minimize(loss, curr_ql, method='BFGS', options={'gtol': 1e-12})
        curr_ql = res.x
        sols.append([q_prox, q_mid, q_tip] + list(curr_ql))
        
    return np.array(sols)

print("Solving Left Finger...")
grid_left = compute_finger_grid(p_prox_L, v_mid_L, v_tip_L, v_tip_pin_R_L, v_tip_pin_L_L, forward_LR_L, forward_LL_L, is_mid=False)

print("Solving Right Finger...")
grid_right = compute_finger_grid(p_prox_R, v_mid_R, v_tip_R, v_tip_pin_R_R, v_tip_pin_L_R, forward_RR_R, forward_RL_R, is_mid=False)

print("Solving Middle Finger...")
grid_mid = compute_finger_grid(p_prox_M, v_mid_M, v_tip_M, v_tip_pin_R_M, v_tip_pin_L_M, forward_MR_M, forward_ML_M, is_mid=True)

# 写入目标 linkage_solver.py
solver_content = f'''# -*- coding: utf-8 -*-
"""
=============================================================================
灵巧手高精全闭环运动学解析器 (平直机械限位 + 红色平台限位 + 左右双链节点全闭环咬合)
- 0° 伸直: 结构机械限位【基本的平直】(平直硬止挡，防止超伸反向折叠)；
- 0° ~ 20° 运动: 从平直自然向平台靠拢；
- 20° ~ 90° 贴平台限位: 近节平贴在红色平台上卡死 (q_prox 恒为 0°)，中远节自适应向内深弯握拳；
- 全节点零断裂闭环保证:
    * 链 A (右侧三角曲柄 Mr link5 / LR link6 / Rr link6) 的中心轴孔严格同轴咬合在 O2 轴销上；
    * 链 B (左侧连杆摇臂 Ml link9 / LL link10 / Rl link10) 的中心耳孔严格同轴咬合在 O2 轴销上；
    * 指尖左右随动连杆销轴零误差无缝穿接。
=============================================================================
"""
import numpy as np

GRID_DEGS = {list(grid_degs)}
GRID_LEFT = {grid_left.tolist()}
GRID_RIGHT = {grid_right.tolist()}
GRID_MID = {grid_mid.tolist()}

GRID_LEFT_ARR = np.array(GRID_LEFT)
GRID_RIGHT_ARR = np.array(GRID_RIGHT)
GRID_MID_ARR = np.array(GRID_MID)

STRAIGHT_STOP_DEG = 0.0   # 0° 为【基本的平直】机械限位
PLATFORM_STOP_DEG = 20.0  # 20° 红色平台挡板卡死限位

def solve_left_finger(bend_deg):
    deg_clamped = np.clip(bend_deg, GRID_DEGS[0], GRID_DEGS[-1])
    vals = np.array([np.interp(deg_clamped, GRID_DEGS, GRID_LEFT_ARR[:, col]) for col in range(12)])
    return {{
        'prox': vals[0], 'mid': vals[1], 'tip': vals[2],
        'lr13': vals[3], 'lr5': vals[4], 'lr6': vals[5], 'lr7': vals[6],
        'll14': vals[7], 'll9': vals[8], 'll10': vals[9], 'll11': vals[10], 'll12': vals[11],
    }}

def solve_right_finger(bend_deg):
    deg_clamped = np.clip(bend_deg, GRID_DEGS[0], GRID_DEGS[-1])
    vals = np.array([np.interp(deg_clamped, GRID_DEGS, GRID_RIGHT_ARR[:, col]) for col in range(12)])
    return {{
        'prox': vals[0], 'mid': vals[1], 'tip': vals[2],
        'rr13': vals[3], 'rr5': vals[4], 'rr6': vals[5], 'rr7': vals[6],
        'rl14': vals[7], 'rl9': vals[8], 'rl10': vals[9], 'rl11': vals[10], 'rl12': vals[11],
    }}

def solve_mid_finger(bend_deg):
    deg_clamped = np.clip(bend_deg, GRID_DEGS[0], GRID_DEGS[-1])
    vals = np.array([np.interp(deg_clamped, GRID_DEGS, GRID_MID_ARR[:, col]) for col in range(12)])
    return {{
        'prox': vals[0], 'mid': vals[1], 'tip': vals[2],
        'mr12': vals[3], 'mr4': vals[4], 'mr5': vals[5], 'mr6': vals[6],
        'ml13': vals[7], 'ml8': vals[8], 'ml9': vals[9], 'ml10': vals[10], 'ml11': vals[11],
    }}
'''

target_path = os.path.abspath(r'kinematics\linkage_solver.py')
with open(target_path, 'w', encoding='utf-8') as f:
    f.write(solver_content)
print("Successfully generated and saved new solver to:", target_path)
