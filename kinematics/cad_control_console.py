# -*- coding: utf-8 -*-
"""
=============================================================================
灵巧手真实 CAD 建模 3D 联动控制台 (3指5自由度，带全连杆机构闭环同步)
Directly Map J1~J5 Controls with Full Closed-loop Linkage Follower Synchronization
=============================================================================
"""

import os
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk
import numpy as np

if getattr(sys, 'frozen', False):
    BASE_DIR = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(sys.executable)))
    if BASE_DIR not in sys.path:
        sys.path.insert(0, BASE_DIR)
else:
    CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
    PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
    for p in (CURRENT_DIR, PROJECT_ROOT):
        if p not in sys.path:
            sys.path.insert(0, p)
    BASE_DIR = PROJECT_ROOT

import mujoco
import mujoco.viewer
from hand_kinematics import DexterousHand5DoF
from linkage_solver import solve_left_finger, solve_right_finger, solve_mid_finger

URDF_PATH = os.path.join(BASE_DIR, "3f-URDF", "urdf", "3f-URDF_fixed.urdf")
MESH_DIR = os.path.join(BASE_DIR, "3f-URDF", "meshes")

# -----------------------------------------------------------------------------
# 双语文本资源
# -----------------------------------------------------------------------------
TEXTS = {
    'cn': {
        'win_title': "灵巧手真实 CAD 模型控制台 (J1~J5 连杆闭环联动)",
        'lang_btn': "🌐 English",
        'sub_title': "拖动下方滑块，真实 SolidWorks 连杆机构与指骨将严密同步闭环运动",
        'j1': "J1 (Bend 1 / 右指弯曲):",
        'j2': "J2 (Bend 2 / 左指弯曲):",
        'j3': "J3 (Bend 3 / 中指弯曲):",
        'j4': "J4 (Wave 1 / 右指侧摆):",
        'j5': "J5 (Wave 2 / 左指侧摆):",
        'reset_btn': "限位回零 (0° 机械限位)",
        'grasp_btn': "对捏抓取姿态",
        'fist_btn': "握拳姿态 (Curl)",
        'open_btn': "掌心大开 (侧摆 30°)",
        'mode_align_real': "🔄 实物方向对齐: 正向(0°~140°)对应向外张开 (默认已对齐)",
        'tips_title': "指尖实时开距与硬件数据:",
        'lm_dist': "左指(J2) - 中指(J3):",
        'rm_dist': "右指(J1) - 中指(J3):",
        'stop_info': "近节底座平台限位状态:",
        'targets_lbl': "下发 targets 数据包 (单位 0.01°):",
        'view_hint': "【3D 视窗操作】鼠标左键旋转视角 | 鼠标右键缩放 | 滚轮平移"
    },
    'en': {
        'win_title': "Dexterous Hand Real CAD Console (J1~J5 Closed Linkage)",
        'lang_btn': "🌐 中文",
        'sub_title': "Drag sliders below to animate the real CAD 3D model with closed linkages",
        'j1': "J1 (Bend 1 / Right Bend):",
        'j2': "J2 (Bend 2 / Left Bend):",
        'j3': "J3 (Bend 3 / Mid Bend):",
        'j4': "J4 (Wave 1 / Right Wave):",
        'j5': "J5 (Wave 2 / Left Wave):",
        'reset_btn': "Limit Zero (0 deg)",
        'grasp_btn': "Pinch / Grasp Preset",
        'fist_btn': "Fist Preset (Curl)",
        'open_btn': "Spread Hand (Wave 30 deg)",
        'mode_align_real': "🔄 Real Hand Alignment: Positive (0°~140°) moves Outward (Default)",
        'tips_title': "Real-time Fingertip Distance & Targets:",
        'lm_dist': "Left(J2) - Mid(J3):",
        'rm_dist': "Right(J1) - Mid(J3):",
        'stop_info': "Base Platform Stop Status:",
        'targets_lbl': "Downlink Targets Array (0.01 deg):",
        'view_hint': "[3D View Controls] Left Drag: Rotate | Right Drag: Zoom | Scroll: Pan"
    }
}


class CadControlApp:
    def __init__(self, model, data, viewer):
        self.model = model
        self.data = data
        self.viewer = viewer
        self.hand_math = DexterousHand5DoF()
        self.current_lang = 'cn'
        self.running = True

        # ---------------------------------------------------------------------
        # 动态通过关节名称获取 qpos 内存地址 (安全鲁棒，彻底杜绝索引偏移)
        # ---------------------------------------------------------------------
        self.jnt_adr = {}
        for i in range(self.model.njnt):
            jname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
            if jname:
                self.jnt_adr[jname] = self.model.jnt_qposadr[i]

        # 1. 右指全部关节 (Right Finger, J1 Bend + J4 Wave)
        self.ADR_R_WAVE  = self.jnt_adr['r.link1']
        self.ADR_R_PROX  = self.jnt_adr['R.rod joint2']
        self.ADR_R_MID   = self.jnt_adr['R.mid rod joint3']
        self.ADR_R_TIP   = self.jnt_adr['R.tip rod4']
        self.ADR_RR13    = self.jnt_adr['Rr link13']
        self.ADR_RR5     = self.jnt_adr['Rr link5']
        self.ADR_RR6     = self.jnt_adr['Rr link6']
        self.ADR_RR7     = self.jnt_adr['Rr link7']
        self.ADR_RL14    = self.jnt_adr['Rl link14']
        self.ADR_RL9     = self.jnt_adr['Rl link9']
        self.ADR_RL10    = self.jnt_adr['Rl link10']
        self.ADR_RL11    = self.jnt_adr['Rl link11']
        self.ADR_RL12    = self.jnt_adr['Rl link12']

        # 2. 左指全部关节 (Left Finger, J2 Bend + J5 Wave)
        self.ADR_L_WAVE  = self.jnt_adr['left link1']
        self.ADR_L_PROX  = self.jnt_adr['L. joint']
        self.ADR_L_MID   = self.jnt_adr['L.mid joint']
        self.ADR_L_TIP   = self.jnt_adr['L.tip joint']
        self.ADR_LR13    = self.jnt_adr['LR joint13']
        self.ADR_LR5     = self.jnt_adr['LR link5']
        self.ADR_LR6     = self.jnt_adr['LR link6']
        self.ADR_LR7     = self.jnt_adr['LR link7']
        self.ADR_LL14    = self.jnt_adr['LL link14']
        self.ADR_LL9     = self.jnt_adr['LL link9']
        self.ADR_LL10    = self.jnt_adr['LL link10']
        self.ADR_LL11    = self.jnt_adr['LL link11']
        self.ADR_LL12    = self.jnt_adr['LL link12']

        # 3. 中指全部关节 (Middle Finger, J3 Bend, 方案 B 修正架构)
        self.ADR_M_PROX  = self.jnt_adr['m.link1']
        self.ADR_M_MID   = self.jnt_adr['m.mid joint2']
        self.ADR_M_TIP   = self.jnt_adr['m.tip joint3']
        self.ADR_MR12    = self.jnt_adr['Mr joint12']
        self.ADR_MR4     = self.jnt_adr['Mr link4']
        self.ADR_MR5     = self.jnt_adr['Mr link5']
        self.ADR_MR6     = self.jnt_adr['Mr link6']
        self.ADR_ML13    = self.jnt_adr['Ml joint']
        self.ADR_ML8     = self.jnt_adr['Ml link8']
        self.ADR_ML9     = self.jnt_adr['Ml link9']
        self.ADR_ML10    = self.jnt_adr['Ml link10']
        self.ADR_ML11    = self.jnt_adr['Ml link11']

        # 创建 GUI 窗口
        self.root = tk.Tk()
        self.root.title(TEXTS['cn']['win_title'])
        self.root.geometry("520x680+50+50")
        self.root.minsize(480, 640)
        self.root.configure(bg="#f8f9fa")

        self.setup_ui()
        self.apply_to_cad(0, 0, 0, 0, 0)

        # 启动 50Hz 刷新定时器
        self.root.after(20, self.update_loop)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def setup_ui(self):
        t = TEXTS[self.current_lang]

        # 顶部标题栏
        top_frame = tk.Frame(self.root, bg="#2c3e50", height=60)
        top_frame.pack(fill=tk.X)

        self.title_label = tk.Label(top_frame, text="🖐️ " + t['win_title'],
                                    font=("Microsoft YaHei", 12, "bold"), fg="#ffffff", bg="#2c3e50")
        self.title_label.pack(side=tk.LEFT, padx=15, pady=12)

        self.lang_btn = tk.Button(top_frame, text=t['lang_btn'], font=("Microsoft YaHei", 9, "bold"),
                                  bg="#8e44ad", fg="#ffffff", activebackground="#9b59b6",
                                  relief=tk.FLAT, padx=10, pady=4, command=self.toggle_lang)
        self.lang_btn.pack(side=tk.RIGHT, padx=15, pady=12)

        self.sub_label = tk.Label(self.root, text=t['sub_title'], font=("Microsoft YaHei", 9),
                                  fg="#7f8c8d", bg="#f8f9fa")
        self.sub_label.pack(anchor="w", padx=20, pady=(10, 5))

        # 滑块容器
        slider_frame = tk.LabelFrame(self.root, text=" 5-DoF 关节实时控制 (Joint Sliders) ",
                                     font=("Microsoft YaHei", 9, "bold"), fg="#34495e", bg="#ffffff", padx=15, pady=10)
        slider_frame.pack(fill=tk.X, padx=15, pady=5)

        self.sliders = {}
        self.val_labels = {}

        configs = [
            ('j1', '#3498db', 0, 140, 0),
            ('j2', '#e74c3c', 0, 140, 0),
            ('j3', '#2ecc71', 0, 140, 0),
            ('j4', '#2980b9', 0, 90, 0),
            ('j5', '#c0392b', 0, 90, 0),
        ]

        self.label_widgets = {}
        for key, color, min_v, max_v, init_v in configs:
            row = tk.Frame(slider_frame, bg="#ffffff")
            row.pack(fill=tk.X, pady=4)

            lbl = tk.Label(row, text=t[key], font=("Microsoft YaHei", 9), fg="#2c3e50", bg="#ffffff", width=25, anchor="w")
            lbl.pack(side=tk.LEFT)
            self.label_widgets[key] = lbl

            var = tk.DoubleVar(value=init_v)
            s = ttk.Scale(row, from_=min_v, to=max_v, variable=var, orient=tk.HORIZONTAL,
                          command=lambda v, k=key: self.on_slider_change())
            s.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
            self.sliders[key] = var

            val_lbl = tk.Label(row, text=f"{init_v:+5.1f}°", font=("Consolas", 10, "bold"),
                               fg=color, bg="#ffffff", width=8, anchor="e")
            val_lbl.pack(side=tk.RIGHT)
            self.val_labels[key] = val_lbl

        # 方向模式切换栏 (对齐实物 vs 经典URDF)
        mode_frame = tk.Frame(self.root, bg="#f8f9fa")
        mode_frame.pack(fill=tk.X, padx=15, pady=(2, 4))

        self.invert_bend_dir = tk.BooleanVar(value=True)  # 默认开启实物对齐模式 (正向向外)
        self.chk_invert = tk.Checkbutton(
            mode_frame,
            text=t['mode_align_real'],
            variable=self.invert_bend_dir,
            font=("Microsoft YaHei", 9, "bold"),
            fg="#2980b9",
            bg="#f8f9fa",
            activebackground="#f8f9fa",
            command=self.on_slider_change
        )
        self.chk_invert.pack(side=tk.LEFT)

        # 动作预设按钮组
        preset_frame = tk.Frame(self.root, bg="#f8f9fa")
        preset_frame.pack(fill=tk.X, padx=15, pady=8)

        self.btn_reset = tk.Button(preset_frame, text=t['reset_btn'], bg="#ecf0f1", fg="#2c3e50",
                                   font=("Microsoft YaHei", 9), relief=tk.GROOVE, padx=8, pady=4,
                                   command=self.on_preset_reset)
        self.btn_reset.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=3)

        self.btn_open = tk.Button(preset_frame, text=t['open_btn'], bg="#1abc9c", fg="#ffffff",
                                  font=("Microsoft YaHei", 9), relief=tk.GROOVE, padx=8, pady=4,
                                  command=self.on_preset_open)
        self.btn_open.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=3)

        self.btn_grasp = tk.Button(preset_frame, text=t['grasp_btn'], bg="#f39c12", fg="#ffffff",
                                   font=("Microsoft YaHei", 9, "bold"), relief=tk.GROOVE, padx=8, pady=4,
                                   command=self.on_preset_grasp)
        self.btn_grasp.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=3)

        self.btn_fist = tk.Button(preset_frame, text=t['fist_btn'], bg="#e67e22", fg="#ffffff",
                                  font=("Microsoft YaHei", 9), relief=tk.GROOVE, padx=8, pady=4,
                                  command=self.on_preset_fist)
        self.btn_fist.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=3)

        # 状态监视框
        info_frame = tk.LabelFrame(self.root, text=t['tips_title'], font=("Microsoft YaHei", 9, "bold"),
                                   fg="#34495e", bg="#ffffff", padx=15, pady=8)
        info_frame.pack(fill=tk.BOTH, expand=True, padx=15, pady=5)

        self.info_text = tk.Label(info_frame, text="", font=("Consolas", 9), fg="#2c3e50", bg="#ffffff",
                                  justify=tk.LEFT, anchor="nw")
        self.info_text.pack(fill=tk.BOTH, expand=True)

        self.bottom_hint = tk.Label(self.root, text=t['view_hint'], font=("Microsoft YaHei", 8),
                                    fg="#95a5a6", bg="#f8f9fa")
        self.bottom_hint.pack(pady=4)

    def toggle_lang(self):
        self.current_lang = 'en' if self.current_lang == 'cn' else 'cn'
        t = TEXTS[self.current_lang]

        self.root.title(t['win_title'])
        self.title_label.config(text="🖐️ " + t['win_title'])
        self.lang_btn.config(text=t['lang_btn'])
        self.sub_label.config(text=t['sub_title'])

        for key in ['j1', 'j2', 'j3', 'j4', 'j5']:
            self.label_widgets[key].config(text=t[key])

        self.btn_reset.config(text=t['reset_btn'])
        self.btn_grasp.config(text=t['grasp_btn'])
        self.btn_fist.config(text=t['fist_btn'])
        self.btn_open.config(text=t['open_btn'])
        self.bottom_hint.config(text=t['view_hint'])
        self.chk_invert.config(text=t['mode_align_real'])
        self.on_slider_change()

    def on_preset_reset(self):
        self.set_preset(0, 0, 0, 0, 0)

    def on_preset_open(self):
        if self.invert_bend_dir.get():
            self.set_preset(140, 140, 140, 30, 30)
        else:
            self.set_preset(0, 0, 0, 30, 30)

    def on_preset_grasp(self):
        if self.invert_bend_dir.get():
            self.set_preset(50, 50, 50, 15, 15)
        else:
            self.set_preset(90, 90, 90, 15, 15)

    def on_preset_fist(self):
        if self.invert_bend_dir.get():
            self.set_preset(0, 0, 0, 0, 0)
        else:
            self.set_preset(130, 130, 130, 0, 0)

    def set_preset(self, j1, j2, j3, j4, j5):
        self.sliders['j1'].set(j1)
        self.sliders['j2'].set(j2)
        self.sliders['j3'].set(j3)
        self.sliders['j4'].set(j4)
        self.sliders['j5'].set(j5)
        self.on_slider_change()

    def on_slider_change(self):
        j1 = self.sliders['j1'].get()
        j2 = self.sliders['j2'].get()
        j3 = self.sliders['j3'].get()
        j4 = self.sliders['j4'].get()
        j5 = self.sliders['j5'].get()

        for key, val in [('j1', j1), ('j2', j2), ('j3', j3), ('j4', j4), ('j5', j5)]:
            self.val_labels[key].config(text=f"{val:+5.1f}°")

        self.apply_to_cad(j1, j2, j3, j4, j5)

    def apply_to_cad(self, j1_deg, j2_deg, j3_deg, j4_deg, j5_deg):
        """
        核心高精度闭环联动求解 (对齐误差 < 0.05 mm):
        驱动主干指骨与全部平行四杆联动机构，所有销轴铰链孔严丝合缝、完全闭环！
        """
        if self.invert_bend_dir.get():
            # 【实物对齐模式：往正向外】
            # 控制角度 0° 对应内限位贴底座 (URDF +90°)，90° 对应自然直立平直 (URDF 0°)，140° 对应完全向外张开 (URDF -50°)
            # 滑块数值增大（正向）-> 手指往外张开，100% 对齐实物运动方向！
            j1_urdf = 90.0 - j1_deg
            j2_urdf = 90.0 - j2_deg
            j3_urdf = 90.0 - j3_deg
        else:
            # 【经典 URDF 模式】
            # 控制角度 0° 对应外展限位 (URDF -50°)，140° 对应向内握拳 (URDF +90°)
            j1_urdf = j1_deg - 50.0
            j2_urdf = j2_deg - 50.0
            j3_urdf = j3_deg - 50.0

        # =====================================================================
        # 1. 右指 (J1 Bend, J4 Wave)
        # =====================================================================
        sol_r = solve_right_finger(j1_urdf)
        self.data.qpos[self.ADR_R_WAVE] = np.deg2rad(j4_deg)
        self.data.qpos[self.ADR_R_PROX] = sol_r['prox']
        self.data.qpos[self.ADR_R_MID]  = sol_r['mid']
        self.data.qpos[self.ADR_R_TIP]  = sol_r['tip']
        self.data.qpos[self.ADR_RR13]   = sol_r['rr13']
        self.data.qpos[self.ADR_RR5]    = sol_r['rr5']
        self.data.qpos[self.ADR_RR6]    = sol_r['rr6']
        self.data.qpos[self.ADR_RR7]    = sol_r['rr7']
        self.data.qpos[self.ADR_RL14]   = sol_r['rl14']
        self.data.qpos[self.ADR_RL9]    = sol_r['rl9']
        self.data.qpos[self.ADR_RL10]   = sol_r['rl10']
        self.data.qpos[self.ADR_RL11]   = sol_r['rl11']
        self.data.qpos[self.ADR_RL12]   = sol_r['rl12']

        # =====================================================================
        # 2. 左指 (J2 Bend, J5 Wave)
        # =====================================================================
        sol_l = solve_left_finger(j2_urdf)
        self.data.qpos[self.ADR_L_WAVE] = -np.deg2rad(j5_deg)
        self.data.qpos[self.ADR_L_PROX] = sol_l['prox']
        self.data.qpos[self.ADR_L_MID]  = sol_l['mid']
        self.data.qpos[self.ADR_L_TIP]  = sol_l['tip']
        self.data.qpos[self.ADR_LR13]   = sol_l['lr13']
        self.data.qpos[self.ADR_LR5]    = sol_l['lr5']
        self.data.qpos[self.ADR_LR6]    = sol_l['lr6']
        self.data.qpos[self.ADR_LR7]    = sol_l['lr7']
        self.data.qpos[self.ADR_LL14]   = sol_l['ll14']
        self.data.qpos[self.ADR_LL9]    = sol_l['ll9']
        self.data.qpos[self.ADR_LL10]   = sol_l['ll10']
        self.data.qpos[self.ADR_LL11]   = sol_l['ll11']
        self.data.qpos[self.ADR_LL12]   = sol_l['ll12']

        # =====================================================================
        # 3. 中指 (J3 Bend, 方案 B 修正架构: Mr12 和 Ml13 正确挂载于 base_link)
        # =====================================================================
        sol_m = solve_mid_finger(j3_urdf)
        self.data.qpos[self.ADR_M_PROX] = sol_m['prox']
        self.data.qpos[self.ADR_M_MID]  = sol_m['mid']
        self.data.qpos[self.ADR_M_TIP]  = sol_m['tip']
        self.data.qpos[self.ADR_MR12]   = sol_m['mr12']
        self.data.qpos[self.ADR_MR4]    = sol_m['mr4']
        self.data.qpos[self.ADR_MR5]    = sol_m['mr5']
        self.data.qpos[self.ADR_MR6]    = sol_m['mr6']
        self.data.qpos[self.ADR_ML13]   = sol_m['ml13']
        self.data.qpos[self.ADR_ML8]    = sol_m['ml8']
        self.data.qpos[self.ADR_ML9]    = sol_m['ml9']
        self.data.qpos[self.ADR_ML10]   = sol_m['ml10']
        self.data.qpos[self.ADR_ML11]   = sol_m['ml11']

        # 更新物理与运动学状态
        mujoco.mj_forward(self.model, self.data)
        if self.viewer is not None and self.viewer.is_running():
            self.viewer.sync()

        # 计算空间开距与 targets 数组
        angles_dict = {
            'right_bend': j1_urdf,
            'left_bend':  j2_urdf,
            'mid_bend':   j3_urdf,
            'right_wave': j4_deg,
            'left_wave': -abs(j5_deg)
        }
        res = self.hand_math.forward_kinematics(angles_dict, in_degrees=True)
        tips = res['tips']
        d_LM = np.linalg.norm(tips['left'] - tips['mid']) * 1000.0
        d_R_M = np.linalg.norm(tips['right'] - tips['mid']) * 1000.0
        t_arr = [int(round(j1_deg*100)), int(round(j2_deg*100)), int(round(j3_deg*100)),
                 int(round(j4_deg*100)), int(round(j5_deg*100))]

        t = TEXTS[self.current_lang]
        min_bend = min(j1_deg, j2_deg, j3_deg)
        max_bend = max(j1_deg, j2_deg, j3_deg)
        if self.invert_bend_dir.get():
            if self.current_lang == 'cn':
                if max_bend <= 1.0:
                    stop_desc = f"【内限位零点】紧贴底座握拳限位 (控制 0° 基准，CAD 握拳)"
                elif min_bend >= 135.0:
                    stop_desc = f"【外展极限】完全向外张开至硬限位 (控制 140°，CAD -50° 张开)"
                elif abs(max_bend - 90.0) <= 5.0:
                    stop_desc = f"【自然直立平伸】手指自然舒展 (当前 {max_bend:.1f}°，URDF 0° 直立位)"
                else:
                    stop_desc = f"【实物对齐行程】正向向外张开 (当前 {max_bend:.1f}°)"
            else:
                if max_bend <= 1.0:
                    stop_desc = f"[Inner Limit Zero] At fist/platform stop (0 deg reference, CAD clenched)"
                elif min_bend >= 135.0:
                    stop_desc = f"[Outer Spread Limit] Fully spread outward (140 deg, CAD -50 deg open)"
                elif abs(max_bend - 90.0) <= 5.0:
                    stop_desc = f"[Natural Upright] Upright posture ({max_bend:.1f} deg, URDF 0 deg)"
                else:
                    stop_desc = f"[Aligned Travel] Positive moving outward ({max_bend:.1f} deg)"
        else:
            if self.current_lang == 'cn':
                if min_bend <= 1.0:
                    stop_desc = f"【机械限位零点】完全贴死外展限位挡块 (控制 0° 基准，CAD 70° 极限开度)"
                elif max_bend <= 51.0:
                    stop_desc = f"【自然直立平直】手指自然舒展 (当前 {max_bend:.1f}°，直立平直位为 50°)"
                elif max_bend < 70.0:
                    stop_desc = f"【平直向内弯曲】整指向掌心靠拢 (当前 {max_bend:.1f}°，未触底座平台)"
                else:
                    stop_desc = f"【底座平台限位挡死】蓝色近节平贴在红色平台上 (当前 {max_bend:.1f}°)，中远节自适应包络抓取"
            else:
                if min_bend <= 1.0:
                    stop_desc = f"[Mechanical Limit Zero] At physical outward hard stop (0 deg, CAD 70 deg spread)"
                elif max_bend <= 51.0:
                    stop_desc = f"[Natural Upright] Upright straight posture (current {max_bend:.1f} deg)"
                elif max_bend < 70.0:
                    stop_desc = f"[Inward Flexion] Bending toward palm ({max_bend:.1f} deg)"
                else:
                    stop_desc = f"[Base Platform Limit] Proximal locked on red platform ({max_bend:.1f} deg)"
        info_str = (
            f"{t['lm_dist']} {d_LM:6.1f} mm\n"
            f"{t['rm_dist']} {d_R_M:6.1f} mm\n"
            f"{t['stop_info']} {stop_desc}\n"
            f"--------------------------------------------------\n"
            f"{t['targets_lbl']}\n"
            f"  targets = {t_arr}\n"
            f"  [J1={t_arr[0]}, J2={t_arr[1]}, J3={t_arr[2]}, J4={t_arr[3]}, J5={t_arr[4]}]"
        )
        self.info_text.config(text=info_str)

    def update_loop(self):
        if not self.running:
            return
        if self.viewer is not None and not self.viewer.is_running():
            self.on_close()
            return
        self.root.after(20, self.update_loop)

    def on_close(self):
        self.running = False
        try:
            self.root.destroy()
        except Exception:
            pass


def main():
    print("=" * 70)
    print("正在加载 SolidWorks 真实建模网格 (39 个 STL 零件)...")
    print("=" * 70)

    with open(URDF_PATH, 'r', encoding='utf-8') as f:
        urdf_content = f.read()

    clean_xml = urdf_content.replace("package://3f-URDF/meshes/", "")

    assets = {}
    for fname in os.listdir(MESH_DIR):
        if fname.lower().endswith('.stl'):
            fpath = os.path.join(MESH_DIR, fname)
            with open(fpath, 'rb') as f:
                assets[fname] = f.read()

    model = mujoco.MjModel.from_xml_string(clean_xml, assets=assets)
    data = mujoco.MjData(model)

    # 稳定性设置
    model.opt.gravity[:] = [0.0, 0.0, 0.0]
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    model.dof_damping[:] = 2.0

    print(">> 启动真实 CAD 3D 渲染视窗与全连杆闭环联动控制台...")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        app = CadControlApp(model, data, viewer)
        app.root.mainloop()


if __name__ == '__main__':
    main()
