# -*- coding: utf-8 -*-
"""
=============================================================================
灵巧手 3D 交互式可视化控制台 (支持一键中英文切换 + 硬件通道 J1~J5 严格对齐)
Interactive 3D Dexterous Hand Viewer with Chinese/English Language Toggle
=============================================================================
"""

import os
import sys
import warnings
import logging

# 屏蔽 Matplotlib 字体报警
warnings.filterwarnings("ignore")
logging.getLogger('matplotlib').setLevel(logging.ERROR)
logging.getLogger('matplotlib.font_manager').setLevel(logging.ERROR)

import matplotlib
matplotlib.rcParams['axes.unicode_minus'] = False
matplotlib.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'Segoe UI', 'DejaVu Sans']

import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
import numpy as np

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
for p in (CURRENT_DIR, PROJECT_ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

from hand_kinematics import DexterousHand5DoF

# -----------------------------------------------------------------------------
# 双语文本资源字典 (Bilingual Text Resources)
# -----------------------------------------------------------------------------
TEXTS = {
    'cn': {
        'title': "3指5自由度灵巧手 3D 姿态控制台\n(按住鼠标左键可 360° 旋转视角，滚轮缩放)",
        'lang_btn': "English / 中文",
        'j1': "J1 (右指弯曲 Bend 1)",
        'j2': "J2 (左指弯曲 Bend 2)",
        'j3': "J3 (中指弯曲 Bend 3)",
        'j4': "J4 (右指侧摆 Wave 1)",
        'j5': "J5 (左指侧摆 Wave 2)",
        'reset_btn': "全部回零 (0° 伸直)",
        'grasp_btn': "对捏抓取姿态预设",
        'palm': "手掌基座 (Palm)",
        'right_finger': "右指 (J1 & J4)",
        'left_finger': "左指 (J2 & J5)",
        'mid_finger': "中指 (J3)",
        'xlabel': "X (m) [侧摆方向]",
        'ylabel': "Y (m) [前后对捏方向]",
        'zlabel': "Z (m) [高度方向]",
        'dist_title': "指尖实时开距:",
        'lm_dist': "左指(J2) - 中指(J3):",
        'rm_dist': "右指(J1) - 中指(J3):",
        'targets_lbl': "下发 targets 数组 (单位 0.01°):"
    },
    'en': {
        'title': "3-Finger 5-DoF Dexterous Hand 3D Console\n(Left drag to rotate 3D view, scroll to zoom)",
        'lang_btn': "中文 / English",
        'j1': "J1 (Right Bend 1)",
        'j2': "J2 (Left Bend 2)",
        'j3': "J3 (Mid Bend 3)",
        'j4': "J4 (Right Wave 1)",
        'j5': "J5 (Left Wave 2)",
        'reset_btn': "Zero Reset (0 deg)",
        'grasp_btn': "Pinch / Grasp Preset",
        'palm': "Palm Base",
        'right_finger': "Right (J1 & J4)",
        'left_finger': "Left (J2 & J5)",
        'mid_finger': "Mid (J3)",
        'xlabel': "X (m) [Lateral]",
        'ylabel': "Y (m) [Sagittal/Pinch]",
        'zlabel': "Z (m) [Height]",
        'dist_title': "Fingertip Distances:",
        'lm_dist': "Left(J2) - Mid(J3):",
        'rm_dist': "Right(J1) - Mid(J3):",
        'targets_lbl': "Downlink Targets (0.01 deg):"
    }
}


def launch_viewer():
    hand = DexterousHand5DoF()
    current_lang = {'val': 'cn'}  # 默认中文

    fig = plt.figure(figsize=(12, 8.5))
    ax = fig.add_subplot(111, projection='3d')
    plt.subplots_adjust(left=0.05, right=0.68, top=0.92, bottom=0.08)

    colors = {'right': '#3498db', 'left': '#e74c3c', 'mid': '#2ecc71'}

    # 绘制基座
    bx = [hand.R_base_wave[0, 3], hand.M_base_prox[0, 3], hand.L_base_wave[0, 3], hand.R_base_wave[0, 3]]
    by = [hand.R_base_wave[1, 3], hand.M_base_prox[1, 3], hand.L_base_wave[1, 3], hand.R_base_wave[1, 3]]
    bz = [hand.R_base_wave[2, 3], hand.M_base_prox[2, 3], hand.L_base_wave[2, 3], hand.R_base_wave[2, 3]]
    palm_line, = ax.plot(bx, by, bz, 'k--', linewidth=2.0, label=TEXTS['cn']['palm'])

    lines = {}
    dots = {}
    tip_dots = {}

    for name in ['right', 'left', 'mid']:
        c = colors[name]
        label_key = f"{name}_finger"
        line, = ax.plot([], [], [], color=c, linewidth=4.0, label=TEXTS['cn'][label_key])
        dot = ax.scatter([], [], [], color=c, s=50)
        tdot = ax.scatter([], [], [], color='gold', s=130, edgecolors='black', zorder=10)
        lines[name] = line
        dots[name] = dot
        tip_dots[name] = tdot

    ax.set_xlim([-0.08, 0.08])
    ax.set_ylim([-0.08, 0.05])
    ax.set_zlim([0.0, 0.23])
    ax.set_xlabel(TEXTS['cn']['xlabel'])
    ax.set_ylabel(TEXTS['cn']['ylabel'])
    ax.set_zlabel(TEXTS['cn']['zlabel'])
    ax.set_title(TEXTS['cn']['title'], fontsize=11, fontweight='bold')
    legend = ax.legend(loc='upper right', fontsize=8)
    ax.view_init(elev=20, azim=45)

    # -------------------------------------------------------------
    # 顶部中英文切换按钮 (Language Toggle Button)
    # -------------------------------------------------------------
    lang_btn_ax = plt.axes([0.76, 0.88, 0.18, 0.04])
    btn_lang = Button(lang_btn_ax, TEXTS['cn']['lang_btn'], color='#8e44ad', hovercolor='#9b59b6')
    btn_lang.label.set_color('white')
    btn_lang.label.set_fontweight('bold')

    # -------------------------------------------------------------
    # 5 通道滑块控件 (J1 ~ J5)
    # -------------------------------------------------------------
    slider_ax_j1 = plt.axes([0.76, 0.77, 0.18, 0.03])
    slider_ax_j2 = plt.axes([0.76, 0.69, 0.18, 0.03])
    slider_ax_j3 = plt.axes([0.76, 0.61, 0.18, 0.03])
    slider_ax_j4 = plt.axes([0.76, 0.49, 0.18, 0.03])
    slider_ax_j5 = plt.axes([0.76, 0.41, 0.18, 0.03])

    s_j1 = Slider(slider_ax_j1, TEXTS['cn']['j1'], -90.0, 90.0, valinit=0.0, valstep=1.0, color='#3498db')
    s_j2 = Slider(slider_ax_j2, TEXTS['cn']['j2'], -90.0, 90.0, valinit=0.0, valstep=1.0, color='#e74c3c')
    s_j3 = Slider(slider_ax_j3, TEXTS['cn']['j3'], -90.0, 90.0, valinit=0.0, valstep=1.0, color='#2ecc71')
    s_j4 = Slider(slider_ax_j4, TEXTS['cn']['j4'], -40.0, 90.0, valinit=0.0, valstep=1.0, color='#2980b9')
    s_j5 = Slider(slider_ax_j5, TEXTS['cn']['j5'], -40.0, 90.0, valinit=0.0, valstep=1.0, color='#c0392b')

    # 操作按钮
    reset_ax = plt.axes([0.76, 0.28, 0.18, 0.04])
    btn_reset = Button(reset_ax, TEXTS['cn']['reset_btn'], color='#ecf0f1', hovercolor='#bdc3c7')

    grasp_ax = plt.axes([0.76, 0.21, 0.18, 0.04])
    btn_grasp = Button(grasp_ax, TEXTS['cn']['grasp_btn'], color='#f39c12', hovercolor='#e67e22')

    # 信息展示面板
    info_ax = plt.axes([0.71, 0.02, 0.28, 0.15])
    info_ax.axis('off')
    info_text = info_ax.text(0.0, 0.5, "", fontsize=9, color='#2c3e50')

    def update(val=None):
        lng = current_lang['val']
        t = TEXTS[lng]

        j1_val = s_j1.val
        j2_val = s_j2.val
        j3_val = s_j3.val
        j4_val = s_j4.val
        j5_val = s_j5.val

        angles_dict = {
            'right_bend': j1_val,
            'left_bend':  j2_val,
            'mid_bend':   j3_val,
            'right_wave': j4_val,
            'left_wave': -abs(j5_val)
        }

        res = hand.forward_kinematics(angles_dict, in_degrees=True)
        skeletons = res['skeletons']
        tips = res['tips']

        for name in ['right', 'left', 'mid']:
            sk = skeletons[name]
            lines[name].set_data(sk[:, 0], sk[:, 1])
            lines[name].set_3d_properties(sk[:, 2])

        d_LM = np.linalg.norm(tips['left'] - tips['mid']) * 1000.0
        d_RM = np.linalg.norm(tips['right'] - tips['mid']) * 1000.0

        targets_arr = [int(j1_val * 100), int(j2_val * 100), int(j3_val * 100),
                       int(j4_val * 100), int(j5_val * 100)]

        info_text.set_text(
            f"{t['dist_title']}\n"
            f"  {t['lm_dist']} {d_LM:.1f} mm\n"
            f"  {t['rm_dist']} {d_RM:.1f} mm\n\n"
            f"{t['targets_lbl']}\n"
            f"  {targets_arr}"
        )
        fig.canvas.draw_idle()

    def on_toggle_lang(event):
        # 切换语言状态
        current_lang['val'] = 'en' if current_lang['val'] == 'cn' else 'cn'
        lng = current_lang['val']
        t = TEXTS[lng]

        # 更新各控件文本
        btn_lang.label.set_text(t['lang_btn'])
        ax.set_title(t['title'], fontsize=11, fontweight='bold')
        ax.set_xlabel(t['xlabel'])
        ax.set_ylabel(t['ylabel'])
        ax.set_zlabel(t['zlabel'])

        s_j1.label.set_text(t['j1'])
        s_j2.label.set_text(t['j2'])
        s_j3.label.set_text(t['j3'])
        s_j4.label.set_text(t['j4'])
        s_j5.label.set_text(t['j5'])

        btn_reset.label.set_text(t['reset_btn'])
        btn_grasp.label.set_text(t['grasp_btn'])

        # 更新图例文本
        lines['right'].set_label(t['right_finger'])
        lines['left'].set_label(t['left_finger'])
        lines['mid'].set_label(t['mid_finger'])
        palm_line.set_label(t['palm'])
        ax.legend(loc='upper right', fontsize=8)

        update()

    def on_reset(event):
        s_j1.reset()
        s_j2.reset()
        s_j3.reset()
        s_j4.reset()
        s_j5.reset()

    def on_grasp(event):
        s_j1.set_val(45.0)
        s_j2.set_val(45.0)
        s_j3.set_val(45.0)
        s_j4.set_val(15.0)
        s_j5.set_val(15.0)

    btn_lang.on_clicked(on_toggle_lang)
    s_j1.on_changed(update)
    s_j2.on_changed(update)
    s_j3.on_changed(update)
    s_j4.on_changed(update)
    s_j5.on_changed(update)
    btn_reset.on_clicked(on_reset)
    btn_grasp.on_clicked(on_grasp)

    update()
    print(">> 3D 交互控制台已启动 (支持右上角中英文一键切换按钮)...")
    plt.show()


if __name__ == '__main__':
    launch_viewer()
