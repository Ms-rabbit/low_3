# -*- coding: utf-8 -*-
import os
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, r"d:\吴湘芮\灵巧手\低自由度灵巧手三指五自由度\低自由度灵巧手各模块\low_3\kinematics")
import mujoco
from cad_control_console import URDF_PATH, MESH_DIR
from linkage_solver import solve_left_finger, solve_right_finger, solve_mid_finger

with open(URDF_PATH, 'r', encoding='utf-8') as f:
    clean_xml = f.read().replace('package://3f-URDF/meshes/', '')

assets = {fn: open(os.path.join(MESH_DIR, fn), 'rb').read() for fn in os.listdir(MESH_DIR) if fn.lower().endswith('.stl')}
m = mujoco.MjModel.from_xml_string(clean_xml, assets=assets)
d = mujoco.MjData(m)

jnt_adr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i): m.jnt_qposadr[i] for i in range(m.njnt)}

def set_hand_pose(j1, j2, j3, j4=0, j5=0):
    sol_r = solve_right_finger(j1)
    sol_l = solve_left_finger(j2)
    sol_m = solve_mid_finger(j3)

    d.qpos[jnt_adr['r.link1']] = np.deg2rad(j4)
    d.qpos[jnt_adr['R.rod joint2']] = sol_r['prox']
    d.qpos[jnt_adr['R.mid rod joint3']] = sol_r['mid']
    d.qpos[jnt_adr['R.tip rod4']] = sol_r['tip']
    d.qpos[jnt_adr['Rr link13']] = sol_r['rr13']
    for k in ['rr5', 'rr6', 'rr7']: d.qpos[jnt_adr['Rr link' + k[2:]]] = sol_r[k]
    d.qpos[jnt_adr['Rl link14']] = sol_r['rl14']
    for k in ['rl9', 'rl10', 'rl11', 'rl12']: d.qpos[jnt_adr['Rl link' + k[2:]]] = sol_r[k]

    d.qpos[jnt_adr['left link1']] = -np.deg2rad(j5)
    d.qpos[jnt_adr['L. joint']] = sol_l['prox']
    d.qpos[jnt_adr['L.mid joint']] = sol_l['mid']
    d.qpos[jnt_adr['L.tip joint']] = sol_l['tip']
    d.qpos[jnt_adr['LR joint13']] = sol_l['lr13']
    for k in ['lr5', 'lr6', 'lr7']: d.qpos[jnt_adr['LR link' + k[2:]]] = sol_l[k]
    d.qpos[jnt_adr['LL link14']] = sol_l['ll14']
    for k in ['ll9', 'll10', 'll11', 'll12']: d.qpos[jnt_adr['LL link' + k[2:]]] = sol_l[k]

    d.qpos[jnt_adr['m.link1']] = sol_m['prox']
    d.qpos[jnt_adr['m.mid joint2']] = sol_m['mid']
    d.qpos[jnt_adr['m.tip joint3']] = sol_m['tip']
    d.qpos[jnt_adr['Mr joint12']] = sol_m['mr12']
    for k in ['mr4', 'mr5', 'mr6']: d.qpos[jnt_adr['Mr link' + k[2:]]] = sol_m[k]
    d.qpos[jnt_adr['Ml joint']] = sol_m['ml13']
    for k in ['ml8', 'ml9', 'ml10', 'ml11']: d.qpos[jnt_adr['Ml link' + k[2:]]] = sol_m[k]

    mujoco.mj_forward(m, d)

# 渲染 4 阶段:
# 1. -50° 最大向外展开 (CAD 70° 极限)
# 2. 0° 自然平直直立 (20°)
# 3. 20° 贴红色平台限位
# 4. 80° 深弯成拳
stages = [
    (-50, "【-50° 最大向外展开】彻底展开至 CAD 70° 极限"),
    (0,   "【0° 自然平直位】整指直立，无向前倾斜微弯"),
    (20,  "【20° 贴底座限位】近节指骨平贴红色平台卡死"),
    (80,  "【80° 深弯握拳】平台挡死/中远节自适应包络")
]

renderer = mujoco.Renderer(m, 480, 480)
cam = mujoco.MjvCamera()
cam.azimuth = 180
cam.elevation = -12
cam.distance = 0.40
cam.lookat = [0.0, 0.0, 0.12]

font_path = "C:/Windows/Fonts/msyh.ttc"
font = ImageFont.truetype(font_path, 16) if os.path.exists(font_path) else ImageFont.load_default()

imgs = []
for deg, desc in stages:
    set_hand_pose(deg, deg, deg)
    renderer.update_scene(d, camera=cam)
    im = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(im)
    draw.rectangle([(10, 10), (470, 42)], fill=(0, 0, 0, 220))
    draw.text((15, 15), desc, fill=(255, 255, 255), font=font)
    imgs.append(im)

comb = Image.new('RGB', (480 * 4, 480))
for i, im in enumerate(imgs):
    comb.paste(im, (i * 480, 0))

out_path = r"C:\Users\admin\.gemini\antigravity\brain\761d08a2-a869-4bb7-a7af-dbcb54f6be54\full_range_outward_verified.png"
comb.save(out_path)
print("Saved 4-stage verification to:", out_path)

# 同时生成侧面视角的 [-50° vs 0° vs 20°] 对比图
cam_side = mujoco.MjvCamera()
cam_side.azimuth = 90
cam_side.elevation = -5
cam_side.distance = 0.38
cam_side.lookat = [0.0, 0.0, 0.13]

side_imgs = []
side_stages = [
    (-50, "【-50° 最大张开】彻底展开至 CAD 70° 极限"),
    (0,   "【0° 自然平直位】整指直立，无微弯前倾"),
    (20,  "【20° 贴底座限位】近节平贴底座红色平台卡死")
]
for deg, desc in side_stages:
    set_hand_pose(deg, deg, deg)
    renderer.update_scene(d, camera=cam_side)
    im = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(im)
    draw.rectangle([(10, 10), (470, 42)], fill=(0, 0, 0, 220))
    draw.text((15, 15), desc, fill=(255, 255, 255), font=font)
    side_imgs.append(im)

comb_side = Image.new('RGB', (480 * 3, 480))
for i, im in enumerate(side_imgs):
    comb_side.paste(im, (i * 480, 0))

out_side = r"C:\Users\admin\.gemini\antigravity\brain\761d08a2-a869-4bb7-a7af-dbcb54f6be54\outward_extension_side_comparison.png"
comb_side.save(out_side)
print("Saved side comparison to:", out_side)
