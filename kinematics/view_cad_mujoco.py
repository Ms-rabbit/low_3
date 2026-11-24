# -*- coding: utf-8 -*-
"""
=============================================================================
灵巧手真实 CAD 建模 3D 交互查看器 (彻底消除乱抖，稳定静止模式)
Launch Native MuJoCo CAD Viewer (Zero Gravity, No Collision Jitter, Smooth)
=============================================================================
修复说明:
  1. 关闭物理重力 (gravity = 0): 消除部件因自重下坠拉扯。
  2. 关闭网格间穿透接触 (disable contact): 彻底消除 39 个 STL 零部件相互挤压产生的“碰撞爆炸抖动”。
  3. 增加关节阻尼 (joint damping): 保证拖动关节时动作平滑顺畅，稳如泰山。
=============================================================================
"""

import os
import sys
import mujoco
import mujoco.viewer

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
URDF_PATH = os.path.join(PROJECT_ROOT, "3f-URDF", "urdf", "3f-URDF.urdf")
MESH_DIR = os.path.join(PROJECT_ROOT, "3f-URDF", "meshes")


def main():
    print("=" * 70)
    print("正在加载 SolidWorks 真实建模网格 (39 个 STL 零部件)...")
    print("=" * 70)

    if not os.path.exists(URDF_PATH):
        print(f"错误: 找不到 URDF 文件: {URDF_PATH}")
        return

    with open(URDF_PATH, 'r', encoding='utf-8') as f:
        urdf_content = f.read()

    # 规范化 mesh 路径
    clean_xml = urdf_content.replace("package://3f-URDF/meshes/", "")

    # 读取所有 39 个 STL 网格
    assets = {}
    for fname in os.listdir(MESH_DIR):
        if fname.lower().endswith('.stl'):
            fpath = os.path.join(MESH_DIR, fname)
            with open(fpath, 'rb') as f:
                assets[fname] = f.read()

    # 编译为 MuJoCo 模型
    model = mujoco.MjModel.from_xml_string(clean_xml, assets=assets)
    data = mujoco.MjData(model)

    # -------------------------------------------------------------------------
    # 核心稳定性设置 (彻底解决刚点开就乱动、狂抖、乱飞的问题)
    # -------------------------------------------------------------------------
    # 1. 关闭重力: 防止连杆在没有电机通电时自由下垂乱晃
    model.opt.gravity[:] = [0.0, 0.0, 0.0]

    # 2. 禁用网格间几何穿透排斥力 (mjDSBL_CONTACT):
    #    STL 销轴孔微小几何干涉会导致物理引擎施加巨大排斥力，禁用后彻底告别“抖动爆炸”
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT

    # 3. 为所有自由度赋予平稳阻尼，消除震荡
    model.dof_damping[:] = 2.0

    print(">> 物理稳定性优化已生效:")
    print("   [√] 重力已归零 (防止零件下坠)")
    print("   [√] 零件几何碰撞已禁用 (防止零件互相挤压乱抖)")
    print("   [√] 阻尼已增强 (动作极其平稳柔顺)")
    print("=" * 70)
    print("正在启动真实 CAD 3D 视窗...")
    print("使用技巧 (中文指引):")
    print("  * 鼠标左键拖动: 360° 旋转视角")
    print("  * 鼠标右键拖动: 放大/缩小 (缩放视角)")
    print("  * 鼠标滚轮/中键: 平移画面")
    print("  * 空格键 (Space): 暂停/恢复仿真")
    print("  * 右侧菜单栏 -> 点击 'Joint': 即可展开 38 个关节，滑动查看真实机械运动！")
    print("=" * 70)

    # 启动官方原生交互式 3D 视窗
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
