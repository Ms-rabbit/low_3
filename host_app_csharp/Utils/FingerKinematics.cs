using System;

namespace HandHostApp.Utils;

/// <summary>
/// 灵巧手高精全闭环运动学解析与阶段自然耦合映射器
/// 严格基于 SolidWorks 真实 CAD 与 3f-URDF 机械限位和空间连杆几何：
/// 1. 软件限位完全匹配 URDF 物理极限：弯曲 [-50.0°, 90.0°]，侧摆 [-40.0°, 90.0°]；
/// 2. 20° 底座平台机械硬限位自然耦合：0°~20° 为阶段1平直直立位向底座贴近，20°~90° 为阶段2平台卡死中节自适应卷曲。
/// </summary>
public static class FingerKinematics
{
    // URDF 软件限位常量
    public const double BendLimitMinDeg = -50.0;
    public const double BendLimitMaxDeg = 90.0;
    public const double WaveLimitMinDeg = -40.0;
    public const double WaveLimitMaxDeg = 90.0;

    public const double PlatformContactDeg = 20.0; // 红色平台硬限位碰撞接触角

    public struct FingerJointAngles
    {
        public double ProxDeg; // 近节指骨角度 (°)
        public double MidDeg;  // 中节指骨角度 (°)
        public double TipDeg;  // 远节指骨角度 (°)
        public bool IsStage2;  // 是否处于阶段 2 (平台限位介入)
    }

    /// <summary>
    /// 解算手指三节空间角度 (输入主电机弯曲行程角度 J: -50° ~ +90°)
    /// </summary>
    public static FingerJointAngles SolveBendKinematics(double jBendDeg)
    {
        // 实物对齐映射：实物反馈/目标角度范围为 [0.0°, 140.0°] (0°为握拳限位，140°为向外张开)
        // 映射至 3D CAD/URDF 运动学空间 [-50.0°, +90.0°]：
        // 0.0° -> +90.0° (握拳/阶段2平台贴合)，90.0° -> 0.0° (自然直立位)，140.0° -> -50.0° (向外张开到位)
        double jUrdf = (jBendDeg >= 0.0 && jBendDeg <= 140.0) ? (90.0 - jBendDeg) : jBendDeg;
        double j = Math.Clamp(jUrdf, BendLimitMinDeg, BendLimitMaxDeg);
        FingerJointAngles res = new FingerJointAngles();

        if (j <= 0.0)
        {
            // 向外张开至 CAD 极限 (当 J=-50° 时，近节张开 70°，J=0° 为自然直立位 20°)
            res.ProxDeg = 20.0 - j;
            res.MidDeg = 0.0;
            res.TipDeg = 0.0;
            res.IsStage2 = false;
        }
        else if (j <= PlatformContactDeg)
        {
            // 阶段 1: [0°, 20°] 平直向底座靠拢
            double t = j / PlatformContactDeg;
            res.ProxDeg = 20.0 * (1.0 - t); // 从 20° 逐渐贴平至 0°
            res.MidDeg = 0.35 * j;
            res.TipDeg = 0.20 * j;
            res.IsStage2 = false;
        }
        else
        {
            // 阶段 2: [20°, 90°] 近节平贴卡死在手掌底座平台上，连杆强迫中远节自适应抓取卷曲
            res.ProxDeg = 0.0;
            double rem = j - PlatformContactDeg;
            res.MidDeg = 7.0 + 0.95 * rem;
            res.TipDeg = 4.0 + 0.70 * rem;
            res.IsStage2 = true;
        }

        return res;
    }
}
