using System;

namespace HandHostApp.Utils;

/// <summary>
/// 灵巧手高精全闭环运动学解析与阶段自然耦合映射器
/// 严格基于 SolidWorks 真实 CAD 与 3f-URDF 机械限位和空间连杆几何：
/// 1. 软件限位完全匹配 URDF 物理极限：弯曲 [-50.0°, 90.0°]，侧摆 [-40.0°, 90.0°]；
/// 2. 两阶段分水岭：[-40°, +30°] 为第一阶段基节独立运动区间，[-110°, -40°] 为第二阶段欠驱动中远节自适应卷曲；
/// 3. 实物与 CAD 控制台基准对齐：当前物理整手在 CAD 控制台 110° 平直挺立位（URDF -20°）完成标零，
///    因此上位机电机 0° 对应 CAD 控制台 110° 挺立位（近节偏置 -40° 使得整指竖直向上挺拔）。
/// </summary>
public static class FingerKinematics
{
    // URDF 软件限位常量
    public const double BendLimitMinDeg = -50.0;
    public const double BendLimitMaxDeg = 90.0;
    public const double WaveLimitMinDeg = -5.0;
    public const double WaveLimitMaxDeg = 90.0;

    public const double PlatformContactDeg = 20.0; // 红色平台硬限位碰撞接触角

    /// <summary>
    /// 连杆机构非线性标定模型 (直接基于 3f-URDF 四连杆闭环几何：驱动曲柄 B0涡轮配合件-1 转角 rem -> 中节/指尖转角)
    /// 下位机第二阶段按 40:1 驱动曲柄转角 rem (0° ~ 70°)，URDF 四连杆放大比约 1.77x：
    /// Mid(rem) = clamp(7.0 + MidA1 * rem + MidA2 * rem^2, 7.0, MaxMidDeg)
    /// Tip(rem) = clamp(4.0 + TipB1 * rem + TipB2 * rem^2, 4.0, MaxTipDeg)
    /// 解析导数 (未触碰 URDF 90° 限位前):
    /// dMid/dRem = MidA1 + 2 * MidA2 * rem
    /// dTip/dRem = TipB1 + 2 * TipB2 * rem
    /// </summary>
    public static class LinkageCalibration
    {
        // 直接从 3f-URDF (linkage_solver.py GRID_LEFT: Δlr13 -> mid/tip) 拟合得到：
        // rem = 11.2° (-51.2°) -> Mid = 24.3°, Tip = 16.8°
        // rem = 38.5° (-78.5°) -> Mid = 73.2°, Tip = 52.8°
        // rem = 46.6° (-86.6°) -> Mid = 89.5°, Tip = 64.8° (与实物 6 组照片及 URDF 90° 限位一致)
        public static double MidA1 = 1.4735;
        public static double MidA2 = 0.00639;

        public static double TipB1 = 1.0857;
        public static double TipB2 = 0.00471;

        // URDF L.mid joint / L.tip joint 机械上限 (1.5708 rad = 90.0°)
        public static double MaxMidDeg = 90.0;
        public static double MaxTipDeg = 90.0;

        public static void EvalStage2Nonlinear(double remDeg, out double midDeg, out double tipDeg, out double dMid_dRem, out double dTip_dRem)
        {
            double rem = Math.Clamp(remDeg, 0.0, 70.0);
            double rawMid = 7.0 + (MidA1 * rem) + (MidA2 * rem * rem);
            double rawTip = 4.0 + (TipB1 * rem) + (TipB2 * rem * rem);

            if (rawMid >= MaxMidDeg)
            {
                midDeg = MaxMidDeg;
                dMid_dRem = 0.0;
            }
            else
            {
                midDeg = rawMid;
                dMid_dRem = MidA1 + (2.0 * MidA2 * rem);
            }

            if (rawTip >= MaxTipDeg)
            {
                tipDeg = MaxTipDeg;
                dTip_dRem = 0.0;
            }
            else
            {
                tipDeg = rawTip;
                dTip_dRem = TipB1 + (2.0 * TipB2 * rem);
            }
        }
    }

    public struct FingerJointAngles
    {
        public double ProxDeg;     // 近节指骨角度 (°) - 绕局部 X 轴旋转
        public double MidDeg;      // 中节指骨角度 (°) - 绕局部 X 轴旋转
        public double TipDeg;      // 远节指骨角度 (°) - 绕局部 X 轴旋转
        public bool IsStage2;      // 是否处于阶段 2 (平台限位介入)
        public double DProx_DMotor; // d(Prox)/d(motorBend) 解析导数
        public double DMid_DMotor;  // d(Mid)/d(motorBend) 解析导数
        public double DTip_DMotor;  // d(Tip)/d(motorBend) 解析导数
    }

    /// <summary>
    /// 解算手指三节空间角度 (输入主电机弯曲行程角度 J: -110° ~ +30°)
    /// 电机 0° 为实物标零基准位，对应 CAD 控制台 110° 平直挺立姿态
    /// 电机正向运动与 CAD 控制台、实际电机完全同向 (增大向外张开，减小向内卷曲抓取)
    /// </summary>
    /// <param name="jBendDeg">电机弯曲角度 (0° 对应挺立位)</param>
    /// <param name="isMidFinger">是否为对置中指 (旋转方向与左/右指相反)</param>
    public static FingerJointAngles SolveBendKinematics(double jBendDeg, bool isMidFinger = false)
    {
        // 实物与 CAD 控制台对齐映射：
        // CAD 控制台公式: jUrdf = 90.0 - cadDeg
        // 实物在 CAD 110° 平直挺立姿态处标零，即 cadDeg = 110.0 + jBendDeg
        // 映射至 3D CAD/URDF 运动学空间:
        // jUrdf = 90.0 - (110.0 + jBendDeg) = -20.0 - jBendDeg
        double jUrdf = -20.0 - jBendDeg;
        double j = Math.Clamp(jUrdf, BendLimitMinDeg, BendLimitMaxDeg);
        FingerJointAngles res = new FingerJointAngles();

        double prox;
        double mid;
        double tip;
        double dProx_dMotor;
        double dMid_dMotor;
        double dTip_dMotor;

        if (j <= 20.0)
        {
            // 当 j = -20° 时，prox = -40° (平直挺拔直立位)；当 j = 20° 时，prox = 0° (贴平底座限位)
            prox = j - 20.0;
        }
        else
        {
            // 阶段 2: 近节卡死在手掌底座平台上 (prox = 0°)
            prox = 0.0;
        }

        if (j <= 0.0)
        {
            // 向外张开至自然平直挺立阶段: 中远节保持平直无卷曲
            mid = 0.0;
            tip = 0.0;
            res.IsStage2 = false;
            dProx_dMotor = -1.0;
            dMid_dMotor  = 0.0;
            dTip_dMotor  = 0.0;
        }
        else if (j <= PlatformContactDeg)
        {
            // 阶段 1: [0°, 20°] 平直向底座靠拢微弯
            mid = 0.35 * j;
            tip = 0.20 * j;
            res.IsStage2 = false;
            dProx_dMotor = -1.0;
            dMid_dMotor  = -0.35;
            dTip_dMotor  = -0.20;
        }
        else
        {
            // 阶段 2: [20°, 90°] 近节平贴卡死在手掌底座平台上，连杆强迫中远节非线性自适应抓取卷曲
            double rem = j - PlatformContactDeg;
            LinkageCalibration.EvalStage2Nonlinear(rem, out mid, out tip, out double dMid_dRem, out double dTip_dRem);
            res.IsStage2 = true;
            dProx_dMotor = 0.0;
            dMid_dMotor  = -dMid_dRem; // d(rem)/d(jBendDeg) = -1.0
            dTip_dMotor  = -dTip_dRem;
        }

        if (isMidFinger)
        {
            // 对置中指位于 Y < 0 侧，旋转方向与左/右指相反
            res.ProxDeg = -prox;
            res.MidDeg  = -mid;
            res.TipDeg  = -tip;
            res.DProx_DMotor = -dProx_dMotor;
            res.DMid_DMotor  = -dMid_dMotor;
            res.DTip_DMotor  = -dTip_dMotor;
        }
        else
        {
            res.ProxDeg = prox;
            res.MidDeg  = mid;
            res.TipDeg  = tip;
            res.DProx_DMotor = dProx_dMotor;
            res.DMid_DMotor  = dMid_dMotor;
            res.DTip_DMotor  = dTip_dMotor;
        }

        return res;
    }

    // =========================================================================
    // 笛卡尔空间指尖 3D 运动学与速度雅可比解析 (用户提供之前向运动学与雅可比模型)
    // =========================================================================

    public struct Cartesian3D
    {
        public double X;
        public double Y;
        public double Z;

        public Cartesian3D(double x, double y, double z) { X = x; Y = y; Z = z; }

        public static Cartesian3D operator +(Cartesian3D a, Cartesian3D b) => new Cartesian3D(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Cartesian3D operator -(Cartesian3D a, Cartesian3D b) => new Cartesian3D(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Cartesian3D operator *(double s, Cartesian3D v) => new Cartesian3D(s * v.X, s * v.Y, s * v.Z);
        public static Cartesian3D operator /(Cartesian3D v, double s) => new Cartesian3D(v.X / s, v.Y / s, v.Z / s);

        public static double Dot(Cartesian3D a, Cartesian3D b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        public static Cartesian3D Cross(Cartesian3D a, Cartesian3D b) => new Cartesian3D(
            a.Y * b.Z - a.Z * b.Y,
            a.Z * b.X - a.X * b.Z,
            a.X * b.Y - a.Y * b.X
        );

        public double LengthSquared => X * X + Y * Y + Z * Z;
        public double Length => Math.Sqrt(LengthSquared);
    }

    public struct FingertipKinematicsResult
    {
        public Cartesian3D Position;          // 指尖空间 3D 位置 (单位: 米)
        public Cartesian3D LinearVelocity;    // 指尖空间线速度 (单位: 米/秒)
        public double EulerRollRad;           // 绕 X 轴总偏转角 (rad)
        public Cartesian3D EffectiveJacobian; // 欠驱动电机的空间速度响应向量 (米/rad)
    }

    // 结构几何偏置向量 (基于 SolidWorks 真实 CAD，单位: 米)
    private static readonly Cartesian3D V_Wave_Prox = new(0.0003, 0.0155, 0.1075);
    private static readonly Cartesian3D V_Prox_Mid  = new(-0.01, -0.034649, 0.040888);
    private static readonly Cartesian3D V_Mid_Tip   = new(0.0004, -0.018991, 0.022449);
    private static readonly Cartesian3D V_Tip_End   = new(0.0088, -0.015, 0.015);

    /// <summary>
    /// 绕局部 X 轴旋转向量
    /// </summary>
    private static Cartesian3D RotateX(Cartesian3D v, double thRad)
    {
        double c = Math.Cos(thRad);
        double s = Math.Sin(thRad);
        return new Cartesian3D(v.X, c * v.Y - s * v.Z, s * v.Y + c * v.Z);
    }

    /// <summary>
    /// 计算指尖在侧摆基座坐标系 (Wave Frame) 下的 3D 位姿、雅可比与线速度响应
    /// </summary>
    /// <param name="motorBendDeg">电机弯曲角度 (-110° ~ +30°)</param>
    /// <param name="motorVelDegS">电机角速度 (°/s)</param>
    /// <param name="isMidFinger">是否对置中指</param>
    public static FingertipKinematicsResult ComputeFingertipKinematics(double motorBendDeg, double motorVelDegS = 0.0, bool isMidFinger = false)
    {
        // 1. 获取三节关节角度
        var sol = SolveBendKinematics(motorBendDeg, isMidFinger);
        double qProx = sol.ProxDeg * (Math.PI / 180.0);
        double qMid  = sol.MidDeg  * (Math.PI / 180.0);
        double qTip  = sol.TipDeg  * (Math.PI / 180.0);

        // 2. 空间位置映射 (FK)
        Cartesian3D p0 = V_Wave_Prox;
        Cartesian3D p1 = p0 + RotateX(V_Prox_Mid, qProx);
        Cartesian3D p2 = p1 + RotateX(V_Mid_Tip, qProx + qMid);
        Cartesian3D pTip = p2 + RotateX(V_Tip_End, qProx + qMid + qTip);

        // 3. 速度映射 (雅可比矩阵 3 列)
        Cartesian3D ux = new Cartesian3D(1.0, 0.0, 0.0);
        Cartesian3D jv0 = Cartesian3D.Cross(ux, pTip - p0);
        Cartesian3D jv1 = Cartesian3D.Cross(ux, pTip - p1);
        Cartesian3D jv2 = Cartesian3D.Cross(ux, pTip - p2);

        // 4. 欠驱动机构连杆传动导数向量 C = dq / dq_motor (使用非线性四连杆校准模型解析导数)
        double cProx = sol.DProx_DMotor;
        double cMid  = sol.DMid_DMotor;
        double cTip  = sol.DTip_DMotor;

        // 5. 电机有效空间速度响应向量 (m/rad)
        Cartesian3D jEff = (cProx * jv0) + (cMid * jv1) + (cTip * jv2);

        // 6. 当前线速度 (m/s)
        double motorVelRadS = motorVelDegS * (Math.PI / 180.0);
        Cartesian3D vTip = motorVelRadS * jEff;

        return new FingertipKinematicsResult
        {
            Position = pTip,
            LinearVelocity = vTip,
            EulerRollRad = qProx + qMid + qTip,
            EffectiveJacobian = jEff
        };
    }

    /// <summary>
    /// 任务空间雅可比速度解析闭环控制 (RRMC):
    /// 输入指尖当前空间位置与目标空间位置，利用切线投影换算出电机所需的角速度 (°/s)
    /// </summary>
    /// <param name="currentMotorDeg">当前电机实际角度 (°)</param>
    /// <param name="targetPos">期望指尖空间目标 (米)</param>
    /// <param name="kp">笛卡尔位置增益 (1/s，默认 20.0)</param>
    /// <param name="isMidFinger">是否对置中指</param>
    /// <returns>电机期望角速度 (°/s)</returns>
    public static double SolveCartesianMotorVelocity(double currentMotorDeg, Cartesian3D targetPos, double kp = 20.0, bool isMidFinger = false)
    {
        var kin = ComputeFingertipKinematics(currentMotorDeg, 0.0, isMidFinger);
        Cartesian3D err = targetPos - kin.Position;

        // 期望末端移动速度向量 (m/s)
        Cartesian3D vDesired = kp * err;

        // 最小二乘投影到电机转动切线方向: v_motor = (J_eff^T * v_desired) / (||J_eff||^2 + lambda^2)
        double denom = kin.EffectiveJacobian.LengthSquared + 0.0001; // 防除零阻尼
        double motorVelRadS = Cartesian3D.Dot(kin.EffectiveJacobian, vDesired) / denom;
        double motorVelDegS = motorVelRadS * (180.0 / Math.PI);

        // 安全限速幅值 (最大 120°/s)
        return Math.Clamp(motorVelDegS, -120.0, 120.0);
    }

    // =========================================================================
    // 手掌绝对基坐标系下的 3D 正向运动学与有效雅可比矩阵解算 (Palm Coordinates)
    // =========================================================================

    public enum FingerId
    {
        F1_Right = 0,
        F2_Left  = 1,
        F3_Mid   = 2
    }

    public struct PalmFingertipKinematics
    {
        public Cartesian3D Position;          // 手掌基坐标系绝对空间位置 (m)
        public Cartesian3D JacobianWave;       // 侧摆角速度向指尖线速度雅可比向量 (m/rad)
        public Cartesian3D JacobianBend;       // 弯曲电机角速度向指尖线速度有效雅可比向量 (m/rad)
    }

    private static Cartesian3D RotateZ(Cartesian3D v, double thRad)
    {
        double c = Math.Cos(thRad);
        double s = Math.Sin(thRad);
        return new Cartesian3D(c * v.X - s * v.Y, s * v.X + c * v.Y, v.Z);
    }

    /// <summary>
    /// 计算手指在手掌基座坐标系 (Base Link Frame) 下的绝对指尖位置与雅可比矩阵
    /// </summary>
    public static PalmFingertipKinematics ComputePalmFingertipKinematics(double bendDeg, double waveDeg, FingerId finger)
    {
        if (finger == FingerId.F3_Mid)
        {
            // 中指：1-DOF (Bend J3)，位于掌心对侧
            var sol = SolveBendKinematics(bendDeg, isMidFinger: true);
            double qProx = sol.ProxDeg * (Math.PI / 180.0);
            double qMid  = sol.MidDeg  * (Math.PI / 180.0);
            double qTip  = sol.TipDeg  * (Math.PI / 180.0);

            Cartesian3D p0 = new Cartesian3D(-0.0003, -0.058919, 0.11986);
            Cartesian3D v1 = RotateX(new Cartesian3D(0.01, 0.033879, 0.040758), qProx);
            Cartesian3D v2 = RotateX(new Cartesian3D(-0.0004, 0.019433, 0.022855), qProx + qMid);
            Cartesian3D v3 = RotateX(new Cartesian3D(-0.0088, 0.015, 0.015), qProx + qMid + qTip);

            Cartesian3D p1 = p0 + v1;
            Cartesian3D p2 = p1 + v2;
            Cartesian3D pTip = p2 + v3;

            Cartesian3D ux = new Cartesian3D(1.0, 0.0, 0.0);
            Cartesian3D jv0 = Cartesian3D.Cross(ux, pTip - p0);
            Cartesian3D jv1 = Cartesian3D.Cross(ux, pTip - p1);
            Cartesian3D jv2 = Cartesian3D.Cross(ux, pTip - p2);

            // 欠驱动连杆非线性导数投影 (dq/d_motorBend)
            double cProx = sol.DProx_DMotor;
            double cMid  = sol.DMid_DMotor;
            double cTip  = sol.DTip_DMotor;

            Cartesian3D jBend = (cProx * jv0) + (cMid * jv1) + (cTip * jv2);

            return new PalmFingertipKinematics
            {
                Position = pTip,
                JacobianWave = new Cartesian3D(0, 0, 0),
                JacobianBend = jBend
            };
        }
        else if (finger == FingerId.F1_Right)
        {
            // 右指 (F1)：2-DOF (Bend J1 + Wave J4)
            var sol = SolveBendKinematics(bendDeg, isMidFinger: false);
            double qProx = sol.ProxDeg * (Math.PI / 180.0);
            double qMid  = sol.MidDeg  * (Math.PI / 180.0);
            double qTip  = sol.TipDeg  * (Math.PI / 180.0);
            double qWave = waveDeg * (Math.PI / 180.0);

            Cartesian3D pMount = new Cartesian3D(-0.03462, 0.014862, 0.0125);
            Cartesian3D vWP = RotateZ(new Cartesian3D(0.0012198, 0.015218, 0.10764), qWave);
            Cartesian3D p0 = pMount + vWP;

            Cartesian3D v1 = RotateX(new Cartesian3D(-0.01, -0.034068, 0.040465), qProx);
            Cartesian3D v2 = RotateX(new Cartesian3D(0.0004, -0.019539, 0.022764), qProx + qMid);
            Cartesian3D v3 = RotateX(new Cartesian3D(0.0088, -0.015, 0.015), qProx + qMid + qTip);

            Cartesian3D p1 = p0 + RotateZ(v1, qWave);
            Cartesian3D p2 = p1 + RotateZ(v2, qWave);
            Cartesian3D pTip = p2 + RotateZ(v3, qWave);

            Cartesian3D uz = new Cartesian3D(0.0, 0.0, 1.0);
            Cartesian3D jWave = Cartesian3D.Cross(uz, pTip - pMount);

            Cartesian3D ux = RotateZ(new Cartesian3D(1.0, 0.0, 0.0), qWave);
            Cartesian3D jv0 = Cartesian3D.Cross(ux, pTip - p0);
            Cartesian3D jv1 = Cartesian3D.Cross(ux, pTip - p1);
            Cartesian3D jv2 = Cartesian3D.Cross(ux, pTip - p2);

            // 欠驱动连杆非线性导数投影 (dq/d_motorBend)
            double cProx = sol.DProx_DMotor;
            double cMid  = sol.DMid_DMotor;
            double cTip  = sol.DTip_DMotor;

            Cartesian3D jBend = (cProx * jv0) + (cMid * jv1) + (cTip * jv2);

            return new PalmFingertipKinematics
            {
                Position = pTip,
                JacobianWave = jWave,
                JacobianBend = jBend
            };
        }
        else // FingerId.F2_Left
        {
            // 左指 (F2)：2-DOF (Bend J2 + Wave J5)
            // 在 URDF 中，left link1 的旋转角为 -j5
            var sol = SolveBendKinematics(bendDeg, isMidFinger: false);
            double qProx = sol.ProxDeg * (Math.PI / 180.0);
            double qMid  = sol.MidDeg  * (Math.PI / 180.0);
            double qTip  = sol.TipDeg  * (Math.PI / 180.0);
            double qUrdfWave = -waveDeg * (Math.PI / 180.0);

            Cartesian3D pMount = new Cartesian3D(0.0337, 0.014581, 0.0125);
            Cartesian3D vWP = RotateZ(new Cartesian3D(0.0003, 0.0155, 0.1075), qUrdfWave);
            Cartesian3D p0 = pMount + vWP;

            Cartesian3D v1 = RotateX(new Cartesian3D(-0.01, -0.034649, 0.040888), qProx);
            Cartesian3D v2 = RotateX(new Cartesian3D(0.0004, -0.018991, 0.022449), qProx + qMid);
            Cartesian3D v3 = RotateX(new Cartesian3D(0.0088, -0.015, 0.015), qProx + qMid + qTip);

            Cartesian3D p1 = p0 + RotateZ(v1, qUrdfWave);
            Cartesian3D p2 = p1 + RotateZ(v2, qUrdfWave);
            Cartesian3D pTip = p2 + RotateZ(v3, qUrdfWave);

            // d(qUrdfWave)/d(waveDeg) = -1.0
            Cartesian3D uz = new Cartesian3D(0.0, 0.0, 1.0);
            Cartesian3D jWave = -1.0 * Cartesian3D.Cross(uz, pTip - pMount);

            Cartesian3D ux = RotateZ(new Cartesian3D(1.0, 0.0, 0.0), qUrdfWave);
            Cartesian3D jv0 = Cartesian3D.Cross(ux, pTip - p0);
            Cartesian3D jv1 = Cartesian3D.Cross(ux, pTip - p1);
            Cartesian3D jv2 = Cartesian3D.Cross(ux, pTip - p2);

            // 欠驱动连杆非线性导数投影 (dq/d_motorBend)
            double cProx = sol.DProx_DMotor;
            double cMid  = sol.DMid_DMotor;
            double cTip  = sol.DTip_DMotor;

            Cartesian3D jBend = (cProx * jv0) + (cMid * jv1) + (cTip * jv2);

            return new PalmFingertipKinematics
            {
                Position = pTip,
                JacobianWave = jWave,
                JacobianBend = jBend
            };
        }
    }

    /// <summary>
    /// 2-DOF 笛卡尔解析速度闭环控制 (Damped Least Squares RRMC):
    /// 计算使指尖追随 targetPos 期望位置所需的电机角速度 (°/s)
    /// </summary>
    public static (double velBendDegS, double velWaveDegS) SolveCartesian2DOFMotorVelocities(
        double curBendDeg, double curWaveDeg, Cartesian3D targetPos,
        FingerId finger, double kp = 18.0, double maxVelDegS = 60.0)
    {
        var kin = ComputePalmFingertipKinematics(curBendDeg, curWaveDeg, finger);
        Cartesian3D err = targetPos - kin.Position;
        Cartesian3D vDes = kp * err;

        // J = [JacobianWave, JacobianBend] (3x2)
        // A = J^T * J + lambda^2 * I (2x2)
        const double lambda2 = 1e-4;
        double j11 = kin.JacobianWave.LengthSquared + lambda2;
        double j12 = Cartesian3D.Dot(kin.JacobianWave, kin.JacobianBend);
        double j22 = kin.JacobianBend.LengthSquared + lambda2;
        double det = j11 * j22 - j12 * j12;
        if (Math.Abs(det) < 1e-9) det = 1e-9;

        double w1 = Cartesian3D.Dot(kin.JacobianWave, vDes);
        double w2 = Cartesian3D.Dot(kin.JacobianBend, vDes);

        double qdotWaveRad = (j22 * w1 - j12 * w2) / det;
        double qdotBendRad = (-j12 * w1 + j11 * w2) / det;

        double qdotWaveDeg = qdotWaveRad * (180.0 / Math.PI);
        double qdotBendDeg = qdotBendRad * (180.0 / Math.PI);

        // 速度限幅
        qdotWaveDeg = Math.Clamp(qdotWaveDeg, -maxVelDegS, maxVelDegS);
        qdotBendDeg = Math.Clamp(qdotBendDeg, -maxVelDegS * 2.0, maxVelDegS * 2.0);

        return (qdotBendDeg, qdotWaveDeg);
    }

    /// <summary>
    /// 1-DOF 笛卡尔解析速度闭环控制 (针对中指矢状面纵向弯曲)
    /// </summary>
    public static double SolveCartesian1DOFMotorVelocity(
        double curBendDeg, Cartesian3D targetPos,
        double kp = 18.0, double maxVelDegS = 90.0)
    {
        var kin = ComputePalmFingertipKinematics(curBendDeg, 0.0, FingerId.F3_Mid);
        Cartesian3D err = targetPos - kin.Position;
        Cartesian3D vDes = kp * err;

        const double lambda2 = 1e-4;
        double denom = kin.JacobianBend.LengthSquared + lambda2;
        double qdotBendRad = Cartesian3D.Dot(kin.JacobianBend, vDes) / denom;
        double qdotBendDeg = qdotBendRad * (180.0 / Math.PI);

        return Math.Clamp(qdotBendDeg, -maxVelDegS, maxVelDegS);
    }

    // =========================================================================
    // 高精度全局逆运动学解算 (Global Grid + Levenberg-Marquardt) 与可达空间计算
    // =========================================================================

    public struct InverseKinematicsResult
    {
        public double BendDeg;               // 解算最优弯曲电机角 (°)
        public double WaveDeg;               // 解算最优侧摆电机角 (°)
        public Cartesian3D SolvedPosition;   // 解算角对应的正运动学指尖位置 (m) — 即工作空间最近可达点
        public double ResidualMm;            // 目标点到工作空间最近可达点的几何不可达残差 (mm)
        public bool IsReachable;             // 是否在可达工作空间曲面上 (ResidualMm <= 1.5 mm)
    }

    public struct WorkspaceBounds
    {
        public double MinXMm;
        public double MaxXMm;
        public double MinYMm;
        public double MaxYMm;
        public double MinZMm;
        public double MaxZMm;
        public int BendSteps;
        public int WaveSteps;
        public Cartesian3D[,] SamplePoints;  // [bendIdx, waveIdx] (m)
    }

    /// <summary>
    /// 统一计算第一阶段/第二阶段有效弯曲电机行程角，确保 3D URDF 与笛卡尔实际位置解算 100% 同源对齐。
    /// 注意：firmwareMidAngleDeg 必须传入下位机 CAN 原始上报的 MidAnglesDeg (即电机第二阶段 1:1 行程 curl_deg，
    /// 切勿传入已经过非线性运动学映射后的 CAD 中节指骨角 Joints[i].MidCurrentAngleDeg！)
    /// </summary>
    public static double GetEffectiveBendDeg(
        double baseAngleDeg,
        double firmwareMidAngleDeg,
        double interpolatedDeg,
        bool isCartesianMode,
        double minBendDeg = -110.0,
        double maxBendDeg = 30.0)
    {
        double lo = Math.Min(minBendDeg, maxBendDeg);
        double hi = Math.Max(minBendDeg, maxBendDeg);
        double eff;
        if (firmwareMidAngleDeg > 0.5)
        {
            // 下位机 tmc_contrl.c 中 g_mid_actual_deg = pulse_offset / PULSES_PER_JOINT_DEG，
            // 与 curl_deg = -40 - target_deg 为 1:1 映射关系
            eff = -40.0 - firmwareMidAngleDeg;
        }
        else if ((baseAngleDeg <= -35.0 || isCartesianMode) && interpolatedDeg < -40.0)
        {
            // 实物基节已靠死在底座平台，上位机指令深入推进到第二阶段欠驱动卷曲
            eff = interpolatedDeg;
        }
        else
        {
            eff = baseAngleDeg;
        }
        return Math.Clamp(eff, lo, hi);
    }

    /// <summary>
    /// 分支连续全局混合逆运动学解算 (局部热启动精修 + 粗网格全局搜索 + 防跨支跳变正则化):
    /// 1. 目标点位于可达曲面上 (Residual <= 3.0mm) 时，保证全局最优 0.00mm 精确收敛；
    /// 2. 目标点不可达 (位于工作空间外) 时，加入关节跳变惩罚 (0.35 mm/°)，优先保持在当前连续分支上平滑逼近，
    ///    彻底杜绝因 1~2mm 拖动导致解算角度跨支 120° 猛甩至对侧极限位！
    /// </summary>
    public static InverseKinematicsResult SolveGlobalInverseKinematics(
        Cartesian3D targetPos,
        FingerId finger,
        double bendMinDeg = -100.0,
        double bendMaxDeg = 30.0,
        double waveMinDeg = -5.0,
        double waveMaxDeg = 90.0,
        double? hintBendDeg = null,
        double? hintWaveDeg = null)
    {
        double bMin = Math.Min(bendMinDeg, bendMaxDeg);
        double bMax = Math.Max(bendMinDeg, bendMaxDeg);
        double wMin = Math.Min(waveMinDeg, waveMaxDeg);
        double wMax = Math.Max(waveMinDeg, waveMaxDeg);

        if (finger == FingerId.F3_Mid)
        {
            return SolveGlobalIK1DOF(targetPos, bMin, bMax, hintBendDeg);
        }

        // 0. 若提供当前姿态参考 (hint)，先从当前分支执行局部 LM 精修，作为连续分支基准解
        bool hasHint = hintBendDeg.HasValue && hintWaveDeg.HasValue;
        double hb = Math.Clamp(hintBendDeg ?? 0.0, bMin, bMax);
        double hw = Math.Clamp(hintWaveDeg ?? 0.0, wMin, wMax);
        var localSol = hasHint
            ? Refine2DOFLevenbergMarquardt(targetPos, finger, hb, hw, bMin, bMax, wMin, wMax)
            : (bend: hb, wave: hw, pos: ComputePalmFingertipKinematics(hb, hw, finger).Position, cost: double.PositiveInfinity);
        double localMm = hasHint ? Math.Sqrt(localSol.cost) * 1000.0 : double.PositiveInfinity;

        // 1. 粗网格全局扫描 (27 x 20 = 540 点，耗时 < 0.05 ms)
        const int nB = 27;
        const int nW = 20;
        var candidates = new (double cost, double b, double w)[nB * nW];
        int idx = 0;
        for (int ib = 0; ib < nB; ib++)
        {
            double b = bMin + (bMax - bMin) * ib / (nB - 1);
            for (int iw = 0; iw < nW; iw++)
            {
                double w = wMin + (wMax - wMin) * iw / (nW - 1);
                var p = ComputePalmFingertipKinematics(b, w, finger).Position;
                double cost = (targetPos - p).LengthSquared;
                candidates[idx++] = (cost, b, w);
            }
        }

        Array.Sort(candidates, 0, idx, System.Collections.Generic.Comparer<(double cost, double b, double w)>.Create(
            (a, b) => a.cost.CompareTo(b.cost)));

        // 2. 选取最多 3 个空间分散的全局起点
        var seeds = new System.Collections.Generic.List<(double b, double w)>(3);
        for (int i = 0; i < idx && seeds.Count < 3; i++)
        {
            double cb = candidates[i].b;
            double cw = candidates[i].w;
            bool distinct = true;
            for (int s = 0; s < seeds.Count; s++)
            {
                if (Math.Abs(cb - seeds[s].b) < 12.0 && Math.Abs(cw - seeds[s].w) < 12.0)
                {
                    distinct = false;
                    break;
                }
            }
            if (distinct)
            {
                seeds.Add((cb, cw));
            }
        }

        // 3. 对全局候选起点精修，求全局最近点
        double globalCost = double.PositiveInfinity;
        double globalBend = hb;
        double globalWave = hw;
        Cartesian3D globalPos = localSol.pos;

        foreach (var (sb, sw) in seeds)
        {
            var (rb, rw, rp, rCost) = Refine2DOFLevenbergMarquardt(targetPos, finger, sb, sw, bMin, bMax, wMin, wMax);
            double rMm = Math.Sqrt(rCost) * 1000.0;
            double bestMm = Math.Sqrt(globalCost) * 1000.0;

            bool isBetter = rCost < globalCost - 1e-10;
            if (!isBetter && hasHint && Math.Abs(rMm - bestMm) < 0.05)
            {
                double distNew = (rb - hb) * (rb - hb) + (rw - hw) * (rw - hw);
                double distOld = (globalBend - hb) * (globalBend - hb) + (globalWave - hw) * (globalWave - hw);
                if (distNew < distOld) isBetter = true;
            }

            if (isBetter)
            {
                globalCost = rCost;
                globalBend = rb;
                globalWave = rw;
                globalPos = rp;
            }
        }

        double globalMm = Math.Sqrt(globalCost) * 1000.0;

        // 4. 分支连续性裁决：
        //    - 若无参考位姿，或全局解确实可达 (<= 3.0mm) 而当前分支明显不可达 -> 采用全局最优可达解；
        //    - 若目标本身处于不可达悬空区 (> 3.0mm) -> 施加关节跳变正则化惩罚 (0.35 mm/°)，
        //      避免为了 1~2mm 的微小距离差而跨支 120° 猛甩到对侧限位！
        bool useGlobal = !hasHint;
        if (hasHint)
        {
            if (globalMm <= 3.0 && localMm > globalMm + 1.0)
            {
                useGlobal = true;
            }
            else
            {
                const double jumpPenaltyMmPerDeg = 0.35;
                double jumpGlobal = Math.Sqrt((globalBend - hb) * (globalBend - hb) + (globalWave - hw) * (globalWave - hw));
                double jumpLocal  = Math.Sqrt((localSol.bend - hb) * (localSol.bend - hb) + (localSol.wave - hw) * (localSol.wave - hw));
                double scoreGlobal = globalMm + jumpPenaltyMmPerDeg * jumpGlobal;
                double scoreLocal  = localMm  + jumpPenaltyMmPerDeg * jumpLocal;
                useGlobal = scoreGlobal < scoreLocal - 0.1;
            }
        }

        double finalBend = useGlobal ? globalBend : localSol.bend;
        double finalWave = useGlobal ? globalWave : localSol.wave;
        Cartesian3D finalPos = useGlobal ? globalPos : localSol.pos;
        double finalMm = useGlobal ? globalMm : localMm;

        return new InverseKinematicsResult
        {
            BendDeg = finalBend,
            WaveDeg = finalWave,
            SolvedPosition = finalPos,
            ResidualMm = finalMm,
            IsReachable = finalMm <= 1.5
        };
    }

    private static (double bend, double wave, Cartesian3D pos, double cost) Refine2DOFLevenbergMarquardt(
        Cartesian3D targetPos, FingerId finger,
        double b0, double w0,
        double bMin, double bMax, double wMin, double wMax)
    {
        double b = Math.Clamp(b0, bMin, bMax);
        double w = Math.Clamp(w0, wMin, wMax);
        double lam = 1e-6;

        var kin = ComputePalmFingertipKinematics(b, w, finger);
        var err = targetPos - kin.Position;
        double cost = err.LengthSquared;

        for (int iter = 0; iter < 30; iter++)
        {
            if (cost < 1e-13) break;

            var jb = kin.JacobianBend;
            var jw = kin.JacobianWave;

            double j11 = jb.LengthSquared + lam;
            double j12 = Cartesian3D.Dot(jb, jw);
            double j22 = jw.LengthSquared + lam;
            double det = j11 * j22 - j12 * j12;

            if (Math.Abs(det) < 1e-18)
            {
                lam = Math.Min(1e2, lam * 10.0);
                continue;
            }

            double g1 = Cartesian3D.Dot(jb, err);
            double g2 = Cartesian3D.Dot(jw, err);

            double dbRad = (j22 * g1 - j12 * g2) / det;
            double dwRad = (-j12 * g1 + j11 * g2) / det;

            double dbDeg = Math.Clamp(dbRad * (180.0 / Math.PI), -25.0, 25.0);
            double dwDeg = Math.Clamp(dwRad * (180.0 / Math.PI), -25.0, 25.0);

            double nb = Math.Clamp(b + dbDeg, bMin, bMax);
            double nw = Math.Clamp(w + dwDeg, wMin, wMax);

            // 若某个自由度撞到限位边界，改为对另一自由度做 1D 精确牛顿步
            bool bHit = (nb == bMin && dbDeg < 0) || (nb == bMax && dbDeg > 0);
            bool wHit = (nw == wMin && dwDeg < 0) || (nw == wMax && dwDeg > 0);
            if (bHit && !wHit)
            {
                double nwStep = (Cartesian3D.Dot(jw, err) / (jw.LengthSquared + lam)) * (180.0 / Math.PI);
                nw = Math.Clamp(w + Math.Clamp(nwStep, -25.0, 25.0), wMin, wMax);
            }
            else if (wHit && !bHit)
            {
                double nbStep = (Cartesian3D.Dot(jb, err) / (jb.LengthSquared + lam)) * (180.0 / Math.PI);
                nb = Math.Clamp(b + Math.Clamp(nbStep, -25.0, 25.0), bMin, bMax);
            }

            var nKin = ComputePalmFingertipKinematics(nb, nw, finger);
            var nErr = targetPos - nKin.Position;
            double nCost = nErr.LengthSquared;

            if (nCost < cost)
            {
                double delta = cost - nCost;
                double stepNorm = Math.Abs(nb - b) + Math.Abs(nw - w);
                b = nb;
                w = nw;
                kin = nKin;
                err = nErr;
                cost = nCost;
                lam = Math.Max(1e-9, lam * 0.3);
                if (delta < 1e-14 && stepNorm < 1e-4) break;
            }
            else
            {
                lam = Math.Min(1e2, lam * 5.0);
            }
        }

        // 末段局部坐标微调 (消除 Stage1/Stage2 分段导数折点附近残余误差)
        double step = 0.25;
        for (int k = 0; k < 6; k++)
        {
            bool moved = false;
            foreach (var (db, dw) in new[] { (step, 0.0), (-step, 0.0), (0.0, step), (0.0, -step) })
            {
                double nb = Math.Clamp(b + db, bMin, bMax);
                double nw = Math.Clamp(w + dw, wMin, wMax);
                var nKin = ComputePalmFingertipKinematics(nb, nw, finger);
                double nCost = (targetPos - nKin.Position).LengthSquared;
                if (nCost < cost)
                {
                    b = nb;
                    w = nw;
                    kin = nKin;
                    cost = nCost;
                    moved = true;
                }
            }
            if (!moved) step *= 0.35;
        }

        return (b, w, kin.Position, cost);
    }

    private static InverseKinematicsResult SolveGlobalIK1DOF(
        Cartesian3D targetPos, double bMin, double bMax, double? hintBendDeg)
    {
        static double GoldenRefine1D(Cartesian3D tgt, double lo, double hi)
        {
            const double invPhi = 0.6180339887498949;
            double c1 = hi - (hi - lo) * invPhi;
            double c2 = lo + (hi - lo) * invPhi;
            double f1 = (tgt - ComputePalmFingertipKinematics(c1, 0.0, FingerId.F3_Mid).Position).LengthSquared;
            double f2 = (tgt - ComputePalmFingertipKinematics(c2, 0.0, FingerId.F3_Mid).Position).LengthSquared;
            for (int iter = 0; iter < 32; iter++)
            {
                if (f1 < f2)
                {
                    hi = c2; c2 = c1; f2 = f1;
                    c1 = hi - (hi - lo) * invPhi;
                    f1 = (tgt - ComputePalmFingertipKinematics(c1, 0.0, FingerId.F3_Mid).Position).LengthSquared;
                }
                else
                {
                    lo = c1; c1 = c2; f1 = f2;
                    c2 = lo + (hi - lo) * invPhi;
                    f2 = (tgt - ComputePalmFingertipKinematics(c2, 0.0, FingerId.F3_Mid).Position).LengthSquared;
                }
            }
            return 0.5 * (lo + hi);
        }

        const int nB = 66;
        double step = (bMax - bMin) / (nB - 1);
        double bestGlobalCost = double.PositiveInfinity;
        double bestGlobalB = Math.Clamp(hintBendDeg ?? 0.0, bMin, bMax);

        for (int i = 0; i < nB; i++)
        {
            double b = bMin + step * i;
            var p = ComputePalmFingertipKinematics(b, 0.0, FingerId.F3_Mid).Position;
            double c = (targetPos - p).LengthSquared;
            if (c < bestGlobalCost)
            {
                bestGlobalCost = c;
                bestGlobalB = b;
            }
        }

        double globalB = GoldenRefine1D(targetPos, Math.Max(bMin, bestGlobalB - step * 1.5), Math.Min(bMax, bestGlobalB + step * 1.5));
        var globalPos = ComputePalmFingertipKinematics(globalB, 0.0, FingerId.F3_Mid).Position;
        double globalMm = (targetPos - globalPos).Length * 1000.0;

        double optB = globalB;
        Cartesian3D optPos = globalPos;
        double residualMm = globalMm;

        // 若有参考角度且目标不在弧线上 (> 3.0mm)，施加分支连续性约束，防止 1D 弧线对折处跳变
        if (hintBendDeg.HasValue && globalMm > 3.0)
        {
            double hb = Math.Clamp(hintBendDeg.Value, bMin, bMax);
            // 从当前角度沿负梯度方向做局部局部极小值跟踪
            double localB = hb;
            double localCost = (targetPos - ComputePalmFingertipKinematics(localB, 0.0, FingerId.F3_Mid).Position).LengthSquared;
            double s = 2.0;
            for (int iter = 0; iter < 40; iter++)
            {
                double bPlus = Math.Clamp(localB + s, bMin, bMax);
                double bMinus = Math.Clamp(localB - s, bMin, bMax);
                double cPlus = (targetPos - ComputePalmFingertipKinematics(bPlus, 0.0, FingerId.F3_Mid).Position).LengthSquared;
                double cMinus = (targetPos - ComputePalmFingertipKinematics(bMinus, 0.0, FingerId.F3_Mid).Position).LengthSquared;
                if (cPlus < localCost && cPlus <= cMinus)
                {
                    localB = bPlus; localCost = cPlus;
                }
                else if (cMinus < localCost)
                {
                    localB = bMinus; localCost = cMinus;
                }
                else
                {
                    s *= 0.5;
                    if (s < 1e-3) break;
                }
            }
            var localPos = ComputePalmFingertipKinematics(localB, 0.0, FingerId.F3_Mid).Position;
            double localMm = (targetPos - localPos).Length * 1000.0;

            const double jumpPenaltyMmPerDeg = 0.35;
            double scoreGlobal = globalMm + jumpPenaltyMmPerDeg * Math.Abs(globalB - hb);
            double scoreLocal  = localMm  + jumpPenaltyMmPerDeg * Math.Abs(localB - hb);
            if (scoreLocal <= scoreGlobal + 0.1)
            {
                optB = localB;
                optPos = localPos;
                residualMm = localMm;
            }
        }

        return new InverseKinematicsResult
        {
            BendDeg = optB,
            WaveDeg = 0.0,
            SolvedPosition = optPos,
            ResidualMm = residualMm,
            IsReachable = residualMm <= 1.5
        };
    }

    /// <summary>
    /// 计算指定手指在当前关节限位下的手掌基座坐标系 (Base Link) 可达空间包围盒及采样曲面点阵
    /// </summary>
    public static WorkspaceBounds ComputeFingerWorkspace(
        FingerId finger,
        double bendMinDeg = -100.0,
        double bendMaxDeg = 30.0,
        double waveMinDeg = -5.0,
        double waveMaxDeg = 90.0,
        int bendSteps = 27,
        int waveSteps = 19)
    {
        double bMin = Math.Min(bendMinDeg, bendMaxDeg);
        double bMax = Math.Max(bendMinDeg, bendMaxDeg);
        double wMin = Math.Min(waveMinDeg, waveMaxDeg);
        double wMax = Math.Max(waveMinDeg, waveMaxDeg);

        int nB = Math.Max(2, bendSteps);
        int nW = finger == FingerId.F3_Mid ? 1 : Math.Max(2, waveSteps);

        var grid = new Cartesian3D[nB, nW];
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;

        for (int ib = 0; ib < nB; ib++)
        {
            double b = bMin + (bMax - bMin) * ib / (nB - 1);
            for (int iw = 0; iw < nW; iw++)
            {
                double w = nW == 1 ? 0.0 : (wMin + (wMax - wMin) * iw / (nW - 1));
                var p = ComputePalmFingertipKinematics(b, w, finger).Position;
                grid[ib, iw] = p;

                double xMm = p.X * 1000.0;
                double yMm = p.Y * 1000.0;
                double zMm = p.Z * 1000.0;
                if (xMm < minX) minX = xMm;
                if (xMm > maxX) maxX = xMm;
                if (yMm < minY) minY = yMm;
                if (yMm > maxY) maxY = yMm;
                if (zMm < minZ) minZ = zMm;
                if (zMm > maxZ) maxZ = zMm;
            }
        }

        return new WorkspaceBounds
        {
            MinXMm = Math.Round(minX, 1),
            MaxXMm = Math.Round(maxX, 1),
            MinYMm = Math.Round(minY, 1),
            MaxYMm = Math.Round(maxY, 1),
            MinZMm = Math.Round(minZ, 1),
            MaxZMm = Math.Round(maxZ, 1),
            BendSteps = nB,
            WaveSteps = nW,
            SamplePoints = grid
        };
    }
}
