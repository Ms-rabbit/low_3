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
    public const double WaveLimitMinDeg = -40.0;
    public const double WaveLimitMaxDeg = 90.0;

    public const double PlatformContactDeg = 20.0; // 红色平台硬限位碰撞接触角

    /// <summary>
    /// 连杆机构非线性标定模型 (四连杆机构三角几何传动非线性与角加速度校准)
    /// 解决实物手指在第二阶段中后段弯曲比线性模型更深的问题：
    /// Mid(rem) = 7.0 + MidA1 * rem + MidA2 * rem^2
    /// Tip(rem) = 4.0 + TipB1 * rem + TipB2 * rem^2
    /// 解析导数:
    /// dMid/dRem = MidA1 + 2 * MidA2 * rem
    /// dTip/dRem = TipB1 + 2 * TipB2 * rem
    /// </summary>
    public static class LinkageCalibration
    {
        // 默认基于实物手四连杆机构实测与 CAD 提取特性校准：
        // 满行程 rem = 70° (电机 -110°) 时：Mid 卷曲达 ~88.0° (原线性 73.5°)，Tip 卷曲达 ~74.0° (原线性 53.0°)
        public static double MidA1 = 0.95;
        public static double MidA2 = 0.00296; // 二次加速度项

        public static double TipB1 = 0.70;
        public static double TipB2 = 0.00428; // 二次加速度项

        public static void EvalStage2Nonlinear(double remDeg, out double midDeg, out double tipDeg, out double dMid_dRem, out double dTip_dRem)
        {
            double rem = Math.Clamp(remDeg, 0.0, 70.0);
            midDeg = 7.0 + (MidA1 * rem) + (MidA2 * rem * rem);
            tipDeg = 4.0 + (TipB1 * rem) + (TipB2 * rem * rem);

            dMid_dRem = MidA1 + (2.0 * MidA2 * rem);
            dTip_dRem = TipB1 + (2.0 * TipB2 * rem);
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
}
