using System;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using HandHostApp.Utils;

namespace HandHostApp.ViewModels;

public partial class MainViewModel
{
    // =========================================================================
    // 笛卡尔空间指尖全局逆解、三值对比 (目标/解算/实际) 与可达工作空间管理
    // =========================================================================

    private bool _isBatchUpdatingCartesianTargets = false;

    [ObservableProperty]
    private bool _isCartesianMode = false;

    [ObservableProperty]
    private double _cartesianKp = 18.0;

    [ObservableProperty]
    private double _cartesianMaxVelDegS = 60.0;

    // --- 3D 视窗叠加显示开关 (目标/解算/实际小球、可达空间、基座坐标系、误差连线) ---
    [ObservableProperty]
    private bool _showCartesianMarkers3D = true;

    [ObservableProperty]
    private bool _showWorkspaceSurface3D = true;

    [ObservableProperty]
    private bool _showBaseAxes3D = true;

    [ObservableProperty]
    private bool _showCartesianErrorLines3D = true;

    [ObservableProperty]
    private bool _showReferenceGrid3D = true;

    [ObservableProperty]
    private bool _showTipAxes3D = true;

    [ObservableProperty]
    private bool _showJointAxes3D = false;

    [ObservableProperty]
    private bool _showJacobianVectors3D = false;

    [ObservableProperty]
    private bool _isBaseTransparent3D = false;

    // --- 可达空间动态范围 (Base Link 坐标系, 单位: mm) ---
    [ObservableProperty] private double _f1WsMinX = -100.0;
    [ObservableProperty] private double _f1WsMaxX = 34.0;
    [ObservableProperty] private double _f1WsMinY = -54.0;
    [ObservableProperty] private double _f1WsMaxY = 81.0;
    [ObservableProperty] private double _f1WsMinZ = 126.0;
    [ObservableProperty] private double _f1WsMaxZ = 225.0;

    [ObservableProperty] private double _f2WsMinX = -35.0;
    [ObservableProperty] private double _f2WsMaxX = 100.0;
    [ObservableProperty] private double _f2WsMinY = -54.0;
    [ObservableProperty] private double _f2WsMaxY = 81.0;
    [ObservableProperty] private double _f2WsMinZ = 127.0;
    [ObservableProperty] private double _f2WsMaxZ = 225.0;

    [ObservableProperty] private double _f3WsMinY = -110.0;
    [ObservableProperty] private double _f3WsMaxY = 25.0;
    [ObservableProperty] private double _f3WsMinZ = 126.0;
    [ObservableProperty] private double _f3WsMaxZ = 225.0;

    [ObservableProperty]
    private string _f1WorkspaceSummary = "X: [-99.9, 33.7]  Y: [-53.5, 80.1]  Z: [126.6, 224.2] mm";

    [ObservableProperty]
    private string _f2WorkspaceSummary = "X: [-34.3, 99.3]  Y: [-53.4, 80.2]  Z: [127.3, 224.1] mm";

    [ObservableProperty]
    private string _f3WorkspaceSummary = "X: 0.5 (固定矢状面)  Y: [-109.4, 24.4]  Z: [126.7, 224.0] mm";

    // --- F1 右指 (Bend J1 + Wave J4) ---
    [ObservableProperty] private double _f1TargetX = -34.2;
    [ObservableProperty] private double _f1TargetY = 27.8;
    [ObservableProperty] private double _f1TargetZ = 224.2;

    [ObservableProperty] private double _f1SolvedX = -34.2;
    [ObservableProperty] private double _f1SolvedY = 27.8;
    [ObservableProperty] private double _f1SolvedZ = 224.2;
    [ObservableProperty] private double _f1SolvedBendDeg = 0.0;
    [ObservableProperty] private double _f1SolvedWaveDeg = 0.0;

    [ObservableProperty] private double _f1ActualX = -34.2;
    [ObservableProperty] private double _f1ActualY = 27.8;
    [ObservableProperty] private double _f1ActualZ = 224.2;
    [ObservableProperty] private double _f1ActualBendDeg = 0.0;
    [ObservableProperty] private double _f1ActualWaveDeg = 0.0;

    [ObservableProperty] private double _f1IkResidualMm = 0.0;  // ||Target - Solved|| (几何不可达残差)
    [ObservableProperty] private double _f1TrackErrorMm = 0.0;  // ||Solved - Actual|| (执行跟踪误差)
    [ObservableProperty] private double _f1ErrorMm = 0.0;       // ||Target - Actual|| (总位置误差)
    [ObservableProperty] private bool _f1IsReachable = true;
    [ObservableProperty] private string _f1ReachStatusText = "✅ 可达 (残差 0.0mm)";
    [ObservableProperty] private bool _f1CartesianEnabled = true;

    // --- F2 左指 (Bend J2 + Wave J5) ---
    [ObservableProperty] private double _f2TargetX = 33.2;
    [ObservableProperty] private double _f2TargetY = 27.9;
    [ObservableProperty] private double _f2TargetZ = 224.1;

    [ObservableProperty] private double _f2SolvedX = 33.2;
    [ObservableProperty] private double _f2SolvedY = 27.9;
    [ObservableProperty] private double _f2SolvedZ = 224.1;
    [ObservableProperty] private double _f2SolvedBendDeg = 0.0;
    [ObservableProperty] private double _f2SolvedWaveDeg = 0.0;

    [ObservableProperty] private double _f2ActualX = 33.2;
    [ObservableProperty] private double _f2ActualY = 27.9;
    [ObservableProperty] private double _f2ActualZ = 224.1;
    [ObservableProperty] private double _f2ActualBendDeg = 0.0;
    [ObservableProperty] private double _f2ActualWaveDeg = 0.0;

    [ObservableProperty] private double _f2IkResidualMm = 0.0;
    [ObservableProperty] private double _f2TrackErrorMm = 0.0;
    [ObservableProperty] private double _f2ErrorMm = 0.0;
    [ObservableProperty] private bool _f2IsReachable = true;
    [ObservableProperty] private string _f2ReachStatusText = "✅ 可达 (残差 0.0mm)";
    [ObservableProperty] private bool _f2CartesianEnabled = true;

    // --- F3 中指 (Bend J3, 1-DOF 矢状面) ---
    [ObservableProperty] private double _f3TargetX = 0.5;
    [ObservableProperty] private double _f3TargetY = -57.1;
    [ObservableProperty] private double _f3TargetZ = 224.0;

    [ObservableProperty] private double _f3SolvedX = 0.5;
    [ObservableProperty] private double _f3SolvedY = -57.1;
    [ObservableProperty] private double _f3SolvedZ = 224.0;
    [ObservableProperty] private double _f3SolvedBendDeg = 0.0;

    [ObservableProperty] private double _f3ActualX = 0.5;
    [ObservableProperty] private double _f3ActualY = -57.1;
    [ObservableProperty] private double _f3ActualZ = 224.0;
    [ObservableProperty] private double _f3ActualBendDeg = 0.0;

    [ObservableProperty] private double _f3IkResidualMm = 0.0;
    [ObservableProperty] private double _f3TrackErrorMm = 0.0;
    [ObservableProperty] private double _f3ErrorMm = 0.0;
    [ObservableProperty] private bool _f3IsReachable = true;
    [ObservableProperty] private string _f3ReachStatusText = "✅ 可达 (残差 0.0mm)";
    [ObservableProperty] private bool _f3CartesianEnabled = true;

    // 实时监听任意目标坐标改动 -> 毫秒级刷新全局逆解与对比数据
    partial void OnF1TargetXChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F1_Right); }
    partial void OnF1TargetYChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F1_Right); }
    partial void OnF1TargetZChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F1_Right); }

    partial void OnF2TargetXChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F2_Left); }
    partial void OnF2TargetYChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F2_Left); }
    partial void OnF2TargetZChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F2_Left); }

    partial void OnF3TargetXChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F3_Mid); }
    partial void OnF3TargetYChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F3_Mid); }
    partial void OnF3TargetZChanged(double value) { if (!_isBatchUpdatingCartesianTargets) SolveFingerIK(FingerKinematics.FingerId.F3_Mid); }

    partial void OnIsCartesianModeChanged(bool value)
    {
        if (value)
        {
            RefreshCartesianWorkspaceBounds();
            SyncCartesianTargetsToCurrent();
            for (int i = 0; i < 5 && i < Joints.Count; i++)
            {
                Joints[i].IsJointEnabled = true;
                Joints[i].TargetAngleDeg = Joints[i].InterpolatedAngleDeg;
            }
            _isCoordinatedPlannerInit = false;
            LogStatusText = "[笛卡尔控制] 已激活全局逆解指尖空间闭环控制模式";
            AddLog("CMD", "笛卡尔闭环", "已激活全局逆解 (Global Grid + LM) 指尖空间闭环控制模式");
        }
        else
        {
            _isCoordinatedPlannerInit = false;
            LogStatusText = "[笛卡尔控制] 已切回关节直接滑块模式";
            AddLog("CMD", "笛卡尔闭环", "已切回关节直接滑块控制模式");
        }
    }

    private (double bMin, double bMax, double wMin, double wMax) GetFingerJointLimits(FingerKinematics.FingerId finger)
    {
        if (Joints.Count < 5)
        {
            return (-100.0, 30.0, -5.0, 90.0);
        }

        int bIdx = finger == FingerKinematics.FingerId.F1_Right ? 0
                 : finger == FingerKinematics.FingerId.F2_Left ? 1 : 2;
        int wIdx = finger == FingerKinematics.FingerId.F1_Right ? 3 : 4;

        double bMin = Math.Min(Joints[bIdx].MinAngle, Joints[bIdx].MaxAngle);
        double bMax = Math.Max(Joints[bIdx].MinAngle, Joints[bIdx].MaxAngle);
        double wMin = finger == FingerKinematics.FingerId.F3_Mid ? 0.0 : Math.Min(Joints[wIdx].MinAngle, Joints[wIdx].MaxAngle);
        double wMax = finger == FingerKinematics.FingerId.F3_Mid ? 0.0 : Math.Max(Joints[wIdx].MinAngle, Joints[wIdx].MaxAngle);
        return (bMin, bMax, wMin, wMax);
    }

    /// <summary>
    /// 基于当前物理关节限位实时计算三指可达空间范围 (Base Link 三维坐标系)
    /// </summary>
    [RelayCommand]
    public void RefreshCartesianWorkspaceBounds()
    {
        var l1 = GetFingerJointLimits(FingerKinematics.FingerId.F1_Right);
        var l2 = GetFingerJointLimits(FingerKinematics.FingerId.F2_Left);
        var l3 = GetFingerJointLimits(FingerKinematics.FingerId.F3_Mid);

        var ws1 = FingerKinematics.ComputeFingerWorkspace(FingerKinematics.FingerId.F1_Right, l1.bMin, l1.bMax, l1.wMin, l1.wMax);
        var ws2 = FingerKinematics.ComputeFingerWorkspace(FingerKinematics.FingerId.F2_Left, l2.bMin, l2.bMax, l2.wMin, l2.wMax);
        var ws3 = FingerKinematics.ComputeFingerWorkspace(FingerKinematics.FingerId.F3_Mid, l3.bMin, l3.bMax, 0.0, 0.0, bendSteps: 66, waveSteps: 1);

        // 滑块范围在真实可达包围盒基础上留 15mm 裕量，方便用户测试边界外不可达点的红/黄球对比
        F1WsMinX = Math.Floor(ws1.MinXMm - 15.0);
        F1WsMaxX = Math.Ceiling(ws1.MaxXMm + 15.0);
        F1WsMinY = Math.Floor(ws1.MinYMm - 15.0);
        F1WsMaxY = Math.Ceiling(ws1.MaxYMm + 15.0);
        F1WsMinZ = Math.Floor(ws1.MinZMm - 15.0);
        F1WsMaxZ = Math.Ceiling(ws1.MaxZMm + 15.0);
        F1WorkspaceSummary = $"X:[{ws1.MinXMm:F1}, {ws1.MaxXMm:F1}]  Y:[{ws1.MinYMm:F1}, {ws1.MaxYMm:F1}]  Z:[{ws1.MinZMm:F1}, {ws1.MaxZMm:F1}] mm  (J1:{l1.bMin:F0}~{l1.bMax:F0}°, J4:{l1.wMin:F0}~{l1.wMax:F0}°)";

        F2WsMinX = Math.Floor(ws2.MinXMm - 15.0);
        F2WsMaxX = Math.Ceiling(ws2.MaxXMm + 15.0);
        F2WsMinY = Math.Floor(ws2.MinYMm - 15.0);
        F2WsMaxY = Math.Ceiling(ws2.MaxYMm + 15.0);
        F2WsMinZ = Math.Floor(ws2.MinZMm - 15.0);
        F2WsMaxZ = Math.Ceiling(ws2.MaxZMm + 15.0);
        F2WorkspaceSummary = $"X:[{ws2.MinXMm:F1}, {ws2.MaxXMm:F1}]  Y:[{ws2.MinYMm:F1}, {ws2.MaxYMm:F1}]  Z:[{ws2.MinZMm:F1}, {ws2.MaxZMm:F1}] mm  (J2:{l2.bMin:F0}~{l2.bMax:F0}°, J5:{l2.wMin:F0}~{l2.wMax:F0}°)";

        F3WsMinY = Math.Floor(ws3.MinYMm - 15.0);
        F3WsMaxY = Math.Ceiling(ws3.MaxYMm + 15.0);
        F3WsMinZ = Math.Floor(ws3.MinZMm - 15.0);
        F3WsMaxZ = Math.Ceiling(ws3.MaxZMm + 15.0);
        F3WorkspaceSummary = $"X:{ws3.MinXMm:F1} (矢状面固定)  Y:[{ws3.MinYMm:F1}, {ws3.MaxYMm:F1}]  Z:[{ws3.MinZMm:F1}, {ws3.MaxZMm:F1}] mm  (J3:{l3.bMin:F0}~{l3.bMax:F0}°)";

        SolveAllCartesianTargets();
    }

    /// <summary>
    /// 执行三指全局逆运动学解算，更新“解算位置(Solved)”与“不可达残差”
    /// </summary>
    public void SolveAllCartesianTargets()
    {
        SolveFingerIK(FingerKinematics.FingerId.F1_Right);
        SolveFingerIK(FingerKinematics.FingerId.F2_Left);
        SolveFingerIK(FingerKinematics.FingerId.F3_Mid);
    }

    private void SolveFingerIK(FingerKinematics.FingerId finger)
    {
        var (bMin, bMax, wMin, wMax) = GetFingerJointLimits(finger);

        if (finger == FingerKinematics.FingerId.F1_Right)
        {
            var tgt = new FingerKinematics.Cartesian3D(F1TargetX * 0.001, F1TargetY * 0.001, F1TargetZ * 0.001);
            double? hintB = (IsCartesianMode && Joints.Count >= 5) ? Joints[0].TargetAngleDeg : F1SolvedBendDeg;
            double? hintW = (IsCartesianMode && Joints.Count >= 5) ? Joints[3].TargetAngleDeg : F1SolvedWaveDeg;
            var ik = FingerKinematics.SolveGlobalInverseKinematics(tgt, finger, bMin, bMax, wMin, wMax, hintB, hintW);

            F1SolvedBendDeg = Math.Round(ik.BendDeg, 2);
            F1SolvedWaveDeg = Math.Round(ik.WaveDeg, 2);
            F1SolvedX = Math.Round(ik.SolvedPosition.X * 1000.0, 1);
            F1SolvedY = Math.Round(ik.SolvedPosition.Y * 1000.0, 1);
            F1SolvedZ = Math.Round(ik.SolvedPosition.Z * 1000.0, 1);
            F1IkResidualMm = Math.Round(ik.ResidualMm, 2);
            F1IsReachable = ik.IsReachable;
            F1ReachStatusText = ik.IsReachable
                ? $"✅ 可达 (残差 {ik.ResidualMm:F1}mm)"
                : $"⚠️ 超出曲面 ({ik.ResidualMm:F1}mm)";
            RecomputeCartesianErrors(finger);
        }
        else if (finger == FingerKinematics.FingerId.F2_Left)
        {
            var tgt = new FingerKinematics.Cartesian3D(F2TargetX * 0.001, F2TargetY * 0.001, F2TargetZ * 0.001);
            double? hintB = (IsCartesianMode && Joints.Count >= 5) ? Joints[1].TargetAngleDeg : F2SolvedBendDeg;
            double? hintW = (IsCartesianMode && Joints.Count >= 5) ? Joints[4].TargetAngleDeg : F2SolvedWaveDeg;
            var ik = FingerKinematics.SolveGlobalInverseKinematics(tgt, finger, bMin, bMax, wMin, wMax, hintB, hintW);

            F2SolvedBendDeg = Math.Round(ik.BendDeg, 2);
            F2SolvedWaveDeg = Math.Round(ik.WaveDeg, 2);
            F2SolvedX = Math.Round(ik.SolvedPosition.X * 1000.0, 1);
            F2SolvedY = Math.Round(ik.SolvedPosition.Y * 1000.0, 1);
            F2SolvedZ = Math.Round(ik.SolvedPosition.Z * 1000.0, 1);
            F2IkResidualMm = Math.Round(ik.ResidualMm, 2);
            F2IsReachable = ik.IsReachable;
            F2ReachStatusText = ik.IsReachable
                ? $"✅ 可达 (残差 {ik.ResidualMm:F1}mm)"
                : $"⚠️ 超出曲面 ({ik.ResidualMm:F1}mm)";
            RecomputeCartesianErrors(finger);
        }
        else
        {
            var tgt = new FingerKinematics.Cartesian3D(F3TargetX * 0.001, F3TargetY * 0.001, F3TargetZ * 0.001);
            double? hintB = (IsCartesianMode && Joints.Count >= 5) ? Joints[2].TargetAngleDeg : F3SolvedBendDeg;
            var ik = FingerKinematics.SolveGlobalInverseKinematics(tgt, finger, bMin, bMax, 0.0, 0.0, hintB, 0.0);

            F3SolvedBendDeg = Math.Round(ik.BendDeg, 2);
            F3SolvedX = Math.Round(ik.SolvedPosition.X * 1000.0, 1);
            F3SolvedY = Math.Round(ik.SolvedPosition.Y * 1000.0, 1);
            F3SolvedZ = Math.Round(ik.SolvedPosition.Z * 1000.0, 1);
            F3IkResidualMm = Math.Round(ik.ResidualMm, 2);
            F3IsReachable = ik.IsReachable;
            F3ReachStatusText = ik.IsReachable
                ? $"✅ 可达 (残差 {ik.ResidualMm:F1}mm)"
                : $"⚠️ 偏离弧线 ({ik.ResidualMm:F1}mm)";
            RecomputeCartesianErrors(finger);
        }
    }

    private void RecomputeCartesianErrors(FingerKinematics.FingerId finger)
    {
        if (finger == FingerKinematics.FingerId.F1_Right)
        {
            double dx = F1TargetX - F1ActualX, dy = F1TargetY - F1ActualY, dz = F1TargetZ - F1ActualZ;
            F1ErrorMm = Math.Round(Math.Sqrt(dx * dx + dy * dy + dz * dz), 1);
            double sx = F1SolvedX - F1ActualX, sy = F1SolvedY - F1ActualY, sz = F1SolvedZ - F1ActualZ;
            F1TrackErrorMm = Math.Round(Math.Sqrt(sx * sx + sy * sy + sz * sz), 1);
        }
        else if (finger == FingerKinematics.FingerId.F2_Left)
        {
            double dx = F2TargetX - F2ActualX, dy = F2TargetY - F2ActualY, dz = F2TargetZ - F2ActualZ;
            F2ErrorMm = Math.Round(Math.Sqrt(dx * dx + dy * dy + dz * dz), 1);
            double sx = F2SolvedX - F2ActualX, sy = F2SolvedY - F2ActualY, sz = F2SolvedZ - F2ActualZ;
            F2TrackErrorMm = Math.Round(Math.Sqrt(sx * sx + sy * sy + sz * sz), 1);
        }
        else
        {
            double dx = F3TargetX - F3ActualX, dy = F3TargetY - F3ActualY, dz = F3TargetZ - F3ActualZ;
            F3ErrorMm = Math.Round(Math.Sqrt(dx * dx + dy * dy + dz * dz), 1);
            double sx = F3SolvedX - F3ActualX, sy = F3SolvedY - F3ActualY, sz = F3SolvedZ - F3ActualZ;
            F3TrackErrorMm = Math.Round(Math.Sqrt(sx * sx + sy * sy + sz * sz), 1);
        }
    }

    /// <summary>
    /// 全局实时解算手指在手掌基座坐标系下的实测笛卡尔空间坐标与三值误差 (40Hz 连续刷新)
    /// </summary>
    public void UpdateCartesianActualPositions()
    {
        if (Joints.Count < 5) return;

        // 必须传入下位机 CAN 原始反馈的 MidAnglesDeg (电机第二阶段 1:1 行程)，严禁传入 CAD 中节角 Joints[i].MidCurrentAngleDeg！
        var fbMid = LatestFeedback?.MidAnglesDeg;
        double fbMid0 = (IsConnected && fbMid != null && fbMid.Length > 0) ? fbMid[0] : 0.0;
        double fbMid1 = (IsConnected && fbMid != null && fbMid.Length > 1) ? fbMid[1] : 0.0;
        double fbMid2 = (IsConnected && fbMid != null && fbMid.Length > 2) ? fbMid[2] : 0.0;

        double f1Bend = FingerKinematics.GetEffectiveBendDeg(Joints[0].CurrentAngleDeg, fbMid0, Joints[0].InterpolatedAngleDeg, IsCartesianMode, Joints[0].MinAngle, Joints[0].MaxAngle);
        double f2Bend = FingerKinematics.GetEffectiveBendDeg(Joints[1].CurrentAngleDeg, fbMid1, Joints[1].InterpolatedAngleDeg, IsCartesianMode, Joints[1].MinAngle, Joints[1].MaxAngle);
        double f3Bend = FingerKinematics.GetEffectiveBendDeg(Joints[2].CurrentAngleDeg, fbMid2, Joints[2].InterpolatedAngleDeg, IsCartesianMode, Joints[2].MinAngle, Joints[2].MaxAngle);
        double f1Wave = Joints[3].CurrentAngleDeg;
        double f2Wave = Joints[4].CurrentAngleDeg;

        F1ActualBendDeg = Math.Round(f1Bend, 1);
        F1ActualWaveDeg = Math.Round(f1Wave, 1);
        F2ActualBendDeg = Math.Round(f2Bend, 1);
        F2ActualWaveDeg = Math.Round(f2Wave, 1);
        F3ActualBendDeg = Math.Round(f3Bend, 1);

        var fkF1 = FingerKinematics.ComputePalmFingertipKinematics(f1Bend, f1Wave, FingerKinematics.FingerId.F1_Right);
        var fkF2 = FingerKinematics.ComputePalmFingertipKinematics(f2Bend, f2Wave, FingerKinematics.FingerId.F2_Left);
        var fkF3 = FingerKinematics.ComputePalmFingertipKinematics(f3Bend, 0.0, FingerKinematics.FingerId.F3_Mid);

        F1ActualX = Math.Round(fkF1.Position.X * 1000.0, 1);
        F1ActualY = Math.Round(fkF1.Position.Y * 1000.0, 1);
        F1ActualZ = Math.Round(fkF1.Position.Z * 1000.0, 1);

        F2ActualX = Math.Round(fkF2.Position.X * 1000.0, 1);
        F2ActualY = Math.Round(fkF2.Position.Y * 1000.0, 1);
        F2ActualZ = Math.Round(fkF2.Position.Z * 1000.0, 1);

        F3ActualX = Math.Round(fkF3.Position.X * 1000.0, 1);
        F3ActualY = Math.Round(fkF3.Position.Y * 1000.0, 1);
        F3ActualZ = Math.Round(fkF3.Position.Z * 1000.0, 1);

        RecomputeCartesianErrors(FingerKinematics.FingerId.F1_Right);
        RecomputeCartesianErrors(FingerKinematics.FingerId.F2_Left);
        RecomputeCartesianErrors(FingerKinematics.FingerId.F3_Mid);
    }

    /// <summary>
    /// 导出当前三指 3D 对比小球所需坐标 (单位: m, 基座坐标系 base_link)
    /// </summary>
    public (FingerKinematics.Cartesian3D[] targets, FingerKinematics.Cartesian3D[] solved, FingerKinematics.Cartesian3D[] actual, bool[] enabled) GetCartesian3DMarkersData()
    {
        var targets = new[]
        {
            new FingerKinematics.Cartesian3D(F1TargetX * 0.001, F1TargetY * 0.001, F1TargetZ * 0.001),
            new FingerKinematics.Cartesian3D(F2TargetX * 0.001, F2TargetY * 0.001, F2TargetZ * 0.001),
            new FingerKinematics.Cartesian3D(F3TargetX * 0.001, F3TargetY * 0.001, F3TargetZ * 0.001)
        };
        var solved = new[]
        {
            new FingerKinematics.Cartesian3D(F1SolvedX * 0.001, F1SolvedY * 0.001, F1SolvedZ * 0.001),
            new FingerKinematics.Cartesian3D(F2SolvedX * 0.001, F2SolvedY * 0.001, F2SolvedZ * 0.001),
            new FingerKinematics.Cartesian3D(F3SolvedX * 0.001, F3SolvedY * 0.001, F3SolvedZ * 0.001)
        };
        var actual = new[]
        {
            new FingerKinematics.Cartesian3D(F1ActualX * 0.001, F1ActualY * 0.001, F1ActualZ * 0.001),
            new FingerKinematics.Cartesian3D(F2ActualX * 0.001, F2ActualY * 0.001, F2ActualZ * 0.001),
            new FingerKinematics.Cartesian3D(F3ActualX * 0.001, F3ActualY * 0.001, F3ActualZ * 0.001)
        };
        var enabled = new[] { F1CartesianEnabled, F2CartesianEnabled, F3CartesianEnabled };
        return (targets, solved, actual, enabled);
    }

    [RelayCommand]
    private void SyncCartesianTargetsToCurrent()
    {
        if (Joints.Count < 5) return;
        UpdateCartesianActualPositions();

        _isBatchUpdatingCartesianTargets = true;
        try
        {
            F1TargetX = F1ActualX;
            F1TargetY = F1ActualY;
            F1TargetZ = F1ActualZ;

            F2TargetX = F2ActualX;
            F2TargetY = F2ActualY;
            F2TargetZ = F2ActualZ;

            F3TargetX = F3ActualX;
            F3TargetY = F3ActualY;
            F3TargetZ = F3ActualZ;
        }
        finally
        {
            _isBatchUpdatingCartesianTargets = false;
        }

        SolveAllCartesianTargets();
    }

    [RelayCommand]
    private void ResetCartesianStraightPose()
    {
        if (Joints.Count < 5) return;
        var fkF1 = FingerKinematics.ComputePalmFingertipKinematics(0.0, 0.0, FingerKinematics.FingerId.F1_Right);
        var fkF2 = FingerKinematics.ComputePalmFingertipKinematics(0.0, 0.0, FingerKinematics.FingerId.F2_Left);
        var fkF3 = FingerKinematics.ComputePalmFingertipKinematics(0.0, 0.0, FingerKinematics.FingerId.F3_Mid);

        _isBatchUpdatingCartesianTargets = true;
        try
        {
            F1TargetX = Math.Round(fkF1.Position.X * 1000.0, 1);
            F1TargetY = Math.Round(fkF1.Position.Y * 1000.0, 1);
            F1TargetZ = Math.Round(fkF1.Position.Z * 1000.0, 1);

            F2TargetX = Math.Round(fkF2.Position.X * 1000.0, 1);
            F2TargetY = Math.Round(fkF2.Position.Y * 1000.0, 1);
            F2TargetZ = Math.Round(fkF2.Position.Z * 1000.0, 1);

            F3TargetX = Math.Round(fkF3.Position.X * 1000.0, 1);
            F3TargetY = Math.Round(fkF3.Position.Y * 1000.0, 1);
            F3TargetZ = Math.Round(fkF3.Position.Z * 1000.0, 1);
        }
        finally
        {
            _isBatchUpdatingCartesianTargets = false;
        }

        SolveAllCartesianTargets();
        AddLog("CMD", "笛卡尔闭环", "已复位笛卡尔目标至平直立位姿态");
    }

    /// <summary>
    /// 将指定手指或全部手指的目标坐标投影吸附到工作空间曲面的最近可达点
    /// </summary>
    [RelayCommand]
    private void SnapTargetToWorkspace(string? fingerTag)
    {
        SolveAllCartesianTargets();
        _isBatchUpdatingCartesianTargets = true;
        try
        {
            if (string.IsNullOrEmpty(fingerTag) || fingerTag == "ALL" || fingerTag == "F1")
            {
                F1TargetX = F1SolvedX;
                F1TargetY = F1SolvedY;
                F1TargetZ = F1SolvedZ;
            }
            if (string.IsNullOrEmpty(fingerTag) || fingerTag == "ALL" || fingerTag == "F2")
            {
                F2TargetX = F2SolvedX;
                F2TargetY = F2SolvedY;
                F2TargetZ = F2SolvedZ;
            }
            if (string.IsNullOrEmpty(fingerTag) || fingerTag == "ALL" || fingerTag == "F3")
            {
                F3TargetX = F3SolvedX;
                F3TargetY = F3SolvedY;
                F3TargetZ = F3SolvedZ;
            }
        }
        finally
        {
            _isBatchUpdatingCartesianTargets = false;
        }

        SolveAllCartesianTargets();
        AddLog("CMD", "笛卡尔可达投影", $"已将目标 ({fingerTag ?? "ALL"}) 投影吸附至工作空间最近可达点");
    }

    /// <summary>
    /// 单次执行定位：将当前全局逆解算出的关节角直接下发给电机（未连机时同步更新 3D URDF 离线预览）
    /// </summary>
    [RelayCommand]
    private void ExecuteCartesianTargetOnce(string? fingerTag)
    {
        if (Joints.Count < 5) return;
        SolveAllCartesianTargets();

        bool doF1 = string.IsNullOrEmpty(fingerTag) || fingerTag == "ALL" || fingerTag == "F1";
        bool doF2 = string.IsNullOrEmpty(fingerTag) || fingerTag == "ALL" || fingerTag == "F2";
        bool doF3 = string.IsNullOrEmpty(fingerTag) || fingerTag == "ALL" || fingerTag == "F3";

        if (doF1)
        {
            Joints[0].TargetAngleDeg = F1SolvedBendDeg;
            Joints[3].TargetAngleDeg = F1SolvedWaveDeg;
            if (!IsConnected)
            {
                Joints[0].CurrentAngleDeg = F1SolvedBendDeg;
                Joints[0].InterpolatedAngleDeg = F1SolvedBendDeg;
                Joints[3].CurrentAngleDeg = F1SolvedWaveDeg;
                Joints[3].InterpolatedAngleDeg = F1SolvedWaveDeg;
            }
        }
        if (doF2)
        {
            Joints[1].TargetAngleDeg = F2SolvedBendDeg;
            Joints[4].TargetAngleDeg = F2SolvedWaveDeg;
            if (!IsConnected)
            {
                Joints[1].CurrentAngleDeg = F2SolvedBendDeg;
                Joints[1].InterpolatedAngleDeg = F2SolvedBendDeg;
                Joints[4].CurrentAngleDeg = F2SolvedWaveDeg;
                Joints[4].InterpolatedAngleDeg = F2SolvedWaveDeg;
            }
        }
        if (doF3)
        {
            Joints[2].TargetAngleDeg = F3SolvedBendDeg;
            if (!IsConnected)
            {
                Joints[2].CurrentAngleDeg = F3SolvedBendDeg;
                Joints[2].InterpolatedAngleDeg = F3SolvedBendDeg;
            }
        }

        if (!IsConnected)
        {
            UpdateCartesianActualPositions();
            AddLog("CMD", "笛卡尔离线仿真", $"未连机预览: 已将 URDF 模型驱动至全局逆解位置 ({fingerTag ?? "ALL"})");
        }
        else
        {
            AddLog("CMD", "笛卡尔定位", $"已发送全局逆解目标角 ({fingerTag ?? "ALL"})");
        }
    }

    /// <summary>
    /// 笛卡尔空间闭环周期更新：使用全局混合逆解 (Global Grid + LM) 计算精确目标关节角，
    /// 再以平滑限速比例跟踪器驱动各关节，彻底避免局部极小值卡死与波段限位错位。
    /// </summary>
    private void StepCartesianClosedLoop(double dt)
    {
        if (!IsCartesianMode || Joints.Count < 5) return;

        double slewGain = Math.Clamp(CartesianKp * 0.45, 2.0, 20.0);

        // 1. F1 右指闭环 (J1 Bend + J4 Wave)
        if (F1CartesianEnabled && Joints[0].IsJointEnabled && Joints[3].IsJointEnabled)
        {
            var (bMin, bMax, wMin, wMax) = GetFingerJointLimits(FingerKinematics.FingerId.F1_Right);
            var targetF1 = new FingerKinematics.Cartesian3D(F1TargetX * 0.001, F1TargetY * 0.001, F1TargetZ * 0.001);
            var ik = FingerKinematics.SolveGlobalInverseKinematics(
                targetF1, FingerKinematics.FingerId.F1_Right,
                bMin, bMax, wMin, wMax,
                Joints[0].TargetAngleDeg, Joints[3].TargetAngleDeg);

            Joints[0].TargetAngleDeg = StepTowardAngle(Joints[0].TargetAngleDeg, ik.BendDeg, CartesianMaxVelDegS * 2.0, slewGain, dt, bMin, bMax);
            Joints[3].TargetAngleDeg = StepTowardAngle(Joints[3].TargetAngleDeg, ik.WaveDeg, CartesianMaxVelDegS, slewGain, dt, wMin, wMax);
        }

        // 2. F2 左指闭环 (J2 Bend + J5 Wave)
        if (F2CartesianEnabled && Joints[1].IsJointEnabled && Joints[4].IsJointEnabled)
        {
            var (bMin, bMax, wMin, wMax) = GetFingerJointLimits(FingerKinematics.FingerId.F2_Left);
            var targetF2 = new FingerKinematics.Cartesian3D(F2TargetX * 0.001, F2TargetY * 0.001, F2TargetZ * 0.001);
            var ik = FingerKinematics.SolveGlobalInverseKinematics(
                targetF2, FingerKinematics.FingerId.F2_Left,
                bMin, bMax, wMin, wMax,
                Joints[1].TargetAngleDeg, Joints[4].TargetAngleDeg);

            Joints[1].TargetAngleDeg = StepTowardAngle(Joints[1].TargetAngleDeg, ik.BendDeg, CartesianMaxVelDegS * 2.0, slewGain, dt, bMin, bMax);
            Joints[4].TargetAngleDeg = StepTowardAngle(Joints[4].TargetAngleDeg, ik.WaveDeg, CartesianMaxVelDegS, slewGain, dt, wMin, wMax);
        }

        // 3. F3 中指闭环 (J3 Bend)
        if (F3CartesianEnabled && Joints[2].IsJointEnabled)
        {
            var (bMin, bMax, _, _) = GetFingerJointLimits(FingerKinematics.FingerId.F3_Mid);
            var targetF3 = new FingerKinematics.Cartesian3D(F3TargetX * 0.001, F3TargetY * 0.001, F3TargetZ * 0.001);
            var ik = FingerKinematics.SolveGlobalInverseKinematics(
                targetF3, FingerKinematics.FingerId.F3_Mid,
                bMin, bMax, 0.0, 0.0,
                Joints[2].TargetAngleDeg, 0.0);

            Joints[2].TargetAngleDeg = StepTowardAngle(Joints[2].TargetAngleDeg, ik.BendDeg, CartesianMaxVelDegS * 2.0, slewGain, dt, bMin, bMax);
        }
    }

    private static double StepTowardAngle(double currentDeg, double desiredDeg, double maxVelDegS, double gain, double dt, double minDeg, double maxDeg)
    {
        double err = desiredDeg - currentDeg;
        if (Math.Abs(err) < 0.01) return Math.Clamp(desiredDeg, minDeg, maxDeg);

        double vel = Math.Clamp(err * gain, -maxVelDegS, maxVelDegS);
        double step = vel * dt;
        if (Math.Abs(step) > Math.Abs(err)) step = err; // 严防超调震荡
        return Math.Clamp(currentDeg + step, minDeg, maxDeg);
    }
}
