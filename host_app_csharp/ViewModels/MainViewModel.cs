using System;

using System.Collections.ObjectModel;

using System.Collections.Generic;

using System.Linq;

using System.IO;

using System.Text;

using System.Text.Json;

using System.Threading;

using System.Threading.Tasks;

using System.Diagnostics;
using System.Media;

using System.Windows;

using Microsoft.Win32;

using CommunityToolkit.Mvvm.ComponentModel;

using CommunityToolkit.Mvvm.Input;

using HandHostApp.Communication;

using HandHostApp.Models;

using HandHostApp.Protocols;

using HandHostApp.Protocols.Models;

using HandHostApp.Utils;



namespace HandHostApp.ViewModels;



public partial class MainViewModel : ObservableObject, IDisposable

{

    private readonly HandCommunicationWorker _worker;

    private long _lastUiUpdateTimestamp = 0;

    private int _isUiUpdating = 0;

    private CancellationTokenSource? _autoBendCts;

    private CancellationTokenSource? _sequenceCts;

    private CancellationTokenSource? _motionCts;

    private double _currentStepSpeedFactor = 1.0;



    [ObservableProperty]

    private bool _isInterpolationEnabled = true; // 开启多关节协同时间同步S型插补，保证各轴同步并抑制机械冲击



    private readonly CoordinatedTrajectoryPlanner _coordinatedPlanner = new();

    private readonly double[] _lastCoordinatedTargets = new double[5];

    private bool _isCoordinatedPlannerInit = false;

    private readonly object _plannerLock = new();



    // 通信包统计

    private long _rxCount = 0;

    private long _txCount = 0;



    // 到位状态与稳态判定
    private readonly long[] _jointInTolTimestamps = new long[5];
    private readonly double[] _lastEvaluatedTargets = new double[5];
    private readonly bool[] _jointTrajectoryDone = new bool[5];



    // 关节运动状态与实时角速度估算器 (FR-ANG-005)

    private readonly JointMotionEstimator[] _motionEstimators = new JointMotionEstimator[5]

    {

        new(), new(), new(), new(), new()

    };

    // 标零偏置基准与多圈连续过零解包状态 (用于确保实际物理角度与芯片磁编码角度平滑过零且基于标零点归零)
    private readonly double[] _calibMagRawOffsets = new double[5];
    private readonly bool[] _isMagZeroCalibrated = new bool[5];
    private readonly bool[] _magUnwrapInited = new bool[5];
    private readonly ushort[] _prevMagRawSample = new ushort[5];
    private readonly double[] _unwrappedMagCounts = new double[5];

    public double UnwrapJointMagCounts(int index, ushort currentRaw)
    {
        if (index < 0 || index >= 5) return currentRaw;
        if (!_magUnwrapInited[index])
        {
            _magUnwrapInited[index] = true;
            _prevMagRawSample[index] = currentRaw;
            _unwrappedMagCounts[index] = (currentRaw > 32768) ? (currentRaw - 65536.0) : currentRaw;
            return _unwrappedMagCounts[index];
        }

        int delta = (int)currentRaw - (int)_prevMagRawSample[index];
        if (delta > 32768)
        {
            delta -= 65536;
        }
        else if (delta < -32768)
        {
            delta += 65536;
        }

        _prevMagRawSample[index] = currentRaw;
        _unwrappedMagCounts[index] += delta;
        return _unwrappedMagCounts[index];
    }



    [ObservableProperty]

    private bool _isAllJointsReached = true;



    [ObservableProperty]

    private string _motionSummaryText = "全手已到位";



    [ObservableProperty]

    private bool _isConnected;



    [ObservableProperty]

    private string _connectionStatusText = "未连接 (正在搜索...)";



    [ObservableProperty]

    private string _sysStateText = "未连接";



    [ObservableProperty]

    private byte _sysStateRaw;



    [ObservableProperty]

    private string _errCodeHex = "0x0000";



    [ObservableProperty]

    private bool _hasFault;



    [ObservableProperty]
    private bool _isFaultMaskEnabled = false;

    [ObservableProperty]
    private byte _faultMaskJoints = ProtocolConstants.JointMaskAll;

    [ObservableProperty]
    private string _faultMaskStatusText = "故障保护生效中 (未屏蔽)";

    [ObservableProperty]

    private string _faultDetail = "无故障";



    [ObservableProperty]

    private string _rgbStateText = "0 (待机模式)";



    [ObservableProperty]

    private string _pumpStateText = "关闭";



    [ObservableProperty]

    private string _logStatusText = "系统启动就绪";



    [ObservableProperty]

    private int _selectedTabIndex = 0;



    [RelayCommand]

    private void SelectTab(int index)

    {

        SelectedTabIndex = index;

    }



    [ObservableProperty]

    private long _totalRxPackets;



    [ObservableProperty]

    private long _totalTxPackets;

    [ObservableProperty]
    private long _totalLossPackets;

    [ObservableProperty]
    private string _actualCommFpsText = "40.0 Hz (25.0 ms)";

    [ObservableProperty]
    private string _packetLossRateText = "0 (0.00%)";

    [ObservableProperty]
    private string _lossRateColorHex = "#10B981";




    [ObservableProperty]

    private double _commFreqHz = 40.0;



    [ObservableProperty]

    private string _activeChannelName = "自动探测中...";



    [ObservableProperty]

    private string _backendPort = "5000";



    [ObservableProperty]

    private bool _autoEnableOnTargetChange = true;



    [ObservableProperty]

    private byte _controlMode = ProtocolConstants.CtrlModePosition; // 1: 位置, 2: 柔顺



    // 急停停止模式配置 (FR007: 0: 减速平稳停机, 1: 快速停机)

    [ObservableProperty]

    private int _selectedStopMode = 0;



    // ============================================================

    // 力控参数可配置与微力触觉感知 (FR-FC-006 / FR-FC-007)

    // ============================================================

    [ObservableProperty]

    private int _maxGripForceMn = 3000; // 默认最大夹持力 3000 mN = 3.0 N (范围 200~20000)



    [ObservableProperty]

    private int _forceStiffnessKp = 50; // 默认虚拟力控刚度 50 = 0.50 N/° (范围 10~200)



    [ObservableProperty]

    private int _forceSensitivityMn = 500; // 默认微触判定阈值 500 mN = 0.50 N (范围 50~2000)



    public string MaxGripForceDisplay => $"{MaxGripForceMn / 1000.0:F2} N ({MaxGripForceMn} mN)";

    public string ForceStiffnessKpDisplay => $"{ForceStiffnessKp / 100.0:F2} N/°";

    public string ForceSensitivityDisplay => $"{ForceSensitivityMn / 1000.0:F2} N ({ForceSensitivityMn} mN)";



    partial void OnMaxGripForceMnChanged(int value) => OnPropertyChanged(nameof(MaxGripForceDisplay));

    partial void OnForceStiffnessKpChanged(int value) => OnPropertyChanged(nameof(ForceStiffnessKpDisplay));

    partial void OnForceSensitivityMnChanged(int value) => OnPropertyChanged(nameof(ForceSensitivityDisplay));



    [ObservableProperty]

    private bool _saveForceToFlash = false;



    [ObservableProperty]

    private string _forceControlStatusText = "力控就绪";



    [ObservableProperty]

    private bool _isJ1Contacted;



    [ObservableProperty]

    private bool _isJ2Contacted;



    [ObservableProperty]

    private bool _isJ3Contacted;



    [ObservableProperty]

    private double _j1ForceN;



    [ObservableProperty]

    private double _j2ForceN;



    [ObservableProperty]

    private double _j3ForceN;



    [ObservableProperty]

    private bool _isGripForceSaturated;

    // =========================================================================
    // 笛卡尔空间指尖闭环控制属性与方法
    // =========================================================================
    [ObservableProperty]
    private bool _isCartesianMode = false;

    [ObservableProperty]
    private double _cartesianKp = 18.0;

    [ObservableProperty]
    private double _cartesianMaxVelDegS = 60.0;

    // --- F1 右指 (Bend J1 + Wave J4) ---
    [ObservableProperty]
    private double _f1TargetX = -34.2;

    [ObservableProperty]
    private double _f1TargetY = 27.8;

    [ObservableProperty]
    private double _f1TargetZ = 224.2;

    [ObservableProperty]
    private double _f1ActualX = -34.2;

    [ObservableProperty]
    private double _f1ActualY = 27.8;

    [ObservableProperty]
    private double _f1ActualZ = 224.2;

    [ObservableProperty]
    private double _f1ErrorMm = 0.0;

    [ObservableProperty]
    private bool _f1CartesianEnabled = true;

    // --- F2 左指 (Bend J2 + Wave J5) ---
    [ObservableProperty]
    private double _f2TargetX = 33.2;

    [ObservableProperty]
    private double _f2TargetY = 27.9;

    [ObservableProperty]
    private double _f2TargetZ = 224.1;

    [ObservableProperty]
    private double _f2ActualX = 33.2;

    [ObservableProperty]
    private double _f2ActualY = 27.9;

    [ObservableProperty]
    private double _f2ActualZ = 224.1;

    [ObservableProperty]
    private double _f2ErrorMm = 0.0;

    [ObservableProperty]
    private bool _f2CartesianEnabled = true;

    // --- F3 中指 (Bend J3) ---
    [ObservableProperty]
    private double _f3TargetY = -57.1;

    [ObservableProperty]
    private double _f3TargetZ = 224.0;

    [ObservableProperty]
    private double _f3ActualY = -57.1;

    [ObservableProperty]
    private double _f3ActualZ = 224.0;

    [ObservableProperty]
    private double _f3ErrorMm = 0.0;

    [ObservableProperty]
    private bool _f3CartesianEnabled = true;

    partial void OnIsCartesianModeChanged(bool value)
    {
        if (value)
        {
            SyncCartesianTargetsToCurrent();
            for (int i = 0; i < 5 && i < Joints.Count; i++)
            {
                Joints[i].IsJointEnabled = true;
                Joints[i].TargetAngleDeg = Joints[i].InterpolatedAngleDeg;
            }
            _isCoordinatedPlannerInit = false;
            LogStatusText = "[笛卡尔控制] 已激活指尖空间闭环控制模式";
            AddLog("CMD", "笛卡尔闭环", "已激活笛卡尔指尖空间闭环控制模式 (全手使能，直接解析速度控制)");
        }
        else
        {
            _isCoordinatedPlannerInit = false;
            LogStatusText = "[笛卡尔控制] 已切回关节直接滑块模式";
            AddLog("CMD", "笛卡尔闭环", "已切回关节直接滑块控制模式");
        }
    }

    /// <summary>
    /// 全局实时解算手指在手掌基座坐标系下的实测笛卡尔空间坐标与跟踪误差 (40Hz 连续刷新)
    /// </summary>
    public void UpdateCartesianActualPositions()
    {
        if (Joints.Count < 5) return;

        double f1Bend = (Joints[0].InterpolatedAngleDeg < -40.0 && (Joints[0].CurrentAngleDeg <= -35.0 || IsCartesianMode)) ? Joints[0].InterpolatedAngleDeg : Joints[0].CurrentAngleDeg;
        double f2Bend = (Joints[1].InterpolatedAngleDeg < -40.0 && (Joints[1].CurrentAngleDeg <= -35.0 || IsCartesianMode)) ? Joints[1].InterpolatedAngleDeg : Joints[1].CurrentAngleDeg;
        double f3Bend = (Joints[2].InterpolatedAngleDeg < -40.0 && (Joints[2].CurrentAngleDeg <= -35.0 || IsCartesianMode)) ? Joints[2].InterpolatedAngleDeg : Joints[2].CurrentAngleDeg;

        var fkF1 = FingerKinematics.ComputePalmFingertipKinematics(f1Bend, Joints[3].CurrentAngleDeg, FingerKinematics.FingerId.F1_Right);
        var fkF2 = FingerKinematics.ComputePalmFingertipKinematics(f2Bend, Joints[4].CurrentAngleDeg, FingerKinematics.FingerId.F2_Left);
        var fkF3 = FingerKinematics.ComputePalmFingertipKinematics(f3Bend, 0.0, FingerKinematics.FingerId.F3_Mid);

        F1ActualX = Math.Round(fkF1.Position.X * 1000.0, 1);
        F1ActualY = Math.Round(fkF1.Position.Y * 1000.0, 1);
        F1ActualZ = Math.Round(fkF1.Position.Z * 1000.0, 1);

        F2ActualX = Math.Round(fkF2.Position.X * 1000.0, 1);
        F2ActualY = Math.Round(fkF2.Position.Y * 1000.0, 1);
        F2ActualZ = Math.Round(fkF2.Position.Z * 1000.0, 1);

        F3ActualY = Math.Round(fkF3.Position.Y * 1000.0, 1);
        F3ActualZ = Math.Round(fkF3.Position.Z * 1000.0, 1);

        // 计算跟踪误差 (mm)
        double dx1 = F1TargetX - F1ActualX;
        double dy1 = F1TargetY - F1ActualY;
        double dz1 = F1TargetZ - F1ActualZ;
        F1ErrorMm = Math.Round(Math.Sqrt(dx1 * dx1 + dy1 * dy1 + dz1 * dz1), 1);

        double dx2 = F2TargetX - F2ActualX;
        double dy2 = F2TargetY - F2ActualY;
        double dz2 = F2TargetZ - F2ActualZ;
        F2ErrorMm = Math.Round(Math.Sqrt(dx2 * dx2 + dy2 * dy2 + dz2 * dz2), 1);

        double dy3 = F3TargetY - F3ActualY;
        double dz3 = F3TargetZ - F3ActualZ;
        F3ErrorMm = Math.Round(Math.Sqrt(dy3 * dy3 + dz3 * dz3), 1);
    }

    [RelayCommand]
    private void SyncCartesianTargetsToCurrent()
    {
        if (Joints.Count < 5) return;
        UpdateCartesianActualPositions();

        F1TargetX = F1ActualX;
        F1TargetY = F1ActualY;
        F1TargetZ = F1ActualZ;

        F2TargetX = F2ActualX;
        F2TargetY = F2ActualY;
        F2TargetZ = F2ActualZ;

        F3TargetY = F3ActualY;
        F3TargetZ = F3ActualZ;

        F1ErrorMm = 0.0;
        F2ErrorMm = 0.0;
        F3ErrorMm = 0.0;
    }

    [RelayCommand]
    private void ResetCartesianStraightPose()
    {
        if (Joints.Count < 5) return;
        var fkF1 = FingerKinematics.ComputePalmFingertipKinematics(0.0, 0.0, FingerKinematics.FingerId.F1_Right);
        var fkF2 = FingerKinematics.ComputePalmFingertipKinematics(0.0, 0.0, FingerKinematics.FingerId.F2_Left);
        var fkF3 = FingerKinematics.ComputePalmFingertipKinematics(0.0, 0.0, FingerKinematics.FingerId.F3_Mid);

        F1TargetX = Math.Round(fkF1.Position.X * 1000.0, 1);
        F1TargetY = Math.Round(fkF1.Position.Y * 1000.0, 1);
        F1TargetZ = Math.Round(fkF1.Position.Z * 1000.0, 1);

        F2TargetX = Math.Round(fkF2.Position.X * 1000.0, 1);
        F2TargetY = Math.Round(fkF2.Position.Y * 1000.0, 1);
        F2TargetZ = Math.Round(fkF2.Position.Z * 1000.0, 1);

        F3TargetY = Math.Round(fkF3.Position.Y * 1000.0, 1);
        F3TargetZ = Math.Round(fkF3.Position.Z * 1000.0, 1);

        AddLog("CMD", "笛卡尔闭环", "已复位笛卡尔目标至平直立位姿态");
    }

    /// <summary>
    /// 笛卡尔空间速度闭环周期更新 (DLS 阻尼最小二乘在线解析解算)
    /// </summary>
    private void StepCartesianClosedLoop(double dt)
    {
        if (!IsCartesianMode || Joints.Count < 5) return;

        // 1. F1 右指闭环 (J1 Bend + J4 Wave)
        if (F1CartesianEnabled && Joints[0].IsJointEnabled && Joints[3].IsJointEnabled)
        {
            var targetF1 = new FingerKinematics.Cartesian3D(F1TargetX * 0.001, F1TargetY * 0.001, F1TargetZ * 0.001);
            var (velBend, velWave) = FingerKinematics.SolveCartesian2DOFMotorVelocities(
                Joints[0].TargetAngleDeg, Joints[3].TargetAngleDeg, targetF1,
                FingerKinematics.FingerId.F1_Right, CartesianKp, CartesianMaxVelDegS);

            Joints[0].TargetAngleDeg = Math.Clamp(Joints[0].TargetAngleDeg + velBend * dt, -100.0, 30.0);
            Joints[3].TargetAngleDeg = Math.Clamp(Joints[3].TargetAngleDeg + velWave * dt, -40.0, 40.0);
        }

        // 2. F2 左指闭环 (J2 Bend + J5 Wave)
        if (F2CartesianEnabled && Joints[1].IsJointEnabled && Joints[4].IsJointEnabled)
        {
            var targetF2 = new FingerKinematics.Cartesian3D(F2TargetX * 0.001, F2TargetY * 0.001, F2TargetZ * 0.001);
            var (velBend, velWave) = FingerKinematics.SolveCartesian2DOFMotorVelocities(
                Joints[1].TargetAngleDeg, Joints[4].TargetAngleDeg, targetF2,
                FingerKinematics.FingerId.F2_Left, CartesianKp, CartesianMaxVelDegS);

            Joints[1].TargetAngleDeg = Math.Clamp(Joints[1].TargetAngleDeg + velBend * dt, -100.0, 30.0);
            Joints[4].TargetAngleDeg = Math.Clamp(Joints[4].TargetAngleDeg + velWave * dt, -40.0, 40.0);
        }

        // 3. F3 中指闭环 (J3 Bend)
        if (F3CartesianEnabled && Joints[2].IsJointEnabled)
        {
            var targetF3 = new FingerKinematics.Cartesian3D(-0.0003, F3TargetY * 0.001, F3TargetZ * 0.001);
            double velBend = FingerKinematics.SolveCartesian1DOFMotorVelocity(
                Joints[2].TargetAngleDeg, targetF3, CartesianKp, CartesianMaxVelDegS * 1.5);

            Joints[2].TargetAngleDeg = Math.Clamp(Joints[2].TargetAngleDeg + velBend * dt, -100.0, 30.0);
        }
    }




    [RelayCommand]

    private void ApplyForceConfig()

    {

        _worker.PostForceCtrl(

            0x07, // J1~J3 弯曲指节

            (ushort)Math.Clamp(MaxGripForceMn, 200, 20000),

            (ushort)Math.Clamp(ForceStiffnessKp, 10, 500),

            (ushort)Math.Clamp(ForceSensitivityMn, 50, 2000),

            SaveForceToFlash

        );

        ForceControlStatusText = $"已生效: 最大力 {MaxGripForceMn / 1000.0:F2}N, 刚度 {ForceStiffnessKp / 100.0:F2}N/°, 微触阈值 {ForceSensitivityMn / 1000.0:F2}N";

        LogStatusText = $"[力控配置] {ForceControlStatusText}";

    }



    [RelayCommand]

    private void SetPresetPrecision()

    {

        MaxGripForceMn = 1500;       // 1.50 N 微力夹持

        ForceStiffnessKp = 30;       // 0.30 N/° 柔顺刚度

        ForceSensitivityMn = 500;    // 500 mN = 0.50 N 微触触发阈值

        ApplyForceConfig();

        ForceControlStatusText = "已切换为【精密装配/微力夹持】(限力1.5N, 柔顺刚度, 0.5N微触)";

    }



    [RelayCommand]

    private void SetPresetStandard()

    {

        MaxGripForceMn = 5000;       // 5.00 N 标准力

        ForceStiffnessKp = 50;       // 0.50 N/° 标准刚度

        ForceSensitivityMn = 600;    // 600 mN = 0.60 N

        ApplyForceConfig();

        ForceControlStatusText = "已切换为【标准柔顺抓取】(限力5.0N, 标准刚度, 0.6N微触)";

    }



    [RelayCommand]

    private void SetPresetStrong()

    {

        MaxGripForceMn = 12000;      // 12.0 N 强力抓取

        ForceStiffnessKp = 150;      // 1.50 N/° 强刚度

        ForceSensitivityMn = 800;    // 800 mN = 0.80 N

        ApplyForceConfig();

        ForceControlStatusText = "已切换为【强力抓取/重物夹持】(限力12.0N, 强刚度, 0.8N微触)";

    }



    // 波形示波器控制

    [ObservableProperty]

    private bool _isWaveformPaused;



    // 自动化往复弯曲测试参数 (auto_bend.py 移植)

    [ObservableProperty]

    private bool _isAutoBending;



    [ObservableProperty]

    private string _autoBendMode = "硬件S型端点往复 (推荐 - 丝滑无卡顿)"; // 硬件端点往复, Sine, Triangle



    [ObservableProperty]

    private double _autoBendAmplitude = 35.0; // 默认幅值 ±35° (适配弯曲限位 -45°~+45°)



    [ObservableProperty]

    private double _autoBendPeriodSec = 3.0; // 默认周期 3.0 秒



    [ObservableProperty]

    private int _autoBendFingerTarget = 0; // 0: 所有弯曲, 1: J1, 2: J2, 3: J3



    // 动作序列测试状态

    [ObservableProperty]

    private bool _isRunningSequence;



    [ObservableProperty]

    private int _currentSequenceStepIndex = 0;

    // 全局按键互动巡回控制状态
    public enum InteractiveKeyState
    {
        Idle,
        RunningOneByOne,
        RunningTestAll,
        Transitioning
    }

    private InteractiveKeyState _interactiveState = InteractiveKeyState.Idle;
    private CancellationTokenSource? _interactiveCts;
    private const string OneByOneSequenceFileName = "one_by_one_test.json";
    private const string TestAllSequenceFileName = "test_all.json";

    [ObservableProperty]
    private bool _isKeyInteractiveEnabled = false;

    [ObservableProperty]
    private string _selectedInteractiveKey = "Space";

    [ObservableProperty]
    private string _interactiveStatusText = "待机 (1次:逐指 / 2次:全指)";

    public IReadOnlyList<string> AvailableInteractiveKeys { get; } = new[]
    {
        "Space", "F8", "F9", "F10", "F11", "F12", "Pause", "ScrollLock", "Enter"
    };



    public ObservableCollection<JointState> Joints { get; } = new();

    public ObservableCollection<ActionStep> SequenceSteps { get; } = new();



    // 运行日志集合与过滤

    private readonly DateTime _startTime = DateTime.Now;

    public string UptimeText => (DateTime.Now - _startTime).ToString(@"hh\:mm\:ss");



    public ObservableCollection<LogEntry> AllLogs { get; } = new();

    public ObservableCollection<LogEntry> FilteredLogs { get; } = new();



    [ObservableProperty]

    private string _selectedLogLevelFilter = "全部";



    [ObservableProperty]

    private string _logSearchKeyword = string.Empty;



    partial void OnSelectedLogLevelFilterChanged(string value) => RefreshFilteredLogs();

    partial void OnLogSearchKeywordChanged(string value) => RefreshFilteredLogs();



    // 最新反馈快照供图表与手势刷新直接读取

    public HandStatusFeedback? LatestFeedback { get; private set; }

    private bool _prevHadFault = false;



    // 断点姿态记忆与首次硬件姿态无缝对齐

    private readonly string _lastPoseFilePath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "last_pose.json");

    private bool _hasSyncedHardwarePoseOnConnect = false;

    private long _lastEnableCommandTimestamp = 0;



    public void SaveLastPoseToFile()

    {

        try

        {

            var angles = new double[Joints.Count];

            for (int i = 0; i < Joints.Count; i++)

            {

                angles[i] = Joints[i].TargetAngleDeg;

            }

            string json = JsonSerializer.Serialize(angles);

            File.WriteAllText(_lastPoseFilePath, json);

        }

        catch { }

    }



    private void LoadLastPoseFromFile()

    {

        try

        {

            if (File.Exists(_lastPoseFilePath))

            {

                string json = File.ReadAllText(_lastPoseFilePath);

                var angles = JsonSerializer.Deserialize<double[]>(json);

                if (angles != null && angles.Length == Joints.Count)

                {

                    for (int i = 0; i < Joints.Count; i++)

                    {

                        Joints[i].TargetAngleDeg = angles[i];

                        Joints[i].CurrentAngleDeg = angles[i];

                        Joints[i].InterpolatedAngleDeg = angles[i];

                        Joints[i].IsJointEnabled = false; // 上位机默认保持泄力/失能态

                    }

                }

            }

        }

        catch { }

    }



    private readonly string _jointLimitsFilePath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "joint_limits.json");



    private class JointLimitRecord

    {

        public double MaxVelocity { get; set; }

        public double MaxAcceleration { get; set; }

        public double InPositionTolerance { get; set; } = 0.0;

    }



    public void SaveJointLimitsToFile()

    {

        try

        {

            var limits = new JointLimitRecord[Joints.Count];

            for (int i = 0; i < Joints.Count; i++)

            {

                limits[i] = new JointLimitRecord

                {

                    MaxVelocity = Joints[i].MaxVelocityDegS,

                    MaxAcceleration = Joints[i].MaxAccelerationDegS2,

                    InPositionTolerance = Joints[i].InPositionToleranceDeg

                };

            }

            string json = JsonSerializer.Serialize(limits, new JsonSerializerOptions { WriteIndented = true });

            File.WriteAllText(_jointLimitsFilePath, json);

        }

        catch { }

    }



    private void LoadJointLimitsFromFile()

    {

        try

        {

            if (File.Exists(_jointLimitsFilePath))

            {

                string json = File.ReadAllText(_jointLimitsFilePath);

                var limits = JsonSerializer.Deserialize<JointLimitRecord[]>(json);

                if (limits != null && limits.Length == Joints.Count)

                {

                    bool needResave = false;

                    for (int i = 0; i < Joints.Count; i++)

                    {

                        Joints[i].MaxVelocityDegS = limits[i].MaxVelocity;

                        Joints[i].MaxAccelerationDegS2 = limits[i].MaxAcceleration;

                        if (limits[i].InPositionTolerance > 0.05)

                        {

                            if (!Joints[i].IsWaveJoint && limits[i].InPositionTolerance < 1.0)

                            {

                                Joints[i].InPositionToleranceDeg = 2.0;

                                needResave = true;

                            }

                            else

                            {

                                Joints[i].InPositionToleranceDeg = limits[i].InPositionTolerance;

                            }

                        }

                    }

                    if (needResave)

                    {

                        SaveJointLimitsToFile();

                    }

                }

            }

        }

        catch { }

    }



    [RelayCommand]

    private void ResetDefaultMotionLimits()

    {

        foreach (var joint in Joints)

        {

            joint.MaxVelocityDegS = joint.IsWaveJoint ? 60.0 : 45.0;

            joint.MaxAccelerationDegS2 = joint.IsWaveJoint ? 120.0 : 90.0;

            joint.InPositionToleranceDeg = 2.0;

        }

        SaveJointLimitsToFile();

        AddLog("CMD", "运动限速", "已将所有 5 关节运动限速与到位门限重置为默认值 (全手各关节±2.0°)");

    }



    public MainViewModel()

    {

        // 1. 初始化 5 关节模型 (0..2 弯曲, 3..4 侧摆)

        // 全手 5 关节到位门限统一定义为 ±1.5°

        Joints.Add(new JointState { Index = 0, Name = "J1 弯曲手指 1", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 2.0 });

        Joints.Add(new JointState { Index = 1, Name = "J2 弯曲手指 2", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 2.0 });

        Joints.Add(new JointState { Index = 2, Name = "J3 弯曲手指 3", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 2.0 });

        Joints.Add(new JointState { Index = 3, Name = "J4 侧摆手指 4", IsWaveJoint = true, TargetAngleDeg = 0, InPositionToleranceDeg = 2.0, MaxVelocityDegS = 60.0, MaxAccelerationDegS2 = 120.0 });

        Joints.Add(new JointState { Index = 4, Name = "J5 侧摆手指 5", IsWaveJoint = true, TargetAngleDeg = 0, InPositionToleranceDeg = 2.0, MaxVelocityDegS = 60.0, MaxAccelerationDegS2 = 120.0 });

        ResetCartesianStraightPose();
        UpdateCartesianActualPositions();

        // 上电载入历史保存姿态，界面默认保持之前状态，电机全部默认为未使能/泄力状态
        LoadLastPoseFromFile();

        // 初始化样机全手各节点版本看板骨架 (主控板 + 5 指节节点)
        DeviceNodesVersionList.Add(new NodeVersionItemModel { NodeId = 0, NodeName = "主控板 (Master)", DeviceTypeName = "主控制器 (STM32G474RETx)" });
        DeviceNodesVersionList.Add(new NodeVersionItemModel { NodeId = 1, NodeName = "弯曲关节 1 (J1 拇指)", DeviceTypeName = "弯曲伺服驱动 (STM32G431CBUx)" });
        DeviceNodesVersionList.Add(new NodeVersionItemModel { NodeId = 2, NodeName = "弯曲关节 2 (J2 食指)", DeviceTypeName = "弯曲伺服驱动 (STM32G431CBUx)" });
        DeviceNodesVersionList.Add(new NodeVersionItemModel { NodeId = 3, NodeName = "弯曲关节 3 (J3 中指)", DeviceTypeName = "弯曲伺服驱动 (STM32G431CBUx)" });
        DeviceNodesVersionList.Add(new NodeVersionItemModel { NodeId = 4, NodeName = "侧摆关节 4 (J4 侧摆1)", DeviceTypeName = "侧摆直流驱动 (STM32G431CBUx)" });
        DeviceNodesVersionList.Add(new NodeVersionItemModel { NodeId = 5, NodeName = "侧摆关节 5 (J5 侧摆2)", DeviceTypeName = "侧摆直流驱动 (STM32G431CBUx)" });



        // 2. 初始化底层通信定频工作线程

        _worker = new HandCommunicationWorker();

        _worker.ConnectionChanged += OnConnectionChanged;

        _worker.FeedbackReceived += OnFeedbackReceived;

        _worker.RawDebugReceived += OnRawDebugFeedbackReceived;

        _worker.VersionInfoReceived += OnVersionInfoReceived;

        _worker.CalibAckReceived += OnCalibAckReceived;

        _worker.ParamAckReceived += OnParamAckReceived;

        _worker.FaultListReceived += OnMultiFaultReportReceived;

        _worker.CommStatsUpdated += (tx, rx, loss, rate, fps) =>
        {
            Application.Current?.Dispatcher?.InvokeAsync(() =>
            {
                TotalTxPackets = tx;
                TotalRxPackets = rx;
                TotalLossPackets = loss;
                ActualCommFpsText = $"{fps:F1} Hz ({(fps > 0 ? 1000.0 / fps : 0):F1} ms)";
                PacketLossRateText = $"{loss:N0} ({rate:F2}%)";
                LossRateColorHex = rate > 2.0 ? "#EF4444" : (rate > 0.05 ? "#F59E0B" : "#10B981");
            });
        };


        _worker.LogMessage += msg =>

        {

            AddLog("INFO", "底层通信", msg);

        };



        foreach (var joint in Joints)

        {

            joint.PropertyChanged += (s, e) =>

            {

                if (e.PropertyName == nameof(JointState.TargetAngleDeg) || e.PropertyName == nameof(JointState.MidTargetAngleDeg))

                {

                    // 1. 【断连安全红线拦截】：断连状态下严禁修改任何目标角度，强制回滚并拦截非法操作
                    if (!IsConnected)
                    {
                        if (Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg) > 0.001)
                        {
                            joint.TargetAngleDeg = joint.CurrentAngleDeg;
                        }
                        return;
                    }

                    // 2. 【防自激死锁保护】：程序后台同步（如整机卸力/遥测回包物理跟随）时，绝不允许误触滑块自动使能
                    if (_isSyncingTargets != 0)
                    {
                        return;
                    }

                    double curTrackingErr;
                    if (!joint.IsWaveJoint && joint.TargetAngleDeg < -40.0 && joint.CurrentAngleDeg <= -35.0)
                    {
                        curTrackingErr = Math.Abs(joint.TargetAngleDeg - joint.InterpolatedAngleDeg);
                    }
                    else
                    {
                        curTrackingErr = Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg);
                    }

                    if (curTrackingErr > joint.InPositionToleranceDeg)
                    {
                        joint.IsReached = false;
                        _jointInTolTimestamps[joint.Index] = 0;
                        IsAllJointsReached = false;
                        MotionSummaryText = "正在运动跟踪...";
                    }



                    if (!IsAutoBending && !IsRunningSequence)

                    {

                        // 仅在连接正常时向底层硬件同步目标 (若设备处于故障或未使能态，自动清障使能无缝放行)

                        if (!IsConnected)

                        {

                            return;

                        }



                        if (AutoEnableOnTargetChange && (!joint.IsJointEnabled || SysStateRaw == 0x00 || SysStateRaw == 0xFF))

                        {

                            joint.IsJointEnabled = true;

                            if (SysStateRaw == 0xFF)

                            {

                                _worker.PostSysCtrl(ProtocolConstants.SysCtrlClearFault);

                            }

                            _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, ProtocolConstants.JointMaskAll);

                        }



                        if (!joint.IsJointEnabled)

                        {

                            return;

                        }



                        if (!IsInterpolationEnabled)

                        {

                            SyncTargetsToWorker();

                        }

                    }

                }

                else if (e.PropertyName == nameof(JointState.MaxVelocityDegS) || 

                         e.PropertyName == nameof(JointState.MaxAccelerationDegS2) ||

                         e.PropertyName == nameof(JointState.InPositionToleranceDeg))

                {

                    SaveJointLimitsToFile();

                }

            };

        }



        // 3. 初始化 8 步动作序列表格 (默认从 test_all.json 加载动作序列；若不存在则使用 test_all.json 对应的缺省动作参数)
        bool loadedFromDefaultJson = false;
        try
        {
            string defaultJsonPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "test_all.json");
            if (File.Exists(defaultJsonPath))
            {
                string json = File.ReadAllText(defaultJsonPath, Encoding.UTF8);
                var steps = JsonSerializer.Deserialize<ObservableCollection<ActionStep>>(json);
                if (steps != null && steps.Count > 0)
                {
                    SequenceSteps.Clear();
                    foreach (var st in steps) SequenceSteps.Add(st);
                    loadedFromDefaultJson = true;
                }
            }
        }
        catch { }

        if (!loadedFromDefaultJson)
        {
            GenerateTourSequenceSteps();
        }



        _worker.Start();



        LoadJointLimitsFromFile();



        // 启动平滑插补运动引擎 (40Hz 定频实时限速限加计算)

        StartMotionInterpolationLoop();



        ActiveChannelName = _worker.ActiveChannel == CommunicationChannel.WebSocket 

            ? $"后端中继 (端口 5000)" 

            : "原生 USB 直连";



        AddLog("INFO", "上位机", $"三指五自由度灵巧手控制台就绪，通信引擎 [{ActiveChannelName}] 已启动 (平滑限速插补已开启)");

    }



    public void AddLog(string level, string source, string message)

    {

        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            var entry = new LogEntry

            {

                Level = level,

                Source = source,

                Message = message

            };



            AllLogs.Insert(0, entry);

            if (AllLogs.Count > 2000)

            {

                AllLogs.RemoveAt(AllLogs.Count - 1);

            }



            if (IsLogMatchFilter(entry))

            {

                FilteredLogs.Insert(0, entry);

                if (FilteredLogs.Count > 2000)

                {

                    FilteredLogs.RemoveAt(FilteredLogs.Count - 1);

                }

            }



            LogStatusText = $"[{entry.TimeString}] {message}";

        });

    }



    private bool IsLogMatchFilter(LogEntry entry)

    {

        if (SelectedLogLevelFilter != "全部" && !entry.Level.Equals(SelectedLogLevelFilter, StringComparison.OrdinalIgnoreCase))

        {

            return false;

        }



        if (!string.IsNullOrWhiteSpace(LogSearchKeyword))

        {

            if (!entry.Message.Contains(LogSearchKeyword, StringComparison.OrdinalIgnoreCase) &&

                !entry.Source.Contains(LogSearchKeyword, StringComparison.OrdinalIgnoreCase))

            {

                return false;

            }

        }



        return true;

    }



    private void RefreshFilteredLogs()

    {

        FilteredLogs.Clear();

        foreach (var entry in AllLogs)

        {

            if (IsLogMatchFilter(entry))

            {

                FilteredLogs.Add(entry);

            }

        }

    }



    private void OnConnectionChanged(bool connected)

    {

        if (!connected)

        {

            _hasSyncedHardwarePoseOnConnect = false;

            SaveLastPoseToFile();

            for (int i = 0; i < _motionEstimators.Length; i++)

            {

                _motionEstimators[i].Reset();

            }

        }

        else

        {

            // 刚连接上硬件时，主动向底层下发失能指令，确保硬件维持卸力停机，并触发下位机立即回传当前真实姿态

            _worker.PostSysCtrl(ProtocolConstants.SysCtrlDisable, ProtocolConstants.JointMaskAll);

        }



        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            IsConnected = connected;

            ConnectionStatusText = connected ? "已连接 (HID 40Hz)" : "未连接 (正在搜索...)";

            if (connected)

            {

                SysStateText = "已连接 (握手就绪)";

                FaultDetail = "正常无故障";

            }

            else

            {

                SysStateText = "未连接";

                HasFault = false;

                FaultDetail = "设备已断开";
                ResetInteractiveStateExternal("设备已断开");

            }

        });



        AddLog(connected ? "INFO" : "WARN", "USB HID", connected 

            ? "检测到三指灵巧手主控硬件已连接 (VID:0x0483 PID:0x5750，协商周期 25ms)" 

            : "三指灵巧手主控硬件连接已断开，正在持续尝试重新枚举...");

    }



    private void OnFeedbackReceived(HandStatusFeedback fb)

    {

        LatestFeedback = fb;

        Interlocked.Increment(ref _rxCount);

        Interlocked.Increment(ref _txCount);



        long now = Environment.TickCount64;



        // 高频更新 5 轴关节运动状态估算器 (FR-ANG-005)

        for (int i = 0; i < 5 && i < fb.AnglesDeg.Length; i++)

        {

            _motionEstimators[i].Update(fb.AnglesDeg[i], now);

        }



        if (now - _lastUiUpdateTimestamp < 33) // ~30Hz 节拍

        {

            return;

        }

        _lastUiUpdateTimestamp = now;



        // 若上一帧 UI 渲染仍在调度中，跳过本次调度，杜绝 WPF 消息泵队列积压导致卡顿

        if (Interlocked.CompareExchange(ref _isUiUpdating, 1, 0) != 0)

        {

            return;

        }



        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            try

            {

                TotalRxPackets = _rxCount;

                TotalTxPackets = _txCount;

                TotalDirectObservePackets = _rxCount;

                ObserveDataType = fb.DataType;

                ObserveReserved = fb.Reserved;

                BoardTempDegC = fb.BoardTempDegC;



                SysStateRaw = fb.SysStateRaw;

                SysStateText = fb.SysStateText;

                ErrCodeHex = fb.ErrCodeHex;

                HasFault = fb.HasFault;

                FaultDetail = ParseFaultSummary(fb);

                SyncTelemetryFaults(fb);



                // 故障保护锁死时，强制切断使能；若处于待机失能且非最近使能过渡期，同步关节为失能

                bool isRecentEnable = (Environment.TickCount64 - _lastEnableCommandTimestamp < 1500);

                if (fb.SysStateRaw == 0xFF)

                {

                    for (int i = 0; i < Joints.Count; i++)

                    {

                        if (Joints[i].IsJointEnabled) Joints[i].IsJointEnabled = false;

                    }

                }

                else if (fb.SysStateRaw == 0 && !isRecentEnable)

                {

                    for (int i = 0; i < Joints.Count; i++)

                    {

                        if (Joints[i].IsJointEnabled) Joints[i].IsJointEnabled = false;

                    }

                }



                if (fb.HasFault && !_prevHadFault)

                {

                    _prevHadFault = true;

                    AddLog("ERROR", "硬件故障", $"触发灵巧手故障保护: {FaultDetail} (ErrCode: {ErrCodeHex})");

                }

                else if (!fb.HasFault && _prevHadFault)

                {

                    _prevHadFault = false;

                    AddLog("INFO", "硬件恢复", "灵巧手硬件故障状态已恢复正常");

                }

                RgbStateText = fb.RgbState switch

                {

                    0 => "0 (待机模式)",

                    1 => "1 (正常运行)",

                    2 => "2 (告警快闪)",

                    _ => fb.RgbState.ToString()

                };

                PumpStateText = fb.PumpState == 1 ? "开启 (工作运行)" : "关闭 (待机停机)";



                bool firstSync = !_hasSyncedHardwarePoseOnConnect;

                bool anyDisabledSynced = false;



                Interlocked.Exchange(ref _isSyncingTargets, 1);

                try

                {

                    lock (_plannerLock)

                    {

                        for (int i = 0; i < 5 && i < Joints.Count; i++)

                        {

                            Joints[i].CurrentAngleDeg = fb.AnglesDeg[i];

                            Joints[i].CurrentMa = fb.CurrentsMa[i];

                            Joints[i].TemperatureDegC = fb.TemperaturesDegC[i];

                            if (i < 3)
                            {
                                double unwrapped = UnwrapJointMagCounts(i, fb.MagEncodersRaw[i]);
                                double diff = _isMagZeroCalibrated[i] ? (unwrapped - _calibMagRawOffsets[i]) : unwrapped;
                                Joints[i].MagEncoderAngleDeg = (diff / 65536.0) * 360.0;
                            }
                            else
                            {
                                Joints[i].MagEncoderAngleDeg = fb.MagEncodersDeg[i];
                            }

                            Joints[i].MagEncoderRaw = fb.MagEncodersRaw[i];
                            if (Joints[i].RawHallCount == 0)
                            {
                                Joints[i].RawHallCount = fb.MagEncodersRaw[i];
                            }



                            // 同步更新转动方向与实时角速度 (FR-ANG-005)

                            Joints[i].MotionDirection = _motionEstimators[i].CurrentState;

                            Joints[i].AngularVelocityDegS = Math.Round(_motionEstimators[i].FilteredVelocityDegS, 1);



                            if (i < 3)

                            {

                                // 开机 20 帧均值自动去皮归零 (彻底避免单帧噪声锁偏零点，确保开机静态严格为 0.00N)
                                if (i == 0 && !_hasInitedTareOffsets && fb.Strain1 != null && fb.Strain2 != null)
                                {
                                    _startupTareCount++;
                                    for (int k = 0; k < 3; k++)
                                    {
                                        _startupTareSumS1[k] += fb.Strain1[k];
                                        _startupTareSumS2[k] += fb.Strain2[k];
                                        StrainTareOffsetsS1[k] = (int)Math.Round(_startupTareSumS1[k] / (double)_startupTareCount);
                                        StrainTareOffsetsS2[k] = (int)Math.Round(_startupTareSumS2[k] / (double)_startupTareCount);
                                    }
                                    if (_startupTareCount >= StartupTareTargetFrames)
                                    {
                                        _hasInitedTareOffsets = true;
                                        ResetStrainFilters();
                                    }
                                }

                                // 硬件通道映射: 放大器3 -> S1 (指中, 受压ADC变小, k=-0.073214), 放大器2 -> S2 (指尖, 受压ADC变大, k=+0.067127)
                                short effS1 = (short)(fb.Strain1[i] - StrainTareOffsetsS1[i]);
                                short effS2 = (short)(fb.Strain2[i] - StrainTareOffsetsS2[i]);

                                // 经三层高精密滤波 (7点中值 + EMA平滑 + 双向静止零点自愈 + 软死区) 解算物理接触力
                                double f1 = _hasInitedTareOffsets ? _strainFiltersS1[i].Update(effS1) : 0.0;
                                double f2 = _hasInitedTareOffsets ? _strainFiltersS2[i].Update(effS2) : 0.0;
                                FilteredForceS1[i] = f1;
                                FilteredForceS2[i] = f2;
                                double fVal = Math.Round(Math.Max(f1, f2), 3);

                                fb.ForcesN[i] = fVal;
                                fb.Strain1[i] = effS1;
                                fb.Strain2[i] = effS2;
                                Joints[i].Strain1 = effS1;
                                Joints[i].Strain2 = effS2;
                                Joints[i].ForceN = fVal;
                                fb.IsContacted[i] = fVal >= (ForceSensAll * 0.001);
                                Joints[i].IsContacted = fb.IsContacted[i];

                                // 同步第二阶段 (指中蜷缩) 状态与当前实际角度
                                // 同步第二阶段 (指中蜷缩) 状态与当前实际角度 (基于 CAD 连杆机构运动学全闭环解算)
                                double effectiveBendDeg = (Joints[i].InterpolatedAngleDeg < -40.0 && Joints[i].CurrentAngleDeg <= -35.0)
                                    ? Joints[i].InterpolatedAngleDeg
                                    : Joints[i].CurrentAngleDeg;
                                var kinSol = FingerKinematics.SolveBendKinematics(effectiveBendDeg, isMidFinger: (i == 2));
                                Joints[i].MidCurrentAngleDeg = Math.Round(Math.Abs(kinSol.MidDeg), 1);
                                Joints[i].IsStage2Active = kinSol.IsStage2;
                            }

                            UpdateCartesianActualPositions();



                            // 处于未使能/泄力状态或首次连接时：目标角度与插补角度实时跟随当前实测物理角度，确保点使能瞬间零误差原地保持

                            if (firstSync || !Joints[i].IsJointEnabled)

                            {

                                Joints[i].TargetAngleDeg = fb.AnglesDeg[i];

                                Joints[i].InterpolatedAngleDeg = fb.AnglesDeg[i];

                                Joints[i].CurrentVelocityDegS = 0.0;

                                Joints[i].IsReached = true;

                                Joints[i].TrackingErrorDeg = 0.0;

                                _jointInTolTimestamps[i] = Environment.TickCount64;

                                _lastCoordinatedTargets[i] = fb.AnglesDeg[i];

                                anyDisabledSynced = true;

                            }

                        }



                        // 触觉感知与力控全局状态汇总 (FR-FC-006 / FR-FC-007)

                        IsJ1Contacted = fb.IsContacted[0];

                        IsJ2Contacted = fb.IsContacted[1];

                        IsJ3Contacted = fb.IsContacted[2];

                        J1ForceN = fb.ForcesN[0];

                        J2ForceN = fb.ForcesN[1];

                        J3ForceN = fb.ForcesN[2];

                        IsGripForceSaturated = fb.IsForceSaturated;



                        if (anyDisabledSynced)

                        {

                            _isCoordinatedPlannerInit = false;

                        }

                    }

                }

                finally

                {

                    Interlocked.Exchange(ref _isSyncingTargets, 0);

                }



                if (firstSync)

                {

                    _hasSyncedHardwarePoseOnConnect = true;

                    IsAllJointsReached = true;

                    MotionSummaryText = "全手已到位";

                    SaveLastPoseToFile();



                    AddLog("INFO", "姿态对齐", $"【开机姿态保持】已自动对齐硬件当前实测断点角度 (J1={fb.AnglesDeg[0]:F1}°, J2={fb.AnglesDeg[1]:F1}°, J3={fb.AnglesDeg[2]:F1}°, J4={fb.AnglesDeg[3]:F1}°, J5={fb.AnglesDeg[4]:F1}°)，电机开机保持静止");

                }



                if (anyDisabledSynced)

                {

                    SyncTargetsToWorker();

                }



                // 实时评估 5 关节运动到位状态 (上位机实时闭环判定是否到达目标位置)

                UpdateInPositionStates();

            }

            finally

            {

                Interlocked.Exchange(ref _isUiUpdating, 0);

            }

        });

    }



    /// <summary>

    /// 评估 5 关节运动到位状态 (误差容差死区判定 + 连续驻留稳定窗口滤波)

    /// </summary>

    public void UpdateInPositionStates()

    {

        long now = Environment.TickCount64;

        bool allReached = true;

        int movingCount = 0;



        for (int i = 0; i < 5 && i < Joints.Count; i++)

        {

            var joint = Joints[i];

            if (!joint.IsJointEnabled || SysStateRaw == 0x00 || SysStateRaw == 0xFF)

            {

                // 未使能或故障停机时，不作为运动跟踪中判断

                joint.IsReached = true;

                joint.TrackingErrorDeg = 0.0;

                _jointInTolTimestamps[i] = 0;

                continue;

            }



            double error;
            bool isStage2Target = (!joint.IsWaveJoint && joint.TargetAngleDeg < -40.0);

            if (isStage2Target)
            {
                // 方案 A + 方案 B 融合：当目标处于第二阶段时，到位判定改由实际驱动行程闭环
                if (joint.CurrentAngleDeg > -35.0)
                {
                    // 基节尚未靠死在底座平台，包含向平台靠拢误差与驱动插补误差
                    error = Math.Abs(-40.0 - joint.CurrentAngleDeg) + Math.Abs(joint.TargetAngleDeg - joint.InterpolatedAngleDeg);
                }
                else
                {
                    // 基节已贴合平台，由电机实际驱动规划行程闭环
                    error = Math.Abs(joint.TargetAngleDeg - joint.InterpolatedAngleDeg);
                }
            }
            else
            {
                // 第一阶段或侧摆关节：由真实编码器实测角度直接闭环
                error = Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg);
            }

            joint.TrackingErrorDeg = Math.Round(error, 1);

            if (Math.Abs(joint.TargetAngleDeg - _lastEvaluatedTargets[i]) > 0.01)
            {
                _lastEvaluatedTargets[i] = joint.TargetAngleDeg;
                if (error > joint.InPositionToleranceDeg)
                {
                    joint.IsReached = false;
                    _jointInTolTimestamps[i] = 0;
                }
            }

            // 策略 B 迟滞死区判定：进入死区 <= InPositionToleranceDeg，到位锁存后外力偏离 > 5.0° 才退出到位状态
            double exitTol = Math.Max(3.5, joint.InPositionToleranceDeg);
            double effectiveTol = joint.IsReached ? exitTol : joint.InPositionToleranceDeg;

            if (error <= effectiveTol)

            {

                if (_jointInTolTimestamps[i] == 0)

                {

                    _jointInTolTimestamps[i] = now;

                }



                // 在容差区间内连续稳定维持 >= 60ms (消除高速飞跃目标点时的瞬间误判)，判定为稳态到位

                if (now - _jointInTolTimestamps[i] >= 40)

                {

                    joint.IsReached = true;

                }

                else

                {

                    joint.IsReached = false;

                    allReached = false;

                    movingCount++;

                }

            }

            else

            {

                _jointInTolTimestamps[i] = 0;

                joint.IsReached = false;

                allReached = false;

                movingCount++;

            }

        }



        int rotatingCount = 0;

        for (int i = 0; i < 5 && i < Joints.Count; i++)

        {

            if (Joints[i].IsJointEnabled && Joints[i].IsRotating)

            {

                rotatingCount++;

            }

        }



        IsAllJointsReached = allReached;

        if (rotatingCount > 0)

        {

            MotionSummaryText = $"正在转动运行 ({rotatingCount} 轴)...";

        }

        else

        {

            MotionSummaryText = allReached ? "全手已到位 (静止)" : $"正在运动跟踪 ({movingCount} 轴)...";

        }

    }



    /// <summary>

    /// 上位机闭环判断接口：检查指定关节是否到达目标位置

    /// </summary>

    public bool IsJointInPosition(int jointIndex, double? customToleranceDeg = null)

    {

        if (jointIndex < 0 || jointIndex >= Joints.Count) return false;

        var joint = Joints[jointIndex];

        if (!joint.IsJointEnabled) return true;

        double tol = customToleranceDeg ?? joint.InPositionToleranceDeg;

        double error;
        if (!joint.IsWaveJoint && joint.TargetAngleDeg < -40.0)
        {
            error = joint.CurrentAngleDeg > -35.0
                ? Math.Abs(-40.0 - joint.CurrentAngleDeg) + Math.Abs(joint.TargetAngleDeg - joint.InterpolatedAngleDeg)
                : Math.Abs(joint.TargetAngleDeg - joint.InterpolatedAngleDeg);
        }
        else
        {
            error = Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg);
        }

        return error <= tol && joint.IsReached;

    }



    /// <summary>

    /// 上位机闭环判断接口：检查所有使能关节是否均已到达目标位置

    /// </summary>

    public bool AreAllEnabledJointsInPosition()

    {

        for (int i = 0; i < Joints.Count; i++)

        {

            if (Joints[i].IsJointEnabled && !Joints[i].IsReached)

            {

                return false;

            }

        }

        return true;

    }



    private string ParseFaultSummary(HandStatusFeedback fb)

    {

        if (fb.SysStateRaw != 0xFF && (fb.ErrCode & ProtocolConstants.FaultMask) == 0) return "正常无故障";



        var sb = new StringBuilder();

        if (fb.IsBusOverVoltage) sb.Append("母线过压(>28V) ");

        if (fb.IsBusUnderVoltage) sb.Append("母线欠压(<20V) ");

        if (fb.IsOverTemperature) sb.Append("腔体超温(>65℃) ");

        if (fb.IsUsbTimeout) sb.Append("USB离线超时 ");

        if (fb.IsJoint0OverCurrent) sb.Append("J1堵转过流 ");

        if (fb.IsJoint1OverCurrent) sb.Append("J2堵转过流 ");

        if (fb.IsJoint2OverCurrent) sb.Append("J3堵转过流 ");

        if (fb.IsJoint3OverCurrent) sb.Append("J4堵转过流 ");

        if (fb.IsJoint4OverCurrent) sb.Append("J5堵转过流 ");

        if (fb.IsTargetOutOfRange) sb.Append("目标超出限位 ");

        if (fb.IsEstopActive) sb.Append("急停停止锁止(E-STOP) ");

        if (fb.IsStrainSensorFault) sb.Append("力传感异常(断线/饱和) ");

        if (sb.Length == 0 && fb.SysStateRaw == 0xFF) sb.Append("系统保护锁死");



        string res = sb.ToString().Trim();

        return string.IsNullOrEmpty(res) ? "正常运行" : res;

    }



    private int _isSyncingTargets = 0;



    public void SyncTargetsToWorker()

    {

        if (Interlocked.CompareExchange(ref _isSyncingTargets, 1, 0) != 0)

        {

            return;

        }



        try

        {

            short[] targets = new short[5];

            for (int i = 0; i < 5; i++)

            {

                if (i < Joints.Count)

                {

                    double angle = IsInterpolationEnabled ? Joints[i].InterpolatedAngleDeg : Joints[i].TargetAngleDeg;

                    targets[i] = (short)Math.Round(angle * 100.0);

                }

            }

            short[] targetMids = new short[3];
            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                targetMids[i] = (short)Math.Round(Joints[i].MidTargetAngleDeg * 100.0);
            }
            _worker.SetTargets(targets, ControlMode, targetMids);

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }

    }



    private void StartMotionInterpolationLoop()

    {

        _motionCts?.Cancel();

        _motionCts = new CancellationTokenSource();

        var token = _motionCts.Token;



        Task.Run(async () =>

        {

            var sw = Stopwatch.StartNew();

            double lastTime = sw.Elapsed.TotalSeconds;



            while (!token.IsCancellationRequested)

            {

                double now = sw.Elapsed.TotalSeconds;

                double dt = Math.Clamp(now - lastTime, 0.010, 0.050);

                lastTime = now;



                try




                {




                    StepMotionInterpolation(dt);




                }




                catch (Exception ex)




                {




                    System.Diagnostics.Debug.WriteLine($"[MotionLoop Err] {ex.Message}");




                }



                await Task.Delay(25, token).ConfigureAwait(false); // 40Hz 定频更新

            }

        }, token);

    }



    private void StepMotionInterpolation(double dt)

    {

        // 无论是否使能均实时计算笛卡尔指尖实际空间坐标与误差
        UpdateCartesianActualPositions();

        // 设备未连接、故障保护锁死或处于急停态时不驱动插补

        if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))

        {

            for (int i = 0; i < Joints.Count; i++)

            {

                Joints[i].CurrentVelocityDegS = 0.0;

            }

            return;

        }



        short[] targets = new short[5];

        bool hasEnabledJoint = false;



        lock (_plannerLock)

        {

            for (int i = 0; i < 5 && i < Joints.Count; i++)

            {

                if (Joints[i].IsJointEnabled)

                {

                    hasEnabledJoint = true;

                    break;

                }

            }

            if (IsCartesianMode)
            {
                // 1. 步进笛卡尔空间解析速度积分
                StepCartesianClosedLoop(dt);

                // 2. 将平滑积分角度直接透传下发，避开五次多项式批规划器反复打断
                for (int i = 0; i < 5; i++)
                {
                    if (i >= Joints.Count) break;
                    var joint = Joints[i];
                    if (!joint.IsJointEnabled)
                    {
                        joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;
                        joint.CurrentVelocityDegS = 0.0;
                    }
                    else
                    {
                        joint.InterpolatedAngleDeg = joint.TargetAngleDeg;
                    }
                    targets[i] = (short)Math.Round(joint.InterpolatedAngleDeg * 100.0);
                }
                _isCoordinatedPlannerInit = false;
            }
            else if (!IsInterpolationEnabled)

            {

                // 直通模式 (不使用插补)

                for (int i = 0; i < 5; i++)

                {

                    if (i >= Joints.Count) break;

                    var joint = Joints[i];

                    if (!joint.IsJointEnabled)

                    {

                        joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                        joint.CurrentVelocityDegS = 0.0;

                    }

                    else

                    {

                        joint.InterpolatedAngleDeg = joint.TargetAngleDeg;

                        joint.CurrentVelocityDegS = 0.0;

                    }

                    targets[i] = (short)Math.Round(joint.InterpolatedAngleDeg * 100.0);

                }

                _isCoordinatedPlannerInit = false;

            }

            else

            {

                // 多关节协同时间同步五次多项式 S 型插补模式

                double[] currentPos = new double[5];

                double[] targetPos = new double[5];

                double[] maxV = new double[5];

                double[] maxA = new double[5];

                bool targetChanged = !_isCoordinatedPlannerInit;



                for (int i = 0; i < 5; i++)

                {

                    if (i < Joints.Count)

                    {

                        var joint = Joints[i];

                        if (joint.IsJointEnabled)

                        {

                            currentPos[i] = joint.InterpolatedAngleDeg;

                            double minLim = Math.Min(joint.MinAngle, joint.MaxAngle);
                            double maxLim = Math.Max(joint.MinAngle, joint.MaxAngle);
                            targetPos[i] = Math.Clamp(joint.TargetAngleDeg, minLim, maxLim);

                            maxV[i] = Math.Max(5.0, joint.MaxVelocityDegS);

                            maxA[i] = Math.Max(10.0, joint.MaxAccelerationDegS2);

                        }

                        else

                        {

                            currentPos[i] = joint.CurrentAngleDeg;

                            targetPos[i] = joint.CurrentAngleDeg;

                            maxV[i] = 45.0;

                            maxA[i] = 90.0;

                        }



                        if (Math.Abs(targetPos[i] - _lastCoordinatedTargets[i]) > 0.005 || !_isCoordinatedPlannerInit)

                        {

                            targetChanged = true;
                            double initErr = Math.Abs(targetPos[i] - joint.CurrentAngleDeg);
                            _jointTrajectoryDone[i] = (initErr <= joint.InPositionToleranceDeg);

                        }

                    }

                }



                if (targetChanged)

                {

                    double speedFactor = (IsRunningSequence && _currentStepSpeedFactor > 0) ? _currentStepSpeedFactor : 1.0;

                    _coordinatedPlanner.Plan(currentPos, targetPos, maxV, maxA, speedFactor);

                    for (int i = 0; i < 5; i++)

                    {

                        _lastCoordinatedTargets[i] = targetPos[i];

                    }

                    _isCoordinatedPlannerInit = true;

                }



                var (nextPositions, nextVelocities) = _coordinatedPlanner.Step(dt);
                bool allEnabledInDeadband = true;

                for (int i = 0; i < 5; i++)

                {

                    if (i < Joints.Count)

                    {

                        var joint = Joints[i];

                        if (joint.IsJointEnabled)
                        {
                            // 保持五次多项式轨迹连续平滑输出，避免在末端进入死区瞬间生硬跳变造成卡顿
                            if (_coordinatedPlanner.IsCompleted)
                            {
                                joint.InterpolatedAngleDeg = targetPos[i];
                                joint.CurrentVelocityDegS = 0.0;
                            }
                            else
                            {
                                joint.InterpolatedAngleDeg = nextPositions[i];
                                joint.CurrentVelocityDegS = nextVelocities[i];
                                allEnabledInDeadband = false;
                            }
                        }

                        else

                        {

                            joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                            joint.CurrentVelocityDegS = 0.0;

                        }

                        targets[i] = (short)Math.Round(joint.InterpolatedAngleDeg * 100.0);

                    }

                }

                // 全手到了死区上位机停止插补
                if (allEnabledInDeadband && !_coordinatedPlanner.IsCompleted)
                {
                    _coordinatedPlanner.Reset(targetPos);
                }

            }

        }



        if (hasEnabledJoint)

        {

            short[] targetMids = new short[3];
            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                targetMids[i] = (short)Math.Round(Joints[i].MidTargetAngleDeg * 100.0);
            }
            _worker.SetTargets(targets, ControlMode, targetMids);

        }

    }



    [RelayCommand]

    private void SwitchToWebSocket()

    {

        string portStr = string.IsNullOrWhiteSpace(BackendPort) ? "5000" : BackendPort.Trim();

        string url = $"ws://127.0.0.1:{portStr}/ws";

        _worker.SwitchChannel(CommunicationChannel.WebSocket, url);

        ActiveChannelName = $"后端中继 (端口 {portStr})";

        AddLog("INFO", "通信通道", $"【通信模式切换】已切换至后端 WebSocket 通道: {url}");

    }



    [RelayCommand]

    private void SwitchToUsbDirect()

    {

        _worker.SwitchChannel(CommunicationChannel.DirectUsb);

        ActiveChannelName = "原生免驱 USB 直连";

        AddLog("INFO", "通信通道", "【通信模式切换】已切换至原生 USB HID 直连通道 (VID:0x0483, PID:0x5750)");

    }



    [RelayCommand]

    private void ReconnectComm()

    {

        string portStr = string.IsNullOrWhiteSpace(BackendPort) ? "5000" : BackendPort.Trim();

        string url = $"ws://127.0.0.1:{portStr}/ws";

        _worker.SwitchChannel(_worker.ChannelMode, url);

        ActiveChannelName = _worker.ActiveChannel == CommunicationChannel.WebSocket

            ? $"后端中继 (端口 {portStr})"

            : "原生免驱 USB 直连";

        AddLog("INFO", "通信通道", $"【通信刷新】已触发通信通道重新自检与连接 ({ActiveChannelName})");

    }



    [RelayCommand]

    private void KillPythonBackend()

    {

        try

        {

            var processes = System.Diagnostics.Process.GetProcessesByName("python");

            int count = 0;

            foreach (var p in processes)

            {

                try

                {

                    p.Kill();

                    count++;

                }

                catch { }

            }

            AddLog("WARN", "进程管理", $"已终止 {count} 个 Python 进程，后台 USB/端口占用已完全释放！正在切换至 USB 原生直连...");

            SwitchToUsbDirect();

        }

        catch (Exception ex)

        {

            AddLog("ERROR", "进程管理", $"终止 Python 进程失败: {ex.Message}");

        }

    }



    public void PostJointEnable(byte mask)

    {

        _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, mask);

    }



    [RelayCommand]

    private void StartPositionControl()

    {

        if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))

        {

            AddLog("WARN", "控制模式", "设备未连接或处于故障状态，无法切换模式");

            return;

        }



        ControlMode = ProtocolConstants.CtrlModePosition;

        _lastEnableCommandTimestamp = Environment.TickCount64;



        // 1. 无缝接管：将此前未使能/卸力的关节目标角度与插补器同步为当前物理实测角度，防止切入闭环时突跳

        Interlocked.Exchange(ref _isSyncingTargets, 1);

        try

        {

            lock (_plannerLock)

            {

                for (int i = 0; i < Joints.Count; i++)

                {

                    var joint = Joints[i];

                    if (!joint.IsJointEnabled)

                    {

                        joint.TargetAngleDeg = joint.CurrentAngleDeg;

                        joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                        joint.CurrentVelocityDegS = 0.0;

                        joint.IsJointEnabled = true;

                        if (i < _lastCoordinatedTargets.Length)

                        {

                            _lastCoordinatedTargets[i] = joint.CurrentAngleDeg;

                        }

                    }

                }

                _isCoordinatedPlannerInit = false;

            }

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }



        // 2. 先同步当前目标至底层通信缓存，再下发整机使能命令

        SyncTargetsToWorker();

        _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, ProtocolConstants.JointMaskAll);
        _lastEnableCommandTimestamp = Environment.TickCount64;



        LogStatusText = "已切入【位置控制模式 (Position)】，全手 5 关节进入闭环位置跟踪状态";

        AddLog("CMD", "控制模式", "下发【位置控制 (Position Mode)】命令 (ctrlMode=0x01, SysState=0x01, 全部关节闭环位置跟踪)");

    }



    [RelayCommand]

    private void Enable()

    {

        if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))

        {

            AddLog("WARN", "控制指令", "灵巧手未连接或处于故障状态，无法执行使能操作");

            return;

        }



        _lastEnableCommandTimestamp = Environment.TickCount64;



        // 标记正在同步，避免 TargetAngleDeg 赋值触发 PropertyChanged 时二次进入

        Interlocked.Exchange(ref _isSyncingTargets, 1);

        try

        {

            lock (_plannerLock)

            {

                // 无缝接管：使能前，将所有关节的目标角度与插补规划器同步为当前实测物理角度，杜绝使能瞬间反转或突跳

                for (int i = 0; i < Joints.Count; i++)

                {

                    var joint = Joints[i];

                    joint.TargetAngleDeg = joint.CurrentAngleDeg;

                    joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                    joint.CurrentVelocityDegS = 0.0;

                    joint.IsJointEnabled = true;

                    if (i < _lastCoordinatedTargets.Length)

                    {

                        _lastCoordinatedTargets[i] = joint.CurrentAngleDeg;

                    }

                }

                _isCoordinatedPlannerInit = false;

            }

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }

        SyncTargetsToWorker();



        _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, ProtocolConstants.JointMaskAll);
        _lastEnableCommandTimestamp = Environment.TickCount64;

        AddLog("CMD", "控制指令", "下发【整机伺服使能 (All Enable)】命令 (SysState=0x01, 全部 5 关节无缝进入位置闭环控制)");

    }



    [RelayCommand]

    private void Disable()

    {

        _lastEnableCommandTimestamp = 0;



        Interlocked.Exchange(ref _isSyncingTargets, 1);

        try

        {

            lock (_plannerLock)

            {

                for (int i = 0; i < Joints.Count; i++)

                {

                    var joint = Joints[i];

                    joint.IsJointEnabled = false;

                    joint.TargetAngleDeg = joint.CurrentAngleDeg;

                    joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                    joint.CurrentVelocityDegS = 0.0;

                    if (i < _lastCoordinatedTargets.Length)

                    {

                        _lastCoordinatedTargets[i] = joint.CurrentAngleDeg;

                    }

                }

                _isCoordinatedPlannerInit = false;

            }

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }



        SyncTargetsToWorker();

        _worker.PostSysCtrl(ProtocolConstants.SysCtrlDisable, ProtocolConstants.JointMaskAll);

        if (_interactiveState != InteractiveKeyState.Transitioning)
        {
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (1次:逐指 / 2次:全指)";
        }

        AddLog("WARN", "控制指令", "下发【整机失能卸力 (All Disable)】命令 (SysState=0x00, 电机进入高阻态卸力，全部关节可被外力自由拨动)");

    }



    [RelayCommand]

    private void EnableJoint(JointState? joint)

    {

        if (joint == null || !IsConnected || SysStateRaw == 0xFF) return;

        byte mask = (byte)(1 << joint.Index);

        _lastEnableCommandTimestamp = Environment.TickCount64;



        // 无缝接管：使能瞬间将目标角度与插补规划器对齐到当前实测物理角度

        Interlocked.Exchange(ref _isSyncingTargets, 1);

        try

        {

            lock (_plannerLock)

            {

                joint.TargetAngleDeg = joint.CurrentAngleDeg;

                joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                joint.CurrentVelocityDegS = 0.0;

                joint.IsJointEnabled = true;

                if (joint.Index >= 0 && joint.Index < _lastCoordinatedTargets.Length)

                {

                    _lastCoordinatedTargets[joint.Index] = joint.CurrentAngleDeg;

                }

                _isCoordinatedPlannerInit = false;

            }

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }

        SyncTargetsToWorker();



        _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, mask);

        AddLog("CMD", "控制指令", $"下发【{joint.Name} 独立闭环使能】命令 (mask=0x{mask:X2})，当前角度 {joint.CurrentAngleDeg:F1}° 无缝切入位置闭环控制");

    }



    [RelayCommand]

    private void DisableJoint(JointState? joint)

    {

        if (joint == null) return;

        byte mask = (byte)(1 << joint.Index);

        _lastEnableCommandTimestamp = 0;



        Interlocked.Exchange(ref _isSyncingTargets, 1);

        try

        {

            lock (_plannerLock)

            {

                joint.IsJointEnabled = false;

                joint.TargetAngleDeg = joint.CurrentAngleDeg;

                joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;

                joint.CurrentVelocityDegS = 0.0;

                if (joint.Index >= 0 && joint.Index < _lastCoordinatedTargets.Length)

                {

                    _lastCoordinatedTargets[joint.Index] = joint.CurrentAngleDeg;

                }

                _isCoordinatedPlannerInit = false;

            }

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }



        SyncTargetsToWorker();

        _worker.PostSysCtrl(ProtocolConstants.SysCtrlDisable, mask);

        AddLog("WARN", "控制指令", $"下发【{joint.Name} 独立失能卸力】命令 (mask=0x{mask:X2})，电机卸力进入高阻态，关节可被外力手动自由拨动");

    }



    [RelayCommand]

    private void ToggleJointEnable(JointState? joint)

    {

        if (joint == null) return;

        if (joint.IsJointEnabled)

        {

            DisableJoint(joint);

        }

        else

        {

            EnableJoint(joint);

        }

    }



        partial void OnIsFaultMaskEnabledChanged(bool value)
    {
        ApplyFaultMaskOverride(value);

        // 调试模式下侧摆关节 (J4, J5) 允许扩展至 -20.0° 限位以供极限调试
        for (int i = 3; i < 5 && i < Joints.Count; i++)
        {
            Joints[i].CustomMinAngle = value ? -20.0 : (WaveLimitMin / 100.0);
        }

        // 勾选或取消屏蔽故障码时，即时就地刷新当前激活列表的展示状态，避免 DataGrid 行重绘闪烁
        foreach (var item in ActiveFaults)
        {
            if (value)
            {
                item.IsCleared = true;
                item.StatusText = "🟡 已屏蔽放行 (调试测试中)";
                item.StatusColor = "#D97706";
            }
            else
            {
                if (_clearedNonFatalFaultCodes.Contains(item.Code) && !item.IsFatal)
                {
                    item.IsCleared = true;
                    item.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
                    item.StatusColor = "#D97706";
                }
                else
                {
                    item.IsCleared = false;
                    item.StatusText = item.IsFatal ? "🔴 严重致命锁止" : "🟠 激活限制中";
                    item.StatusColor = item.IsFatal ? "#DC2626" : "#EA580C";
                }
            }
        }
        UpdateFaultCounters();
    }

    [RelayCommand]
    public void ToggleFaultMask()
    {
        IsFaultMaskEnabled = !IsFaultMaskEnabled;
    }

    [RelayCommand]
    public void ApplyFaultMaskOverride(bool enable)
    {
        _worker.PostFaultOverride(FaultMaskJoints, enable);
        FaultMaskStatusText = enable ? "⚠️ 故障屏蔽调试模式中 (允许带故障测试单指)" : "故障保护生效中 (未屏蔽)";
        if (enable)
        {
            AddLog("WARN", "调试模式", $"【故障码屏蔽调试已开启】已向主控下发故障屏蔽放行指令 (mask=0x{FaultMaskJoints:X2})，整条链路 (上位机-Master-Finger) 允许在硬件故障下独立使能并运行测试单个手指！");
        }
        else
        {
            AddLog("INFO", "调试模式", "【故障码屏蔽调试已关闭】恢复整机严格安全故障切断保护。");
        }
    }

    private void ClearFault()
    {
        _worker.PostSysCtrl(ProtocolConstants.SysCtrlClearFault);
        // 延迟 80ms 再查询 0x13 多故障列表，确保主控任务已完成 FaultError_ManualReset，避免旧列表刷回 UI
        _ = Task.Delay(80).ContinueWith(_ => _worker.PostFaultListQuery());
        _clearedNonFatalFaultCodes.Clear();
        _clearedNonFatalFaultKeys.Clear();
        ActiveFaults.Clear();
        HasFault = false;
        ErrCodeHex = "0x0000";
        FaultDetail = "正常无故障";
        UpdateFaultCounters();
        AddLog("CMD", "控制指令", "下发【全量系统故障复位 (Clear Fault)】命令 (SysState=0x02)，已同步刷新故障显示");
    }

    [RelayCommand]
    private void ClearAllNonFatalFaults()
    {
        _worker.PostClearNonFatalFault();
        int clearedCount = 0;
        foreach (var item in ActiveFaults)
        {
            if (item.IsClearable && !item.IsFatal)
            {
                item.IsCleared = true;
                item.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
                item.StatusColor = "#D97706";
                _clearedNonFatalFaultCodes.Add(item.Code);
                clearedCount++;
            }
        }

        UpdateFaultCounters();
        AddLog("CMD", "安全保护", $"已向主控下发【清除非严重故障 (SYS_CTRL_CLEAR_NON_FATAL 0x04)】命令，处理了 {clearedCount} 项非严重故障。电机旋转控制通道已恢复放行，故障代码已保留供排查与显示。");
        ParamStatusText = "非严重故障已解除，电机通道恢复转动，故障码保留显示";
    }

    [RelayCommand]
    private void ClearSingleFault(FaultItemModel? item)
    {
        if (item == null) return;
        if (item.IsFatal)
        {
            // 针对致命级故障执行全量系统复位重新自检放行
            _worker.PostSysCtrl(ProtocolConstants.SysCtrlClearFault);
            _ = Task.Delay(80).ContinueWith(_ => _worker.PostFaultListQuery());
            item.IsCleared = true;
            item.StatusText = "🟡 已下发系统复位重测指令";
            item.StatusColor = "#D97706";
            UpdateFaultCounters();
            AddLog("CMD", "安全保护", $"已针对致命级故障 [{item.CodeHex}] {item.Name} 执行系统故障复位 (Clear Fault)，重新触发硬件自检与放行");
            return;
        }

        _worker.PostClearNonFatalFault();
        item.IsCleared = true;
        item.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
        item.StatusColor = "#D97706";
        _clearedNonFatalFaultCodes.Add(item.Code);
        _clearedNonFatalFaultKeys.Add((item.Code, item.JointId));
        UpdateFaultCounters();
        AddLog("CMD", "安全保护", $"已针对部件 [{item.TargetJoint}] 的故障 [{item.CodeHex}] {item.Name} 执行单项放行，手部转动恢复正常");
    }

    [RelayCommand]
    private void ApplySafetySettings()
    {
        _worker.PostParamWrite(ProtocolConstants.ParamIdCommTimeoutLimit, CommTimeoutLimitMs);
        _worker.PostParamWrite(ProtocolConstants.ParamIdTimeoutPolicy, SelectedTimeoutPolicy);
        _worker.PostParamWrite(ProtocolConstants.ParamIdStrainFaultPolicy, SelectedStrainFaultPolicy);
        ParamStatusText = $"已应用安全配置: 超时 {CommTimeoutLimitMs}ms, 超时策略: {(SelectedTimeoutPolicy == 1 ? "保持当前抓取姿态就地锁止" : "电机失能释放")}, 力传感策略: {(SelectedStrainFaultPolicy == 1 ? "保持当前顺应力控" : "停止力控退回位置模式")}";
        AddLog("CMD", "安全策略", ParamStatusText);
    }

    [RelayCommand]
    private void RefreshFaultList()
    {
        _worker.PostFaultListQuery();
        if (LatestFeedback != null && (LatestFeedback.ErrCode & ProtocolConstants.FaultMask) == 0 && LatestFeedback.SysStateRaw != 0xFF)
        {
            ActiveFaults.Clear();
            _clearedNonFatalFaultCodes.Clear();
            _clearedNonFatalFaultKeys.Clear();
            HasFault = false;
            ErrCodeHex = "0x0000";
            FaultDetail = "正常无故障";
            UpdateFaultCounters();
        }
        AddLog("CMD", "故障诊断", "已向主控发送多故障并发列表查询指令 (CMD_FAULT_LIST_REPORT = 0x13) 并刷新故障状态");
    }

    [RelayCommand]
    private void ClearFaultHistory()
    {
        FaultHistory.Clear();
        AddLog("INFO", "故障日志", "已清空故障历史记录流水列表");
    }

    [RelayCommand]
    private void NavigateToFaults()
    {
        SelectedTabIndex = 5;
    }

    private void OnMultiFaultReportReceived(MultiFaultReportFeedback report)
    {
        Application.Current?.Dispatcher?.InvokeAsync(() =>
        {
            UpdateMultiFaultList(report);
        });
    }

    private void UpdateMultiFaultList(MultiFaultReportFeedback report)
    {
        IsCoolingDerateActive = report.DerateActive;
        DerateStatusText = report.DerateActive ? "⚠️ 散热部件异常，电机最大输出力矩降额 50% 保护中" : "正常输出 (未限矩)";
        CoolingStatusText = "散热系统正常 (未接水冷部件)";

        var currentKeys = new HashSet<(ushort Code, byte JointId)>();
        foreach (var f in report.Faults)
        {
            if (f.Code == 0) continue;
            // 物理机型无水冷部件，屏蔽水冷故障
            if (f.Code == ProtocolConstants.ErrCoolingSysFault || f.Code == ProtocolConstants.ErrFanNoSpeed) continue;
            currentKeys.Add((f.Code, f.JointId));

            var existing = ActiveFaults.FirstOrDefault(x => x.Code == f.Code && x.JointId == f.JointId);
            bool isKeyCleared = _clearedNonFatalFaultKeys.Contains((f.Code, f.JointId)) || _clearedNonFatalFaultCodes.Contains(f.Code);
            if (existing != null)
            {
                if (IsFaultMaskEnabled)
                {
                    existing.IsCleared = true;
                    existing.StatusText = "🟡 已屏蔽放行 (调试测试中)";
                    existing.StatusColor = "#D97706";
                }
                else if (isKeyCleared && !existing.IsFatal)
                {
                    existing.IsCleared = true;
                    existing.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
                    existing.StatusColor = "#D97706";
                }
                else
                {
                    existing.IsCleared = false;
                    existing.StatusText = existing.IsFatal ? "🔴 严重致命锁止" : "🟠 激活限制中";
                    existing.StatusColor = existing.IsFatal ? "#DC2626" : "#EA580C";
                }
            }
            else
            {
                var item = CreateFaultItem(f.Code, f.FaultLevel, f.JointId, f.Timestamp);
                if (IsFaultMaskEnabled)
                {
                    item.IsCleared = true;
                    item.StatusText = "🟡 已屏蔽放行 (调试测试中)";
                    item.StatusColor = "#D97706";
                }
                else if (isKeyCleared && !item.IsFatal)
                {
                    item.IsCleared = true;
                    item.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
                    item.StatusColor = "#D97706";
                }
                ActiveFaults.Add(item);

                // 历史记录仅保留最新 200 条
                FaultHistory.Insert(0, CreateFaultItem(f.Code, f.FaultLevel, f.JointId, f.Timestamp));
                if (FaultHistory.Count > 200) FaultHistory.RemoveAt(FaultHistory.Count - 1);
            }
        }

        // 移除下位机已恢复不再上报的故障 (基于 Code 与 JointId 联合判定，杜绝同码跨关节误删)
        for (int i = ActiveFaults.Count - 1; i >= 0; i--)
        {
            if (!currentKeys.Contains((ActiveFaults[i].Code, ActiveFaults[i].JointId)))
            {
                ActiveFaults.RemoveAt(i);
            }
        }

        UpdateFaultCounters();
    }

    private FaultItemModel CreateFaultItem(ushort code, byte level, byte jointId, uint timestamp)
    {
        int jointNum = jointId;
        int strainCh = 0;
        string targetPart = jointId > 0 ? $"关节 J{jointId}" : "整机/主控";

        // 方案 B: 独立传感器通道 ID 解码 (11=J1-S1, 12=J1-S2, 21=J2-S1, 22=J2-S2, 31=J3-S1, 32=J3-S2)
        string fingerName = "";
        if (jointId >= 11 && jointId <= 32)
        {
            jointNum = jointId / 10;
            strainCh = jointId % 10;
            fingerName = jointNum == 1 ? "拇指" : (jointNum == 2 ? "食指" : "中指");
            targetPart = $"{fingerName} J{jointNum}-S{strainCh} (" + (strainCh == 1 ? "指中" : "指尖") + ")";
        }
        else if (jointId >= 1 && jointId <= 5)
        {
            fingerName = jointId switch { 1 => "拇指", 2 => "食指", 3 => "中指", 4 => "侧摆1", 5 => "侧摆2", _ => "" };
            targetPart = $"{fingerName} J{jointId}";
        }

        var item = new FaultItemModel
        {
            Code = code,
            CodeHex = $"0x{code:X4}",
            JointId = jointId,
            TargetJoint = targetPart,
            TriggerTime = DateTime.Now
        };

        switch (code)
        {
            case ProtocolConstants.FaultHallOpenCircuit:
            case ProtocolConstants.ErrHallDisconnect:
                item.RequirementId = "FRSAF004";
                item.Name = $"J{jointNum} 霍尔传感器断线/采样跳变异常";
                item.Category = "传感器故障";
                item.Level = "严重致命 (P0)";
                item.LevelBadgeBg = "#FEE2E2";
                item.LevelBadgeFg = "#DC2626";
                item.IsFatal = true;
                item.IsClearable = true;
                item.ActionTaken = $"已切断 J{jointNum} 驱动输出，其余健康关节正常运转";
                item.Description = "实时监测霍尔编码器信号，出现信号丢失、数据跳变异常立即保护";
                break;

            case ProtocolConstants.FaultHallZeroOffset:
                item.RequirementId = "FRSAF004";
                item.Name = $"J{jointNum} 霍尔零点偏移超限";
                item.Category = "传感器告警";
                item.Level = "非严重告警 (P1)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "记录零位偏移告警，允许继续运转";
                item.Description = "霍尔机械零位与标定值存在偏差，建议适时校准";
                break;

            case ProtocolConstants.FaultStrainOpenShort:
                item.RequirementId = "FRSAF005";
                item.Category = "力传感故障";
                item.Level = "非严重故障 (P1)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = SelectedStrainFaultPolicy == 1 ? "保持当前顺应力控继续运行" : "已退出顺应力控模式，退回位置控制";
                if (strainCh == 1)
                {
                    item.Name = $"J{jointNum} 指中(S1) 应变片断线/短路";
                    item.Description = $"关节 J{jointNum} 指中(S1) 采集通道断线或开路，指尖(S2)可独立运行，支持单独放行";
                }
                else if (strainCh == 2)
                {
                    item.Name = $"J{jointNum} 指尖(S2) 应变片断线/短路";
                    item.Description = $"关节 J{jointNum} 指尖(S2) 采集通道断线或开路，指中(S1)可独立运行，支持单独放行";
                }
                else
                {
                    item.Name = $"J{jointNum} 应变片力传感器断线/短路";
                    item.Description = "监测应变片采集通道状态，出现断线或短路异常，可配置退出力控";
                }
                break;

            case ProtocolConstants.FaultStrainZeroDrift:
            case ProtocolConstants.ErrStrainSaturate:
                item.RequirementId = "FRSAF005";
                item.Category = "力传感警告";
                item.Level = "非严重告警 (P2)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "力控数据饱和滤波限制，可清除非严重限制恢复转动";
                if (strainCh == 1)
                {
                    item.Name = $"J{jointNum} 指中(S1) 应变片采集饱和/零点漂移";
                    item.Description = $"关节 J{jointNum} 指中(S1) 采集溢出或零位漂移，支持单独放行";
                }
                else if (strainCh == 2)
                {
                    item.Name = $"J{jointNum} 指尖(S2) 应变片采集饱和/零点漂移";
                    item.Description = $"关节 J{jointNum} 指尖(S2) 采集溢出或零位漂移，支持单独放行";
                }
                else
                {
                    item.Name = $"J{jointNum} 应变片采集饱和/零点漂移";
                    item.Description = "监测采样溢出或零位漂移，识别力传感异常";
                }
                break;

            case ProtocolConstants.ErrForceLimitLatch:
                item.RequirementId = "FR-FC-006";
                item.Name = $"J{jointNum} 应变片力控超限锁存";
                item.Category = "力控保护";
                item.Level = "保护锁存 (P2)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "已锁存当前接触角度防止过压，撤回目标/切位置模式/开启故障屏蔽可解除";
                item.Description = $"关节 J{jointNum} 应变片实测力达到或超过最大夹持力上限，已触发位置锁存保护";
                break;

            case ProtocolConstants.ErrFanNoSpeed:
                item.RequirementId = "FRSAF006";
                item.Name = "散热风扇异常 (无转速反馈/堵转)";
                item.Category = "散热系统故障";
                item.Level = "保护降额 (P1)";
                item.LevelBadgeBg = "#E0F2FE";
                item.LevelBadgeFg = "#0284C7";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "限制电机最大输出力矩(降额50%)，防止过热";
                item.Description = "检测风扇工作状态，风扇故障时限制电机最大输出力矩";
                break;

            case ProtocolConstants.ErrCoolingSysFault:
                item.RequirementId = "FRSAF006";
                item.Name = "水冷回路异常 / 散热系统超温";
                item.Category = "散热系统故障";
                item.Level = "保护降额 (P1)";
                item.LevelBadgeBg = "#E0F2FE";
                item.LevelBadgeFg = "#0284C7";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "限制电机最大输出力矩(降额50%)，支持非严重清除";
                item.Description = "识别水冷回路异常与温升过快，限制电机输出力矩";
                break;

            case ProtocolConstants.FaultCanCommTimeout:
            case ProtocolConstants.ErrCmdTimeout:
            case ProtocolConstants.ErrUsbTimeout:
                item.RequirementId = "FRSAF007";
                item.Name = "上位机通信链路超时离线保护";
                item.Category = "通信异常保护";
                item.Level = "安全策略保护";
                item.LevelBadgeBg = "#F3E8FF";
                item.LevelBadgeFg = "#7E22CE";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = SelectedTimeoutPolicy == 1 ? "触发安全策略：就地锁定当前抓取姿态" : "触发安全策略：电机失能释放";
                item.Description = "通信超时触发安全策略，支持配置保持当前姿态或电机失能释放";
                break;

            case ProtocolConstants.FaultMotorStallOverload:
            case ProtocolConstants.ErrMotorOverCurrent:
                item.RequirementId = "FRSAF008";
                item.Name = $"J{jointId} 电机堵转过载 / 相电流过流";
                item.Category = "执行机构保护";
                item.Level = "严重致命 (P0)";
                item.LevelBadgeBg = "#FEE2E2";
                item.LevelBadgeFg = "#DC2626";
                item.IsFatal = true;
                item.IsClearable = true;
                item.ActionTaken = $"已切断 J{jointId} 输出保护，故障源恢复后自动放行或点击复位重检";
                item.Description = "检测到堵转/过流瞬时停机保护，解除受阻恢复后自动放行或支持手动复位重检";
                break;

            case ProtocolConstants.FaultMotorTempCutoff:
            case ProtocolConstants.ErrMotorTempOver:
                item.RequirementId = "FRSAF008";
                item.Name = "电机驱动超温保护 (>120℃)";
                item.Category = "热过载保护";
                item.Level = "严重致命 (P0)";
                item.LevelBadgeBg = "#FEE2E2";
                item.LevelBadgeFg = "#DC2626";
                item.IsFatal = true;
                item.IsClearable = false;
                item.ActionTaken = "超温切断驱动输出，进入保护锁死";
                item.Description = "发生过热故障，停机保护防止元件烧毁";
                break;

            default:
                item.RequirementId = "FRSAF008";
                item.Name = $"系统复合故障码 0x{code:X4}";
                item.Category = "系统异常";
                item.Level = level == 0 ? "严重致命 (P0)" : "一般告警 (P1)";
                item.LevelBadgeBg = level == 0 ? "#FEE2E2" : "#FEF3C7";
                item.LevelBadgeFg = level == 0 ? "#DC2626" : "#B45309";
                item.IsFatal = (level == 0);
                item.IsClearable = (level != 0);
                item.ActionTaken = level == 0 ? "执行停机保护" : "上报故障码，允许清除恢复";
                item.Description = "底层主控上报的硬件故障或状态异常";
                break;
        }

        return item;
    }

    private void SyncTelemetryFaults(HandStatusFeedback fb)
    {
        // 0. 核心防闪烁拦截：若开启了故障码屏蔽调试模式，或当前激活列表已有 0x13 权威多故障报告维护，
        // 严禁被每 25ms 遥测单包清空，杜绝 Clear() 与 Add() 高频交替导致的 DataGrid 剧烈闪烁！
        if (IsFaultMaskEnabled || ActiveFaults.Count > 0)
        {
            return;
        }

        // 1. 仅当完全没有 0x13 报告介入、仅依赖遥测单包兜底时，才执行常规遥测同步
        if ((fb.ErrCode & ProtocolConstants.FaultMask) == 0 && fb.SysStateRaw != 0xFF)
        {
            return;
        }

        // 2. 仅在底层尚未回传 0x13 多故障列表且遥测字明确报出特定故障时，做单包基础兜底
        if (fb.IsStrainSensorFault && !ActiveFaults.Any(x => x.RequirementId == "FRSAF005"))
        {
            var item = CreateFaultItem(ProtocolConstants.FaultStrainOpenShort, 1, 1, (uint)Environment.TickCount);
            if (_clearedNonFatalFaultCodes.Contains(item.Code))
            {
                item.IsCleared = true;
                item.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
                item.StatusColor = "#D97706";
            }
            ActiveFaults.Add(item);
            UpdateFaultCounters();
        }
    }

    private void UpdateFaultCounters()
    {
        ActiveFaultCount = ActiveFaults.Count;
        FatalFaultCount = ActiveFaults.Count(x => x.IsFatal);
        WarningFaultCount = ActiveFaults.Count(x => !x.IsFatal && !x.IsCleared);

        if (ActiveFaultCount == 0)
        {
            FaultOverviewSummary = "系统运行正常，无活跃故障";
            if (LatestFeedback == null || (LatestFeedback.ErrCode & ProtocolConstants.FaultMask) == 0)
            {
                HasFault = false;
                ErrCodeHex = "0x0000";
                FaultDetail = "正常无故障";
            }
        }
        else if (FatalFaultCount > 0)
        {
            FaultOverviewSummary = $"检测到 {FatalFaultCount} 项严重致命故障，系统已执行安全停机！请排查物理故障后全量复位。";
        }
        else if (WarningFaultCount > 0)
        {
            FaultOverviewSummary = $"检测到 {WarningFaultCount} 项非严重故障，可点击【清除非严重故障】恢复手部转动。";
        }
        else
        {
            FaultOverviewSummary = $"存在 {ActiveFaultCount} 项非严重故障 (手部转动已放行恢复，保留错误码观测记录)。";
        }
    }

    [RelayCommand]

    private void EmergencyStop()

    {

        StopAutoBend();

        StopSequence();

        Interlocked.Exchange(ref _isSyncingTargets, 1);

        try

        {

            lock (_plannerLock)

            {

                for (int i = 0; i < Joints.Count; i++)

                {

                    var j = Joints[i];

                    j.TargetAngleDeg = j.CurrentAngleDeg;

                    j.InterpolatedAngleDeg = j.CurrentAngleDeg;

                    j.CurrentVelocityDegS = 0.0;

                    if (i < _lastCoordinatedTargets.Length)

                    {

                        _lastCoordinatedTargets[i] = j.CurrentAngleDeg;

                    }

                }

                _isCoordinatedPlannerInit = false;

            }

        }

        finally

        {

            Interlocked.Exchange(ref _isSyncingTargets, 0);

        }

        SyncTargetsToWorker();



        byte mode = (byte)(SelectedStopMode == 1 ? ProtocolConstants.StopModeFast : ProtocolConstants.StopModeSmooth);

        _worker.EmergencyStop(mode);
        ResetInteractiveStateExternal("触发急停");

        string modeDesc = (mode == ProtocolConstants.StopModeFast) ? "快速停机" : "减速平稳停机";

        AddLog("ERROR", "系统急停", $"🚨 触发急停 (E-STOP)！已下发【{modeDesc}】控制指令，所有关节立即停止并进入锁死保持！");

    }



    [RelayCommand]

    private void ZeroCalibAll()

    {

        for (int i = 0; i < 5 && i < Joints.Count; i++)
        {
            _magUnwrapInited[i] = false;
            _unwrappedMagCounts[i] = 0;
            _calibMagRawOffsets[i] = 0;
            _isMagZeroCalibrated[i] = true;
            Joints[i].TargetAngleDeg = 0;
            Joints[i].InterpolatedAngleDeg = 0;
            Joints[i].CurrentAngleDeg = 0;
            Joints[i].MagEncoderAngleDeg = 0;
        }

        _worker.PostZeroCalib(0);

        AddLog("CMD", "标定指令", "下发【全手广播绝对零位标定 (0x00)】命令");

    }



    [RelayCommand]

    private void ZeroCalibJoint(int index)

    {

        byte nodeId = (byte)(index + 1);

        if (index >= 0 && index < Joints.Count)
        {
            _magUnwrapInited[index] = false;
            _unwrappedMagCounts[index] = 0;
            _calibMagRawOffsets[index] = 0;
            _isMagZeroCalibrated[index] = true;
            Joints[index].TargetAngleDeg = 0;
            Joints[index].InterpolatedAngleDeg = 0;
            Joints[index].CurrentAngleDeg = 0;
            Joints[index].MagEncoderAngleDeg = 0;
        }

        _worker.PostZeroCalib(nodeId);

        AddLog("CMD", "标定指令", $"下发【关节 J{nodeId} 独立绝对零位标定】命令");

    }



    [RelayCommand]

    private void ResetAllTargetsToZero()

    {

        if (!IsConnected)

        {

            MessageBox.Show(Application.Current?.MainWindow, "未找到有效设备！\r\n当前灵巧手尚未与上位机建立有效连接，请先连接设备。", "操作提示", MessageBoxButton.OK, MessageBoxImage.Warning);

            return;

        }



        if (SysStateRaw == 0xFF)

        {

            string detail = string.IsNullOrWhiteSpace(FaultDetail) || FaultDetail == "正常无故障" || FaultDetail == "无故障"

                ? "系统故障保护锁死" 

                : FaultDetail;

            MessageBox.Show(Application.Current?.MainWindow, $"请先清除故障并使能电机！\r\n当前灵巧手处于故障保护状态（{detail}，错误码：{ErrCodeHex}）。", "操作提示", MessageBoxButton.OK, MessageBoxImage.Warning);

            return;

        }



        bool hasDisabledJoint = false;

        foreach (var j in Joints)

        {

            if (!j.IsJointEnabled)

            {

                hasDisabledJoint = true;

                break;

            }

        }



        if (hasDisabledJoint || SysStateRaw == 0x00)

        {

            MessageBox.Show(Application.Current?.MainWindow, "请先使能电机！\r\n当前存在处于失能/泄力状态的关节，请先使能后再复位目标。", "操作提示", MessageBoxButton.OK, MessageBoxImage.Warning);

            return;

        }



        StopAutoBend();

        StopSequence();

        foreach (var joint in Joints)

        {

            joint.TargetAngleDeg = 0;

        }

        SyncTargetsToWorker();

        SaveLastPoseToFile();

        AddLog("CMD", "目标复位", "操作: 所有 5 关节目标角度归零 (0°)");

    }



    [RelayCommand]

    private void ToggleWaveformPause()

    {

        IsWaveformPaused = !IsWaveformPaused;

        LogStatusText = IsWaveformPaused ? "示波器波形采样已冻结/暂停" : "示波器波形采样已恢复实时刷新";

    }



    // =========================================================================

    // 自动化往复弯曲测试 (移植 auto_bend.py)

    // =========================================================================

    [RelayCommand]

    private void StartAutoBend()

    {

        if (IsAutoBending) return;

        IsAutoBending = true;

        _autoBendCts = new CancellationTokenSource();

        var token = _autoBendCts.Token;



        LogStatusText = $"启动自动化往复测试: 模式={AutoBendMode}, 幅值=±{AutoBendAmplitude}°, 周期={AutoBendPeriodSec}s";



        Task.Run(async () =>

        {

            var sw = System.Diagnostics.Stopwatch.StartNew();

            double lastSentAngle = -9999.0;



            while (!token.IsCancellationRequested)

            {

                double t = sw.Elapsed.TotalSeconds;

                double period = Math.Max(0.5, AutoBendPeriodSec);

                double angle = 0;



                if (AutoBendMode.Contains("Sine"))

                {

                    // 正弦平滑往复：在极限角度平滑减速，保护机械指节

                    angle = AutoBendAmplitude * Math.Sin(2 * Math.PI * t / period);

                }

                else if (AutoBendMode.Contains("Triangle"))

                {

                    // 匀速三角波

                    double cycleT = (t % period) / period;

                    angle = (cycleT < 0.5) 

                        ? -AutoBendAmplitude + 4 * AutoBendAmplitude * cycleT 

                        : AutoBendAmplitude - 4 * AutoBendAmplitude * (cycleT - 0.5);

                }

                else

                {

                    // 硬件S型端点往复 (利用 TMC6460 内部 8 点硬件加减速轨迹发生器，端点间丝滑自适应运行，绝无微抖卡顿)

                    double halfPeriod = period / 2.0;

                    angle = ((t % period) < halfPeriod) ? AutoBendAmplitude : -AutoBendAmplitude;

                }



                // 仅当目标角度发生有效变动时才下发通信 (端点往复模式下每个半周期仅单次写入目标，完全依托硬件 Ramper 平滑规划)

                double roundedAngle = Math.Round(angle, 1);

                if (Math.Abs(roundedAngle - lastSentAngle) >= 0.05)

                {

                    lastSentAngle = roundedAngle;



                    _ = Application.Current?.Dispatcher?.InvokeAsync(() =>

                    {

                        for (int i = 0; i < 3; i++) // J1~J3 弯曲

                        {

                            if (AutoBendFingerTarget == 0 || AutoBendFingerTarget == (i + 1))

                            {

                                Joints[i].TargetAngleDeg = roundedAngle;

                            }

                        }

                    });



                    SyncTargetsToWorker();

                }



                await Task.Delay(25, token).ConfigureAwait(false); // 40Hz 控制更新节拍

            }



            // 平滑回零保护

            _ = Application.Current?.Dispatcher?.InvokeAsync(() =>

            {

                foreach (var joint in Joints) joint.TargetAngleDeg = 0;

            });

            SyncTargetsToWorker();

        }, token);

    }



    [RelayCommand]

    private void StopAutoBend()

    {

        if (!IsAutoBending) return;

        _autoBendCts?.Cancel();

        IsAutoBending = false;

        LogStatusText = "自动化往复测试已停止，关节目标平滑归零";

    }



    // =========================================================================

    // 动作序列编排与执行 (参考因时灵巧手动作序列)

    // =========================================================================

    [RelayCommand]

    private void RunSequence()

    {

        if (IsRunningSequence) return;

        IsRunningSequence = true;

        _sequenceCts = new CancellationTokenSource();

        var token = _sequenceCts.Token;



        LogStatusText = "开始执行动作序列...";



        Task.Run(async () =>

        {

            while (!token.IsCancellationRequested)

            {

                for (int s = 0; s < SequenceSteps.Count; s++)

                {

                    if (token.IsCancellationRequested) break;

                    var step = SequenceSteps[s];



                    if (Application.Current?.Dispatcher != null)
                    {
                        await Application.Current.Dispatcher.InvokeAsync(() =>
                        {
                            CurrentSequenceStepIndex = step.StepIndex;
                            _currentStepSpeedFactor = Math.Clamp(step.Speed / 100.0, 0.1, 2.0);
                            Joints[0].TargetAngleDeg = step.AngleJ1;
                            Joints[1].TargetAngleDeg = step.AngleJ2;
                            Joints[2].TargetAngleDeg = step.AngleJ3;
                            Joints[3].TargetAngleDeg = step.AngleJ4;
                            Joints[4].TargetAngleDeg = step.AngleJ5;
                            Joints[0].MidTargetAngleDeg = step.MidJ1;
                            Joints[1].MidTargetAngleDeg = step.MidJ2;
                            Joints[2].MidTargetAngleDeg = step.MidJ3;
                        });
                    }



                    if (!IsInterpolationEnabled)

                    {

                        SyncTargetsToWorker();

                    }

                    if (IsInterpolationEnabled)

                    {

                        // 协同插补模式：等待多关节严格同步运行到达目标姿态 (超时 10 秒防护)

                        var waitWatch = Stopwatch.StartNew();

                        while (!_coordinatedPlanner.IsCompleted && !token.IsCancellationRequested)

                        {

                            await Task.Delay(20, token).ConfigureAwait(false);

                            if (waitWatch.Elapsed.TotalSeconds > 10.0) break;

                        }

                    }



                    // 【上位机物理到位闭环判定】：等待所有使能关节物理实际到达目标角度 (带有超时 8 秒安全防护)

                    var reachWatch = Stopwatch.StartNew();

                    while (!token.IsCancellationRequested)

                    {

                        bool allReached = true;

                        for (int i = 0; i < Joints.Count; i++)

                        {

                            if (Joints[i].IsJointEnabled && !Joints[i].IsReached)

                            {

                                allReached = false;

                                break;

                            }

                        }

                        if (allReached)

                        {

                            break;

                        }

                        if (reachWatch.Elapsed.TotalSeconds > 8.0)

                        {

                            var unreachedList = new List<string>();
                            for (int uj = 0; uj < Joints.Count; uj++)
                            {
                                if (Joints[uj].IsJointEnabled && !Joints[uj].IsReached)
                                {
                                    double errVal = Joints[uj].TrackingErrorDeg;
                                    unreachedList.Add($"{Joints[uj].Name}(目标:{Joints[uj].TargetAngleDeg:F1}° 实测:{Joints[uj].CurrentAngleDeg:F1}° 误差:{errVal:F1}°>±{Joints[uj].InPositionToleranceDeg:F1}°)");
                                }
                            }
                            string unreachedMsg = unreachedList.Count > 0 ? string.Join(", ", unreachedList) : "未知关节";
                            AddLog("WARN", "动作序列", $"第 {step.StepIndex} 步动作超时！未到位关节: {unreachedMsg}，自动继续后续步骤");

                            break;

                        }

                        await Task.Delay(25, token).ConfigureAwait(false);

                    }



                    // 到位后执行该步指定的停留/保压延时

                    if (step.DelayMs > 0 && !token.IsCancellationRequested)

                    {

                        await Task.Delay(step.DelayMs, token).ConfigureAwait(false);

                    }

                }

            }

        }, token);

    }



    [RelayCommand]

    private void StopSequence()

    {

        if (!IsRunningSequence) return;

        _sequenceCts?.Cancel();

        IsRunningSequence = false;

        _currentStepSpeedFactor = 1.0;

        foreach (var j in Joints)

        {

            j.TargetAngleDeg = j.CurrentAngleDeg;

            j.InterpolatedAngleDeg = j.CurrentAngleDeg;

            j.CurrentVelocityDegS = 0.0;

        }

        SyncTargetsToWorker();

        LogStatusText = "动作序列已终止";

    }



    [ObservableProperty]

    private string _lastProjectPath = string.Empty;



    [RelayCommand]

    private void SaveSequence()

    {

        try

        {

            var dlg = new SaveFileDialog

            {

                Title = "保存灵巧手离线动作序列工程",

                Filter = "动作序列工程 (*.json)|*.json|所有文件 (*.*)|*.*",

                DefaultExt = ".json",

                FileName = $"hand_sequence_{DateTime.Now:yyyyMMdd_HHmmss}.json",

                InitialDirectory = !string.IsNullOrEmpty(LastProjectPath) && Directory.Exists(Path.GetDirectoryName(LastProjectPath))

                    ? Path.GetDirectoryName(LastProjectPath)

                    : AppDomain.CurrentDomain.BaseDirectory

            };



            if (dlg.ShowDialog() == true)

            {

                string json = JsonSerializer.Serialize(SequenceSteps, new JsonSerializerOptions { WriteIndented = true });

                File.WriteAllText(dlg.FileName, json, Encoding.UTF8);

                LastProjectPath = dlg.FileName;

                LogStatusText = $"动作序列已成功保存至工程文件: {dlg.FileName}";

            }

        }

        catch (Exception ex)

        {

            LogStatusText = $"保存动作序列工程失败: {ex.Message}";

        }

    }



    [RelayCommand]

    private void LoadSequence()

    {

        try

        {

            var dlg = new OpenFileDialog

            {

                Title = "打开灵巧手离线动作序列工程文件",

                Filter = "动作序列工程 (*.json)|*.json|所有文件 (*.*)|*.*",

                DefaultExt = ".json",

                InitialDirectory = !string.IsNullOrEmpty(LastProjectPath) && Directory.Exists(Path.GetDirectoryName(LastProjectPath))

                    ? Path.GetDirectoryName(LastProjectPath)

                    : AppDomain.CurrentDomain.BaseDirectory

            };



            if (dlg.ShowDialog() == true)

            {

                string json = File.ReadAllText(dlg.FileName, Encoding.UTF8);

                var steps = JsonSerializer.Deserialize<ObservableCollection<ActionStep>>(json);

                if (steps != null && steps.Count > 0)

                {

                    SequenceSteps.Clear();

                    foreach (var st in steps) SequenceSteps.Add(st);

                    LastProjectPath = dlg.FileName;

                    LogStatusText = $"已成功从工程文件恢复 {steps.Count} 步动作序列: {dlg.FileName}";

                }

                else

                {

                    LogStatusText = "工程文件解析为空或格式不匹配";

                }

            }

        }

        catch (Exception ex)

        {

            LogStatusText = $"载入动作序列失败: {ex.Message}";

        }

    }



    [RelayCommand]

    // =========================================================================
    // 全局按键互动巡回控制（单击: one_by_one_test / 双击: test_all）
    // =========================================================================

    private void ResetInteractiveStateExternal(string reason)
    {
        try { _interactiveCts?.Cancel(); } catch { }
        _interactiveState = InteractiveKeyState.Idle;
        InteractiveStatusText = "待机 (1次:逐指 / 2次:全指)";
        AddLog("INFO", "按键互动", $"互动状态已复位为待机 ({reason})");
    }

    public void HandleInteractiveSinglePress()
    {
        if (!IsKeyInteractiveEnabled) return;
        HandleInteractivePressCore(isDoublePress: false);
    }

    public void HandleInteractiveDoublePress()
    {
        if (!IsKeyInteractiveEnabled) return;
        HandleInteractivePressCore(isDoublePress: true);
    }

    private void HandleInteractivePressCore(bool isDoublePress)
    {
        string pressDesc = isDoublePress ? "双击" : "单击";

        if (_interactiveState == InteractiveKeyState.Transitioning)
        {
            AddLog("INFO", "按键互动", $"检测到[{SelectedInteractiveKey}]{pressDesc}，当前正在回零/切换过渡中，已防重入忽略");
            return;
        }

        if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))
        {
            try { SystemSounds.Hand.Play(); } catch { }
            AddLog("WARN", "按键互动", $"检测到[{SelectedInteractiveKey}]{pressDesc}，但灵巧手未连接或处于故障保护态，忽略执行");
            LogStatusText = "按键互动未响应：设备未连接或处于故障态";
            return;
        }

        // 若外部手动停止了序列但未失能，先修正同步状态
        if ((_interactiveState == InteractiveKeyState.RunningOneByOne || _interactiveState == InteractiveKeyState.RunningTestAll)
            && !IsRunningSequence)
        {
            _interactiveState = InteractiveKeyState.Idle;
        }

        switch (_interactiveState)
        {
            case InteractiveKeyState.Idle:
                if (!isDoublePress)
                {
                    _ = StartInteractiveSequenceAsync(OneByOneSequenceFileName, InteractiveKeyState.RunningOneByOne);
                }
                else
                {
                    _ = StartInteractiveSequenceAsync(TestAllSequenceFileName, InteractiveKeyState.RunningTestAll);
                }
                break;

            case InteractiveKeyState.RunningOneByOne:
                if (!isDoublePress)
                {
                    _ = StopAndReleaseInteractiveAsync();
                }
                else
                {
                    _ = SwitchInteractiveSequenceAsync(TestAllSequenceFileName, InteractiveKeyState.RunningTestAll);
                }
                break;

            case InteractiveKeyState.RunningTestAll:
                if (isDoublePress)
                {
                    _ = StopAndReleaseInteractiveAsync();
                }
                else
                {
                    _ = SwitchInteractiveSequenceAsync(OneByOneSequenceFileName, InteractiveKeyState.RunningOneByOne);
                }
                break;
        }
    }

    private static string? ResolveSequenceFilePath(string fileName)
    {
        string baseDir = AppDomain.CurrentDomain.BaseDirectory;
        string direct = Path.Combine(baseDir, fileName);
        if (File.Exists(direct)) return direct;

        string subPublish = Path.Combine(baseDir, "publish", fileName);
        if (File.Exists(subPublish)) return subPublish;

        DirectoryInfo? dir = new DirectoryInfo(baseDir);
        for (int depth = 0; depth < 4 && dir?.Parent != null; depth++)
        {
            dir = dir.Parent;
            string parentPublish = Path.Combine(dir.FullName, "publish", fileName);
            if (File.Exists(parentPublish)) return parentPublish;

            string parentDirect = Path.Combine(dir.FullName, fileName);
            if (File.Exists(parentDirect)) return parentDirect;
        }

        return null;
    }

    private bool LoadSequenceFromFileSilent(string fileName)
    {
        try
        {
            string? path = ResolveSequenceFilePath(fileName);
            if (string.IsNullOrEmpty(path))
            {
                AddLog("ERROR", "按键互动", $"未找到动作序列文件: {fileName}（请确认其位于程序目录或 publish 目录）");
                LogStatusText = $"按键互动失败：未找到 {fileName}";
                return false;
            }

            string json = File.ReadAllText(path, Encoding.UTF8);
            var steps = JsonSerializer.Deserialize<ObservableCollection<ActionStep>>(json);
            if (steps == null || steps.Count == 0)
            {
                AddLog("ERROR", "按键互动", $"动作序列文件为空或格式无效: {path}");
                return false;
            }

            SequenceSteps.Clear();
            foreach (var st in steps) SequenceSteps.Add(st);
            LastProjectPath = path;
            AddLog("INFO", "按键互动", $"已静默载入 {steps.Count} 步动作序列: {path}");
            return true;
        }
        catch (Exception ex)
        {
            AddLog("ERROR", "按键互动", $"静默载入动作序列 [{fileName}] 失败: {ex.Message}");
            return false;
        }
    }

    private async Task ReturnToZeroAsync(CancellationToken token)
    {
        if (Application.Current?.Dispatcher != null)
        {
            await Application.Current.Dispatcher.InvokeAsync(() =>
            {
                StopAutoBend();
                StopSequence();
                _currentStepSpeedFactor = 1.0;
                for (int i = 0; i < Joints.Count; i++)
                {
                    Joints[i].TargetAngleDeg = 0.0;
                    if (i < 3)
                    {
                        Joints[i].MidTargetAngleDeg = 0.0;
                    }
                }
                if (!IsInterpolationEnabled)
                {
                    SyncTargetsToWorker();
                }
            });
        }

        var watch = Stopwatch.StartNew();
        const double maxHomeTimeoutSec = 4.0;

        if (IsInterpolationEnabled)
        {
            while (!_coordinatedPlanner.IsCompleted && !token.IsCancellationRequested && watch.Elapsed.TotalSeconds < maxHomeTimeoutSec)
            {
                await Task.Delay(20, token).ConfigureAwait(false);
            }
        }

        while (!token.IsCancellationRequested && watch.Elapsed.TotalSeconds < maxHomeTimeoutSec)
        {
            bool allReached = true;
            for (int i = 0; i < Joints.Count; i++)
            {
                if (Joints[i].IsJointEnabled && !Joints[i].IsReached)
                {
                    allReached = false;
                    break;
                }
            }
            if (allReached) break;
            await Task.Delay(25, token).ConfigureAwait(false);
        }

        if (watch.Elapsed.TotalSeconds >= maxHomeTimeoutSec)
        {
            AddLog("WARN", "按键互动", "平滑回零等待超过 4s 安全超时，自动继续下一步");
        }
    }

    private CancellationToken ResetInteractiveCts()
    {
        try { _interactiveCts?.Cancel(); } catch { }
        _interactiveCts?.Dispose();
        _interactiveCts = new CancellationTokenSource();
        return _interactiveCts.Token;
    }

    private async Task StartInteractiveSequenceAsync(string fileName, InteractiveKeyState targetState)
    {
        var token = ResetInteractiveCts();
        string taskName = targetState == InteractiveKeyState.RunningOneByOne ? "one_by_one_test" : "test_all";

        _interactiveState = InteractiveKeyState.Transitioning;
        InteractiveStatusText = $"正在启动: {taskName}...";

        try
        {
            if (!LoadSequenceFromFileSilent(fileName))
            {
                try { SystemSounds.Hand.Play(); } catch { }
                _interactiveState = InteractiveKeyState.Idle;
                InteractiveStatusText = $"加载失败: {fileName}";
                return;
            }

            Enable();
            await Task.Delay(150, token);

            if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))
            {
                _interactiveState = InteractiveKeyState.Idle;
                InteractiveStatusText = "待机 (设备状态异常)";
                return;
            }

            RunSequence();
            _interactiveState = targetState;
            InteractiveStatusText = $"巡回中: {taskName}";
            try { SystemSounds.Beep.Play(); } catch { }
            AddLog("CMD", "按键互动", $"按键触发：已使能并启动 [{taskName}] 动作序列巡回");
        }
        catch (OperationCanceledException)
        {
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (1次:逐指 / 2次:全指)";
        }
        catch (Exception ex)
        {
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (启动异常)";
            AddLog("ERROR", "按键互动", $"启动 [{taskName}] 异常: {ex.Message}");
        }
    }

    private async Task StopAndReleaseInteractiveAsync()
    {
        var token = ResetInteractiveCts();
        _interactiveState = InteractiveKeyState.Transitioning;
        InteractiveStatusText = "正在平滑回零并卸力...";
        AddLog("CMD", "按键互动", "按键触发：停止当前动作序列，正在平滑回零并准备卸力...");

        try
        {
            await ReturnToZeroAsync(token);

            if (Application.Current?.Dispatcher != null)
            {
                await Application.Current.Dispatcher.InvokeAsync(() =>
                {
                    Disable();
                    _interactiveState = InteractiveKeyState.Idle;
                    InteractiveStatusText = "待机 (1次:逐指 / 2次:全指)";
                });
            }

            try { SystemSounds.Asterisk.Play(); } catch { }
            AddLog("CMD", "按键互动", "已完成平滑回零并整机卸力，进入待机态");
        }
        catch (OperationCanceledException)
        {
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (1次:逐指 / 2次:全指)";
        }
        catch (Exception ex)
        {
            try { Disable(); } catch { }
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (回零异常已卸力)";
            AddLog("ERROR", "按键互动", $"回零卸力异常: {ex.Message}");
        }
    }

    private async Task SwitchInteractiveSequenceAsync(string targetFileName, InteractiveKeyState targetState)
    {
        var token = ResetInteractiveCts();
        string taskName = targetState == InteractiveKeyState.RunningOneByOne ? "one_by_one_test" : "test_all";

        _interactiveState = InteractiveKeyState.Transitioning;
        InteractiveStatusText = $"回零并切换至: {taskName}...";
        AddLog("CMD", "按键互动", $"按键触发交叉切换：先平滑回零，再切换至 [{taskName}]");

        try
        {
            await ReturnToZeroAsync(token);

            if (Application.Current?.Dispatcher != null)
            {
                bool loaded = false;
                await Application.Current.Dispatcher.InvokeAsync(() =>
                {
                    loaded = LoadSequenceFromFileSilent(targetFileName);
                    if (!loaded)
                    {
                        Disable();
                        _interactiveState = InteractiveKeyState.Idle;
                        InteractiveStatusText = $"切换失败: 缺少 {targetFileName}";
                        return;
                    }

                    if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))
                    {
                        _interactiveState = InteractiveKeyState.Idle;
                        InteractiveStatusText = "待机 (设备状态异常)";
                        return;
                    }

                    RunSequence();
                    _interactiveState = targetState;
                    InteractiveStatusText = $"巡回中: {taskName}";
                });

                if (loaded && _interactiveState == targetState)
                {
                    try { SystemSounds.Beep.Play(); } catch { }
                    AddLog("CMD", "按键互动", $"已完成回零并无缝切换至 [{taskName}] 巡回");
                }
                else
                {
                    try { SystemSounds.Hand.Play(); } catch { }
                }
            }
        }
        catch (OperationCanceledException)
        {
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (1次:逐指 / 2次:全指)";
        }
        catch (Exception ex)
        {
            _interactiveState = InteractiveKeyState.Idle;
            InteractiveStatusText = "待机 (切换异常)";
            AddLog("ERROR", "按键互动", $"切换至 [{taskName}] 异常: {ex.Message}");
        }
    }

    private void OpenProjectFolder()

    {

        try

        {

            string folder = !string.IsNullOrEmpty(LastProjectPath) && File.Exists(LastProjectPath)

                ? Path.GetDirectoryName(LastProjectPath)!

                : AppDomain.CurrentDomain.BaseDirectory;



            if (Directory.Exists(folder))

            {

                Process.Start(new ProcessStartInfo

                {

                    FileName = folder,

                    UseShellExecute = true

                });

                LogStatusText = $"已打开工程目录: {folder}";

            }

        }

        catch (Exception ex)

        {

            LogStatusText = $"打开工程目录失败: {ex.Message}";

        }

    }

    [RelayCommand]
    private void AddSequenceStep()
    {
        int newIndex = SequenceSteps.Count + 1;
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = newIndex,
            AngleJ1 = 0,
            AngleJ2 = 0,
            AngleJ3 = 0,
            AngleJ4 = 0,
            AngleJ5 = 0,
            MidJ1 = 0,
            MidJ2 = 0,
            MidJ3 = 0,
            Speed = 100,
            DelayMs = 1000
        });
        LogStatusText = $"已添加新动作步骤 (第 {newIndex} 步)，当前共 {SequenceSteps.Count} 步";
    }

    [RelayCommand]
    private void RemoveSequenceStep()
    {
        if (SequenceSteps.Count > 1)
        {
            int removedIndex = SequenceSteps.Count;
            SequenceSteps.RemoveAt(SequenceSteps.Count - 1);
            LogStatusText = $"已移除第 {removedIndex} 步，当前共 {SequenceSteps.Count} 步";
        }
        else
        {
            LogStatusText = "动作序列至少需要保留 1 步，无法继续删除";
        }
    }

    [RelayCommand]
    private void ResetTourSequence()
    {
        GenerateTourSequenceSteps();
        LogStatusText = "已重置为 10 步【巡回单手指展示】序列 (各关节依次动作并归零)";
    }

    public void GenerateTourSequenceSteps()
    {
        SequenceSteps.Clear();
        // 5 个关节巡回单指展示：每个关节依次动作与归零，共 10 步 (J4侧摆 -> J1弯曲 -> J5侧摆 -> J2弯曲 -> J3弯曲)
        // 步骤 1 & 2: J4 侧摆手指 4
        SequenceSteps.Add(new ActionStep { StepIndex = 1, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 60.0, AngleJ5 = 0, MidJ1 = 20.0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 1200 });
        SequenceSteps.Add(new ActionStep { StepIndex = 2, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 800 });

        // 步骤 3 & 4: J1 弯曲手指 1
        SequenceSteps.Add(new ActionStep { StepIndex = 3, AngleJ1 = -55.0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 20.0, MidJ3 = 0, Speed = 100, DelayMs = 1200 });
        SequenceSteps.Add(new ActionStep { StepIndex = 4, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 800 });

        // 步骤 5 & 6: J5 侧摆手指 5
        SequenceSteps.Add(new ActionStep { StepIndex = 5, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 60.0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 20.0, Speed = 100, DelayMs = 1200 });
        SequenceSteps.Add(new ActionStep { StepIndex = 6, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 800 });

        // 步骤 7 & 8: J2 弯曲手指 2
        SequenceSteps.Add(new ActionStep { StepIndex = 7, AngleJ1 = 0, AngleJ2 = -55.0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 1200 });
        SequenceSteps.Add(new ActionStep { StepIndex = 8, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 800 });

        // 步骤 9 & 10: J3 弯曲手指 3
        SequenceSteps.Add(new ActionStep { StepIndex = 9, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = -55.0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 1200 });
        SequenceSteps.Add(new ActionStep { StepIndex = 10, AngleJ1 = 0, AngleJ2 = 0, AngleJ3 = 0, AngleJ4 = 0, AngleJ5 = 0, MidJ1 = 0, MidJ2 = 0, MidJ3 = 0, Speed = 100, DelayMs = 800 });
    }



    [RelayCommand]

    private void ClearLogs()

    {

        AllLogs.Clear();

        FilteredLogs.Clear();

        AddLog("INFO", "日志系统", "已清空工作与运行历史日志");

    }



    [RelayCommand]

    private void CopyLogs()

    {

        try

        {

            var sb = new StringBuilder();

            foreach (var log in FilteredLogs)

            {

                sb.AppendLine($"[{log.TimeString}] [{log.Level}] [{log.Source}] {log.Message}");

            }

            Clipboard.SetText(sb.ToString());

            LogStatusText = "已成功复制当前筛选日志至剪贴板";

        }

        catch (Exception ex)

        {

            LogStatusText = $"复制失败: {ex.Message}";

        }

    }



    [RelayCommand]

    private void ExportLogs()

    {

        try

        {

            var dlg = new SaveFileDialog

            {

                Title = "导出灵巧手工作运行日志",

                Filter = "日志文本文件 (*.txt)|*.txt|日志文件 (*.log)|*.log|所有文件 (*.*)|*.*",

                DefaultExt = ".txt",

                FileName = $"hand_log_{DateTime.Now:yyyyMMdd_HHmmss}.txt"

            };



            if (dlg.ShowDialog() == true)

            {

                var sb = new StringBuilder();

                sb.AppendLine("================================================================================");

                sb.AppendLine("三指五自由度便携上位机 工作与系统运行日志");

                sb.AppendLine($"导出时间: {DateTime.Now:yyyy-MM-dd HH:mm:ss}");

                sb.AppendLine($"设备状态: {(IsConnected ? "已连接" : "未连接")}, RX: {TotalRxPackets}, TX: {TotalTxPackets}");

                sb.AppendLine("================================================================================\n");



                foreach (var log in FilteredLogs)

                {

                    sb.AppendLine($"[{log.TimeString}] [{log.Level,-5}] [{log.Source,-6}] {log.Message}");

                }



                File.WriteAllText(dlg.FileName, sb.ToString(), Encoding.UTF8);

                AddLog("INFO", "日志系统", $"工作日志已成功导出至: {dlg.FileName}");

            }

        }

        catch (Exception ex)

        {

            LogStatusText = $"导出日志失败: {ex.Message}";

        }

    }



    // =========================================================================

    // 直接观看与科研调试双报文上报监控

    // =========================================================================

    [ObservableProperty] private byte _observeDataType = ProtocolConstants.DataTypeObserve;

    [ObservableProperty] private byte _observeReserved = 0x00;

    [ObservableProperty] private double _boardTempDegC = 32.0;

    [ObservableProperty] private long _totalDirectObservePackets = 0;



    [ObservableProperty] private byte _rawDataType = ProtocolConstants.DataTypeRawDebug;

    [ObservableProperty] private byte _rawReserved = 0x00;

    [ObservableProperty] private long _totalRawDebugPackets = 0;

    private long _totalRawDebugPacketsCount = 0;

    [ObservableProperty] private string _rawDebugSummaryText = "等待科研调试裸数据上报 ...";



    // 科研调试原始霍尔采样计数 (0~65535 Counts)

    [ObservableProperty] private ushort _rawHallJ1;

    [ObservableProperty] private ushort _rawHallJ2;

    [ObservableProperty] private ushort _rawHallJ3;

    [ObservableProperty] private ushort _rawHallJ4;

    [ObservableProperty] private ushort _rawHallJ5;



    // 科研调试指尖 6 路应变片去皮滤波后原始采样计数值 (有符号计数值)

    [ObservableProperty] private short _rawS1J1;

    [ObservableProperty] private short _rawS2J1;

    [ObservableProperty] private short _rawS1J2;

    [ObservableProperty] private short _rawS2J2;

    [ObservableProperty] private short _rawS1J3;

    [ObservableProperty] private short _rawS2J3;

    [ObservableProperty] private Protocols.Models.HandRawDebugFeedback? _latestRawDebug;

    // 传感器数据记录与分别保存管理器
    public Utils.SensorDataRecordingManager RecordingManager { get; } = new();

    [ObservableProperty] private bool _isRecordingData;
    [ObservableProperty] private string _recordButtonText = "⏺ 开始记录";
    [ObservableProperty] private string _recordingStatusText = "⚪ 空闲 (未录制)";
    [ObservableProperty] private string _recordingDurationText = "00:00.0";
    [ObservableProperty] private int _recordingFrameCount = 0;
    [ObservableProperty] private string _dataSaveSummaryText = "就绪：支持分别保存应变片/磁编码/温度/误差 (CSV)";



    // 弯曲电机 TMC6460 底层原始脉冲与力矩

    [ObservableProperty] private int _motorPosJ1;

    [ObservableProperty] private int _motorPosJ2;

    [ObservableProperty] private int _motorPosJ3;

    [ObservableProperty] private short _motorTqeJ1;

    [ObservableProperty] private short _motorTqeJ2;

    [ObservableProperty] private short _motorTqeJ3;



    [ObservableProperty] private ushort _waveTempJ4;

    [ObservableProperty] private ushort _waveTempJ5;



    // 抓取模式与控制参数 (CMD_GRASP_CTRL 0x05)

    [ObservableProperty] private int _selectedGraspModeIndex = 0;

    [ObservableProperty] private int _graspSpeedPct = 50;

    [ObservableProperty] private int _graspForceLimitMn = 5000;

    [ObservableProperty] private string _graspStatusText = "抓取控制就绪 (支持张开/轻柔捏取/握拳/圆柱包络)";



    // 标定指令交互 (CMD_ZERO_CALIB 0x04 & CMD_CALIB_ACK 0x11)

    [ObservableProperty] private int _selectedCalibType = 0; // 0: 霍尔绝对零位, 1: 应变片去皮 (Tare)

    [ObservableProperty] private int _selectedCalibNode = 0; // 0: 全手, 1~5: 指定关节

    [ObservableProperty] private string _calibStatusText = "标定就绪 (霍尔绝对机械零位标定)";



    // 参数读写交互与 Flash 固化 (PARAM_ID 0x01~0xFF & CMD_PARAM_ACK 0x16)

    [ObservableProperty] private int _telemetryPeriodMs = 10;

    [ObservableProperty] private int _selectedTelemetryMode = 0; // 0: 观看(1), 1: 调试(2), 2: 交替(3)

    [ObservableProperty] private int _commTimeoutLimitMs = 1000;

    [ObservableProperty] private int _selectedTimeoutPolicy = 1; // 0: 失能释放, 1: 保持当前姿态就地锁定

    [ObservableProperty] private string _paramStatusText = "内部参数交互就绪 (支持掉电固化至片上 Flash)";

    // 样机全手各节点版本看板 (主控板 + 5 指节节点)
    public ObservableCollection<NodeVersionItemModel> DeviceNodesVersionList { get; } = new();

    // 5. 弯指单板参数配置与 Flash 固化 (统一单固件 BoardParam, 通过 low_master CAN-FD 透传)
    [ObservableProperty] private int _bendCfgTargetNodeIndex = 3; // 0: J1(ID=1), 1: J2(ID=2), 2: J3(ID=3), 3: 新板未配置(ID=31)
    private int GetBendCfgTargetNodeId() => BendCfgTargetNodeIndex switch { 0 => 1, 1 => 2, 2 => 3, _ => 31 };
    private string GetBendCfgTargetLabel() => BendCfgTargetNodeIndex switch { 0 => "J1(ID=1)", 1 => "J2(ID=2)", 2 => "J3(ID=3)", _ => "新板未配置(ID=31)" };
    [ObservableProperty] private int _bendCfgNewCanId = 1;
    [ObservableProperty] private int _bendCfgPhiEOffset = 22500;
    [ObservableProperty] private int _bendCfgFluxP = 689;
    [ObservableProperty] private int _bendCfgFluxI = 64;
    [ObservableProperty] private int _bendCfgTorqueP = 689;
    [ObservableProperty] private int _bendCfgTorqueI = 64;
    [ObservableProperty] private float _bendCfgStrainR = 29.77f;
    [ObservableProperty] private float _bendCfgStrainR1 = 29.77f;
    [ObservableProperty] private float _bendCfgStrainR2 = 43.09f;
    [ObservableProperty] private string _bendCfgStatusText = "未读取 (多颗空白芯片同时上电时，请先点“扫描未配置UID”)";

    // 方案 B: 基于 STM32 96-bit 硬件唯一 UID 的多空白芯片错峰扫描与点对点认领
    public ObservableCollection<string> DiscoveredBendUids { get; } = new();
    [ObservableProperty] private int _selectedDiscoveredUidIndex = -1;
    private int _uidScanCountAck = 0;
    private uint _uidTmpW0 = 0, _uidTmpW1 = 0, _uidTmpW2 = 0;
    private int  _uidTmpCanId = 0;

    // 1. 运动参数 (Motion Parameters)
    [ObservableProperty] private int _bendLimitMin = -10000;      // 弯曲关节最小限位 (-100.00°)
    [ObservableProperty] private int _bendLimitMax = 3000;        // 弯曲关节最大限位 (30.00°)
    [ObservableProperty] private int _waveLimitMin = -500;       // 侧摆关节最小限位 (-5.00°)
    [ObservableProperty] private int _waveLimitMax = 9000;        // 侧摆关节最大限位 (90.00°)
    [ObservableProperty] private int _bendMaxVelocity = 1000000;  // 弯曲关节最大速度 (pulse/s)
    [ObservableProperty] private int _wavePidKp = 120;            // 侧摆电机位置 PID Kp (0.01)

    partial void OnBendLimitMinChanged(int value)
    {
        for (int i = 0; i < 3 && i < Joints.Count; i++)
        {
            Joints[i].CustomMinAngle = value / 100.0;
        }
    }

    partial void OnBendLimitMaxChanged(int value)
    {
        for (int i = 0; i < 3 && i < Joints.Count; i++)
        {
            Joints[i].CustomMaxAngle = value / 100.0;
        }
    }

    partial void OnWaveLimitMinChanged(int value)
    {
        for (int i = 3; i < 5 && i < Joints.Count; i++)
        {
            Joints[i].CustomMinAngle = value / 100.0;
        }
    }

    partial void OnWaveLimitMaxChanged(int value)
    {
        for (int i = 3; i < 5 && i < Joints.Count; i++)
        {
            Joints[i].CustomMaxAngle = value / 100.0;
        }
    }

    // 2. 力控参数 (Force Parameters)
    [ObservableProperty] private int _forceLimitAll = 5000;   // 全局夹持力上限 (mN)
    [ObservableProperty] private int _forceKpAll = 100;       // 全局力控刚度 (0.01 N/°)
    [ObservableProperty] private int _forceSensAll = 50;      // 微力接触灵敏度 (mN)

    // 3. 应变片标定参数 (Strain Gauge Calibration: 上电 DAC 拉低补偿 + 100 次采样基准值只读显示 & 力标定系数 Scale)
    [ObservableProperty] private int _strainZeroOffset = 2048;   // 兼容旧字段: 应变片零点基线 (count)
    [ObservableProperty] private int _strainScaleFactor = 671;   // 应变片力标定系数 (0.0001 N/ct, 对应实测指尖 0.067127 N/ct)
    [ObservableProperty] private string _strainCalibJ1S1Text = "DAC: 2048 | 基准ADC: 2048 ct";
    [ObservableProperty] private string _strainCalibJ1S2Text = "DAC: 2048 | 基准ADC: 2048 ct";
    [ObservableProperty] private string _strainCalibJ2S1Text = "DAC: 2048 | 基准ADC: 2048 ct";
    [ObservableProperty] private string _strainCalibJ2S2Text = "DAC: 2048 | 基准ADC: 2048 ct";
    [ObservableProperty] private string _strainCalibJ3S1Text = "DAC: 2048 | 基准ADC: 2048 ct";
    [ObservableProperty] private string _strainCalibJ3S2Text = "DAC: 2048 | 基准ADC: 2048 ct";

    // 6 通道应变片 100 次采样硬件/去皮标定基准 ADC 值 (J1-S1, J1-S2, J2-S1, J2-S2, J3-S1, J3-S2)
    public int[] StrainBaselineAdc { get; } = new int[6] { 2048, 2048, 2048, 2048, 2048, 2048 };

    // 6 通道上位机软件去皮偏置 (用于在硬件去皮过渡期或微小零偏时立即归零力计算)
    public int[] StrainTareOffsetsS1 { get; } = new int[3] { 0, 0, 0 };
    public int[] StrainTareOffsetsS2 { get; } = new int[3] { 0, 0, 0 };

    // 平均应变基准 (用于驱动 UI 图表传感器基准虚线动态改变)
    [ObservableProperty] private double _averageStrainBaseline = 2048.0;

    // 状态栏基准摘要文本
    [ObservableProperty] private string _strainBaselineSummaryText = "去皮标定基准线: 2048 cts (硬件中点)";

    private bool _hasInitedBaselineFromRaw = false;
    private bool _hasInitedTareOffsets = false;

    // 上位机三层高精密降噪滤波器 (6通道: S1指中负向 k=-0.073214, S2指尖正向 k=+0.067127)
    private const int StartupTareTargetFrames = 20;
    private int _startupTareCount = 0;
    private readonly long[] _startupTareSumS1 = new long[3];
    private readonly long[] _startupTareSumS2 = new long[3];

    private readonly StrainChannelFilter[] _strainFiltersS1 = new[]
    {
        new StrainChannelFilter(-0.073214, isNegativeActing: true),
        new StrainChannelFilter(-0.073214, isNegativeActing: true),
        new StrainChannelFilter(-0.073214, isNegativeActing: true)
    };
    private readonly StrainChannelFilter[] _strainFiltersS2 = new[]
    {
        new StrainChannelFilter( 0.067127, isNegativeActing: false),
        new StrainChannelFilter( 0.067127, isNegativeActing: false),
        new StrainChannelFilter( 0.067127, isNegativeActing: false)
    };

    // 经三层滤波后的各通道实时物理接触力 (N)，供示波器与 3D 视图统一读取
    public double[] FilteredForceS1 { get; } = new double[3];
    public double[] FilteredForceS2 { get; } = new double[3];

    public void ResetStrainFilters(int jointIdx = -1)
    {
        if (jointIdx >= 0 && jointIdx < 3)
        {
            _strainFiltersS1[jointIdx].Reset();
            _strainFiltersS2[jointIdx].Reset();
            FilteredForceS1[jointIdx] = 0.0;
            FilteredForceS2[jointIdx] = 0.0;
        }
        else
        {
            for (int k = 0; k < 3; k++)
            {
                _strainFiltersS1[k].Reset();
                _strainFiltersS2[k].Reset();
                FilteredForceS1[k] = 0.0;
                FilteredForceS2[k] = 0.0;
            }
        }
    }

    public void UpdateStrainBaselineStats()
    {
        double sum = 0;
        for (int k = 0; k < 6; k++) sum += StrainBaselineAdc[k];
        AverageStrainBaseline = Math.Round(sum / 6.0, 1);
        StrainBaselineSummaryText = $"去皮标定基准线: J1={StrainBaselineAdc[0]}/{StrainBaselineAdc[1]} | J2={StrainBaselineAdc[2]}/{StrainBaselineAdc[3]} | J3={StrainBaselineAdc[4]}/{StrainBaselineAdc[5]} cts (均值:{AverageStrainBaseline:F0})";
    }

    // 4. 霍尔绝对零位标定值 (Hall Zero Offsets)
    [ObservableProperty] private int _hallZeroJ1 = 2048;
    [ObservableProperty] private int _hallZeroJ2 = 2048;
    [ObservableProperty] private int _hallZeroJ3 = 2048;
    [ObservableProperty] private int _hallZeroJ4 = 2048;
    [ObservableProperty] private int _hallZeroJ5 = 2048;

    // 5. 动态滤波与 TinyEKF 参数 (Filter & EKF Parameters)
    [ObservableProperty] private int _filterAlphaWave = 35;   // 侧摆滤波系数 Alpha (0.01)
    [ObservableProperty] private int _filterAlphaKth = 30;    // 弯曲滤波系数 Alpha (0.01)
    [ObservableProperty] private int _filterAlphaTemp = 15;   // 温度滤波系数 Alpha (0.01)
    [ObservableProperty] private int _filterEkfQ = 50;        // TinyEKF 过程噪声协方差 Q (0.001)
    [ObservableProperty] private int _filterEkfR = 1012;      // TinyEKF 测量噪声协方差 R (0.01)



    // ============================================================
    // 多故障并发监测与安全保护中心 (FRSAF004 ~ FRSAF008)
    // ============================================================
    public ObservableCollection<FaultItemModel> ActiveFaults { get; } = new();

    public ObservableCollection<FaultItemModel> FaultHistory { get; } = new();

    private readonly HashSet<ushort> _clearedNonFatalFaultCodes = new();

    private readonly HashSet<(ushort Code, byte JointId)> _clearedNonFatalFaultKeys = new();

    [ObservableProperty] private int _activeFaultCount = 0;

    [ObservableProperty] private int _fatalFaultCount = 0;

    [ObservableProperty] private int _warningFaultCount = 0;

    [ObservableProperty] private string _faultOverviewSummary = "系统运行正常，无活跃故障";

    [ObservableProperty] private bool _isCoolingDerateActive = false;

    [ObservableProperty] private string _derateStatusText = "正常输出 (未限矩)";

    [ObservableProperty] private string _coolingStatusText = "散热系统正常 (未接水冷部件)";

    [ObservableProperty] private int _selectedStrainFaultPolicy = 0; // 0: 退出顺应力控, 1: 保持当前力控 (FRSAF005)

    // 全局数据流类型选择 (实际数据 vs 原始裸数据 vs 交替轮询)

    [ObservableProperty] private bool _isViewActualData = true;

    [ObservableProperty] private bool _isViewRawData = false;

    [ObservableProperty] private bool _isViewAlternating = false;

    [ObservableProperty] private string _currentDataModeSummary = "当前数据流: 实际物理数据 (角度°/接触力N/电流mA)";

    partial void OnIsViewActualDataChanged(bool value)
    {
        if (IsViewRawData == value)
        {
            IsViewRawData = !value;
        }
    }

    partial void OnIsViewRawDataChanged(bool value)
    {
        if (IsViewActualData == value)
        {
            IsViewActualData = !value;
        }
        foreach (var j in Joints)
        {
            j.IsRawViewMode = value;
        }
    }



    [RelayCommand]

    public void SwitchToActualDataMode()

    {

        IsViewRawData = false;

        IsViewActualData = true;

        IsViewAlternating = false;

        SelectedTelemetryMode = 0;

        _worker.PostParamWrite(ProtocolConstants.ParamIdTelemetryMode, 3);

        foreach (var j in Joints)

        {

            j.IsRawViewMode = false;

        }

        CurrentDataModeSummary = "当前数据流: 实际物理数据 (角度°/接触力N/电流mA)";

        AddLog("INFO", "数据模式", "已切换为【实际物理数据模式】");

    }



    [RelayCommand]

    public void SwitchToRawDataMode()

    {

        IsViewActualData = false;

        IsViewRawData = true;

        IsViewAlternating = false;

        SelectedTelemetryMode = 1;

        _worker.PostParamWrite(ProtocolConstants.ParamIdTelemetryMode, 3);

        foreach (var j in Joints)

        {

            j.IsRawViewMode = true;

        }

        CurrentDataModeSummary = "当前数据流: 科研调试原始裸数据 (霍尔cts/裸ADC/脉冲)";

        AddLog("INFO", "数据模式", "已切换为【科研调试原始裸数据模式】");

    }



    [RelayCommand]

    public void SwitchToAlternatingMode()

    {

        IsViewAlternating = true;

        SelectedTelemetryMode = 2;

        _worker.PostParamWrite(ProtocolConstants.ParamIdTelemetryMode, 3);

        foreach (var j in Joints)

        {

            j.IsRawViewMode = IsViewRawData;

        }

        CurrentDataModeSummary = IsViewRawData
            ? "当前数据流: 科研调试原始裸数据 (双流交替采样)"
            : "当前数据流: 实际物理数据 (双流交替采样)";

        AddLog("INFO", "数据模式", "底层已启用【双模式交替轮询采样】");

    }



    // 版本信息查询 (CMD_VERSION_QUERY 0x10)

    [ObservableProperty] private string _queryHwVersion = "v1.0.0";

    [ObservableProperty] private string _queryFwVersion = "v2.1.0";

    [ObservableProperty] private string _queryDeviceType = "3指5自由度灵巧手 (0x03)";

    [ObservableProperty] private string _queryBuildDate = "";

    [ObservableProperty] private string _queryBuildTime = "";

    [ObservableProperty] private string _versionStatusText = "就绪，点击查询固件实时版本";



    [RelayCommand]

    private void ExecuteGrasp()

    {

        _worker.PostGraspCtrl((byte)SelectedGraspModeIndex, (ushort)GraspSpeedPct, (ushort)GraspForceLimitMn);

        GraspStatusText = $"已下发抓取手势 (模式:{SelectedGraspModeIndex}, 速度:{GraspSpeedPct}%, 限力:{GraspForceLimitMn}mN)";

        AddLog("INFO", "抓取控制", GraspStatusText);

    }



    [RelayCommand]

    private void QuickGraspRelease()

    {

        SelectedGraspModeIndex = ProtocolConstants.GraspModeRelease;

        ExecuteGrasp();

    }



    [RelayCommand]

    private void QuickGraspPinch()

    {

        SelectedGraspModeIndex = ProtocolConstants.GraspModePinch;

        ExecuteGrasp();

    }



    [RelayCommand]

    private void QuickGraspFist()

    {

        SelectedGraspModeIndex = ProtocolConstants.GraspModeFist;

        ExecuteGrasp();

    }



    [RelayCommand]

    private void QuickGraspCylinder()

    {

        SelectedGraspModeIndex = ProtocolConstants.GraspModeCylinder;

        ExecuteGrasp();

    }



    [RelayCommand]

    private void ExecuteCalib()

    {

        byte cType = (byte)(SelectedCalibType == 1 ? ProtocolConstants.CalibTypeStrainTare : ProtocolConstants.CalibTypeHallZero);

        if (cType == ProtocolConstants.CalibTypeHallZero)
        {
            if (SelectedCalibNode == 0)
            {
                for (int i = 0; i < 5 && i < Joints.Count; i++)
                {
                    _magUnwrapInited[i] = false;
                    _unwrappedMagCounts[i] = 0;
                    _calibMagRawOffsets[i] = 0;
                    _isMagZeroCalibrated[i] = true;
                    Joints[i].MagEncoderAngleDeg = 0;
                }
            }
            else if (SelectedCalibNode >= 1 && SelectedCalibNode <= 5)
            {
                int idx = SelectedCalibNode - 1;
                if (idx < Joints.Count)
                {
                    _magUnwrapInited[idx] = false;
                    _unwrappedMagCounts[idx] = 0;
                    _calibMagRawOffsets[idx] = 0;
                    _isMagZeroCalibrated[idx] = true;
                    Joints[idx].MagEncoderAngleDeg = 0;
                }
            }
        }

        if (cType == ProtocolConstants.CalibTypeStrainTare)
        {
            if (SelectedCalibNode == 0)
            {
                _hasInitedTareOffsets = true;
                ResetStrainFilters();
                for (int i = 0; i < 3; i++)
                {
                    StrainTareOffsetsS1[i] = LatestFeedback?.Strain1[i] ?? 0;
                    StrainTareOffsetsS2[i] = LatestFeedback?.Strain2[i] ?? 0;
                    if (LatestRawDebug != null && LatestRawDebug.RawStrain1 != null && i < LatestRawDebug.RawStrain1.Length)
                    {
                        StrainBaselineAdc[i * 2]     = LatestRawDebug.RawStrain1[i];
                        StrainBaselineAdc[i * 2 + 1] = LatestRawDebug.RawStrain2[i];
                    }
                }
            }
            else if (SelectedCalibNode >= 1 && SelectedCalibNode <= 3)
            {
                int idx = SelectedCalibNode - 1;
                _hasInitedTareOffsets = true;
                ResetStrainFilters(idx);
                StrainTareOffsetsS1[idx] = LatestFeedback?.Strain1[idx] ?? 0;
                StrainTareOffsetsS2[idx] = LatestFeedback?.Strain2[idx] ?? 0;
                if (LatestRawDebug != null && LatestRawDebug.RawStrain1 != null && idx < LatestRawDebug.RawStrain1.Length)
                {
                    StrainBaselineAdc[idx * 2]     = LatestRawDebug.RawStrain1[idx];
                    StrainBaselineAdc[idx * 2 + 1] = LatestRawDebug.RawStrain2[idx];
                }
            }
            UpdateStrainBaselineStats();
        }

        _worker.PostZeroCalibEx((byte)SelectedCalibNode, cType);

        CalibStatusText = $"已下发标定指令: {(cType == 1 ? "应变片去皮Tare" : "霍尔机械标零")}, 目标节点: {SelectedCalibNode}";

        AddLog("INFO", "标定指令", CalibStatusText);

    }



    private void ReadStrainCalibBaselines()
    {
        _worker.PostParamRead(ProtocolConstants.ParamIdStrainCalibJ1S1);
        _worker.PostParamRead(ProtocolConstants.ParamIdStrainCalibJ1S2);
        _worker.PostParamRead(ProtocolConstants.ParamIdStrainCalibJ2S1);
        _worker.PostParamRead(ProtocolConstants.ParamIdStrainCalibJ2S2);
        _worker.PostParamRead(ProtocolConstants.ParamIdStrainCalibJ3S1);
        _worker.PostParamRead(ProtocolConstants.ParamIdStrainCalibJ3S2);
    }

    [RelayCommand]

    private async Task QuickStrainTareAll()

    {
        for (int i = 0; i < 3; i++)
        {
            StrainTareOffsetsS1[i] = LatestFeedback?.Strain1[i] ?? 0;
            StrainTareOffsetsS2[i] = LatestFeedback?.Strain2[i] ?? 0;
            if (LatestRawDebug != null && LatestRawDebug.RawStrain1 != null && i < LatestRawDebug.RawStrain1.Length)
            {
                StrainBaselineAdc[i * 2]     = LatestRawDebug.RawStrain1[i];
                StrainBaselineAdc[i * 2 + 1] = LatestRawDebug.RawStrain2[i];
            }
        }
        UpdateStrainBaselineStats();

        _worker.PostZeroCalibEx(0, ProtocolConstants.CalibTypeStrainTare);

        CalibStatusText = "已下发全手指尖应变片 100 次重采样标定基准指令 (Tare)...";

        ParamStatusText = CalibStatusText;

        AddLog("INFO", "标定指令", CalibStatusText);

        await Task.Delay(200);

        ReadStrainCalibBaselines();

    }



    [RelayCommand]

    private void ReadAllParams()

    {

        _worker.PostParamRead(ProtocolConstants.ParamIdTelemetryPeriod);

        _worker.PostParamRead(ProtocolConstants.ParamIdTelemetryMode);

        _worker.PostParamRead(ProtocolConstants.ParamIdCommTimeoutLimit);

        _worker.PostParamRead(ProtocolConstants.ParamIdTimeoutPolicy);

        _worker.PostParamRead(ProtocolConstants.ParamIdStrainFaultPolicy);

        // 五类核心参数读取 (运动、力控、应变片标定、霍尔零点、滤波)
        _worker.PostParamRead(ProtocolConstants.ParamIdBendLimitMin);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendLimitMax);
        _worker.PostParamRead(ProtocolConstants.ParamIdWaveLimitMin);
        _worker.PostParamRead(ProtocolConstants.ParamIdWaveLimitMax);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendMaxVel);
        _worker.PostParamRead(ProtocolConstants.ParamIdWavePidKp);

        _worker.PostParamRead(ProtocolConstants.ParamIdForceLimitAll);
        _worker.PostParamRead(ProtocolConstants.ParamIdForceKpAll);
        _worker.PostParamRead(ProtocolConstants.ParamIdForceSensAll);

        // _worker.PostParamRead(ProtocolConstants.ParamIdStrainScale); // Master 端已固化标定，无需读取旧 Scale
        ReadStrainCalibBaselines();

        _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ1);
        _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ2);
        _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ3);
        _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ4);
        _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ5);

        ParamStatusText = "已发送参数批量查询指令...";

        AddLog("INFO", "参数读取", ParamStatusText);

    }



    [RelayCommand]

    private void ApplyTelemetryPeriod()

    {

        _worker.PostParamWrite(ProtocolConstants.ParamIdTelemetryPeriod, TelemetryPeriodMs);

        ParamStatusText = $"已下发遥测上报周期: {TelemetryPeriodMs} ms";

        AddLog("INFO", "参数配置", ParamStatusText);

    }



    [RelayCommand]

    private void ApplyTelemetryMode()

    {

        if (SelectedTelemetryMode == 0)

        {

            SwitchToActualDataMode();

        }

        else if (SelectedTelemetryMode == 1)

        {

            SwitchToRawDataMode();

        }

        else if (SelectedTelemetryMode == 2)

        {

            SwitchToAlternatingMode();

        }

    }



    [RelayCommand]

    private void ApplyTimeoutConfig()

    {

        _worker.PostParamWrite(ProtocolConstants.ParamIdCommTimeoutLimit, CommTimeoutLimitMs);

        _worker.PostParamWrite(ProtocolConstants.ParamIdTimeoutPolicy, SelectedTimeoutPolicy);

        ParamStatusText = $"已下发通信超时配置: 阈值 {CommTimeoutLimitMs} ms, 策略: {(SelectedTimeoutPolicy == 1 ? "保持姿态锁定" : "电机失能释放")}";

        AddLog("INFO", "安全策略", ParamStatusText);

    }



    [RelayCommand]

    private void SaveAllParamsToFlash()

    {

        _worker.PostSaveParamsToFlash();

        ParamStatusText = "已下发片上 Flash 固化指令 ...";

        AddLog("INFO", "Flash存储", ParamStatusText);

    }



    [RelayCommand]

    private void QueryVersion()

    {

        _worker.PostVersionQuery(0);

        VersionStatusText = "已发送主控板固件/硬件版本查询指令 ...";
    }

    [RelayCommand]
    private async Task QueryAllNodesVersionAsync()
    {
        VersionStatusText = "正在批量查询样机全手各节点固件版本与 96-bit 硬件 UID...";
        AddLog("INFO", "版本看板", VersionStatusText);
        for (byte id = 0; id <= 5; id++)
        {
            _worker.PostVersionQuery(id);
            await Task.Delay(40);
        }

        // 自动复查机制：若节点刚建立通信，等待 150ms 自动对未就绪节点补查
        await Task.Delay(150);
        for (byte id = 1; id <= 5; id++)
        {
            var node = DeviceNodesVersionList.FirstOrDefault(n => n.NodeId == id);
            if (node == null || string.IsNullOrWhiteSpace(node.ChipUid) || node.ChipUid == "--" || node.ChipUid == "000000000000000000000000")
            {
                _worker.PostVersionQuery(id);
                await Task.Delay(40);
            }
        }
    }

    [RelayCommand]
    private void ApplyMotionParams()
    {
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendLimitMin, BendLimitMin);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendLimitMax, BendLimitMax);
        _worker.PostParamWrite(ProtocolConstants.ParamIdWaveLimitMin, WaveLimitMin);
        _worker.PostParamWrite(ProtocolConstants.ParamIdWaveLimitMax, WaveLimitMax);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendMaxVel, BendMaxVelocity);
        _worker.PostParamWrite(ProtocolConstants.ParamIdWavePidKp, WavePidKp);

        ParamStatusText = $"已下发运动控制参数: 弯曲限位[{BendLimitMin}, {BendLimitMax}], 侧摆限位[{WaveLimitMin}, {WaveLimitMax}], 速度 {BendMaxVelocity}, Kp {WavePidKp}";
        AddLog("INFO", "运动参数", ParamStatusText);
    }

    [RelayCommand]
    private void ApplyForceParams()
    {
        _worker.PostParamWrite(ProtocolConstants.ParamIdForceLimitAll, ForceLimitAll);
        _worker.PostParamWrite(ProtocolConstants.ParamIdForceKpAll, ForceKpAll);
        _worker.PostParamWrite(ProtocolConstants.ParamIdForceSensAll, ForceSensAll);

        ParamStatusText = $"已下发力控参数: 限力 {ForceLimitAll}mN, 刚度 {ForceKpAll * 0.01:F2}N/°, 灵敏度 {ForceSensAll}mN";
        AddLog("INFO", "力控参数", ParamStatusText);
    }

    [RelayCommand]
    private void ApplyStrainCalib()
    {
        ReadStrainCalibBaselines();
        ParamStatusText = "应变片力标定已在 Master 底层固化 (S1: -0.0849 N/ct, S2: 0.0701 N/ct)，无需下发";
        AddLog("INFO", "应变片标定", ParamStatusText);
    }

    [RelayCommand]
    private void ApplyHallZero()
    {
        _worker.PostParamWrite(ProtocolConstants.ParamIdHallZeroJ1, HallZeroJ1);
        _worker.PostParamWrite(ProtocolConstants.ParamIdHallZeroJ2, HallZeroJ2);
        _worker.PostParamWrite(ProtocolConstants.ParamIdHallZeroJ3, HallZeroJ3);
        _worker.PostParamWrite(ProtocolConstants.ParamIdHallZeroJ4, HallZeroJ4);
        _worker.PostParamWrite(ProtocolConstants.ParamIdHallZeroJ5, HallZeroJ5);

        ParamStatusText = $"已下发霍尔零位标定偏置: J1={HallZeroJ1}, J2={HallZeroJ2}, J3={HallZeroJ3}, J4={HallZeroJ4}, J5={HallZeroJ5}";
        AddLog("INFO", "霍尔标定", ParamStatusText);
    }

    [RelayCommand]
    private void ApplyFilterParams()
    {
        _worker.PostParamWrite(ProtocolConstants.ParamIdFilterAlphaWave, FilterAlphaWave);
        _worker.PostParamWrite(ProtocolConstants.ParamIdFilterAlphaKth, FilterAlphaKth);
        _worker.PostParamWrite(ProtocolConstants.ParamIdFilterAlphaTemp, FilterAlphaTemp);
        _worker.PostParamWrite(ProtocolConstants.ParamIdFilterEkfQ, FilterEkfQ);
        _worker.PostParamWrite(ProtocolConstants.ParamIdFilterEkfR, FilterEkfR);

        ParamStatusText = $"已下发滤波参数: 侧摆Alpha={FilterAlphaWave*0.01:F2}, 弯曲Alpha={FilterAlphaKth*0.01:F2}, 温度Alpha={FilterAlphaTemp*0.01:F2}, EKF_Q={FilterEkfQ*0.001:F3}, EKF_R={FilterEkfR*0.01:F2}";
        AddLog("INFO", "滤波参数", ParamStatusText);
    }

    [RelayCommand]
    private async Task ScanUnconfiguredBendUids()
    {
        DiscoveredBendUids.Clear();
        SelectedDiscoveredUidIndex = -1;
        _uidScanCountAck = 0;
        BendCfgStatusText = "正在全总线错峰扫描所有弯指芯片 96-bit UID (含 ID=1/2/3/31 及撞号芯片)...";

        _worker.PostParamWrite(ProtocolConstants.ParamIdBendUidScan, 0);
        // 等待 40Hz USB 发包 + 5~49ms 从机错峰上报
        await Task.Delay(280);

        _worker.PostParamRead(ProtocolConstants.ParamIdBendUidScan);
        await Task.Delay(120);

        int count = Math.Clamp(_uidScanCountAck, 0, 6);
        if (count == 0)
        {
            BendCfgStatusText = "未扫描到任何弯指芯片 (请确认弯指芯片与主控已烧录最新固件并上电)";
            AddLog("WARN", "UID扫描", BendCfgStatusText);
            return;
        }

        for (int i = 0; i < count; i++)
        {
            _uidTmpW0 = _uidTmpW1 = _uidTmpW2 = 0;
            _uidTmpCanId = 0;
            // Bit7=1 (0x80 | i): 仅在 low_master 切换读索引，不下发 CAN 0x07
            _worker.PostParamWrite(ProtocolConstants.ParamIdBendUidSelectIdx, 0x80 | i);
            _worker.PostParamRead(ProtocolConstants.ParamIdBendUidSelectIdx);
            _worker.PostParamRead(ProtocolConstants.ParamIdBendUidWord0);
            _worker.PostParamRead(ProtocolConstants.ParamIdBendUidWord1);
            _worker.PostParamRead(ProtocolConstants.ParamIdBendUidWord2);
            await Task.Delay(220);

            string idTag = (_uidTmpCanId == 31) ? "未配置31" : $"ID={_uidTmpCanId}";
            string uidStr = $"#{i + 1} [{idTag}] {_uidTmpW0:X8}-{_uidTmpW1:X8}-{_uidTmpW2:X8}";
            DiscoveredBendUids.Add(uidStr);
        }

        if (DiscoveredBendUids.Count > 0)
        {
            SelectedDiscoveredUidIndex = 0;
            BendCfgStatusText = $"扫描到 {DiscoveredBendUids.Count} 颗弯指芯片！选中任意 UID 后可直接读取或改写其 ID";
            AddLog("INFO", "UID扫描", $"全总线扫描到 {DiscoveredBendUids.Count} 颗弯指芯片: {string.Join(" | ", DiscoveredBendUids)}");
        }
    }

    [RelayCommand]
    private async Task ReadBendBoardParam()
    {
        int targetNode = GetBendCfgTargetNodeId();
        string label = GetBendCfgTargetLabel();
        if (SelectedDiscoveredUidIndex >= 0 && SelectedDiscoveredUidIndex < DiscoveredBendUids.Count)
        {
            string uidLabel = DiscoveredBendUids[SelectedDiscoveredUidIndex];
            BendCfgStatusText = $"正在按 UID 精确锁定并查询 {uidLabel}...";
            // 下发全总线 CAN subcmd=0x07 锁定该唯一 96-bit UID 芯片并触发其回报 BoardParam (即使两颗撞 ID=1 也能精确区分!)
            _worker.PostParamWrite(ProtocolConstants.ParamIdBendUidSelectIdx, SelectedDiscoveredUidIndex);
        }
        else
        {
            BendCfgStatusText = $"正在查询 {label} 板载参数...";
            _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgTargetNode, targetNode);
        }

        // 等待 40Hz USB 队列 (25ms/帧) 发完 TargetNode 且 low_master 收到从机 CAN subcmd=0x05 回包
        await Task.Delay(250);

        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgStatus);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgNewCanId);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgPhiEOffset);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgFluxP);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgFluxI);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgTorqueP);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgTorqueI);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgStrainR);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgStrainR1);
        _worker.PostParamRead(ProtocolConstants.ParamIdBendCfgStrainR2);

        AddLog("INFO", "弯指板参数", $"已向 {label} 发起 BoardParam 读取请求");
    }

    [RelayCommand]
    private void LoadBendPreset(string? presetStr)
    {
        if (!int.TryParse(presetStr, out int preset)) preset = 1;
        switch (preset)
        {
            case 2:
                BendCfgNewCanId = 2;
                BendCfgPhiEOffset = 10500;
                BendCfgFluxP = 682; BendCfgFluxI = 63;
                BendCfgTorqueP = 682; BendCfgTorqueI = 63;
                BendCfgStrainR = 18.33f; BendCfgStrainR1 = 0.00f; BendCfgStrainR2 = 18.33f;
                break;
            case 3:
                BendCfgNewCanId = 3;
                BendCfgPhiEOffset = 17500;
                BendCfgFluxP = 676; BendCfgFluxI = 62;
                BendCfgTorqueP = 676; BendCfgTorqueI = 62;
                BendCfgStrainR = 14.67f; BendCfgStrainR1 = 14.67f; BendCfgStrainR2 = 12.65f;
                break;
            default:
                BendCfgNewCanId = 1;
                BendCfgPhiEOffset = 22500;
                BendCfgFluxP = 689; BendCfgFluxI = 64;
                BendCfgTorqueP = 689; BendCfgTorqueI = 64;
                BendCfgStrainR = 29.77f; BendCfgStrainR1 = 29.77f; BendCfgStrainR2 = 43.09f;
                break;
        }
        BendCfgStatusText = $"已填充 b0-2 预设 J{preset} (尚未下发，请核对后点击“写入并固化”)";
    }

    [RelayCommand]
    private async Task WriteAndSaveBendBoardParam()
    {
        int targetNode = GetBendCfgTargetNodeId();
        string label = GetBendCfgTargetLabel();
        int newId = Math.Clamp(BendCfgNewCanId, 1, 31);
        BendCfgNewCanId = newId;

        // 依次入队 (40Hz USB 队列每 25ms 发 1 帧，共 11 帧约需 275ms)
        if (SelectedDiscoveredUidIndex >= 0 && SelectedDiscoveredUidIndex < DiscoveredBendUids.Count)
        {
            label = DiscoveredBendUids[SelectedDiscoveredUidIndex];
            // 方案 B: 先按 96-bit UID 锁定唯一目标芯片，其余所有芯片(含撞号芯片与其余 ID=31)自动静默忽略
            _worker.PostParamWrite(ProtocolConstants.ParamIdBendUidSelectIdx, SelectedDiscoveredUidIndex);
        }
        else
        {
            _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgTargetNode, targetNode);
        }
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgPhiEOffset, BendCfgPhiEOffset);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgFluxP, BendCfgFluxP);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgFluxI, BendCfgFluxI);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgTorqueP, BendCfgTorqueP);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgTorqueI, BendCfgTorqueI);
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgStrainR, BitConverter.SingleToInt32Bits(BendCfgStrainR));
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgStrainR1, BitConverter.SingleToInt32Bits(BendCfgStrainR1));
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgStrainR2, BitConverter.SingleToInt32Bits(BendCfgStrainR2));
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgNewCanId, newId);
        // 触发弯指板固化第 63 页 Flash 并自动重启生效
        _worker.PostParamWrite(ProtocolConstants.ParamIdBendCfgSaveReboot, 1);

        BendCfgStatusText = $"正在写入 {label} -> 新ID={newId}, PHI_E={BendCfgPhiEOffset} 并固化重启，请稍候...";
        ParamStatusText = BendCfgStatusText;
        AddLog("INFO", "弯指板固化", BendCfgStatusText);

        // 等待 11 帧 USB 下发(~275ms) + Flash 擦写(~40ms) + MCU 重启上电初始化(~200ms)
        await Task.Delay(1000);
        if (DiscoveredBendUids.Count > 0)
        {
            // 若当前处于 UID 列表模式，重启后自动重新扫描刷新所有芯片的最新 ID
            await ScanUnconfiguredBendUids();
        }
        else if (newId >= 1 && newId <= 3)
        {
            BendCfgTargetNodeIndex = newId - 1;
            await ReadBendBoardParam();
        }
    }

    [RelayCommand]
    private void RestoreDefaultParams()
    {
        _worker.PostRestoreDefaultParams();
        ParamStatusText = "已下发恢复出厂默认参数指令 (主控与各指节节点将重置并固化)...";
        AddLog("WARN", "恢复出厂", ParamStatusText);
    }


    private void OnRawDebugFeedbackReceived(HandRawDebugFeedback fb)

    {

        Interlocked.Increment(ref _totalRawDebugPacketsCount);

        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            TotalRawDebugPackets = _totalRawDebugPacketsCount;

            RawDataType = fb.DataType;

            RawReserved = fb.Reserved;



            Interlocked.Increment(ref _rxCount);
            TotalRxPackets = _rxCount;

            if (fb.RawHall != null && fb.RawHall.Length >= 5)
            {
                RawHallJ1 = fb.RawHall[0];
                RawHallJ2 = fb.RawHall[1];
                RawHallJ3 = fb.RawHall[2];
                RawHallJ4 = fb.RawHall[3];
                RawHallJ5 = fb.RawHall[4];

                for (int i = 0; i < 5 && i < Joints.Count; i++)
                {
                    Joints[i].RawHallCount = fb.RawHall[i];
                    Joints[i].MagEncoderRaw = fb.RawHall[i];

                    double magAng;
                    if (i < 3)
                    {
                        double unwrapped = UnwrapJointMagCounts(i, fb.RawHall[i]);
                        double diff = _isMagZeroCalibrated[i] ? (unwrapped - _calibMagRawOffsets[i]) : unwrapped;
                        magAng = (diff / 65536.0) * 360.0;
                    }
                    else
                    {
                        short rawWave = unchecked((short)fb.RawHall[i]);
                        if (_isMagZeroCalibrated[i])
                        {
                            short zeroWave = (short)_calibMagRawOffsets[i];
                            magAng = (rawWave - zeroWave) / 100.0;
                        }
                        else
                        {
                            magAng = rawWave / 100.0;
                        }
                    }

                    Joints[i].MagEncoderAngleDeg = magAng;
                }
            }

            LatestRawDebug = fb;

            if (!_hasInitedBaselineFromRaw && fb.RawStrain1 != null && fb.RawStrain1.Length >= 3 && fb.RawStrain2 != null && fb.RawStrain2.Length >= 3)
            {
                _hasInitedBaselineFromRaw = true;
                for (int i = 0; i < 3; i++)
                {
                    StrainBaselineAdc[i * 2]     = fb.RawStrain1[i];
                    StrainBaselineAdc[i * 2 + 1] = fb.RawStrain2[i];
                }
                UpdateStrainBaselineStats();
            }

            if (fb.RawStrain1 != null && fb.RawStrain1.Length >= 3)
            {
                RawS1J1 = fb.RawStrain1[0];
                RawS1J2 = fb.RawStrain1[1];
                RawS1J3 = fb.RawStrain1[2];

                for (int i = 0; i < 3 && i < Joints.Count; i++)
                {
                    Joints[i].RawStrain1Adc = fb.RawStrain1[i];
                }
            }

            if (fb.RawStrain2 != null && fb.RawStrain2.Length >= 3)
            {
                RawS2J1 = fb.RawStrain2[0];
                RawS2J2 = fb.RawStrain2[1];
                RawS2J3 = fb.RawStrain2[2];

                for (int i = 0; i < 3 && i < Joints.Count; i++)
                {
                    Joints[i].RawStrain2Adc = fb.RawStrain2[i];
                }
            }

            if (fb.MotorPosRaw != null && fb.MotorPosRaw.Length >= 3)

            {

                MotorPosJ1 = fb.MotorPosRaw[0];

                MotorPosJ2 = fb.MotorPosRaw[1];

                MotorPosJ3 = fb.MotorPosRaw[2];



                for (int i = 0; i < 3 && i < Joints.Count; i++)

                {

                    Joints[i].RawMotorPos = fb.MotorPosRaw[i];

                }

            }

            if (fb.MotorTqeRaw != null && fb.MotorTqeRaw.Length >= 3)

            {

                MotorTqeJ1 = fb.MotorTqeRaw[0];

                MotorTqeJ2 = fb.MotorTqeRaw[1];

                MotorTqeJ3 = fb.MotorTqeRaw[2];



                for (int i = 0; i < 3 && i < Joints.Count; i++)

                {

                    Joints[i].RawMotorTqe = fb.MotorTqeRaw[i];

                }

            }

            if (fb.WaveRawTemp != null && fb.WaveRawTemp.Length >= 2)

            {

                WaveTempJ4 = fb.WaveRawTemp[0];

                WaveTempJ5 = fb.WaveRawTemp[1];

                if (Joints.Count >= 5)

                {

                    Joints[3].RawMotorPos = fb.WaveRawTemp[0];

                    Joints[4].RawMotorPos = fb.WaveRawTemp[1];

                }

            }



            RawDebugSummaryText = $"[原始采样] 霍尔: J1={RawHallJ1}, J2={RawHallJ2}, J3={RawHallJ3}, J4={RawHallJ4}, J5={RawHallJ5} | 应变S1={RawS1J1}/{RawS1J2}/{RawS1J3}";

        });

    }



    private void OnVersionInfoReceived(VersionInfoFeedback info)
    {
        if (info.NodeId >= 1 && (string.IsNullOrWhiteSpace(info.ChipUid) || info.ChipUid == "000000000000000000000000"))
        {
            return;
        }

        Application.Current?.Dispatcher?.InvokeAsync(() =>
        {
            if (info.NodeId == 0)
            {
                QueryHwVersion = info.HwVersion;
                QueryFwVersion = info.FwVersion;
                QueryDeviceType = info.DeviceTypeName;
                QueryBuildDate = info.BuildDate;
                QueryBuildTime = info.BuildTime;
            }

            var nodeItem = DeviceNodesVersionList.FirstOrDefault(n => n.NodeId == info.NodeId);
            if (nodeItem != null)
            {
                nodeItem.HwVersion = info.HwVersion;
                nodeItem.FwVersion = info.FwVersion;
                nodeItem.DeviceTypeName = info.DeviceTypeName;
                nodeItem.BuildDate = info.BuildDate;
                nodeItem.BuildTime = info.BuildTime;
                nodeItem.ChipUid = string.IsNullOrWhiteSpace(info.ChipUid) ? "--" : info.ChipUid;
                nodeItem.IsOnline = true;
                nodeItem.StatusBadge = "正常在线";
            }
            else
            {
                DeviceNodesVersionList.Add(new NodeVersionItemModel
                {
                    NodeId = info.NodeId,
                    NodeName = info.NodeName,
                    DeviceTypeName = info.DeviceTypeName,
                    HwVersion = info.HwVersion,
                    FwVersion = info.FwVersion,
                    BuildDate = info.BuildDate,
                    BuildTime = info.BuildTime,
                    ChipUid = string.IsNullOrWhiteSpace(info.ChipUid) ? "--" : info.ChipUid,
                    IsOnline = true,
                    StatusBadge = "正常在线"
                });
            }

            VersionStatusText = $"✅ 节点[{info.NodeId} - {info.NodeName}]版本应答: 硬件 {info.HwVersion}, 固件 {info.FwVersion}, UID: {info.ChipUid}";
            AddLog("INFO", "版本看板", VersionStatusText);
        });
    }


    private void OnCalibAckReceived(CalibAckFeedback ack)

    {

        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            CalibStatusText = $"{ack.StatusText} [{ack.CalibTypeName} - {ack.NodeName}]";

            AddLog("INFO", "标定应答", $"{CalibStatusText} (ErrCode: 0x{ack.ErrCode:X4})");

        });

    }



    private void OnParamAckReceived(ParamAckFeedback ack)

    {

        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            if (ack.ParamId == ProtocolConstants.ParamIdTelemetryPeriod)

            {

                TelemetryPeriodMs = ack.ParamVal;

            }

            else if (ack.ParamId == ProtocolConstants.ParamIdTelemetryMode)

            {

                if (ack.ParamVal == 1)

                {

                    SelectedTelemetryMode = 0;

                    IsViewRawData = false;

                    IsViewActualData = true;

                    IsViewAlternating = false;

                    foreach (var j in Joints) j.IsRawViewMode = false;

                    CurrentDataModeSummary = "当前数据流: 实际物理数据 (角度°/接触力N/电流mA)";

                }

                else if (ack.ParamVal == 2)

                {

                    SelectedTelemetryMode = 1;

                    IsViewActualData = false;

                    IsViewRawData = true;

                    IsViewAlternating = false;

                    foreach (var j in Joints) j.IsRawViewMode = true;

                    CurrentDataModeSummary = "当前数据流: 科研调试原始裸数据 (霍尔cts/裸ADC/脉冲)";

                }

                else if (ack.ParamVal == 3)

                {

                    // 底层模式 3 (双流交替上报) 用于支撑后台同时持续采集物理数据与科研原始数据，
                    // 不覆盖上位机当前选择的 UI 数据视图模式 (IsViewRawData / IsViewActualData)

                    IsViewAlternating = true;

                }

            }

            else if (ack.ParamId == ProtocolConstants.ParamIdCommTimeoutLimit)

            {

                CommTimeoutLimitMs = ack.ParamVal;

            }

            else if (ack.ParamId == ProtocolConstants.ParamIdTimeoutPolicy)

            {

                SelectedTimeoutPolicy = ack.ParamVal != 0 ? 1 : 0;

            }

            else if (ack.ParamId == ProtocolConstants.ParamIdStrainFaultPolicy)
            {
                SelectedStrainFaultPolicy = ack.ParamVal != 0 ? 1 : 0;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendLimitMin)
            {
                BendLimitMin = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendLimitMax)
            {
                BendLimitMax = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdWaveLimitMin)
            {
                WaveLimitMin = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdWaveLimitMax)
            {
                WaveLimitMax = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendMaxVel)
            {
                BendMaxVelocity = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdWavePidKp)
            {
                WavePidKp = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdForceLimitAll)
            {
                ForceLimitAll = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdForceKpAll)
            {
                ForceKpAll = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdForceSensAll)
            {
                ForceSensAll = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdStrainZeroOffset)
            {
                StrainZeroOffset = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdStrainScale)
            {
                StrainScaleFactor = ack.ParamVal;
            }
            else if (ack.ParamId >= ProtocolConstants.ParamIdStrainCalibJ1S1 && ack.ParamId <= ProtocolConstants.ParamIdStrainCalibJ3S2)
            {
                int baseAdc = ack.ParamVal & 0xFFFF;
                int dacVal  = (ack.ParamVal >> 16) & 0xFFFF;
                int chIdx   = ack.ParamId - ProtocolConstants.ParamIdStrainCalibJ1S1;
                if (chIdx >= 0 && chIdx < 6)
                {
                    StrainBaselineAdc[chIdx] = baseAdc;
                    if ((chIdx % 2) == 0) StrainTareOffsetsS1[chIdx / 2] = 0;
                    else                  StrainTareOffsetsS2[chIdx / 2] = 0;
                }
                UpdateStrainBaselineStats();

                string calibSummary = $"DAC: {dacVal} | 基准ADC: {baseAdc} ct";
                switch (ack.ParamId)
                {
                    case ProtocolConstants.ParamIdStrainCalibJ1S1: StrainCalibJ1S1Text = calibSummary; break;
                    case ProtocolConstants.ParamIdStrainCalibJ1S2: StrainCalibJ1S2Text = calibSummary; break;
                    case ProtocolConstants.ParamIdStrainCalibJ2S1: StrainCalibJ2S1Text = calibSummary; break;
                    case ProtocolConstants.ParamIdStrainCalibJ2S2: StrainCalibJ2S2Text = calibSummary; break;
                    case ProtocolConstants.ParamIdStrainCalibJ3S1: StrainCalibJ3S1Text = calibSummary; break;
                    case ProtocolConstants.ParamIdStrainCalibJ3S2: StrainCalibJ3S2Text = calibSummary; break;
                }
                ParamStatusText = $"{ack.StatusText} [{ack.ParamName}: {calibSummary}]";
                AddLog("INFO", "应变片标定", ParamStatusText);
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdHallZeroJ1)
            {
                HallZeroJ1 = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdHallZeroJ2)
            {
                HallZeroJ2 = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdHallZeroJ3)
            {
                HallZeroJ3 = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdHallZeroJ4)
            {
                HallZeroJ4 = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdHallZeroJ5)
            {
                HallZeroJ5 = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdFilterAlphaWave)
            {
                FilterAlphaWave = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdFilterAlphaKth)
            {
                FilterAlphaKth = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdFilterAlphaTemp)
            {
                FilterAlphaTemp = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdFilterEkfQ)
            {
                FilterEkfQ = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdFilterEkfR)
            {
                FilterEkfR = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgStatus)
            {
                uint st = unchecked((uint)ack.ParamVal);
                bool valid = (st & 0x01U) != 0;
                bool fromFlash = (st & 0x02U) != 0;
                bool dirty = (st & 0x04U) != 0;
                int devId = (int)((st >> 8) & 0xFFU);
                if (!valid)
                {
                    BendCfgStatusText = $"{GetBendCfgTargetLabel()} 未响应 (请确认该板在线且已烧录统一固件 low_finger_bend)";
                }
                else
                {
                    string src = fromFlash ? "已从 Flash 第63页加载" : "出厂默认预设(未固化)";
                    string dirtyStr = dirty ? " | 有未重启生效项" : "";
                    BendCfgStatusText = $"在线 ID={devId} | {src}{dirtyStr}";
                }
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgNewCanId)
            {
                if (ack.ParamVal >= 1 && ack.ParamVal <= 31) BendCfgNewCanId = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgPhiEOffset)
            {
                BendCfgPhiEOffset = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgFluxP)
            {
                BendCfgFluxP = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgFluxI)
            {
                BendCfgFluxI = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgTorqueP)
            {
                BendCfgTorqueP = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgTorqueI)
            {
                BendCfgTorqueI = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgStrainR)
            {
                BendCfgStrainR = (float)Math.Round(BitConverter.Int32BitsToSingle(ack.ParamVal), 2);
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgStrainR1)
            {
                BendCfgStrainR1 = (float)Math.Round(BitConverter.Int32BitsToSingle(ack.ParamVal), 2);
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendCfgStrainR2)
            {
                BendCfgStrainR2 = (float)Math.Round(BitConverter.Int32BitsToSingle(ack.ParamVal), 2);
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendUidScan)
            {
                _uidScanCountAck = ack.ParamVal;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendUidSelectIdx)
            {
                _uidTmpCanId = (ack.ParamVal >> 8) & 0xFF;
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendUidWord0)
            {
                _uidTmpW0 = unchecked((uint)ack.ParamVal);
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendUidWord1)
            {
                _uidTmpW1 = unchecked((uint)ack.ParamVal);
                return;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdBendUidWord2)
            {
                _uidTmpW2 = unchecked((uint)ack.ParamVal);
                return;
            }



            ParamStatusText = $"{ack.StatusText} [{ack.ParamName} = {ack.ParamVal}]";

            AddLog("INFO", "参数交互", ParamStatusText);

        });

    }



    public void Dispose()

    {

        _worker.FaultListReceived -= OnMultiFaultReportReceived;

        SaveLastPoseToFile();

        SaveJointLimitsToFile();

        _motionCts?.Cancel();

        _motionCts?.Dispose();
        _interactiveCts?.Cancel();
        _interactiveCts?.Dispose();

        StopAutoBend();

        StopSequence();

        try

        {

            if (IsConnected && SysStateRaw == 0x01)

            {

                // 上位机退出关闭时，若处于使能状态，主动下发一次卸力停机帧，确保硬件平稳卸力静止

                _worker.PostSysCtrl(ProtocolConstants.SysCtrlDisable, ProtocolConstants.JointMaskAll);

                Thread.Sleep(50);

            }

        }

        catch { }

        _worker.Dispose();

    }


    [RelayCommand]
    public void ToggleDataRecording()
    {
        if (!IsRecordingData)
        {
            RecordingManager.StartRecording();
            IsRecordingData = true;
            RecordButtonText = "⏹ 停止并保存";
            RecordingStatusText = "🔴 正在录制...";
            AddLog("INFO", "数据录制", "已启动传感器数据区间录制...");
        }
        else
        {
            RecordingManager.StopRecording();
            IsRecordingData = false;
            RecordButtonText = "⏺ 开始记录";
            RecordingStatusText = "⚪ 录制已结束";
            AddLog("INFO", "数据录制", $"录制结束，共采集 {RecordingManager.RecordedFrameCount} 帧数据，正在弹出保存窗口...");
            ExportAllSensorDataSeparately(sessionOnly: true);
        }
    }

    [RelayCommand]
    public void ExportAllSensorDataSeparately(bool sessionOnly = false)
    {
        try
        {
            var dlg = new Microsoft.Win32.OpenFolderDialog
            {
                Title = "选择传感器数据分别导出保存目录",
                InitialDirectory = Environment.GetFolderPath(Environment.SpecialFolder.Desktop)
            };

            if (dlg.ShowDialog() == true)
            {
                string targetDir = dlg.FolderName;
                bool isRaw = IsViewRawData;
                var files = RecordingManager.ExportSeparateFiles(targetDir, isRaw, sessionOnly);
                string modeText = isRaw ? "科研原始数据" : "实际物理数据";
                DataSaveSummaryText = $"已成功分别保存 4 个{modeText}文件至: {targetDir}";
                AddLog("INFO", "数据保存", $"已成功保存应变片/磁编码/温度/误差四类文件至: {targetDir}");
                System.Windows.MessageBox.Show($"成功导出 4 类传感器独立 CSV 文件 (模式: {modeText}):\n\n1. 应变片数据\n2. 磁编码数据\n3. 温度数据\n4. 跟踪误差数据\n\n目录: {targetDir}", "传感器数据保存成功", System.Windows.MessageBoxButton.OK, System.Windows.MessageBoxImage.Information);
            }
        }
        catch (Exception ex)
        {
            AddLog("ERROR", "数据保存", $"导出数据失败: {ex.Message}");
        }
    }

    [RelayCommand]
    public void ExportSingleSensorData(string? sensorType)
    {
        try
        {
            string sType = string.IsNullOrWhiteSpace(sensorType) ? "strain" : sensorType;
            string sName = sType switch
            {
                "strain" => "应变片",
                "mag" or "magencoder" => "磁编码",
                "temp" or "temperature" => "温度",
                _ => "跟踪误差"
            };

            bool isRaw = IsViewRawData;
            string modeText = isRaw ? "科研原始" : "实际物理";

            var dlg = new Microsoft.Win32.SaveFileDialog
            {
                Title = $"导出{sName}传感器数据 ({modeText})",
                Filter = "CSV 文件 (*.csv)|*.csv",
                FileName = $"{sName}_{modeText}_{DateTime.Now:yyyyMMdd_HHmmss}.csv",
                DefaultExt = ".csv"
            };

            if (dlg.ShowDialog() == true)
            {
                string dir = System.IO.Path.GetDirectoryName(dlg.FileName) ?? "";
                string savedPath = RecordingManager.ExportSingleSensor(dir, sType, isRaw, sessionOnly: false);
                if (!string.Equals(savedPath, dlg.FileName, StringComparison.OrdinalIgnoreCase))
                {
                    if (System.IO.File.Exists(dlg.FileName)) System.IO.File.Delete(dlg.FileName);
                    System.IO.File.Move(savedPath, dlg.FileName);
                }
                AddLog("INFO", "数据保存", $"已保存{sName}数据至: {dlg.FileName}");
                System.Windows.MessageBox.Show($"成功导出{sName}数据文件:\n{dlg.FileName}", "保存成功", System.Windows.MessageBoxButton.OK, System.Windows.MessageBoxImage.Information);
            }
        }
        catch (Exception ex)
        {
            AddLog("ERROR", "数据保存", $"导出数据失败: {ex.Message}");
        }
    }

}
