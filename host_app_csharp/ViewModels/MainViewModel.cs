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

    private bool _isInterpolationEnabled = false; // 开启多关节协同时间同步S型插补，保证各轴同步并抑制机械冲击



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

        if (SaveForceToFlash)
        {
            _worker.PostParamWrite(ProtocolConstants.ParamIdSaveToFlash, 1);
        }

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
                        double clamped = Math.Clamp(angles[i], Joints[i].MinAngle, Joints[i].MaxAngle);
                        Joints[i].TargetAngleDeg = clamped;
                        Joints[i].CurrentAngleDeg = clamped;
                        Joints[i].InterpolatedAngleDeg = clamped;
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

                            if (!Joints[i].IsWaveJoint && limits[i].InPositionTolerance < 2.0)

                            {

                                Joints[i].InPositionToleranceDeg = 3.0;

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

            joint.MaxVelocityDegS = 45.0;

            joint.MaxAccelerationDegS2 = 90.0;

            joint.InPositionToleranceDeg = joint.IsWaveJoint ? 2.5 : 3.0;

        }

        SaveJointLimitsToFile();

        AddLog("CMD", "运动限速", "已将所有 5 关节运动限速与到位门限重置为默认值 (弯曲±3.0°, 侧摆±2.5°)");

    }



    public MainViewModel()

    {

        // 1. 初始化 5 关节模型 (0..2 弯曲, 3..4 侧摆)

        // 弯曲关节机械结构死区与到位门限设为 ±3.0°，侧摆设为 ±2.5°

        Joints.Add(new JointState { Index = 0, Name = "J1 弯曲手指 1", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 3.0 });

        Joints.Add(new JointState { Index = 1, Name = "J2 弯曲手指 2", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 3.0 });

        Joints.Add(new JointState { Index = 2, Name = "J3 弯曲手指 3", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 3.0 });

        Joints.Add(new JointState { Index = 3, Name = "J4 侧摆手指 4", IsWaveJoint = true, TargetAngleDeg = 0, InPositionToleranceDeg = 2.5 });

        Joints.Add(new JointState { Index = 4, Name = "J5 侧摆手指 5", IsWaveJoint = true, TargetAngleDeg = 0, InPositionToleranceDeg = 2.5 });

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

                    if (Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg) > joint.InPositionToleranceDeg)

                    {

                        joint.IsReached = false;

                        _jointInTolTimestamps[joint.Index] = 0;

                        IsAllJointsReached = false;

                        MotionSummaryText = "正在运动跟踪...";

                    }



                    if (!IsAutoBending && !IsRunningSequence)

                    {

                        // 仅在连接正常、设备无故障且当前关节处于闭环使能状态时才向底层硬件同步目标

                        if (!IsConnected || (SysStateRaw == 0xFF && !IsFaultMaskEnabled))

                        {

                            return;

                        }



                        if (AutoEnableOnTargetChange && (!joint.IsJointEnabled || SysStateRaw == 0x00))
                        {
                            joint.IsJointEnabled = true;
                            _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, (byte)(1 << joint.Index));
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



        // 3. 初始化 8 步动作序列表格 (默认配置常用手势过渡，35° 适配当前 -45°~+45° 弯曲限位)

        for (int i = 1; i <= 8; i++)

        {

            double initAngle = (i % 2 == 1) ? 35.0 : 0.0;

            SequenceSteps.Add(new ActionStep

            {

                StepIndex = i,

                AngleJ1 = initAngle,

                AngleJ2 = initAngle,

                AngleJ3 = initAngle,

                AngleJ4 = 0,

                AngleJ5 = 0,
                MidJ1 = (i % 2 == 1) ? 20.0 : 0.0,
                MidJ2 = (i % 2 == 1) ? 20.0 : 0.0,
                MidJ3 = (i % 2 == 1) ? 20.0 : 0.0,

                Speed = 100,

                DelayMs = 1200

            });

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

            // 连接建立后自动读取下位机全套参数与霍尔绝对零位偏置，同步界面显示
            Task.Run(async () =>
            {
                await Task.Delay(300);
                ReadAllParams();
            });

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

                bool isRecentEnable = (Environment.TickCount64 - _lastEnableCommandTimestamp < 600);

                if (fb.SysStateRaw == 0xFF)

                {

                    if (!IsFaultMaskEnabled)

                    {

                        for (int i = 0; i < Joints.Count; i++)

                        {

                            if (Joints[i].IsJointEnabled) Joints[i].IsJointEnabled = false;

                        }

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
                                Joints[i].MagEncoderAngleDeg = (-diff / 65536.0) * 360.0; /* Bend direction inverted */
                            }
                            else
                            {
                                if (_isMagZeroCalibrated[i])
                                {
                                    short rawWave = unchecked((short)fb.MagEncodersRaw[i]);
                                    short zeroWave = (short)_calibMagRawOffsets[i];
                                    Joints[i].MagEncoderAngleDeg = (rawWave - zeroWave) / 100.0;
                                }
                                else
                                {
                                    Joints[i].MagEncoderAngleDeg = fb.MagEncodersDeg[i];
                                }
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

                                // 关键：应变片的力计算使用去皮后的真实计数值与配置的标定系数 Scale 计算
                                short effS1 = (short)(fb.Strain1[i] - StrainTareOffsetsS1[i]);
                                short effS2 = (short)(fb.Strain2[i] - StrainTareOffsetsS2[i]);
                                double scale = Math.Max(0.0001, StrainScaleFactor * 0.0001);
                                double fVal = Math.Round(Math.Max(Math.Abs(effS1), Math.Abs(effS2)) * scale, 3);

                                fb.ForcesN[i] = fVal;
                                fb.Strain1[i] = effS1;
                                fb.Strain2[i] = effS2;
                                Joints[i].Strain1 = effS1;
                                Joints[i].Strain2 = effS2;
                                Joints[i].ForceN = fVal;
                                fb.IsContacted[i] = fVal >= (ForceSensAll * 0.001);
                                Joints[i].IsContacted = fb.IsContacted[i];

                                // 同步第二阶段 (指中蜷缩) 状态与当前实际角度
                                bool isStage2 = (fb.StageMask & (1 << i)) != 0;
                                Joints[i].IsStage2Active = isStage2;
                                if (isStage2)
                                {
                                    Joints[i].MidCurrentAngleDeg = Joints[i].MidTargetAngleDeg;
                                }
                                else
                                {
                                    Joints[i].MidCurrentAngleDeg = 0.0;
                                }
                            }



                            // 处于未使能/泄力状态或首次连接时：目标角度与插补角度实时跟随当前实测物理角度，确保点使能瞬间零误差原地保持

                            if (firstSync || !Joints[i].IsJointEnabled)

                            {
                                double clampedFb = Math.Clamp(fb.AnglesDeg[i], Joints[i].MinAngle, Joints[i].MaxAngle);
                                Joints[i].TargetAngleDeg = clampedFb;
                                Joints[i].InterpolatedAngleDeg = clampedFb;
                                Joints[i].CurrentVelocityDegS = 0.0;
                                Joints[i].IsReached = true;
                                Joints[i].TrackingErrorDeg = 0.0;
                                _jointInTolTimestamps[i] = Environment.TickCount64;
                                _lastCoordinatedTargets[i] = clampedFb;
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

            bool isSystemLocked = (SysStateRaw == 0xFF && !IsFaultMaskEnabled);
            if (!joint.IsJointEnabled || SysStateRaw == 0x00 || isSystemLocked)

            {

                // 未使能或故障停机时，不作为运动跟踪中判断

                joint.IsReached = true;

                joint.TrackingErrorDeg = 0.0;

                _jointInTolTimestamps[i] = 0;

                continue;

            }



            double error = Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg);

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
            double exitTol = Math.Max(5.0, joint.InPositionToleranceDeg);
            double effectiveTol = joint.IsReached ? exitTol : joint.InPositionToleranceDeg;

            if (error <= effectiveTol)

            {

                if (_jointInTolTimestamps[i] == 0)

                {

                    _jointInTolTimestamps[i] = now;

                }



                // 在容差区间内连续稳定维持 >= 60ms (消除高速飞跃目标点时的瞬间误判)，判定为稳态到位

                if (now - _jointInTolTimestamps[i] >= 60)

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

        return Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg) <= tol && joint.IsReached;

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
                    angle = Math.Clamp(angle, Joints[i].MinAngle, Joints[i].MaxAngle);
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



                StepMotionInterpolation(dt);



                await Task.Delay(25, token); // 40Hz 定频更新

            }

        }, token);

    }



    private void StepMotionInterpolation(double dt)

    {

        if (!IsConnected)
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



            if (!IsInterpolationEnabled)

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

                            targetPos[i] = Math.Clamp(joint.TargetAngleDeg, joint.MinAngle, joint.MaxAngle);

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

                for (int i = 0; i < 5; i++)
                {
                    if (i < Joints.Count)
                    {
                        var joint = Joints[i];
                        if (joint.IsJointEnabled)
                        {
                            if (_coordinatedPlanner.IsCompleted)
                            {
                                // 协同规划总时间到达：平滑对齐最终期望目标并归零速度
                                joint.InterpolatedAngleDeg = targetPos[i];
                                joint.CurrentVelocityDegS = 0.0;
                                double errToFinal = Math.Abs(targetPos[i] - joint.CurrentAngleDeg);
                                _jointTrajectoryDone[i] = (errToFinal <= joint.InPositionToleranceDeg);
                            }
                            else
                            {
                                // 协同插补进行中：严格按主导轴时间归一化五次多项式同步步进，所有活动关节严格同起同停
                                joint.InterpolatedAngleDeg = nextPositions[i];
                                joint.CurrentVelocityDegS = nextVelocities[i];
                                _jointTrajectoryDone[i] = false;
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

        AddLog("WARN", "控制指令", "下发【整机失能卸力 (All Disable)】命令 (SysState=0x00, 电机进入高阻态卸力，全部关节可被外力自由拨动)");

    }



    [RelayCommand]

    private void EnableJoint(JointState? joint)

    {

        if (joint == null || !IsConnected) return;
        if (SysStateRaw == 0xFF && !IsFaultMaskEnabled)
        {
            AddLog("WARN", "安全保护", $"系统处于保护锁死态 (0xFF)，如需调试单个手指，请先开启【故障码屏蔽调试模式】");
            return;
        }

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



    [RelayCommand]
    
    partial void OnIsFaultMaskEnabledChanged(bool value)
    {
        ApplyFaultMaskOverride(value);

        // 调试模式下侧摆关节 (J4, J5) 允许扩展至 -20.0° 限位以供极限调试
        for (int i = 3; i < 5 && i < Joints.Count; i++)
        {
            Joints[i].CustomMinAngle = value ? -20.0 : 0.0;
        }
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
        _clearedNonFatalFaultCodes.Clear();
        ActiveFaults.Clear();
        UpdateFaultCounters();
        AddLog("CMD", "控制指令", "下发【全量系统故障复位 (Clear Fault)】命令 (SysState=0x02)");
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
        UpdateFaultCounters();
        AddLog("CMD", "安全保护", $"已针对非严重故障 [{item.CodeHex}] {item.Name} 执行清除放行，手部转动恢复正常");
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
        AddLog("CMD", "故障诊断", "已向主控发送多故障并发列表查询指令 (CMD_FAULT_LIST_REPORT = 0x13)");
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
        CoolingStatusText = report.DerateActive ? "⚠️ 散热部件故障 (风扇/水冷回路异常)" : "散热系统正常 (风扇/水冷回路正常)";

        var currentKeys = new HashSet<(ushort Code, byte JointId)>();
        foreach (var f in report.Faults)
        {
            if (f.Code == 0) continue;
            currentKeys.Add((f.Code, f.JointId));

            var existing = ActiveFaults.FirstOrDefault(x => x.Code == f.Code && x.JointId == f.JointId);
            if (existing != null)
            {
                if (_clearedNonFatalFaultCodes.Contains(f.Code) && !existing.IsFatal)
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
                if (_clearedNonFatalFaultCodes.Contains(f.Code) && !item.IsFatal)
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

        // 移除下位机已恢复不再上报的故障 (若实时遥测字中仍锁存该故障，以锁存为准不予移除，防止刷新时误清空)
        for (int i = ActiveFaults.Count - 1; i >= 0; i--)
        {
            var f = ActiveFaults[i];
            if (!currentKeys.Contains((f.Code, f.JointId)))
            {
                bool stillInTelemetry = false;
                if (LatestFeedback != null && LatestFeedback.HasFault)
                {
                    if (f.Code == ProtocolConstants.FaultMotorStallOverload && f.JointId >= 1 && f.JointId <= 5)
                    {
                        stillInTelemetry = (LatestFeedback.ErrCode & (1 << (1 + f.JointId))) != 0;
                    }
                    else if (f.Code == ProtocolConstants.FaultStrainOpenShort)
                    {
                        stillInTelemetry = LatestFeedback.IsStrainSensorFault;
                    }
                    else if (f.Code == ProtocolConstants.ErrCoolingSysFault)
                    {
                        stillInTelemetry = LatestFeedback.IsOverTemperature;
                    }
                    else if (f.Code == ProtocolConstants.ErrHwEmergencyStop)
                    {
                        stillInTelemetry = LatestFeedback.IsEstopActive;
                    }
                    else if (f.Code == ProtocolConstants.FaultJointPosOverlimit)
                    {
                        stillInTelemetry = LatestFeedback.IsTargetOutOfRange;
                    }
                    else if (f.Code == ProtocolConstants.FaultBusVoltageAbnormal)
                    {
                        stillInTelemetry = LatestFeedback.IsBusOverVoltage || LatestFeedback.IsBusUnderVoltage;
                    }
                }

                if (!stillInTelemetry)
                {
                    ActiveFaults.RemoveAt(i);
                }
            }
        }

        UpdateFaultCounters();
    }

    private FaultItemModel CreateFaultItem(ushort code, byte level, byte jointId, uint timestamp)
    {
        byte jNum = (byte)(jointId >= 0x10 ? (jointId >> 4) : jointId);
        byte subCh = (byte)(jointId >= 0x10 ? (jointId & 0x0F) : 0);

        string targetStr = "整机/主控";
        if (jNum > 0)
        {
            if (subCh == 1)
                targetStr = $"关节 J{jNum}-S1 (主受力)";
            else if (subCh == 2)
                targetStr = $"关节 J{jNum}-S2 (副偏载)";
            else
                targetStr = $"关节 J{jNum}";
        }

        var item = new FaultItemModel
        {
            Code = code,
            CodeHex = $"0x{code:X4}",
            JointId = jointId,
            TargetJoint = targetStr,
            TriggerTime = DateTime.Now
        };

        switch (code)
        {
            case ProtocolConstants.FaultHallOpenCircuit:

                item.RequirementId = "FRSAF004";
                item.Name = $"J{jointId} 霍尔传感器断线/采样跳变异常";
                item.Category = "传感器故障";
                item.Level = "严重致命 (P0)";
                item.LevelBadgeBg = "#FEE2E2";
                item.LevelBadgeFg = "#DC2626";
                item.IsFatal = true;
                item.IsClearable = true;
                item.ActionTaken = $"已切断 J{jointId} 驱动输出，其余健康关节正常运转";
                item.Description = "实时监测霍尔编码器信号，出现信号丢失、数据跳变异常立即保护";
                break;

            case ProtocolConstants.FaultJointPosOverlimit:
                item.RequirementId = "FRSAF008";
                item.Name = jointId > 0 ? $"J{jointId} 关节软限位超程报警" : "整机/关节目标位置超限";
                item.Category = "运动限位保护";
                item.Level = "严重致命 (P0)";
                item.LevelBadgeBg = "#FEE2E2";
                item.LevelBadgeFg = "#DC2626";
                item.IsFatal = true;
                item.IsClearable = true;
                item.ActionTaken = jointId > 0 ? $"已限制 J{jointId} 驱动输出，退回安全限位内可恢复" : "拒绝超限控制指令，维持当前姿态";
                item.Description = "目标控制角度超出设定的安全运动限位区间";
                break;

            case ProtocolConstants.FaultHallZeroOffset:
                item.RequirementId = "FRSAF004";
                item.Name = $"J{jointId} 霍尔零点偏移超限";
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
                string sideDesc = subCh == 1 ? $"J{jNum}-S1 主受力应变片 (指腹)" :
                                  subCh == 2 ? $"J{jNum}-S2 副偏载应变片 (指侧)" :
                                  (jNum > 0 ? $"J{jNum} 应变片" : "应变片");
                item.Name = $"{sideDesc}断线/短路";
                item.Category = "力传感故障";
                item.Level = "非严重故障 (P1)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = SelectedStrainFaultPolicy == 1 ? "保持当前顺应力控继续运行" : "已退出顺应力控模式，退回位置控制";
                item.Description = $"监测到 {sideDesc} 采集通道异常，电桥断路或轨饱和";
                break;

            case ProtocolConstants.FaultStrainZeroDrift:
            case ProtocolConstants.ErrStrainSaturate:
                item.RequirementId = "FRSAF005";
                string sideDescSat = subCh == 1 ? $"J{jNum}-S1 (指腹)" :
                                     subCh == 2 ? $"J{jNum}-S2 (指侧)" :
                                     $"J{jNum}";
                item.Name = $"{sideDescSat} 应变片采集饱和/零点漂移";
                item.Category = "力传感警告";
                item.Level = "非严重告警 (P2)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "力控数据饱和滤波限制，可清除非严重限制恢复转动";
                item.Description = $"监测到 {sideDescSat} 采样溢出或零位漂移，识别力传感异常";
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
                item.IsClearable = false;
                item.ActionTaken = "硬件过流切断PWM输出，系统故障保护锁死";
                item.Description = "过流保护瞬时停机，必须排查堵转卡死后全量复位";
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
        // 遥测状态持久同步与自愈机制：
        // 当底层遥测字指示故障时，确保纳入 ActiveFaults 并持久显示；
        // 当底层监控到恢复并上报正常 (Bit=0)，或收到清错指令后，上位机再安全解除
        void EnsureFault(ushort code, byte level, byte jointId, string reqId, bool condition)
        {
            var existing = ActiveFaults.FirstOrDefault(x => x.Code == code && x.JointId == jointId);
            if (condition)
            {
                if (existing == null)
                {
                    var item = CreateFaultItem(code, level, jointId, (uint)Environment.TickCount);
                    if (_clearedNonFatalFaultCodes.Contains(code) && !item.IsFatal)
                    {
                        item.IsCleared = true;
                        item.StatusText = "🟡 已清除非严重限制 (手转动已放行，保留错误码)";
                        item.StatusColor = "#D97706";
                    }
                    ActiveFaults.Add(item);
                    UpdateFaultCounters();
                }
            }
            else
            {
                if (existing != null)
                {
                    ActiveFaults.Remove(existing);
                    UpdateFaultCounters();
                }
            }
        }

        // 1. 关节堵转过流 (J1~J5)
        EnsureFault(ProtocolConstants.FaultMotorStallOverload, 0, 1, "FRSAF008", fb.IsJoint0OverCurrent);
        EnsureFault(ProtocolConstants.FaultMotorStallOverload, 0, 2, "FRSAF008", fb.IsJoint1OverCurrent);
        EnsureFault(ProtocolConstants.FaultMotorStallOverload, 0, 3, "FRSAF008", fb.IsJoint2OverCurrent);
        EnsureFault(ProtocolConstants.FaultMotorStallOverload, 0, 4, "FRSAF008", fb.IsJoint3OverCurrent);
        EnsureFault(ProtocolConstants.FaultMotorStallOverload, 0, 5, "FRSAF008", fb.IsJoint4OverCurrent);

        // 2. 应变片传感器故障
        EnsureFault(ProtocolConstants.FaultStrainOpenShort, 1, 0, "FRSAF005", fb.IsStrainSensorFault);

        // 3. 散热/超温故障
        EnsureFault(ProtocolConstants.ErrCoolingSysFault, 1, 0, "FRSAF006", fb.IsOverTemperature);

        // 4. 急停锁止保护
        EnsureFault(ProtocolConstants.ErrHwEmergencyStop, 0, 0, "FRSAF007", fb.IsEstopActive);

        // 5. 目标超出限位
        EnsureFault(ProtocolConstants.FaultJointPosOverlimit, 0, 0, "FRSAF008", fb.IsTargetOutOfRange);

        // 6. 母线电压异常
        EnsureFault(ProtocolConstants.FaultBusVoltageAbnormal, 1, 0, "FRSAF008", fb.IsBusOverVoltage || fb.IsBusUnderVoltage);

        // 7. USB 离线超时
        EnsureFault(ProtocolConstants.ErrUsbTimeout, 1, 0, "FRSAF007", fb.IsUsbTimeout);
    }

    private void UpdateFaultCounters()
    {
        ActiveFaultCount = ActiveFaults.Count;
        FatalFaultCount = ActiveFaults.Count(x => x.IsFatal);
        WarningFaultCount = ActiveFaults.Count(x => !x.IsFatal && !x.IsCleared);

        if (ActiveFaultCount == 0)
        {
            if (LatestFeedback != null && LatestFeedback.HasFault)
            {
                FaultOverviewSummary = $"检测到底层遥测报警 [{LatestFeedback.ErrCodeHex}]，系统处于故障保护中！";
            }
            else
            {
                FaultOverviewSummary = "系统运行正常，无活跃故障";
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

        string modeDesc = (mode == ProtocolConstants.StopModeFast) ? "快速停机" : "减速平稳停机";

        AddLog("ERROR", "系统急停", $"🚨 触发急停 (E-STOP)！已下发【{modeDesc}】控制指令，所有关节立即停止并进入锁死保持！");

    }



    private void CalibrateJointMagZero(int i)
    {
        if (i < 0 || i >= Joints.Count) return;

        if (i < 3)
        {
            ushort rawVal = (LatestFeedback != null && i < LatestFeedback.MagEncodersRaw.Length)
                ? LatestFeedback.MagEncodersRaw[i]
                : (LatestRawDebug != null && i < LatestRawDebug.RawHall.Length ? LatestRawDebug.RawHall[i] : (ushort)0);
            double unwrapped = (rawVal > 32768) ? (rawVal - 65536.0) : rawVal;
            _unwrappedMagCounts[i] = unwrapped;
            _prevMagRawSample[i] = rawVal;
            _magUnwrapInited[i] = true;
            _calibMagRawOffsets[i] = unwrapped;

            // ʵ�ʱ��� (0��)���Ե�ǰƽչλ����Ϊ0�Ȳ��̻���С��Flash
            ushort flashOffset = rawVal;
            byte paramId = (byte)(ProtocolConstants.ParamIdHallZeroJ1 + i);
            _worker.PostParamWrite(paramId, flashOffset);
            _worker.PostParamWrite(ProtocolConstants.ParamIdSaveToFlash, 1);
        }
        else
        {
            _calibMagRawOffsets[i] = (LatestFeedback != null && i < LatestFeedback.MagEncodersRaw.Length)
                ? LatestFeedback.MagEncodersRaw[i]
                : (LatestRawDebug != null && i < LatestRawDebug.RawHall.Length ? unchecked((short)LatestRawDebug.RawHall[i]) : 0);
        }
        _isMagZeroCalibrated[i] = true;
        Joints[i].TargetAngleDeg = 0;
        Joints[i].InterpolatedAngleDeg = 0;
        Joints[i].CurrentAngleDeg = 0;
        Joints[i].MagEncoderAngleDeg = 0;
    }

    [RelayCommand]

    private void ZeroCalibAll()

    {

        for (int i = 0; i < 5 && i < Joints.Count; i++)
        {
            CalibrateJointMagZero(i);
        }

        _worker.PostZeroCalib(0);

        AddLog("CMD", "标定指令", "下发【全手广播绝对零位标定 (0x00)】命令");

        // 延迟 500ms 重新查询下位机 Flash 零偏参数，同步更新界面数值
        Task.Run(async () =>
        {
            await Task.Delay(500);
            _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ1);
            _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ2);
            _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ3);
            _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ4);
            _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ5);
        });

    }



    [RelayCommand]

    private void ZeroCalibJoint(int index)

    {

        byte nodeId = (byte)(index + 1);

        if (index >= 0 && index < Joints.Count)
        {
            CalibrateJointMagZero(index);
        }

        _worker.PostZeroCalib(nodeId);

        AddLog("CMD", "标定指令", $"下发【关节 J{nodeId} 独立绝对零位标定】命令");

        Task.Run(async () =>
        {
            await Task.Delay(500);
            if (nodeId >= 1 && nodeId <= 5)
            {
                byte paramId = (byte)(ProtocolConstants.ParamIdHallZeroJ1 + (nodeId - 1));
                _worker.PostParamRead(paramId);
            }
        });

    }

    private void CalibrateJointMagLimit140(int i)
    {
        if (i < 0 || i >= Joints.Count) return;

        if (i < 3)
        {
            ushort rawVal = (LatestFeedback != null && i < LatestFeedback.MagEncodersRaw.Length)
                ? LatestFeedback.MagEncodersRaw[i]
                : (LatestRawDebug != null && i < LatestRawDebug.RawHall.Length ? LatestRawDebug.RawHall[i] : (ushort)0);
            double unwrapped = (rawVal > 32768) ? (rawVal - 65536.0) : rawVal;
            _unwrappedMagCounts[i] = unwrapped;
            _prevMagRawSample[i] = rawVal;
            _magUnwrapInited[i] = true;

            const double counts140 = (140.0 / 360.0) * 65536.0;
            double zeroOffset = unwrapped + counts140; /* 140 deg limit with inverted direction */
            _calibMagRawOffsets[i] = zeroOffset;

            ushort flashOffset = (ushort)(((int)Math.Round(rawVal + counts140)) & 0xFFFF);
            byte paramId = (byte)(ProtocolConstants.ParamIdHallZeroJ1 + i);
            _worker.PostParamWrite(paramId, flashOffset);
            _worker.PostParamWrite(ProtocolConstants.ParamIdSaveToFlash, 1);
        }
        else
        {
            _calibMagRawOffsets[i] = (LatestFeedback != null && i < LatestFeedback.MagEncodersRaw.Length)
                ? LatestFeedback.MagEncodersRaw[i]
                : (LatestRawDebug != null && i < LatestRawDebug.RawHall.Length ? unchecked((short)LatestRawDebug.RawHall[i]) : 0);
        }
        _isMagZeroCalibrated[i] = true;
        Joints[i].TargetAngleDeg = 140.0;
        Joints[i].InterpolatedAngleDeg = 140.0;
        Joints[i].CurrentAngleDeg = 140.0;
        Joints[i].MagEncoderAngleDeg = 140.0;
    }

    [RelayCommand]
    private void ZeroCalibJoint140(int index)
    {
        byte nodeId = (byte)(index + 1);
        if (index >= 0 && index < Joints.Count)
        {
            CalibrateJointMagLimit140(index);
        }
        AddLog("CMD", "标定指令", $"下发【关节 J{nodeId} 140° 机械外限位标定并固化 Flash】命令");

        Task.Run(async () =>
        {
            await Task.Delay(500);
            if (nodeId >= 1 && nodeId <= 5)
            {
                byte paramId = (byte)(ProtocolConstants.ParamIdHallZeroJ1 + (nodeId - 1));
                _worker.PostParamRead(paramId);
            }
        });
    }



    [RelayCommand]

    private void ResetAllTargetsToZero()

    {

        if (!IsConnected)

        {

            MessageBox.Show(Application.Current?.MainWindow, "未找到有效设备！\r\n当前灵巧手尚未与上位机建立有效连接，请先连接设备。", "操作提示", MessageBoxButton.OK, MessageBoxImage.Warning);

            return;

        }



        if (SysStateRaw == 0xFF && !IsFaultMaskEnabled)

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



        if ((hasDisabledJoint || SysStateRaw == 0x00) && !IsFaultMaskEnabled)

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



                    if (Application.Current?.Dispatcher != null)

                    {

                        await Application.Current.Dispatcher.InvokeAsync(() =>

                        {

                            for (int i = 0; i < 3; i++) // J1~J3 弯曲

                            {

                                if (AutoBendFingerTarget == 0 || AutoBendFingerTarget == (i + 1))

                                {

                                    Joints[i].TargetAngleDeg = roundedAngle;

                                }

                            }

                        });

                    }



                    if (!IsInterpolationEnabled)

                    {

                        SyncTargetsToWorker();

                    }

                }



                await Task.Delay(25, token); // 40Hz 控制更新节拍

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

                            for (int i = 0; i < Joints.Count; i++)

                            {

                                if (Joints[i].IsJointEnabled && Math.Abs(Joints[i].TargetAngleDeg - Joints[i].CurrentAngleDeg) > Joints[i].InPositionToleranceDeg)

                                {

                                    Joints[i].IsReached = false;

                                }

                            }

                        });

                    }



                    if (!IsInterpolationEnabled)

                    {

                        SyncTargetsToWorker();

                    }

                    else

                    {

                        // 显式触发协同规划，确保 Planner 的 IsCompleted 立即重置为 false，并以统一同步时间基准规划所有关节五次多项式轨迹

                        lock (_plannerLock)

                        {

                            double[] curPos = new double[5];

                            double[] tgtPos = new double[5];

                            double[] maxV = new double[5];

                            double[] maxA = new double[5];

                            for (int i = 0; i < 5 && i < Joints.Count; i++)

                            {

                                var joint = Joints[i];

                                if (joint.IsJointEnabled)

                                {

                                    curPos[i] = joint.InterpolatedAngleDeg;

                                    tgtPos[i] = Math.Clamp(joint.TargetAngleDeg, joint.MinAngle, joint.MaxAngle);

                                    maxV[i] = Math.Max(5.0, joint.MaxVelocityDegS);

                                    maxA[i] = Math.Max(10.0, joint.MaxAccelerationDegS2);

                                }

                                else

                                {

                                    curPos[i] = joint.CurrentAngleDeg;

                                    tgtPos[i] = joint.CurrentAngleDeg;

                                    maxV[i] = 45.0;

                                    maxA[i] = 90.0;

                                }

                                _lastCoordinatedTargets[i] = tgtPos[i];

                            }

                            _coordinatedPlanner.Plan(curPos, tgtPos, maxV, maxA, _currentStepSpeedFactor);

                            _isCoordinatedPlannerInit = true;

                        }



                        // 协同插补模式：等待多关节严格同步运行到达目标姿态 (根据规划时间 + 2.0s 安全余量)

                        double expectedDuration = _coordinatedPlanner.TotalDuration;

                        var waitWatch = Stopwatch.StartNew();

                        while (!_coordinatedPlanner.IsCompleted && !token.IsCancellationRequested)

                        {

                            await Task.Delay(20, token);

                            if (waitWatch.Elapsed.TotalSeconds > Math.Max(10.0, expectedDuration + 2.0)) break;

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

                            var unreachedList = Joints.Where(j => j.IsJointEnabled && !j.IsReached)
                                                      .Select(j => $"{j.Name}(误差:{j.TrackingErrorDeg:F1}°,门限:±{j.InPositionToleranceDeg:F1}°)");
                            string unreachedDetail = string.Join("; ", unreachedList);
                            AddLog("WARN", "动作序列", $"第 {step.StepIndex} 步动作超时 (部分关节未达容差: {unreachedDetail})，自动继续后续步骤");

                            break;

                        }

                        await Task.Delay(25, token);

                    }



                    // 到位后执行该步指定的停留/保压延时

                    if (step.DelayMs > 0 && !token.IsCancellationRequested)

                    {

                        await Task.Delay(step.DelayMs, token);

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

    // 1. 运动参数 (Motion Parameters)
    [ObservableProperty] private int _bendLimitMin = 0;       // 弯曲关节最小限位 (-33.00°)
    [ObservableProperty] private int _bendLimitMax = 14000;        // 弯曲关节最大限位 (75.00°)
    [ObservableProperty] private int _waveLimitMin = 0;       // 侧摆关节最小限位 (-40.00°)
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

    // 2.1 导纳控制参数 (Admittance Parameters)
    [ObservableProperty] private int _forceDampAll = 500;     // 虚拟阻尼 B (0.0001 N·s/deg, 500 = 0.05 N·s/deg)
    [ObservableProperty] private int _forceMassAll = 2000;    // 虚拟质量 M (1e-6 N·s²/deg, 2000 = 0.002 N·s²/deg)
    [ObservableProperty] private bool _admEnable = true;      // 导纳柔顺使能
    [ObservableProperty] private int _admMaxOffsetDeg = 15;   // 最大柔顺退让角 (deg)
    [ObservableProperty] private double _j1AdmOffsetDeg;      // J1 导纳退让角 (deg)
    [ObservableProperty] private double _j2AdmOffsetDeg;      // J2 导纳退让角 (deg)
    [ObservableProperty] private double _j3AdmOffsetDeg;      // J3 导纳退让角 (deg)

    // 3. 应变片标定参数 (Strain Gauge Calibration: 上电 DAC 拉低补偿 + 100 次采样基准值只读显示 & 力标定系数 Scale)
    [ObservableProperty] private int _strainZeroOffset = 2048;   // 兼容旧字段: 应变片零点基线 (count)
    [ObservableProperty] private int _strainScaleFactor = 85;    // 应变片力标定系数 (0.0001 N/ct)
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

    [ObservableProperty] private int _activeFaultCount = 0;

    [ObservableProperty] private int _fatalFaultCount = 0;

    [ObservableProperty] private int _warningFaultCount = 0;

    [ObservableProperty] private string _faultOverviewSummary = "系统运行正常，无活跃故障";

    [ObservableProperty] private bool _isCoolingDerateActive = false;

    [ObservableProperty] private string _derateStatusText = "正常输出 (未限矩)";

    [ObservableProperty] private string _coolingStatusText = "散热系统正常 (风扇/水冷回路正常)";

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

        if (SelectedCalibType == 1) // 霍尔 140° 机械外限位标定
        {
            if (SelectedCalibNode == 0)
            {
                for (int i = 0; i < 3 && i < Joints.Count; i++)
                {
                    CalibrateJointMagLimit140(i);
                }
            }
            else if (SelectedCalibNode >= 1 && SelectedCalibNode <= 3)
            {
                CalibrateJointMagLimit140(SelectedCalibNode - 1);
            }
            CalibStatusText = $"已执行 140° 机械外限位标定并写入 Flash, 目标节点: {SelectedCalibNode}";
            AddLog("INFO", "标定指令", CalibStatusText);
            return;
        }

        byte cType = (byte)(SelectedCalibType == 2 ? ProtocolConstants.CalibTypeStrainTare : ProtocolConstants.CalibTypeHallZero);

        if (cType == ProtocolConstants.CalibTypeHallZero)
        {
            if (SelectedCalibNode == 0)
            {
                for (int i = 0; i < 5 && i < Joints.Count; i++)
                {
                    CalibrateJointMagZero(i);
                }
            }
            else if (SelectedCalibNode >= 1 && SelectedCalibNode <= 5)
            {
                int idx = SelectedCalibNode - 1;
                if (idx < Joints.Count)
                {
                    CalibrateJointMagZero(idx);
                }
            }
        }

        if (cType == ProtocolConstants.CalibTypeStrainTare)
        {
            if (SelectedCalibNode == 0)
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
            }
            else if (SelectedCalibNode >= 1 && SelectedCalibNode <= 3)
            {
                int idx = SelectedCalibNode - 1;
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

        if (cType == ProtocolConstants.CalibTypeHallZero)
        {
            Task.Run(async () =>
            {
                await Task.Delay(500);
                if (SelectedCalibNode == 0)
                {
                    _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ1);
                    _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ2);
                    _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ3);
                    _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ4);
                    _worker.PostParamRead(ProtocolConstants.ParamIdHallZeroJ5);
                }
                else if (SelectedCalibNode >= 1 && SelectedCalibNode <= 5)
                {
                    byte paramId = (byte)(ProtocolConstants.ParamIdHallZeroJ1 + (SelectedCalibNode - 1));
                    _worker.PostParamRead(paramId);
                }
            });
        }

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
        _worker.PostParamRead(ProtocolConstants.ParamIdForceDampAll);
        _worker.PostParamRead(ProtocolConstants.ParamIdForceMassAll);
        _worker.PostParamRead(ProtocolConstants.ParamIdAdmEnable);
        _worker.PostParamRead(ProtocolConstants.ParamIdAdmMaxOffset);

        _worker.PostParamRead(ProtocolConstants.ParamIdStrainScale);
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
        _worker.PostParamWrite(ProtocolConstants.ParamIdForceDampAll, ForceDampAll);
        _worker.PostParamWrite(ProtocolConstants.ParamIdForceMassAll, ForceMassAll);
        _worker.PostParamWrite(ProtocolConstants.ParamIdAdmEnable, AdmEnable ? 1 : 0);
        _worker.PostParamWrite(ProtocolConstants.ParamIdAdmMaxOffset, (int)(AdmMaxOffsetDeg * 100));

        ParamStatusText = $"已下发力控与导纳参数: 限力 {ForceLimitAll}mN, 刚度 {ForceKpAll * 0.01:F2}N/°, 灵敏度 {ForceSensAll}mN, 阻尼 {ForceDampAll * 0.0001:F4}, 质量 {ForceMassAll * 1e-6:F6}, 导纳使能 {AdmEnable}, 最大退让 {AdmMaxOffsetDeg}°";
        AddLog("INFO", "力控参数", ParamStatusText);
    }

    [RelayCommand]
    private void ApplyStrainCalib()
    {
        _worker.PostParamWrite(ProtocolConstants.ParamIdStrainScale, StrainScaleFactor);
        ReadStrainCalibBaselines();

        ParamStatusText = $"已下发应变片力标定系数: {StrainScaleFactor * 0.0001:F4} N/ct (零点基准由每次上电 100 次采样自动标定)";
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

            if (fb.AdmOffsetDeg != null && fb.AdmOffsetDeg.Length >= 3)
            {
                J1AdmOffsetDeg = fb.AdmOffsetDeg[0];
                J2AdmOffsetDeg = fb.AdmOffsetDeg[1];
                J3AdmOffsetDeg = fb.AdmOffsetDeg[2];

                for (int i = 0; i < 3 && i < Joints.Count; i++)
                {
                    Joints[i].AdmOffsetDeg = fb.AdmOffsetDeg[i];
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
            else if (ack.ParamId == ProtocolConstants.ParamIdForceDampAll)
            {
                ForceDampAll = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdForceMassAll)
            {
                ForceMassAll = ack.ParamVal;
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdAdmEnable)
            {
                AdmEnable = (ack.ParamVal != 0);
            }
            else if (ack.ParamId == ProtocolConstants.ParamIdAdmMaxOffset)
            {
                AdmMaxOffsetDeg = (ack.ParamVal >= 100) ? (ack.ParamVal / 100) : ack.ParamVal;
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
