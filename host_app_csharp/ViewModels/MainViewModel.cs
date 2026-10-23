using System;

using System.Collections.ObjectModel;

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

                    for (int i = 0; i < Joints.Count; i++)

                    {

                        Joints[i].MaxVelocityDegS = limits[i].MaxVelocity;

                        Joints[i].MaxAccelerationDegS2 = limits[i].MaxAcceleration;

                        if (limits[i].InPositionTolerance > 0.05)

                        {

                            Joints[i].InPositionToleranceDeg = limits[i].InPositionTolerance;

                        }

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

            joint.InPositionToleranceDeg = joint.IsWaveJoint ? 1.5 : 0.5;

        }

        SaveJointLimitsToFile();

        AddLog("CMD", "运动限速", "已将所有 5 关节运动限速与到位门限重置为默认值 (弯曲±0.5°, 侧摆±1.5°)");

    }



    public MainViewModel()

    {

        // 1. 初始化 5 关节模型 (0..2 弯曲, 3..4 侧摆)

        // 侧摆关节(J4, J5)机械减速精度相对弯曲较低且存在固有齿隙死区，默认到位门限设为 ±1.5°，弯曲关节保持高精度 ±0.5°

        Joints.Add(new JointState { Index = 0, Name = "J1 弯曲手指 1", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 0.5 });

        Joints.Add(new JointState { Index = 1, Name = "J2 弯曲手指 2", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 0.5 });

        Joints.Add(new JointState { Index = 2, Name = "J3 弯曲手指 3", IsWaveJoint = false, TargetAngleDeg = 0, InPositionToleranceDeg = 0.5 });

        Joints.Add(new JointState { Index = 3, Name = "J4 侧摆手指 4", IsWaveJoint = true, TargetAngleDeg = 0, InPositionToleranceDeg = 1.5 });

        Joints.Add(new JointState { Index = 4, Name = "J5 侧摆手指 5", IsWaveJoint = true, TargetAngleDeg = 0, InPositionToleranceDeg = 1.5 });

        // 上电载入历史保存姿态，界面默认保持之前状态，电机全部默认为未使能/泄力状态
        LoadLastPoseFromFile();



        // 2. 初始化底层通信定频工作线程

        _worker = new HandCommunicationWorker();

        _worker.ConnectionChanged += OnConnectionChanged;

        _worker.FeedbackReceived += OnFeedbackReceived;

        _worker.RawDebugReceived += OnRawDebugFeedbackReceived;

        _worker.VersionInfoReceived += OnVersionInfoReceived;

        _worker.CalibAckReceived += OnCalibAckReceived;

        _worker.ParamAckReceived += OnParamAckReceived;

        _worker.LogMessage += msg =>

        {

            AddLog("INFO", "底层通信", msg);

        };



        foreach (var joint in Joints)

        {

            joint.PropertyChanged += (s, e) =>

            {

                if (e.PropertyName == nameof(JointState.TargetAngleDeg))

                {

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

                        if (!IsConnected || SysStateRaw == 0xFF)

                        {

                            return;

                        }



                        if (AutoEnableOnTargetChange && (!joint.IsJointEnabled || SysStateRaw == 0x00))

                        {

                            joint.IsJointEnabled = true;

                            if (SysStateRaw == 0x00)

                            {

                                _worker.PostSysCtrl(ProtocolConstants.SysCtrlEnable, ProtocolConstants.JointMaskAll);

                            }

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



                // 故障保护锁死时，强制切断使能；若处于待机失能且非最近使能过渡期，同步关节为失能

                bool isRecentEnable = (Environment.TickCount64 - _lastEnableCommandTimestamp < 600);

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

                                Joints[i].Strain1 = fb.Strain1[i];

                                Joints[i].Strain2 = fb.Strain2[i];

                                Joints[i].IsContacted = fb.IsContacted[i];

                                Joints[i].ForceN = fb.ForcesN[i];

                            }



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



            double error = Math.Abs(joint.TargetAngleDeg - joint.CurrentAngleDeg);

            joint.TrackingErrorDeg = Math.Round(error, 1);



            // 判断误差是否落入到位容差区间 (默认 ±0.5°)

            if (error <= joint.InPositionToleranceDeg)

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

                    targets[i] = (short)Math.Round(angle * 100.0);

                }

            }

            _worker.SetTargets(targets, ControlMode);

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



                await Task.Delay(25, token).ConfigureAwait(false); // 40Hz 定频更新

            }

        }, token);

    }



    private void StepMotionInterpolation(double dt)

    {

        // 设备未连接、故障保护锁死或处于急停态时不驱动插补

        if (!IsConnected || SysStateRaw == 0xFF)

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



                        if (Math.Abs(targetPos[i] - _lastCoordinatedTargets[i]) > 0.005)

                        {

                            targetChanged = true;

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

                            joint.InterpolatedAngleDeg = nextPositions[i];

                            joint.CurrentVelocityDegS = nextVelocities[i];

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

            _worker.SetTargets(targets, ControlMode);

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

        if (!IsConnected || SysStateRaw == 0xFF)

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

        if (!IsConnected || SysStateRaw == 0xFF)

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



    [RelayCommand]

    private void ClearFault()

    {

        _worker.PostSysCtrl(ProtocolConstants.SysCtrlClearFault);

        AddLog("CMD", "控制指令", "下发【清除系统故障 (Clear Fault)】命令 (SysState=0x02)");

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



                    _ = Application.Current?.Dispatcher?.InvokeAsync(() =>

                    {

                        CurrentSequenceStepIndex = step.StepIndex;

                        _currentStepSpeedFactor = Math.Clamp(step.Speed / 100.0, 0.1, 2.0);

                        Joints[0].TargetAngleDeg = step.AngleJ1;

                        Joints[1].TargetAngleDeg = step.AngleJ2;

                        Joints[2].TargetAngleDeg = step.AngleJ3;

                        Joints[3].TargetAngleDeg = step.AngleJ4;

                        Joints[4].TargetAngleDeg = step.AngleJ5;

                    });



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

                            AddLog("WARN", "动作序列", $"第 {step.StepIndex} 步动作超时 (部分关节未能达到目标容差内)，自动继续后续步骤");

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

        _worker.PostZeroCalibEx((byte)SelectedCalibNode, cType);

        CalibStatusText = $"已下发标定指令: {(cType == 1 ? "应变片去皮Tare" : "霍尔机械标零")}, 目标节点: {SelectedCalibNode}";

        AddLog("INFO", "标定指令", CalibStatusText);

    }



    [RelayCommand]

    private void QuickStrainTareAll()

    {

        _worker.PostZeroCalibEx(0, ProtocolConstants.CalibTypeStrainTare);

        CalibStatusText = "已下发全手指尖应变片在线去皮 (Tare) 标定";

        AddLog("INFO", "标定指令", CalibStatusText);

    }



    [RelayCommand]

    private void ReadAllParams()

    {

        _worker.PostParamRead(ProtocolConstants.ParamIdTelemetryPeriod);

        _worker.PostParamRead(ProtocolConstants.ParamIdTelemetryMode);

        _worker.PostParamRead(ProtocolConstants.ParamIdCommTimeoutLimit);

        _worker.PostParamRead(ProtocolConstants.ParamIdTimeoutPolicy);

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

        _worker.PostVersionQuery();

        VersionStatusText = "已发送固件/硬件版本查询指令 ...";

        AddLog("INFO", "版本查询", VersionStatusText);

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

        Application.Current?.Dispatcher?.InvokeAsync(() =>

        {

            QueryHwVersion = info.HwVersion;

            QueryFwVersion = info.FwVersion;

            QueryDeviceType = info.DeviceTypeName;

            QueryBuildDate = info.BuildDate;

            QueryBuildTime = info.BuildTime;

            VersionStatusText = $"✅ 查询成功: 硬件 {info.HwVersion}, 固件 {info.FwVersion} ({info.BuildDate} {info.BuildTime})";

            AddLog("INFO", "版本信息", VersionStatusText);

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



            ParamStatusText = $"{ack.StatusText} [{ack.ParamName} = {ack.ParamVal}]";

            AddLog("INFO", "参数交互", ParamStatusText);

        });

    }



    public void Dispose()

    {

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
