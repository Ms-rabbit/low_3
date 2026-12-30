using System;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using HandHostApp.Models;

namespace HandHostApp.ViewModels;

public partial class MainViewModel
{
    // =========================================================================
    // 临时电流抓持控制 (先张开到 +20° -> 慢速闭合 -> 滤波电流+防抖 -> 原位指令锁存，不回退松脱)
    // =========================================================================

    private enum CurrentGraspPhase
    {
        Idle = 0,
        PreOpening = 1,
        Settling = 2,
        Closing = 3
    }

    [ObservableProperty] private bool _isCurrentGraspActive = false;
    [ObservableProperty] private int _currentGraspThresholdMa = 80;           // 触发阈值 (mA, ΔI模式下默认 80mA 轻柔触碰即可锁位)
    [ObservableProperty] private int _currentGraspHoldMs = 40;                // 持续防抖时间 (ms, 悬停防抖默认 40ms，快速响应防止过压)
    [ObservableProperty] private double _currentGraspCloseSpeedDegS = 15.0;   // 恒定慢速闭合速度 (°/s)
    [ObservableProperty] private double _currentGraspPreloadDeg = 0.0;        // 触发后额外内压预紧角 (°, 默认 0° 即精确保持触发时刻的指令力矩，不回退)
    [ObservableProperty] private double _currentGraspPreOpenDeg = 20.0;       // 每次抓取前先张开到的预备角度 (+20°)
    [ObservableProperty] private double _currentGraspFilterAlpha = 0.60;      // 电流一阶低通滤波系数 (提高响应速度，减小触碰滞后)
    [ObservableProperty] private double _currentGraspTargetLimitDeg = -80.0;  // 最大允许闭合目标角 (°)
    [ObservableProperty] private bool _currentGraspUsePosErrGuard = false;    // 可选增强判据：同时要求存在跟踪误差或低速
    [ObservableProperty] private bool _currentGraspUseDeltaBaseline = true;   // 自动扣除各指闭合空载摩擦基线电流 (ΔI模式，支持 20~100mA 轻柔抓握)
    [ObservableProperty] private bool _currentGraspDisableOnLatch = true;     // 锁位后立即单指失能卸力 (防止继续顶压过流，松开时自动重新使能)

    [ObservableProperty] private bool _currentGraspEnableJ1 = true;
    [ObservableProperty] private bool _currentGraspEnableJ2 = true;
    [ObservableProperty] private bool _currentGraspEnableJ3 = true;

    // 预抓侧摆角设置 (J4/J5)：可选择“保持当前侧摆”或“启动抓取时自动转到预设侧摆角(如 0°/30°/60°)”
    [ObservableProperty] private bool _currentGraspKeepCurrentWave = true;
    [ObservableProperty] private double _currentGraspWaveAngleDeg = 30.0;

    [ObservableProperty] private string _currentGraspStatusText = "待机 (每次启动先张开至 +20° 再慢速闭合)";
    [ObservableProperty] private string _currentGraspJ1Text = "J1: 0 mA (待机)";
    [ObservableProperty] private string _currentGraspJ2Text = "J2: 0 mA (待机)";
    [ObservableProperty] private string _currentGraspJ3Text = "J3: 0 mA (待机)";

    // 位置控制独立过流断使能保护 (与临时电流抓持完全解耦：可开可关，自定义电流阈值，超限自动关闭对应手指使能)
    [ObservableProperty] private bool _isPositionCurrentGuardEnabled = false;
    [ObservableProperty] private int _positionCurrentProtectMa = 600;
    [ObservableProperty] private string _positionCurrentGuardStatusText = "已关闭";

    private CurrentGraspPhase _cgPhase = CurrentGraspPhase.Idle;
    private double _cgPhaseElapsedMs = 0.0;
    private readonly double[] _cgFilteredMa = new double[3];
    private readonly double[] _cgBaselineMa = new double[3];
    private readonly double[] _cgBaselineSumMa = new double[3];
    private readonly int[] _cgBaselineSamples = new int[3];
    private readonly double[] _cgHoldAccumMs = new double[3];
    private readonly bool[] _cgLocked = new bool[3];
    private readonly double[] _cgLockedTargetDeg = new double[3];
    private readonly double[] _cgCmdAngleDeg = new double[3];
    private volatile bool _cgAllLocked = false;
    private bool _cgActiveKeepWave = true;
    private double _cgActiveWaveTargetDeg = 30.0;

    public bool IsCurrentGraspAllLocked => _cgAllLocked;

    private readonly double[] _posGuardHoldMs = new double[3];
    private readonly bool[] _posGuardTripped = new bool[3];
    private long _posGuardGraceUntilTick = 0;
    private const double PositionProtectHoldMs = 120.0;

    private const double CurrentGraspHardSafetyMa = 850.0; // 安全红线：低于固件 900mA 一级降力
    private const double PreOpenArriveTolDeg = 2.5;
    private const double PreOpenMaxWaitMs = 4000.0;
    private const double PreOpenSettleMs = 250.0;
    private const double ClosingBaselineStartMs = 80.0;  // 闭合起步 80ms 后开始采集空载运行基线
    private const double ClosingStartupGraceMs = 300.0;  // 前 300ms 完成空载基线自校准并屏蔽软阈值误锁

    partial void OnIsPositionCurrentGuardEnabledChanged(bool value)
    {
        lock (_plannerLock)
        {
            for (int i = 0; i < 3; i++)
            {
                _posGuardHoldMs[i] = 0.0;
                _posGuardTripped[i] = false;
            }
        }
        PositionCurrentGuardStatusText = value ? $"监测中 ({PositionCurrentProtectMa}mA)" : "已关闭";
        AddLog("INFO", "过流断使能", value
            ? $"手指过流自动关使能保护已开启 (阈值:{PositionCurrentProtectMa}mA, 防抖:{PositionProtectHoldMs:F0}ms)"
            : "手指过流自动关使能保护已关闭");
    }

    partial void OnPositionCurrentProtectMaChanged(int value)
    {
        if (IsPositionCurrentGuardEnabled)
        {
            PositionCurrentGuardStatusText = $"监测中 ({Math.Clamp(value, 50, 1200)}mA)";
        }
    }

    private bool IsCurrentGraspFingerSelected(int idx) => idx switch
    {
        0 => CurrentGraspEnableJ1,
        1 => CurrentGraspEnableJ2,
        2 => CurrentGraspEnableJ3,
        _ => false
    };

    [RelayCommand]
    private void SetCurrentGraspWavePreset(string? preset)
    {
        if (string.IsNullOrWhiteSpace(preset)) return;

        if (string.Equals(preset, "keep", StringComparison.OrdinalIgnoreCase))
        {
            CurrentGraspKeepCurrentWave = true;
            CurrentGraspStatusText = "侧摆策略: 保持当前 J4/J5 侧摆角";
            return;
        }

        if (double.TryParse(preset, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double deg))
        {
            CurrentGraspKeepCurrentWave = false;
            CurrentGraspWaveAngleDeg = Math.Clamp(deg, -5.0, 90.0);
            CurrentGraspStatusText = $"侧摆策略: 抓取前自动同步侧摆至 {CurrentGraspWaveAngleDeg:F0}°";
        }
    }

    [RelayCommand]
    private void StartCurrentGrasp()
    {
        if (!IsConnected)
        {
            CurrentGraspStatusText = "未连接设备，无法启动电流抓持";
            return;
        }
        if (SysStateRaw == 0xFF)
        {
            CurrentGraspStatusText = "设备处于故障保护锁死状态，请先清错并使能";
            return;
        }
        if (!CurrentGraspEnableJ1 && !CurrentGraspEnableJ2 && !CurrentGraspEnableJ3)
        {
            CurrentGraspStatusText = "请至少勾选 1 根弯曲手指 (J1~J3)";
            return;
        }

        if (IsCartesianMode)
        {
            IsCartesianMode = false;
        }

        double preOpenDeg = CurrentGraspPreOpenDeg;
        bool keepWave = CurrentGraspKeepCurrentWave;
        double waveTargetDeg = CurrentGraspWaveAngleDeg;
        byte enableMask = 0;

        lock (_plannerLock)
        {
            _cgAllLocked = false;
            _cgActiveKeepWave = keepWave;
            _cgActiveWaveTargetDeg = waveTargetDeg;

            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                _cgHoldAccumMs[i] = 0.0;
                _cgLocked[i] = false;
                _cgCmdAngleDeg[i] = Joints[i].CurrentAngleDeg;
                _cgLockedTargetDeg[i] = Joints[i].CurrentAngleDeg;

                if (IsCurrentGraspFingerSelected(i))
                {
                    if (!Joints[i].IsJointEnabled)
                    {
                        Joints[i].IsJointEnabled = true;
                        Joints[i].InterpolatedAngleDeg = Joints[i].CurrentAngleDeg;
                        Joints[i].CurrentVelocityDegS = 0.0;
                        _posGuardTripped[i] = false;
                        _posGuardHoldMs[i] = 0.0;
                    }
                    enableMask |= (byte)(1 << i);
                    double minLim = Math.Min(Joints[i].MinAngle, Joints[i].MaxAngle);
                    double maxLim = Math.Max(Joints[i].MinAngle, Joints[i].MaxAngle);
                    double openTarget = Math.Clamp(preOpenDeg, minLim, maxLim);
                    Joints[i].TargetAngleDeg = openTarget;
                }
            }

            if (!keepWave && Joints.Count >= 5)
            {
                for (int w = 3; w < 5; w++)
                {
                    if (!Joints[w].IsJointEnabled)
                    {
                        Joints[w].IsJointEnabled = true;
                        Joints[w].InterpolatedAngleDeg = Joints[w].CurrentAngleDeg;
                        Joints[w].CurrentVelocityDegS = 0.0;
                    }
                    enableMask |= (byte)(1 << w);
                    double minLim = Math.Min(Joints[w].MinAngle, Joints[w].MaxAngle);
                    double maxLim = Math.Max(Joints[w].MinAngle, Joints[w].MaxAngle);
                    Joints[w].TargetAngleDeg = Math.Clamp(waveTargetDeg, minLim, maxLim);
                }
            }

            // 无论整机 SysStateRaw 是 0x00 还是 0x01，均对所有参与抓取的手指显式补发单指使能，防止单指底层失能后无法控制
            if (enableMask != 0)
            {
                _lastEnableCommandTimestamp = Environment.TickCount64;
                _worker.PostSysCtrl(Protocols.ProtocolConstants.SysCtrlEnable, enableMask);
            }

            _cgPhase = CurrentGraspPhase.PreOpening;
            _cgPhaseElapsedMs = 0.0;
            IsCurrentGraspActive = true;
        }

        string waveDesc = keepWave ? "保持当前侧摆" : $"同步侧摆 {waveTargetDeg:F0}°";
        CurrentGraspStatusText = $"阶段1: 先张开至 +{preOpenDeg:F0}° ({waveDesc})...";
        AddLog("INFO", "电流抓持", $"启动电流抓持: 先张开至 +{preOpenDeg:F0}° ({waveDesc})，到位后以 {CurrentGraspCloseSpeedDegS:F0}°/s 闭合 (阈值 {CurrentGraspThresholdMa}mA / 防抖 {CurrentGraspHoldMs}ms)");
    }

    /// <summary>
    /// 供动作序列 / 单步控制调用的混合模式电流抓握入口
    /// </summary>
    private bool StartCurrentGraspFromSequenceStep(ActionStep step)
    {
        if (!IsConnected || SysStateRaw == 0xFF)
        {
            return false;
        }

        if (IsCartesianMode)
        {
            IsCartesianMode = false;
        }

        CurrentGraspThresholdMa = Math.Clamp(step.CurrentThresholdMa, 20, 820);
        CurrentGraspCloseSpeedDegS = Math.Clamp(step.CloseSpeedDegS, 1.0, 60.0);
        CurrentGraspPreloadDeg = Math.Clamp(step.PreloadDeg, 0.0, 6.0);
        CurrentGraspHoldMs = Math.Clamp(step.HoldMs, 10, 1000);
        CurrentGraspEnableJ1 = step.EnableJ1;
        CurrentGraspEnableJ2 = step.EnableJ2;
        CurrentGraspEnableJ3 = step.EnableJ3;
        CurrentGraspUseDeltaBaseline = step.UseDeltaBaseline;
        CurrentGraspDisableOnLatch = step.DisableOnLatch;

        if (!step.EnableJ1 && !step.EnableJ2 && !step.EnableJ3)
        {
            return false;
        }

        double preOpenDeg = CurrentGraspPreOpenDeg;
        byte enableMask = 0;

        lock (_plannerLock)
        {
            _cgAllLocked = false;
            _cgActiveKeepWave = true;

            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                _cgHoldAccumMs[i] = 0.0;
                _cgLocked[i] = false;
                _cgCmdAngleDeg[i] = Joints[i].InterpolatedAngleDeg;
                _cgLockedTargetDeg[i] = Joints[i].InterpolatedAngleDeg;

                if (IsCurrentGraspFingerSelected(i))
                {
                    if (!Joints[i].IsJointEnabled)
                    {
                        Joints[i].IsJointEnabled = true;
                        Joints[i].InterpolatedAngleDeg = Joints[i].CurrentAngleDeg;
                        Joints[i].CurrentVelocityDegS = 0.0;
                        _posGuardTripped[i] = false;
                        _posGuardHoldMs[i] = 0.0;
                    }
                    enableMask |= (byte)(1 << i);
                    if (!step.SkipPreOpen)
                    {
                        double minLim = Math.Min(Joints[i].MinAngle, Joints[i].MaxAngle);
                        double maxLim = Math.Max(Joints[i].MinAngle, Joints[i].MaxAngle);
                        Joints[i].TargetAngleDeg = Math.Clamp(preOpenDeg, minLim, maxLim);
                    }
                }
            }

            if (enableMask != 0)
            {
                _lastEnableCommandTimestamp = Environment.TickCount64;
                _worker.PostSysCtrl(Protocols.ProtocolConstants.SysCtrlEnable, enableMask);
            }

            _cgPhase = step.SkipPreOpen ? CurrentGraspPhase.Settling : CurrentGraspPhase.PreOpening;
            _cgPhaseElapsedMs = 0.0;
            IsCurrentGraspActive = true;
        }

        CurrentGraspStatusText = $"序列第 {step.StepIndex} 步: 自适应电流抓握中 (阈值 {CurrentGraspThresholdMa}mA)...";
        AddLog("INFO", "混合序列", $"第 {step.StepIndex} 步启动电流抓握: 阈值={CurrentGraspThresholdMa}mA 速度={CurrentGraspCloseSpeedDegS:F0}°/s 预紧={CurrentGraspPreloadDeg:F1}° 防抖={CurrentGraspHoldMs}ms");
        return true;
    }

    /// <summary>
    /// 退出电流抓握状态机；可选为下一步位置控制补发单指使能（兼容“锁位后自动失能”模式）
    /// </summary>
    private void FreezeCurrentGraspHoldSilent(bool reEnableForNextPositionStep = false)
    {
        byte enableMask = 0;
        lock (_plannerLock)
        {
            if (IsCurrentGraspActive)
            {
                IsCurrentGraspActive = false;
                _cgPhase = CurrentGraspPhase.Idle;
                _posGuardGraceUntilTick = Environment.TickCount64 + (reEnableForNextPositionStep ? 1500 : 600);
                for (int i = 0; i < 3 && i < Joints.Count; i++)
                {
                    if (IsCurrentGraspFingerSelected(i) && Joints[i].IsJointEnabled)
                    {
                        double holdDeg = _cgLocked[i] ? _cgLockedTargetDeg[i] : Joints[i].InterpolatedAngleDeg;
                        double minLim = Math.Min(Joints[i].MinAngle, Joints[i].MaxAngle);
                        double maxLim = Math.Max(Joints[i].MinAngle, Joints[i].MaxAngle);
                        Joints[i].TargetAngleDeg = Math.Clamp(holdDeg, minLim, maxLim);
                    }
                    _cgHoldAccumMs[i] = 0.0;
                    _posGuardHoldMs[i] = 0.0;
                }
            }

            if (reEnableForNextPositionStep && SysStateRaw != 0xFF)
            {
                for (int i = 0; i < 3 && i < Joints.Count; i++)
                {
                    if (!Joints[i].IsJointEnabled)
                    {
                        Joints[i].IsJointEnabled = true;
                        Joints[i].InterpolatedAngleDeg = Joints[i].CurrentAngleDeg;
                        Joints[i].CurrentVelocityDegS = 0.0;
                        _posGuardTripped[i] = false;
                        _posGuardHoldMs[i] = 0.0;
                        enableMask |= (byte)(1 << i);
                    }
                }
                if (enableMask != 0)
                {
                    _posGuardGraceUntilTick = Environment.TickCount64 + 1500;
                    _lastEnableCommandTimestamp = Environment.TickCount64;
                    _worker.PostSysCtrl(Protocols.ProtocolConstants.SysCtrlEnable, enableMask);
                }
            }
        }
    }

    [RelayCommand]
    private void RecordPositionGraspPack()
    {
        if (Joints.Count < 5)
        {
            CurrentGraspStatusText = "关节模型未就绪，无法录制抓取包";
            return;
        }

        double preOpenDeg = Math.Round(CurrentGraspPreOpenDeg, 1);
        double[] lockDeg = new double[3];
        double[] preContactDeg = new double[3];
        double waveJ4, waveJ5;

        lock (_plannerLock)
        {
            waveJ4 = Math.Round(Joints[3].TargetAngleDeg, 1);
            waveJ5 = Math.Round(Joints[4].TargetAngleDeg, 1);

            for (int i = 0; i < 3; i++)
            {
                double rawLock = _cgLocked[i] ? _cgLockedTargetDeg[i] : Joints[i].TargetAngleDeg;
                lockDeg[i] = Math.Round(rawLock, 1);

                // 选中的弯曲指在夹紧前增加 +6° 慢速预接触缓冲位，避免高速撞歪物体
                preContactDeg[i] = IsCurrentGraspFingerSelected(i)
                    ? Math.Round(Math.Min(preOpenDeg, lockDeg[i] + 6.0), 1)
                    : lockDeg[i];
            }
        }

        SequenceSteps.Clear();
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 1,
            Mode = "Position",
            AngleJ1 = preOpenDeg,
            AngleJ2 = preOpenDeg,
            AngleJ3 = preOpenDeg,
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 70,
            DelayMs = 800
        });
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 2,
            Mode = "Position",
            AngleJ1 = preContactDeg[0],
            AngleJ2 = preContactDeg[1],
            AngleJ3 = preContactDeg[2],
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 50,
            DelayMs = 400
        });
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 3,
            Mode = "Position",
            AngleJ1 = lockDeg[0],
            AngleJ2 = lockDeg[1],
            AngleJ3 = lockDeg[2],
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 30,
            DelayMs = 3000
        });
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 4,
            Mode = "Position",
            AngleJ1 = preOpenDeg,
            AngleJ2 = preOpenDeg,
            AngleJ3 = preOpenDeg,
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 60,
            DelayMs = 1000
        });

        _singleStepCursor = -1;
        CurrentSequenceStepIndex = 0;
        SelectedSequenceStep = SequenceSteps[0];
        SingleStepStatusText = "已生成 4 步纯位置抓取包 (可点「单步执行」复现或「保存工程」存盘)";
        CurrentGraspStatusText = $"📦 已录为 4 步纯位置包 (J4={waveJ4:F0}° J5={waveJ5:F0}°, 锁位 {lockDeg[0]:F1}°/{lockDeg[1]:F1}°/{lockDeg[2]:F1}°)";
        LogStatusText = CurrentGraspStatusText;
        AddLog("INFO", "抓取包录制", $"{CurrentGraspStatusText} — 已写入动作序列，可随时点「保存工程」导出 .json");
    }

    [RelayCommand]
    private void RecordHybridGraspPack()
    {
        if (Joints.Count < 5)
        {
            CurrentGraspStatusText = "关节模型未就绪，无法录制混合包";
            return;
        }

        double preOpenDeg = Math.Round(CurrentGraspPreOpenDeg, 1);
        double waveJ4, waveJ5;

        lock (_plannerLock)
        {
            waveJ4 = CurrentGraspKeepCurrentWave
                ? Math.Round(Joints[3].TargetAngleDeg, 1)
                : Math.Round(CurrentGraspWaveAngleDeg, 1);
            waveJ5 = CurrentGraspKeepCurrentWave
                ? Math.Round(Joints[4].TargetAngleDeg, 1)
                : Math.Round(CurrentGraspWaveAngleDeg, 1);
        }

        SequenceSteps.Clear();
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 1,
            Mode = "Position",
            AngleJ1 = preOpenDeg,
            AngleJ2 = preOpenDeg,
            AngleJ3 = preOpenDeg,
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 70,
            DelayMs = 600
        });
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 2,
            Mode = "CurrentGrasp",
            AngleJ1 = preOpenDeg,
            AngleJ2 = preOpenDeg,
            AngleJ3 = preOpenDeg,
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 40,
            DelayMs = 3000,
            CurrentThresholdMa = CurrentGraspThresholdMa,
            CloseSpeedDegS = Math.Round(CurrentGraspCloseSpeedDegS, 1),
            PreloadDeg = Math.Round(CurrentGraspPreloadDeg, 1),
            HoldMs = CurrentGraspHoldMs,
            EnableJ1 = CurrentGraspEnableJ1,
            EnableJ2 = CurrentGraspEnableJ2,
            EnableJ3 = CurrentGraspEnableJ3,
            UseDeltaBaseline = CurrentGraspUseDeltaBaseline,
            DisableOnLatch = CurrentGraspDisableOnLatch,
            SkipPreOpen = true
        });
        SequenceSteps.Add(new ActionStep
        {
            StepIndex = 3,
            Mode = "Position",
            AngleJ1 = preOpenDeg,
            AngleJ2 = preOpenDeg,
            AngleJ3 = preOpenDeg,
            AngleJ4 = waveJ4,
            AngleJ5 = waveJ5,
            Speed = 60,
            DelayMs = 1000
        });

        _singleStepCursor = -1;
        CurrentSequenceStepIndex = 0;
        SelectedSequenceStep = SequenceSteps[0];
        SingleStepStatusText = "已生成 3 步混合抓取包 (摆手型 → 自适应电流锁位 → 释放)";
        CurrentGraspStatusText = $"⚡ 已录为 3 步混合包 (侧摆 {waveJ4:F0}°/{waveJ5:F0}°, 阈值 {CurrentGraspThresholdMa}mA, 速度 {CurrentGraspCloseSpeedDegS:F0}°/s)";
        LogStatusText = CurrentGraspStatusText;
        AddLog("INFO", "抓取包录制", $"{CurrentGraspStatusText} — 已写入动作序列，可随时点「保存工程」导出 .json");
    }

    [RelayCommand]
    private void CaptureCurrentPoseToSequence()
    {
        if (Joints.Count < 5) return;

        int newIndex = SequenceSteps.Count + 1;
        double j1, j2, j3, j4, j5, m1, m2, m3;

        lock (_plannerLock)
        {
            j1 = Math.Round(_cgLocked[0] ? _cgLockedTargetDeg[0] : Joints[0].TargetAngleDeg, 1);
            j2 = Math.Round(_cgLocked[1] ? _cgLockedTargetDeg[1] : Joints[1].TargetAngleDeg, 1);
            j3 = Math.Round(_cgLocked[2] ? _cgLockedTargetDeg[2] : Joints[2].TargetAngleDeg, 1);
            j4 = Math.Round(Joints[3].TargetAngleDeg, 1);
            j5 = Math.Round(Joints[4].TargetAngleDeg, 1);
            m1 = Math.Round(Joints[0].MidTargetAngleDeg, 1);
            m2 = Math.Round(Joints[1].MidTargetAngleDeg, 1);
            m3 = Math.Round(Joints[2].MidTargetAngleDeg, 1);
        }

        var step = new ActionStep
        {
            StepIndex = newIndex,
            Mode = "Position",
            AngleJ1 = j1,
            AngleJ2 = j2,
            AngleJ3 = j3,
            MidJ1 = m1,
            MidJ2 = m2,
            MidJ3 = m3,
            AngleJ4 = j4,
            AngleJ5 = j5,
            Speed = 60,
            DelayMs = 1000
        };
        SequenceSteps.Add(step);
        SelectedSequenceStep = step;
        LogStatusText = $"📸 已捕捉当前指令姿态为第 {newIndex} 步 (J1:{j1:F1}° J2:{j2:F1}° J3:{j3:F1}° J4:{j4:F1}° J5:{j5:F1}°)";
        AddLog("INFO", "动作序列", LogStatusText);
    }

    [RelayCommand]
    private void StopCurrentGrasp()
    {
        lock (_plannerLock)
        {
            IsCurrentGraspActive = false;
            _cgPhase = CurrentGraspPhase.Idle;
            _posGuardGraceUntilTick = Environment.TickCount64 + 600;
            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                if (IsCurrentGraspFingerSelected(i) && Joints[i].IsJointEnabled)
                {
                    // 冻结当前指令角（不回退到实际角，避免松脱）
                    double holdDeg = _cgLocked[i] ? _cgLockedTargetDeg[i] : Joints[i].InterpolatedAngleDeg;
                    double minLim = Math.Min(Joints[i].MinAngle, Joints[i].MaxAngle);
                    double maxLim = Math.Max(Joints[i].MinAngle, Joints[i].MaxAngle);
                    Joints[i].TargetAngleDeg = Math.Clamp(holdDeg, minLim, maxLim);
                }
                _cgHoldAccumMs[i] = 0.0;
                _posGuardHoldMs[i] = 0.0;
            }
        }

        CurrentGraspStatusText = "已停止推进，当前指令位锁存保持";
        AddLog("INFO", "电流抓持", CurrentGraspStatusText);
    }

    [RelayCommand]
    private void ReleaseCurrentGrasp()
    {
        double openDeg = CurrentGraspPreOpenDeg;
        byte enableMask = 0;
        lock (_plannerLock)
        {
            IsCurrentGraspActive = false;
            _cgPhase = CurrentGraspPhase.Idle;
            // 松开张指瞬间给予 1.5s 过流保护宽限期，防止位置控制「过流关使能」因张指起步电流误切使能
            _posGuardGraceUntilTick = Environment.TickCount64 + 1500;
            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                _cgHoldAccumMs[i] = 0.0;
                _cgLocked[i] = false;
                _posGuardHoldMs[i] = 0.0;
                if (IsCurrentGraspFingerSelected(i))
                {
                    if (!Joints[i].IsJointEnabled && SysStateRaw != 0xFF)
                    {
                        Joints[i].IsJointEnabled = true;
                        Joints[i].InterpolatedAngleDeg = Joints[i].CurrentAngleDeg;
                        Joints[i].CurrentVelocityDegS = 0.0;
                        _posGuardTripped[i] = false;
                    }
                    if (SysStateRaw != 0xFF)
                    {
                        enableMask |= (byte)(1 << i);
                    }
                    double minLim = Math.Min(Joints[i].MinAngle, Joints[i].MaxAngle);
                    double maxLim = Math.Max(Joints[i].MinAngle, Joints[i].MaxAngle);
                    Joints[i].TargetAngleDeg = Math.Clamp(openDeg, minLim, maxLim);
                }
            }
            if (enableMask != 0)
            {
                _lastEnableCommandTimestamp = Environment.TickCount64;
                _worker.PostSysCtrl(Protocols.ProtocolConstants.SysCtrlEnable, enableMask);
            }
        }

        CurrentGraspStatusText = $"已松开释放 (张开至 +{openDeg:F0}°)";
        AddLog("INFO", "电流抓持", CurrentGraspStatusText);
    }

    /// <summary>
    /// 在控制循环中步进电流抓持状态机 (需在 _plannerLock 内调用)
    /// </summary>
    private void StepCurrentGraspClosedLoop(double dt)
    {
        if (Joints.Count < 3) return;

        double alpha = Math.Clamp(CurrentGraspFilterAlpha, 0.05, 1.0);
        int thresholdMa = Math.Clamp(CurrentGraspThresholdMa, 20, 820);
        double holdMsTarget = Math.Clamp(CurrentGraspHoldMs, 10, 1000);
        double speedDegS = Math.Clamp(CurrentGraspCloseSpeedDegS, 1.0, 60.0);
        double preloadDeg = Math.Clamp(CurrentGraspPreloadDeg, 0.0, 6.0);
        double preOpenDeg = CurrentGraspPreOpenDeg;
        double limitDeg = CurrentGraspTargetLimitDeg;
        bool useGuard = CurrentGraspUsePosErrGuard;
        bool useDelta = CurrentGraspUseDeltaBaseline;
        bool disableOnLatch = CurrentGraspDisableOnLatch;

        string[] fingerLabels = new string[3];

        // 始终更新 J1~J3 低通滤波电流，便于空闲时也能观测基线
        for (int i = 0; i < 3; i++)
        {
            double absCurMa = Math.Abs((double)Joints[i].CurrentMa);
            _cgFilteredMa[i] = alpha * absCurMa + (1.0 - alpha) * _cgFilteredMa[i];
        }

        if (!IsCurrentGraspActive)
        {
            _cgPhase = CurrentGraspPhase.Idle;
            for (int i = 0; i < 3; i++)
            {
                fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (待机)";
            }
            UpdateCurrentGraspUiThrottled(fingerLabels, null);
            return;
        }

        // 阶段 1: 先张开到 +20° 预备位（若设置了默认侧摆角，同步驱动 J4/J5 五关节一起到位）
        if (_cgPhase == CurrentGraspPhase.PreOpening)
        {
            _cgPhaseElapsedMs += dt * 1000.0;
            bool allArrived = true;
            for (int i = 0; i < 3; i++)
            {
                var joint = Joints[i];
                if (!IsCurrentGraspFingerSelected(i) || !joint.IsJointEnabled)
                {
                    fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (未参与)";
                    continue;
                }
                double minLim = Math.Min(joint.MinAngle, joint.MaxAngle);
                double maxLim = Math.Max(joint.MinAngle, joint.MaxAngle);
                double openTarget = Math.Clamp(preOpenDeg, minLim, maxLim);
                joint.TargetAngleDeg = openTarget;
                if (Math.Abs(joint.CurrentAngleDeg - openTarget) > PreOpenArriveTolDeg)
                {
                    allArrived = false;
                }
                fingerLabels[i] = $"J{i + 1}: 预张开 {joint.CurrentAngleDeg:F1}°→{openTarget:F0}°";
            }

            if (!_cgActiveKeepWave && Joints.Count >= 5)
            {
                for (int w = 3; w < 5; w++)
                {
                    var wj = Joints[w];
                    if (!wj.IsJointEnabled) continue;
                    double minLim = Math.Min(wj.MinAngle, wj.MaxAngle);
                    double maxLim = Math.Max(wj.MinAngle, wj.MaxAngle);
                    double wTarget = Math.Clamp(_cgActiveWaveTargetDeg, minLim, maxLim);
                    wj.TargetAngleDeg = wTarget;
                    if (Math.Abs(wj.CurrentAngleDeg - wTarget) > PreOpenArriveTolDeg)
                    {
                        allArrived = false;
                    }
                }
            }

            if (allArrived || _cgPhaseElapsedMs >= PreOpenMaxWaitMs)
            {
                _cgPhase = CurrentGraspPhase.Settling;
                _cgPhaseElapsedMs = 0.0;
            }

            string waveHint = _cgActiveKeepWave ? "" : $" + 侧摆 {_cgActiveWaveTargetDeg:F0}°";
            UpdateCurrentGraspUiThrottled(fingerLabels, $"阶段1: 正在张开至 +{preOpenDeg:F0}°{waveHint}...");
            return;
        }

        // 阶段 2: 到位后短暂稳定 150ms，等张开制动电流衰减归零再开始闭合
        if (_cgPhase == CurrentGraspPhase.Settling)
        {
            _cgPhaseElapsedMs += dt * 1000.0;
            for (int i = 0; i < 3; i++)
            {
                fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (预备稳定)";
            }

            if (_cgPhaseElapsedMs >= PreOpenSettleMs)
            {
                for (int i = 0; i < 3; i++)
                {
                    _cgHoldAccumMs[i] = 0.0;
                    _cgFilteredMa[i] = 0.0; // 清零预张开阶段的残余滤波电流，防止闭合首帧立即误锁
                    _cgBaselineMa[i] = 0.0;
                    _cgBaselineSumMa[i] = 0.0;
                    _cgBaselineSamples[i] = 0;
                    _cgLocked[i] = false;
                    // 从当前插补指令位无缝起步闭合，避免任何阶跃跳动
                    _cgCmdAngleDeg[i] = Joints[i].InterpolatedAngleDeg;
                }
                _cgPhase = CurrentGraspPhase.Closing;
                _cgPhaseElapsedMs = 0.0;
            }

            UpdateCurrentGraspUiThrottled(fingerLabels, $"阶段2: 已张开至 +{preOpenDeg:F0}°，即将开始慢速闭合...");
            return;
        }

        // 阶段 3: 恒定慢速闭合 + 电流触发原位指令锁存（绝不回退到实际角导致松脱）
        _cgPhaseElapsedMs += dt * 1000.0;
        bool inStartupGrace = _cgPhaseElapsedMs < ClosingStartupGraceMs;
        int selectedCount = 0;
        int lockedCount = 0;
        byte disableOnLatchMask = 0;

        for (int i = 0; i < 3; i++)
        {
            var joint = Joints[i];
            if (!IsCurrentGraspFingerSelected(i))
            {
                fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (未参与)";
                continue;
            }

            selectedCount++;

            if (_cgLocked[i])
            {
                lockedCount++;
                if (disableOnLatch && !joint.IsJointEnabled)
                {
                    fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [🔒已失能 {_cgLockedTargetDeg[i]:F1}°]";
                }
                else
                {
                    joint.TargetAngleDeg = _cgLockedTargetDeg[i];
                    fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [🔒锁位 {_cgLockedTargetDeg[i]:F1}°]";
                }
                continue;
            }

            if (!joint.IsJointEnabled)
            {
                fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (未使能)";
                continue;
            }

            double minLim = Math.Min(joint.MinAngle, joint.MaxAngle);
            double maxLim = Math.Max(joint.MinAngle, joint.MaxAngle);
            double effectiveMin = Math.Clamp(limitDeg, minLim, maxLim);
            double absCurMa = Math.Abs((double)joint.CurrentMa);

            // 1. 先在闭合起步空载窗口 (80~300ms) 自动采集各指空载运行基线电流，消除 J1/J2/J3 摩擦差异
            if (inStartupGrace && _cgPhaseElapsedMs >= ClosingBaselineStartMs)
            {
                _cgBaselineSumMa[i] += _cgFilteredMa[i];
                _cgBaselineSamples[i]++;
                _cgBaselineMa[i] = _cgBaselineSumMa[i] / _cgBaselineSamples[i];
            }

            // 2. 判定是否满足电流抓持触发条件 (ΔI模式对比相对空载增量，绝对模式对比总滤波电流)
            double evalCurMa = useDelta ? Math.Max(0.0, _cgFilteredMa[i] - _cgBaselineMa[i]) : _cgFilteredMa[i];
            double rawEvalCurMa = useDelta ? Math.Max(0.0, absCurMa - _cgBaselineMa[i]) : absCurMa;
            double posErr = Math.Abs(_cgCmdAngleDeg[i] - joint.CurrentAngleDeg);
            bool guardOk = !useGuard || (posErr >= 1.5 || Math.Abs(joint.AngularVelocityDegS) <= 5.0);
            bool overSafety = absCurMa >= CurrentGraspHardSafetyMa;
            bool overThresh = !inStartupGrace && (evalCurMa >= thresholdMa) && guardOk;
            bool fastSpikeTrip = !inStartupGrace && (rawEvalCurMa >= Math.Max(thresholdMa * 1.6, thresholdMa + 40.0)) && guardOk;

            // 3. 仅在未触达阈值时继续向闭合方向推进；一旦触达阈值立即悬停等待防抖确认，绝不在防抖期间继续往里硬压导致电流飙升！
            if (!overThresh && !fastSpikeTrip && !overSafety)
            {
                _cgCmdAngleDeg[i] = Math.Max(effectiveMin, _cgCmdAngleDeg[i] - speedDegS * dt);
            }
            joint.TargetAngleDeg = _cgCmdAngleDeg[i];

            if (overSafety)
            {
                double lockAngle = Math.Clamp(joint.CurrentAngleDeg, effectiveMin, maxLim);
                _cgLocked[i] = true;
                _cgLockedTargetDeg[i] = lockAngle;
                _cgCmdAngleDeg[i] = lockAngle;
                joint.TargetAngleDeg = lockAngle;
                if (disableOnLatch)
                {
                    joint.IsJointEnabled = false;
                    joint.InterpolatedAngleDeg = lockAngle;
                    joint.CurrentVelocityDegS = 0.0;
                    disableOnLatchMask |= (byte)(1 << i);
                }
                lockedCount++;
                fingerLabels[i] = disableOnLatch
                    ? $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [🔒安全失能]"
                    : $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [🔒安全锁位]";
                AddLog("WARN", "电流抓持", $"J{i + 1} 瞬时电流 {absCurMa:F0}mA 逼近保护线，锁存于 {lockAngle:F1}°" + (disableOnLatch ? "并已自动失能" : ""));
                continue;
            }

            if (overThresh || fastSpikeTrip)
            {
                _cgHoldAccumMs[i] += dt * 1000.0;
                if (fastSpikeTrip || _cgHoldAccumMs[i] >= holdMsTarget)
                {
                    double baseLock = disableOnLatch ? joint.CurrentAngleDeg : _cgCmdAngleDeg[i];
                    double lockAngle = Math.Clamp(baseLock - preloadDeg, effectiveMin, maxLim);
                    _cgLocked[i] = true;
                    _cgLockedTargetDeg[i] = lockAngle;
                    _cgCmdAngleDeg[i] = lockAngle;
                    joint.TargetAngleDeg = lockAngle;
                    if (disableOnLatch)
                    {
                        joint.IsJointEnabled = false;
                        joint.InterpolatedAngleDeg = lockAngle;
                        joint.CurrentVelocityDegS = 0.0;
                        disableOnLatchMask |= (byte)(1 << i);
                    }
                    lockedCount++;
                    fingerLabels[i] = disableOnLatch
                        ? $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [🔒已失能 {lockAngle:F1}°]"
                        : $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [🔒锁位 {lockAngle:F1}°]";
                    string trigInfo = useDelta
                        ? $"ΔI={evalCurMa:F0}mA (总{_cgFilteredMa[i]:F0}-基线{_cgBaselineMa[i]:F0} >= {thresholdMa}mA"
                        : $"I_filt={_cgFilteredMa[i]:F0}mA (>={thresholdMa}mA";
                    string modeTag = fastSpikeTrip ? "瞬时峰值直停" : $"持续 {holdMsTarget:F0}ms";
                    AddLog("INFO", "电流抓持", $"J{i + 1} 触发锁位({modeTag}): {trigInfo}), 锁存={lockAngle:F1}°" + (disableOnLatch ? " [已自动失能]" : ""));
                    continue;
                }
            }
            else
            {
                _cgHoldAccumMs[i] = 0.0;
            }

            if (_cgCmdAngleDeg[i] <= effectiveMin + 0.05)
            {
                _cgLocked[i] = true;
                _cgLockedTargetDeg[i] = effectiveMin;
                joint.TargetAngleDeg = effectiveMin;
                lockedCount++;
                fingerLabels[i] = $"J{i + 1}: {_cgFilteredMa[i]:F0}mA [到位 {effectiveMin:F1}°]";
            }
            else
            {
                fingerLabels[i] = useDelta
                    ? (inStartupGrace
                        ? $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (测空载基线...)"
                        : $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (Δ{evalCurMa:F0}/基{_cgBaselineMa[i]:F0})")
                    : $"J{i + 1}: {_cgFilteredMa[i]:F0}mA (闭合中)";
            }
        }

        if (disableOnLatchMask != 0)
        {
            _worker.PostSysCtrl(Protocols.ProtocolConstants.SysCtrlDisable, disableOnLatchMask);
        }

        bool allLockedNow = selectedCount > 0 && lockedCount >= selectedCount;
        _cgAllLocked = allLockedNow;
        string summary = allLockedNow
            ? $"已全部锁位夹持 ({lockedCount}/{selectedCount} 指) — 可点「录包」或「松开」"
            : $"阶段3: 慢速闭合抓取中 ({lockedCount}/{selectedCount} 已锁位)";
        UpdateCurrentGraspUiThrottled(fingerLabels, summary);
    }

    private void UpdateCurrentGraspUiThrottled(string[] fingerLabels, string? summary)
    {
        long now = Environment.TickCount64;
        if (now - _cgLastUiTick >= 100)
        {
            _cgLastUiTick = now;
            string s1 = fingerLabels[0];
            string s2 = fingerLabels[1];
            string s3 = fingerLabels[2];
            System.Windows.Application.Current?.Dispatcher.BeginInvoke(() =>
            {
                CurrentGraspJ1Text = s1;
                CurrentGraspJ2Text = s2;
                CurrentGraspJ3Text = s3;
                if (summary != null)
                {
                    CurrentGraspStatusText = summary;
                }
            });
        }
    }

    private long _cgLastUiTick = 0;
    private long _pgLastUiTick = 0;

    /// <summary>
    /// 位置控制独立过流自动关闭使能保护（与临时电流抓持完全解耦）：
    /// 开启后持续监测 J1~J3 实时相电流，当某指电流超过用户设定的 PositionCurrentProtectMa 并持续防抖时间，
    /// 立即关闭该手指使能（发送单指失能卸力指令），不影响其他正常手指；重新使能后自动恢复监测。
    /// </summary>
    private void ApplyPositionCurrentGuard(double dt, short[] targets)
    {
        if (Joints.Count < 3 || IsCurrentGraspActive)
        {
            return;
        }

        if (!IsPositionCurrentGuardEnabled)
        {
            for (int i = 0; i < 3; i++)
            {
                _posGuardHoldMs[i] = 0.0;
                _posGuardTripped[i] = false;
            }
            return;
        }

        if (Environment.TickCount64 < _posGuardGraceUntilTick)
        {
            for (int i = 0; i < 3; i++)
            {
                _posGuardHoldMs[i] = 0.0;
            }
            return;
        }

        int protectMa = Math.Clamp(PositionCurrentProtectMa, 50, 1200);
        byte disableMask = 0;
        var trippedNames = new System.Collections.Generic.List<string>(3);

        for (int i = 0; i < 3; i++)
        {
            var joint = Joints[i];
            if (!joint.IsJointEnabled)
            {
                _posGuardHoldMs[i] = 0.0;
                if (_posGuardTripped[i])
                {
                    trippedNames.Add($"J{i + 1}已断使能");
                }
                continue;
            }

            // 若用户重新使能了该手指，清除旧的触发标记并重新开始监测
            if (_posGuardTripped[i])
            {
                _posGuardTripped[i] = false;
            }

            double absCurMa = Math.Abs((double)joint.CurrentMa);
            if (absCurMa >= protectMa)
            {
                _posGuardHoldMs[i] += dt * 1000.0;
                if (_posGuardHoldMs[i] >= PositionProtectHoldMs)
                {
                    _posGuardHoldMs[i] = 0.0;
                    _posGuardTripped[i] = true;
                    disableMask |= (byte)(1 << i);

                    // 立即关闭该手指使能并同步当前实际角度，防止再次使能冲位
                    joint.IsJointEnabled = false;
                    joint.TargetAngleDeg = joint.CurrentAngleDeg;
                    joint.InterpolatedAngleDeg = joint.CurrentAngleDeg;
                    joint.CurrentVelocityDegS = 0.0;
                    if (i < _lastCoordinatedTargets.Length)
                    {
                        _lastCoordinatedTargets[i] = joint.CurrentAngleDeg;
                    }
                    _isCoordinatedPlannerInit = false;
                    targets[i] = (short)Math.Round(joint.CurrentAngleDeg * 100.0);

                    trippedNames.Add($"J{i + 1}已断使能");
                    AddLog("WARN", "过流断使能",
                        $"J{i + 1} 相电流 {absCurMa:F0}mA 超过设定阈值 {protectMa}mA (持续 {PositionProtectHoldMs:F0}ms)，已自动关闭 J{i + 1} 使能卸力");
                }
            }
            else
            {
                _posGuardHoldMs[i] = 0.0;
            }
        }

        if (disableMask != 0)
        {
            _worker.PostSysCtrl(Protocols.ProtocolConstants.SysCtrlDisable, disableMask);
        }

        long now = Environment.TickCount64;
        if (disableMask != 0 || now - _pgLastUiTick >= 150)
        {
            _pgLastUiTick = now;
            string status = trippedNames.Count > 0
                ? string.Join(" ", trippedNames)
                : $"监测中 ({protectMa}mA)";
            System.Windows.Application.Current?.Dispatcher.BeginInvoke(() =>
            {
                PositionCurrentGuardStatusText = status;
            });
        }
    }
}
