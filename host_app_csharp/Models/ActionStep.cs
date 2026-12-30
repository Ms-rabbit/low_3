using System;
using System.Text.Json.Serialization;
using CommunityToolkit.Mvvm.ComponentModel;

namespace HandHostApp.Models;

/// <summary>
/// 动作序列单步分解动作模型 (支持纯位置模式与电流抓握混合模式，100% 兼容旧版 JSON)
/// </summary>
public partial class ActionStep : ObservableObject
{
    public int StepIndex { get; init; }

    /// <summary>
    /// 步骤控制模式: "Position" (纯位置控制，默认) 或 "CurrentGrasp" (自适应电流抓握锁位)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(IsCurrentGraspStep))]
    [NotifyPropertyChangedFor(nameof(ModeDisplayText))]
    private string _mode = "Position";

    [ObservableProperty]
    private double _angleJ1;

    [ObservableProperty]
    private double _angleJ2;

    [ObservableProperty]
    private double _angleJ3;

    [ObservableProperty]
    private double _midJ1;

    [ObservableProperty]
    private double _midJ2;

    [ObservableProperty]
    private double _midJ3;

    [ObservableProperty]
    private double _angleJ4;

    [ObservableProperty]
    private double _angleJ5;

    [ObservableProperty]
    private int _speed = 100;

    [ObservableProperty]
    private int _delayMs = 1000;

    // =========================================================================
    // 电流抓握混合模式专用参数 (仅 Mode == "CurrentGrasp" 时生效，旧 JSON 缺省自动使用默认值)
    // =========================================================================

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(ModeDisplayText))]
    private int _currentThresholdMa = 80;

    [ObservableProperty]
    private double _closeSpeedDegS = 15.0;

    [ObservableProperty]
    private double _preloadDeg = 0.0;

    [ObservableProperty]
    private int _holdMs = 40;

    [ObservableProperty]
    private bool _enableJ1 = true;

    [ObservableProperty]
    private bool _enableJ2 = true;

    [ObservableProperty]
    private bool _enableJ3 = true;

    [ObservableProperty]
    private bool _useDeltaBaseline = true;

    [ObservableProperty]
    private bool _disableOnLatch = true;

    /// <summary>
    /// 在动作序列中执行电流抓握步骤时，是否跳过重复预张开（默认 true，直接从上一步预备姿态无缝闭合）
    /// </summary>
    [ObservableProperty]
    private bool _skipPreOpen = true;

    [JsonIgnore]
    public bool IsCurrentGraspStep => string.Equals(Mode, "CurrentGrasp", StringComparison.OrdinalIgnoreCase);

    [JsonIgnore]
    public string ModeDisplayText => IsCurrentGraspStep
        ? $"⚡ 电流({CurrentThresholdMa}mA)"
        : "📍 位置";
}
