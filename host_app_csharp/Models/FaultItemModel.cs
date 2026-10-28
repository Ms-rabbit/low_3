using System;
using CommunityToolkit.Mvvm.ComponentModel;

namespace HandHostApp.Models;

/// <summary>
/// 上位机多故障码展示与管理视图模型
/// 专门用于【故障诊断与安全保护】版块展示与多故障并发监控
/// 覆盖 FRSAF004 ~ FRSAF008 安全保护功能
/// </summary>
public partial class FaultItemModel : ObservableObject
{
    [ObservableProperty]
    private ushort _code;

    [ObservableProperty]
    private string _codeHex = "0x0000";

    [ObservableProperty]
    private string _name = "未知故障";

    [ObservableProperty]
    private string _category = "系统异常";

    [ObservableProperty]
    private string _requirementId = "FRSAF008";

    [ObservableProperty]
    private string _level = "告警 (WARN)";

    [ObservableProperty]
    private string _levelBadgeBg = "#FEF3C7";

    [ObservableProperty]
    private string _levelBadgeFg = "#B45309";

    [ObservableProperty]
    private string _targetJoint = "整机系统";

    [ObservableProperty]
    private byte _jointId = 0;

    [ObservableProperty]
    private bool _isFatal = false;

    [ObservableProperty]
    private bool _isClearable = true;

    [ObservableProperty]
    private bool _isCleared = false;

    [ObservableProperty]
    private DateTime _triggerTime = DateTime.Now;

    public string TriggerTimeString => TriggerTime.ToString("HH:mm:ss.fff");

    [ObservableProperty]
    private string _description = string.Empty;

    [ObservableProperty]
    private string _actionTaken = "上报故障码";

    [ObservableProperty]
    private string _statusText = "🔴 激活中";

    [ObservableProperty]
    private string _statusColor = "#DC2626";
}
