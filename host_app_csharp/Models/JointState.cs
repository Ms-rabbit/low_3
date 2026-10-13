using CommunityToolkit.Mvvm.ComponentModel;

namespace HandHostApp.Models;

/// <summary>
/// 关节实时感知与目标状态模型
/// </summary>
public partial class JointState : ObservableObject
{
    public int Index { get; init; }
    public string Name { get; init; } = string.Empty;
    public bool IsWaveJoint { get; init; } // true 为侧摆关节，false 为弯曲关节

    public double MinAngle => IsWaveJoint ? -40.0 : -45.0;
    public double MaxAngle => IsWaveJoint ? 90.0 : 45.0;

    [ObservableProperty]
    private double _targetAngleDeg;

    [ObservableProperty]
    private double _currentAngleDeg;

    [ObservableProperty]
    private short _currentMa;

    [ObservableProperty]
    private double _temperatureDegC;

    [ObservableProperty]
    private ushort _strain1;

    [ObservableProperty]
    private ushort _strain2;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(JointEnableStatusText))]
    private bool _isJointEnabled;

    public string JointEnableStatusText => IsJointEnabled ? "闭环使能" : "卸力释放";
}
