using CommunityToolkit.Mvvm.ComponentModel;

namespace HandHostApp.Models;

/// <summary>
/// 动作序列单步分解动作模型 (参考因时灵巧手动作序列设计)
/// </summary>
public partial class ActionStep : ObservableObject
{
    public int StepIndex { get; init; }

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
}
