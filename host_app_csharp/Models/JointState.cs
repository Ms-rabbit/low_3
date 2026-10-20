using CommunityToolkit.Mvvm.ComponentModel;
using HandHostApp.Utils;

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

    /// <summary>
    /// 梯形插补器当前实时规划指令输出角度 (°)
    /// </summary>
    [ObservableProperty]
    private double _interpolatedAngleDeg;

    /// <summary>
    /// 最大允许运动速度 (°/s)，默认 45°/s，范围 5 ~ 180°/s
    /// </summary>
    [ObservableProperty]
    private double _maxVelocityDegS = 45.0;

    /// <summary>
    /// 最大允许运动加速度 (°/s²)，默认 90°/s²，范围 10 ~ 400°/s²
    /// </summary>
    [ObservableProperty]
    private double _maxAccelerationDegS2 = 90.0;

    /// <summary>
    /// 插补器当前运动速度 (°/s)
    /// </summary>
    public double CurrentVelocityDegS { get; set; } = 0.0;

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

    /// <summary>
    /// 关节输出轴端 KTH7823 芯片磁编码绝对角度 (°)
    /// </summary>
    [ObservableProperty]
    private double _magEncoderAngleDeg;

    /// <summary>
    /// 关节输出轴端 KTH7823 芯片磁编码 16 位原始绝对码值 (0~65535)
    /// </summary>
    [ObservableProperty]
    private ushort _magEncoderRaw;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(JointEnableStatusText))]
    [NotifyPropertyChangedFor(nameof(MotionStatusText))]
    private bool _isJointEnabled;

    public string JointEnableStatusText => IsJointEnabled ? "闭环使能" : "卸力释放";

    /// <summary>
    /// 关节运动到位状态 (true: 已到达目标位置; false: 正在向目标运动跟踪中)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(MotionStatusText))]
    private bool _isReached = true;

    /// <summary>
    /// 关节运动方向识别状态 (0: 静止, 1: 正向转动, 2: 反向转动) - FR-ANG-005
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(MotionStatusText))]
    [NotifyPropertyChangedFor(nameof(MotionDirectionText))]
    [NotifyPropertyChangedFor(nameof(MotionDirectionIcon))]
    [NotifyPropertyChangedFor(nameof(IsRotating))]
    private JointMotionDirection _motionDirection = JointMotionDirection.Static;

    /// <summary>
    /// 霍尔角度微分滤波后实时角速度 (°/s, 带正负号) - FR-ANG-005
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(AngularVelocityText))]
    [NotifyPropertyChangedFor(nameof(MotionStatusText))]
    private double _angularVelocityDegS = 0.0;

    /// <summary>
    /// 实时角速度文本展示 (如 "+12.5°/s" 或 "-8.3°/s")
    /// </summary>
    public string AngularVelocityText => $"{AngularVelocityDegS:+0.0;-0.0;0.0}°/s";

    /// <summary>
    /// 运动方向文本 ("静止", "正向转动", "反向转动")
    /// </summary>
    public string MotionDirectionText => MotionDirection switch
    {
        JointMotionDirection.Forward => "正向转动",
        JointMotionDirection.Reverse => "反向转动",
        _ => "静止"
    };

    /// <summary>
    /// 运动方向动态图标 ("•", "↗", "↙")
    /// </summary>
    public string MotionDirectionIcon => MotionDirection switch
    {
        JointMotionDirection.Forward => "↗",
        JointMotionDirection.Reverse => "↙",
        _ => "•"
    };

    /// <summary>
    /// 是否正处于主动旋转运动中 (正转或反转)
    /// </summary>
    public bool IsRotating => MotionDirection != JointMotionDirection.Static;

    /// <summary>
    /// 到位判定容差门限 (°)，弯曲默认 0.5°，侧摆默认 1.5° (可通过上位机界面独立调整)
    /// </summary>
    [ObservableProperty]
    private double _inPositionToleranceDeg = 0.5;

    /// <summary>
    /// 实时跟踪误差绝对值 (度)
    /// </summary>
    [ObservableProperty]
    private double _trackingErrorDeg = 0.0;

    /// <summary>
    /// 指尖微力轻微接触状态 (FR-FC-007)
    /// </summary>
    [ObservableProperty]
    private bool _isContacted;

    /// <summary>
    /// 指尖实时解算物理作用力 (单位: N, FR-FC-007)
    /// </summary>
    [ObservableProperty]
    private double _forceN = 0.0;

    /// <summary>
    /// 运动状态文本描述 (融合到位判定与实时角速度/正反转方向 - FR-ANG-005)
    /// </summary>
    public string MotionStatusText
    {
        get
        {
            if (!IsJointEnabled) return "已卸力";
            if (MotionDirection == JointMotionDirection.Forward)
            {
                return $"正转 {AngularVelocityDegS:+0.0;-0.0;0.0}°/s";
            }
            if (MotionDirection == JointMotionDirection.Reverse)
            {
                return $"反转 {AngularVelocityDegS:+0.0;-0.0;0.0}°/s";
            }
            return IsReached ? "静止 (到位)" : "运动中...";
        }
    }
}
