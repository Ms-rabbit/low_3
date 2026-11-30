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

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(MinAngle))]
    private double _customMinAngle = double.NaN;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(MaxAngle))]
    private double _customMaxAngle = double.NaN;

    public double MinAngle => !double.IsNaN(CustomMinAngle) ? CustomMinAngle : (IsWaveJoint ? -40.0 : -100.0);
    public double MaxAngle => !double.IsNaN(CustomMaxAngle) ? CustomMaxAngle : (IsWaveJoint ? 90.0 : 30.0);

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayAngleText))]
    private ushort _rawHallCount;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayForceText))]
    private short _rawStrain1Adc;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayForceText))]
    private short _rawStrain2Adc;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayMotorText))]
    private int _rawMotorPos;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayMotorText))]
    private short _rawMotorTqe;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayAngleText))]
    [NotifyPropertyChangedFor(nameof(DisplayForceText))]
    [NotifyPropertyChangedFor(nameof(DisplayMagText))]
    [NotifyPropertyChangedFor(nameof(DisplayMotorText))]
    [NotifyPropertyChangedFor(nameof(DataModeBadgeText))]
    [NotifyPropertyChangedFor(nameof(DataModeBadgeBg))]
    [NotifyPropertyChangedFor(nameof(DataModeBadgeFg))]
    private bool _isRawViewMode;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(MotionStatusText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorToolTip))]
    [NotifyPropertyChangedFor(nameof(DisplayAngleText))]
    private double _targetAngleDeg;

    /// <summary>
    /// 第二阶段 (指中蜷缩) 目标角度 (0 ~ 60°)
    /// </summary>
    [ObservableProperty]
    private double _midTargetAngleDeg = 0.0;

    /// <summary>
    /// 第二阶段 (指中蜷缩) 实际解算角度 (0 ~ 60°)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(TrackingErrorText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorToolTip))]
    private double _midCurrentAngleDeg = 0.0;

    /// <summary>
    /// 当前是否处于第二阶段 (指中蜷缩已介入)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(StageStatusText))]
    [NotifyPropertyChangedFor(nameof(MotionStatusText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorToolTip))]
    [NotifyPropertyChangedFor(nameof(DisplayAngleText))]
    private bool _isStage2Active = false;

    public string StageStatusText => IsWaveJoint ? string.Empty : (IsStage2Active ? "阶段2: 指中蜷缩介入" : "阶段1: 指根闭环");

    /// <summary>
    /// 梯形插补器当前实时规划指令输出角度 (°)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(TrackingErrorToolTip))]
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
    [NotifyPropertyChangedFor(nameof(DisplayAngleText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorToolTip))]
    private double _currentAngleDeg;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayMotorText))]
    private short _currentMa;

    [ObservableProperty]
    private double _temperatureDegC;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayForceText))]
    private short _strain1;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayForceText))]
    private short _strain2;

    /// <summary>
    /// 关节输出轴端 KTH7823 芯片磁编码绝对角度 (°)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayMagText))]
    private double _magEncoderAngleDeg;

    /// <summary>
    /// 关节输出轴端 KTH7823 芯片磁编码 16 位原始绝对码值 (0~65535)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(DisplayMagText))]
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
    private double _inPositionToleranceDeg = 2.0;

    /// <summary>
    /// 实时跟踪误差绝对值 (度)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(TrackingErrorText))]
    [NotifyPropertyChangedFor(nameof(TrackingErrorToolTip))]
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
    [NotifyPropertyChangedFor(nameof(DisplayForceText))]
    private double _forceN = 0.0;

    /// <summary>
    /// 根据当前数据流模式（实际数据 vs 原始数据）格式化展示角度或原始霍尔计数
    /// </summary>
    public string DisplayAngleText => IsRawViewMode 
        ? $"霍尔原始: {RawHallCount} cts" 
        : (!IsWaveJoint && (IsStage2Active || TargetAngleDeg < -40.0)
            ? $"基节: {CurrentAngleDeg:F1}°" 
            : $"实测: {CurrentAngleDeg:F1}°");

    /// <summary>
    /// 跟踪误差或第二阶段中节卷曲展示文本 (方案 A + 方案 B 融合)
    /// 第一阶段 / 侧摆: "误差: 0.2°"
    /// 第二阶段卷曲: "中节: 45.0° (误差: 0.1°)"
    /// </summary>
    public string TrackingErrorText
    {
        get
        {
            if (IsRawViewMode)
            {
                return $"误差: {TrackingErrorDeg:F1}°";
            }
            if (!IsWaveJoint && (IsStage2Active || TargetAngleDeg < -40.0))
            {
                return $"中节: {MidCurrentAngleDeg:F1}° (误差: {TrackingErrorDeg:F1}°)";
            }
            return $"误差: {TrackingErrorDeg:F1}°";
        }
    }

    /// <summary>
    /// 误差栏悬浮详细诊断提示
    /// </summary>
    public string TrackingErrorToolTip
    {
        get
        {
            if (!IsWaveJoint && (IsStage2Active || TargetAngleDeg < -40.0))
            {
                return $"关节: {Name}\n基节实测: {CurrentAngleDeg:F1}° (贴合底座限位)\n中节卷曲解算: {MidCurrentAngleDeg:F1}°\n目标行程: {TargetAngleDeg:F1}°\n插补驱动行程: {InterpolatedAngleDeg:F1}°\n驱动闭环误差: {TrackingErrorDeg:F1}°";
            }
            return $"关节: {Name}\n目标角度: {TargetAngleDeg:F1}°\n实测角度: {CurrentAngleDeg:F1}°\n跟踪误差: {TrackingErrorDeg:F1}°";
        }
    }

    /// <summary>
    /// 根据当前数据流模式格式化展示指尖解算作用力或惠斯通电桥裸 ADC
    /// </summary>
    public string DisplayForceText => IsRawViewMode 
        ? $"原始应变: S1={RawStrain1Adc} | S2={RawStrain2Adc}" 
        : $"应变: S1={Strain1} | S2={Strain2} ({ForceN:F2}N)";

    /// <summary>
    /// 芯片磁编码展示
    /// </summary>
    public string DisplayMagText => IsRawViewMode 
        ? $"磁编: {MagEncoderRaw} raw" 
        : $"磁编: {MagEncoderAngleDeg:F1}°";

    /// <summary>
    /// 电机原始状态或工作电流展示
    /// </summary>
    public string DisplayMotorText => IsRawViewMode 
        ? (IsWaveJoint ? $"舵机温度: {RawMotorPos} ADC" : $"脉冲: {RawMotorPos} | 扭矩: {RawMotorTqe}") 
        : (IsWaveJoint ? "状态: 正常" : $"电流: {CurrentMa} mA");

    public string DataModeBadgeText => IsRawViewMode ? "🔬 原始数据" : "👁️ 实际数据";
    public string DataModeBadgeBg => IsRawViewMode ? "#F3E8FF" : "#EFF6FF";
    public string DataModeBadgeFg => IsRawViewMode ? "#7E22CE" : "#2563EB";

    /// <summary>
    /// 运动状态文本描述 (融合到位判定与实时角速度/正反转方向 - FR-ANG-005)
    /// </summary>
    public string MotionStatusText
    {
        get
        {
            if (!IsJointEnabled) return "已卸力";

            // 第二阶段欠驱动卷曲判定 (方案 A + 方案 B 融合)
            bool isStage2Target = !IsWaveJoint && TargetAngleDeg < -40.0;
            if (isStage2Target)
            {
                return IsReached ? "已到位 (第二阶段卷曲)" : "第二阶段卷曲中...";
            }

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
