using System;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 灵巧手 47 字节高频综合状态遥测快照 (CMD_STATUS_FEEDBACK = 0x12)
/// </summary>
public sealed class HandStatusFeedback
{
    /// <summary>
    /// 接收时间戳
    /// </summary>
    public DateTime Timestamp { get; init; } = DateTime.Now;

    /// <summary>
    /// 数据类型区分位: 固定为 0x01 (DATA_TYPE_OBSERVE)
    /// </summary>
    public byte DataType { get; init; } = ProtocolConstants.DataTypeObserve;

    /// <summary>
    /// 预留扩展区分位: 默认填充 0x00
    /// </summary>
    public byte Reserved { get; init; } = 0x00;

    /// <summary>
    /// 3 弯曲手指第二阶段 (指中蜷缩) 状态掩码 (Bit 0..2)
    /// </summary>
    public byte StageMask { get; init; } = 0x00;

    /// <summary>
    /// 3 弯曲手指指中实际蜷缩角度 (0 ~ 60°)
    /// </summary>
    public double[] MidAnglesDeg { get; init; } = new double[3];

    /// <summary>
    /// 5 关节目标规划角度 (单位: 角度 °, 转换自 raw / 100.0)
    /// </summary>
    public double[] TargetAnglesDeg { get; init; } = new double[5];

    /// <summary>
    /// 5 关节原始目标角度 (单位: 0.01°)
    /// </summary>
    public short[] TargetAnglesRaw { get; init; } = new short[5];

    /// <summary>
    /// 3 弯曲指尖/指节标定接触力 (单位: mN)
    /// </summary>
    public ushort[] ContactForcesMn { get; init; } = new ushort[3];

    /// <summary>
    /// 主控板载核心温度 (单位: 摄氏度 °C, 转换自 raw / 10.0)
    /// </summary>
    public double BoardTempDegC { get; init; } = 32.0;

    /// <summary>
    /// 主控板载核心温度原始码 (单位: 0.1°C)
    /// </summary>
    public ushort BoardTempRaw { get; init; } = 320;

    /// <summary>
    /// 系统运行状态 (0x00: 待机失能; 0x01: 正常运行; 0xFF: 保护故障锁死)
    /// </summary>
    public byte SysStateRaw { get; init; }

    /// <summary>
    /// 系统状态文本描述
    /// </summary>
    public string SysStateText => SysStateRaw switch
    {
        0x00 => "待机失能 (Disabled)",
        0x01 => "正常运行 (Running)",
        0xFF => "故障锁死 (Fault)",
        _ => $"未知 (0x{SysStateRaw:X2})"
    };

    /// <summary>
    /// 16 位系统状态与故障原始复合字
    /// </summary>
    public ushort ErrCode { get; init; }

    /// <summary>
    /// 真实物理硬件故障字 (屏蔽接触与力控状态位)
    /// </summary>
    public ushort FaultCode => (ushort)(ErrCode & ProtocolConstants.FaultMask);

    /// <summary>
    /// 故障代码十六进制字符串 (仅包含真实故障，正常无故障时恒为 0x0000)
    /// </summary>
    public string ErrCodeHex => $"0x{FaultCode:X4}";

    /// <summary>
    /// 原始 16 位遥测字十六进制字符串
    /// </summary>
    public string RawErrCodeHex => $"0x{ErrCode:X4}";

    // 故障标志解析
    public bool IsBusOverVoltage => (ErrCode & ProtocolConstants.ErrBusOverVoltage) != 0;
    public bool IsBusUnderVoltage => (ErrCode & ProtocolConstants.ErrBusUnderVoltage) != 0;
    public bool IsOverTemperature => (ErrCode & ProtocolConstants.ErrOverTemperature) != 0;
    public bool IsUsbTimeout => (ErrCode & ProtocolConstants.ErrUsbTimeout) != 0;
    public bool IsJoint0OverCurrent => (ErrCode & ProtocolConstants.ErrJoint0OverCurrent) != 0;
    public bool IsJoint1OverCurrent => (ErrCode & ProtocolConstants.ErrJoint1OverCurrent) != 0;
    public bool IsJoint2OverCurrent => (ErrCode & ProtocolConstants.ErrJoint2OverCurrent) != 0;
    public bool IsJoint3OverCurrent => (ErrCode & ProtocolConstants.ErrJoint3OverCurrent) != 0;
    public bool IsJoint4OverCurrent => (ErrCode & ProtocolConstants.ErrJoint4OverCurrent) != 0;
    public bool IsTargetOutOfRange => (ErrCode & ProtocolConstants.ErrTargetOutOfRange) != 0;
    public bool IsEstopActive => (ErrCode & ProtocolConstants.ErrEstopActive) != 0;
    public bool IsStrainSensorFault => (ErrCode & ProtocolConstants.ErrStrainSensorFault) != 0;

    /// <summary>
    /// 是否存在严重致命停机故障 (过压、欠压、超温、超时、堵转过流，或系统保护锁死 0xFF)
    /// 注意：0x0080 为目标限位提示，0x0200~0x1000 为触觉微触与力饱和状态，不属于系统致命停机故障
    /// </summary>
    /// <summary>
    /// 是否存在硬件致命停机故障锁死 (仅在硬件明确处于保护锁死 0xFF 状态或急停生效时为 true)
    /// 非致命传感器漂移或电压预警仅记录状态与日志，不阻断运动与使能控制通道
    /// </summary>
    public bool HasFatalFault => SysStateRaw == 0xFF || IsEstopActive;

    /// <summary>
    /// 是否存在任何硬件故障或告警 (包括应变片断线/饱和、过欠压、超温、超时、堵转或保护锁死)
    /// 用于 UI 状态胶囊着色与告警呈现
    /// </summary>
    public bool HasFault => FaultCode != 0 || SysStateRaw == 0xFF;

    /// <summary>
    /// 5 关节实时物理角度 (单位: 角度 °, 转换自 raw / 100.0)
    /// 索引 0..2: 弯曲 1~3 (J1~J3)
    /// 索引 3..4: 侧摆 4~5 (J4~J5)
    /// </summary>
    public double[] AnglesDeg { get; init; } = new double[5];

    /// <summary>
    /// 5 关节原始角度 (单位: 0.01°)
    /// </summary>
    public short[] AnglesRaw { get; init; } = new short[5];

    /// <summary>
    /// 5 关节实时相电流 / 转矩 (单位: mA)
    /// </summary>
    public short[] CurrentsMa { get; init; } = new short[5];

    /// <summary>
    /// 5 关节驱动温度 (单位: 摄氏度 °C, 转换自 raw / 10.0)
    /// </summary>
    public double[] TemperaturesDegC { get; init; } = new double[5];

    /// <summary>
    /// 5 关节原始驱动温度 (单位: 0.1°C)
    /// </summary>
    public ushort[] TemperaturesRaw { get; init; } = new ushort[5];

    /// <summary>
    /// 3 弯曲指尖应变片 1 滤波值 (Node 1~3, 主拉压载荷, 去皮滤波后有符号计数值)
    /// </summary>
    public short[] Strain1 { get; init; } = new short[3];

    /// <summary>
    /// 3 弯曲指尖应变片 2 滤波值 (Node 1~3, 侧偏分向载荷, 去皮滤波后有符号计数值)
    /// </summary>
    public short[] Strain2 { get; init; } = new short[3];

    /// <summary>
    /// 主控板 RGB 状态指示模式
    /// </summary>
    public byte RgbState { get; init; }

    /// <summary>
    /// 主控板散热风扇 / 气泵工作状态
    /// </summary>
    public byte PumpState { get; init; }

    /// <summary>
    /// 5 关节芯片磁编码器绝对物理角度 (单位: °, 来自关节端 KTH7823 霍尔磁编码芯片，非电机内部编码器)
    /// 索引 0..2: 弯曲 1~3 (J1~J3) 关节轴端芯片磁编码绝对角度
    /// 索引 3..4: 侧摆 4~5 (J4~J5) 关节轴端芯片磁编码绝对角度
    /// </summary>
    public double[] MagEncodersDeg { get; init; } = new double[5];

    /// <summary>
    /// 5 关节芯片磁编码器原始码值 (16位绝对值，0~65535 对应 0~360°)
    /// </summary>
    public ushort[] MagEncodersRaw { get; init; } = new ushort[5];

    /// <summary>
    /// 3 弯曲指尖微力接触状态 (Node 1~3, FR-FC-007)
    /// </summary>
    public bool[] IsContacted { get; init; } = new bool[3];

    /// <summary>
    /// 3 弯曲指尖实时解算物理作用力 (单位: N, FR-FC-007)
    /// </summary>
    public double[] ForcesN { get; init; } = new double[3];

    /// <summary>
    /// 夹持力是否达到配置上限进入力控恒力保持 (FR-FC-006)
    /// </summary>
    public bool IsForceSaturated { get; init; }
}
