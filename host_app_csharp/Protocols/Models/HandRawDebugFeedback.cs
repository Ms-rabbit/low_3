using System;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 科研调试原始数据上报载荷模型 (CMD_RAW_DEBUG_FEEDBACK = 0x15, N=46)
/// 专用于底层传感器信号分析、裸 ADC 采样监视、无滤波霍尔原始计数值分析
/// </summary>
public sealed class HandRawDebugFeedback
{
    /// <summary>
    /// 接收时间戳
    /// </summary>
    public DateTime Timestamp { get; init; } = DateTime.Now;

    /// <summary>
    /// 数据类型区分位: 固定为 0x02 (DATA_TYPE_RAW_DEBUG)
    /// </summary>
    public byte DataType { get; init; } = ProtocolConstants.DataTypeRawDebug;

    /// <summary>
    /// 预留扩展区分位: 默认填充 0x00
    /// </summary>
    public byte Reserved { get; init; } = 0x00;

    /// <summary>
    /// 5 路霍尔传感器底层原始采样计数值 (0~65535 Counts)
    /// 索引 0..2: 弯曲 1~3 (J1~J3) 霍尔轴端原始计数值
    /// 索引 3..4: 侧摆 4~5 (J4~J5) 霍尔轴端原始计数值
    /// </summary>
    public ushort[] RawHall { get; init; } = new ushort[5];

    /// <summary>
    /// 3 弯曲指尖应变片 1 去皮滤波采样计数值 (有符号计数值)
    /// </summary>
    public short[] RawStrain1 { get; init; } = new short[3];

    /// <summary>
    /// 3 弯曲指尖应变片 2 去皮滤波采样计数值 (有符号计数值)
    /// </summary>
    public short[] RawStrain2 { get; init; } = new short[3];

    /// <summary>
    /// 3 弯曲指 TMC6460 电机底层原始脉冲计数值
    /// </summary>
    public int[] MotorPosRaw { get; init; } = new int[3];

    /// <summary>
    /// 3 弯曲指 TMC6460 电机底层原始力矩电流计数值
    /// </summary>
    public short[] MotorTqeRaw { get; init; } = new short[3];

    /// <summary>
    /// 5 关节温度传感器原始 ADC 码值 (索引 0..2: 弯曲 J1~J3, 索引 3..4: 侧摆 J4~J5)
    /// </summary>
    public ushort[] RawTemps { get; init; } = new ushort[5];

    /// <summary>
    /// 2 侧摆指温度传感器原始 ADC 码值 (向下兼容)
    /// </summary>
    public ushort[] WaveRawTemp { get; init; } = new ushort[2];

    /// <summary>
    /// 是否包含扩展的 TMC6460 驱动芯片结温与诊断状态字段 (Payload >= 58B)
    /// </summary>
    public bool HasChipTelemetry { get; init; }

    /// <summary>
    /// 3 弯曲指 TMC6460 驱动芯片结温 (°C, 0~255, 与电机 NTC 温度分离)
    /// </summary>
    public byte[] ChipTemps { get; init; } = new byte[3];

    /// <summary>
    /// 3 弯曲指 TMC6460 驱动芯片实时诊断状态位 (见 ProtocolConstants.TmcDiag*)
    /// </summary>
    public byte[] TmcDiagFlags { get; init; } = new byte[3];
}
