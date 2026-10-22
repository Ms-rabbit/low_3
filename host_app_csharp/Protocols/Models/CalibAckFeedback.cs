using System;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 标定执行结果异步应答载荷模型 (CMD_CALIB_ACK = 0x11)
/// </summary>
public sealed class CalibAckFeedback
{
    public DateTime Timestamp { get; init; } = DateTime.Now;

    public byte CalibType { get; init; } // 1: 霍尔标零, 2: 应变片去皮
    public string CalibTypeName => CalibType switch
    {
        1 => "霍尔关节绝对零位标定",
        2 => "应变片微力传感器去皮标零 (Tare)",
        _ => $"未知标定类型 (0x{CalibType:X2})"
    };

    public byte NodeId { get; init; } // 0: 全手, 1~5: 指定关节
    public string NodeName => NodeId switch
    {
        0 => "全手 (All Joints)",
        1 => "J1 拇指弯曲",
        2 => "J2 食指弯曲",
        3 => "J3 中指弯曲",
        4 => "J4 拇指侧摆",
        5 => "J5 中指侧摆",
        _ => $"节点 {NodeId}"
    };

    public byte Status { get; init; } // 0: 成功, 1: 正在标定, 2: 失败
    public string StatusText => Status switch
    {
        0 => "✅ 标定成功",
        1 => "⏳ 正在执行标定...",
        2 => "❌ 标定超限失败",
        _ => $"未知状态 ({Status})"
    };

    public short[] CalibVal { get; init; } = new short[5];
    public ushort ErrCode { get; init; }
}
