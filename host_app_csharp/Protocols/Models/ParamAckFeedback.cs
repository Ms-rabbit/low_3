using System;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 参数读写与持久化应答载荷模型 (CMD_PARAM_ACK = 0x16)
/// </summary>
public sealed class ParamAckFeedback
{
    public DateTime Timestamp { get; init; } = DateTime.Now;

    public byte ParamId { get; init; }
    public string ParamName => ParamId switch
    {
        0x01 => "主动上报周期 (ms)",
        0x02 => "上报数据类型 (1:观看, 2:调试, 3:交替)",
        0x03 => "通信超时阈值 (ms)",
        0x04 => "超时安全策略 (0:失能, 1:就地锁定)",
        0x10 => "弯曲指最大夹持力上限 (mN)",
        0x11 => "弯曲指力控刚度 (0.01 N/°)",
        0x12 => "弯曲指微力灵敏度 (mN)",
        0x20 => "弯曲关节最小限位 (0.01°)",
        0x21 => "弯曲关节最大限位 (0.01°)",
        0x22 => "侧摆关节最小限位 (0.01°)",
        0x23 => "侧摆关节最大限位 (0.01°)",
        0xFF => "Flash 参数固化操作",
        _ => $"参数 ID: 0x{ParamId:X2}"
    };

    public byte Status { get; init; } // 0: 成功, 1: 参数非法, 2: Flash写入失败
    public string StatusText => Status switch
    {
        0 => "✅ 操作成功生效",
        1 => "⚠️ 参数非法或超限",
        2 => "❌ Flash 写入失败",
        _ => $"状态码 {Status}"
    };

    public int ParamVal { get; init; }
}
