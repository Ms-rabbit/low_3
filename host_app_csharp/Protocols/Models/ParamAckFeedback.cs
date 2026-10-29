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
        0x05 => "应变片故障策略 (0:停止力控, 1:保持)",
        0x10 => "弯曲指最大夹持力上限 (mN)",
        0x11 => "弯曲指力控刚度 (0.01 N/°)",
        0x12 => "弯曲指微力灵敏度 (mN)",
        0x20 => "弯曲关节最小限位 (0.01°)",
        0x21 => "弯曲关节最大限位 (0.01°)",
        0x22 => "侧摆关节最小限位 (0.01°)",
        0x23 => "侧摆关节最大限位 (0.01°)",
        0x24 => "弯曲关节最大速度 (pulse/s)",
        0x25 => "侧摆位置 PID Kp (0.01)",
        0x30 => "应变片零点基线 Offset (count)",
        0x31 => "应变片标定斜率 (0.0001 N/ct)",
        0x32 => "J1(拇指) S1 上电标定基准",
        0x33 => "J1(拇指) S2 上电标定基准",
        0x34 => "J2(食指) S1 上电标定基准",
        0x35 => "J2(食指) S2 上电标定基准",
        0x36 => "J3(中指) S1 上电标定基准",
        0x37 => "J3(中指) S2 上电标定基准",
        0x40 => "J1 霍尔零位偏置 (count)",
        0x41 => "J2 霍尔零位偏置 (count)",
        0x42 => "J3 霍尔零位偏置 (count)",
        0x43 => "J4 霍尔零位偏置 (count)",
        0x44 => "J5 霍尔零位偏置 (count)",
        0x50 => "侧摆霍尔滤波 Alpha (0.01)",
        0x51 => "弯曲磁编码滤波 Alpha (0.01)",
        0x52 => "温度低通滤波 Alpha (0.01)",
        0x53 => "TinyEKF 过程噪声 Q (0.001)",
        0x54 => "TinyEKF 测量噪声 R (0.01)",
        0xF0 => "恢复出厂设置操作",
        0xFF => "Flash 参数固化操作",
        _ => $"参数 ID: 0x{ParamId:X2}"
    };

    public byte Status { get; init; } // 0: 成功, 1: 参数非法, 2: Flash写入失败
    public string StatusText => Status switch
    {
        0 => "✔ 操作成功生效",
        1 => "⚠️ 参数非法或超限",
        2 => "❌ Flash 写入失败",
        _ => $"状态码 {Status}"
    };

    public int ParamVal { get; init; }
}
