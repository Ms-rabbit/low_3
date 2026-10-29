using System;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 硬件与固件版本信息应答载荷模型 (CMD_VERSION_QUERY = 0x10)
/// 支持主控与各指节节点的多轴硬件追溯与 96-bit 芯片唯一 UID
/// </summary>
public sealed class VersionInfoFeedback
{
    public DateTime Timestamp { get; init; } = DateTime.Now;

    public byte NodeId { get; init; } = 0;
    public string NodeName => NodeId switch
    {
        0 => "主控板 (low_master)",
        1 => "弯曲关节 1 (J1 拇指)",
        2 => "弯曲关节 2 (J2 食指)",
        3 => "弯曲关节 3 (J3 中指)",
        4 => "侧摆关节 4 (J4 侧摆1)",
        5 => "侧摆关节 5 (J5 侧摆2)",
        _ => $"未知节点 ({NodeId})"
    };

    public string HwVersion { get; init; } = "v1.0.0";
    public string FwVersion { get; init; } = "v2.2.0";
    public byte DeviceType { get; init; } = 0x01;
    public string DeviceTypeName => DeviceType switch
    {
        0x01 => "低自由度灵巧手主控 (Master)",
        0x02 => "弯曲指节伺服驱动 (Bend)",
        0x03 => "侧摆指节直流驱动 (Wave)",
        _ => $"设备类型 (0x{DeviceType:X2})"
    };

    public string BuildDate { get; init; } = string.Empty;
    public string BuildTime { get; init; } = string.Empty;

    public string ChipUid { get; init; } = string.Empty;
}
