using System;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 硬件与固件版本信息应答载荷模型 (CMD_VERSION_QUERY = 0x10)
/// </summary>
public sealed class VersionInfoFeedback
{
    public DateTime Timestamp { get; init; } = DateTime.Now;

    public string HwVersion { get; init; } = "v1.0.0";
    public string FwVersion { get; init; } = "v2.1.0";
    public byte DeviceType { get; init; } = 0x03;
    public string DeviceTypeName => DeviceType switch
    {
        0x03 => "3指5自由度低自由度灵巧手 (low_master)",
        _ => $"未知类型 (0x{DeviceType:X2})"
    };

    public string BuildDate { get; init; } = string.Empty;
    public string BuildTime { get; init; } = string.Empty;
}
