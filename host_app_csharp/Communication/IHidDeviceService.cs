using System;

namespace HandHostApp.Communication;

/// <summary>
/// HID 通信服务接口
/// </summary>
public interface IHidDeviceService : IDisposable
{
    /// <summary>
    /// 当前是否已连接设备
    /// </summary>
    bool IsConnected { get; }

    /// <summary>
    /// 设备路径
    /// </summary>
    string? DevicePath { get; }

    /// <summary>
    /// 尝试连接指定 VID/PID 的 HID 设备
    /// </summary>
    bool TryConnect(int vendorId, int productId);

    /// <summary>
    /// 断开并关闭连接
    /// </summary>
    void Close();

    /// <summary>
    /// 写入定长 64 字节报告
    /// </summary>
    bool WriteReport(byte[] report64);

    /// <summary>
    /// 读取定长报告
    /// </summary>
    /// <param name="timeoutMs">超时毫秒数</param>
    byte[]? ReadReport(int timeoutMs);
}
