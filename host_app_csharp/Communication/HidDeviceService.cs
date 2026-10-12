using System;
using System.IO;
using System.Linq;
using HidSharp;

namespace HandHostApp.Communication;

/// <summary>
/// 基于工业级 HidSharp 的 Windows USB Custom HID 通信服务
/// 特性：
/// 1. 基于托管 SafeFileHandle 与 FileStream 封装，杜绝任何 AccessViolationException 与 0x80131506 闪退
/// 2. 严格对齐 Python hid 驱动的 64/65 字节中断端点收发语义
/// 3. 区分单次读写超时与物理硬件拔出：超时不重置句柄，仅物理断开 (IOException) 才重连
/// </summary>
public sealed class HidDeviceService : IHidDeviceService
{
    private HidDevice? _device;
    private HidStream? _stream;
    private readonly object _syncLock = new();
    private byte[]? _readBuffer;
    private byte[]? _writeBuffer;

    public bool IsConnected
    {
        get
        {
            lock (_syncLock)
            {
                return _stream != null && _stream.CanWrite && _stream.CanRead;
            }
        }
    }

    public string? DevicePath => _device?.DevicePath;

    public bool TryConnect(int vendorId, int productId)
    {
        lock (_syncLock)
        {
            if (_stream != null && _stream.CanWrite)
            {
                return true;
            }

            try
            {
                Close();

                var targetDevice = DeviceList.Local.GetHidDevices(vendorId, productId).FirstOrDefault();
                if (targetDevice == null)
                {
                    return false;
                }

                if (targetDevice.TryOpen(out var stream))
                {
                    stream.ReadTimeout = 20;  // 20ms 超时，与单片机 25ms 周期匹配
                    stream.WriteTimeout = 50; // 50ms 写入超时

                    _device = targetDevice;
                    _stream = stream;

                    int maxIn = targetDevice.GetMaxInputReportLength();
                    int maxOut = targetDevice.GetMaxOutputReportLength();

                    _readBuffer = new byte[Math.Max(maxIn, 65)];
                    _writeBuffer = new byte[Math.Max(maxOut, 65)];

                    return true;
                }
            }
            catch
            {
                Close();
            }

            return false;
        }
    }

    public void Close()
    {
        lock (_syncLock)
        {
            if (_stream != null)
            {
                try
                {
                    _stream.Close();
                    _stream.Dispose();
                }
                catch
                {
                    // 忽略底层流释放异常
                }
                finally
                {
                    _stream = null;
                }
            }
            _device = null;
            _readBuffer = null;
            _writeBuffer = null;
        }
    }

    public bool WriteReport(byte[] report64)
    {
        lock (_syncLock)
        {
            if (_stream == null || _writeBuffer == null)
            {
                return false;
            }

            try
            {
                // HID Report ID 位于字节 0 (0x00)，有效载荷 64 字节紧随其后
                _writeBuffer[0] = 0x00;
                int copyLen = Math.Min(report64.Length, _writeBuffer.Length - 1);
                Buffer.BlockCopy(report64, 0, _writeBuffer, 1, copyLen);
                if (1 + copyLen < _writeBuffer.Length)
                {
                    Array.Clear(_writeBuffer, 1 + copyLen, _writeBuffer.Length - (1 + copyLen));
                }

                _stream.Write(_writeBuffer, 0, _writeBuffer.Length);
                return true;
            }
            catch (TimeoutException)
            {
                // 单次写入超时（总线暂忙），不关闭设备，保持在线状态继续下一周期
                return false;
            }
            catch (IOException)
            {
                // 物理设备被拔出或链路断开
                Close();
                return false;
            }
            catch (Exception)
            {
                return false;
            }
        }
    }

    public byte[]? ReadReport(int timeoutMs)
    {
        lock (_syncLock)
        {
            if (_stream == null || _readBuffer == null)
            {
                return null;
            }

            try
            {
                _stream.ReadTimeout = timeoutMs;
                int bytesRead = _stream.Read(_readBuffer, 0, _readBuffer.Length);
                if (bytesRead > 0)
                {
                    byte[] result = new byte[bytesRead];
                    Buffer.BlockCopy(_readBuffer, 0, result, 0, bytesRead);
                    return result;
                }
            }
            catch (TimeoutException)
            {
                // 正常的等待超时（单片机未到遥测回包时刻），保持连接，绝不断开
                return null;
            }
            catch (IOException)
            {
                // 硬件物理断开
                Close();
                return null;
            }
            catch (Exception)
            {
                return null;
            }

            return null;
        }
    }

    public void Dispose()
    {
        Close();
    }
}
