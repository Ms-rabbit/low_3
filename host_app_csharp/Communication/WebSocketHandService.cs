using System;
using System.IO;
using System.Net.Sockets;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using HandHostApp.Protocols;
using HandHostApp.Protocols.Models;

namespace HandHostApp.Communication;

/// <summary>
/// 基于 WebSocket 协议的灵巧手通信客户端
/// 严格对齐 server.py (FastAPI WebSocket 端口 5000)
/// 支持自动重连、状态遥测解析、控制指令下发
/// </summary>
public sealed class WebSocketHandService : IDisposable
{
    private ClientWebSocket? _ws;
    private CancellationTokenSource? _cts;
    private readonly SemaphoreSlim _sendLock = new(1, 1);
    private string _wsUrl;
    private bool _isDisposed;

    public event Action<bool>? ConnectionChanged;
    public event Action<HandStatusFeedback>? FeedbackReceived;
    public event Action<string>? LogMessage;

    public bool IsServerConnected => _ws != null && _ws.State == WebSocketState.Open;
    public bool IsHardwareConnected { get; private set; }
    public string ServerUrl => _wsUrl;

    public WebSocketHandService(string wsUrl = "ws://127.0.0.1:5000/ws")
    {
        _wsUrl = wsUrl;
    }

    public static bool CheckPortOpen(string host, int port, int timeoutMs = 250)
    {
        try
        {
            using var tcp = new TcpClient();
            var ar = tcp.BeginConnect(host, port, null, null);
            bool success = ar.AsyncWaitHandle.WaitOne(timeoutMs);
            if (!success) return false;
            tcp.EndConnect(ar);
            return true;
        }
        catch
        {
            return false;
        }
    }

    public void UpdateUrl(string newUrl)
    {
        _wsUrl = newUrl;
        Reconnect();
    }

    public void Start()
    {
        if (_isDisposed) return;
        _cts?.Cancel();
        _cts = new CancellationTokenSource();
        Task.Run(() => WorkerLoopAsync(_cts.Token));
    }

    public void Reconnect()
    {
        _cts?.Cancel();
        _cts = new CancellationTokenSource();
        Task.Run(() => WorkerLoopAsync(_cts.Token));
    }

    private async Task WorkerLoopAsync(CancellationToken ct)
    {
        byte[] buffer = new byte[8192];

        while (!ct.IsCancellationRequested && !_isDisposed)
        {
            try
            {
                _ws?.Dispose();
                _ws = new ClientWebSocket();

                LogMessage?.Invoke($"正在尝试对齐并接入后端服务 ({_wsUrl})...");
                await _ws.ConnectAsync(new Uri(_wsUrl), ct);

                LogMessage?.Invoke($"✅ 成功连接后端端口 ({_wsUrl})！数据中继链路已建立");

                using var ms = new MemoryStream();
                while (_ws.State == WebSocketState.Open && !ct.IsCancellationRequested)
                {
                    ms.SetLength(0);
                    WebSocketReceiveResult result;
                    do
                    {
                        result = await _ws.ReceiveAsync(new ArraySegment<byte>(buffer), ct);
                        if (result.MessageType == WebSocketMessageType.Close)
                        {
                            await _ws.CloseAsync(WebSocketCloseStatus.NormalClosure, "Closing", CancellationToken.None);
                            break;
                        }
                        ms.Write(buffer, 0, result.Count);
                    } while (!result.EndOfMessage);

                    if (result.MessageType == WebSocketMessageType.Text && ms.Length > 0)
                    {
                        string json = Encoding.UTF8.GetString(ms.ToArray());
                        ProcessMessage(json);
                    }
                }
            }
            catch (OperationCanceledException)
            {
                break;
            }
            catch (Exception ex)
            {
                if (IsHardwareConnected)
                {
                    IsHardwareConnected = false;
                    ConnectionChanged?.Invoke(false);
                }
                LogMessage?.Invoke($"后端连接中断 ({_wsUrl}): {ex.Message}，1秒后自动重试...");
                try
                {
                    await Task.Delay(1000, ct);
                }
                catch (OperationCanceledException)
                {
                    break;
                }
            }
        }
    }

    private void ProcessMessage(string json)
    {
        try
        {
            using var doc = JsonDocument.Parse(json);
            var root = doc.RootElement;
            if (!root.TryGetProperty("type", out var typeProp)) return;
            string type = typeProp.GetString() ?? "";

            if (type == "status")
            {
                bool hwConnected = root.TryGetProperty("connected", out var connProp) && connProp.GetBoolean();
                if (hwConnected != IsHardwareConnected)
                {
                    IsHardwareConnected = hwConnected;
                    ConnectionChanged?.Invoke(hwConnected);
                    LogMessage?.Invoke(hwConnected 
                        ? "主板硬件已在线 (经由 Python 后端)" 
                        : "主板硬件已离线 (Python 后端未枚举到设备)");
                }
            }
            else if (type == "feedback")
            {
                if (!IsHardwareConnected)
                {
                    IsHardwareConnected = true;
                    ConnectionChanged?.Invoke(true);
                }

                byte sysStateRaw = 0;
                if (root.TryGetProperty("sys_state_raw", out var ssProp))
                {
                    sysStateRaw = ssProp.GetByte();
                }

                ushort errCode = 0;
                if (root.TryGetProperty("err_code", out var errProp))
                {
                    string errStr = errProp.GetString() ?? "0x0000";
                    if (errStr.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
                    {
                        ushort.TryParse(errStr.Substring(2), System.Globalization.NumberStyles.HexNumber, null, out errCode);
                    }
                }

                double[] anglesDeg = new double[5];
                if (root.TryGetProperty("angles_deg", out var angProp) && angProp.ValueKind == JsonValueKind.Array)
                {
                    int i = 0;
                    foreach (var elem in angProp.EnumerateArray())
                    {
                        if (i < 5) anglesDeg[i++] = elem.GetDouble();
                    }
                }

                short[] currents = new short[5];
                if (root.TryGetProperty("currents_raw", out var curProp) && curProp.ValueKind == JsonValueKind.Array)
                {
                    int i = 0;
                    foreach (var elem in curProp.EnumerateArray())
                    {
                        if (i < 5) currents[i++] = elem.GetInt16();
                    }
                }

                ushort[] tempsRaw = new ushort[5];
                double[] tempsDegC = new double[5];
                if (root.TryGetProperty("temp", out var tempProp) && tempProp.ValueKind == JsonValueKind.Array)
                {
                    int i = 0;
                    foreach (var elem in tempProp.EnumerateArray())
                    {
                        if (i < 5)
                        {
                            ushort val = elem.GetUInt16();
                            tempsRaw[i] = val;
                            tempsDegC[i] = val / 10.0;
                            i++;
                        }
                    }
                }

                ushort[] strain1 = new ushort[3];
                if (root.TryGetProperty("strain1", out var st1Prop) && st1Prop.ValueKind == JsonValueKind.Array)
                {
                    int i = 0;
                    foreach (var elem in st1Prop.EnumerateArray())
                    {
                        if (i < 3) strain1[i++] = Protocols.ProtocolCodec.NormalizeStrainToBaseline2048(elem.GetInt16());
                    }
                }

                ushort[] strain2 = new ushort[3];
                if (root.TryGetProperty("strain2", out var st2Prop) && st2Prop.ValueKind == JsonValueKind.Array)
                {
                    int i = 0;
                    foreach (var elem in st2Prop.EnumerateArray())
                    {
                        if (i < 3) strain2[i++] = Protocols.ProtocolCodec.NormalizeStrainToBaseline2048(elem.GetInt16());
                    }
                }

                byte rgbState = 0;
                if (root.TryGetProperty("rgb_state", out var rgbProp)) rgbState = rgbProp.GetByte();

                byte pumpState = 0;
                if (root.TryGetProperty("pump_state", out var pumpProp)) pumpState = pumpProp.GetByte();

                var feedback = new HandStatusFeedback
                {
                    Timestamp = DateTime.Now,
                    SysStateRaw = sysStateRaw,
                    ErrCode = errCode,
                    AnglesDeg = anglesDeg,
                    CurrentsMa = currents,
                    TemperaturesRaw = tempsRaw,
                    TemperaturesDegC = tempsDegC,
                    Strain1 = strain1,
                    Strain2 = strain2,
                    RgbState = rgbState,
                    PumpState = pumpState
                };

                FeedbackReceived?.Invoke(feedback);
            }
        }
        catch
        {
            // 忽略非标报文解析
        }
    }

    public async Task SendJsonAsync(object payload)
    {
        if (_ws == null || _ws.State != WebSocketState.Open) return;
        try
        {
            string json = JsonSerializer.Serialize(payload);
            byte[] bytes = Encoding.UTF8.GetBytes(json);
            await _sendLock.WaitAsync();
            try
            {
                if (_ws.State == WebSocketState.Open)
                {
                    await _ws.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, CancellationToken.None);
                }
            }
            finally
            {
                _sendLock.Release();
            }
        }
        catch
        {
            // 忽略发送偶发异常
        }
    }

    public void SendJson(object payload)
    {
        _ = SendJsonAsync(payload);
    }

    public void SendEnable(byte jointMask = ProtocolConstants.JointMaskAll) => SendJson(new { type = "enable", joint_mask = (int)jointMask });
    public void SendDisable(byte jointMask = ProtocolConstants.JointMaskAll) => SendJson(new { type = "disable", joint_mask = (int)jointMask });
    public void SendClearFault() => SendJson(new { type = "clear_fault" });
    public void SendZeroCalib(byte nodeId = 0) => SendJson(new { type = "zero_calib", node_id = (int)nodeId });
    public void SendTargets(short[] targets)
    {
        int[] intTargets = new int[5];
        for (int i = 0; i < 5; i++)
        {
            intTargets[i] = (targets != null && i < targets.Length) ? targets[i] : 0;
        }
        SendJson(new { type = "target", targets = intTargets });
    }

    public void Dispose()
    {
        _isDisposed = true;
        _cts?.Cancel();
        _ws?.Dispose();
        _cts?.Dispose();
        _sendLock.Dispose();
    }
}
