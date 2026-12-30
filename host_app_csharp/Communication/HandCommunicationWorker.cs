using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using HandHostApp.Protocols;
using HandHostApp.Protocols.Models;

namespace HandHostApp.Communication;

public enum CommunicationChannel
{
    Auto,      // 自动模式：检测到端口 5000 则对齐后端，否则直连 USB
    WebSocket, // 后端中继模式 (对齐 Python 后端 ws://127.0.0.1:5000/ws)
    DirectUsb  // 原生免驱 USB HID 直连 (VID: 0x0483, PID: 0x5750)
}

/// <summary>
/// 灵巧手双引擎通信中枢：
/// 1. 支持原生 USB HID 40Hz 定频直连 (免 Python 后端)
/// 2. 支持对接 Python 后端 (端口 5000 WebSocket)
/// 3. 支持自适应探测与一键切换，彻底杜绝端口冲突或未对齐
/// </summary>
public sealed class HandCommunicationWorker : IDisposable
{
    private readonly IHidDeviceService _hidService;
    private readonly WebSocketHandService _wsService;
    private readonly Thread _usbWorkerThread;
    private readonly CancellationTokenSource _cts = new();

    // 优先命令队列 (使能、失能、清错、校零 - 仅用于 USB 直连模式)
    private readonly ConcurrentQueue<byte[]> _priorityCommandQueue = new();

    // OTA 独占升级模式队列与同步信号量 (暂停常规 40Hz 轮询，释放全速 1kHz USB HID 带宽)
    private volatile bool _otaModeActive = false;
    private readonly ConcurrentQueue<byte[]> _otaTxQueue = new();
    private readonly ConcurrentQueue<OtaAckFeedback> _otaAckQueue = new();
    private readonly SemaphoreSlim _otaAckSignal = new(0, 64);
    public bool IsOtaModeActive => _otaModeActive;

    // 最新目标角度缓存 (5 关节: 0..2 弯曲, 3..4 侧摆)
    private readonly short[] _latestTargets = new short[5];
    private readonly short[] _latestTargetMids = new short[3];
    private readonly object _targetsLock = new();
    private volatile bool _hasInitializedTargets = false;

    // 控制模式 (默认位置模式 0x01)
    private volatile byte _ctrlMode = ProtocolConstants.CtrlModePosition;

    // 当前通信模式与配置
    public CommunicationChannel ChannelMode { get; private set; } = CommunicationChannel.Auto;
    public CommunicationChannel ActiveChannel { get; private set; } = CommunicationChannel.DirectUsb;
    public string BackendUrl { get; set; } = "ws://127.0.0.1:5000/ws";

    // 事件通知
    public event Action<bool>? ConnectionChanged;
    public event Action<HandStatusFeedback>? FeedbackReceived;
    public event Action<HandRawDebugFeedback>? RawDebugReceived;
    public event Action<VersionInfoFeedback>? VersionInfoReceived;
    public event Action<CalibAckFeedback>? CalibAckReceived;
    public event Action<ParamAckFeedback>? ParamAckReceived;
    public event Action<MultiFaultReportFeedback>? FaultListReceived; // FRSAF008 多故障列表通知
    public event Action<long, long, long, double, double>? CommStatsUpdated;
    public event Action<string>? LogMessage;

    public bool IsConnected => ActiveChannel == CommunicationChannel.WebSocket 
        ? _wsService.IsHardwareConnected 
        : _hidService.IsConnected;

    public HandCommunicationWorker(IHidDeviceService? hidService = null, string backendUrl = "ws://127.0.0.1:5000/ws")
    {
        BackendUrl = backendUrl;
        _hidService = hidService ?? new HidDeviceService();
        _wsService = new WebSocketHandService(BackendUrl);

        // 绑定 WebSocket 事件
        _wsService.ConnectionChanged += connected =>
        {
            if (ActiveChannel == CommunicationChannel.WebSocket)
            {
                ConnectionChanged?.Invoke(connected);
            }
        };

        _wsService.FeedbackReceived += fb =>
        {
            if (ActiveChannel == CommunicationChannel.WebSocket)
            {
                FeedbackReceived?.Invoke(fb);
            }
        };

        _wsService.LogMessage += msg =>
        {
            if (ActiveChannel == CommunicationChannel.WebSocket || ChannelMode == CommunicationChannel.Auto)
            {
                LogMessage?.Invoke(msg);
            }
        };

        _usbWorkerThread = new Thread(UsbWorkerLoop)
        {
            Name = "Hand_USB_Worker_Thread",
            IsBackground = true,
            Priority = ThreadPriority.AboveNormal
        };
    }

    /// <summary>
    /// 启动通信服务 (自动检测后端端口 5000 或启用 USB 直连)
    /// </summary>
    public void Start()
    {
        // 自动探测端口 5000 是否开启
        bool isPort5000Open = WebSocketHandService.CheckPortOpen("127.0.0.1", 5000);

        if (ChannelMode == CommunicationChannel.Auto)
        {
            if (isPort5000Open)
            {
                ActiveChannel = CommunicationChannel.WebSocket;
                LogMessage?.Invoke("🌐 自动探测: 检测到 Python 后端正在运行 (端口 5000)，已对齐并接入 WebSocket 模式！");
                _wsService.Start();
            }
            else
            {
                ActiveChannel = CommunicationChannel.DirectUsb;
                LogMessage?.Invoke("🔌 自动探测: 端口 5000 未开启服务，已自动启用【原生免驱动 USB HID 直连模式】！");
                if (!_usbWorkerThread.IsAlive) _usbWorkerThread.Start();
            }
        }
        else if (ChannelMode == CommunicationChannel.WebSocket)
        {
            ActiveChannel = CommunicationChannel.WebSocket;
            _wsService.Start();
        }
        else
        {
            ActiveChannel = CommunicationChannel.DirectUsb;
            if (!_usbWorkerThread.IsAlive) _usbWorkerThread.Start();
        }
    }

    /// <summary>
    /// 切换通信通道
    /// </summary>
    public void SwitchChannel(CommunicationChannel channel, string? newUrl = null)
    {
        if (!string.IsNullOrWhiteSpace(newUrl))
        {
            BackendUrl = newUrl;
            _wsService.UpdateUrl(BackendUrl);
        }

        ChannelMode = channel;

        if (channel == CommunicationChannel.WebSocket)
        {
            ActiveChannel = CommunicationChannel.WebSocket;
            _wsService.Start();
            LogMessage?.Invoke($"已切换至【后端模式 (端口 5000)】: {BackendUrl}");
        }
        else if (channel == CommunicationChannel.DirectUsb)
        {
            ActiveChannel = CommunicationChannel.DirectUsb;
            if (WebSocketHandService.CheckPortOpen("127.0.0.1", 5000))
            {
                LogMessage?.Invoke("⚠️ 警告: 检测到后台存在 Python 进程正在占用端口 5000/USB 设备。如需 USB 直连，请先关闭 Python 后端！");
            }
            if (!_usbWorkerThread.IsAlive) _usbWorkerThread.Start();
            LogMessage?.Invoke("已切换至【原生 USB HID 直连模式】(VID: 0x0483, PID: 0x5750)");
        }
        else // Auto
        {
            Start();
        }
    }

    /// <summary>
    /// 更新 5 自由度目标位置
    /// </summary>
    public void SetTargets(short[] targets, byte? ctrlMode = null, short[]? targetMids = null)
    {
        if (ctrlMode.HasValue)
        {
            _ctrlMode = ctrlMode.Value;
        }

        lock (_targetsLock)
        {
            int len = Math.Min(targets.Length, _latestTargets.Length);
            Array.Copy(targets, _latestTargets, len);

            if (targetMids != null)
            {
                int midLen = Math.Min(targetMids.Length, _latestTargetMids.Length);
                Array.Copy(targetMids, _latestTargetMids, midLen);
                _hasInitializedTargets = true;
            }
        }

        if (ActiveChannel == CommunicationChannel.WebSocket)
        {
            _wsService.SendTargets(targets);
        }
    }

    /// <summary>
    /// 投递系统控制命令 (使能 / 失能 / 清除故障)
    /// </summary>
    public void PostSysCtrl(byte sysCtrl, byte jointMask = ProtocolConstants.JointMaskAll)
    {
        if (ActiveChannel == CommunicationChannel.WebSocket)
        {
            if (sysCtrl == ProtocolConstants.SysCtrlEnable)
            {
                _wsService.SendEnable(jointMask);
            }
            else if (sysCtrl == ProtocolConstants.SysCtrlDisable)
            {
                _wsService.SendDisable(jointMask);
            }
            else if (sysCtrl == ProtocolConstants.SysCtrlClearFault)
            {
                _wsService.SendClearFault();
            }
        }
        else
        {
            byte[] frame = ProtocolCodec.BuildSysCtrlFrame(sysCtrl, jointMask);
            _priorityCommandQueue.Enqueue(frame);
            // 使能、失能与清错控制指令连续入队 2 帧 (跨度约 50ms)，确保 40Hz 节拍下 100% 稳妥送达下位机，杜绝单包偶发漏收
            if (sysCtrl == ProtocolConstants.SysCtrlEnable || sysCtrl == ProtocolConstants.SysCtrlDisable || sysCtrl == ProtocolConstants.SysCtrlClearFault)
            {
                _priorityCommandQueue.Enqueue((byte[])frame.Clone());
            }
        }
    }

    /// <summary>
    /// 投递绝对零位标定命令
    /// </summary>
    public void PostZeroCalib(byte nodeId = 0)
    {
        if (ActiveChannel == CommunicationChannel.WebSocket)
        {
            _wsService.SendZeroCalib(nodeId);
        }
        else
        {
            byte[] frame = ProtocolCodec.BuildZeroCalibFrame(nodeId);
            _priorityCommandQueue.Enqueue(frame);
        }
    }

    /// <summary>
    /// 投递力控参数配置命令 (FR-FC-006: 自定义最大夹持力、力控刚度、响应灵敏度)
    /// </summary>
    public void PostForceCtrl(byte jointMask, ushort maxForceMn, ushort stiffnessKp, ushort sensitivityMn, bool saveToFlash = false)
    {
        byte[] frame = ProtocolCodec.BuildForceCtrlFrame(jointMask, maxForceMn, stiffnessKp, sensitivityMn, saveToFlash);
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递预设手势抓取控制指令 (CMD_GRASP_CTRL = 0x05)
    /// </summary>
    public void PostGraspCtrl(byte graspMode, ushort speedPct = 50, ushort maxForceMn = 5000)
    {
        byte[] frame = ProtocolCodec.BuildGraspCtrlFrame(graspMode, speedPct, maxForceMn);
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递标定扩展指令 (CMD_ZERO_CALIB = 0x04, 支持霍尔标零与应变片去皮)
    /// </summary>
    public void PostZeroCalibEx(byte nodeId, byte calibType)
    {
        byte[] frame = ProtocolCodec.BuildZeroCalibExFrame(nodeId, calibType);
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递参数读取指令 (CMD_PARAM_READ = 0x06)
    /// </summary>
    public void PostParamRead(byte paramId)
    {
        byte[] frame = ProtocolCodec.BuildParamReadFrame(paramId);
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递参数配置指令 (CMD_PARAM_WRITE = 0x07)
    /// </summary>
    public void PostParamWrite(byte paramId, int paramVal)
    {
        byte[] frame = ProtocolCodec.BuildParamWriteFrame(paramId, paramVal);
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递将配置参数固化至 Flash 指令 (0xFF)
    /// </summary>
    public void PostSaveParamsToFlash()
    {
        byte[] frame = ProtocolCodec.BuildSaveParamsToFlashFrame();
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递版本信息查询指令 (CMD_VERSION_QUERY = 0x10)
    /// </summary>
    public void PostVersionQuery(byte nodeId = 0)
    {
        byte[] frame = ProtocolCodec.BuildVersionQueryFrame(nodeId);
        _priorityCommandQueue.Enqueue(frame);
    }

    public void PostRestoreDefaultParams()
    {
        PostParamWrite(ProtocolConstants.ParamIdRestoreDefault, 1);
    }

    /// <summary>
    /// 软件急停控制 (FR007: 支持减速平稳停机 / 快速停机)
    /// </summary>
    /// <param name="stopMode">0: 减速平稳停机 (StopModeSmooth), 1: 快速停机 (StopModeFast)</param>
    public void EmergencyStop(byte stopMode = ProtocolConstants.StopModeSmooth)
    {
        byte[] frame = ProtocolCodec.BuildEmergencyStopFrame(stopMode);
        _priorityCommandQueue.Enqueue(frame);
        // 连续入队 2 帧，确保 40Hz 节拍下 100% 稳妥送达下位机
        _priorityCommandQueue.Enqueue((byte[])frame.Clone());
    }

    /// <summary>
    /// 投递多故障列表主动查询报文 (CMD_FAULT_LIST_REPORT = 0x13, FRSAF008)
    /// </summary>
    public void PostFaultListQuery()
    {
        byte[] frame = ProtocolCodec.BuildFaultListQueryFrame();
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递清除非严重故障指令 (CMD_SYS_CTRL = 0x01, sysCtrl = 0x04)
    /// 不影响手转动，保留错误码记录
    /// </summary>
    public void PostClearNonFatalFault(byte jointMask = ProtocolConstants.JointMaskAll)
    {
        byte[] frame = ProtocolCodec.BuildSysCtrlClearNonFatalFrame(jointMask);
        _priorityCommandQueue.Enqueue(frame);
    }

    /// <summary>
    /// 投递故障码屏蔽与单指调试放行命令 (CMD_SYS_CTRL = 0x01, sysCtrl = 0x05)
    /// </summary>
    public void PostFaultOverride(byte jointMask = ProtocolConstants.JointMaskAll, bool enable = true)
    {
        byte[] frame = ProtocolCodec.BuildSysCtrlFaultOverrideFrame(jointMask, enable);
        _priorityCommandQueue.Enqueue(frame);
    }

    private async Task<OtaAckFeedback> SendOtaAndWaitAckAsync(
        byte[] frame,
        byte expectTargetId,
        byte expectCmd,
        ushort expectSeq,
        int timeoutMs,
        int maxRetries,
        CancellationToken ct)
    {
        for (int attempt = 0; attempt <= maxRetries; attempt++)
        {
            while (_otaAckQueue.TryDequeue(out _)) { }
            while (_otaAckSignal.CurrentCount > 0) { await _otaAckSignal.WaitAsync(0, ct); }

            _otaTxQueue.Enqueue(frame);
            var sw = Stopwatch.StartNew();

            while (sw.ElapsedMilliseconds < timeoutMs)
            {
                int remain = Math.Max(1, timeoutMs - (int)sw.ElapsedMilliseconds);
                bool signaled = await _otaAckSignal.WaitAsync(remain, ct);
                if (!signaled) break;

                while (_otaAckQueue.TryDequeue(out var ack))
                {
                    if (ack.TargetId == expectTargetId && ack.CmdEcho == expectCmd &&
                        (expectCmd != ProtocolConstants.CmdOtaData || ack.Seq == expectSeq))
                    {
                        return ack;
                    }
                }
            }
        }

        throw new TimeoutException(
            $"节点 {expectTargetId} 响应 OTA 指令 0x{expectCmd:X2} (Seq={expectSeq}) 超时（已重试 {maxRetries} 次）。");
    }

    public static string FormatOtaError(ushort errCode) => errCode switch
    {
        ProtocolConstants.ErrOk => "执行成功",
        ProtocolConstants.ErrNotInOtaMode => "节点未处于 OTA 模式 (0x0204)",
        ProtocolConstants.ErrCmdTimeout => "CAN FD 从节点应答超时 (0x0602)",
        ProtocolConstants.ErrOtaHwMismatch => "固件与目标板硬件类型不匹配，已拦截刷写 (0x0701)",
        ProtocolConstants.ErrOtaCrcFail => "Flash 固件镜像 CRC32 校验失败 (0x0702)",
        ProtocolConstants.ErrOtaFlashWrite => "片上 Flash 擦除或 64-bit 编程失败 (0x0703)",
        ProtocolConstants.ErrOtaBootRollback => "启动异常触发自动回滚 (0x0704)",
        ProtocolConstants.ErrOtaNotAllow => "当前状态拒绝升级（请确认电机已失能卸力, 0x0705）",
        ProtocolConstants.ErrOtaSizeInvalid => "固件大小超出目标分区上限 (0x0706)",
        _ => $"未知错误码 (0x{errCode:X4})"
    };

    /// <summary>
    /// 完整执行单节点 (0=Master, 1~3=Bend, 4~5=Wave) OTA 固件升级流程，返回解析后的镜像包信息供重启后回读校验
    /// </summary>
    public async Task<OtaImagePackage> RunOtaUpgradeAsync(
        byte targetNodeId,
        string otaFilePath,
        IProgress<OtaProgressInfo>? progress = null,
        CancellationToken ct = default)
    {
        if (ActiveChannel != CommunicationChannel.DirectUsb || !_hidService.IsConnected)
        {
            throw new InvalidOperationException("OTA 固件升级要求处于【原生 USB HID 直连】且设备已连接状态！");
        }

        OtaImagePackage pkg = OtaImagePackage.LoadFromFile(otaFilePath);
        ushort expectedHw = OtaImagePackage.GetExpectedHwTypeForNode(targetNodeId);
        if (expectedHw == 0 || pkg.HwType != expectedHw)
        {
            throw new InvalidOperationException(
                $"防呆拦截：所选固件硬件类型 (0x{pkg.HwType:X2}) 与目标节点 ID={targetNodeId} 所需类型 (0x{expectedHw:X2}) 不匹配！");
        }

        // 1. 先通过正常通道强制下发全手停机失能，确保电机彻底切断功率输出
        progress?.Report(new OtaProgressInfo
        {
            TargetId = targetNodeId,
            StageText = "正在下发全手停机失能安全联锁指令...",
            Percent = 2.0,
            SentBytes = 0,
            TotalBytes = pkg.FirmwareBytes.Length
        });
        _priorityCommandQueue.Enqueue(ProtocolCodec.BuildSysCtrlFrame(ProtocolConstants.SysCtrlDisable, ProtocolConstants.JointMaskAll));
        await Task.Delay(90, ct);

        while (_otaTxQueue.TryDequeue(out _)) { }
        _otaModeActive = true;
        var transferSw = Stopwatch.StartNew();

        try
        {
            // 2. 发送 CMD_OTA_START (擦除目标 Flash 分区)
            progress?.Report(new OtaProgressInfo
            {
                TargetId = targetNodeId,
                StageText = targetNodeId == 0
                    ? "正在擦除主控板 Bank2 Download 分区..."
                    : $"正在唤醒节点 {targetNodeId} 进入 Bootloader 并擦除 App 分区...",
                Percent = 6.0,
                SentBytes = 0,
                TotalBytes = pkg.FirmwareBytes.Length
            });

            byte[] startFrame = ProtocolCodec.BuildOtaStartFrame(
                targetNodeId, pkg.ImageSize, pkg.HwType, pkg.FwVersion, pkg.ImageCrc32);
            var startAck = await SendOtaAndWaitAckAsync(
                startFrame, targetNodeId, ProtocolConstants.CmdOtaStart, 0, timeoutMs: 4000, maxRetries: 2, ct);
            if (!startAck.IsOk)
            {
                throw new InvalidOperationException($"OTA 启动被拒绝：{FormatOtaError(startAck.ErrCode)}");
            }

            // 3. 按 48 字节分片流式下发 CMD_OTA_DATA (单包 200ms 超时 + 3 次重传)
            int totalBytes = pkg.FirmwareBytes.Length;
            int totalChunks = (totalBytes + ProtocolConstants.OtaDataChunkSize - 1) / ProtocolConstants.OtaDataChunkSize;
            transferSw.Restart();

            for (int seq = 0; seq < totalChunks; seq++)
            {
                ct.ThrowIfCancellationRequested();
                int offset = seq * ProtocolConstants.OtaDataChunkSize;
                int len = Math.Min(ProtocolConstants.OtaDataChunkSize, totalBytes - offset);
                byte[] dataFrame = ProtocolCodec.BuildOtaDataFrame(
                    targetNodeId, (ushort)seq, pkg.FirmwareBytes.AsSpan(offset, len));

                var dataAck = await SendOtaAndWaitAckAsync(
                    dataFrame, targetNodeId, ProtocolConstants.CmdOtaData, (ushort)seq, timeoutMs: 200, maxRetries: 3, ct);
                if (!dataAck.IsOk)
                {
                    throw new InvalidOperationException(
                        $"分片 #{seq}/{totalChunks} 写入失败：{FormatOtaError(dataAck.ErrCode)}");
                }

                if ((seq % 16 == 0) || (seq + 1 == totalChunks))
                {
                    int sent = offset + len;
                    double kbps = (sent / 1024.0) / Math.Max(0.05, transferSw.Elapsed.TotalSeconds);
                    double pct = 8.0 + (sent * 80.0 / totalBytes);
                    progress?.Report(new OtaProgressInfo
                    {
                        TargetId = targetNodeId,
                        StageText = $"正在传输固件 ({sent / 1024.0:F1} / {totalBytes / 1024.0:F1} KB, {kbps:F1} KB/s)...",
                        Percent = pct,
                        SentBytes = sent,
                        TotalBytes = totalBytes
                    });
                }
            }

            // 4. 发送 CMD_OTA_VERIFY 触发片上整包 CRC32 校验与 Meta 提交
            progress?.Report(new OtaProgressInfo
            {
                TargetId = targetNodeId,
                StageText = "正在执行片上 Flash 整包 CRC32 校验与元数据提交...",
                Percent = 91.0,
                SentBytes = totalBytes,
                TotalBytes = totalBytes
            });

            byte[] verifyFrame = ProtocolCodec.BuildOtaVerifyFrame(targetNodeId);
            var verifyAck = await SendOtaAndWaitAckAsync(
                verifyFrame, targetNodeId, ProtocolConstants.CmdOtaVerify, 0, timeoutMs: 2000, maxRetries: 2, ct);
            if (!verifyAck.IsOk)
            {
                throw new InvalidOperationException($"整包校验未通过：{FormatOtaError(verifyAck.ErrCode)}");
            }

            // 5. 发送 CMD_OTA_REBOOT 触发目标板重启切换新固件
            progress?.Report(new OtaProgressInfo
            {
                TargetId = targetNodeId,
                StageText = targetNodeId == 0
                    ? "正在重启主控板并由 Bootloader 执行双区搬运生效..."
                    : $"正在重启指节节点 {targetNodeId} 引导新固件...",
                Percent = 95.0,
                SentBytes = totalBytes,
                TotalBytes = totalBytes
            });

            byte[] rebootFrame = ProtocolCodec.BuildOtaRebootFrame(targetNodeId);
            try
            {
                await SendOtaAndWaitAckAsync(
                    rebootFrame, targetNodeId, ProtocolConstants.CmdOtaReboot, 0, timeoutMs: 400, maxRetries: 0, ct);
            }
            catch (TimeoutException)
            {
                // 节点软复位瞬间连接可能先于回包断开，属正常现象
            }
        }
        finally
        {
            _otaModeActive = false;
        }

        return pkg;
    }

    private void UsbWorkerLoop()
    {
        bool lastConnectionState = false;
        var stopwatch = new Stopwatch();
        const int targetPeriodMs = 25; // 25ms 对应 40Hz
        int faultQueryCounter = 0;
        long totalTx = 0;
        long totalRx = 0;
        long totalLoss = 0;
        int windowTx = 0;
        int windowRx = 0;
        int windowLoss = 0;
        var statsTimer = Stopwatch.StartNew();

        while (!_cts.IsCancellationRequested)
        {
            // 若当前未激活 USB 直连模式，休眠让出 CPU
            if (ActiveChannel != CommunicationChannel.DirectUsb)
            {
                Thread.Sleep(100);
                continue;
            }

            stopwatch.Restart();

            // 1. 设备连接检测与自动重连
            if (!_hidService.IsConnected)
            {
                if (lastConnectionState)
                {
                    lastConnectionState = false;
                    _hasInitializedTargets = false;
                    ConnectionChanged?.Invoke(false);
                    LogMessage?.Invoke("灵巧手 USB 设备断开，正在自动搜索重连...");
                }

                bool connected = _hidService.TryConnect(ProtocolConstants.VendorId, ProtocolConstants.ProductId);
                if (connected)
                {
                    lastConnectionState = true;
                    ConnectionChanged?.Invoke(true);
                    LogMessage?.Invoke("灵巧手 USB 设备已连接 (VID: 0x0483, PID: 0x5750)");
                }
                else
                {
                    Thread.Sleep(500);
                    continue;
                }
            }

            // 2. 准备本周期下发的 64 字节报文
            byte[]? frameToSend = null;

            if (_otaModeActive)
            {
                // OTA 模式下彻底暂停常规目标帧与故障查询，仅透传升级包
                _otaTxQueue.TryDequeue(out frameToSend);
            }
            else
            {
                // 周期性查询下位机多故障并发列表 (每 20 个周期 = 500ms 触发一次)
                if (++faultQueryCounter >= 20)
                {
                    faultQueryCounter = 0;
                    PostFaultListQuery();
                }
                if (_priorityCommandQueue.TryDequeue(out var priorityFrame))
                {
                    frameToSend = priorityFrame;
                }
                else if (_hasInitializedTargets)
                {
                    short[] currentTargets = new short[5];
                    short[] currentTargetMids = new short[3];
                    lock (_targetsLock)
                    {
                        Array.Copy(_latestTargets, currentTargets, 5);
                        Array.Copy(_latestTargetMids, currentTargetMids, 3);
                    }
                    frameToSend = ProtocolCodec.BuildTargetCtrlFrame(_ctrlMode, currentTargets, currentTargetMids);
                }
            }

            // 3. 写入 USB 端点 (仅在有有效待发命令或已完成硬件姿态对齐时下发)
            if (frameToSend != null)
            {
                bool writeOk = _hidService.WriteReport(frameToSend);
                totalTx++;
                windowTx++;
                if (!writeOk)
                {
                    totalLoss++;
                    windowLoss++;
                }
            }

            // 4. 读取下位机定长 64 字节回包 (OTA 无待发帧时采用 5ms 敏捷轮询，避免无谓阻塞发送)
            byte[]? readBuffer = _hidService.ReadReport(_otaModeActive && frameToSend == null ? 5 : 35);
            if (readBuffer != null && readBuffer.Length > 0)
            {
                totalRx++;
                windowRx++;
                ReadOnlySpan<byte> span = readBuffer;
                if (span.Length > 2 && span[0] == 0x00 && span[1] == 0xAA && span[2] == 0x55)
                {
                    span = span.Slice(1);
                }
                else if (span.Length > 0 && span[0] == 0x00 && span.Length >= 65)
                {
                    span = span.Slice(1);
                }

                if (span.Length >= 4)
                {
                    byte cmd = span[3];
                    switch (cmd)
                    {
                        case ProtocolConstants.CmdStatusFeedback:
                            if (ProtocolCodec.TryParseFeedback(span, out var feedback) && feedback != null)
                            {
                                if (!_hasInitializedTargets && feedback.AnglesDeg != null && feedback.AnglesDeg.Length >= 5)
                                {
                                    lock (_targetsLock)
                                    {
                                        for (int i = 0; i < 5; i++)
                                        {
                                            _latestTargets[i] = (short)Math.Round(feedback.AnglesDeg[i] * 100.0);
                                        }
                                        _hasInitializedTargets = true;
                                    }
                                }
                                FeedbackReceived?.Invoke(feedback);
                            }
                            break;

                        case ProtocolConstants.CmdRawDebugFeedback:
                            if (ProtocolCodec.TryParseRawDebugFeedback(span, out var rawFb) && rawFb != null)
                            {
                                RawDebugReceived?.Invoke(rawFb);
                            }
                            break;

                        case ProtocolConstants.CmdVersionQuery:
                            if (ProtocolCodec.TryParseVersionInfo(span, out var verInfo) && verInfo != null)
                            {
                                VersionInfoReceived?.Invoke(verInfo);
                            }
                            break;

                        case ProtocolConstants.CmdCalibAck:
                            if (ProtocolCodec.TryParseCalibAck(span, out var calibAck) && calibAck != null)
                            {
                                CalibAckReceived?.Invoke(calibAck);
                            }
                            break;

                        case ProtocolConstants.CmdParamAck:
                            if (ProtocolCodec.TryParseParamAck(span, out var paramAck) && paramAck != null)
                            {
                                ParamAckReceived?.Invoke(paramAck);
                            }
                            break;

                        case ProtocolConstants.CmdFaultListReport:
                            if (ProtocolCodec.TryParseMultiFaultReport(span, out var multiFault) && multiFault != null)
                            {
                                FaultListReceived?.Invoke(multiFault);
                            }
                            break;

                        case ProtocolConstants.CmdOtaAck:
                            if (ProtocolCodec.TryParseOtaAck(span, out var otaAck) && otaAck != null)
                            {
                                _otaAckQueue.Enqueue(otaAck);
                                if (_otaAckSignal.CurrentCount < 60)
                                {
                                    _otaAckSignal.Release();
                                }
                            }
                            break;
                    }
                }
            }

            else
            {
                totalLoss++;
                windowLoss++;
            }

            if (statsTimer.ElapsedMilliseconds >= 1000)
            {
                double elapsedSec = statsTimer.ElapsedMilliseconds / 1000.0;
                double actualFps = windowRx / elapsedSec;
                double lossRate = windowTx > 0 ? (windowLoss * 100.0 / windowTx) : 0.0;
                if (lossRate > 100.0) lossRate = 100.0;
                CommStatsUpdated?.Invoke(totalTx, totalRx, totalLoss, lossRate, actualFps);
                windowTx = 0;
                windowRx = 0;
                windowLoss = 0;
                statsTimer.Restart();
            }

            // 5. 检查物理硬件断开
            if (!_hidService.IsConnected && lastConnectionState)
            {
                lastConnectionState = false;
                ConnectionChanged?.Invoke(false);
                LogMessage?.Invoke("灵巧手 USB 物理连接断开，正在自动搜索重连...");
            }

            // 6. 定频节拍补偿 (OTA 模式下绕过 25ms 限频，释放 1kHz USB HID 全速吞吐)
            if (!_otaModeActive)
            {
                long elapsedMs = stopwatch.ElapsedMilliseconds;
                int sleepTime = targetPeriodMs - (int)elapsedMs;
                if (sleepTime > 0)
                {
                    Thread.Sleep(sleepTime);
                }
            }
        }

        _hidService.Close();
    }

    public void Dispose()
    {
        _cts.Cancel();
        if (_usbWorkerThread.IsAlive)
        {
            _usbWorkerThread.Join(500);
        }
        _cts.Dispose();
        _hidService.Dispose();
        _wsService.Dispose();
    }
}
