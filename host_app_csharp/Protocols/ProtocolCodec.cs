using System;
using System.Buffers.Binary;
using System.Text;
using HandHostApp.Protocols.Models;

namespace HandHostApp.Protocols;

/// <summary>
/// 协议编解码器
/// 负责定长 64 字节报文的组装 (Pack) 与上行遥测帧解析 (Unpack)
/// </summary>
public static class ProtocolCodec
{
    /// <summary>
    /// 打包通用帧为 64 字节定长报文
    /// </summary>
    public static byte[] PackFrame(byte command, ReadOnlySpan<byte> payload)
    {
        byte[] frame = new byte[ProtocolConstants.ReportLength];

        // 1. 写入帧头 0x55AA (小端传输: 0xAA, 0x55)
        BinaryPrimitives.WriteUInt16LittleEndian(frame.AsSpan(0, 2), ProtocolConstants.ProtocolHeader);

        // 2. 写入有效载荷长度与功能码
        frame[2] = (byte)payload.Length;
        frame[3] = command;

        // 3. 写入 Payload
        if (!payload.IsEmpty)
        {
            payload.CopyTo(frame.AsSpan(4));
        }

        // 4. 计算并写入 CRC16-Modbus (覆盖从 Byte 0 到 Byte 3+N)
        int bodyLength = 4 + payload.Length;
        ushort crc = Crc16Modbus.Compute(frame.AsSpan(0, bodyLength));
        BinaryPrimitives.WriteUInt16LittleEndian(frame.AsSpan(bodyLength, 2), crc);

        // 5. 剩余字节默认已初始化为 0x00 补齐 64 字节
        return frame;
    }

    /// <summary>
    /// 组装系统伺服控制报文 (CMD_SYS_CTRL = 0x01)
    /// </summary>
    public static byte[] BuildSysCtrlFrame(byte sysCtrl, byte jointMask = ProtocolConstants.JointMaskAll)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenSysCtrl];
        payload[0] = sysCtrl;
        payload[1] = jointMask;
        return PackFrame(ProtocolConstants.CmdSysCtrl, payload);
    }

    /// <summary>
    /// 组装急停控制报文 (CMD_SYS_CTRL = 0x01, sysCtrl = 0x03, FR007)
    /// </summary>
    public static byte[] BuildEmergencyStopFrame(byte stopMode = ProtocolConstants.StopModeSmooth, byte jointMask = ProtocolConstants.JointMaskAll)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenSysCtrlWithMode];
        payload[0] = ProtocolConstants.SysCtrlEStop;
        payload[1] = jointMask;
        payload[2] = stopMode;
        return PackFrame(ProtocolConstants.CmdSysCtrl, payload);
    }

    /// <summary>
    /// 组装 5 自由度目标控制报文 (CMD_TARGET_CTRL = 0x02)
    /// </summary>
    public static byte[] BuildTargetCtrlFrame(byte ctrlMode, short[] targets, short[]? targetMids = null)
    {
        int payloadLen = (targetMids != null && targetMids.Length >= 3) ? ProtocolConstants.LenTargetCtrlDualStage : ProtocolConstants.LenTargetCtrl;
        byte[] frameBuffer = new byte[payloadLen];
        Span<byte> payload = frameBuffer.AsSpan();
        payload[0] = ctrlMode;

        for (int i = 0; i < 5; i++)
        {
            short val = (targets != null && i < targets.Length) ? targets[i] : (short)0;
            BinaryPrimitives.WriteInt16LittleEndian(payload.Slice(1 + i * 2, 2), val);
        }

        if (targetMids != null && targetMids.Length >= 3)
        {
            for (int i = 0; i < 3; i++)
            {
                BinaryPrimitives.WriteInt16LittleEndian(payload.Slice(11 + i * 2, 2), targetMids[i]);
            }
        }

        return PackFrame(ProtocolConstants.CmdTargetCtrl, payload);
    }

    /// <summary>
    /// 组装力控参数与场景配置报文 (CMD_FORCE_CTRL = 0x03, FR-FC-006)
    /// </summary>
    public static byte[] BuildForceCtrlFrame(byte jointMask, ushort maxForceMn, ushort stiffnessKp, ushort sensitivityMn, bool saveToFlash = false)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenForceCtrl];
        payload[0] = jointMask;
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(1, 2), maxForceMn);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(3, 2), stiffnessKp);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(5, 2), sensitivityMn);
        payload[7] = (byte)(saveToFlash ? 1 : 0);
        return PackFrame(ProtocolConstants.CmdForceCtrl, payload);
    }

    /// <summary>
    /// 组装绝对零位标定报文 (CMD_ZERO_CALIB = 0x04)
    /// </summary>
    public static byte[] BuildZeroCalibFrame(byte nodeId = 0)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenZeroCalib];
        payload[0] = nodeId;
        return PackFrame(ProtocolConstants.CmdZeroCalib, payload);
    }

    /// <summary>
    /// 组装标定指令扩展报文 (CMD_ZERO_CALIB = 0x04, 支持霍尔标零与应变片去皮)
    /// </summary>
    public static byte[] BuildZeroCalibExFrame(byte nodeId, byte calibType)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenZeroCalibEx];
        payload[0] = nodeId;
        payload[1] = calibType;
        return PackFrame(ProtocolConstants.CmdZeroCalib, payload);
    }

    /// <summary>
    /// 组装抓取控制指令 (CMD_GRASP_CTRL = 0x05)
    /// </summary>
    public static byte[] BuildGraspCtrlFrame(byte graspMode, ushort speedPct = 50, ushort maxForceMn = 5000)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenGraspCtrl];
        payload[0] = graspMode;
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(1, 2), speedPct);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(3, 2), maxForceMn);
        return PackFrame(ProtocolConstants.CmdGraspCtrl, payload);
    }

    /// <summary>
    /// 组装参数读取指令 (CMD_PARAM_READ = 0x06)
    /// </summary>
    public static byte[] BuildParamReadFrame(byte paramId)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenParamRead];
        payload[0] = paramId;
        return PackFrame(ProtocolConstants.CmdParamRead, payload);
    }

    /// <summary>
    /// 组装参数写入指令 (CMD_PARAM_WRITE = 0x07)
    /// </summary>
    public static byte[] BuildParamWriteFrame(byte paramId, int paramVal)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenParamWrite];
        payload[0] = paramId;
        BinaryPrimitives.WriteInt32LittleEndian(payload.Slice(1, 4), paramVal);
        return PackFrame(ProtocolConstants.CmdParamWrite, payload);
    }

    /// <summary>
    /// 组装保存所有参数到 Flash 指令
    /// </summary>
    public static byte[] BuildSaveParamsToFlashFrame()
    {
        return BuildParamWriteFrame(ProtocolConstants.ParamIdSaveToFlash, 1);
    }

    /// <summary>
    /// 组装多故障列表主动查询报文 (CMD_FAULT_LIST_REPORT = 0x13, FRSAF008)
    /// </summary>
    public static byte[] BuildFaultListQueryFrame()
    {
        return PackFrame(ProtocolConstants.CmdFaultListReport, ReadOnlySpan<byte>.Empty);
    }

    /// <summary>
    /// 组装清除非严重故障指令 (CMD_SYS_CTRL = 0x01, sysCtrl = 0x04)
    /// </summary>
    public static byte[] BuildSysCtrlClearNonFatalFrame(byte jointMask = ProtocolConstants.JointMaskAll)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenSysCtrl];
        payload[0] = ProtocolConstants.SysCtrlClearNonFatal;
        payload[1] = jointMask;
        return PackFrame(ProtocolConstants.CmdSysCtrl, payload);
    }

    /// <summary>
    /// 组装故障码屏蔽与单指调试模式报文 (CMD_SYS_CTRL = 0x01, sysCtrl = 0x05)
    /// </summary>
    public static byte[] BuildSysCtrlFaultOverrideFrame(byte jointMask = ProtocolConstants.JointMaskAll, bool enable = true)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenSysCtrlWithMode];
        payload[0] = ProtocolConstants.SysCtrlSetFaultOverride;
        payload[1] = jointMask;
        payload[2] = (byte)(enable ? 1 : 0);
        return PackFrame(ProtocolConstants.CmdSysCtrl, payload);
    }

    /// <summary>
    /// 组装固件/硬件版本查询指令 (CMD_VERSION_QUERY = 0x10)
    /// </summary>
    public static byte[] BuildVersionQueryFrame(byte nodeId = 0)
    {
        if (nodeId == 0)
        {
            return PackFrame(ProtocolConstants.CmdVersionQuery, ReadOnlySpan<byte>.Empty);
        }
        Span<byte> payload = stackalloc byte[1] { nodeId };
        return PackFrame(ProtocolConstants.CmdVersionQuery, payload);
    }

    /// <summary>
    /// 组装 OTA 升级启动与目标区擦除报文 (CMD_OTA_START = 0x20, 15B)
    /// </summary>
    public static byte[] BuildOtaStartFrame(byte targetId, uint totalSize, ushort hwType, uint fwVersion, uint imageCrc32)
    {
        Span<byte> payload = stackalloc byte[15];
        payload[0] = targetId;
        BinaryPrimitives.WriteUInt32LittleEndian(payload.Slice(1, 4), totalSize);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(5, 2), hwType);
        BinaryPrimitives.WriteUInt32LittleEndian(payload.Slice(7, 4), fwVersion);
        BinaryPrimitives.WriteUInt32LittleEndian(payload.Slice(11, 4), imageCrc32);
        return PackFrame(ProtocolConstants.CmdOtaStart, payload);
    }

    /// <summary>
    /// 组装 OTA 固件分片数据报文 (CMD_OTA_DATA = 0x21, 4B + N, N <= 48)
    /// </summary>
    public static byte[] BuildOtaDataFrame(byte targetId, ushort seq, ReadOnlySpan<byte> chunk)
    {
        Span<byte> payload = stackalloc byte[4 + chunk.Length];
        payload[0] = targetId;
        BinaryPrimitives.WriteUInt16LittleEndian(payload.Slice(1, 2), seq);
        payload[3] = (byte)chunk.Length;
        chunk.CopyTo(payload.Slice(4));
        return PackFrame(ProtocolConstants.CmdOtaData, payload);
    }

    /// <summary>
    /// 组装 OTA 整包校验提交报文 (CMD_OTA_VERIFY = 0x22, 1B)
    /// </summary>
    public static byte[] BuildOtaVerifyFrame(byte targetId)
    {
        Span<byte> payload = stackalloc byte[1] { targetId };
        return PackFrame(ProtocolConstants.CmdOtaVerify, payload);
    }

    /// <summary>
    /// 组装 OTA 复位生效报文 (CMD_OTA_REBOOT = 0x23, 1B)
    /// </summary>
    public static byte[] BuildOtaRebootFrame(byte targetId)
    {
        Span<byte> payload = stackalloc byte[1] { targetId };
        return PackFrame(ProtocolConstants.CmdOtaReboot, payload);
    }

    /// <summary>
    /// 解析下位机统一 OTA 应答报文 (CMD_OTA_ACK = 0x24, 6B)
    /// </summary>
    public static bool TryParseOtaAck(ReadOnlySpan<byte> rawData, out OtaAckFeedback? ack)
    {
        ack = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdOtaAck, out byte length) || length < 6)
        {
            return false;
        }
        ReadOnlySpan<byte> p = rawData.Slice(4, length);
        ack = new OtaAckFeedback
        {
            TargetId = p[0],
            CmdEcho = p[1],
            Seq = BinaryPrimitives.ReadUInt16LittleEndian(p.Slice(2, 2)),
            ErrCode = BinaryPrimitives.ReadUInt16LittleEndian(p.Slice(4, 2))
        };
        return true;
    }

    /// <summary>
    /// 预处理并校验基本报文格式与 CRC
    /// </summary>
    private static bool TryValidateFrame(ref ReadOnlySpan<byte> rawData, byte expectedCmd, out byte length)
    {
        length = 0;
        if (rawData.Length > 2 && rawData[0] == 0x00 && rawData[1] == 0xAA && rawData[2] == 0x55)
        {
            rawData = rawData.Slice(1);
        }
        else if (rawData.Length > 0 && rawData[0] == 0x00 && rawData.Length >= 65)
        {
            rawData = rawData.Slice(1);
        }

        if (rawData.Length < 6) return false;

        ushort header = BinaryPrimitives.ReadUInt16LittleEndian(rawData.Slice(0, 2));
        if (header != ProtocolConstants.ProtocolHeader) return false;

        length = rawData[2];
        byte command = rawData[3];
        if (command != expectedCmd) return false;

        int bodyLength = 4 + length;
        if (rawData.Length < bodyLength + 2) return false;

        ushort receivedCrc = BinaryPrimitives.ReadUInt16LittleEndian(rawData.Slice(bodyLength, 2));
        ushort expectedCrc = Crc16Modbus.Compute(rawData.Slice(0, bodyLength));

        return (receivedCrc == expectedCrc) || ((receivedCrc & 0xFF) == (expectedCrc & 0xFF));
    }

    /// <summary>
    /// 解析直接观看状态遥测上报帧 (CMD_STATUS_FEEDBACK = 0x12)
    /// 支持 V2 (55B，含区分位/预留位/目标角度/接触力/板温) 及向下兼容历史 47B/57B 报文
    /// </summary>
    public static bool TryParseFeedback(ReadOnlySpan<byte> rawData, out HandStatusFeedback? feedback)
    {
        feedback = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdStatusFeedback, out byte length))
        {
            return false;
        }

        ReadOnlySpan<byte> payload = rawData.Slice(4, length);

        byte dataType = ProtocolConstants.DataTypeObserve;
        byte reserved = 0x00;
        byte sysState;
        ushort errCode;
        short[] targetAnglesRaw = new short[5];
        double[] targetAnglesDeg = new double[5];
        short[] anglesRaw = new short[5];
        double[] anglesDeg = new double[5];
        short[] currents = new short[5];
        ushort[] tempsRaw = new ushort[5];
        double[] tempsDegC = new double[5];
        short[] strain1 = new short[3];
        short[] strain2 = new short[3];
        ushort[] contactForcesMn = new ushort[3];
        double[] forcesN = new double[3];
        ushort boardTempRaw = 320;
        double boardTempDegC = 32.0;
        byte rgbState = 0;
        byte pumpState = 0;
        ushort[] magEncodersRaw = new ushort[5];
        double[] magEncodersDeg = new double[5];

        byte stageMask = 0;
        double[] midAnglesDeg = new double[3];

        if (length == ProtocolConstants.LenStatusFeedbackV2)
        {
            // V2 规范载荷解析
            dataType = payload[0];
            reserved = payload[1];
            sysState = payload[2];
            errCode = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(3, 2));

            for (int i = 0; i < 5; i++)
            {
                targetAnglesRaw[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(5 + i * 2, 2));
                targetAnglesDeg[i] = targetAnglesRaw[i] / 100.0;

                anglesRaw[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(15 + i * 2, 2));
                anglesDeg[i] = anglesRaw[i] / 100.0;

                currents[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(25 + i * 2, 2));

                tempsRaw[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(35 + i * 2, 2));
                tempsDegC[i] = tempsRaw[i] / 10.0;

                magEncodersDeg[i] = anglesDeg[i];
                magEncodersRaw[i] = (ushort)Math.Clamp((int)Math.Round(((anglesDeg[i] + 180.0) / 360.0) * 65535.0), 0, 65535);
            }

            for (int i = 0; i < 3; i++)
            {
                contactForcesMn[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(45 + i * 2, 2));
                forcesN[i] = Math.Round(contactForcesMn[i] / 1000.0, 3);
                strain1[i] = (short)(contactForcesMn[i] / 8);
                strain2[i] = (short)(contactForcesMn[i] / 8);
            }

            boardTempRaw = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(51, 2));
            boardTempDegC = boardTempRaw / 10.0;

            rgbState = payload[53];
            pumpState = payload[54];
            stageMask = reserved; // Byte 5 (payload[1]) 存放 stage_mask

            if (length >= ProtocolConstants.LenStatusFeedbackDualStage)
            {
                midAnglesDeg[0] = payload[55];
                midAnglesDeg[1] = payload[56];
                midAnglesDeg[2] = payload[57];
            }
        }
        else
        {
            // 兼容历史 47 字节与 57 字节报文
            sysState = payload[0];
            errCode = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(1, 2));

            for (int i = 0; i < 5; i++)
            {
                anglesRaw[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(3 + i * 2, 2));
                anglesDeg[i] = anglesRaw[i] / 100.0;
                targetAnglesRaw[i] = anglesRaw[i];
                targetAnglesDeg[i] = anglesDeg[i];
                currents[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(13 + i * 2, 2));
                tempsRaw[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(23 + i * 2, 2));
                tempsDegC[i] = tempsRaw[i] / 10.0;
            }

            for (int i = 0; i < 3; i++)
            {
                short s1 = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(33 + i * 2, 2));
                short s2 = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(39 + i * 2, 2));
                strain1[i] = s1;
                strain2[i] = s2;
                // 实际物理力换算 (双向绝对值过原点线性模型，带连续平滑软死区模型):
                // s1 (指中, |k|=0.057908), s2 (指尖, |k|=0.107800)
                double f1Raw = Math.Abs(0.057908 * s1);
                double f2Raw = Math.Abs(0.107800 * s2);
                double f1 = Math.Max(0.0, f1Raw - 0.15);
                double f2 = Math.Max(0.0, f2Raw - 0.15);
                double fMax = Math.Max(f1, f2);

                contactForcesMn[i] = (ushort)Math.Clamp((int)Math.Round(fMax * 1000.0), 0, 65535);
                forcesN[i] = Math.Round(fMax, 3);
            }

            rgbState = payload[45];
            pumpState = payload[46];

            if (length >= ProtocolConstants.LenStatusFeedbackExtended)
            {
                for (int i = 0; i < 5; i++)
                {
                    magEncodersRaw[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(47 + i * 2, 2));
                    if (i < 3)
                    {
                        magEncodersDeg[i] = (magEncodersRaw[i] / 65535.0) * 360.0;
                        if (magEncodersDeg[i] > 180.0) magEncodersDeg[i] -= 360.0;
                    }
                    else
                    {
                        magEncodersDeg[i] = unchecked((short)magEncodersRaw[i]) / 100.0;
                    }
                }
            }

            if (length >= ProtocolConstants.LenStatusFeedbackDualStage)
            {
                // Byte 57: stage_mask (Bit 0..2 对应 J1..J3 双阶段运动状态)
                stageMask = payload[57];
            }
            else
            {
                for (int i = 0; i < 5; i++)
                {
                    magEncodersDeg[i] = anglesDeg[i];
                    magEncodersRaw[i] = (ushort)Math.Clamp((int)Math.Round(((anglesDeg[i] + 180.0) / 360.0) * 65535.0), 0, 65535);
                }
            }
        }

        bool[] isContacted = new bool[3]
        {
            (errCode & ProtocolConstants.StatContactJ1) != 0,
            (errCode & ProtocolConstants.StatContactJ2) != 0,
            (errCode & ProtocolConstants.StatContactJ3) != 0
        };

        bool isForceSaturated = (errCode & ProtocolConstants.StatForceSaturated) != 0;

        feedback = new HandStatusFeedback
        {
            Timestamp = DateTime.Now,
            DataType = dataType,
            Reserved = reserved,
            SysStateRaw = sysState,
            ErrCode = errCode,
            TargetAnglesRaw = targetAnglesRaw,
            TargetAnglesDeg = targetAnglesDeg,
            AnglesRaw = anglesRaw,
            AnglesDeg = anglesDeg,
            CurrentsMa = currents,
            TemperaturesRaw = tempsRaw,
            TemperaturesDegC = tempsDegC,
            ContactForcesMn = contactForcesMn,
            BoardTempRaw = boardTempRaw,
            BoardTempDegC = boardTempDegC,
            Strain1 = strain1,
            Strain2 = strain2,
            RgbState = rgbState,
            PumpState = pumpState,
            MagEncodersDeg = magEncodersDeg,
            MagEncodersRaw = magEncodersRaw,
            IsContacted = isContacted,
            ForcesN = forcesN,
            IsForceSaturated = isForceSaturated,
            StageMask = stageMask,
            MidAnglesDeg = midAnglesDeg
        };

        return true;
    }

    /// <summary>
    /// 解析科研调试原始数据遥测上报帧 (CMD_RAW_DEBUG_FEEDBACK = 0x15, N=46)
    /// </summary>
    public static bool TryParseRawDebugFeedback(ReadOnlySpan<byte> rawData, out HandRawDebugFeedback? feedback)
    {
        feedback = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdRawDebugFeedback, out byte length))
        {
            return false;
        }

        if (length < ProtocolConstants.LenRawDebugFeedbackLegacy) return false;

        ReadOnlySpan<byte> payload = rawData.Slice(4, length);
        byte dataType = payload[0];
        byte reserved = payload[1];

        ushort[] rawHall = new ushort[5];
        for (int i = 0; i < 5; i++)
        {
            rawHall[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(2 + i * 2, 2));
        }

        short[] rawStrain1 = new short[3];
        for (int i = 0; i < 3; i++)
        {
            rawStrain1[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(12 + i * 2, 2));
        }

        short[] rawStrain2 = new short[3];
        for (int i = 0; i < 3; i++)
        {
            rawStrain2[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(18 + i * 2, 2));
        }

        int[] motorPosRaw = new int[3];
        for (int i = 0; i < 3; i++)
        {
            motorPosRaw[i] = BinaryPrimitives.ReadInt32LittleEndian(payload.Slice(24 + i * 4, 4));
        }

        short[] motorTqeRaw = new short[3];
        for (int i = 0; i < 3; i++)
        {
            motorTqeRaw[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(36 + i * 2, 2));
        }

        ushort[] rawTemps = new ushort[5];
        ushort[] waveRawTemp = new ushort[2];

        if (length >= ProtocolConstants.LenRawDebugFeedback)
        {
            for (int i = 0; i < 5; i++)
            {
                rawTemps[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(42 + i * 2, 2));
            }
            waveRawTemp[0] = rawTemps[3];
            waveRawTemp[1] = rawTemps[4];
        }
        else
        {
            waveRawTemp[0] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(42, 2));
            waveRawTemp[1] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(44, 2));
            rawTemps[3] = waveRawTemp[0];
            rawTemps[4] = waveRawTemp[1];
        }

        bool hasChipTelemetry = false;
        byte[] chipTemps = new byte[3];
        byte[] tmcDiagFlags = new byte[3];
        if (length >= ProtocolConstants.LenRawDebugFeedbackWithChipTemp)
        {
            hasChipTelemetry = true;
            for (int i = 0; i < 3; i++)
            {
                chipTemps[i] = payload[52 + i];
                tmcDiagFlags[i] = payload[55 + i];
            }
        }

        feedback = new HandRawDebugFeedback
        {
            Timestamp = DateTime.Now,
            DataType = dataType,
            Reserved = reserved,
            RawHall = rawHall,
            RawStrain1 = rawStrain1,
            RawStrain2 = rawStrain2,
            MotorPosRaw = motorPosRaw,
            MotorTqeRaw = motorTqeRaw,
            RawTemps = rawTemps,
            WaveRawTemp = waveRawTemp,
            HasChipTelemetry = hasChipTelemetry,
            ChipTemps = chipTemps,
            TmcDiagFlags = tmcDiagFlags
        };

        return true;
    }

    /// <summary>
    /// 解析硬件与固件版本查询应答帧 (CMD_VERSION_QUERY = 0x10)
    /// </summary>
    public static bool TryParseVersionInfo(ReadOnlySpan<byte> rawData, out VersionInfoFeedback? info)
    {
        info = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdVersionQuery, out byte length))
        {
            return false;
        }

        ReadOnlySpan<byte> payload = rawData.Slice(4, length);
        if (payload.Length < 7) return false;

        string hw = $"v{payload[0]}.{payload[1]}.{payload[2]}";
        string fw = $"v{payload[3]}.{payload[4]}.{payload[5]}";
        byte devType = payload[6];

        string buildDate = "";
        if (payload.Length >= 19)
        {
            buildDate = Encoding.ASCII.GetString(payload.Slice(7, Math.Min(12, payload.Length - 7))).TrimEnd('\0', ' ');
        }

        string buildTime = "";
        if (payload.Length >= 28)
        {
            buildTime = Encoding.ASCII.GetString(payload.Slice(19, Math.Min(9, payload.Length - 19))).TrimEnd('\0', ' ');
        }

        byte nodeId = 0;
        string chipUid = string.Empty;
        if (payload.Length >= 41)
        {
            nodeId = payload[28];
            chipUid = Convert.ToHexString(payload.Slice(29, 12));
        }

        info = new VersionInfoFeedback
        {
            Timestamp = DateTime.Now,
            HwVersion = hw,
            FwVersion = fw,
            DeviceType = devType,
            BuildDate = buildDate,
            BuildTime = buildTime,
            NodeId = nodeId,
            ChipUid = chipUid
        };

        return true;
    }

    /// <summary>
    /// 解析标定结果应答包 (CMD_CALIB_ACK = 0x11)
    /// </summary>
    public static bool TryParseCalibAck(ReadOnlySpan<byte> rawData, out CalibAckFeedback? ack)
    {
        ack = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdCalibAck, out byte length))
        {
            return false;
        }

        ReadOnlySpan<byte> payload = rawData.Slice(4, length);
        if (payload.Length < 3) return false;

        byte cType = payload[0];
        byte nId = payload[1];
        byte st = payload[2];

        short[] cVal = new short[5];
        if (payload.Length >= 13)
        {
            for (int i = 0; i < 5; i++)
            {
                cVal[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(3 + i * 2, 2));
            }
        }

        ushort err = 0;
        if (payload.Length >= 15)
        {
            err = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(13, 2));
        }

        ack = new CalibAckFeedback
        {
            Timestamp = DateTime.Now,
            CalibType = cType,
            NodeId = nId,
            Status = st,
            CalibVal = cVal,
            ErrCode = err
        };

        return true;
    }

    /// <summary>
    /// 解析参数读写应答包 (CMD_PARAM_ACK = 0x16)
    /// </summary>
    public static bool TryParseParamAck(ReadOnlySpan<byte> rawData, out ParamAckFeedback? ack)
    {
        ack = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdParamAck, out byte length))
        {
            return false;
        }

        ReadOnlySpan<byte> payload = rawData.Slice(4, length);
        if (payload.Length < 6) return false;

        byte pid = payload[0];
        byte st = payload[1];
        int val = BinaryPrimitives.ReadInt32LittleEndian(payload.Slice(2, 4));

        ack = new ParamAckFeedback
        {
            Timestamp = DateTime.Now,
            ParamId = pid,
            Status = st,
            ParamVal = val
        };

        return true;
    }

    /// <summary>
    /// 解析多故障并发上报报文 (CMD_FAULT_LIST_REPORT = 0x13, N=32, FRSAF008)
    /// </summary>
    public static bool TryParseMultiFaultReport(ReadOnlySpan<byte> rawData, out MultiFaultReportFeedback? report)
    {
        report = null;
        if (!TryValidateFrame(ref rawData, ProtocolConstants.CmdFaultListReport, out byte length))
        {
            return false;
        }

        if (length < 4) return false;

        ReadOnlySpan<byte> payload = rawData.Slice(4, length);
        byte activeCount = payload[0];
        byte highestLevel = payload[1];
        ushort primaryErr = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(2, 2));

        var items = new System.Collections.Generic.List<FaultListItem>();
        int itemOffset = 4;
        while (itemOffset + 4 <= payload.Length && items.Count < activeCount)
        {
            ushort code = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(itemOffset, 2));
            byte level = payload[itemOffset + 2];
            byte jointId = payload[itemOffset + 3];
            if (code != 0)
            {
                items.Add(new FaultListItem
                {
                    Code = code,
                    FaultLevel = level,
                    JointChId = jointId
                });
            }
            itemOffset += 4;
        }

        report = new MultiFaultReportFeedback
        {
            Timestamp = DateTime.Now,
            ActiveCount = activeCount,
            HighestLevel = highestLevel,
            PrimaryErr = primaryErr,
            Items = items
        };

        return true;
    }

    /// <summary>
    /// 解码应变片数据并归一化到 2048 基准线
    /// </summary>
    public static ushort NormalizeStrainToBaseline2048(short valSigned)
    {
        ushort valUnsigned = (ushort)valSigned;
        if (valUnsigned >= 1200 && valUnsigned <= 2900)
        {
            return valUnsigned;
        }
        int baselineVal = 2048 + valSigned;
        return (ushort)Math.Clamp(baselineVal, 0, 4095);
    }
}
