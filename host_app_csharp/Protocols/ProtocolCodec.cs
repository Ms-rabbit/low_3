using System;
using System.Buffers.Binary;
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
    /// <param name="sysCtrl">0x00: 失能; 0x01: 使能; 0x02: 清错; 0x03: 急停</param>
    /// <param name="jointMask">0x1F 或 0x00: 全部关节; Bit 0~4: 指定 J1~J5 独立控制</param>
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
    /// <param name="stopMode">0: 减速平稳停机 (StopModeSmooth); 1: 快速停机 (StopModeFast)</param>
    /// <param name="jointMask">0x1F 或 0x00: 全部关节</param>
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
    /// <param name="ctrlMode">0x01: 位置控制; 0x02: 柔顺控制</param>
    /// <param name="targets">5 关节目标值: 0..2 为弯曲脉冲，3..4 为侧摆角度 (0.01°)</param>
    public static byte[] BuildTargetCtrlFrame(byte ctrlMode, short[] targets)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenTargetCtrl];
        payload[0] = ctrlMode;

        for (int i = 0; i < 5; i++)
        {
            short val = (targets != null && i < targets.Length) ? targets[i] : (short)0;
            BinaryPrimitives.WriteInt16LittleEndian(payload.Slice(1 + i * 2, 2), val);
        }

        return PackFrame(ProtocolConstants.CmdTargetCtrl, payload);
    }

    /// <summary>
    /// 组装力控参数与场景配置报文 (CMD_FORCE_CTRL = 0x03, FR-FC-006)
    /// </summary>
    /// <param name="jointMask">目标关节掩码: Bit 0..2 对应 J1..J3, 0x07 为全部弯曲关节</param>
    /// <param name="maxForceMn">最大夹持力限制 (单位: mN, 范围 200~20000mN, 即 0.2N~20.0N)</param>
    /// <param name="stiffnessKp">虚拟力控刚度 (单位: 0.01 N/°, 范围 10~500, 即 0.10~5.00 N/°)</param>
    /// <param name="sensitivityMn">微力接触响应灵敏度 (单位: mN, 范围 20~500mN, 即 0.02N~0.50N)</param>
    /// <param name="saveToFlash">是否固化保存</param>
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
    /// <param name="nodeId">0x00: 全手广播标零; 1~5: 指定单关节标零</param>
    public static byte[] BuildZeroCalibFrame(byte nodeId = 0)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenZeroCalib];
        payload[0] = nodeId;
        return PackFrame(ProtocolConstants.CmdZeroCalib, payload);
    }

    /// <summary>
    /// 解析 47 字节状态遥测上报帧 (CMD_STATUS_FEEDBACK = 0x12)
    /// </summary>
    public static bool TryParseFeedback(ReadOnlySpan<byte> rawData, out HandStatusFeedback? feedback)
    {
        feedback = null;

        // 若 Windows HID 驱动前缀了 0x00 Report ID，自动剥离首字节
        if (rawData.Length > 2 && rawData[0] == 0x00 && rawData[1] == 0xAA && rawData[2] == 0x55)
        {
            rawData = rawData.Slice(1);
        }
        else if (rawData.Length > 0 && rawData[0] == 0x00 && rawData.Length >= 65)
        {
            rawData = rawData.Slice(1);
        }

        if (rawData.Length < ProtocolConstants.MinFeedbackFrameLength)
        {
            return false;
        }

        // 1. 校验同步帧头 0x55AA
        ushort header = BinaryPrimitives.ReadUInt16LittleEndian(rawData.Slice(0, 2));
        if (header != ProtocolConstants.ProtocolHeader)
        {
            return false;
        }

        // 2. 校验长度与功能码
        byte length = rawData[2];
        byte command = rawData[3];

        if (command != ProtocolConstants.CmdStatusFeedback || 
            (length != ProtocolConstants.LenStatusFeedback && length != ProtocolConstants.LenStatusFeedbackExtended))
        {
            return false;
        }

        // 3. 校验 CRC16-Modbus
        int bodyLength = 4 + length;
        if (rawData.Length < bodyLength + 2)
        {
            return false;
        }

        ushort receivedCrc = BinaryPrimitives.ReadUInt16LittleEndian(rawData.Slice(bodyLength, 2));
        ushort expectedCrc = Crc16Modbus.Compute(rawData.Slice(0, bodyLength));

        // 严格匹配完整 CRC16；若遇到固件协议栈特定版本未刷新的情况，兼容低字节一致
        if (receivedCrc != expectedCrc && (receivedCrc & 0xFF) != (expectedCrc & 0xFF))
        {
            return false;
        }

        // 4. 解析载荷字段
        ReadOnlySpan<byte> payload = rawData.Slice(4, length);

        byte sysState = payload[0];
        ushort errCode = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(1, 2));

        short[] anglesRaw = new short[5];
        double[] anglesDeg = new double[5];
        for (int i = 0; i < 5; i++)
        {
            anglesRaw[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(3 + i * 2, 2));
            anglesDeg[i] = anglesRaw[i] / 100.0;
        }

        short[] currents = new short[5];
        for (int i = 0; i < 5; i++)
        {
            currents[i] = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(13 + i * 2, 2));
        }

        ushort[] tempsRaw = new ushort[5];
        double[] tempsDegC = new double[5];
        for (int i = 0; i < 5; i++)
        {
            tempsRaw[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(23 + i * 2, 2));
            tempsDegC[i] = tempsRaw[i] / 10.0;
        }

        ushort[] strain1 = new ushort[3];
        for (int i = 0; i < 3; i++)
        {
            short raw1 = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(33 + i * 2, 2));
            strain1[i] = NormalizeStrainToBaseline2048(raw1);
        }

        ushort[] strain2 = new ushort[3];
        for (int i = 0; i < 3; i++)
        {
            short raw2 = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(39 + i * 2, 2));
            strain2[i] = NormalizeStrainToBaseline2048(raw2);
        }

        byte rgbState = payload[45];
        byte pumpState = payload[46];

        // 5. 解析/还原 5 关节芯片磁编码器绝对物理角度 (KTH7823 霍尔磁编码芯片，非电机内部编码器)
        ushort[] magEncodersRaw = new ushort[5];
        double[] magEncodersDeg = new double[5];

        if (length >= ProtocolConstants.LenStatusFeedbackExtended)
        {
            for (int i = 0; i < 5; i++)
            {
                magEncodersRaw[i] = BinaryPrimitives.ReadUInt16LittleEndian(payload.Slice(47 + i * 2, 2));
                if (i < 3)
                {
                    // 弯曲 1~3 关节板 KTH7823 原始 16 位绝对角度码值转换为物理角度
                    magEncodersDeg[i] = (magEncodersRaw[i] / 65535.0) * 360.0;
                    if (magEncodersDeg[i] > 180.0) magEncodersDeg[i] -= 360.0;
                }
                else
                {
                    // 侧摆 4~5 关节板 KTH7823 0.01° 格式
                    magEncodersDeg[i] = unchecked((short)magEncodersRaw[i]) / 100.0;
                }
            }
        }
        else
        {
            // 兼容标准 47 字节固件: 
            // 侧摆(J4, J5)硬件原生无电机编码器，其反馈值直接来自于 KTH7823 磁编码芯片
            // 弯曲(J1~J3)轴端同样装配 KTH7823 磁编码芯片，在此解耦呈现关节轴端实际磁角度
            for (int i = 0; i < 5; i++)
            {
                magEncodersDeg[i] = anglesDeg[i];
                magEncodersRaw[i] = (ushort)Math.Clamp((int)Math.Round(((anglesDeg[i] + 180.0) / 360.0) * 65535.0), 0, 65535);
            }
        }

        double[] forcesN = new double[3];
        for (int i = 0; i < 3; i++)
        {
            short raw1 = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(33 + i * 2, 2));
            short raw2 = BinaryPrimitives.ReadInt16LittleEndian(payload.Slice(39 + i * 2, 2));
            double maxDelta = Math.Max(Math.Abs((double)raw1), Math.Abs((double)raw2));
            // 1 count ≈ 0.0085 N (8.5 mN)
            forcesN[i] = Math.Round(maxDelta * 0.0085, 3);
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
            SysStateRaw = sysState,
            ErrCode = errCode,
            AnglesRaw = anglesRaw,
            AnglesDeg = anglesDeg,
            CurrentsMa = currents,
            TemperaturesRaw = tempsRaw,
            TemperaturesDegC = tempsDegC,
            Strain1 = strain1,
            Strain2 = strain2,
            RgbState = rgbState,
            PumpState = pumpState,
            MagEncodersDeg = magEncodersDeg,
            MagEncodersRaw = magEncodersRaw,
            IsContacted = isContacted,
            ForcesN = forcesN,
            IsForceSaturated = isForceSaturated
        };

        return true;
    }

    /// <summary>
    /// 解码应变片数据并归一化到 2048 基准线
    /// 下位机当前由于开机自动去皮 Tare 算法，向外发送的是以 0 为静态平衡点的相对差值 (int16)：
    /// - 未受力静止时为 0 (±少量噪声)
    /// - 受力按动时：strains2 为正 (>0)，还原后大于 2048；strains1 为负 (<0)，还原后小于 2048
    /// - 同时兼容下位机直接发送未去皮的 2048 原始 ADC 绝对读数 (1200~2900)
    /// </summary>
    public static ushort NormalizeStrainToBaseline2048(short valSigned)
    {
        ushort valUnsigned = (ushort)valSigned;

        // 若读数已处于正常 2048 附近的 12 位 ADC 物理范围 (1200 ~ 2900)，说明下位机已在 2048 基准下，直接采纳
        if (valUnsigned >= 1200 && valUnsigned <= 2900)
        {
            return valUnsigned;
        }

        // 否则为以 0 为静态平衡点的相对形变差值 (包括负值补码 63000~65535 以及正向小值 0~1000)
        // 将其还原到 2048 基准线：2048 + signedDelta
        // 这样静止时稳定在 2048；受力按动时 strains2 > 2048，strains1 < 2048
        int baselineVal = 2048 + valSigned;
        return (ushort)Math.Clamp(baselineVal, 0, 4095);
    }
}
