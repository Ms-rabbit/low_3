using System;
using System.Buffers.Binary;
using System.IO;
using System.Text;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 下位机返回的统一 OTA 应答包 (CMD_OTA_ACK = 0x24, 6B Payload)
/// </summary>
public sealed class OtaAckFeedback
{
    public byte TargetId { get; init; }
    public byte CmdEcho { get; init; }
    public ushort Seq { get; init; }
    public ushort ErrCode { get; init; }

    public bool IsOk => ErrCode == ProtocolConstants.ErrOk;
}

/// <summary>
/// 上位机 UI 升级进度通知模型
/// </summary>
public sealed class OtaProgressInfo
{
    public byte TargetId { get; init; }
    public string StageText { get; init; } = string.Empty;
    public double Percent { get; init; }
    public int SentBytes { get; init; }
    public int TotalBytes { get; init; }
}

/// <summary>
/// 解析并校验由 tools/pack_ota.py 生成的带 64 字节 "OTAH" 固定头的 .ota 固件包
/// </summary>
public sealed class OtaImagePackage
{
    public const uint HeaderMagic = 0x4F544148U; // "OTAH"
    public const int HeaderByteSize = 64;

    public ushort HwType { get; init; }
    public ushort HwRev { get; init; }
    public uint FwVersion { get; init; }
    public uint ImageSize { get; init; }
    public uint ImageCrc32 { get; init; }
    public string BuildStamp { get; init; } = string.Empty;
    public byte[] FirmwareBytes { get; init; } = Array.Empty<byte>();

    public string FwVersionString =>
        $"v{(FwVersion >> 16) & 0xFF}.{(FwVersion >> 8) & 0xFF}.{FwVersion & 0xFF}";

    /// <summary>
    /// 标准 IEEE 802.3 CRC32 (与 common_ota/ota_flash.c 及 Python zlib.crc32 完全一致)
    /// </summary>
    public static uint ComputeCrc32(ReadOnlySpan<byte> data)
    {
        uint crc = 0xFFFFFFFFU;
        for (int i = 0; i < data.Length; i++)
        {
            crc ^= data[i];
            for (int bit = 0; bit < 8; bit++)
            {
                if ((crc & 1U) != 0U)
                    crc = (crc >> 1) ^ 0xEDB88320U;
                else
                    crc >>= 1;
            }
        }
        return ~crc;
    }

    public static OtaImagePackage LoadFromFile(string filePath)
    {
        if (!File.Exists(filePath))
        {
            throw new FileNotFoundException("未找到指定的 .ota 固件文件", filePath);
        }

        byte[] raw = File.ReadAllBytes(filePath);
        if (raw.Length <= HeaderByteSize)
        {
            throw new InvalidDataException($"固件文件长度过小 ({raw.Length} 字节)，不是有效的 .ota 升级包。");
        }

        ReadOnlySpan<byte> span = raw.AsSpan();
        uint magic = BinaryPrimitives.ReadUInt32LittleEndian(span.Slice(0, 4));
        if (magic != HeaderMagic)
        {
            throw new InvalidDataException(
                $"文件头魔数不匹配 (0x{magic:X8} != 0x{HeaderMagic:X8})，请选择由编译后脚本生成的 .ota 文件而非裸 .bin/.hex！");
        }

        uint expectedHeaderCrc = BinaryPrimitives.ReadUInt32LittleEndian(span.Slice(60, 4));
        uint actualHeaderCrc = ComputeCrc32(span.Slice(0, 60));
        if (expectedHeaderCrc != actualHeaderCrc)
        {
            throw new InvalidDataException(
                $"64 字节固件头 CRC32 校验失败 (期望 0x{expectedHeaderCrc:X8}, 实际 0x{actualHeaderCrc:X8})。");
        }

        ushort hwType = BinaryPrimitives.ReadUInt16LittleEndian(span.Slice(4, 2));
        ushort hwRev = BinaryPrimitives.ReadUInt16LittleEndian(span.Slice(6, 2));
        uint fwVer = BinaryPrimitives.ReadUInt32LittleEndian(span.Slice(8, 4));
        uint imageSize = BinaryPrimitives.ReadUInt32LittleEndian(span.Slice(12, 4));
        uint imageCrc = BinaryPrimitives.ReadUInt32LittleEndian(span.Slice(16, 4));

        if (raw.Length != HeaderByteSize + (int)imageSize)
        {
            throw new InvalidDataException(
                $"固件体实际长度 ({raw.Length - HeaderByteSize}B) 与文件头声明长度 ({imageSize}B) 不一致。");
        }

        byte[] fwBytes = raw.AsSpan(HeaderByteSize, (int)imageSize).ToArray();
        uint actualImageCrc = ComputeCrc32(fwBytes);
        if (actualImageCrc != imageCrc)
        {
            throw new InvalidDataException(
                $"固件镜像体 CRC32 校验失败 (期望 0x{imageCrc:X8}, 实际 0x{actualImageCrc:X8})，文件已损坏。");
        }

        string stamp = Encoding.ASCII.GetString(span.Slice(20, 40)).TrimEnd('\0', ' ');

        return new OtaImagePackage
        {
            HwType = hwType,
            HwRev = hwRev,
            FwVersion = fwVer,
            ImageSize = imageSize,
            ImageCrc32 = imageCrc,
            BuildStamp = stamp,
            FirmwareBytes = fwBytes
        };
    }

    public static ushort GetExpectedHwTypeForNode(byte targetNodeId) => targetNodeId switch
    {
        0 => ProtocolConstants.HwTypeMasterG474,
        1 or 2 or 3 => ProtocolConstants.HwTypeFingerBend,
        4 or 5 => ProtocolConstants.HwTypeFingerWave,
        _ => 0
    };
}
