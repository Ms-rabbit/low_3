namespace HandHostApp.Protocols;

/// <summary>
/// CRC16-Modbus 算法实现
/// 多项式: X^16 + X^15 + X^2 + 1 (逆序多项式 0xA001)
/// 初始值: 0xFFFF
/// 输出异或: 0x0000
/// </summary>
public static class Crc16Modbus
{
    private static readonly ushort[] Table = new ushort[256];

    static Crc16Modbus()
    {
        for (ushort i = 0; i < 256; i++)
        {
            ushort cur = i;
            for (int j = 0; j < 8; j++)
            {
                if ((cur & 1) != 0)
                {
                    cur = (ushort)((cur >> 1) ^ 0xA001);
                }
                else
                {
                    cur >>= 1;
                }
            }
            Table[i] = cur;
        }
    }

    /// <summary>
    /// 计算指定字节缓冲区的 CRC16-Modbus 校验和
    /// </summary>
    public static ushort Compute(ReadOnlySpan<byte> buffer)
    {
        ushort crc = 0xFFFF;
        foreach (byte b in buffer)
        {
            byte index = (byte)(crc ^ b);
            crc = (ushort)((crc >> 8) ^ Table[index]);
        }
        return crc;
    }
}
