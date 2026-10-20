namespace HandHostApp.Protocols;

/// <summary>
/// 灵巧手通信协议常量定义
/// 严格对齐 low_master USB Custom HID 协议规范 (usb_communication_specification.md)
/// </summary>
public static class ProtocolConstants
{
    // USB 设备标识
    public const int VendorId = 0x0483;
    public const int ProductId = 0x5750;

    // 协议帧物理规格
    public const int ReportLength = 64;           // 物理定长 64 字节
    public const ushort ProtocolHeader = 0x55AA;  // 帧头魔数 (小端发送: 0xAA, 0x55)
    public const byte HeaderLow = 0xAA;
    public const byte HeaderHigh = 0x55;

    // 功能码定义
    public const byte CmdSysCtrl = 0x01;          // 系统伺服状态控制 (1B)
    public const byte CmdTargetCtrl = 0x02;       // 5 轴目标位置控制 (11B)
    public const byte CmdForceCtrl = 0x03;        // 力控参数与场景配置 (8B, FR-FC-006)
    public const byte CmdZeroCalib = 0x04;        // 关节零位标定 (1B)
    public const byte CmdStatusFeedback = 0x12;   // 状态反馈回传 (47B)

    // 系统状态控制子命令 (CMD_SYS_CTRL)
    public const byte SysCtrlDisable = 0x00;      // 停机失能 / 卸力
    public const byte SysCtrlEnable = 0x01;       // 伺服使能 / 闭环
    public const byte SysCtrlClearFault = 0x02;   // 清除保护故障
    public const byte SysCtrlEStop = 0x03;        // 急停停止控制 (FR007)

    // 停止模式 (FR007 Stop Mode)
    public const byte StopModeSmooth = 0x00;      // 减速平稳停机 (按受控减速度斜坡平滑降速至0并闭环保持)
    public const byte StopModeFast   = 0x01;      // 快速停机 (瞬时锁定当前实际位置，高刚度快速抱死制动)

    // 关节使能掩码 (CMD_SYS_CTRL Joint Mask)
    public const byte JointMaskAll = 0x1F;        // 全部 5 关节 (0x1F 或 0x00)
    public const byte JointMaskJ1  = 0x01;        // J1 弯曲手指 1 (Bit 0)
    public const byte JointMaskJ2  = 0x02;        // J2 弯曲手指 2 (Bit 1)
    public const byte JointMaskJ3  = 0x04;        // J3 弯曲手指 3 (Bit 2)
    public const byte JointMaskJ4  = 0x08;        // J4 侧摆手指 4 (Bit 3)
    public const byte JointMaskJ5  = 0x10;        // J5 侧摆手指 5 (Bit 4)

    // 运动控制模式 (CMD_TARGET_CTRL)
    public const byte CtrlModePosition = 0x01;    // 位置控制模式
    public const byte CtrlModeCompliance = 0x02;  // 柔顺控制模式

    // 载荷长度定义
    public const int LenSysCtrl = 2;              // 系统控制载荷 (Byte 0: sysCtrl, Byte 1: jointMask)
    public const int LenSysCtrlWithMode = 3;      // 系统控制带模式载荷 (Byte 0: sysCtrl, Byte 1: jointMask, Byte 2: stopMode)
    public const int LenTargetCtrl = 11;
    public const int LenForceCtrl = 8;            // 力控参数载荷 (Byte 0: mask, 1..2: maxF, 3..4: Kp, 5..6: sens, 7: save)
    public const int LenZeroCalib = 1;
    public const int LenStatusFeedback = 47;
    public const int LenStatusFeedbackExtended = 57; // 包含 5 关节 KTH7823 芯片磁编码器原始数据 (10B)

    // 状态反馈最小包长 (Header 2B + Len 1B + Cmd 1B + Payload 47B + CRC 2B = 53B)
    public const int MinFeedbackFrameLength = 53;

    // 故障码与状态位掩码 (16-bit Error/Status Bitfield)
    public const ushort ErrBusOverVoltage   = 0x0001; // Bit 0: 母线过压 (>28V)
    public const ushort ErrBusUnderVoltage  = 0x0002; // Bit 1: 母线欠压 (<20V)
    public const ushort ErrJoint0OverCurrent = 0x0004; // Bit 2: 关节0堵转过流
    public const ushort ErrJoint1OverCurrent = 0x0008; // Bit 3: 关节1堵转过流
    public const ushort ErrJoint2OverCurrent = 0x0010; // Bit 4: 关节2堵转过流
    public const ushort ErrJoint3OverCurrent = 0x0020; // Bit 5: 关节3堵转过流
    public const ushort ErrJoint4OverCurrent = 0x0040; // Bit 6: 关节4堵转过流
    public const ushort ErrTargetOutOfRange = 0x0080; // Bit 7: 目标角度超出软件限位
    public const ushort ErrEstopActive      = 0x0100; // Bit 8: 系统急停锁止 (FR007)
    public const ushort StatContactJ1       = 0x0200; // Bit 9:  J1 弯曲指尖微力接触触发 (FR-FC-007)
    public const ushort StatContactJ2       = 0x0400; // Bit 10: J2 弯曲指尖微力接触触发 (FR-FC-007)
    public const ushort StatContactJ3       = 0x0800; // Bit 11: J3 弯曲指尖微力接触触发 (FR-FC-007)
    public const ushort StatForceSaturated  = 0x1000; // Bit 12: 夹持力达到上限恒力保持 (FR-FC-006)
    public const ushort ErrStrainSensorFault = 0x2000; // Bit 13: 力传感应变片故障 (断线/短路/饱和)
    public const ushort ErrOverTemperature  = 0x4000; // Bit 14: 腔体超温 (>65℃)
    public const ushort ErrUsbTimeout       = 0x8000; // Bit 15: USB离线超时保护 (>1000ms)

    /// <summary>
    /// 真实系统致命硬件故障掩码
    /// 仅包含会导致系统停机保护的物理故障位，严格排除目标限位警告 (0x0080)、触觉微触状态 (0x0200~0x0800) 与力饱和状态 (0x1000)
    /// </summary>
    public const ushort FaultMask = (ushort)(
        ErrBusOverVoltage |
        ErrBusUnderVoltage |
        ErrJoint0OverCurrent |
        ErrJoint1OverCurrent |
        ErrJoint2OverCurrent |
        ErrJoint3OverCurrent |
        ErrJoint4OverCurrent |
        ErrEstopActive |
        ErrStrainSensorFault |
        ErrOverTemperature |
        ErrUsbTimeout
    );
}
