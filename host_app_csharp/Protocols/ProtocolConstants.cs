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
    public const byte CmdGraspCtrl = 0x05;        // 抓取控制指令
    public const byte CmdParamRead = 0x06;        // 通用参数读取指令
    public const byte CmdParamWrite = 0x07;       // 通用参数配置指令
    public const byte CmdVersionQuery = 0x10;     // 硬件/固件版本查询指令
    public const byte CmdCalibAck = 0x11;         // 标定结果应答包
    public const byte CmdStatusFeedback = 0x12;   // 直接观看数据遥测回传 (55B / 47B)
    public const byte CmdFaultListReport = 0x13;  // 多故障并发列表查询/上报 (32B, FRSAF008)
    public const byte CmdFaultSnapshotRead = 0x14;// 历史故障快照读取 (16B, FRSAF008)
    public const byte CmdRawDebugFeedback = 0x15; // 科研调试原始数据上报 (46B)
    public const byte CmdParamAck = 0x16;         // 参数读写应答包

    // OTA 固件升级命令集 (0x20 ~ 0x24)
    public const byte CmdOtaStart = 0x20;         // 请求进入 OTA 模式并擦除目标区 (15B)
    public const byte CmdOtaData = 0x21;          // 下发 48B 对齐固件分片 (4B+N)
    public const byte CmdOtaVerify = 0x22;        // 触发整包 CRC32 校验与提交 (1B)
    public const byte CmdOtaReboot = 0x23;        // 复位目标节点生效 (1B)
    public const byte CmdOtaAck = 0x24;           // 下位机统一 OTA 应答包 (6B)
    public const int OtaDataChunkSize = 48;       // 单包有效固件载荷上限 (严格 8 字节双字对齐)

    // 目标板硬件类型标识 (对齐 ota_shared.h)
    public const ushort HwTypeMasterG474 = 0x01;
    public const ushort HwTypeFingerBend = 0x02;
    public const ushort HwTypeFingerWave = 0x03;

    public const byte DataTypeObserve = 0x01;     // 直接观看业务数据区分码
    public const byte DataTypeRawDebug = 0x02;    // 科研调试原始数据区分码

    // 系统状态控制子命令 (CMD_SYS_CTRL)
    public const byte SysCtrlDisable = 0x00;      // 停机失能 / 卸力
    public const byte SysCtrlEnable = 0x01;       // 伺服使能 / 闭环
    public const byte SysCtrlClearFault = 0x02;   // 清除保护故障 (复位全部故障)
    public const byte SysCtrlEStop = 0x03;        // 急停停止控制 (FR007)
    public const byte SysCtrlClearNonFatal = 0x04;// 清除非严重故障 (不影响手转动，保留错误码记录)
    public const byte SysCtrlSetFaultOverride = 0x05;// 故障码屏蔽与单指调试模式 (stop_mode: 1=启用屏蔽, 0=关闭保护)
    public const byte ParamIdFaultOverrideMask = 0x06;// 故障码屏蔽掩码参数 ID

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

    // 抓取模式定义 (CMD_GRASP_CTRL)
    public const byte GraspModeRelease  = 0x00; // 全部张开/释放
    public const byte GraspModePinch    = 0x01; // 两指/三指轻柔捏取
    public const byte GraspModeFist     = 0x02; // 强力握紧 (握拳)
    public const byte GraspModeCylinder = 0x03; // 圆柱包络抓取
    public const byte GraspModeCustom   = 0x04; // 自定义角度抓取

    // 标定类型定义 (CMD_ZERO_CALIB)
    public const byte CalibTypeHallZero   = 0x01; // 霍尔关节机械零点标定
    public const byte CalibTypeStrainTare = 0x02; // 应变片力传感器零点去皮标定 (Tare)

    // 参数 ID 枚举 (CMD_PARAM_READ / CMD_PARAM_WRITE)
    public const byte ParamIdTelemetryPeriod   = 0x01; // 上报周期 (单位: ms)
    public const byte ParamIdTelemetryMode     = 0x02; // 上报数据类型 (1:观看, 2:调试, 3:交替)
    public const byte ParamIdCommTimeoutLimit = 0x03; // 通信超时判定阈值 (单位: ms)
    public const byte ParamIdTimeoutPolicy     = 0x04; // 超时安全策略 (0:失能释放, 1:保持抓取姿态就地锁止, FRSAF007)
    public const byte ParamIdStrainFaultPolicy = 0x05; // 应变片故障策略 (0:停止力控退回位置模式, 1:保持力控, FRSAF005)
    public const byte ParamIdMotorInternalModeMask = 0x07; // 电机内编辅助标零/无磁铁调试模式掩码 (Bit0~2: J1~J3)
    public const double MotorPulsesPerRev = 1858149.0;     // TMC6460 电机每转一圈脉冲数 (360°电机 = 9.0°手指, 40:1 减速比)
    public const double BendDegPerMotorRev = 9.0;          // 电机转一圈对应手指弯曲 9.0°
    public const double MotorPulsesPerJointDeg = 206461.0; // TMC6460 40:1 减速比换算: 1° 关节角 = 1858149 / 9 = 206461 pulses
    public const byte ParamIdForceLimitAll     = 0x10; // 最大夹持力上限 (mN)
    public const byte ParamIdForceKpAll        = 0x11; // 力控刚度 (0.01 N/°)
    public const byte ParamIdForceSensAll      = 0x12; // 微力灵敏度 (mN)
    public const byte ParamIdBendLimitMin      = 0x20; // 弯曲关节最小限位
    public const byte ParamIdBendLimitMax      = 0x21; // 弯曲关节最大限位
    public const byte ParamIdWaveLimitMin      = 0x22; // 侧摆关节最小限位
    public const byte ParamIdWaveLimitMax      = 0x23; // 侧摆关节最大限位
        public const byte ParamIdBendMaxVel        = 0x24; // 弯曲关节最大速度 (pulse/s)
    public const byte ParamIdWavePidKp         = 0x25; // 侧摆电机位置 PID Kp (0.01)
    public const byte ParamIdStrainZeroOffset  = 0x30; // 应变片零点基线 Offset (count)
    public const byte ParamIdStrainScale       = 0x31; // 应变片力标定系数 (0.0001 N/ct, 默认 85)
    public const byte ParamIdStrainCalibJ1S1   = 0x32; // J1 应变片 S1 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值)
    public const byte ParamIdStrainCalibJ1S2   = 0x33; // J1 应变片 S2 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值)
    public const byte ParamIdStrainCalibJ2S1   = 0x34; // J2 应变片 S1 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值)
    public const byte ParamIdStrainCalibJ2S2   = 0x35; // J2 应变片 S2 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值)
    public const byte ParamIdStrainCalibJ3S1   = 0x36; // J3 应变片 S1 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值)
    public const byte ParamIdStrainCalibJ3S2   = 0x37; // J3 应变片 S2 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值)
    public const byte ParamIdHallZeroJ1        = 0x40; // J1 霍尔绝对零位偏置
    public const byte ParamIdHallZeroJ2        = 0x41; // J2 霍尔绝对零位偏置
    public const byte ParamIdHallZeroJ3        = 0x42; // J3 霍尔绝对零位偏置
    public const byte ParamIdHallZeroJ4        = 0x43; // J4 霍尔绝对零位偏置
    public const byte ParamIdHallZeroJ5        = 0x44; // J5 霍尔绝对零位偏置
    public const byte ParamIdPhiEOffsetJ1      = 0x45; // J1 电机电角度零偏 PHI_E_OFFSET (自动写从机 Flash)
    public const byte ParamIdPhiEOffsetJ2      = 0x46; // J2 电机电角度零偏 PHI_E_OFFSET (自动写从机 Flash)
    public const byte ParamIdPhiEOffsetJ3      = 0x47; // J3 电机电角度零偏 PHI_E_OFFSET (自动写从机 Flash)
    public const byte ParamIdPhiEAutoCalib     = 0x48; // 触发电机电角度自动寻零并写 Flash (val=0:全部弯曲指, 1~3:指定 J1~J3)
    public const byte ParamIdFilterAlphaWave   = 0x50; // 侧摆滤波系数 Alpha (0.01, 默认 35)
    public const byte ParamIdFilterAlphaKth    = 0x51; // 弯曲滤波系数 Alpha (0.01, 默认 30)
    public const byte ParamIdFilterAlphaTemp   = 0x52; // 温度滤波系数 Alpha (0.01, 默认 15)
    public const byte ParamIdFilterEkfQ        = 0x53; // TinyEKF 过程噪声协方差 Q (0.001, 默认 50)
    public const byte ParamIdFilterEkfR        = 0x54; // TinyEKF 测量噪声协方差 R (0.01, 默认 1012)
    public const byte ParamIdRestoreDefault    = 0xF0; // 恢复出厂设置
    public const byte ParamIdSaveToFlash       = 0xFF; // 将当前所有配置与标定参数固化至 Flash

    // 载荷长度定义
    public const int LenSysCtrl = 2;              // 系统控制载荷 (Byte 0: sysCtrl, Byte 1: jointMask)
    public const int LenSysCtrlWithMode = 3;      // 系统控制带模式载荷 (Byte 0: sysCtrl, Byte 1: jointMask, Byte 2: stopMode)
    public const int LenTargetCtrl = 11;
    public const int LenTargetCtrlDualStage = 17;     // 双阶段目标位置控制载荷 (1B mode + 5*2B base + 3*2B mid = 17B)
    public const int LenForceCtrl = 8;            // 力控参数载荷 (Byte 0: mask, 1..2: maxF, 3..4: Kp, 5..6: sens, 7: save)
    public const int LenZeroCalib = 1;
    public const int LenZeroCalibEx = 2;          // 标定扩展载荷 (Byte 0: nodeId, Byte 1: calibType)
    public const int LenGraspCtrl = 5;            // 抓取控制载荷 (Byte 0: mode, 1..2: speed, 3..4: maxForce)
    public const int LenParamRead = 1;            // 参数读取载荷 (Byte 0: paramId)
    public const int LenParamWrite = 5;           // 参数写入载荷 (Byte 0: paramId, 1..4: paramVal)
    public const int LenStatusFeedback = 47;
    public const int LenStatusFeedbackExtended = 57; // 包含 5 关节 KTH7823 芯片磁编码器原始数据 (10B)
    public const int LenStatusFeedbackV2 = 55;       // 新版直接观看数据完整载荷 (含区分位/预留位/目标角度/接触力/板温)
    public const int LenStatusFeedbackDualStage = 58; // 双阶段直接观看数据完整载荷 (55B + 3B mid angles = 58B)
    public const int LenRawDebugFeedbackLegacy = 46; // 历史科研调试原始数据载荷长度 (仅含侧摆2路裸ADC)
    public const int LenRawDebugFeedback = 52;       // 科研调试原始数据载荷长度 (含区分位/预留位/5路原始霍尔/6路裸应变片/3路电机/5路裸温度ADC = 52B)
    public const int LenRawDebugFeedbackWithChipTemp = 58; // 扩展科研调试原始数据载荷长度 (+3路TMC6460芯片结温 +3路TMC6460诊断状态位 = 58B)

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

    // ============================================================
    // 固件标准 16 位故障码枚举 (对齐 3.14 BR-GL-063~078 与 FRSAF004~008)
    // ============================================================
    public const ushort FaultHallOpenCircuit    = 0x0101; // [一级严重P0] 霍尔传感器断路/跳变/无反馈 (FRSAF004)
    public const ushort FaultHallZeroOffset     = 0x0102; // [二级一般P1] 霍尔零点偏移超限
    public const ushort FaultStrainOpenShort    = 0x0103; // [一级严重P0] 应变片力传感断路/短路 (FRSAF005)
    public const ushort FaultStrainZeroDrift    = 0x0104; // [二级一般P1] 应变片零点漂移超标 (FRSAF005)
    public const ushort FaultCanCommTimeout     = 0x0201; // [二级一般P1] CAN/USB通信超时 (FRSAF007)
    public const ushort FaultPacketCrcErr       = 0x0202; // [三级告警]   报文CRC校验错误
    public const ushort FaultMotorTempWarn      = 0x0301; // [三级告警]   电机预警高温 (绕组>=110℃)
    public const ushort FaultMotorTempDerate    = 0x0302; // [一级严重P0] 电机降额高温 (绕组>=120℃)
    public const ushort FaultMotorTempCutoff    = 0x0303; // [一级严重P0] 电机切断超温 (绕组>=130℃)
    public const ushort FaultBusVoltageAbnormal = 0x0304; // [二级一般P1] 母线电压异常
    public const ushort FaultDriverChipTempWarn = 0x0305; // [三级告警]   TMC6460 驱动芯片高温预警 (>=130℃)
    public const ushort FaultDriverChipOtCutoff = 0x0306; // [一级严重P0] TMC6460 驱动芯片过温失能 (>=150℃软切断/165℃硬件热关断)
    public const ushort FaultDriverChipFault    = 0x0307; // [一级严重P0] TMC6460 驱动芯片异常失能 (GDRV_ON归零/短路/欠压)

    // TMC6460 驱动芯片精简诊断位掩码 (与固件 tmc6460_diag 对齐)
    public const byte TmcDiagGdrvOn             = 0x01; // Bit0: 硬件功率级使能中 (GDRV_ON_STATE=1)
    public const byte TmcDiagChipTempWarn       = 0x02; // Bit1: 芯片结温预警 (>=130℃)
    public const byte TmcDiagChipTempSoftCutoff = 0x04; // Bit2: 芯片结温软切断 (>=150℃)
    public const byte TmcDiagChipHwOvertemp     = 0x08; // Bit3: 芯片 165℃ 硬件热关断 (OT_FAIL/TEMP_LIMIT_FAIL)
    public const byte TmcDiagUnexpectedDisable  = 0x10; // Bit4: 软件使能中但 GDRV_ON 异常归零
    public const byte TmcDiagShortOrUvFault     = 0x20; // Bit5: 短路/欠压/电荷泵故障
    public const byte TmcDiagDriverStateFault   = 0x40; // Bit6: 驱动处于 ControlState::Fault (含 SPI 离线)
    public const byte TmcDiagAnyChipEvent       = 0x80; // Bit7: CHIP.EVENTS (0x000A) 存在非零硬件事件位
    public const ushort FaultJointPosOverlimit  = 0x0401; // [一级严重P0] 关节正向超程限位
    public const ushort FaultMotorStallOverload = 0x0402; // [一级严重P0] 电机堵转过载 (FRSAF008)

    // ============================================================
    // 固件标准 16 位全局错误码枚举 (对齐 3.12 IR-12-ENUM-001)
    // ============================================================
    public const ushort ErrOk                   = 0x0000;
    public const ushort ErrInvalidArg           = 0x0101;
    public const ushort ErrJointOutLimit        = 0x0102;
    public const ushort ErrHwEmergencyStop      = 0x0203;
    public const ushort ErrMotorOverCurrent     = 0x0301;
    public const ushort ErrMotorTempOver        = 0x0302;
    public const ushort ErrMotorTempWarn        = 0x0303;
    public const ushort ErrMotorDriverFault     = 0x0304;
    public const ushort ErrHallDisconnect       = 0x0401; // [FAULT] 霍尔传感器断线/采样异常 (FRSAF004)
    public const ushort ErrStrainDisconnect     = 0x0402; // [FAULT] 应变片传感器断线 (FRSAF005)
    public const ushort ErrStrainSaturate       = 0x0403; // [WARN]  应变片信号溢出饱和 (FRSAF005)
    public const ushort ErrForceLimitLatch      = 0x0407; // [WARN]  应变片力控超限触发位置锁存 (FR-FC-006)
    public const ushort ErrFanNoSpeed           = 0x0501; // [WARN]  风扇无转速反馈 (FRSAF006)
    public const ushort ErrCoolingSysFault      = 0x0502; // [FAULT] 水冷散热异常限矩 (FRSAF006)
    public const ushort ErrCanBusOff            = 0x0601;
    public const ushort ErrCmdTimeout           = 0x0602; // [WARN]  指令/通信超时 (FRSAF007)
    public const ushort ErrNotInOtaMode         = 0x0204;
    public const ushort ErrOtaHwMismatch        = 0x0701;
    public const ushort ErrOtaCrcFail           = 0x0702;
    public const ushort ErrOtaFlashWrite        = 0x0703;
    public const ushort ErrOtaBootRollback      = 0x0704;
    public const ushort ErrOtaNotAllow          = 0x0705;
    public const ushort ErrOtaSizeInvalid       = 0x0706;
    public const ushort ErrFlashReadWrite       = 0x0801;
    public const ushort ErrEsdSurgeDetect       = 0x0802;
}
