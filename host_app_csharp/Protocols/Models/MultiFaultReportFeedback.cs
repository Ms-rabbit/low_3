using System;
using System.Collections.Generic;

namespace HandHostApp.Protocols.Models;

/// <summary>
/// 故障列表中单项记录 (4 Bytes，对齐 IR-12-003 / 3.14.4)
/// </summary>
public sealed class FaultListItem
{
    public ushort Code { get; init; }
    public byte FaultLevel { get; init; } // 0: INFO, 1: WARN, 2: FAULT, 3: FATAL
    public byte JointChId { get; init; }  // 0: 整机/系统, 1~5: J1~J5
    public byte JointId => JointChId;
    public uint Timestamp { get; init; } = 0;
}

/// <summary>
/// 多故障并发上报快照 (CMD_FAULT_LIST_REPORT = 0x13, 定长 32 字节)
/// 严格对齐 FRSAF008 多故障码上报规范
/// </summary>
public sealed class MultiFaultReportFeedback
{
    public DateTime Timestamp { get; init; } = DateTime.Now;
    public byte ActiveCount { get; init; }
    public byte HighestLevel { get; init; }
    public ushort PrimaryErr { get; init; }
    public List<FaultListItem> Items { get; init; } = new();

    /// <summary>
    /// 故障条目别名
    /// </summary>
    public List<FaultListItem> Faults => Items;

    /// <summary>
    /// 是否存在降额保护 (散热系统异常或温度保护限制 50% 力矩)
    /// </summary>
    public bool DerateActive => Items.Exists(x => 
        x.Code == ProtocolConstants.ErrCoolingSysFault || 
        x.Code == ProtocolConstants.ErrFanNoSpeed || 
        x.Code == ProtocolConstants.FaultMotorTempDerate);
}
