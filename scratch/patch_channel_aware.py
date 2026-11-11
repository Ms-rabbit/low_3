import os

filepath = r'd:\吴湘芮\灵巧手\低自由度灵巧手三指五自由度\低自由度灵巧手各模块\low_3\host_app_csharp\ViewModels\MainViewModel.cs'
with open(filepath, 'r', encoding='utf-8') as f:
    c = f.read()

t_vm = '''    private FaultItemModel CreateFaultItem(ushort code, byte level, byte jointId, uint timestamp)
    {
        var item = new FaultItemModel
        {
            Code = code,
            CodeHex = $"0x{code:X4}",
            JointId = jointId,
            TargetJoint = jointId > 0 ? $"关节 J{jointId}" : "整机/主控",
            TriggerTime = DateTime.Now
        };'''

r_vm = '''    private FaultItemModel CreateFaultItem(ushort code, byte level, byte jointId, uint timestamp)
    {
        byte jNum = (byte)(jointId >= 0x10 ? (jointId >> 4) : jointId);
        byte subCh = (byte)(jointId >= 0x10 ? (jointId & 0x0F) : 0);

        string targetStr = "整机/主控";
        if (jNum > 0)
        {
            if (subCh == 1)
                targetStr = $"关节 J{jNum}-S1 (主受力)";
            else if (subCh == 2)
                targetStr = $"关节 J{jNum}-S2 (副偏载)";
            else
                targetStr = $"关节 J{jNum}";
        }

        var item = new FaultItemModel
        {
            Code = code,
            CodeHex = $"0x{code:X4}",
            JointId = jointId,
            TargetJoint = targetStr,
            TriggerTime = DateTime.Now
        };'''

assert t_vm in c, 't_vm not found'
c = c.replace(t_vm, r_vm, 1)
print('Patched t_vm header')

t_strain = '''            case ProtocolConstants.FaultStrainOpenShort:
                item.RequirementId = "FRSAF005";
                item.Name = jointId > 0 ? $"J{jointId} 应变片力传感器断线/短路" : "应变片力传感器断线/短路";
                item.Category = "力传感故障";
                item.Level = "非严重故障 (P1)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = SelectedStrainFaultPolicy == 1 ? "保持当前顺应力控继续运行" : "已退出顺应力控模式，退回位置控制";
                item.Description = "监测应变片采集通道状态，出现断线或短路异常，可配置退出力控";
                break;

            case ProtocolConstants.FaultStrainZeroDrift:
            case ProtocolConstants.ErrStrainSaturate:
                item.RequirementId = "FRSAF005";
                item.Name = $"J{jointId} 应变片采集饱和/零点漂移";
                item.Category = "力传感警告";
                item.Level = "非严重告警 (P2)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "力控数据饱和滤波限制，可清除非严重限制恢复转动";
                item.Description = "监测采样溢出或零位漂移，识别力传感异常";
                break;'''

r_strain = '''            case ProtocolConstants.FaultStrainOpenShort:
                item.RequirementId = "FRSAF005";
                string sideDesc = subCh == 1 ? $"J{jNum}-S1 主受力应变片 (指腹)" :
                                  subCh == 2 ? $"J{jNum}-S2 副偏载应变片 (指侧)" :
                                  (jNum > 0 ? $"J{jNum} 应变片" : "应变片");
                item.Name = $"{sideDesc}断线/短路";
                item.Category = "力传感故障";
                item.Level = "非严重故障 (P1)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = SelectedStrainFaultPolicy == 1 ? "保持当前顺应力控继续运行" : "已退出顺应力控模式，退回位置控制";
                item.Description = $"监测到 {sideDesc} 采集通道异常，电桥断路或轨饱和";
                break;

            case ProtocolConstants.FaultStrainZeroDrift:
            case ProtocolConstants.ErrStrainSaturate:
                item.RequirementId = "FRSAF005";
                string sideDescSat = subCh == 1 ? $"J{jNum}-S1 (指腹)" :
                                     subCh == 2 ? $"J{jNum}-S2 (指侧)" :
                                     $"J{jNum}";
                item.Name = $"{sideDescSat} 应变片采集饱和/零点漂移";
                item.Category = "力传感警告";
                item.Level = "非严重告警 (P2)";
                item.LevelBadgeBg = "#FEF3C7";
                item.LevelBadgeFg = "#B45309";
                item.IsFatal = false;
                item.IsClearable = true;
                item.ActionTaken = "力控数据饱和滤波限制，可清除非严重限制恢复转动";
                item.Description = $"监测到 {sideDescSat} 采样溢出或零位漂移，识别力传感异常";
                break;'''

assert t_strain in c, 't_strain not found'
c = c.replace(t_strain, r_strain, 1)
print('Patched t_strain')

with open(filepath, 'w', encoding='utf-8', newline='') as f:
    f.write(c)

print('MainViewModel.cs successfully patched and saved!')
