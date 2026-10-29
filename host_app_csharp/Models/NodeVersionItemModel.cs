using CommunityToolkit.Mvvm.ComponentModel;

namespace HandHostApp.Models;

/// <summary>
/// 样机各节点（主控与5个指节从节点）硬件与固件版本、96-bit 芯片唯一 UID 追溯展示模型
/// </summary>
public partial class NodeVersionItemModel : ObservableObject
{
    [ObservableProperty] private byte _nodeId;
    [ObservableProperty] private string _nodeName = string.Empty;
    [ObservableProperty] private string _deviceTypeName = string.Empty;
    [ObservableProperty] private string _hwVersion = "--";
    [ObservableProperty] private string _fwVersion = "--";
    [ObservableProperty] private string _buildDate = "--";
    [ObservableProperty] private string _buildTime = "--";
    [ObservableProperty] private string _chipUid = "---- ---- ---- ---- ---- ----";
    [ObservableProperty] private bool _isOnline = false;
    [ObservableProperty] private string _statusBadge = "待查询";
}
