using System;

namespace HandHostApp.Models;

/// <summary>
/// 系统工作日志条目模型
/// </summary>
public class LogEntry
{
    public DateTime Timestamp { get; init; } = DateTime.Now;
    public string TimeString => Timestamp.ToString("HH:mm:ss.fff");
    public string Level { get; init; } = "INFO";
    public string Source { get; init; } = "系统";
    public string Message { get; init; } = string.Empty;

    public string LevelColor => Level switch
    {
        "ERROR" => "#DC2626",
        "WARN"  => "#D97706",
        "CMD"   => "#2563EB",
        _       => "#059669"
    };

    public string LevelBg => Level switch
    {
        "ERROR" => "#FEF2F2",
        "WARN"  => "#FFFBEB",
        "CMD"   => "#EFF6FF",
        _       => "#ECFDF5"
    };
}
