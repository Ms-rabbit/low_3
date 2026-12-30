using System;
using System.Collections.Generic;
using System.IO;
using System.Text;

namespace HandHostApp.Utils;

/// <summary>
/// 实际物理数据采样快照
/// </summary>
public sealed class ActualSensorSample
{
    public double TimeSec { get; set; }
    public DateTime Timestamp { get; set; }
    public short[] Strain1 { get; set; } = new short[3];
    public short[] Strain2 { get; set; } = new short[3];
    public double[] MagAnglesDeg { get; set; } = new double[5];
    public double[] TemperaturesDegC { get; set; } = new double[5];
    public double BoardTempDegC { get; set; }
    public double[] TargetAnglesDeg { get; set; } = new double[5];
    public double[] ActualAnglesDeg { get; set; } = new double[5];
    public double[] ErrorsDeg { get; set; } = new double[5];
    public short[] CurrentsMa { get; set; } = new short[5];
}

/// <summary>
/// 科研调试原始数据采样快照
/// </summary>
public sealed class RawSensorSample
{
    public double TimeSec { get; set; }
    public DateTime Timestamp { get; set; }
    public short[] RawStrain1 { get; set; } = new short[3];
    public short[] RawStrain2 { get; set; } = new short[3];
    public ushort[] RawMagCounts { get; set; } = new ushort[5];
    public ushort[] RawTemps { get; set; } = new ushort[5];
    public double[] TargetAnglesDeg { get; set; } = new double[5];
    public int[] MotorPosRaw { get; set; } = new int[3];
    public short[] MotorTqeRaw { get; set; } = new short[3];
    public double[] RawErrors { get; set; } = new double[5];
}

/// <summary>
/// 灵巧手传感器数据记录与分别保存服务
/// 支持应变片、磁编码、温度、跟踪误差分别独立导出为 UTF-8 BOM CSV 文件
/// </summary>
public sealed class SensorDataRecordingManager
{
    private const int MaxRollingSamples = 12000; // 约 10 分钟历史滚动缓存 (20Hz)

    private readonly object _lock = new();
    private readonly List<ActualSensorSample> _rollingActual = new(2000);
    private readonly List<RawSensorSample> _rollingRaw = new(2000);

    private readonly List<ActualSensorSample> _sessionActual = new(2000);
    private readonly List<RawSensorSample> _sessionRaw = new(2000);

    private DateTime _recordStartTime;
    public bool IsRecording { get; private set; }

    public TimeSpan RecordingDuration => IsRecording ? DateTime.Now - _recordStartTime : TimeSpan.Zero;
    public int RecordedFrameCount
    {
        get
        {
            lock (_lock)
            {
                return Math.Max(_sessionActual.Count, _sessionRaw.Count);
            }
        }
    }

    public void StartRecording()
    {
        lock (_lock)
        {
            _sessionActual.Clear();
            _sessionRaw.Clear();
            _recordStartTime = DateTime.Now;
            IsRecording = true;
        }
    }

    public void StopRecording()
    {
        lock (_lock)
        {
            IsRecording = false;
        }
    }

    public void AddActualSample(double timeSec, short[] s1, short[] s2, double[] magAngles, double[] temps, double boardTemp, double[] targetAngles, double[] actualAngles, short[]? currentsMa = null)
    {
        var sample = new ActualSensorSample
        {
            TimeSec = timeSec,
            Timestamp = DateTime.Now,
            BoardTempDegC = boardTemp
        };

        Array.Copy(s1, sample.Strain1, Math.Min(s1.Length, 3));
        Array.Copy(s2, sample.Strain2, Math.Min(s2.Length, 3));
        Array.Copy(magAngles, sample.MagAnglesDeg, Math.Min(magAngles.Length, 5));
        Array.Copy(temps, sample.TemperaturesDegC, Math.Min(temps.Length, 5));
        Array.Copy(targetAngles, sample.TargetAnglesDeg, Math.Min(targetAngles.Length, 5));
        Array.Copy(actualAngles, sample.ActualAnglesDeg, Math.Min(actualAngles.Length, 5));
        if (currentsMa != null)
        {
            Array.Copy(currentsMa, sample.CurrentsMa, Math.Min(currentsMa.Length, 5));
        }
        for (int i = 0; i < 5; i++)
        {
            sample.ErrorsDeg[i] = sample.TargetAnglesDeg[i] - sample.ActualAnglesDeg[i];
        }

        lock (_lock)
        {
            if (_rollingActual.Count >= MaxRollingSamples) _rollingActual.RemoveAt(0);
            _rollingActual.Add(sample);

            if (IsRecording)
            {
                _sessionActual.Add(sample);
            }
        }
    }

    public void AddRawSample(double timeSec, short[] rawS1, short[] rawS2, ushort[] rawMagCounts, ushort[] rawTemps, double[] targetAngles, int[] motorPos, double[] actualAngles, short[]? motorTqeRaw = null)
    {
        var sample = new RawSensorSample
        {
            TimeSec = timeSec,
            Timestamp = DateTime.Now
        };

        Array.Copy(rawS1, sample.RawStrain1, Math.Min(rawS1.Length, 3));
        Array.Copy(rawS2, sample.RawStrain2, Math.Min(rawS2.Length, 3));
        Array.Copy(rawMagCounts, sample.RawMagCounts, Math.Min(rawMagCounts.Length, 5));
        Array.Copy(rawTemps, sample.RawTemps, Math.Min(rawTemps.Length, 5));
        Array.Copy(targetAngles, sample.TargetAnglesDeg, Math.Min(targetAngles.Length, 5));
        Array.Copy(motorPos, sample.MotorPosRaw, Math.Min(motorPos.Length, 3));
        if (motorTqeRaw != null)
        {
            Array.Copy(motorTqeRaw, sample.MotorTqeRaw, Math.Min(motorTqeRaw.Length, 3));
        }

        for (int i = 0; i < 5; i++)
        {
            double act = i < actualAngles.Length ? actualAngles[i] : 0.0;
            sample.RawErrors[i] = sample.TargetAnglesDeg[i] - act;
        }

        lock (_lock)
        {
            if (_rollingRaw.Count >= MaxRollingSamples) _rollingRaw.RemoveAt(0);
            _rollingRaw.Add(sample);

            if (IsRecording)
            {
                _sessionRaw.Add(sample);
            }
        }
    }

    /// <summary>
    /// 一键分别保存 4 类传感器数据文件 (应变片/磁编码/温度/误差)
    /// </summary>
    public List<string> ExportSeparateFiles(string targetDir, bool isRawMode, bool sessionOnly = false)
    {
        Directory.CreateDirectory(targetDir);
        string timeStr = DateTime.Now.ToString("yyyyMMdd_HHmmss");
        string modeStr = isRawMode ? "科研原始数据" : "实际物理数据";
        var savedPaths = new List<string>();

        if (isRawMode)
        {
            List<RawSensorSample> list;
            lock (_lock)
            {
                var src = (sessionOnly && _sessionRaw.Count > 0) ? _sessionRaw : _rollingRaw;
                list = new List<RawSensorSample>(src);
            }

            // 1. 应变片 (科研原始)
            string strainPath = Path.Combine(targetDir, $"应变片_{modeStr}_{timeStr}.csv");
            WriteRawStrainCsv(strainPath, list);
            savedPaths.Add(strainPath);

            // 2. 磁编码 (科研原始)
            string magPath = Path.Combine(targetDir, $"磁编码_{modeStr}_{timeStr}.csv");
            WriteRawMagCsv(magPath, list);
            savedPaths.Add(magPath);

            // 3. 温度 (科研原始)
            string tempPath = Path.Combine(targetDir, $"温度_{modeStr}_{timeStr}.csv");
            WriteRawTempCsv(tempPath, list);
            savedPaths.Add(tempPath);

            // 4. 跟踪误差 (科研原始)
            string errPath = Path.Combine(targetDir, $"跟踪误差_{modeStr}_{timeStr}.csv");
            WriteRawErrorCsv(errPath, list);
            savedPaths.Add(errPath);

            // 5. 原始力矩电流 Iq (科研原始)
            string curPath = Path.Combine(targetDir, $"相电流_{modeStr}_{timeStr}.csv");
            WriteRawCurrentCsv(curPath, list);
            savedPaths.Add(curPath);
        }
        else
        {
            List<ActualSensorSample> list;
            lock (_lock)
            {
                var src = (sessionOnly && _sessionActual.Count > 0) ? _sessionActual : _rollingActual;
                list = new List<ActualSensorSample>(src);
            }

            // 1. 应变片 (实际物理)
            string strainPath = Path.Combine(targetDir, $"应变片_{modeStr}_{timeStr}.csv");
            WriteActualStrainCsv(strainPath, list);
            savedPaths.Add(strainPath);

            // 2. 磁编码 (实际物理)
            string magPath = Path.Combine(targetDir, $"磁编码_{modeStr}_{timeStr}.csv");
            WriteActualMagCsv(magPath, list);
            savedPaths.Add(magPath);

            // 3. 温度 (实际物理)
            string tempPath = Path.Combine(targetDir, $"温度_{modeStr}_{timeStr}.csv");
            WriteActualTempCsv(tempPath, list);
            savedPaths.Add(tempPath);

            // 4. 跟踪误差 (实际物理)
            string errPath = Path.Combine(targetDir, $"跟踪误差_{modeStr}_{timeStr}.csv");
            WriteActualErrorCsv(errPath, list);
            savedPaths.Add(errPath);

            // 5. 电机相电流 (实际物理)
            string curPath = Path.Combine(targetDir, $"相电流_{modeStr}_{timeStr}.csv");
            WriteActualCurrentCsv(curPath, list);
            savedPaths.Add(curPath);
        }

        return savedPaths;
    }

    /// <summary>
    /// 保存单个指定传感器数据文件
    /// </summary>
    public string ExportSingleSensor(string targetDir, string sensorType, bool isRawMode, bool sessionOnly = false)
    {
        Directory.CreateDirectory(targetDir);
        string timeStr = DateTime.Now.ToString("yyyyMMdd_HHmmss");
        string modeStr = isRawMode ? "科研原始数据" : "实际物理数据";
        string outPath;

        if (isRawMode)
        {
            List<RawSensorSample> list;
            lock (_lock)
            {
                var src = (sessionOnly && _sessionRaw.Count > 0) ? _sessionRaw : _rollingRaw;
                list = new List<RawSensorSample>(src);
            }

            switch (sensorType.ToLowerInvariant())
            {
                case "strain":
                    outPath = Path.Combine(targetDir, $"应变片_{modeStr}_{timeStr}.csv");
                    WriteRawStrainCsv(outPath, list);
                    break;
                case "mag":
                case "magencoder":
                    outPath = Path.Combine(targetDir, $"磁编码_{modeStr}_{timeStr}.csv");
                    WriteRawMagCsv(outPath, list);
                    break;
                case "temp":
                case "temperature":
                    outPath = Path.Combine(targetDir, $"温度_{modeStr}_{timeStr}.csv");
                    WriteRawTempCsv(outPath, list);
                    break;
                case "current":
                    outPath = Path.Combine(targetDir, $"相电流_{modeStr}_{timeStr}.csv");
                    WriteRawCurrentCsv(outPath, list);
                    break;
                default:
                    outPath = Path.Combine(targetDir, $"跟踪误差_{modeStr}_{timeStr}.csv");
                    WriteRawErrorCsv(outPath, list);
                    break;
            }
        }
        else
        {
            List<ActualSensorSample> list;
            lock (_lock)
            {
                var src = (sessionOnly && _sessionActual.Count > 0) ? _sessionActual : _rollingActual;
                list = new List<ActualSensorSample>(src);
            }

            switch (sensorType.ToLowerInvariant())
            {
                case "strain":
                    outPath = Path.Combine(targetDir, $"应变片_{modeStr}_{timeStr}.csv");
                    WriteActualStrainCsv(outPath, list);
                    break;
                case "mag":
                case "magencoder":
                    outPath = Path.Combine(targetDir, $"磁编码_{modeStr}_{timeStr}.csv");
                    WriteActualMagCsv(outPath, list);
                    break;
                case "temp":
                case "temperature":
                    outPath = Path.Combine(targetDir, $"温度_{modeStr}_{timeStr}.csv");
                    WriteActualTempCsv(outPath, list);
                    break;
                case "current":
                    outPath = Path.Combine(targetDir, $"相电流_{modeStr}_{timeStr}.csv");
                    WriteActualCurrentCsv(outPath, list);
                    break;
                default:
                    outPath = Path.Combine(targetDir, $"跟踪误差_{modeStr}_{timeStr}.csv");
                    WriteActualErrorCsv(outPath, list);
                    break;
            }
        }

        return outPath;
    }

    private static readonly Encoding Utf8Bom = new UTF8Encoding(true);

    private static void WriteActualStrainCsv(string path, List<ActualSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,F1拇指_S1(cts),F1拇指_S2(cts),F2食指_S1(cts),F2食指_S2(cts),F3中指_S1(cts),F3中指_S2(cts)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.Strain1[0]},{s.Strain2[0]},{s.Strain1[1]},{s.Strain2[1]},{s.Strain1[2]},{s.Strain2[2]}");
        }
    }

    private static void WriteRawStrainCsv(string path, List<RawSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,原始F1_S1(cts),原始F1_S2(cts),原始F2_S1(cts),原始F2_S2(cts),原始F3_S1(cts),原始F3_S2(cts)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.RawStrain1[0]},{s.RawStrain2[0]},{s.RawStrain1[1]},{s.RawStrain2[1]},{s.RawStrain1[2]},{s.RawStrain2[2]}");
        }
    }

    private static void WriteActualMagCsv(string path, List<ActualSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1拇指磁编码(°),J2食指磁编码(°),J3中指磁编码(°),J4侧摆1磁编码(°),J5侧摆2磁编码(°)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.MagAnglesDeg[0]:F2},{s.MagAnglesDeg[1]:F2},{s.MagAnglesDeg[2]:F2},{s.MagAnglesDeg[3]:F2},{s.MagAnglesDeg[4]:F2}");
        }
    }

    private static void WriteRawMagCsv(string path, List<RawSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1芯片计数值(cts),J2芯片计数值(cts),J3芯片计数值(cts),J4侧摆计数值(cts),J5侧摆计数值(cts)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.RawMagCounts[0]},{s.RawMagCounts[1]},{s.RawMagCounts[2]},{s.RawMagCounts[3]},{s.RawMagCounts[4]}");
        }
    }

    private static void WriteActualTempCsv(string path, List<ActualSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1驱动温度(℃),J2驱动温度(℃),J3驱动温度(℃),J4驱动温度(℃),J5驱动温度(℃),主控板载温度(℃)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.TemperaturesDegC[0]:F1},{s.TemperaturesDegC[1]:F1},{s.TemperaturesDegC[2]:F1},{s.TemperaturesDegC[3]:F1},{s.TemperaturesDegC[4]:F1},{s.BoardTempDegC:F1}");
        }
    }

    private static void WriteRawTempCsv(string path, List<RawSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1温度裸ADC,J2温度裸ADC,J3温度裸ADC,J4侧摆裸ADC,J5侧摆裸ADC");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.RawTemps[0]},{s.RawTemps[1]},{s.RawTemps[2]},{s.RawTemps[3]},{s.RawTemps[4]}");
        }
    }

    private static void WriteActualErrorCsv(string path, List<ActualSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1目标(°),J1实际(°),J1跟踪误差(°),J2目标(°),J2实际(°),J2跟踪误差(°),J3目标(°),J3实际(°),J3跟踪误差(°),J4目标(°),J4实际(°),J4跟踪误差(°),J5目标(°),J5实际(°),J5跟踪误差(°)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.TargetAnglesDeg[0]:F2},{s.ActualAnglesDeg[0]:F2},{s.ErrorsDeg[0]:F2},{s.TargetAnglesDeg[1]:F2},{s.ActualAnglesDeg[1]:F2},{s.ErrorsDeg[1]:F2},{s.TargetAnglesDeg[2]:F2},{s.ActualAnglesDeg[2]:F2},{s.ErrorsDeg[2]:F2},{s.TargetAnglesDeg[3]:F2},{s.ActualAnglesDeg[3]:F2},{s.ErrorsDeg[3]:F2},{s.TargetAnglesDeg[4]:F2},{s.ActualAnglesDeg[4]:F2},{s.ErrorsDeg[4]:F2}");
        }
    }

    private static void WriteRawErrorCsv(string path, List<RawSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1目标(°),J1误差,J2目标(°),J2误差,J3目标(°),J3误差,J4目标(°),J4误差,J5目标(°),J5误差,M1电机脉冲,M2电机脉冲,M3电机脉冲");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.TargetAnglesDeg[0]:F2},{s.RawErrors[0]:F2},{s.TargetAnglesDeg[1]:F2},{s.RawErrors[1]:F2},{s.TargetAnglesDeg[2]:F2},{s.RawErrors[2]:F2},{s.TargetAnglesDeg[3]:F2},{s.RawErrors[3]:F2},{s.TargetAnglesDeg[4]:F2},{s.RawErrors[4]:F2},{s.MotorPosRaw[0]},{s.MotorPosRaw[1]},{s.MotorPosRaw[2]}");
        }
    }

    private static void WriteActualCurrentCsv(string path, List<ActualSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1相电流(mA),J2相电流(mA),J3相电流(mA),J4侧摆估算电流(mA),J5侧摆估算电流(mA)");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.CurrentsMa[0]},{s.CurrentsMa[1]},{s.CurrentsMa[2]},{s.CurrentsMa[3]},{s.CurrentsMa[4]}");
        }
    }

    private static void WriteRawCurrentCsv(string path, List<RawSensorSample> list)
    {
        using var sw = new StreamWriter(path, false, Utf8Bom);
        sw.WriteLine("时间(秒),绝对时间戳,J1原始力矩Iq,J2原始力矩Iq,J3原始力矩Iq");
        foreach (var s in list)
        {
            sw.WriteLine($"{s.TimeSec:F3},{s.Timestamp:yyyy-MM-dd HH:mm:ss.fff},{s.MotorTqeRaw[0]},{s.MotorTqeRaw[1]},{s.MotorTqeRaw[2]}");
        }
    }
}
