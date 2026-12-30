using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Windows;
using System.Windows.Controls;
using ScottPlot;
using ScottPlot.Plottables;
using HandHostApp.Models;

namespace HandHostApp;

public sealed class MiniWaveformSnapshot
{
    public double SampleTimeSec { get; init; }
    public bool IsRawMode { get; init; }
    public bool HasActual { get; init; }
    public bool HasRaw { get; init; }

    public double[] TargetAnglesDeg { get; init; } = new double[5];
    public double[] ActualAnglesDeg { get; init; } = new double[5];
    public double[] ForceS1N { get; init; } = new double[3];
    public double[] ForceS2N { get; init; } = new double[3];
    public double[] TempsDegC { get; init; } = new double[5];
    public double[] MagAnglesDeg { get; init; } = new double[5];
    public double[] CurrentsMa { get; init; } = new double[5];

    public double[] RawStrain1 { get; init; } = new double[3];
    public double[] RawStrain2 { get; init; } = new double[3];
    public double[] RawTemps { get; init; } = new double[5];
    public double[] RawMotorPos { get; init; } = new double[3];
    public double[] RawMagUnwrapped { get; init; } = new double[5];
    public double[] RawMotorTqe { get; init; } = new double[3];
    public double StrainBaseline { get; init; } = 2048.0;
}

public partial class MiniWaveformWindow : Window
{
    // 实际物理数据 Loggers
    private readonly DataLogger[] _targetLoggers = new DataLogger[5];
    private readonly DataLogger[] _actualLoggers = new DataLogger[5];
    private readonly DataLogger[] _strainLoggers = new DataLogger[6];
    private readonly DataLogger[] _tempLoggers = new DataLogger[5];
    private readonly DataLogger[] _magLoggers = new DataLogger[5];
    private readonly DataLogger[] _currentLoggers = new DataLogger[5];

    // 科研原始数据 Loggers
    private readonly DataLogger[] _rawMotorPosLoggers = new DataLogger[3];
    private readonly DataLogger[] _rawStrainLoggers = new DataLogger[6];
    private readonly DataLogger[] _rawTempLoggers = new DataLogger[5];
    private readonly DataLogger[] _rawMagLoggers = new DataLogger[5];
    private readonly DataLogger[] _rawCurrentLoggers = new DataLogger[3];

    private HorizontalLine? _zeroBaselineLine;

    // 0: 角度/电机脉冲, 1: 指尖接触力/应变计数, 2: 驱动温度/裸ADC, 3: 芯片磁编码/磁编计数, 4: 相电流/原始力矩Iq
    private int _sensorTypeIndex = 0;
    private int _filterIndex = 0; // 0: 全部, 1~5: J1~J5
    private bool _isRawMode = false;
    private double _lastSampleTime = 0;
    private double _strainBaseline = 2048.0;
    private long _lastMiniRenderTime = 0;
    private bool _isInitialized = false;

    private static readonly ScottPlot.Color[] JointColors = new[]
    {
        ScottPlot.Color.FromHex("#DC2626"), // J1
        ScottPlot.Color.FromHex("#EA580C"), // J2
        ScottPlot.Color.FromHex("#D97706"), // J3
        ScottPlot.Color.FromHex("#059669"), // J4
        ScottPlot.Color.FromHex("#2563EB"), // J5
    };

    private static readonly ScottPlot.Color[] StrainColors = new[]
    {
        ScottPlot.Color.FromHex("#059669"), ScottPlot.Color.FromHex("#2563EB"), ScottPlot.Color.FromHex("#D97706"),
        ScottPlot.Color.FromHex("#DC2626"), ScottPlot.Color.FromHex("#0284C7"), ScottPlot.Color.FromHex("#7C3AED")
    };

    public MiniWaveformWindow()
    {
        InitializeComponent();
        InitPlot();
        _isInitialized = true;
        ApplySensorVisibilityAndAxes(resetY: true);
    }

    private void InitPlot()
    {
        var plot = MiniPlot.Plot;
        plot.FigureBackground.Color = ScottPlot.Color.FromHex("#FFFFFF");
        plot.DataBackground.Color = ScottPlot.Color.FromHex("#FAFAFA");

        plot.Axes.Color(ScottPlot.Color.FromHex("#475569"));
        plot.Grid.MajorLineColor = ScottPlot.Color.FromHex("#E2E8F0");

        plot.Axes.Bottom.Label.Text = "时间 (秒)";
        plot.Axes.Bottom.Label.ForeColor = ScottPlot.Color.FromHex("#475569");
        plot.Axes.Bottom.Label.FontSize = 11;

        plot.Axes.Left.Label.Text = "角度 (°)";
        plot.Axes.Left.Label.ForeColor = ScottPlot.Color.FromHex("#475569");
        plot.Axes.Left.Label.FontSize = 11;

        // 1. 角度跟踪 (实际)
        for (int i = 0; i < 5; i++)
        {
            var t = plot.Add.DataLogger();
            t.Color = JointColors[i];
            t.LinePattern = LinePattern.Dashed;
            t.LineWidth = 1.5f;
            t.LegendText = $"J{i + 1}目标";
            t.ManageAxisLimits = false;
            _targetLoggers[i] = t;

            var a = plot.Add.DataLogger();
            a.Color = JointColors[i];
            a.LinePattern = LinePattern.Solid;
            a.LineWidth = 2.0f;
            a.LegendText = $"J{i + 1}实际";
            a.ManageAxisLimits = false;
            _actualLoggers[i] = a;
        }

        // 2. 指尖接触力 (6通道, 实际)
        for (int i = 0; i < 6; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = StrainColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = (i < 3) ? $"F{i + 1}-S1" : $"F{i - 2}-S2";
            l.ManageAxisLimits = false;
            _strainLoggers[i] = l;
        }

        // 3. 驱动温度 (5轴, 实际)
        for (int i = 0; i < 5; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = $"T-J{i + 1}";
            l.ManageAxisLimits = false;
            _tempLoggers[i] = l;
        }

        // 4. 芯片磁编码 (5轴, 实际)
        for (int i = 0; i < 5; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = $"M-J{i + 1}";
            l.ManageAxisLimits = false;
            _magLoggers[i] = l;
        }

        // 5. 电机相电流 (5轴, 实际)
        for (int i = 0; i < 5; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 2.0f;
            l.LegendText = (i < 3) ? $"I-J{i + 1}" : $"I-J{i + 1}(估)";
            l.ManageAxisLimits = false;
            _currentLoggers[i] = l;
        }

        // 6. 科研原始数据 Loggers
        for (int i = 0; i < 3; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = $"M{i + 1}脉冲";
            l.ManageAxisLimits = false;
            _rawMotorPosLoggers[i] = l;
        }
        for (int i = 0; i < 6; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = StrainColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = (i < 3) ? $"F{i + 1}-S1码" : $"F{i - 2}-S2码";
            l.ManageAxisLimits = false;
            _rawStrainLoggers[i] = l;
        }
        for (int i = 0; i < 5; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = $"T-J{i + 1}原";
            l.ManageAxisLimits = false;
            _rawTempLoggers[i] = l;
        }
        for (int i = 0; i < 5; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 1.8f;
            l.LegendText = $"M-J{i + 1}码";
            l.ManageAxisLimits = false;
            _rawMagLoggers[i] = l;
        }
        for (int i = 0; i < 3; i++)
        {
            var l = plot.Add.DataLogger();
            l.Color = JointColors[i];
            l.LineWidth = 2.0f;
            l.LegendText = $"Iq-J{i + 1}";
            l.ManageAxisLimits = false;
            _rawCurrentLoggers[i] = l;
        }

        _zeroBaselineLine = plot.Add.HorizontalLine(0.0);
        _zeroBaselineLine.Color = ScottPlot.Color.FromHex("#94A3B8");
        _zeroBaselineLine.LinePattern = LinePattern.Dashed;
        _zeroBaselineLine.LineWidth = 1.1f;

        plot.Axes.SetLimitsX(0, 20);
        plot.Axes.SetLimitsY(-50, 95);
        plot.ShowLegend(Edge.Top);
    }

    public void UpdateTelemetry(MiniWaveformSnapshot snap)
    {
        _lastSampleTime = snap.SampleTimeSec;
        _strainBaseline = snap.StrainBaseline;

        if (_isRawMode != snap.IsRawMode)
        {
            _isRawMode = snap.IsRawMode;
            UpdateSensorComboLabels();
            ApplySensorVisibilityAndAxes(resetY: true);
        }

        double windowWidth = 20.0;
        double xMax = Math.Max(windowWidth, snap.SampleTimeSec);
        double xMin = Math.Max(0.0, snap.SampleTimeSec - windowWidth);
        MiniPlot.Plot.Axes.SetLimitsX(xMin, xMax);

        if (snap.HasActual)
        {
            for (int i = 0; i < 5; i++)
            {
                SafeAddPoint(_targetLoggers[i], snap.SampleTimeSec, snap.TargetAnglesDeg[i], 1000);
                SafeAddPoint(_actualLoggers[i], snap.SampleTimeSec, snap.ActualAnglesDeg[i], 1000);
                SafeAddPoint(_tempLoggers[i], snap.SampleTimeSec, snap.TempsDegC[i], 1000);
                SafeAddPoint(_magLoggers[i], snap.SampleTimeSec, snap.MagAnglesDeg[i], 1000);
                SafeAddPoint(_currentLoggers[i], snap.SampleTimeSec, snap.CurrentsMa[i], 1000);
            }
            for (int i = 0; i < 3; i++)
            {
                SafeAddPoint(_strainLoggers[i], snap.SampleTimeSec, snap.ForceS1N[i], 1000);
                SafeAddPoint(_strainLoggers[i + 3], snap.SampleTimeSec, snap.ForceS2N[i], 1000);
            }
        }

        if (snap.HasRaw)
        {
            for (int i = 0; i < 3; i++)
            {
                SafeAddPoint(_rawMotorPosLoggers[i], snap.SampleTimeSec, snap.RawMotorPos[i], 1000);
                SafeAddPoint(_rawStrainLoggers[i], snap.SampleTimeSec, snap.RawStrain1[i], 1000);
                SafeAddPoint(_rawStrainLoggers[i + 3], snap.SampleTimeSec, snap.RawStrain2[i], 1000);
                SafeAddPoint(_rawCurrentLoggers[i], snap.SampleTimeSec, snap.RawMotorTqe[i], 1000);
            }
            for (int i = 0; i < 5; i++)
            {
                SafeAddPoint(_rawTempLoggers[i], snap.SampleTimeSec, snap.RawTemps[i], 1000);
                SafeAddPoint(_rawMagLoggers[i], snap.SampleTimeSec, snap.RawMagUnwrapped[i], 1000);
            }
        }

        UpdateBottomReadout(snap);

        long now = Environment.TickCount64;
        if (now - _lastMiniRenderTime >= 100 && MiniPlot.ActualWidth > 10)
        {
            _lastMiniRenderTime = now;
            try { MiniPlot.Refresh(); } catch { }
        }
    }

    private void UpdateBottomReadout(MiniWaveformSnapshot snap)
    {
        double t = snap.SampleTimeSec;
        int jIdx = _filterIndex; // 0 = all, 1..5 = J1..J5

        switch (_sensorTypeIndex)
        {
            case 0: // 角度 / 电机脉冲
                if (!_isRawMode)
                {
                    if (jIdx == 0)
                    {
                        double maxErr = 0;
                        for (int i = 0; i < 5; i++) maxErr = Math.Max(maxErr, Math.Abs(snap.TargetAnglesDeg[i] - snap.ActualAnglesDeg[i]));
                        TxtTelemetryStatus.Text = $"时间: {t:F1}s | 角度 J1:{snap.ActualAnglesDeg[0]:F1}° J2:{snap.ActualAnglesDeg[1]:F1}° J3:{snap.ActualAnglesDeg[2]:F1}°";
                        TxtTrackingError.Text = $"最大误差: {maxErr:F1}°";
                    }
                    else
                    {
                        int idx = jIdx - 1;
                        double err = Math.Abs(snap.TargetAnglesDeg[idx] - snap.ActualAnglesDeg[idx]);
                        TxtTelemetryStatus.Text = $"时间: {t:F1}s | J{jIdx} 目标:{snap.TargetAnglesDeg[idx]:F1}° 实际:{snap.ActualAnglesDeg[idx]:F1}°";
                        TxtTrackingError.Text = $"J{jIdx} 误差: {err:F1}°";
                    }
                }
                else
                {
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | 脉冲 M1:{snap.RawMotorPos[0]:F0} M2:{snap.RawMotorPos[1]:F0} M3:{snap.RawMotorPos[2]:F0}";
                    TxtTrackingError.Text = "科研原始脉冲";
                }
                break;

            case 1: // 接触力 / 应变计数
                if (!_isRawMode)
                {
                    double maxF = 0;
                    for (int i = 0; i < 3; i++) maxF = Math.Max(maxF, Math.Max(snap.ForceS1N[i], snap.ForceS2N[i]));
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | F1:{Math.Max(snap.ForceS1N[0], snap.ForceS2N[0]):F2}N F2:{Math.Max(snap.ForceS1N[1], snap.ForceS2N[1]):F2}N F3:{Math.Max(snap.ForceS1N[2], snap.ForceS2N[2]):F2}N";
                    TxtTrackingError.Text = $"峰值接触力: {maxF:F2} N";
                }
                else
                {
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | S1:[{snap.RawStrain1[0]:F0},{snap.RawStrain1[1]:F0},{snap.RawStrain1[2]:F0}] S2:[{snap.RawStrain2[0]:F0},{snap.RawStrain2[1]:F0},{snap.RawStrain2[2]:F0}]";
                    TxtTrackingError.Text = $"基准: {(int)_strainBaseline} cts";
                }
                break;

            case 2: // 温度
                if (!_isRawMode)
                {
                    double maxT = 0;
                    for (int i = 0; i < 5; i++) maxT = Math.Max(maxT, snap.TempsDegC[i]);
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | T1:{snap.TempsDegC[0]:F1}℃ T2:{snap.TempsDegC[1]:F1}℃ T3:{snap.TempsDegC[2]:F1}℃ T4:{snap.TempsDegC[3]:F1}℃ T5:{snap.TempsDegC[4]:F1}℃";
                    TxtTrackingError.Text = $"最高温度: {maxT:F1}℃";
                }
                else
                {
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | 原始温度/ADC: [{snap.RawTemps[0]:F0}, {snap.RawTemps[1]:F0}, {snap.RawTemps[2]:F0}, {snap.RawTemps[3]:F0}, {snap.RawTemps[4]:F0}]";
                    TxtTrackingError.Text = "科研原始温度";
                }
                break;

            case 3: // 磁编码
                if (!_isRawMode)
                {
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | 磁编 J1:{snap.MagAnglesDeg[0]:F1}° J2:{snap.MagAnglesDeg[1]:F1}° J3:{snap.MagAnglesDeg[2]:F1}° J4:{snap.MagAnglesDeg[3]:F1}° J5:{snap.MagAnglesDeg[4]:F1}°";
                    TxtTrackingError.Text = "KTH7823 绝对角";
                }
                else
                {
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | 磁编码 J1:{snap.RawMagUnwrapped[0]:F0} J2:{snap.RawMagUnwrapped[1]:F0} J3:{snap.RawMagUnwrapped[2]:F0}";
                    TxtTrackingError.Text = "16位裸计数";
                }
                break;

            case 4: // 相电流 / 原始力矩Iq
                if (!_isRawMode)
                {
                    double maxI = 0;
                    for (int i = 0; i < 5; i++) maxI = Math.Max(maxI, Math.Abs(snap.CurrentsMa[i]));
                    if (jIdx >= 1 && jIdx <= 5)
                    {
                        TxtTelemetryStatus.Text = $"时间: {t:F1}s | J{jIdx} 实时相电流: {snap.CurrentsMa[jIdx - 1]:F0} mA";
                        TxtTrackingError.Text = $"|I-J{jIdx}|: {Math.Abs(snap.CurrentsMa[jIdx - 1]):F0} mA";
                    }
                    else
                    {
                        TxtTelemetryStatus.Text = $"时间: {t:F1}s | I1:{snap.CurrentsMa[0]:F0} I2:{snap.CurrentsMa[1]:F0} I3:{snap.CurrentsMa[2]:F0} I4:{snap.CurrentsMa[3]:F0} I5:{snap.CurrentsMa[4]:F0} mA";
                        TxtTrackingError.Text = $"峰值相电流: {maxI:F0} mA";
                    }
                }
                else
                {
                    TxtTelemetryStatus.Text = $"时间: {t:F1}s | 原始Iq J1:{snap.RawMotorTqe[0]:F0} J2:{snap.RawMotorTqe[1]:F0} J3:{snap.RawMotorTqe[2]:F0}";
                    TxtTrackingError.Text = "TMC6460 Iq";
                }
                break;
        }
    }

    private void UpdateSensorComboLabels()
    {
        if (CmbSensorType == null || CmbSensorType.Items.Count < 5) return;
        ((ComboBoxItem)CmbSensorType.Items[0]).Content = _isRawMode ? "⚙️ 电机脉冲 (3轴)" : "📐 角度与误差 (5轴)";
        ((ComboBoxItem)CmbSensorType.Items[1]).Content = _isRawMode ? "🌊 应变计数 (6通道)" : "🌊 指尖接触力 (6通道)";
        ((ComboBoxItem)CmbSensorType.Items[2]).Content = _isRawMode ? "🌡️ 温度/裸ADC (5轴)" : "🌡️ 驱动温度 (5轴)";
        ((ComboBoxItem)CmbSensorType.Items[3]).Content = _isRawMode ? "🧲 磁编计数 (5轴)" : "🧲 芯片磁编码 (5轴)";
        ((ComboBoxItem)CmbSensorType.Items[4]).Content = _isRawMode ? "⚡ 原始力矩Iq (3轴)" : "⚡ 电机相电流 (5轴)";
    }

    private void ApplySensorVisibilityAndAxes(bool resetY)
    {
        if (!_isInitialized) return;

        // 1. 先全部隐藏
        foreach (var l in _targetLoggers) l.IsVisible = false;
        foreach (var l in _actualLoggers) l.IsVisible = false;
        foreach (var l in _strainLoggers) l.IsVisible = false;
        foreach (var l in _tempLoggers) l.IsVisible = false;
        foreach (var l in _magLoggers) l.IsVisible = false;
        foreach (var l in _currentLoggers) l.IsVisible = false;

        foreach (var l in _rawMotorPosLoggers) l.IsVisible = false;
        foreach (var l in _rawStrainLoggers) l.IsVisible = false;
        foreach (var l in _rawTempLoggers) l.IsVisible = false;
        foreach (var l in _rawMagLoggers) l.IsVisible = false;
        foreach (var l in _rawCurrentLoggers) l.IsVisible = false;

        if (_zeroBaselineLine != null) _zeroBaselineLine.IsVisible = false;

        // 2. 按当前传感器与通道筛选显示
        var plot = MiniPlot.Plot;
        switch (_sensorTypeIndex)
        {
            case 0: // 角度 / 电机脉冲
                if (!_isRawMode)
                {
                    for (int i = 0; i < 5; i++)
                    {
                        bool vis = (_filterIndex == 0) || (_filterIndex == i + 1);
                        _targetLoggers[i].IsVisible = vis;
                        _actualLoggers[i].IsVisible = vis;
                    }
                    plot.Axes.Left.Label.Text = "角度 (°)";
                    if (resetY) plot.Axes.SetLimitsY(-50, 95);
                }
                else
                {
                    for (int i = 0; i < 3; i++)
                    {
                        _rawMotorPosLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    }
                    plot.Axes.Left.Label.Text = "电机脉冲 (Counts)";
                    if (resetY) plot.Axes.SetLimitsY(-100000, 100000);
                }
                break;

            case 1: // 接触力 / 应变计数
                if (!_isRawMode)
                {
                    for (int i = 0; i < 3; i++)
                    {
                        bool vis = (_filterIndex == 0) || (_filterIndex == i + 1);
                        _strainLoggers[i].IsVisible = vis;
                        _strainLoggers[i + 3].IsVisible = vis;
                    }
                    if (_zeroBaselineLine != null) { _zeroBaselineLine.Y = 0.0; _zeroBaselineLine.IsVisible = true; }
                    plot.Axes.Left.Label.Text = "接触力 (N)";
                    if (resetY) plot.Axes.SetLimitsY(-0.5, 10.0);
                }
                else
                {
                    for (int i = 0; i < 3; i++)
                    {
                        bool vis = (_filterIndex == 0) || (_filterIndex == i + 1);
                        _rawStrainLoggers[i].IsVisible = vis;
                        _rawStrainLoggers[i + 3].IsVisible = vis;
                    }
                    if (_zeroBaselineLine != null) { _zeroBaselineLine.Y = _strainBaseline; _zeroBaselineLine.IsVisible = true; }
                    plot.Axes.Left.Label.Text = "原始计数 (Counts)";
                    if (resetY) plot.Axes.SetLimitsY(_strainBaseline - 550, _strainBaseline + 550);
                }
                break;

            case 2: // 温度
                if (!_isRawMode)
                {
                    for (int i = 0; i < 5; i++) _tempLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    plot.Axes.Left.Label.Text = "温度 (℃)";
                    if (resetY) plot.Axes.SetLimitsY(15, 65);
                }
                else
                {
                    for (int i = 0; i < 5; i++) _rawTempLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    plot.Axes.Left.Label.Text = "温度 (℃) / ADC";
                    if (resetY) plot.Axes.SetLimitsY(15, 65);
                }
                break;

            case 3: // 磁编码
                if (!_isRawMode)
                {
                    for (int i = 0; i < 5; i++) _magLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    plot.Axes.Left.Label.Text = "磁编码角度 (°)";
                    if (resetY) plot.Axes.SetLimitsY(-50, 95);
                }
                else
                {
                    for (int i = 0; i < 5; i++) _rawMagLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    plot.Axes.Left.Label.Text = "磁编码计数 (Counts)";
                    if (resetY) plot.Axes.SetLimitsY(-10000, 65535);
                }
                break;

            case 4: // 相电流 / 原始力矩Iq
                if (!_isRawMode)
                {
                    for (int i = 0; i < 5; i++) _currentLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    if (_zeroBaselineLine != null) { _zeroBaselineLine.Y = 0.0; _zeroBaselineLine.IsVisible = true; }
                    plot.Axes.Left.Label.Text = "相电流 (mA)";
                    if (resetY) plot.Axes.SetLimitsY(-1200, 1200);
                }
                else
                {
                    for (int i = 0; i < 3; i++) _rawCurrentLoggers[i].IsVisible = (_filterIndex == 0) || (_filterIndex == i + 1);
                    if (_zeroBaselineLine != null) { _zeroBaselineLine.Y = 0.0; _zeroBaselineLine.IsVisible = true; }
                    plot.Axes.Left.Label.Text = "原始力矩 Iq";
                    if (resetY) plot.Axes.SetLimitsY(-35000, 35000);
                }
                break;
        }

        try { MiniPlot?.Refresh(); } catch { }
    }

    private static void SafeAddPoint(DataLogger? logger, double x, double y, int maxPoints = 1000)
    {
        if (logger == null) return;
        logger.Add(x, y);
        int excess = logger.Data.Coordinates.Count - maxPoints;
        if (excess > 50)
        {
            logger.Data.Coordinates.RemoveRange(0, excess);
        }
    }

    private void OnSensorTypeChanged(object sender, SelectionChangedEventArgs e)
    {
        _sensorTypeIndex = CmbSensorType?.SelectedIndex ?? 0;
        ApplySensorVisibilityAndAxes(resetY: true);
    }

    private void OnJointFilterChanged(object sender, SelectionChangedEventArgs e)
    {
        _filterIndex = CmbJointFilter?.SelectedIndex ?? 0;
        ApplySensorVisibilityAndAxes(resetY: false);
    }

    private void OnTopmostChecked(object sender, RoutedEventArgs e) => this.Topmost = true;
    private void OnTopmostUnchecked(object sender, RoutedEventArgs e) => this.Topmost = false;

    private void OnResetViewClick(object sender, RoutedEventArgs e)
    {
        double windowWidth = 20.0;
        double xMax = Math.Max(windowWidth, _lastSampleTime);
        double xMin = Math.Max(0.0, _lastSampleTime - windowWidth);
        MiniPlot.Plot.Axes.SetLimitsX(xMin, xMax);
        ApplySensorVisibilityAndAxes(resetY: true);
    }

    private void OnClearClick(object sender, RoutedEventArgs e)
    {
        foreach (var l in _targetLoggers) l?.Clear();
        foreach (var l in _actualLoggers) l?.Clear();
        foreach (var l in _strainLoggers) l?.Clear();
        foreach (var l in _tempLoggers) l?.Clear();
        foreach (var l in _magLoggers) l?.Clear();
        foreach (var l in _currentLoggers) l?.Clear();

        foreach (var l in _rawMotorPosLoggers) l?.Clear();
        foreach (var l in _rawStrainLoggers) l?.Clear();
        foreach (var l in _rawTempLoggers) l?.Clear();
        foreach (var l in _rawMagLoggers) l?.Clear();
        foreach (var l in _rawCurrentLoggers) l?.Clear();

        OnResetViewClick(sender, e);
    }

    private bool _isRealClose = false;
    public void RealClose()
    {
        _isRealClose = true;
        try { this.Close(); } catch { }
    }

    protected override void OnClosing(CancelEventArgs e)
    {
        if (_isRealClose) return;
        e.Cancel = true;
        this.Hide();
    }
}
