using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Windows;
using System.Windows.Controls;
using ScottPlot;
using ScottPlot.Plottables;
using HandHostApp.Models;

namespace HandHostApp;

public partial class MiniWaveformWindow : Window
{
    private readonly DataLogger[] _targetLoggers = new DataLogger[5];
    private readonly DataLogger[] _actualLoggers = new DataLogger[5];
    private int _filterIndex = 0; // 0: 全部, 1~5: J1~J5
    private double _lastSampleTime = 0;

    private static readonly ScottPlot.Color[] JointColors = new[]
    {
        ScottPlot.Color.FromHex("#2563EB"), // J1
        ScottPlot.Color.FromHex("#0EA5E9"), // J2
        ScottPlot.Color.FromHex("#10B981"), // J3
        ScottPlot.Color.FromHex("#F59E0B"), // J4
        ScottPlot.Color.FromHex("#8B5CF6"), // J5
    };

    public MiniWaveformWindow()
    {
        InitializeComponent();
        InitPlot();
    }

    private void InitPlot()
    {
        var plot = MiniPlot.Plot;
        plot.FigureBackground.Color = ScottPlot.Color.FromHex("#FFFFFF");
        plot.DataBackground.Color = ScottPlot.Color.FromHex("#FAFAFA");

        plot.Axes.Color(ScottPlot.Color.FromHex("#475569"));
        plot.Grid.MajorLineColor = ScottPlot.Color.FromHex("#E2E8F0");

        plot.Axes.Bottom.Label.Text = "时间 (秒, 严格非负)";
        plot.Axes.Bottom.Label.ForeColor = ScottPlot.Color.FromHex("#475569");
        plot.Axes.Bottom.Label.FontSize = 11;

        plot.Axes.Left.Label.Text = "角度 (°)";
        plot.Axes.Left.Label.ForeColor = ScottPlot.Color.FromHex("#475569");
        plot.Axes.Left.Label.FontSize = 11;

        for (int i = 0; i < 5; i++)
        {
            // 目标角度 (虚线)
            var targetLogger = plot.Add.DataLogger();
            targetLogger.Color = JointColors[i];
            targetLogger.LinePattern = LinePattern.Dashed;
            targetLogger.LineWidth = 1.6f;
            targetLogger.LegendText = $"J{i + 1} 目标";
            targetLogger.ManageAxisLimits = false;
            _targetLoggers[i] = targetLogger;

            // 实际角度 (实线)
            var actualLogger = plot.Add.DataLogger();
            actualLogger.Color = JointColors[i];
            actualLogger.LinePattern = LinePattern.Solid;
            actualLogger.LineWidth = 2.0f;
            actualLogger.LegendText = $"J{i + 1} 实际";
            actualLogger.ManageAxisLimits = false;
            _actualLoggers[i] = actualLogger;
        }

        plot.Axes.SetLimitsX(0, 20);
        plot.Axes.SetLimitsY(-50, 95);
        plot.ShowLegend(Edge.Top);

        MiniPlot.Refresh();
    }

    private long _lastMiniRenderTime = 0;

    public void UpdateTelemetry(double sampleTimeSec, IList<JointState> joints, double[] actualAnglesDeg)
    {
        _lastSampleTime = sampleTimeSec;

        // 统一计算严格非负的滑动时间轴区间: X 轴绝不出现负数
        double windowWidth = 20.0;
        double xMax = Math.Max(windowWidth, sampleTimeSec);
        double xMin = Math.Max(0.0, sampleTimeSec - windowWidth);
        MiniPlot.Plot.Axes.SetLimitsX(xMin, xMax);

        double maxError = 0;
        double currentTarget = 0;
        double currentActual = 0;

        for (int i = 0; i < 5; i++)
        {
            double target = (i < joints.Count) ? joints[i].TargetAngleDeg : 0;
            double actual = (i < actualAnglesDeg.Length) ? actualAnglesDeg[i] : 0;

            SafeAddPoint(_targetLoggers[i], sampleTimeSec, target, 1000);
            SafeAddPoint(_actualLoggers[i], sampleTimeSec, actual, 1000);

            double err = Math.Abs(target - actual);
            if (err > maxError) maxError = err;

            if (_filterIndex == (i + 1))
            {
                currentTarget = target;
                currentActual = actual;
            }
        }

        // 刷新底部文本状态
        if (_filterIndex == 0)
        {
            TxtTelemetryStatus.Text = $"时间: {sampleTimeSec:F1}s | J1~J5 全通道采样中";
            TxtTrackingError.Text = $"最大跟踪误差: {maxError:F1}°";
        }
        else
        {
            int jIdx = _filterIndex;
            double err = Math.Abs(currentTarget - currentActual);
            TxtTelemetryStatus.Text = $"时间: {sampleTimeSec:F1}s | J{jIdx} 目标: {currentTarget:+0.0;-0.0;0.0}° | 实际: {currentActual:+0.0;-0.0;0.0}°";
            TxtTrackingError.Text = $"J{jIdx} 跟踪误差: {err:F1}°";
        }

        // 画中画示波器控制在 10Hz (100ms) 渲染节拍，大幅削减 UI 线程 Skia 绘图开销，消除界面卡死
        long now = Environment.TickCount64;
        if (now - _lastMiniRenderTime >= 100 && MiniPlot.ActualWidth > 10)
        {
            _lastMiniRenderTime = now;
            try
            {
                MiniPlot.Refresh();
            }
            catch
            {
                // 忽略偶发绘制冲突
            }
        }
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

    private void OnJointFilterChanged(object sender, SelectionChangedEventArgs e)
    {
        _filterIndex = CmbJointFilter?.SelectedIndex ?? 0;

        for (int i = 0; i < 5; i++)
        {
            bool visible = (_filterIndex == 0) || (_filterIndex == (i + 1));
            if (_targetLoggers[i] != null) _targetLoggers[i].IsVisible = visible;
            if (_actualLoggers[i] != null) _actualLoggers[i].IsVisible = visible;
        }

        try
        {
            MiniPlot?.Refresh();
        }
        catch { }
    }

    private void OnTopmostChecked(object sender, RoutedEventArgs e)
    {
        this.Topmost = true;
    }

    private void OnTopmostUnchecked(object sender, RoutedEventArgs e)
    {
        this.Topmost = false;
    }

    private void OnResetViewClick(object sender, RoutedEventArgs e)
    {
        double windowWidth = 20.0;
        double xMax = Math.Max(windowWidth, _lastSampleTime);
        double xMin = Math.Max(0.0, _lastSampleTime - windowWidth);
        MiniPlot.Plot.Axes.SetLimitsX(xMin, xMax);
        MiniPlot.Plot.Axes.SetLimitsY(-50, 95);
        MiniPlot.Refresh();
    }

    private bool _isRealClose = false;
    public void RealClose()
    {
        _isRealClose = true;
        try { this.Close(); } catch { }
    }

    protected override void OnClosing(CancelEventArgs e)
    {
        if (_isRealClose)
        {
            return;
        }
        // 隐藏而不是销毁，保持后台波形曲线与配置不丢失
        e.Cancel = true;
        this.Hide();
    }
}
