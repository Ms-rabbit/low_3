using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Threading;
using HandHostApp.Models;
using HandHostApp.Protocols;
using HandHostApp.ViewModels;
using ScottPlot;
using ScottPlot.Plottables;
using ScottPlot.WPF;

namespace HandHostApp;

public partial class MainWindow : Window
{
    private MainViewModel? ViewModel => DataContext as MainViewModel;
    private readonly DispatcherTimer _chartTimer = new();

    // ScottPlot 5 DataLoggers
    private readonly DataLogger[] _strainLoggers = new DataLogger[6]; // S1(0..2), S2(3..5)
    private readonly DataLogger[] _tempLoggers = new DataLogger[5];   // T1..T5
    private readonly DataLogger[] _targetAngleLoggers = new DataLogger[5]; // J1..J5 目标角度 (虚线)
    private readonly DataLogger[] _actualAngleLoggers = new DataLogger[5]; // J1..J5 实际角度 (实线)

    // 控制页面内嵌迷你波形图 DataLoggers
    private readonly DataLogger[] _miniTargetLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniActualLoggers = new DataLogger[5];

    // 独立悬浮画中画示波器窗口
    private MiniWaveformWindow? _miniWindow;

    private double _sampleTimeSec = 0;

    private static readonly string CjkFontName = GetPreferredChineseFont();

    private static string GetPreferredChineseFont()
    {
        try
        {
            string detected = ScottPlot.Fonts.Detect("实时传感器示波器角度");
            if (!string.IsNullOrWhiteSpace(detected) && !detected.Equals("Segoe UI", StringComparison.OrdinalIgnoreCase))
            {
                return detected;
            }
        }
        catch { }
        return "Microsoft YaHei UI";
    }

    public MainWindow()
    {
        ScottPlot.Fonts.Default = CjkFontName;
        ScottPlot.Fonts.Sans = CjkFontName;

        InitializeComponent();

        InitializePlots();

        // 启动 ~20Hz UI 与波形图表刷新定时器
        _chartTimer.Interval = TimeSpan.FromMilliseconds(50);
        _chartTimer.Tick += OnChartTimerTick;
        _chartTimer.Start();
    }

    private void SetupPlotLightStyle(WpfPlot wpfPlot, string title, string yLabelText)
    {
        var plot = wpfPlot.Plot;
        plot.FigureBackground.Color = Color.FromHex("#FFFFFF");
        plot.DataBackground.Color = Color.FromHex("#F8FAFC");
        plot.Axes.Color(Color.FromHex("#475569"));
        plot.Grid.MajorLineColor = Color.FromHex("#E2E8F0");

        plot.Title(title);
        plot.Axes.Title.Label.FontName = CjkFontName;
        plot.Axes.Title.Label.FontSize = 13;
        plot.Axes.Title.Label.ForeColor = Color.FromHex("#0F172A");

        plot.Axes.Bottom.TickLabelStyle.FontName = CjkFontName;
        plot.Axes.Left.TickLabelStyle.FontName = CjkFontName;

        // X/Y 轴中文物理量纲说明 (X轴代表时间)
        plot.Axes.Bottom.Label.Text = "时间 (秒)";
        plot.Axes.Bottom.Label.FontName = CjkFontName;
        plot.Axes.Bottom.Label.FontSize = 11;

        plot.Axes.Left.Label.Text = yLabelText;
        plot.Axes.Left.Label.FontName = CjkFontName;
        plot.Axes.Left.Label.FontSize = 11;

        plot.Legend.FontName = CjkFontName;
        plot.Legend.BackgroundColor = Color.FromHex("#FFFFFF");
        plot.Legend.OutlineStyle.Color = Color.FromHex("#CBD5E1");
        plot.Legend.FontColor = Color.FromHex("#1E293B");
    }

    private void InitializePlots()
    {
        // 1. 初始化应变片示波器 (PlotStrain) - 明亮白底主题
        SetupPlotLightStyle(PlotStrain, "惠斯通电桥应变片受力波形 (指尖压力传感器 3指6通道)", "ADC 应变读数");

        var strainColors = new[]
        {
            Color.FromHex("#059669"), Color.FromHex("#2563EB"), Color.FromHex("#D97706"), // S1: J1, J2, J3
            Color.FromHex("#DC2626"), Color.FromHex("#0284C7"), Color.FromHex("#7C3AED")  // S2: J1, J2, J3
        };

        for (int i = 0; i < 6; i++)
        {
            var logger = PlotStrain.Plot.Add.DataLogger();
            logger.Color = strainColors[i];
            logger.LegendText = (i < 3) ? $"F{i+1}-S1主向" : $"F{i-2}-S2侧向";
            logger.ManageAxisLimits = false;
            _strainLoggers[i] = logger;
        }
        PlotStrain.Plot.Axes.SetLimitsX(0, 20);
        PlotStrain.Plot.Axes.SetLimitsY(1500, 2600);

        // 添加 2048 静态平衡参考基准虚线
        var baselineLine = PlotStrain.Plot.Add.HorizontalLine(2048);
        baselineLine.Color = Color.FromHex("#94A3B8");
        baselineLine.LinePattern = LinePattern.Dashed;
        baselineLine.LineWidth = 1.2f;
        baselineLine.LegendText = "2048 基准线";

        // 2. 初始化温度曲线 (PlotTemp) - 明亮白底主题
        SetupPlotLightStyle(PlotTemp, "5 轴电机驱动温度实时监控 (0.1℃ 精度)", "温度 (℃)");

        var tempColors = new[]
        {
            Color.FromHex("#DC2626"), Color.FromHex("#EA580C"), Color.FromHex("#D97706"),
            Color.FromHex("#059669"), Color.FromHex("#2563EB")
        };

        for (int i = 0; i < 5; i++)
        {
            var logger = PlotTemp.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LegendText = $"T-J{i+1} 驱动温度";
            logger.ManageAxisLimits = false;
            _tempLoggers[i] = logger;
        }
        PlotTemp.Plot.Axes.SetLimitsX(0, 20);
        PlotTemp.Plot.Axes.SetLimitsY(15, 65);

        // 3. 初始化角度跟踪曲线 (PlotAngles) - 目标角度(虚线) + 实际角度(实线)
        SetupPlotLightStyle(PlotAngles, "5 轴关节角度实时跟踪与误差对比 (目标虚线 / 实际实线)", "角度 (°)");

        for (int i = 0; i < 5; i++)
        {
            // 目标角度曲线 (虚线)
            var targetLogger = PlotAngles.Plot.Add.DataLogger();
            targetLogger.Color = tempColors[i];
            targetLogger.LinePattern = LinePattern.Dashed;
            targetLogger.LineWidth = 1.8f;
            targetLogger.LegendText = $"J{i+1} 目标";
            targetLogger.ManageAxisLimits = false;
            _targetAngleLoggers[i] = targetLogger;

            // 实际角度曲线 (实线)
            var actualLogger = PlotAngles.Plot.Add.DataLogger();
            actualLogger.Color = tempColors[i];
            actualLogger.LinePattern = LinePattern.Solid;
            actualLogger.LineWidth = 2.0f;
            actualLogger.LegendText = $"J{i+1} 实际";
            actualLogger.ManageAxisLimits = false;
            _actualAngleLoggers[i] = actualLogger;
        }
        PlotAngles.Plot.Axes.SetLimitsX(0, 20);
        PlotAngles.Plot.Axes.SetLimitsY(-50, 95);

        // 4. 初始化控制页内嵌迷你角度跟踪曲线 (PlotMiniAngle)
        SetupPlotLightStyle(PlotMiniAngle, "5 轴目标与实际角度实时跟踪 (小框缩略视窗)", "角度 (°)");
        for (int i = 0; i < 5; i++)
        {
            var targetLogger = PlotMiniAngle.Plot.Add.DataLogger();
            targetLogger.Color = tempColors[i];
            targetLogger.LinePattern = LinePattern.Dashed;
            targetLogger.LineWidth = 1.6f;
            targetLogger.LegendText = $"J{i+1} 目标";
            targetLogger.ManageAxisLimits = false;
            _miniTargetLoggers[i] = targetLogger;

            var actualLogger = PlotMiniAngle.Plot.Add.DataLogger();
            actualLogger.Color = tempColors[i];
            actualLogger.LinePattern = LinePattern.Solid;
            actualLogger.LineWidth = 1.8f;
            actualLogger.LegendText = $"J{i+1} 实际";
            actualLogger.ManageAxisLimits = false;
            _miniActualLoggers[i] = actualLogger;
        }
        PlotMiniAngle.Plot.Axes.SetLimitsX(0, 20);
        PlotMiniAngle.Plot.Axes.SetLimitsY(-50, 95);
        PlotMiniAngle.Plot.ShowLegend(Edge.Top);

        PlotStrain.Refresh();
        PlotTemp.Refresh();
        PlotAngles.Refresh();
    }

    private void OnChartTimerTick(object? sender, EventArgs e)
    {
        var vm = ViewModel;
        if (vm == null) return;

        var fb = vm.LatestFeedback;
        if (fb != null)
        {
            // 更新手势 2.5D 几何拓扑姿态与触觉光晕
            HandVisual.UpdatePosture(fb.AnglesDeg, fb.Strain1, fb.Strain2);

            // 无论停留在哪个选项卡，只要未暂停，均持续在后台采样记录！(彻底解决切换页面波形停止记录问题)
            if (!vm.IsWaveformPaused)
            {
                _sampleTimeSec += 0.05;

                // 1. 应变片数据后台持续采样 (限制最近 1000 点，彻底杜绝内存无节制增长和 Skia 渲染崩溃)
                for (int i = 0; i < 3; i++)
                {
                    SafeAddPoint(_strainLoggers[i], _sampleTimeSec, fb.Strain1[i], 1000);
                    SafeAddPoint(_strainLoggers[i + 3], _sampleTimeSec, fb.Strain2[i], 1000);
                }

                // 2. 驱动温度数据后台持续采样
                for (int i = 0; i < 5; i++)
                {
                    SafeAddPoint(_tempLoggers[i], _sampleTimeSec, fb.TemperaturesDegC[i], 1000);
                }

                // 3. 5轴目标角度与实际角度对比曲线后台持续采样
                double maxAngleErr = 0;
                for (int i = 0; i < 5; i++)
                {
                    double targetAngle = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0;
                    double actualAngle = fb.AnglesDeg[i];
                    SafeAddPoint(_targetAngleLoggers[i], _sampleTimeSec, targetAngle, 1000);
                    SafeAddPoint(_actualAngleLoggers[i], _sampleTimeSec, actualAngle, 1000);

                    SafeAddPoint(_miniTargetLoggers[i], _sampleTimeSec, targetAngle, 1000);
                    SafeAddPoint(_miniActualLoggers[i], _sampleTimeSec, actualAngle, 1000);

                    double err = Math.Abs(targetAngle - actualAngle);
                    if (err > maxAngleErr) maxAngleErr = err;
                }

                // 统一计算严格非负的滑动时间轴区间: X 轴绝不出现负数！
                double windowWidth = 20.0;
                double xMax = Math.Max(windowWidth, _sampleTimeSec);
                double xMin = Math.Max(0.0, _sampleTimeSec - windowWidth);

                // 4. 若大图示波器页面 (SelectedTabIndex == 1) 处于激活且具有有效尺寸，执行大图渲染
                if (vm.SelectedTabIndex == 1 && PlotStrain.ActualWidth > 10)
                {
                    PlotStrain.Plot.Axes.SetLimitsX(xMin, xMax);
                    PlotTemp.Plot.Axes.SetLimitsX(xMin, xMax);
                    PlotAngles.Plot.Axes.SetLimitsX(xMin, xMax);

                    try
                    {
                        PlotStrain.Refresh();
                        PlotTemp.Refresh();
                        PlotAngles.Refresh();
                    }
                    catch
                    {
                        // 吞没瞬时底层 Skia 渲染抖动，防止闪退
                    }
                }

                // 5. 若控制页面 (SelectedTabIndex == 0) 右栏“实时波形小框”处于展示状态，刷新内嵌迷你图
                if (vm.SelectedTabIndex == 0 && PanelMiniWave.Visibility == Visibility.Visible && PlotMiniAngle.ActualWidth > 10)
                {
                    PlotMiniAngle.Plot.Axes.SetLimitsX(xMin, xMax);
                    TxtMiniMaxErr.Text = $"最大误差: {maxAngleErr:F1}°";
                    try
                    {
                        PlotMiniAngle.Refresh();
                    }
                    catch { }
                }

                // 6. 若画中画独立悬浮窗处于打开状态，同步更新
                if (_miniWindow != null && _miniWindow.IsVisible)
                {
                    _miniWindow.UpdateTelemetry(_sampleTimeSec, vm.Joints, fb.AnglesDeg);
                }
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

    private void OnRightViewModeChanged(object sender, RoutedEventArgs e)
    {
        if (RbView3D?.IsChecked == true)
        {
            if (PanelHandVisual != null) PanelHandVisual.Visibility = Visibility.Visible;
            if (PanelMiniWave != null) PanelMiniWave.Visibility = Visibility.Collapsed;
        }
        else
        {
            if (PanelHandVisual != null) PanelHandVisual.Visibility = Visibility.Collapsed;
            if (PanelMiniWave != null) PanelMiniWave.Visibility = Visibility.Visible;
            if (PlotMiniAngle != null && PlotMiniAngle.ActualWidth > 10)
            {
                try { PlotMiniAngle.Refresh(); } catch { }
            }
        }
    }

    private void OnToggleMiniWaveformClick(object sender, RoutedEventArgs e)
    {
        try
        {
            if (_miniWindow == null)
            {
                _miniWindow = new MiniWaveformWindow();
                _miniWindow.Owner = this;
            }

            if (_miniWindow.IsVisible)
            {
                _miniWindow.Activate();
            }
            else
            {
                _miniWindow.Show();
                _miniWindow.Activate();
            }
        }
        catch (Exception)
        {
            try
            {
                _miniWindow = new MiniWaveformWindow();
                _miniWindow.Owner = this;
                _miniWindow.Show();
                _miniWindow.Activate();
            }
            catch (Exception ex)
            {
                MessageBox.Show($"打开画中画悬浮窗失败: {ex.Message}", "画中画提示", MessageBoxButton.OK, MessageBoxImage.Information);
            }
        }
    }

    private void OnClearPlotsClick(object sender, RoutedEventArgs e)
    {
        _sampleTimeSec = 0;
        foreach (var l in _strainLoggers) l.Clear();
        foreach (var l in _tempLoggers) l.Clear();
        foreach (var l in _targetAngleLoggers) l.Clear();
        foreach (var l in _actualAngleLoggers) l.Clear();
        foreach (var l in _miniTargetLoggers) l?.Clear();
        foreach (var l in _miniActualLoggers) l?.Clear();

        PlotStrain.Plot.Axes.SetLimitsX(0, 20);
        PlotTemp.Plot.Axes.SetLimitsX(0, 20);
        PlotAngles.Plot.Axes.SetLimitsX(0, 20);
        PlotAngles.Plot.Axes.SetLimitsY(-50, 95);

        PlotStrain.Refresh();
        PlotTemp.Refresh();
        PlotAngles.Refresh();
    }

    // 左侧竖向导航点击事件
    private void OnNavTab1Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 0;
        TxtCurrentPageTitle.Text = "🎮 电机控制与手势姿态监控";
    }

    private void OnNavTab2Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 1;
        TxtCurrentPageTitle.Text = "📈 传感器与波形示波器";
    }

    private void OnNavTab3Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 2;
        TxtCurrentPageTitle.Text = "🔄 动作序列与往复测试";
    }

    private void OnNavTab4Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 3;
        TxtCurrentPageTitle.Text = "ℹ️ 固件与内部参数";
    }

    private void OnNavTab5Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 4;
        TxtCurrentPageTitle.Text = "📜 系统工作与运行日志";
    }

    private void OnPosModeChecked(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null)
        {
            ViewModel.ControlMode = ProtocolConstants.CtrlModePosition;
        }
    }

    private void OnComplianceModeChecked(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null)
        {
            ViewModel.ControlMode = ProtocolConstants.CtrlModeCompliance;
        }
    }

    // =========================================================================
    // 关节角度滑块与目标控制状态鉴权与失效保护 (泄力/未使能/未连接时失效并弹窗提示)
    // =========================================================================

    private long _lastTipTimestamp = 0;
    private bool _isShowingTip = false;

    /// <summary>
    /// 校验当前关节是否满足角度控制条件 (必须满足：设备已连接、设备无故障、关节已使能非泄力状态)
    /// </summary>
    private bool IsJointControlAllowed(JointState? joint, out string errorTitle, out string errorMsg)
    {
        errorTitle = "操作提示";
        errorMsg = string.Empty;

        var vm = ViewModel;
        if (vm == null)
        {
            errorMsg = "未找到有效设备！";
            return false;
        }

        // 1. 检查上位机与灵巧手硬件连接状态
        if (!vm.IsConnected)
        {
            errorMsg = "未找到有效设备！\r\n当前灵巧手尚未与上位机建立有效连接，请先连接设备后再进行角度控制。";
            return false;
        }

        // 2. 检查设备是否存在致命故障锁死 (仅在硬件明确处于保护锁死 0xFF 状态时拦截)
        if (vm.SysStateRaw == 0xFF)
        {
            string detail = string.IsNullOrWhiteSpace(vm.FaultDetail) || vm.FaultDetail == "正常无故障" || vm.FaultDetail == "无故障"
                ? "系统故障保护锁死" 
                : vm.FaultDetail;
            errorMsg = $"请先排除故障并使能电机！\r\n当前灵巧手处于故障保护状态（{detail}，错误码：{vm.ErrCodeHex}）。";
            return false;
        }

        // 3. 检查当前关节是否使能 (若处于泄力或未使能状态则禁止控制滑块)
        if (joint == null || !joint.IsJointEnabled || vm.SysStateRaw == 0x00)
        {
            errorMsg = "请先使能电机！\r\n当前关节处于失能/泄力状态，请先点击【使能】按钮后再滑动控制角度。";
            return false;
        }

        return true;
    }

    /// <summary>
    /// 弹出防抖警告提示弹窗，防止用户连续拖动时弹窗重叠
    /// </summary>
    private void ShowWarningMessageBox(string title, string message)
    {
        long now = Environment.TickCount64;
        if (_isShowingTip || (now - _lastTipTimestamp < 800))
        {
            return;
        }

        _isShowingTip = true;
        try
        {
            _lastTipTimestamp = Environment.TickCount64;
            MessageBox.Show(this, message, title, MessageBoxButton.OK, MessageBoxImage.Warning);
        }
        finally
        {
            _isShowingTip = false;
            _lastTipTimestamp = Environment.TickCount64;
        }
    }

    private void OnJointSliderPreviewMouseDown(object sender, MouseButtonEventArgs e)
    {
        if (e.ChangedButton != MouseButton.Left) return;

        if (sender is FrameworkElement fe && fe.DataContext is JointState joint)
        {
            if (!IsJointControlAllowed(joint, out string errorTitle, out string errorMsg))
            {
                e.Handled = true;
                (sender as IInputElement)?.ReleaseMouseCapture();
                ShowWarningMessageBox(errorTitle, errorMsg);
            }
        }
    }

    private void OnJointSliderPreviewMouseWheel(object sender, MouseWheelEventArgs e)
    {
        if (sender is FrameworkElement fe && fe.DataContext is JointState joint)
        {
            if (!IsJointControlAllowed(joint, out string errorTitle, out string errorMsg))
            {
                e.Handled = true;
                ShowWarningMessageBox(errorTitle, errorMsg);
            }
        }
    }

    private void OnJointSliderPreviewKeyDown(object sender, KeyEventArgs e)
    {
        if (e.Key is Key.Left or Key.Right or Key.Up or Key.Down or Key.PageDown or Key.PageUp or Key.Home or Key.End)
        {
            if (sender is FrameworkElement fe && fe.DataContext is JointState joint)
            {
                if (!IsJointControlAllowed(joint, out string errorTitle, out string errorMsg))
                {
                    e.Handled = true;
                    ShowWarningMessageBox(errorTitle, errorMsg);
                }
            }
        }
    }

    private void OnJointSliderPreviewTouchDown(object sender, TouchEventArgs e)
    {
        if (sender is FrameworkElement fe && fe.DataContext is JointState joint)
        {
            if (!IsJointControlAllowed(joint, out string errorTitle, out string errorMsg))
            {
                e.Handled = true;
                ShowWarningMessageBox(errorTitle, errorMsg);
            }
        }
    }

    private void OnResetSingleJointClick(object sender, RoutedEventArgs e)
    {
        if (sender is Button btn && btn.Tag is JointState joint)
        {
            if (!IsJointControlAllowed(joint, out string errorTitle, out string errorMsg))
            {
                ShowWarningMessageBox(errorTitle, errorMsg);
                return;
            }
            joint.TargetAngleDeg = 0;
        }
    }

    private void OnCalibSingleJointClick(object sender, RoutedEventArgs e)
    {
        if (sender is Button btn && btn.Tag is int index && ViewModel != null)
        {
            ViewModel.ZeroCalibJointCommand.Execute(index);
        }
    }

    protected override void OnClosed(EventArgs e)
    {
        _chartTimer.Stop();
        try { _miniWindow?.RealClose(); } catch { }
        base.OnClosed(e);
        ViewModel?.Dispose();
    }
}