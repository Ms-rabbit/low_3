using System;

using System.Windows;

using System.Windows.Controls;

using System.Windows.Input;

using System.Windows.Threading;

using HandHostApp.Models;

using HandHostApp.Protocols;

using HandHostApp.ViewModels;
using HandHostApp.Utils;

using ScottPlot;

using ScottPlot.Plottables;

using ScottPlot.WPF;



namespace HandHostApp;



public partial class MainWindow : Window

{

    private MainViewModel? ViewModel => DataContext as MainViewModel;

    private readonly DispatcherTimer _chartTimer = new();
    private readonly GlobalKeyTriggerService _keyTriggerService = new();
    private bool _isSyncingHotkeyUi = false;



    // ScottPlot 5 DataLoggers - 实际物理工程值示波器
    private bool _prevIsRawMode = false;
    private readonly DataLogger[] _strainLoggers = new DataLogger[6]; // S1(0..2), S2(3..5) 实际物理接触力 (N)
    private ScottPlot.Plottables.HorizontalLine? _strainBaselineLine;
    private ScottPlot.Plottables.HorizontalLine? _overStrainBaselineLine;

    private readonly DataLogger[] _tempLoggers = new DataLogger[5];   // T1..T5 驱动温度 (℃)
    private readonly DataLogger[] _targetAngleLoggers = new DataLogger[5]; // J1..J5 目标角度 (虚线)
    private readonly DataLogger[] _actualAngleLoggers = new DataLogger[5]; // J1..J5 实际角度 (实线)
    private readonly DataLogger[] _magEncoderLoggers = new DataLogger[5];  // J1..J5 芯片磁编码绝对角度 (KTH7823 霍尔磁编码芯片，非电机)
    private readonly DataLogger[] _currentLoggers = new DataLogger[5];     // J1..J5 电机相电流 (mA)
    private ScottPlot.Plottables.HorizontalLine? _currentZeroLine;

    // 实际物理数据 - 四图并列总览模式 DataLoggers
    private readonly DataLogger[] _overStrainLoggers = new DataLogger[6];
    private readonly DataLogger[] _overTempLoggers = new DataLogger[5];
    private readonly DataLogger[] _overTargetLoggers = new DataLogger[5];
    private readonly DataLogger[] _overActualLoggers = new DataLogger[5];
    private readonly DataLogger[] _overMagLoggers = new DataLogger[5];

    // 科研原始数据 - 独立 DataLoggers (彻底与实际数据解耦，杜绝同图混杂乱跳)
    private readonly DataLogger[] _rawStrainLoggers = new DataLogger[6]; // S1(0..2), S2(3..5) 去皮滤波原始计数 (cts)
    private readonly DataLogger[] _rawTempLoggers = new DataLogger[5];   // T1..T5 原始采样
    private readonly DataLogger[] _rawMotorPosLoggers = new DataLogger[3]; // M1..M3 TMC6460 32位电机内部位置脉冲
    private readonly DataLogger[] _rawMagEncoderLoggers = new DataLogger[5]; // J1..J5 KTH7823 芯片裸计数值 (0~65535)
    private readonly DataLogger[] _rawCurrentLoggers = new DataLogger[3];  // J1..J3 TMC6460 底层原始力矩电流 Iq
    private ScottPlot.Plottables.HorizontalLine? _rawCurrentZeroLine;
    private ScottPlot.Plottables.HorizontalLine? _rawStrainBaselineLine;
    private ScottPlot.Plottables.HorizontalLine? _overRawStrainBaselineLine;

    // 科研原始数据 - 四图并列总览模式 DataLoggers
    private readonly DataLogger[] _overRawStrainLoggers = new DataLogger[6];
    private readonly DataLogger[] _overRawTempLoggers = new DataLogger[5];
    private readonly DataLogger[] _overRawMotorLoggers = new DataLogger[3];
    private readonly DataLogger[] _overRawMagLoggers = new DataLogger[5];

    // 芯片磁编码过零平滑连续解包跟踪状态 (避免 0 与 65535 边界处跳变断层)
    private readonly double[] _magRawUnwrapped = new double[5];
    private readonly ushort[] _prevMagRaw = new ushort[5];
    private readonly bool[] _magRawInited = new bool[5];

    // 控制页面内嵌迷你波形图 DataLoggers
    private readonly DataLogger[] _miniTargetLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniActualLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniStrainLoggers = new DataLogger[6];
    private readonly DataLogger[] _miniTempLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniMagLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniCurrentLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniRawMotorPosLoggers = new DataLogger[3];
    private readonly DataLogger[] _miniRawStrainLoggers = new DataLogger[6];
    private readonly DataLogger[] _miniRawTempLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniRawMagLoggers = new DataLogger[5];
    private readonly DataLogger[] _miniRawCurrentLoggers = new DataLogger[3];
    private ScottPlot.Plottables.HorizontalLine? _miniZeroBaselineLine;
    private int _miniSensorTypeIndex = 0;
    private int _miniJointFilterIndex = 0;
    private bool _miniPlotInitialized = false;



    // 缩放轴向模式定义

    public enum ZoomAxisMode

    {

        Horizontal, // 仅横向缩放 (时间轴)

        Vertical,   // 仅纵向缩放 (数值轴)

        Both        // 双向自由缩放 (XY)

    }



    private ZoomAxisMode _currentZoomMode = ZoomAxisMode.Both;

    private double _timeWindowSec = 20.0; // 默认观察时间视窗跨度 20 秒



    // 独立悬浮画中画示波器窗口

    private MiniWaveformWindow? _miniWindow;
    private Hand3DViewerWindow? _hand3DWindow;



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

        if (DataContext is MainViewModel initVm)
        {
            initVm.PropertyChanged += OnViewModelPropertyChanged;
        }

        DataContextChanged += (s, e) =>
        {
            if (e.OldValue is MainViewModel oldVm)
            {
                oldVm.PropertyChanged -= OnViewModelPropertyChanged;
            }
            if (e.NewValue is MainViewModel newVm)
            {
                newVm.PropertyChanged += OnViewModelPropertyChanged;
            }
        };

        _chartTimer.Start();

        _keyTriggerService.SinglePressed += () => ViewModel?.HandleInteractiveSinglePress();
        _keyTriggerService.DoublePressed += () => ViewModel?.HandleInteractiveDoublePress();
        SourceInitialized += OnMainWindowSourceInitialized;

    }

    private void OnViewModelPropertyChanged(object? sender, System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (args.PropertyName is nameof(MainViewModel.IsKeyInteractiveEnabled) or nameof(MainViewModel.SelectedInteractiveKey))
        {
            if (!_isSyncingHotkeyUi)
            {
                Dispatcher.InvokeAsync(ApplyHotkeySettingsFromViewModel);
            }
            return;
        }
        OnViewModelDataModePropertyChanged(args);
    }

    private void OnMainWindowSourceInitialized(object? sender, EventArgs e)
    {
        _keyTriggerService.AttachWindow(this);
        var cfg = GlobalKeyTriggerService.LoadConfig();
        _keyTriggerService.DoublePressWindowMs = cfg.DoublePressWindowMs;

        if (ViewModel != null)
        {
            _isSyncingHotkeyUi = true;
            try
            {
                ViewModel.SelectedInteractiveKey = cfg.TriggerKey;
                ViewModel.IsKeyInteractiveEnabled = cfg.IsEnabled;
            }
            finally
            {
                _isSyncingHotkeyUi = false;
            }
            ApplyHotkeySettingsFromViewModel();
        }
    }

    private void ApplyHotkeySettingsFromViewModel()
    {
        var vm = ViewModel;
        if (vm == null) return;

        bool ok = _keyTriggerService.ApplyRegistration(vm.IsKeyInteractiveEnabled, vm.SelectedInteractiveKey);
        if (!ok && vm.IsKeyInteractiveEnabled)
        {
            _isSyncingHotkeyUi = true;
            try
            {
                vm.IsKeyInteractiveEnabled = false;
            }
            finally
            {
                _isSyncingHotkeyUi = false;
            }
            vm.InteractiveStatusText = "热键被占用，请换键";
            vm.LogStatusText = _keyTriggerService.LastError;
        }
        else
        {
            vm.InteractiveStatusText = vm.IsKeyInteractiveEnabled
                ? $"已启用[{vm.SelectedInteractiveKey}] 1次逐指/2次全指"
                : "待机 (未开启全局监听)";
        }

        GlobalKeyTriggerService.SaveConfig(new HotkeyConfig
        {
            IsEnabled = vm.IsKeyInteractiveEnabled,
            TriggerKey = vm.SelectedInteractiveKey,
            DoublePressWindowMs = _keyTriggerService.DoublePressWindowMs
        });
    }

    private void OnViewModelDataModePropertyChanged(System.ComponentModel.PropertyChangedEventArgs args)
    {
        if (args.PropertyName is nameof(MainViewModel.IsViewRawData) or nameof(MainViewModel.IsViewActualData))
        {
            Dispatcher.InvokeAsync(() =>
            {
                if (ViewModel != null)
                {
                    HandVisual.IsRawMode = ViewModel.IsViewRawData;
                    if (HandVisualGrasp != null) HandVisualGrasp.IsRawMode = ViewModel.IsViewRawData;
                }
                SwitchWaveformSubTab();
            });
        }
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

        var strainColors = new[]

        {

            Color.FromHex("#059669"), Color.FromHex("#2563EB"), Color.FromHex("#D97706"), // S1: J1, J2, J3

            Color.FromHex("#DC2626"), Color.FromHex("#0284C7"), Color.FromHex("#7C3AED")  // S2: J1, J2, J3

        };



        var tempColors = new[]

        {

            Color.FromHex("#DC2626"), Color.FromHex("#EA580C"), Color.FromHex("#D97706"),

            Color.FromHex("#059669"), Color.FromHex("#2563EB")

        };



        // 1. 初始化单图应变片示波器 (PlotStrain) - 6 通道

        SetupPlotLightStyle(PlotStrain, "3 指指尖实际物理接触力实时监控波形 (物理工程值)", "接触力 (N)");

        for (int i = 0; i < 6; i++)

        {

            var logger = PlotStrain.Plot.Add.DataLogger();

            logger.Color = strainColors[i];

            logger.LegendText = (i < 3) ? $"F{i+1}-S1主向" : $"F{i-2}-S2侧向";

            logger.ManageAxisLimits = false;

            _strainLoggers[i] = logger;

        }

        PlotStrain.Plot.Axes.SetLimitsX(0, 20);

        PlotStrain.Plot.Axes.SetLimitsY(-0.5, 10.0);

        _strainBaselineLine = PlotStrain.Plot.Add.HorizontalLine(0.0);
        _strainBaselineLine.Color = Color.FromHex("#94A3B8");
        _strainBaselineLine.LinePattern = LinePattern.Dashed;
        _strainBaselineLine.LineWidth = 1.2f;
        _strainBaselineLine.LegendText = "0 N 接触基准";



        // 2. 初始化单图电机驱动温度曲线 (PlotTemp) - 5 轴

        SetupPlotLightStyle(PlotTemp, "5 轴电机驱动温度实时监控 (0.1℃ 精度)", "温度 (℃)");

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



        // 3. 初始化单图角度跟踪曲线 (PlotAngles) - 目标(虚线) + 实际(实线)

        SetupPlotLightStyle(PlotAngles, "5 轴关节角度实时跟踪与误差对比 (目标虚线 / 实际实线)", "角度 (°)");

        for (int i = 0; i < 5; i++)

        {

            var targetLogger = PlotAngles.Plot.Add.DataLogger();

            targetLogger.Color = tempColors[i];

            targetLogger.LinePattern = LinePattern.Dashed;

            targetLogger.LineWidth = 1.8f;

            targetLogger.LegendText = $"J{i+1} 目标";

            targetLogger.ManageAxisLimits = false;

            _targetAngleLoggers[i] = targetLogger;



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



        // 4. 【新增】：初始化单图 5 轴关节芯片磁编码器示波器 (PlotMagEncoder) - 芯片磁编码，非电机端

        SetupPlotLightStyle(PlotMagEncoder, "5 轴关节芯片磁编码器实时监控 (KTH7823 霍尔磁编码芯片 / 非电机端)", "芯片磁编码角度 (°)");

        for (int i = 0; i < 5; i++)

        {

            var logger = PlotMagEncoder.Plot.Add.DataLogger();

            logger.Color = tempColors[i];

            logger.LinePattern = LinePattern.Solid;

            logger.LineWidth = 2.0f;

            logger.LegendText = (i < 3) ? $"M-J{i+1} (Bend {i+1} 芯片磁编)" : $"M-J{i+1} (Wave {i-2} 芯片磁编)";

            logger.ManageAxisLimits = false;

            _magEncoderLoggers[i] = logger;

        }

        PlotMagEncoder.Plot.Axes.SetLimitsX(0, 20);

        PlotMagEncoder.Plot.Axes.SetLimitsY(-50, 95);



        // 5. 初始化四图并列总览模式各个图表 (Overview Plots)

        SetupPlotLightStyle(PlotOverStrain, "惠斯通应变受力 (6通道)", "ADC");

        for (int i = 0; i < 6; i++)

        {

            var logger = PlotOverStrain.Plot.Add.DataLogger();

            logger.Color = strainColors[i];

            logger.LegendText = (i < 3) ? $"F{i+1}-S1" : $"F{i-2}-S2";

            logger.ManageAxisLimits = false;

            _overStrainLoggers[i] = logger;

        }

        PlotOverStrain.Plot.Axes.SetLimitsX(0, 20);

        PlotOverStrain.Plot.Axes.SetLimitsY(-0.5, 10.0);

        _overStrainBaselineLine = PlotOverStrain.Plot.Add.HorizontalLine(0.0);
        _overStrainBaselineLine.Color = Color.FromHex("#94A3B8");
        _overStrainBaselineLine.LinePattern = LinePattern.Dashed;
        _overStrainBaselineLine.LineWidth = 1.0f;



        SetupPlotLightStyle(PlotOverTemp, "驱动温度 (5轴)", "℃");

        for (int i = 0; i < 5; i++)

        {

            var logger = PlotOverTemp.Plot.Add.DataLogger();

            logger.Color = tempColors[i];

            logger.LegendText = $"T-J{i+1}";

            logger.ManageAxisLimits = false;

            _overTempLoggers[i] = logger;

        }

        PlotOverTemp.Plot.Axes.SetLimitsX(0, 20);

        PlotOverTemp.Plot.Axes.SetLimitsY(15, 65);



        SetupPlotLightStyle(PlotOverAngles, "关节角度跟踪 (目标/实际)", "角度(°)");

        for (int i = 0; i < 5; i++)

        {

            var targetLogger = PlotOverAngles.Plot.Add.DataLogger();

            targetLogger.Color = tempColors[i];

            targetLogger.LinePattern = LinePattern.Dashed;

            targetLogger.LineWidth = 1.4f;

            targetLogger.LegendText = $"J{i+1}目";

            targetLogger.ManageAxisLimits = false;

            _overTargetLoggers[i] = targetLogger;



            var actualLogger = PlotOverAngles.Plot.Add.DataLogger();

            actualLogger.Color = tempColors[i];

            actualLogger.LinePattern = LinePattern.Solid;

            actualLogger.LineWidth = 1.6f;

            actualLogger.LegendText = $"J{i+1}实";

            actualLogger.ManageAxisLimits = false;

            _overActualLoggers[i] = actualLogger;

        }

        PlotOverAngles.Plot.Axes.SetLimitsX(0, 20);

        PlotOverAngles.Plot.Axes.SetLimitsY(-50, 95);



        SetupPlotLightStyle(PlotOverMagEnc, "芯片磁编码监控 (KTH7823)", "角度(°)");

        for (int i = 0; i < 5; i++)

        {

            var logger = PlotOverMagEnc.Plot.Add.DataLogger();

            logger.Color = tempColors[i];

            logger.LinePattern = LinePattern.Solid;

            logger.LineWidth = 1.8f;

            logger.LegendText = $"M-J{i+1}";

            logger.ManageAxisLimits = false;

            _overMagLoggers[i] = logger;

        }

        PlotOverMagEnc.Plot.Axes.SetLimitsX(0, 20);

        PlotOverMagEnc.Plot.Axes.SetLimitsY(-50, 95);



        // 6. 初始化控制页内嵌迷你角度跟踪曲线 (PlotMiniAngle)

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
        InitMiniExtraSensorLoggers(strainColors, tempColors);

        // 7. 初始化科研原始数据 - 应变片去皮滤波计数值曲线 (PlotRawStrain) - 6 通道
        SetupPlotLightStyle(PlotRawStrain, "3 指指尖应变片去皮滤波原始计数波形 (下位机直发/零基准线)", "原始计数 (Counts)");
        for (int i = 0; i < 6; i++)
        {
            var logger = PlotRawStrain.Plot.Add.DataLogger();
            logger.Color = strainColors[i];
            logger.LegendText = (i < 3) ? $"F{i+1}-S1去皮计数" : $"F{i-2}-S2侧向计数";
            logger.ManageAxisLimits = false;
            _rawStrainLoggers[i] = logger;
        }
        PlotRawStrain.Plot.Axes.SetLimitsX(0, 20);
        PlotRawStrain.Plot.Axes.SetLimitsY(1500, 2600);
        _rawStrainBaselineLine = PlotRawStrain.Plot.Add.HorizontalLine(2048.0);
        _rawStrainBaselineLine.Color = Color.FromHex("#94A3B8");
        _rawStrainBaselineLine.LinePattern = LinePattern.Dashed;
        _rawStrainBaselineLine.LineWidth = 1.2f;
        _rawStrainBaselineLine.LegendText = "2048 cts 硬件电桥中点基准";

        // 8. 初始化科研原始数据 - 驱动温度与ADC曲线 (PlotRawTemp) - 5 轴
        SetupPlotLightStyle(PlotRawTemp, "5 轴电机驱动温度底层原始读数", "温度 (℃) / ADC");
        for (int i = 0; i < 5; i++)
        {
            var logger = PlotRawTemp.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LegendText = (i < 3) ? $"T-J{i+1} 弯曲驱动" : $"T-J{i+1} 侧摆裸ADC";
            logger.ManageAxisLimits = false;
            _rawTempLoggers[i] = logger;
        }
        PlotRawTemp.Plot.Axes.SetLimitsX(0, 20);
        PlotRawTemp.Plot.Axes.SetLimitsY(15, 65);

        // 9. 初始化科研原始数据 - TMC6460 电机内部脉冲监控 (PlotRawMotorPos) - 3 轴
        SetupPlotLightStyle(PlotRawMotorPos, "TMC6460 电机内部 32 位实时脉冲 (real_pos: 1858149 pls/rev)", "电机脉冲数 (Counts)");
        for (int i = 0; i < 3; i++)
        {
            var logger = PlotRawMotorPos.Plot.Add.DataLogger();
            logger.Color = strainColors[i];
            logger.LegendText = $"M{i+1} 内部脉冲";
            logger.ManageAxisLimits = false;
            _rawMotorPosLoggers[i] = logger;
        }
        PlotRawMotorPos.Plot.Axes.SetLimitsX(0, 20);
        PlotRawMotorPos.Plot.Axes.SetLimitsY(-100000, 100000);

        // 10. 初始化科研原始数据 - 芯片磁编码原始计数值 (PlotRawMagEncoder) - 5 轴
        SetupPlotLightStyle(PlotRawMagEncoder, "5 轴关节芯片磁编码原始采样计数值 (KTH7823 / 0~65535 Counts)", "原始计数值 (Counts)");
        for (int i = 0; i < 5; i++)
        {
            var logger = PlotRawMagEncoder.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LegendText = (i < 3) ? $"M-J{i+1} 芯片计数值" : $"M-J{i+1} 侧摆芯片计数值";
            logger.ManageAxisLimits = false;
            _rawMagEncoderLoggers[i] = logger;
        }
        PlotRawMagEncoder.Plot.Axes.SetLimitsX(0, 20);
        PlotRawMagEncoder.Plot.Axes.SetLimitsY(-10000, 65535);

        // 11. 初始化科研原始数据四图总览各个图表
        SetupPlotLightStyle(PlotRawOverStrain, "应变片去皮计数 (6通道)", "Counts");
        for (int i = 0; i < 6; i++)
        {
            var logger = PlotRawOverStrain.Plot.Add.DataLogger();
            logger.Color = strainColors[i];
            logger.LegendText = (i < 3) ? $"F{i+1}-S1" : $"F{i-2}-S2";
            logger.ManageAxisLimits = false;
            _overRawStrainLoggers[i] = logger;
        }
        PlotRawOverStrain.Plot.Axes.SetLimitsX(0, 20);
        PlotRawOverStrain.Plot.Axes.SetLimitsY(1500, 2600);
        _overRawStrainBaselineLine = PlotRawOverStrain.Plot.Add.HorizontalLine(2048.0);
        _overRawStrainBaselineLine.Color = Color.FromHex("#94A3B8");
        _overRawStrainBaselineLine.LinePattern = LinePattern.Dashed;
        _overRawStrainBaselineLine.LineWidth = 1.0f;

        SetupPlotLightStyle(PlotRawOverTemp, "驱动温度/ADC (5轴)", "℃/Counts");
        for (int i = 0; i < 5; i++)
        {
            var logger = PlotRawOverTemp.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LegendText = $"T-J{i+1}";
            logger.ManageAxisLimits = false;
            _overRawTempLoggers[i] = logger;
        }
        PlotRawOverTemp.Plot.Axes.SetLimitsX(0, 20);
        PlotRawOverTemp.Plot.Axes.SetLimitsY(15, 65);

        SetupPlotLightStyle(PlotRawOverMotor, "TMC6460电机内部脉冲", "Counts");
        for (int i = 0; i < 3; i++)
        {
            var logger = PlotRawOverMotor.Plot.Add.DataLogger();
            logger.Color = strainColors[i];
            logger.LegendText = $"M{i+1}";
            logger.ManageAxisLimits = false;
            _overRawMotorLoggers[i] = logger;
        }
        PlotRawOverMotor.Plot.Axes.SetLimitsX(0, 20);
        PlotRawOverMotor.Plot.Axes.SetLimitsY(-100000, 100000);

        SetupPlotLightStyle(PlotRawOverMag, "KTH7823芯片原始计数", "Counts");
        for (int i = 0; i < 5; i++)
        {
            var logger = PlotRawOverMag.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LegendText = $"M-J{i+1}";
            logger.ManageAxisLimits = false;
            _overRawMagLoggers[i] = logger;
        }
        PlotRawOverMag.Plot.Axes.SetLimitsX(0, 20);
        PlotRawOverMag.Plot.Axes.SetLimitsY(-10000, 65535);

        // 12. 初始化单图 5 轴电机相电流示波器 (PlotCurrent)
        SetupPlotLightStyle(PlotCurrent, "5 轴电机相电流实时监控 (J1~J3 实测 mA RMS / J4~J5 估算)", "相电流 (mA)");
        for (int i = 0; i < 5; i++)
        {
            var logger = PlotCurrent.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LinePattern = LinePattern.Solid;
            logger.LineWidth = 2.0f;
            logger.LegendText = (i < 3) ? $"I-J{i+1} (Bend {i+1})" : $"I-J{i+1} (Wave {i-2} 估算)";
            logger.ManageAxisLimits = false;
            _currentLoggers[i] = logger;
        }
        PlotCurrent.Plot.Axes.SetLimitsX(0, 20);
        PlotCurrent.Plot.Axes.SetLimitsY(-1200, 1200);
        _currentZeroLine = PlotCurrent.Plot.Add.HorizontalLine(0.0);
        _currentZeroLine.Color = Color.FromHex("#94A3B8");
        _currentZeroLine.LinePattern = LinePattern.Dashed;
        _currentZeroLine.LineWidth = 1.2f;
        _currentZeroLine.LegendText = "0 mA 基准";

        // 13. 初始化科研原始数据 - 3 轴弯曲电机底层力矩电流 Iq 示波器 (PlotRawCurrent)
        SetupPlotLightStyle(PlotRawCurrent, "3 轴弯曲电机 TMC6460 底层原始力矩电流 Iq (MotorTqeRaw)", "原始力矩码 (Counts)");
        for (int i = 0; i < 3; i++)
        {
            var logger = PlotRawCurrent.Plot.Add.DataLogger();
            logger.Color = tempColors[i];
            logger.LinePattern = LinePattern.Solid;
            logger.LineWidth = 2.0f;
            logger.LegendText = $"Iq-J{i+1} (Bend {i+1})";
            logger.ManageAxisLimits = false;
            _rawCurrentLoggers[i] = logger;
        }
        PlotRawCurrent.Plot.Axes.SetLimitsX(0, 20);
        PlotRawCurrent.Plot.Axes.SetLimitsY(-35000, 35000);
        _rawCurrentZeroLine = PlotRawCurrent.Plot.Add.HorizontalLine(0.0);
        _rawCurrentZeroLine.Color = Color.FromHex("#94A3B8");
        _rawCurrentZeroLine.LinePattern = LinePattern.Dashed;
        _rawCurrentZeroLine.LineWidth = 1.2f;
        _rawCurrentZeroLine.LegendText = "0 基准";



        // 应用初始缩放模式规则

        UpdateZoomRulesForActivePlot();



        PlotStrain.Refresh();

        PlotTemp.Refresh();

        PlotAngles.Refresh();

        PlotMagEncoder.Refresh();
        PlotCurrent.Refresh();
        PlotRawCurrent.Refresh();

    }



    private void OnChartTimerTick(object? sender, EventArgs e)
    {
        var vm = ViewModel;
        if (vm == null) return;

        // 断连或待机状态下保证笛卡尔正向运动学读数同步
        if (!vm.IsConnected)
        {
            vm.UpdateCartesianActualPositions();
        }

        var fb = vm.LatestFeedback;
        var rawFb = vm.LatestRawDebug;

        if (fb != null)
        {
            // 构造 5 轴全行程 CAD/电机姿态数组 (支持第一阶段基节 + 第二阶段电机磁编码脉冲增量/运动学自然卷曲)
            double[] cadAngles = new double[5];
            for (int i = 0; i < 5; i++)
            {
                if (i < 3)
                {
                    double baseDeg = (fb.AnglesDeg != null && fb.AnglesDeg.Length > i) ? fb.AnglesDeg[i] : 0.0;
                    double midDeg = (fb.MidAnglesDeg != null && fb.MidAnglesDeg.Length > i) ? fb.MidAnglesDeg[i] : 0.0;
                    double interpolated = (i < vm.Joints.Count) ? vm.Joints[i].InterpolatedAngleDeg : baseDeg;

                    if (midDeg > 0.5)
                    {
                        // 下位机 TMC6460 内部电机脉冲已解算出第二阶段展开角度 (0°~60° midDeg 对应电机行程 -40° ~ -110°)
                        cadAngles[i] = FingerKinematics.GetEffectiveBendDeg(baseDeg, midDeg, interpolated, vm.IsCartesianMode,
                            i < vm.Joints.Count ? vm.Joints[i].MinAngle : -100.0,
                            i < vm.Joints.Count ? vm.Joints[i].MaxAngle : 30.0);
                    }
                    else if ((baseDeg <= -35.0 || vm.IsCartesianMode) && interpolated < -40.0)
                    {
                        // 实物基节已靠死在底座平台，上位机指令深入推进到第二阶段欠驱动卷曲
                        cadAngles[i] = interpolated;
                    }
                    else
                    {
                        // 第一阶段: 真实基节磁编码器角度
                        cadAngles[i] = baseDeg;
                    }
                }
                else
                {
                    cadAngles[i] = (fb.AnglesDeg != null && fb.AnglesDeg.Length > i) ? fb.AnglesDeg[i] : 0.0;
                }
            }

            // 更新手势 3D CAD 实体模型与触觉光晕 (FR-FC-007: 微力接触指示)
            HandVisual.UpdatePosture(cadAngles, fb.Strain1, fb.Strain2, fb.IsContacted, fb.ForcesN, vm.StrainBaselineAdc);
            HandVisualGrasp?.UpdatePosture(cadAngles, fb.Strain1, fb.Strain2, fb.IsContacted, fb.ForcesN, vm.StrainBaselineAdc);
            HandVisualCartesian?.UpdatePosture(cadAngles, fb.Strain1, fb.Strain2, fb.IsContacted, fb.ForcesN, vm.StrainBaselineAdc);
            if (_hand3DWindow != null && _hand3DWindow.IsVisible)
            {
                _hand3DWindow.HandControl.UpdatePosture(cadAngles, fb.Strain1, fb.Strain2, fb.IsContacted, fb.ForcesN, vm.StrainBaselineAdc);
                _hand3DWindow.HandControl.IsRawMode = vm.IsViewRawData;
            }
            HandVisual.IsRawMode = vm.IsViewRawData;
            if (HandVisualGrasp != null) HandVisualGrasp.IsRawMode = vm.IsViewRawData;
            if (HandVisualCartesian != null) HandVisualCartesian.IsRawMode = vm.IsViewRawData;
        }
        else if (vm.Joints.Count >= 5)
        {
            // 未连机离线仿真模式下，同步将 3D URDF 模型刷新到当前 Joints 角度
            double[] simAngles = new double[5];
            for (int i = 0; i < 5; i++)
            {
                simAngles[i] = i < 3
                    ? FingerKinematics.GetEffectiveBendDeg(vm.Joints[i].CurrentAngleDeg, 0.0, vm.Joints[i].InterpolatedAngleDeg, vm.IsCartesianMode, vm.Joints[i].MinAngle, vm.Joints[i].MaxAngle)
                    : vm.Joints[i].CurrentAngleDeg;
            }
            HandVisualCartesian?.UpdatePosture(simAngles, null, null);
            if (_hand3DWindow != null && _hand3DWindow.IsVisible)
            {
                _hand3DWindow.HandControl.UpdatePosture(simAngles, null, null);
            }
        }

        // 实时同步笛卡尔 3D 视窗叠加层：目标红球 / 解算黄球 / 实际青球 / 可达曲面 / 运动学坐标系
        SyncCartesian3DControl(HandVisualCartesian, vm);
        if (_hand3DWindow != null && _hand3DWindow.IsVisible)
        {
            SyncCartesian3DControl(_hand3DWindow.HandControl, vm);
        }


        // 动态跟随更新图表上的传感器基准线 (随着去皮基准改变而实时改变)
        double targetBaseline = vm.AverageStrainBaseline;
        if (_rawStrainBaselineLine != null && Math.Abs(_rawStrainBaselineLine.Y - targetBaseline) > 0.5)
        {
            _rawStrainBaselineLine.Y = targetBaseline;
            _rawStrainBaselineLine.LegendText = $"{(int)targetBaseline} cts 传感器去皮基准线";
            if (_overRawStrainBaselineLine != null)
            {
                _overRawStrainBaselineLine.Y = targetBaseline;
            }
            PlotRawStrain.Plot.Axes.SetLimitsY(targetBaseline - 550, targetBaseline + 550);
            PlotRawOverStrain.Plot.Axes.SetLimitsY(targetBaseline - 550, targetBaseline + 550);
            PlotRawStrain.Refresh();
            PlotRawOverStrain.Refresh();
        }

        if (vm.IsViewRawData != _prevIsRawMode)
        {
            _prevIsRawMode = vm.IsViewRawData;
            SwitchWaveformSubTab();
        }

        // 无论停留在哪个选项卡，只要未暂停，均持续在后台采样记录！(彻底与科研原始数据解耦，杜绝同图混杂乱跳)
        if (!vm.IsWaveformPaused)
        {
            _sampleTimeSec += 0.05;

            // 1. 实际物理数据后台持续采样 (指尖物理接触力、驱动温度、角度跟踪与误差、芯片磁编码角度)
            if (fb != null)
            {
                // 应变片/接触力 (6 通道: 0~2为指中S1接触力, 3~5为指尖S2接触力，直接读取三层滤波后的纯净物理力)
                for (int i = 0; i < 3; i++)
                {
                    double f1 = vm.FilteredForceS1[i]; // 指中 S1 三层滤波后物理接触力 (N)
                    double f2 = vm.FilteredForceS2[i]; // 指尖 S2 三层滤波后物理接触力 (N)
                    SafeAddPoint(_strainLoggers[i], _sampleTimeSec, f1, 1000);
                    SafeAddPoint(_strainLoggers[i + 3], _sampleTimeSec, f2, 1000);
                    SafeAddPoint(_overStrainLoggers[i], _sampleTimeSec, f1, 1000);
                    SafeAddPoint(_overStrainLoggers[i + 3], _sampleTimeSec, f2, 1000);
                    SafeAddPoint(_miniStrainLoggers[i], _sampleTimeSec, f1, 1000);
                    SafeAddPoint(_miniStrainLoggers[i + 3], _sampleTimeSec, f2, 1000);
                }

                // 驱动温度 (5 轴)
                for (int i = 0; i < 5; i++)
                {
                    SafeAddPoint(_tempLoggers[i], _sampleTimeSec, fb.TemperaturesDegC[i], 1000);
                    SafeAddPoint(_overTempLoggers[i], _sampleTimeSec, fb.TemperaturesDegC[i], 1000);
                    SafeAddPoint(_miniTempLoggers[i], _sampleTimeSec, fb.TemperaturesDegC[i], 1000);
                }

                // 角度跟踪与误差对比 (5 轴)
                double maxAngleErr = 0;
                for (int i = 0; i < 5; i++)
                {
                    double targetAngle = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0;
                    double actualAngle = fb.AnglesDeg[i];
                    SafeAddPoint(_targetAngleLoggers[i], _sampleTimeSec, targetAngle, 1000);
                    SafeAddPoint(_actualAngleLoggers[i], _sampleTimeSec, actualAngle, 1000);
                    SafeAddPoint(_overTargetLoggers[i], _sampleTimeSec, targetAngle, 1000);
                    SafeAddPoint(_overActualLoggers[i], _sampleTimeSec, actualAngle, 1000);

                    SafeAddPoint(_miniTargetLoggers[i], _sampleTimeSec, targetAngle, 1000);
                    SafeAddPoint(_miniActualLoggers[i], _sampleTimeSec, actualAngle, 1000);

                    double err = Math.Abs(targetAngle - actualAngle);
                    if (err > maxAngleErr) maxAngleErr = err;
                }

                // 芯片磁编码绝对角度 (5 轴)
                for (int i = 0; i < 5; i++)
                {
                    double magDeg = (i < vm.Joints.Count) ? vm.Joints[i].MagEncoderAngleDeg : fb.MagEncodersDeg[i];
                    SafeAddPoint(_magEncoderLoggers[i], _sampleTimeSec, magDeg, 1000);
                    SafeAddPoint(_overMagLoggers[i], _sampleTimeSec, magDeg, 1000);
                    double curMa = (fb.CurrentsMa != null && i < fb.CurrentsMa.Length) ? fb.CurrentsMa[i] : 0.0;
                    SafeAddPoint(_currentLoggers[i], _sampleTimeSec, curMa, 1000);
                    SafeAddPoint(_miniMagLoggers[i], _sampleTimeSec, magDeg, 1000);
                    SafeAddPoint(_miniCurrentLoggers[i], _sampleTimeSec, curMa, 1000);
                }

                // 记录至 RecordingManager 实际物理数据缓冲
                double[] targetAngles = new double[5];
                for (int i = 0; i < 5; i++) targetAngles[i] = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0.0;
                vm.RecordingManager.AddActualSample(
                    _sampleTimeSec,
                    fb.Strain1,
                    fb.Strain2,
                    fb.MagEncodersDeg,
                    fb.TemperaturesDegC,
                    fb.BoardTempDegC,
                    targetAngles,
                    fb.AnglesDeg,
                    fb.CurrentsMa);
            }

            // 2. 科研原始数据后台持续采样 (去皮滤波原始计数、电机脉冲、KTH7823裸计数值)
            if (rawFb != null)
            {
                // 应变片去皮滤波原始计数 (6 通道)
                for (int i = 0; i < 3; i++)
                {
                    double s1 = rawFb.RawStrain1[i];
                    double s2 = rawFb.RawStrain2[i];
                    SafeAddPoint(_rawStrainLoggers[i], _sampleTimeSec, s1, 1000);
                    SafeAddPoint(_rawStrainLoggers[i + 3], _sampleTimeSec, s2, 1000);
                    SafeAddPoint(_overRawStrainLoggers[i], _sampleTimeSec, s1, 1000);
                    SafeAddPoint(_overRawStrainLoggers[i + 3], _sampleTimeSec, s2, 1000);
                    SafeAddPoint(_miniRawStrainLoggers[i], _sampleTimeSec, s1, 1000);
                    SafeAddPoint(_miniRawStrainLoggers[i + 3], _sampleTimeSec, s2, 1000);
                }

                // 原始温度与 ADC 采样 (全 5 关节底层真实 12 位裸 ADC 码值)
                ushort[] rawTemps = new ushort[5];
                for (int i = 0; i < 5; i++)
                {
                    double tVal;
                    if (rawFb.RawTemps != null && i < rawFb.RawTemps.Length && rawFb.RawTemps[i] > 0)
                    {
                        tVal = rawFb.RawTemps[i];
                        rawTemps[i] = rawFb.RawTemps[i];
                    }
                    else if (i < 3)
                    {
                        tVal = (fb != null && i < fb.TemperaturesDegC.Length) ? fb.TemperaturesDegC[i] : (i < vm.Joints.Count ? vm.Joints[i].TemperatureDegC : 25.0);
                        rawTemps[i] = (ushort)Math.Clamp(Math.Round(tVal * 10), 0, 65535);
                    }
                    else
                    {
                        int waveIdx = i - 3;
                        tVal = (rawFb.WaveRawTemp != null && waveIdx < rawFb.WaveRawTemp.Length) ? rawFb.WaveRawTemp[waveIdx] : 0.0;
                        rawTemps[i] = (rawFb.WaveRawTemp != null && waveIdx < rawFb.WaveRawTemp.Length) ? rawFb.WaveRawTemp[waveIdx] : (ushort)0;
                    }
                    SafeAddPoint(_rawTempLoggers[i], _sampleTimeSec, tVal, 1000);
                    SafeAddPoint(_overRawTempLoggers[i], _sampleTimeSec, tVal, 1000);
                    SafeAddPoint(_miniRawTempLoggers[i], _sampleTimeSec, tVal, 1000);
                }

                // TMC6460 电机内部脉冲 (3 轴)
                for (int i = 0; i < 3; i++)
                {
                    double mPos = (rawFb.MotorPosRaw != null && i < rawFb.MotorPosRaw.Length) ? rawFb.MotorPosRaw[i] : 0;
                    SafeAddPoint(_rawMotorPosLoggers[i], _sampleTimeSec, mPos, 1000);
                    SafeAddPoint(_overRawMotorLoggers[i], _sampleTimeSec, mPos, 1000);
                    double mTqe = (rawFb.MotorTqeRaw != null && i < rawFb.MotorTqeRaw.Length) ? rawFb.MotorTqeRaw[i] : 0;
                    SafeAddPoint(_rawCurrentLoggers[i], _sampleTimeSec, mTqe, 1000);
                    SafeAddPoint(_miniRawMotorPosLoggers[i], _sampleTimeSec, mPos, 1000);
                    SafeAddPoint(_miniRawCurrentLoggers[i], _sampleTimeSec, mTqe, 1000);
                }

                // KTH7823 芯片裸计数 (5 轴, 0~65535)
                for (int i = 0; i < 5; i++)
                {
                    double mVal = (rawFb.RawHall != null && i < rawFb.RawHall.Length) ? UnwrapMagRaw(i, rawFb.RawHall[i]) : 0.0;
                    SafeAddPoint(_rawMagEncoderLoggers[i], _sampleTimeSec, mVal, 1000);
                    SafeAddPoint(_overRawMagLoggers[i], _sampleTimeSec, mVal, 1000);
                    SafeAddPoint(_miniRawMagLoggers[i], _sampleTimeSec, mVal, 1000);
                }

                // 记录至 RecordingManager 科研原始数据缓冲
                double[] targetAngles = new double[5];
                for (int i = 0; i < 5; i++) targetAngles[i] = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0.0;
                double[] actualAngles = fb?.AnglesDeg ?? new double[5];
                vm.RecordingManager.AddRawSample(
                    _sampleTimeSec,
                    rawFb.RawStrain1 ?? Array.Empty<short>(),
                    rawFb.RawStrain2 ?? Array.Empty<short>(),
                    rawFb.RawHall ?? Array.Empty<ushort>(),
                    rawTemps,
                    targetAngles,
                    rawFb.MotorPosRaw ?? Array.Empty<int>(),
                    actualAngles,
                    rawFb.MotorTqeRaw ?? Array.Empty<short>());
            }

            // 3. 传感器区间录制状态刷新
            if (vm.IsRecordingData)
            {
                var dur = vm.RecordingManager.RecordingDuration;
                vm.RecordingDurationText = $"{dur.Minutes:D2}:{dur.Seconds:D2}.{dur.Milliseconds / 100:D1}";
                vm.RecordingFrameCount = vm.RecordingManager.RecordedFrameCount;
                vm.RecordingStatusText = $"🔴 正在录制 [{vm.RecordingDurationText}] ({vm.RecordingFrameCount} 帧)";
            }

            // 4. 若大图示波器页面 (SelectedTabIndex == 2) 处于激活，更新当前子页面视窗与渲染
            if (vm.SelectedTabIndex == 2)
            {
                UpdateActivePlotXLimits();
                RefreshActivePlots();
            }

            // 5. 若控制页面 (SelectedTabIndex == 0) 右栏“实时波形小框”处于展示状态，刷新内嵌迷你图
            if (vm.SelectedTabIndex == 0 && PanelMiniWave.Visibility == Visibility.Visible && PlotMiniAngle.ActualWidth > 10)
            {
                double miniXMax = Math.Max(20.0, _sampleTimeSec);
                double miniXMin = Math.Max(0.0, _sampleTimeSec - 20.0);
                PlotMiniAngle.Plot.Axes.SetLimitsX(miniXMin, miniXMax);
                double miniMaxErr = 0;
                if (fb != null)
                {
                    for (int i = 0; i < 5; i++)
                    {
                        double target = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0;
                        double err = Math.Abs(target - fb.AnglesDeg[i]);
                        if (err > miniMaxErr) miniMaxErr = err;
                    }
                }
                UpdateMiniPlotBottomReadout(vm, fb, rawFb);
                try
                {
                    PlotMiniAngle.Refresh();
                }
                catch { }
            }

            // 6. 若画中画独立悬浮窗处于打开状态，同步更新
            if (_miniWindow != null && _miniWindow.IsVisible && fb != null)
            {
                _miniWindow.UpdateTelemetry(BuildMiniWaveformSnapshot(vm, fb, rawFb));
            }
        }
    }

    /// <summary>
    /// 对磁编码器裸计数值进行过零平滑连续解包跟踪 (解决 0 与 65535 边界处跳变断层)
    /// </summary>
    private double UnwrapMagRaw(int index, ushort currentRaw)
    {
        if (index < 0 || index >= 5) return currentRaw;

        if (!_magRawInited[index])
        {
            _magRawInited[index] = true;
            _prevMagRaw[index] = currentRaw;
            // 若上电初始采样值靠近 65535 零点负侧（如 > 32768），转换为负数使0作为基准点平滑过零
            _magRawUnwrapped[index] = (currentRaw > 32768) ? (currentRaw - 65536.0) : currentRaw;
            return _magRawUnwrapped[index];
        }

        int delta = (int)currentRaw - (int)_prevMagRaw[index];
        if (delta > 32768)
        {
            delta -= 65536; // 向负方向穿越零点 (例如从 2 变为 65534, delta = -4)
        }
        else if (delta < -32768)
        {
            delta += 65536; // 向正方向穿越零点 (例如从 65534 变为 2, delta = +4)
        }

        _prevMagRaw[index] = currentRaw;
        _magRawUnwrapped[index] += delta;
        return _magRawUnwrapped[index];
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



    // =========================================================================

    // 波形示波器多页面切换、缩放轴向选择与交互控制

    // =========================================================================



    private void OnWaveModeToggleClicked(object sender, RoutedEventArgs e)
    {
        SwitchWaveformSubTab();
    }

    private void SwitchWaveformSubTab()
    {
        if (WaveformSubTabs == null) return;
        bool isRaw = ViewModel?.IsViewRawData == true;

        // 更新导航单选按钮文本提示，使科研/实际模式语义一目了然
        if (RadioWaveAngle != null)
        {
            RadioWaveAngle.Content = isRaw ? "⚙️ 电机脉冲 (3轴)" : "📐 角度与误差 (5轴)";
        }
        if (RadioWaveStrain != null)
        {
            RadioWaveStrain.Content = isRaw ? "🌊 应变计数 (6通道)" : "🌊 指尖接触力 (6通道)";
        }
        if (RadioWaveMagEnc != null)
        {
            RadioWaveMagEnc.Content = isRaw ? "🧲 磁编计数 (0~65535)" : "🧲 芯片磁编码 (5轴)";
        }
        if (RadioWaveOverview != null)
        {
            if (RadioWaveCurrent != null) RadioWaveCurrent.Content = isRaw ? "⚡ 原始力矩Iq (3轴)" : "⚡ 相电流 (5轴)";
            RadioWaveOverview.Content = "🔲 4图同框";
            UpdateMiniSensorComboLabels();
            ApplyMiniPlotVisibilityAndAxes(resetY: true);
        }

        if (RadioWaveStrain?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = isRaw ? 6 : 0;
        }
        else if (RadioWaveTemp?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = isRaw ? 7 : 1;
        }
        else if (RadioWaveAngle?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = isRaw ? 8 : 2;
        }
        else if (RadioWaveMagEnc?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = isRaw ? 9 : 3;
        }
        else if (RadioWaveCurrent?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = isRaw ? 12 : 11;
        }
        else if (RadioWaveOverview?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = isRaw ? 10 : 4;
        }
        else if (RadioWaveRawDebug?.IsChecked == true)
        {
            WaveformSubTabs.SelectedIndex = 5;
        }

        UpdateZoomRulesForActivePlot();
        UpdateActivePlotXLimits();
        RefreshActivePlots();
    }

    private void OnWaveTabSelected(object sender, RoutedEventArgs e)
    {
        SwitchWaveformSubTab();
    }

    private void OnOverviewJumpStrainClick(object sender, RoutedEventArgs e)
    {
        if (RadioWaveStrain != null) RadioWaveStrain.IsChecked = true;
        SwitchWaveformSubTab();
    }

    private void OnOverviewJumpTempClick(object sender, RoutedEventArgs e)
    {
        if (RadioWaveTemp != null) RadioWaveTemp.IsChecked = true;
        SwitchWaveformSubTab();
    }

    private void OnOverviewJumpAngleClick(object sender, RoutedEventArgs e)
    {
        if (RadioWaveAngle != null) RadioWaveAngle.IsChecked = true;
        SwitchWaveformSubTab();
    }

    private void OnOverviewJumpMagEncClick(object sender, RoutedEventArgs e)
    {
        if (RadioWaveMagEnc != null) RadioWaveMagEnc.IsChecked = true;
        SwitchWaveformSubTab();
    }

    private void OnExportCurrentSensorClick(object sender, RoutedEventArgs e)
    {
        var vm = ViewModel;
        if (vm == null) return;

        int idx = WaveformSubTabs?.SelectedIndex ?? 0;
        string sensorType = idx switch
        {
            0 or 6 => "strain",
            1 or 7 => "temp",
            2 or 8 => "error",
            3 or 9 => "mag",
            11 or 12 => "current",
            _ => "strain"
        };

        vm.ExportSingleSensorData(sensorType);
    }

    private void OnZoomModeChanged(object sender, RoutedEventArgs e)

    {

        if (RadioZoomHoriz?.IsChecked == true)

        {

            _currentZoomMode = ZoomAxisMode.Horizontal;

        }

        else if (RadioZoomVert?.IsChecked == true)

        {

            _currentZoomMode = ZoomAxisMode.Vertical;

        }

        else

        {

            _currentZoomMode = ZoomAxisMode.Both;

        }



        UpdateZoomInfoText();

        UpdateZoomRulesForActivePlot();

    }



    private void OnZoomInXClick(object sender, RoutedEventArgs e) => ZoomActiveX(true);

    private void OnZoomOutXClick(object sender, RoutedEventArgs e) => ZoomActiveX(false);

    private void OnZoomInYClick(object sender, RoutedEventArgs e) => ZoomActiveY(true);

    private void OnZoomOutYClick(object sender, RoutedEventArgs e) => ZoomActiveY(false);



    private void OnResetViewClick(object sender, RoutedEventArgs e) => ResetActiveView();



    private void ZoomActiveX(bool zoomIn)

    {

        double factor = zoomIn ? 0.75 : 1.333;

        _timeWindowSec = Math.Clamp(_timeWindowSec * factor, 1.0, 600.0);

        UpdateActivePlotXLimits();

        RefreshActivePlots();

        UpdateZoomInfoText();

    }



    private void ZoomActiveY(bool zoomIn)

    {

        double factor = zoomIn ? 1.333 : 0.75;

        var plots = GetActivePlots();

        foreach (var p in plots)

        {

            p.Plot.Axes.Zoom(1.0, factor);

        }

        UpdateZoomRulesForActivePlot();

        RefreshActivePlots();

    }



    private void ResetActiveView()
    {
        _timeWindowSec = 20.0;
        int idx = WaveformSubTabs?.SelectedIndex ?? 0;
        switch (idx)
        {
            // 实际物理模式子页面
            case 0: PlotStrain?.Plot.Axes.SetLimitsY(-0.5, 10.0); break;
            case 1: PlotTemp?.Plot.Axes.SetLimitsY(15, 65); break;
            case 2: PlotAngles?.Plot.Axes.SetLimitsY(-50, 95); break;
            case 3: PlotMagEncoder?.Plot.Axes.SetLimitsY(-50, 95); break;
            case 4:
                PlotOverStrain?.Plot.Axes.SetLimitsY(-0.5, 10.0);
                PlotOverTemp?.Plot.Axes.SetLimitsY(15, 65);
                PlotOverAngles?.Plot.Axes.SetLimitsY(-50, 95);
                PlotOverMagEnc?.Plot.Axes.SetLimitsY(-50, 95);
                break;

            // 科研原始模式子页面
            case 6: PlotRawStrain?.Plot.Axes.SetLimitsY(1500, 2600); break;
            case 7: PlotRawTemp?.Plot.Axes.SetLimitsY(15, 65); break;
            case 8: PlotRawMotorPos?.Plot.Axes.SetLimitsY(-100000, 100000); break;
            case 9: PlotRawMagEncoder?.Plot.Axes.SetLimitsY(-10000, 65535); break;
            case 11: PlotCurrent?.Plot.Axes.SetLimitsY(-1200, 1200); break;
            case 12: PlotRawCurrent?.Plot.Axes.SetLimitsY(-35000, 35000); break;
            case 10:
                PlotRawOverStrain?.Plot.Axes.SetLimitsY(1500, 2600);
                PlotRawOverTemp?.Plot.Axes.SetLimitsY(15, 65);
                PlotRawOverMotor?.Plot.Axes.SetLimitsY(-100000, 100000);
                PlotRawOverMag?.Plot.Axes.SetLimitsY(-10000, 65535);
                break;
        }

        UpdateActivePlotXLimits();
        UpdateZoomRulesForActivePlot();
        RefreshActivePlots();
        UpdateZoomInfoText();
    }



    private void UpdateZoomInfoText()

    {

        if (TxtTimeWindowInfo == null) return;

        string modeStr = _currentZoomMode switch

        {

            ZoomAxisMode.Horizontal => "↔️ 仅横向缩放 (锁定数值轴)",

            ZoomAxisMode.Vertical => "↕️ 仅纵向缩放 (锁定时间轴)",

            _ => "🔍 双向自由缩放"

        };

        TxtTimeWindowInfo.Text = $"模式: {modeStr} | 视窗跨度: {_timeWindowSec:F1}s | 支持鼠标滚轮/右键拖拽";

    }



    private List<WpfPlot> GetActivePlots()
    {
        var list = new List<WpfPlot>();
        int idx = WaveformSubTabs?.SelectedIndex ?? 0;
        switch (idx)
        {
            // 实际物理模式子页面
            case 0: if (PlotStrain != null) list.Add(PlotStrain); break;
            case 1: if (PlotTemp != null) list.Add(PlotTemp); break;
            case 2: if (PlotAngles != null) list.Add(PlotAngles); break;
            case 3: if (PlotMagEncoder != null) list.Add(PlotMagEncoder); break;
            case 4:
                if (PlotOverStrain != null) list.Add(PlotOverStrain);
                if (PlotOverTemp != null) list.Add(PlotOverTemp);
                if (PlotOverAngles != null) list.Add(PlotOverAngles);
                if (PlotOverMagEnc != null) list.Add(PlotOverMagEnc);
                break;

            // 科研原始模式子页面
            case 6: if (PlotRawStrain != null) list.Add(PlotRawStrain); break;
            case 7: if (PlotRawTemp != null) list.Add(PlotRawTemp); break;
            case 8: if (PlotRawMotorPos != null) list.Add(PlotRawMotorPos); break;
            case 9: if (PlotRawMagEncoder != null) list.Add(PlotRawMagEncoder); break;
            case 11: if (PlotCurrent != null) list.Add(PlotCurrent); break;
            case 12: if (PlotRawCurrent != null) list.Add(PlotRawCurrent); break;
            case 10:
                if (PlotRawOverStrain != null) list.Add(PlotRawOverStrain);
                if (PlotRawOverTemp != null) list.Add(PlotRawOverTemp);
                if (PlotRawOverMotor != null) list.Add(PlotRawOverMotor);
                if (PlotRawOverMag != null) list.Add(PlotRawOverMag);
                break;
        }
        return list;
    }



    private void UpdateZoomRulesForActivePlot()

    {

        var plots = GetActivePlots();

        foreach (var p in plots)

        {

            try

            {

                p.Plot.Axes.Rules.Clear();

                var lim = p.Plot.Axes.GetLimits();

                if (_currentZoomMode == ZoomAxisMode.Horizontal)

                {

                    p.Plot.Axes.Rules.Add(new ScottPlot.AxisRules.LockedVertical(p.Plot.Axes.Left, lim.Bottom, lim.Top));

                }

                else if (_currentZoomMode == ZoomAxisMode.Vertical)

                {

                    p.Plot.Axes.Rules.Add(new ScottPlot.AxisRules.LockedHorizontal(p.Plot.Axes.Bottom, lim.Left, lim.Right));

                }

            }

            catch { }

        }

    }



    private void UpdateActivePlotXLimits()

    {

        double xMax = Math.Max(_timeWindowSec, _sampleTimeSec);

        double xMin = Math.Max(0.0, _sampleTimeSec - _timeWindowSec);

        var plots = GetActivePlots();

        foreach (var p in plots)

        {

            try

            {

                if (_currentZoomMode == ZoomAxisMode.Vertical)

                {

                    p.Plot.Axes.Rules.Clear();

                    p.Plot.Axes.SetLimitsX(xMin, xMax);

                    p.Plot.Axes.Rules.Add(new ScottPlot.AxisRules.LockedHorizontal(p.Plot.Axes.Bottom, xMin, xMax));

                }

                else

                {

                    p.Plot.Axes.SetLimitsX(xMin, xMax);

                }

            }

            catch { }

        }

    }



    private void RefreshActivePlots()

    {

        var plots = GetActivePlots();

        foreach (var p in plots)

        {

            try { p.Refresh(); } catch { }

        }

    }



    private void OnPlotPreviewMouseWheel(object sender, MouseWheelEventArgs e)

    {

        if (sender is not WpfPlot plot) return;

        e.Handled = true;

        bool zoomIn = e.Delta > 0;



        if (_currentZoomMode == ZoomAxisMode.Horizontal)

        {

            ZoomActiveX(zoomIn);

        }

        else if (_currentZoomMode == ZoomAxisMode.Vertical)

        {

            ZoomActiveY(zoomIn);

        }

        else

        {

            double xFactor = zoomIn ? 0.8 : 1.25;

            double yFactor = zoomIn ? 1.25 : 0.8;

            _timeWindowSec = Math.Clamp(_timeWindowSec * xFactor, 1.0, 600.0);

            UpdateActivePlotXLimits();

            plot.Plot.Axes.Zoom(1.0, yFactor);

            plot.Refresh();

            UpdateZoomInfoText();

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



    private static void SyncCartesian3DControl(HandHostApp.Controls.HandVisualControl? ctrl, MainViewModel vm)
    {
        if (ctrl == null) return;
        ctrl.ShowCartesianMarkers = vm.ShowCartesianMarkers3D;
        ctrl.ShowWorkspaceSurface = vm.ShowWorkspaceSurface3D;
        ctrl.ShowBaseAxes = vm.ShowBaseAxes3D;
        ctrl.ShowErrorLines = vm.ShowCartesianErrorLines3D;
        ctrl.ShowReferenceGrid = vm.ShowReferenceGrid3D;
        ctrl.ShowTipAxes = vm.ShowTipAxes3D;
        ctrl.ShowJointAxes = vm.ShowJointAxes3D;
        ctrl.ShowJacobianVectors = vm.ShowJacobianVectors3D;
        ctrl.IsBaseTransparent = vm.IsBaseTransparent3D;

        if (vm.Joints.Count >= 5)
        {
            double bMin = Math.Min(vm.Joints[0].MinAngle, vm.Joints[0].MaxAngle);
            double bMax = Math.Max(vm.Joints[0].MinAngle, vm.Joints[0].MaxAngle);
            double wMin = Math.Min(vm.Joints[3].MinAngle, vm.Joints[3].MaxAngle);
            double wMax = Math.Max(vm.Joints[3].MinAngle, vm.Joints[3].MaxAngle);
            ctrl.SetWorkspaceLimits(bMin, bMax, wMin, wMax);
        }

        var (mTargets, mSolved, mActual, mEnabled) = vm.GetCartesian3DMarkersData();
        ctrl.UpdateCartesianMarkers(mTargets, mSolved, mActual, mEnabled);
    }

    private void OnOpenHand3DViewerClick(object? sender, EventArgs e)
    {
        try
        {
            if (_hand3DWindow == null)
            {
                _hand3DWindow = new Hand3DViewerWindow
                {
                    Owner = this,
                    DataContext = DataContext
                };
            }

            if (_hand3DWindow.IsVisible)
            {
                _hand3DWindow.Activate();
            }
            else
            {
                _hand3DWindow.Show();
                _hand3DWindow.Activate();
            }

            if (DataContext is MainViewModel vm)
            {
                SyncCartesian3DControl(_hand3DWindow.HandControl, vm);
            }
        }
        catch
        {
            _hand3DWindow = new Hand3DViewerWindow
            {
                Owner = this,
                DataContext = DataContext
            };
            _hand3DWindow.Show();
            _hand3DWindow.Activate();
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
        foreach (var l in _strainLoggers) l?.Clear();
        foreach (var l in _tempLoggers) l?.Clear();
        foreach (var l in _targetAngleLoggers) l?.Clear();
        foreach (var l in _actualAngleLoggers) l?.Clear();
        foreach (var l in _magEncoderLoggers) l?.Clear();
        foreach (var l in _currentLoggers) l?.Clear();

        foreach (var l in _overStrainLoggers) l?.Clear();
        foreach (var l in _overTempLoggers) l?.Clear();
        foreach (var l in _overTargetLoggers) l?.Clear();
        foreach (var l in _overActualLoggers) l?.Clear();
        foreach (var l in _overMagLoggers) l?.Clear();

        foreach (var l in _rawStrainLoggers) l?.Clear();
        foreach (var l in _rawTempLoggers) l?.Clear();
        foreach (var l in _rawMotorPosLoggers) l?.Clear();
        foreach (var l in _rawMagEncoderLoggers) l?.Clear();
        foreach (var l in _rawCurrentLoggers) l?.Clear();
        Array.Clear(_magRawInited, 0, _magRawInited.Length);

        foreach (var l in _overRawStrainLoggers) l?.Clear();
        foreach (var l in _overRawTempLoggers) l?.Clear();
        foreach (var l in _overRawMotorLoggers) l?.Clear();
        foreach (var l in _overRawMagLoggers) l?.Clear();

        foreach (var l in _miniTargetLoggers) l?.Clear();
        foreach (var l in _miniActualLoggers) l?.Clear();
        ClearMiniExtraSensorLoggers();

        ResetActiveView();
    }



    // 左侧竖向导航点击事件 (6 个功能导航页面)

    private void OnNavTab1Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 0;

        TxtCurrentPageTitle.Text = "🎮 关节直接控制与姿态监控";

    }



    private void OnNavTab2Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 1;

        TxtCurrentPageTitle.Text = "🖐️ 智能抓取与力控标定";

    }



    private void OnNavTab3Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 2;

        TxtCurrentPageTitle.Text = "📈 传感器与波形示波器";

    }



    private void OnNavTab4Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 3;

        TxtCurrentPageTitle.Text = "🔄 动作序列与往复测试";

    }



    private void OnNavTab5Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 4;

        TxtCurrentPageTitle.Text = "ℹ️ 固件与内部参数";

    }



    private void OnNavTab6Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 5;

        TxtCurrentPageTitle.Text = "🛡️ 安全保护与故障诊断中心";

    }



    private void OnNavTab7Click(object sender, RoutedEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 6;

        TxtCurrentPageTitle.Text = "📜 系统工作与运行日志";

    }

    private void OnNavTab8Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 7;
        TxtCurrentPageTitle.Text = "🎯  笛卡尔运动学与指尖控制";
    }

    private void OnNavTab9Click(object sender, RoutedEventArgs e)
    {
        if (ViewModel != null) ViewModel.SelectedTabIndex = 8;
        TxtCurrentPageTitle.Text = "🔧  电机内编标零与调试";
    }



    private void OnFaultCapsuleMouseDown(object sender, MouseButtonEventArgs e)

    {

        if (ViewModel != null) ViewModel.SelectedTabIndex = 5;

        TxtCurrentPageTitle.Text = "🛡️ 安全保护与故障诊断中心";

        NavTab6.IsChecked = true;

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

        // 3. 检查当前关节使能状态：若未使能且开启了自动使能，则自动激活该关节并在需要时使能整机；若关闭自动使能则拦截提示
        if (joint != null && (!joint.IsJointEnabled || vm.SysStateRaw == 0x00))
        {
            if (vm.AutoEnableOnTargetChange)
            {
                joint.IsJointEnabled = true;
                if (vm.SysStateRaw == 0x00)
                {
                    vm.EnableCommand.Execute(null);
                }
            }
            else
            {
                errorMsg = "当前关节处于失能/泄力状态！\r\n请先点击【使能】或【整机使能】按钮后再调节角度目标。";
                return false;
            }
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



    private bool IsGroupControlAllowed(string? groupTag, out string errorTitle, out string errorMsg)
    {
        errorTitle = "操作提示";
        errorMsg = string.Empty;

        var vm = ViewModel;
        if (vm == null)
        {
            errorMsg = "未找到有效设备！";
            return false;
        }

        int start = groupTag == "WAVE" ? 3 : 0;
        int end = groupTag == "WAVE" ? 5 : 3;

        if (vm.Joints.Count < end)
        {
            return IsJointControlAllowed(null, out errorTitle, out errorMsg);
        }

        for (int i = start; i < end; i++)
        {
            if (!IsJointControlAllowed(vm.Joints[i], out errorTitle, out errorMsg))
            {
                return false;
            }
        }

        return true;
    }

    private void OnGroupSliderPreviewMouseDown(object sender, MouseButtonEventArgs e)
    {
        if (e.ChangedButton != MouseButton.Left) return;

        if (sender is FrameworkElement fe && !IsGroupControlAllowed(fe.Tag as string, out string errorTitle, out string errorMsg))
        {
            e.Handled = true;
            (sender as IInputElement)?.ReleaseMouseCapture();
            ShowWarningMessageBox(errorTitle, errorMsg);
        }
    }

    private void OnGroupSliderPreviewMouseWheel(object sender, MouseWheelEventArgs e)
    {
        if (sender is FrameworkElement fe && !IsGroupControlAllowed(fe.Tag as string, out string errorTitle, out string errorMsg))
        {
            e.Handled = true;
            ShowWarningMessageBox(errorTitle, errorMsg);
        }
    }

    private void OnGroupSliderPreviewKeyDown(object sender, KeyEventArgs e)
    {
        if (e.Key is Key.Left or Key.Right or Key.Up or Key.Down or Key.PageDown or Key.PageUp or Key.Home or Key.End)
        {
            if (sender is FrameworkElement fe && !IsGroupControlAllowed(fe.Tag as string, out string errorTitle, out string errorMsg))
            {
                e.Handled = true;
                ShowWarningMessageBox(errorTitle, errorMsg);
            }
        }
    }

    private void OnGroupSliderPreviewTouchDown(object sender, TouchEventArgs e)
    {
        if (sender is FrameworkElement fe && !IsGroupControlAllowed(fe.Tag as string, out string errorTitle, out string errorMsg))
        {
            e.Handled = true;
            ShowWarningMessageBox(errorTitle, errorMsg);
        }
    }

    private void OnResetGroupTargetsClick(object sender, RoutedEventArgs e)
    {
        if (sender is Button btn && btn.Tag is string groupTag)
        {
            if (!IsGroupControlAllowed(groupTag, out string errorTitle, out string errorMsg))
            {
                ShowWarningMessageBox(errorTitle, errorMsg);
                return;
            }

            if (groupTag == "WAVE")
            {
                ViewModel?.ResetGroupTargetsToZero(3, 5, isWaveGroup: true);
            }
            else
            {
                ViewModel?.ResetGroupTargetsToZero(0, 3, isWaveGroup: false);
            }
        }
    }

    private void OnCalibSingleJointClick(object sender, RoutedEventArgs e)

    {

        if (sender is Button btn && btn.Tag is int index && ViewModel != null)

        {

            ViewModel.ZeroCalibJointCommand.Execute(index);

        }

    }



    private void OnPresetGentleClick(object sender, RoutedEventArgs e)

    {

        if (sender is Button btn && btn.Tag is JointState joint)

        {

            joint.MaxVelocityDegS = 30.0;

            joint.MaxAccelerationDegS2 = 60.0;

            ViewModel?.SaveJointLimitsToFile();

        }

    }



    private void OnPresetNormalClick(object sender, RoutedEventArgs e)

    {

        if (sender is Button btn && btn.Tag is JointState joint)

        {

            joint.MaxVelocityDegS = 60.0;

            joint.MaxAccelerationDegS2 = 120.0;

            ViewModel?.SaveJointLimitsToFile();

        }

    }



    private void OnPresetFastClick(object sender, RoutedEventArgs e)

    {

        if (sender is Button btn && btn.Tag is JointState joint)

        {

            joint.MaxVelocityDegS = 120.0;

            joint.MaxAccelerationDegS2 = 300.0;

            ViewModel?.SaveJointLimitsToFile();

        }

    }



    private void OnCartesianCoordKeyDown(object sender, System.Windows.Input.KeyEventArgs e)
    {
        if (e.Key == System.Windows.Input.Key.Enter && sender is TextBox tb)
        {
            var binding = tb.GetBindingExpression(TextBox.TextProperty);
            binding?.UpdateSource();
            e.Handled = true;
        }
    }

    protected override void OnClosed(EventArgs e)

    {

        _chartTimer.Stop();
        _keyTriggerService.Dispose();

        try { _miniWindow?.RealClose(); } catch { }
        try { _hand3DWindow?.RealClose(); } catch { }

        base.OnClosed(e);

        ViewModel?.Dispose();

    }

}
