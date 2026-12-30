using System;
using System.Windows;
using System.Windows.Controls;
using HandHostApp.Protocols.Models;
using HandHostApp.ViewModels;
using ScottPlot;

namespace HandHostApp;

public partial class MainWindow
{
    private void InitMiniExtraSensorLoggers(Color[] strainColors, Color[] tempColors)
    {
        for (int i = 0; i < 6; i++)
        {
            var l = PlotMiniAngle.Plot.Add.DataLogger();
            l.Color = strainColors[i];
            l.LineWidth = 1.6f;
            l.LegendText = (i < 3) ? $"F{i + 1}-S1" : $"F{i - 2}-S2";
            l.ManageAxisLimits = false;
            l.IsVisible = false;
            _miniStrainLoggers[i] = l;
        }
        for (int i = 0; i < 5; i++)
        {
            var tl = PlotMiniAngle.Plot.Add.DataLogger();
            tl.Color = tempColors[i];
            tl.LineWidth = 1.6f;
            tl.LegendText = $"T-J{i + 1}";
            tl.ManageAxisLimits = false;
            tl.IsVisible = false;
            _miniTempLoggers[i] = tl;

            var ml = PlotMiniAngle.Plot.Add.DataLogger();
            ml.Color = tempColors[i];
            ml.LineWidth = 1.6f;
            ml.LegendText = $"M-J{i + 1}";
            ml.ManageAxisLimits = false;
            ml.IsVisible = false;
            _miniMagLoggers[i] = ml;

            var cl = PlotMiniAngle.Plot.Add.DataLogger();
            cl.Color = tempColors[i];
            cl.LineWidth = 1.8f;
            cl.LegendText = (i < 3) ? $"I-J{i + 1}" : $"I-J{i + 1}(估)";
            cl.ManageAxisLimits = false;
            cl.IsVisible = false;
            _miniCurrentLoggers[i] = cl;
        }
        for (int i = 0; i < 3; i++)
        {
            var rmp = PlotMiniAngle.Plot.Add.DataLogger();
            rmp.Color = strainColors[i];
            rmp.LineWidth = 1.6f;
            rmp.LegendText = $"M{i + 1}脉冲";
            rmp.ManageAxisLimits = false;
            rmp.IsVisible = false;
            _miniRawMotorPosLoggers[i] = rmp;

            var rcur = PlotMiniAngle.Plot.Add.DataLogger();
            rcur.Color = tempColors[i];
            rcur.LineWidth = 1.8f;
            rcur.LegendText = $"Iq-J{i + 1}";
            rcur.ManageAxisLimits = false;
            rcur.IsVisible = false;
            _miniRawCurrentLoggers[i] = rcur;
        }
        for (int i = 0; i < 6; i++)
        {
            var rs = PlotMiniAngle.Plot.Add.DataLogger();
            rs.Color = strainColors[i];
            rs.LineWidth = 1.6f;
            rs.LegendText = (i < 3) ? $"F{i + 1}-S1码" : $"F{i - 2}-S2码";
            rs.ManageAxisLimits = false;
            rs.IsVisible = false;
            _miniRawStrainLoggers[i] = rs;
        }
        for (int i = 0; i < 5; i++)
        {
            var rt = PlotMiniAngle.Plot.Add.DataLogger();
            rt.Color = tempColors[i];
            rt.LineWidth = 1.6f;
            rt.LegendText = $"T-J{i + 1}原";
            rt.ManageAxisLimits = false;
            rt.IsVisible = false;
            _miniRawTempLoggers[i] = rt;

            var rm = PlotMiniAngle.Plot.Add.DataLogger();
            rm.Color = tempColors[i];
            rm.LineWidth = 1.6f;
            rm.LegendText = $"M-J{i + 1}码";
            rm.ManageAxisLimits = false;
            rm.IsVisible = false;
            _miniRawMagLoggers[i] = rm;
        }

        _miniZeroBaselineLine = PlotMiniAngle.Plot.Add.HorizontalLine(0.0);
        _miniZeroBaselineLine.Color = Color.FromHex("#94A3B8");
        _miniZeroBaselineLine.LinePattern = LinePattern.Dashed;
        _miniZeroBaselineLine.LineWidth = 1.1f;
        _miniZeroBaselineLine.IsVisible = false;

        _miniPlotInitialized = true;
        ApplyMiniPlotVisibilityAndAxes(resetY: true);
    }

    private void ClearMiniExtraSensorLoggers()
    {
        foreach (var l in _miniStrainLoggers) l?.Clear();
        foreach (var l in _miniTempLoggers) l?.Clear();
        foreach (var l in _miniMagLoggers) l?.Clear();
        foreach (var l in _miniCurrentLoggers) l?.Clear();
        foreach (var l in _miniRawMotorPosLoggers) l?.Clear();
        foreach (var l in _miniRawStrainLoggers) l?.Clear();
        foreach (var l in _miniRawTempLoggers) l?.Clear();
        foreach (var l in _miniRawMagLoggers) l?.Clear();
        foreach (var l in _miniRawCurrentLoggers) l?.Clear();
    }

    private MiniWaveformSnapshot BuildMiniWaveformSnapshot(MainViewModel vm, HandStatusFeedback? fb, HandRawDebugFeedback? rawFb)
    {
        double[] targets = new double[5];
        double[] actuals = new double[5];
        double[] temps = new double[5];
        double[] mags = new double[5];
        double[] currents = new double[5];
        double[] f1 = new double[3];
        double[] f2 = new double[3];

        for (int i = 0; i < 5; i++)
        {
            targets[i] = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0.0;
            actuals[i] = (fb?.AnglesDeg != null && i < fb.AnglesDeg.Length) ? fb.AnglesDeg[i] : (i < vm.Joints.Count ? vm.Joints[i].CurrentAngleDeg : 0.0);
            temps[i] = (fb?.TemperaturesDegC != null && i < fb.TemperaturesDegC.Length) ? fb.TemperaturesDegC[i] : (i < vm.Joints.Count ? vm.Joints[i].TemperatureDegC : 0.0);
            mags[i] = (i < vm.Joints.Count) ? vm.Joints[i].MagEncoderAngleDeg : ((fb?.MagEncodersDeg != null && i < fb.MagEncodersDeg.Length) ? fb.MagEncodersDeg[i] : 0.0);
            currents[i] = (fb?.CurrentsMa != null && i < fb.CurrentsMa.Length) ? fb.CurrentsMa[i] : (i < vm.Joints.Count ? vm.Joints[i].CurrentMa : 0.0);
        }
        for (int i = 0; i < 3; i++)
        {
            f1[i] = vm.FilteredForceS1[i];
            f2[i] = vm.FilteredForceS2[i];
        }

        double[] rawS1 = new double[3];
        double[] rawS2 = new double[3];
        double[] rawTemps = new double[5];
        double[] rawMotorPos = new double[3];
        double[] rawMag = new double[5];
        double[] rawTqe = new double[3];

        if (rawFb != null)
        {
            for (int i = 0; i < 3; i++)
            {
                rawS1[i] = (rawFb.RawStrain1 != null && i < rawFb.RawStrain1.Length) ? rawFb.RawStrain1[i] : 0.0;
                rawS2[i] = (rawFb.RawStrain2 != null && i < rawFb.RawStrain2.Length) ? rawFb.RawStrain2[i] : 0.0;
                rawMotorPos[i] = (rawFb.MotorPosRaw != null && i < rawFb.MotorPosRaw.Length) ? rawFb.MotorPosRaw[i] : 0.0;
                rawTqe[i] = (rawFb.MotorTqeRaw != null && i < rawFb.MotorTqeRaw.Length) ? rawFb.MotorTqeRaw[i] : 0.0;
            }
            for (int i = 0; i < 5; i++)
            {
                if (rawFb.RawTemps != null && i < rawFb.RawTemps.Length && rawFb.RawTemps[i] > 0)
                    rawTemps[i] = rawFb.RawTemps[i];
                else if (i < 3)
                    rawTemps[i] = temps[i];
                else
                    rawTemps[i] = (rawFb.WaveRawTemp != null && (i - 3) < rawFb.WaveRawTemp.Length) ? rawFb.WaveRawTemp[i - 3] : 0.0;

                rawMag[i] = _magRawInited[i] ? _magRawUnwrapped[i] : ((rawFb.RawHall != null && i < rawFb.RawHall.Length) ? rawFb.RawHall[i] : 0.0);
            }
        }

        return new MiniWaveformSnapshot
        {
            SampleTimeSec = _sampleTimeSec,
            IsRawMode = vm.IsViewRawData,
            HasActual = fb != null,
            HasRaw = rawFb != null,
            TargetAnglesDeg = targets,
            ActualAnglesDeg = actuals,
            ForceS1N = f1,
            ForceS2N = f2,
            TempsDegC = temps,
            MagAnglesDeg = mags,
            CurrentsMa = currents,
            RawStrain1 = rawS1,
            RawStrain2 = rawS2,
            RawTemps = rawTemps,
            RawMotorPos = rawMotorPos,
            RawMagUnwrapped = rawMag,
            RawMotorTqe = rawTqe,
            StrainBaseline = vm.AverageStrainBaseline
        };
    }

    private void UpdateMiniPlotBottomReadout(MainViewModel vm, HandStatusFeedback? fb, HandRawDebugFeedback? rawFb)
    {
        if (TxtMiniStatus == null || TxtMiniMaxErr == null) return;
        bool isRaw = vm.IsViewRawData;
        int jIdx = _miniJointFilterIndex;

        switch (_miniSensorTypeIndex)
        {
            case 0: // 角度 / 电机脉冲
                if (!isRaw)
                {
                    double maxErr = 0;
                    if (fb != null)
                    {
                        for (int i = 0; i < 5; i++)
                        {
                            double t = (i < vm.Joints.Count) ? vm.Joints[i].TargetAngleDeg : 0;
                            maxErr = Math.Max(maxErr, Math.Abs(t - fb.AnglesDeg[i]));
                        }
                    }
                    TxtMiniStatus.Text = jIdx == 0 ? "角度跟踪: J1~J5 目标(虚) vs 实际(实)" : $"J{jIdx} 角度跟踪";
                    TxtMiniMaxErr.Text = $"最大误差: {maxErr:F1}°";
                }
                else
                {
                    TxtMiniStatus.Text = rawFb != null ? $"电机脉冲 M1:{rawFb.MotorPosRaw[0]} M2:{rawFb.MotorPosRaw[1]} M3:{rawFb.MotorPosRaw[2]}" : "等待原始脉冲...";
                    TxtMiniMaxErr.Text = "原始脉冲";
                }
                break;

            case 1: // 接触力 / 应变计数
                if (!isRaw)
                {
                    double maxF = 0;
                    for (int i = 0; i < 3; i++) maxF = Math.Max(maxF, Math.Max(vm.FilteredForceS1[i], vm.FilteredForceS2[i]));
                    TxtMiniStatus.Text = $"F1:{Math.Max(vm.FilteredForceS1[0], vm.FilteredForceS2[0]):F2}N F2:{Math.Max(vm.FilteredForceS1[1], vm.FilteredForceS2[1]):F2}N F3:{Math.Max(vm.FilteredForceS1[2], vm.FilteredForceS2[2]):F2}N";
                    TxtMiniMaxErr.Text = $"峰值: {maxF:F2} N";
                }
                else
                {
                    TxtMiniStatus.Text = rawFb != null ? $"应变计数 S1:[{rawFb.RawStrain1[0]},{rawFb.RawStrain1[1]},{rawFb.RawStrain1[2]}]" : "等待应变计数...";
                    TxtMiniMaxErr.Text = $"基准:{(int)vm.AverageStrainBaseline}";
                }
                break;

            case 2: // 温度
                if (!isRaw && fb != null)
                {
                    double maxT = 0;
                    for (int i = 0; i < 5; i++) maxT = Math.Max(maxT, fb.TemperaturesDegC[i]);
                    TxtMiniStatus.Text = $"T1:{fb.TemperaturesDegC[0]:F1} T2:{fb.TemperaturesDegC[1]:F1} T3:{fb.TemperaturesDegC[2]:F1}℃";
                    TxtMiniMaxErr.Text = $"最高: {maxT:F1}℃";
                }
                else
                {
                    TxtMiniStatus.Text = "温度原始码 / 12位裸ADC";
                    TxtMiniMaxErr.Text = "科研原始";
                }
                break;

            case 3: // 磁编码
                if (!isRaw && vm.Joints.Count >= 5)
                {
                    TxtMiniStatus.Text = $"磁编 J1:{vm.Joints[0].MagEncoderAngleDeg:F1}° J2:{vm.Joints[1].MagEncoderAngleDeg:F1}° J3:{vm.Joints[2].MagEncoderAngleDeg:F1}°";
                    TxtMiniMaxErr.Text = "KTH7823";
                }
                else
                {
                    TxtMiniStatus.Text = "KTH7823 16位原始计数";
                    TxtMiniMaxErr.Text = "0~65535";
                }
                break;

            case 4: // 相电流 / 原始力矩Iq
                if (!isRaw && fb != null)
                {
                    double maxI = 0;
                    for (int i = 0; i < 5; i++) maxI = Math.Max(maxI, Math.Abs(fb.CurrentsMa[i]));
                    TxtMiniStatus.Text = jIdx >= 1 && jIdx <= 5
                        ? $"J{jIdx} 相电流: {fb.CurrentsMa[jIdx - 1]} mA"
                        : $"I1:{fb.CurrentsMa[0]} I2:{fb.CurrentsMa[1]} I3:{fb.CurrentsMa[2]} mA";
                    TxtMiniMaxErr.Text = $"峰值: {maxI:F0} mA";
                }
                else
                {
                    TxtMiniStatus.Text = rawFb != null ? $"Iq J1:{rawFb.MotorTqeRaw[0]} J2:{rawFb.MotorTqeRaw[1]} J3:{rawFb.MotorTqeRaw[2]}" : "等待原始Iq...";
                    TxtMiniMaxErr.Text = "原始Iq";
                }
                break;
        }
    }

    private void UpdateMiniSensorComboLabels()
    {
        if (CmbMiniSensorType == null || CmbMiniSensorType.Items.Count < 5) return;
        bool isRaw = ViewModel?.IsViewRawData == true;
        ((ComboBoxItem)CmbMiniSensorType.Items[0]).Content = isRaw ? "⚙️ 电机脉冲 (3轴)" : "📐 角度与误差 (5轴)";
        ((ComboBoxItem)CmbMiniSensorType.Items[1]).Content = isRaw ? "🌊 应变计数 (6通道)" : "🌊 指尖接触力 (6通道)";
        ((ComboBoxItem)CmbMiniSensorType.Items[2]).Content = isRaw ? "🌡️ 温度/裸ADC (5轴)" : "🌡️ 驱动温度 (5轴)";
        ((ComboBoxItem)CmbMiniSensorType.Items[3]).Content = isRaw ? "🧲 磁编计数 (5轴)" : "🧲 芯片磁编码 (5轴)";
        ((ComboBoxItem)CmbMiniSensorType.Items[4]).Content = isRaw ? "⚡ 原始力矩Iq (3轴)" : "⚡ 电机相电流 (5轴)";
    }

    private void ApplyMiniPlotVisibilityAndAxes(bool resetY)
    {
        if (!_miniPlotInitialized || PlotMiniAngle == null) return;
        bool isRaw = ViewModel?.IsViewRawData == true;
        double strainBase = ViewModel?.AverageStrainBaseline ?? 2048.0;

        foreach (var l in _miniTargetLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniActualLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniStrainLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniTempLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniMagLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniCurrentLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniRawMotorPosLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniRawStrainLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniRawTempLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniRawMagLoggers) if (l != null) l.IsVisible = false;
        foreach (var l in _miniRawCurrentLoggers) if (l != null) l.IsVisible = false;
        if (_miniZeroBaselineLine != null) _miniZeroBaselineLine.IsVisible = false;

        var plot = PlotMiniAngle.Plot;
        switch (_miniSensorTypeIndex)
        {
            case 0:
                if (!isRaw)
                {
                    for (int i = 0; i < 5; i++)
                    {
                        bool vis = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                        _miniTargetLoggers[i].IsVisible = vis;
                        _miniActualLoggers[i].IsVisible = vis;
                    }
                    plot.Title("5 轴目标与实际角度实时跟踪");
                    plot.Axes.Left.Label.Text = "角度 (°)";
                    if (resetY) plot.Axes.SetLimitsY(-50, 95);
                }
                else
                {
                    for (int i = 0; i < 3; i++) _miniRawMotorPosLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    plot.Title("TMC6460 电机内部位置脉冲");
                    plot.Axes.Left.Label.Text = "脉冲 (Counts)";
                    if (resetY) plot.Axes.SetLimitsY(-100000, 100000);
                }
                break;

            case 1:
                if (!isRaw)
                {
                    for (int i = 0; i < 3; i++)
                    {
                        bool vis = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                        _miniStrainLoggers[i].IsVisible = vis;
                        _miniStrainLoggers[i + 3].IsVisible = vis;
                    }
                    if (_miniZeroBaselineLine != null) { _miniZeroBaselineLine.Y = 0.0; _miniZeroBaselineLine.IsVisible = true; }
                    plot.Title("3 指指尖实际物理接触力 (6通道)");
                    plot.Axes.Left.Label.Text = "接触力 (N)";
                    if (resetY) plot.Axes.SetLimitsY(-0.5, 10.0);
                }
                else
                {
                    for (int i = 0; i < 3; i++)
                    {
                        bool vis = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                        _miniRawStrainLoggers[i].IsVisible = vis;
                        _miniRawStrainLoggers[i + 3].IsVisible = vis;
                    }
                    if (_miniZeroBaselineLine != null) { _miniZeroBaselineLine.Y = strainBase; _miniZeroBaselineLine.IsVisible = true; }
                    plot.Title("应变片去皮滤波原始计数 (6通道)");
                    plot.Axes.Left.Label.Text = "Counts";
                    if (resetY) plot.Axes.SetLimitsY(strainBase - 550, strainBase + 550);
                }
                break;

            case 2:
                if (!isRaw)
                {
                    for (int i = 0; i < 5; i++) _miniTempLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    plot.Title("5 轴电机驱动温度实时监控");
                    plot.Axes.Left.Label.Text = "温度 (℃)";
                    if (resetY) plot.Axes.SetLimitsY(15, 65);
                }
                else
                {
                    for (int i = 0; i < 5; i++) _miniRawTempLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    plot.Title("5 轴温度底层原始读数");
                    plot.Axes.Left.Label.Text = "℃ / ADC";
                    if (resetY) plot.Axes.SetLimitsY(15, 65);
                }
                break;

            case 3:
                if (!isRaw)
                {
                    for (int i = 0; i < 5; i++) _miniMagLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    plot.Title("5 轴芯片磁编码实时监控 (KTH7823)");
                    plot.Axes.Left.Label.Text = "角度 (°)";
                    if (resetY) plot.Axes.SetLimitsY(-50, 95);
                }
                else
                {
                    for (int i = 0; i < 5; i++) _miniRawMagLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    plot.Title("KTH7823 芯片原始计数值");
                    plot.Axes.Left.Label.Text = "Counts";
                    if (resetY) plot.Axes.SetLimitsY(-10000, 65535);
                }
                break;

            case 4:
                if (!isRaw)
                {
                    for (int i = 0; i < 5; i++) _miniCurrentLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    if (_miniZeroBaselineLine != null) { _miniZeroBaselineLine.Y = 0.0; _miniZeroBaselineLine.IsVisible = true; }
                    plot.Title("5 轴电机相电流实时监控 (mA)");
                    plot.Axes.Left.Label.Text = "相电流 (mA)";
                    if (resetY) plot.Axes.SetLimitsY(-1200, 1200);
                }
                else
                {
                    for (int i = 0; i < 3; i++) _miniRawCurrentLoggers[i].IsVisible = (_miniJointFilterIndex == 0) || (_miniJointFilterIndex == i + 1);
                    if (_miniZeroBaselineLine != null) { _miniZeroBaselineLine.Y = 0.0; _miniZeroBaselineLine.IsVisible = true; }
                    plot.Title("TMC6460 底层原始力矩电流 Iq");
                    plot.Axes.Left.Label.Text = "Iq (Counts)";
                    if (resetY) plot.Axes.SetLimitsY(-35000, 35000);
                }
                break;
        }

        if (PlotMiniAngle.ActualWidth > 10)
        {
            try { PlotMiniAngle.Refresh(); } catch { }
        }
    }

    private void OnMiniSensorTypeChanged(object sender, SelectionChangedEventArgs e)
    {
        _miniSensorTypeIndex = CmbMiniSensorType?.SelectedIndex ?? 0;
        ApplyMiniPlotVisibilityAndAxes(resetY: true);
    }

    private void OnMiniJointFilterChanged(object sender, SelectionChangedEventArgs e)
    {
        _miniJointFilterIndex = CmbMiniJointFilter?.SelectedIndex ?? 0;
        ApplyMiniPlotVisibilityAndAxes(resetY: false);
    }

    private void OnMiniPlotResetClick(object sender, RoutedEventArgs e)
    {
        double miniXMax = Math.Max(20.0, _sampleTimeSec);
        double miniXMin = Math.Max(0.0, _sampleTimeSec - 20.0);
        PlotMiniAngle?.Plot.Axes.SetLimitsX(miniXMin, miniXMax);
        ApplyMiniPlotVisibilityAndAxes(resetY: true);
    }
}
