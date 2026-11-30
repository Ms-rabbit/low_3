using System;

namespace HandHostApp.Utils;

/// <summary>
/// 单通道应变片三层高精密降噪与力解算器 (与主控 MCU 算法完全对齐)
/// 第1层: 7点滑动窗口中值滤波 (剔除 PWM / DAC 乒乓切换引入的突刺毛刺)
/// 第2层: EMA 低通平滑 + 双向静止判定自适应零点自愈跟踪 (吸收温漂残余，真实受力瞬间冻结)
/// 第3层: 连续平滑软死区模型 (Soft-Knee Deadband, 从 0.00N 连续顺滑起步，无台阶跳变)
/// </summary>
public sealed class StrainChannelFilter
{
    private const int MedianWindowSize = 7;
    private const double EmaAlpha = 0.20;
    private const double QuietForceAbsThresholdN = 1.50;
    private const double QuietDeltaCountsThreshold = 3.0;
    private const int QuietTicksRequired = 20; // ~1.0s @ 20Hz
    private const double DriftLearnRate = 0.04;
    private const double SoftDeadbandN = 0.30;

    private readonly double _kGain;
    private readonly bool _isNegativeActing;

    private readonly double[] _medianBuf = new double[MedianWindowSize];
    private int _bufIdx;
    private int _bufCnt;

    private double _emaVal;
    private double _lastEmaVal;
    private bool _emaInited;

    private double _driftZeroOffset;
    private int _quietTicks;

    public StrainChannelFilter(double kGain, bool isNegativeActing)
    {
        _kGain = kGain;
        _isNegativeActing = isNegativeActing;
    }

    public void Reset()
    {
        Array.Clear(_medianBuf, 0, _medianBuf.Length);
        _bufIdx = 0;
        _bufCnt = 0;
        _emaVal = 0.0;
        _lastEmaVal = 0.0;
        _emaInited = false;
        _driftZeroOffset = 0.0;
        _quietTicks = 0;
    }

    public double Update(double tareCorrectedCounts)
    {
        // 第 1 层: 7 点滑动窗口中值滤波
        _medianBuf[_bufIdx] = tareCorrectedCounts;
        _bufIdx = (_bufIdx + 1) % MedianWindowSize;
        if (_bufCnt < MedianWindowSize) _bufCnt++;

        double med = CalcMedian();

        // 第 2a 层: 一阶低通平滑 (EMA)
        if (!_emaInited)
        {
            _emaVal = med;
            _lastEmaVal = med;
            _emaInited = true;
        }
        else
        {
            _emaVal += EmaAlpha * (med - _emaVal);
        }

        // 第 2b 层: 双向静止判定自适应零点自愈跟踪
        double rel = _emaVal - _driftZeroOffset;
        double fAbs = Math.Abs(_kGain * rel);
        double delta = Math.Abs(_emaVal - _lastEmaVal);
        _lastEmaVal = _emaVal;

        if (fAbs < QuietForceAbsThresholdN && delta <= QuietDeltaCountsThreshold)
        {
            if (_quietTicks < QuietTicksRequired)
            {
                _quietTicks++;
            }
            else
            {
                _driftZeroOffset += DriftLearnRate * (_emaVal - _driftZeroOffset);
            }
        }
        else
        {
            // 检测到快速按压或任意方向真实形变: 瞬间冻结零点跟踪
            _quietTicks = 0;
        }

        // 第 3 层: 物理方向判定 + 连续平滑软死区模型 (Soft-Knee)
        double eff = _emaVal - _driftZeroOffset;
        double fLinear = 0.0;
        if (_isNegativeActing && eff < 0.0)
        {
            fLinear = _kGain * eff; // k < 0, eff < 0 => fLinear > 0
        }
        else if (!_isNegativeActing && eff > 0.0)
        {
            fLinear = _kGain * eff; // k > 0, eff > 0 => fLinear > 0
        }

        if (fLinear <= SoftDeadbandN)
        {
            return 0.0;
        }
        return fLinear - SoftDeadbandN;
    }

    private double CalcMedian()
    {
        Span<double> tmp = stackalloc double[_bufCnt];
        for (int i = 0; i < _bufCnt; i++) tmp[i] = _medianBuf[i];
        // 微型插入排序
        for (int i = 1; i < _bufCnt; i++)
        {
            double key = tmp[i];
            int j = i - 1;
            while (j >= 0 && tmp[j] > key)
            {
                tmp[j + 1] = tmp[j];
                j--;
            }
            tmp[j + 1] = key;
        }
        return tmp[_bufCnt / 2];
    }
}
