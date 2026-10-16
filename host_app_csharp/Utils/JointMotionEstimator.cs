using System;

namespace HandHostApp.Utils;

/// <summary>
/// 关节运动方向状态枚举 (FR-ANG-005)
/// </summary>
public enum JointMotionDirection
{
    /// <summary>
    /// 静止状态 (|ω| < V_stop)
    /// </summary>
    Static = 0,

    /// <summary>
    /// 正向转动 (ω >= +V_start)
    /// </summary>
    Forward = 1,

    /// <summary>
    /// 反向转动 (ω <= -V_start)
    /// </summary>
    Reverse = 2
}

/// <summary>
/// 关节运动状态估算器 (FR-ANG-005 关节运动状态识别)
/// 基于输出轴端霍尔磁编码器角度序列，采用一阶低通数字微分滤波器与带滞环死区双门限状态机，
/// 稳定识别关节的“静止”、“正向转动”和“反向转动”状态，杜绝传感器量化微噪声造成的正反转高频跳变。
/// </summary>
public sealed class JointMotionEstimator
{
    private double _lastAngleDeg;
    private long _lastTimestampMs;
    private double _filteredVelocityDegS;

    private int _forwardDebounceCount;
    private int _reverseDebounceCount;
    private int _staticDebounceCount;

    // 参数调优配置 (经实测：KTH7823 静态噪声 < 0.05°，在 25ms~33ms 采样间隔下，一阶低通后静态噪声速度 < 0.3°/s)
    private const double V_START = 1.0;   // 启动判定阈值 (°/s)
    private const double V_STOP  = 0.35;  // 停转判定滞环阈值 (°/s)
    private const double ALPHA   = 0.28;  // 一阶低通加权系数 (0 < ALPHA <= 1)
    private const int DEBOUNCE_START = 2; // 启动防抖次数 (连续 2 次超过阈值确认转动)
    private const int DEBOUNCE_STOP  = 3; // 停转防抖次数 (连续 3 次低于停转阈值确认静止)

    public JointMotionDirection CurrentState { get; private set; } = JointMotionDirection.Static;
    public double FilteredVelocityDegS => _filteredVelocityDegS;

    public void Reset()
    {
        _lastTimestampMs = 0;
        _filteredVelocityDegS = 0.0;
        _forwardDebounceCount = 0;
        _reverseDebounceCount = 0;
        _staticDebounceCount = 0;
        CurrentState = JointMotionDirection.Static;
    }

    /// <summary>
    /// 喂入最新霍尔绝对角度与当前时间戳，更新转动方向与滤波实时角速度
    /// </summary>
    /// <param name="currentAngleDeg">当前物理角度 (0.01° 分辨率)</param>
    /// <param name="nowMs">当前时间戳 (毫秒)</param>
    public void Update(double currentAngleDeg, long nowMs)
    {
        if (_lastTimestampMs == 0)
        {
            _lastAngleDeg = currentAngleDeg;
            _lastTimestampMs = nowMs;
            return;
        }

        double dt = (nowMs - _lastTimestampMs) / 1000.0;
        if (dt < 0.002) // 采样间隔过短 (<2ms) 时忽略，避免数值微分发散
        {
            return;
        }

        _lastTimestampMs = nowMs;

        // 计算角度差 (支持 -180~+180 跨越保护)
        double deltaAngle = currentAngleDeg - _lastAngleDeg;
        if (deltaAngle > 180.0) deltaAngle -= 360.0;
        else if (deltaAngle < -180.0) deltaAngle += 360.0;

        _lastAngleDeg = currentAngleDeg;

        // 瞬时微分与一阶低通滤波
        double rawVelocity = deltaAngle / dt;
        _filteredVelocityDegS = (ALPHA * rawVelocity) + ((1.0 - ALPHA) * _filteredVelocityDegS);

        // 带滞环死区的双向防抖状态机
        if (_filteredVelocityDegS >= V_START)
        {
            _reverseDebounceCount = 0;
            _staticDebounceCount = 0;
            if (++_forwardDebounceCount >= DEBOUNCE_START)
            {
                CurrentState = JointMotionDirection.Forward;
            }
        }
        else if (_filteredVelocityDegS <= -V_START)
        {
            _forwardDebounceCount = 0;
            _staticDebounceCount = 0;
            if (++_reverseDebounceCount >= DEBOUNCE_START)
            {
                CurrentState = JointMotionDirection.Reverse;
            }
        }
        else if (Math.Abs(_filteredVelocityDegS) <= V_STOP)
        {
            _forwardDebounceCount = 0;
            _reverseDebounceCount = 0;
            if (++_staticDebounceCount >= DEBOUNCE_STOP)
            {
                CurrentState = JointMotionDirection.Static;
            }
        }
        // 当处于 (V_STOP, V_START) 滞环区间时，保持当前状态不变
    }
}
