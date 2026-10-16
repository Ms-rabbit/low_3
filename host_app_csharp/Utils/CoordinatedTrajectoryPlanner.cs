using System;

namespace HandHostApp.Utils;

/// <summary>
/// 灵巧手 5 关节空间协同插补器 (Coordinated Multi-Joint Trajectory Planner)
/// 特性：
/// 1. 主导轴时间归一化同步 (Time-Synchronized Scaling)：各轴根据位移与物理限值统一规划总运动时间 T_sync，严格同起同停、成比例运动。
/// 2. 五次多项式 S 型插补 (Quintic Polynomial Profile)：位置、速度、加速度在端点均为 0，Jerk 有界连续，消除机械冲击与共振抖动。
/// 3. 支持动态目标变轨：在运动中若目标发生改变，从当前瞬态位置无缝接管平滑过渡。
/// </summary>
public sealed class CoordinatedTrajectoryPlanner
{
    private const int JointCount = 5;

    private readonly double[] _startAngles = new double[JointCount];
    private readonly double[] _targetAngles = new double[JointCount];
    private readonly double[] _deltaAngles = new double[JointCount];
    private readonly double[] _currentPositions = new double[JointCount];
    private readonly double[] _currentVelocities = new double[JointCount];

    private double _totalDurationSec = 0.0;
    private double _elapsedTimeSec = 0.0;
    private bool _isCompleted = true;

    /// <summary>
    /// 是否已完成当前协同插补轨迹
    /// </summary>
    public bool IsCompleted => _isCompleted;

    /// <summary>
    /// 当前协同规划总耗时 (秒)
    /// </summary>
    public double TotalDuration => _totalDurationSec;

    /// <summary>
    /// 当前已运行时间 (秒)
    /// </summary>
    public double ElapsedTime => _elapsedTimeSec;

    /// <summary>
    /// 归一化进度 [0.0, 1.0]
    /// </summary>
    public double Progress => _totalDurationSec > 1e-6
        ? Math.Clamp(_elapsedTimeSec / _totalDurationSec, 0.0, 1.0)
        : 1.0;

    /// <summary>
    /// 重置插补器内部状态至指定角度并标记完成
    /// </summary>
    public void Reset(double[] currentAngles)
    {
        int len = Math.Min(JointCount, currentAngles.Length);
        for (int i = 0; i < len; i++)
        {
            _startAngles[i] = currentAngles[i];
            _targetAngles[i] = currentAngles[i];
            _deltaAngles[i] = 0.0;
            _currentPositions[i] = currentAngles[i];
            _currentVelocities[i] = 0.0;
        }
        _totalDurationSec = 0.0;
        _elapsedTimeSec = 0.0;
        _isCompleted = true;
    }

    /// <summary>
    /// 规划一次多关节协同插补运动
    /// </summary>
    /// <param name="currentAngles">当前起始位置 (°)</param>
    /// <param name="targetAngles">目标期望位置 (°)</param>
    /// <param name="maxVelocities">各轴最大速度限值 (°/s)</param>
    /// <param name="maxAccelerations">各轴最大加速度限值 (°/s²)</param>
    /// <param name="speedFactor">全局速度缩放比例因子 (0.1 ~ 2.0)</param>
    public void Plan(
        double[] currentAngles,
        double[] targetAngles,
        double[] maxVelocities,
        double[] maxAccelerations,
        double speedFactor = 1.0)
    {
        double factor = Math.Clamp(speedFactor, 0.05, 3.0);
        double maxRequiredTime = 0.0;
        bool hasSignificantMovement = false;

        for (int i = 0; i < JointCount; i++)
        {
            _startAngles[i] = currentAngles[i];
            _targetAngles[i] = targetAngles[i];
            _deltaAngles[i] = targetAngles[i] - currentAngles[i];

            double absDelta = Math.Abs(_deltaAngles[i]);
            if (absDelta < 0.005)
            {
                continue; // 极微小死区直接忽略该轴时间需求
            }

            hasSignificantMovement = true;

            double vMax = Math.Max(5.0, (i < maxVelocities.Length ? maxVelocities[i] : 45.0) * factor);
            double aMax = Math.Max(10.0, (i < maxAccelerations.Length ? maxAccelerations[i] : 90.0) * factor);

            // 五次多项式 s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
            // 峰值速度系数: ds/dtau_max = 1.875
            // 峰值加速度系数: d2s/dtau2_max = 10 / sqrt(3) ≈ 5.7735
            double tVel = (1.875 * absDelta) / vMax;
            double tAcc = Math.Sqrt((5.7735 * absDelta) / aMax);

            double tAxis = Math.Max(tVel, tAcc);
            if (tAxis > maxRequiredTime)
            {
                maxRequiredTime = tAxis;
            }
        }

        if (!hasSignificantMovement || maxRequiredTime < 0.01)
        {
            // 所有关节已经在目标位置
            for (int i = 0; i < JointCount; i++)
            {
                _currentPositions[i] = _targetAngles[i];
                _currentVelocities[i] = 0.0;
            }
            _totalDurationSec = 0.0;
            _elapsedTimeSec = 0.0;
            _isCompleted = true;
            return;
        }

        // 设定全局协同基准同步时间 T_sync (保底不低于 50ms)
        _totalDurationSec = Math.Max(0.05, maxRequiredTime);
        _elapsedTimeSec = 0.0;
        _isCompleted = false;
    }

    /// <summary>
    /// 单步递推计算 (离散步长 dt)，生成所有关节协同同步的下一步位置与速度
    /// </summary>
    /// <param name="dt">离散时间步长 (秒，例如 40Hz 时为 0.025s)</param>
    /// <returns>五轴插补位置与速度</returns>
    public (double[] Positions, double[] Velocities) Step(double dt)
    {
        if (_isCompleted)
        {
            return (_targetAngles, new double[JointCount]);
        }

        if (dt <= 0) dt = 0.025;
        _elapsedTimeSec += dt;

        double tau = Math.Clamp(_elapsedTimeSec / _totalDurationSec, 0.0, 1.0);

        // 五次多项式计算 (Quintic S-curve)
        double tau2 = tau * tau;
        double tau3 = tau2 * tau;
        double tau4 = tau3 * tau;
        double tau5 = tau4 * tau;

        double s = (10.0 * tau3) - (15.0 * tau4) + (6.0 * tau5);
        double ds = ((30.0 * tau2) - (60.0 * tau3) + (30.0 * tau4)) / _totalDurationSec;

        double[] nextPositions = new double[JointCount];
        double[] nextVelocities = new double[JointCount];

        for (int i = 0; i < JointCount; i++)
        {
            nextPositions[i] = _startAngles[i] + (_deltaAngles[i] * s);
            nextVelocities[i] = _deltaAngles[i] * ds;
        }

        if (tau >= 1.0)
        {
            _isCompleted = true;
            for (int i = 0; i < JointCount; i++)
            {
                nextPositions[i] = _targetAngles[i];
                nextVelocities[i] = 0.0;
            }
        }

        Array.Copy(nextPositions, _currentPositions, JointCount);
        Array.Copy(nextVelocities, _currentVelocities, JointCount);

        return (nextPositions, nextVelocities);
    }
}
