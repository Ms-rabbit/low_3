namespace HandHostApp.Utils;

/// <summary>
/// 灵巧手多轴独立梯形平滑加减速插补器 (Trapezoidal Motion Profile Interpolator)
/// 严格限制各关节最大运动速度与最大加速度，抑制启动/停止阶段机械冲击与齿轮打齿
/// </summary>
public static class TrajectoryPlanner
{
    /// <summary>
    /// 单轴实时梯形加减速插补单步递推 (离散时间步 dt)
    /// </summary>
    /// <param name="currentPos">当前规划插补位置 (°)</param>
    /// <param name="currentVel">当前速度 (°/s)</param>
    /// <param name="targetPos">目标期望位置 (°)</param>
    /// <param name="maxVel">最大允许速度 (°/s)</param>
    /// <param name="maxAcc">最大允许加速度 (°/s²)</param>
    /// <param name="maxDec">最大允许减速度 (°/s²)</param>
    /// <param name="dt">时间步长 (秒，例如 40Hz 时为 0.025s)</param>
    /// <returns>下一步的位置与速度 (NextPos, NextVel)</returns>
    public static (double NextPos, double NextVel) Step(
        double currentPos,
        double currentVel,
        double targetPos,
        double maxVel,
        double maxAcc,
        double maxDec,
        double dt)
    {
        if (maxVel <= 0) maxVel = 45.0;
        if (maxAcc <= 0) maxAcc = 90.0;
        if (maxDec <= 0) maxDec = maxAcc;
        if (dt <= 0) dt = 0.025;

        double delta = targetPos - currentPos;

        // 若已精确在目标容差内且速度归零，锁定在目标位置
        if (Math.Abs(delta) < 1e-4 && Math.Abs(currentVel) < 1e-4)
        {
            return (targetPos, 0.0);
        }

        double direction = delta > 0 ? 1.0 : -1.0;

        // 1. 若当前速度方向与目标方向相反 (例如运动中突然反向拖动滑块)，必须先以最大减速度刹车至 0
        if (currentVel * direction < 0)
        {
            double dec = maxDec * dt;
            double nextVel;
            if (Math.Abs(currentVel) <= dec)
            {
                nextVel = 0.0;
            }
            else
            {
                nextVel = currentVel + (currentVel < 0 ? dec : -dec);
            }
            double nextPos = currentPos + (currentVel + nextVel) * 0.5 * dt;
            return (nextPos, nextVel);
        }

        // 2. 正常同向运动：计算当前速度下的安全制动刹车距离 S_stop = v^2 / (2 * maxDec)
        double dStop = (currentVel * currentVel) / (2.0 * maxDec);

        if (Math.Abs(delta) <= dStop)
        {
            // 进入减速制动段
            double dec = maxDec * dt;
            if (Math.Abs(currentVel) <= dec || Math.Abs(delta) <= Math.Abs(currentVel * dt))
            {
                // 到达目标并停稳
                return (targetPos, 0.0);
            }
            else
            {
                double nextVel = (Math.Abs(currentVel) - dec) * direction;
                double nextPos = currentPos + (currentVel + nextVel) * 0.5 * dt;
                // 过冲保护
                if ((targetPos - nextPos) * direction <= 0)
                {
                    return (targetPos, 0.0);
                }
                return (nextPos, nextVel);
            }
        }
        else
        {
            // 加速或匀速巡航段
            double acc = maxAcc * dt;
            double vCand = Math.Abs(currentVel) + acc;
            if (vCand > maxVel)
            {
                vCand = maxVel;
            }
            double nextVel = vCand * direction;
            double nextPos = currentPos + (currentVel + nextVel) * 0.5 * dt;
            // 过冲保护
            if ((targetPos - nextPos) * direction <= 0)
            {
                return (targetPos, 0.0);
            }
            return (nextPos, nextVel);
        }
    }
}
