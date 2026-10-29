using System;
using System.Windows.Controls;
using System.Windows.Media;

namespace HandHostApp.Controls;

public partial class HandVisualControl : UserControl
{
    private static readonly SolidColorBrush GreenBrush  = new(Color.FromRgb(0x10, 0xB9, 0x81));
    private static readonly SolidColorBrush BlueBrush   = new(Color.FromRgb(0x3B, 0x82, 0xF6)); // 微力轻微接触高亮
    private static readonly SolidColorBrush YellowBrush = new(Color.FromRgb(0xF5, 0x9E, 0x0B));
    private static readonly SolidColorBrush RedBrush    = new(Color.FromRgb(0xEF, 0x44, 0x44));

    public bool IsRawMode { get; set; } = false;

    public HandVisualControl()
    {
        InitializeComponent();
    }

    /// <summary>
    /// 更新手部姿态与触觉应力分布
    /// </summary>
    /// <param name="angles">5 轴角度: 0..2 弯曲 (J1~J3), 3..4 侧摆 (J4~J5)</param>
    /// <param name="strain1">3 弯曲指尖主拉压应变 (Node 1~3)</param>
    /// <param name="strain2">3 弯曲指尖侧偏分向应变 (Node 1~3)</param>
    /// <param name="isContacted">3 弯曲指尖微力接触状态 (FR-FC-007)</param>
    /// <param name="forcesN">3 弯曲指尖物理作用力 (单位: N)</param>
    public void UpdatePosture(double[]? angles, short[]? strain1, short[]? strain2, bool[]? isContacted = null, double[]? forcesN = null, int[]? baselines = null)
    {
        if (angles == null || angles.Length < 5) return;

        // 1. 关节角度旋转 (符合真实三指五自由度抓握与外展运动学)
        // 侧摆 Wave: J4 (拇指外展/内收), J5 (食指外展/内收)
        RotateF1Wave.Angle = -angles[3]; // J4 负向向外展
        RotateF2Wave.Angle = angles[4];  // J5 正向向外展

        // 弯曲 Bend: J1 (拇指弯曲向心抓握), J2 (食指弯曲向心抓握), J3 (中指弯曲下扣抓握)
        // 拇指弯曲向掌心内扣 (向右旋转 + 2.5D透视缩放)
        double bendF1 = Math.Clamp(angles[0], -45.0, 90.0);
        RotateF1Bend.Angle = bendF1 * 0.75;
        double cosF1 = Math.Cos(bendF1 * Math.PI / 180.0);
        ScaleF1Bend.ScaleY = Math.Max(0.4, cosF1);

        // 食指弯曲向掌心内扣 (向左旋转 + 2.5D透视缩放)
        double bendF2 = Math.Clamp(angles[1], -45.0, 90.0);
        RotateF2Bend.Angle = -bendF2 * 0.75;
        double cosF2 = Math.Cos(bendF2 * Math.PI / 180.0);
        ScaleF2Bend.ScaleY = Math.Max(0.4, cosF2);

        // 中指弯曲下扣 (纯前向俯冲，2.5D透视缩短与下移，绝不横向偏转)
        double bendF3 = Math.Clamp(angles[2], -45.0, 90.0);
        double cosF3 = Math.Max(0.35, Math.Cos(bendF3 * Math.PI / 180.0));
        ScaleF3Bend.ScaleY = cosF3;
        TransF3Bend.Y = 28.0 * (1.0 - cosF3);
        RotateF3Bend.Angle = 0;

        // 2. 更新角度文字标签
        TxtF1Angle.Text = $"J1: {angles[0]:F1}° | J4: {angles[3]:F1}°";
        TxtF3Angle.Text = $"J3: {angles[2]:F1}° (直连基座)";
        TxtF2Angle.Text = $"J2: {angles[1]:F1}° | J5: {angles[4]:F1}°";

        // 3. 指尖去皮滤波应变片受力状态与微力接触映射 (FR-FC-007)
        if (strain1 != null && strain1.Length >= 3 && strain2 != null && strain2.Length >= 3)
        {
            bool c1 = isContacted != null && isContacted.Length >= 3 ? isContacted[0] : false;
            bool c2 = isContacted != null && isContacted.Length >= 3 ? isContacted[1] : false;
            bool c3 = isContacted != null && isContacted.Length >= 3 ? isContacted[2] : false;

            double f1 = forcesN != null && forcesN.Length >= 3 ? forcesN[0] : Math.Max(Math.Abs(strain1[0]), Math.Abs(strain2[0])) * 0.0085;
            double f2 = forcesN != null && forcesN.Length >= 3 ? forcesN[1] : Math.Max(Math.Abs(strain1[1]), Math.Abs(strain2[1])) * 0.0085;
            double f3 = forcesN != null && forcesN.Length >= 3 ? forcesN[2] : Math.Max(Math.Abs(strain1[2]), Math.Abs(strain2[2])) * 0.0085;

            int b1s1 = (baselines != null && baselines.Length > 0) ? baselines[0] : 2048;
            int b1s2 = (baselines != null && baselines.Length > 1) ? baselines[1] : 2048;
            int b2s1 = (baselines != null && baselines.Length > 2) ? baselines[2] : 2048;
            int b2s2 = (baselines != null && baselines.Length > 3) ? baselines[3] : 2048;
            int b3s1 = (baselines != null && baselines.Length > 4) ? baselines[4] : 2048;
            int b3s2 = (baselines != null && baselines.Length > 5) ? baselines[5] : 2048;

            // F1: 索引 0, F3: 索引 2, F2: 索引 1
            ApplyStrainStyle(strain1[0], strain2[0], c1, f1, TipF1Core, TipF1Glow, TxtF1Force, TxtF1StrainDetail, BadgeF1, b1s1, b1s2);
            ApplyStrainStyle(strain1[2], strain2[2], c3, f3, TipF3Core, TipF3Glow, TxtF3Force, TxtF3StrainDetail, BadgeF3, b3s1, b3s2);
            ApplyStrainStyle(strain1[1], strain2[1], c2, f2, TipF2Core, TipF2Glow, TxtF2Force, TxtF2StrainDetail, BadgeF2, b2s1, b2s2);
        }

        TxtSummary.Text = $"J1:{angles[0]:F1}° | J2:{angles[1]:F1}° | J3:{angles[2]:F1}° | J4:{angles[3]:F1}° | J5:{angles[4]:F1}°";
    }

    private void ApplyStrainStyle(short s1, short s2, bool isContact, double forceN,
        System.Windows.Shapes.Ellipse core, System.Windows.Shapes.Ellipse glow,
        TextBlock txtForce, TextBlock txtDetail, TextBlock badge, int base1 = 2048, int base2 = 2048)
    {
        txtForce.Text = $"接触力: {forceN:F2} N";
        if (IsRawMode)
        {
            // 科研原始模式下显示以去皮标定基线居中的原始 ADC 读数
            int adc1 = base1 + s1;
            int adc2 = base2 + s2;
            txtDetail.Text = $"S1: {adc1} ADC | S2: {adc2} ADC";
        }
        else
        {
            txtDetail.Text = $"S1: {s1} cts | S2: {s2} cts";
        }

        if (forceN >= 3.0)
        {
            core.Fill = RedBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x77, 0xEF, 0x44, 0x44));
            badge.Text = "强力";
            badge.Foreground = RedBrush;
        }
        else if (forceN >= 0.5)
        {
            core.Fill = YellowBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x55, 0xF5, 0x9E, 0x0B));
            badge.Text = "适度";
            badge.Foreground = YellowBrush;
        }
        else if (isContact || forceN >= 0.05)
        {
            core.Fill = BlueBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x66, 0x3B, 0x82, 0xF6));
            badge.Text = "微触";
            badge.Foreground = BlueBrush;
        }
        else
        {
            core.Fill = GreenBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x33, 0x10, 0xB9, 0x81));
            badge.Text = "空载";
            badge.Foreground = GreenBrush;
        }
    }
}
