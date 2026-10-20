using System;
using System.Windows.Controls;
using System.Windows.Media;

namespace HandHostApp.Controls;

public partial class HandVisualControl : UserControl
{
    private static readonly SolidColorBrush GreenBrush = new(Color.FromRgb(0x10, 0xB9, 0x81));
    private static readonly SolidColorBrush BlueBrush  = new(Color.FromRgb(0x3B, 0x82, 0xF6)); // 微力轻微接触高亮
    private static readonly SolidColorBrush YellowBrush = new(Color.FromRgb(0xF5, 0x9E, 0x0B));
    private static readonly SolidColorBrush RedBrush    = new(Color.FromRgb(0xEF, 0x44, 0x44));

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
    public void UpdatePosture(double[]? angles, ushort[]? strain1, ushort[]? strain2, bool[]? isContacted = null, double[]? forcesN = null)
    {
        if (angles == null || angles.Length < 5) return;

        // 1. 关节角度旋转 (按真实机械连杆结构映射)
        // J4 侧摆 (Finger 1 Wave) 与 J1 弯曲 (Finger 1 Bend)
        RotateF1Wave.Angle = -angles[3]; // 侧摆反向直观符合外展
        RotateF1Bend.Angle = angles[0];

        // J5 侧摆 (Finger 2 Wave) 与 J2 弯曲 (Finger 2 Bend)
        RotateF2Wave.Angle = angles[4];
        RotateF2Bend.Angle = angles[1];

        // J3 弯曲 (Finger 3 Bend，中指)
        RotateF3Bend.Angle = angles[2];

        // 2. 更新角度文字标签
        TxtF1Angle.Text = $"J1: {angles[0]:F1}° | J4: {angles[3]:F1}°";
        TxtF3Angle.Text = $"J3: {angles[2]:F1}° (直连)";
        TxtF2Angle.Text = $"J2: {angles[1]:F1}° | J5: {angles[4]:F1}°";

        // 3. 指尖惠斯通电桥应变片受力状态与微力接触映射 (FR-FC-007)
        if (strain1 != null && strain1.Length >= 3 && strain2 != null && strain2.Length >= 3)
        {
            bool c1 = isContacted != null && isContacted.Length >= 3 ? isContacted[0] : false;
            bool c2 = isContacted != null && isContacted.Length >= 3 ? isContacted[1] : false;
            bool c3 = isContacted != null && isContacted.Length >= 3 ? isContacted[2] : false;

            double f1 = forcesN != null && forcesN.Length >= 3 ? forcesN[0] : Math.Max(Math.Abs((int)strain1[0] - 2048), Math.Abs((int)strain2[0] - 2048)) * 0.0085;
            double f2 = forcesN != null && forcesN.Length >= 3 ? forcesN[1] : Math.Max(Math.Abs((int)strain1[1] - 2048), Math.Abs((int)strain2[1] - 2048)) * 0.0085;
            double f3 = forcesN != null && forcesN.Length >= 3 ? forcesN[2] : Math.Max(Math.Abs((int)strain1[2] - 2048), Math.Abs((int)strain2[2] - 2048)) * 0.0085;

            ApplyStrainStyle(strain1[0], strain2[0], c1, f1, TipF1Core, TipF1Glow, TxtF1StrainDetail, BadgeF1);
            ApplyStrainStyle(strain1[2], strain2[2], c3, f3, TipF3Core, TipF3Glow, TxtF3StrainDetail, BadgeF3);
            ApplyStrainStyle(strain1[1], strain2[1], c2, f2, TipF2Core, TipF2Glow, TxtF2StrainDetail, BadgeF2);
        }

        TxtSummary.Text = $"J1:{angles[0]:F1}° | J2:{angles[1]:F1}° | J3:{angles[2]:F1}° | J4:{angles[3]:F1}° | J5:{angles[4]:F1}°";
    }

    private void ApplyStrainStyle(ushort s1, ushort s2, bool isContact, double forceN, System.Windows.Shapes.Ellipse core, System.Windows.Shapes.Ellipse glow, TextBlock txtDetail, TextBlock badge)
    {
        txtDetail.Text = $"{forceN:F2}N (S1:{s1})";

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
