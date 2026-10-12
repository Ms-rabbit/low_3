using System;
using System.Windows.Controls;
using System.Windows.Media;

namespace HandHostApp.Controls;

public partial class HandVisualControl : UserControl
{
    private static readonly SolidColorBrush GreenBrush = new(Color.FromRgb(0x10, 0xB9, 0x81));
    private static readonly SolidColorBrush YellowBrush = new(Color.FromRgb(0xF5, 0x9E, 0x0B));
    private static readonly SolidColorBrush RedBrush = new(Color.FromRgb(0xEF, 0x44, 0x44));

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
    public void UpdatePosture(double[]? angles, ushort[]? strain1, ushort[]? strain2)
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

        // 3. 指尖惠斯通电桥应变片受力状态与颜色映射
        if (strain1 != null && strain1.Length >= 3 && strain2 != null && strain2.Length >= 3)
        {
            ApplyStrainStyle(strain1[0], strain2[0], TipF1Core, TipF1Glow, TxtF1StrainDetail, BadgeF1);
            ApplyStrainStyle(strain1[2], strain2[2], TipF3Core, TipF3Glow, TxtF3StrainDetail, BadgeF3);
            ApplyStrainStyle(strain1[1], strain2[1], TipF2Core, TipF2Glow, TxtF2StrainDetail, BadgeF2);
        }

        TxtSummary.Text = $"J1:{angles[0]:F1}° | J2:{angles[1]:F1}° | J3:{angles[2]:F1}° | J4:{angles[3]:F1}° | J5:{angles[4]:F1}°";
    }

    private void ApplyStrainStyle(ushort s1, ushort s2, System.Windows.Shapes.Ellipse core, System.Windows.Shapes.Ellipse glow, TextBlock txtDetail, TextBlock badge)
    {
        txtDetail.Text = $"S1:{s1} | S2:{s2}";

        // 典型 ADC 基准在 2048 附近，偏差代表受力形变
        int diff1 = Math.Abs((int)s1 - 2048);
        int diff2 = Math.Abs((int)s2 - 2048);
        int maxDiff = Math.Max(diff1, diff2);

        if (maxDiff < 300)
        {
            core.Fill = GreenBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x33, 0x10, 0xB9, 0x81));
            badge.Text = "正常";
            badge.Foreground = GreenBrush;
        }
        else if (maxDiff < 700)
        {
            core.Fill = YellowBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x55, 0xF5, 0x9E, 0x0B));
            badge.Text = "中度";
            badge.Foreground = YellowBrush;
        }
        else
        {
            core.Fill = RedBrush;
            glow.Fill = new SolidColorBrush(Color.FromArgb(0x77, 0xEF, 0x44, 0x44));
            badge.Text = "极限";
            badge.Foreground = RedBrush;
        }
    }
}
