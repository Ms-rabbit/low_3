import os

def patch_host_csharp():
    print("Patching host_app_csharp...")

    # 1. Patch ProtocolConstants.cs
    p_const = os.path.join("host_app_csharp", "Protocols", "ProtocolConstants.cs")
    with open(p_const, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    old_target_len = "    public const int LenTargetCtrl = 11;"
    new_target_len = """    public const int LenTargetCtrl = 11;
    public const int LenTargetCtrlDualStage = 17;     // 双阶段目标位置控制载荷 (1B mode + 5*2B base + 3*2B mid = 17B)"""

    if old_target_len in c and "LenTargetCtrlDualStage" not in c:
        c = c.replace(old_target_len, new_target_len)
        print("  [OK] Patched LenTargetCtrlDualStage in ProtocolConstants.cs")

    old_fb_v2 = "    public const int LenStatusFeedbackV2 = 55;       // 新版直接观看数据完整载荷 (含区分位/预留位/目标角度/接触力/板温)"
    new_fb_v2 = """    public const int LenStatusFeedbackV2 = 55;       // 新版直接观看数据完整载荷 (含区分位/预留位/目标角度/接触力/板温)
    public const int LenStatusFeedbackDualStage = 58; // 双阶段直接观看数据完整载荷 (55B + 3B mid angles = 58B)"""

    if old_fb_v2 in c and "LenStatusFeedbackDualStage" not in c:
        c = c.replace(old_fb_v2, new_fb_v2)
        print("  [OK] Patched LenStatusFeedbackDualStage in ProtocolConstants.cs")

    with open(p_const, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 2. Patch HandStatusFeedback.cs
    p_fb = os.path.join("host_app_csharp", "Protocols", "Models", "HandStatusFeedback.cs")
    with open(p_fb, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    old_fb_prop = "    public byte Reserved { get; init; } = 0x00;"
    new_fb_prop = """    public byte Reserved { get; init; } = 0x00;

    /// <summary>
    /// 3 弯曲手指第二阶段 (指中蜷缩) 状态掩码 (Bit 0..2)
    /// </summary>
    public byte StageMask { get; init; } = 0x00;

    /// <summary>
    /// 3 弯曲手指指中实际蜷缩角度 (0 ~ 60°)
    /// </summary>
    public double[] MidAnglesDeg { get; init; } = new double[3];"""

    if old_fb_prop in c and "StageMask" not in c:
        c = c.replace(old_fb_prop, new_fb_prop)
        print("  [OK] Patched StageMask & MidAnglesDeg in HandStatusFeedback.cs")

    with open(p_fb, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 3. Patch ProtocolCodec.cs
    p_codec = os.path.join("host_app_csharp", "Protocols", "ProtocolCodec.cs")
    with open(p_codec, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    old_build_target = """    public static byte[] BuildTargetCtrlFrame(byte ctrlMode, short[] targets)
    {
        Span<byte> payload = stackalloc byte[ProtocolConstants.LenTargetCtrl];
        payload[0] = ctrlMode;

        for (int i = 0; i < 5; i++)
        {
            short val = (targets != null && i < targets.Length) ? targets[i] : (short)0;
            BinaryPrimitives.WriteInt16LittleEndian(payload.Slice(1 + i * 2, 2), val);
        }

        return PackFrame(ProtocolConstants.CmdTargetCtrl, payload);
    }"""

    new_build_target = """    public static byte[] BuildTargetCtrlFrame(byte ctrlMode, short[] targets, short[]? targetMids = null)
    {
        int payloadLen = (targetMids != null && targetMids.Length >= 3) ? ProtocolConstants.LenTargetCtrlDualStage : ProtocolConstants.LenTargetCtrl;
        byte[] frameBuffer = new byte[payloadLen];
        Span<byte> payload = frameBuffer.AsSpan();
        payload[0] = ctrlMode;

        for (int i = 0; i < 5; i++)
        {
            short val = (targets != null && i < targets.Length) ? targets[i] : (short)0;
            BinaryPrimitives.WriteInt16LittleEndian(payload.Slice(1 + i * 2, 2), val);
        }

        if (targetMids != null && targetMids.Length >= 3)
        {
            for (int i = 0; i < 3; i++)
            {
                BinaryPrimitives.WriteInt16LittleEndian(payload.Slice(11 + i * 2, 2), targetMids[i]);
            }
        }

        return PackFrame(ProtocolConstants.CmdTargetCtrl, payload);
    }"""

    if old_build_target in c:
        c = c.replace(old_build_target, new_build_target)
        print("  [OK] Patched BuildTargetCtrlFrame in ProtocolCodec.cs")

    # In TryParseFeedback
    old_try_parse = "        if (length == ProtocolConstants.LenStatusFeedbackV2)\n        {\n            // V2 规范 55 字节载荷解析"
    new_try_parse = """        byte stageMask = 0;
        double[] midAnglesDeg = new double[3];

        if (length == ProtocolConstants.LenStatusFeedbackV2 || length == ProtocolConstants.LenStatusFeedbackDualStage)
        {
            // V2 / DualStage 规范载荷解析"""

    if old_try_parse in c and "midAnglesDeg" not in c:
        c = c.replace(old_try_parse, new_try_parse)
        # Also parse stageMask and mid angles
        old_v2_end = """            rgbState = payload[53];
            pumpState = payload[54];
        }"""
        new_v2_end = """            rgbState = payload[53];
            pumpState = payload[54];
            stageMask = reserved; // Byte 5 (payload[1]) 存放 stage_mask

            if (length >= ProtocolConstants.LenStatusFeedbackDualStage)
            {
                midAnglesDeg[0] = payload[55];
                midAnglesDeg[1] = payload[56];
                midAnglesDeg[2] = payload[57];
            }
        }"""
        c = c.replace(old_v2_end, new_v2_end)

        # In return feedback object
        old_ret_fb = "            IsForceSaturated = isForceSaturated\n        };"
        new_ret_fb = """            IsForceSaturated = isForceSaturated,
            StageMask = stageMask,
            MidAnglesDeg = midAnglesDeg
        };"""
        c = c.replace(old_ret_fb, new_ret_fb)
        print("  [OK] Patched TryParseFeedback in ProtocolCodec.cs")

    with open(p_codec, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 4. Patch HandCommunicationWorker.cs
    p_worker = os.path.join("host_app_csharp", "Communication", "HandCommunicationWorker.cs")
    with open(p_worker, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    old_worker_field = "    private readonly short[] _latestTargets = new short[5];"
    new_worker_field = """    private readonly short[] _latestTargets = new short[5];
    private readonly short[] _latestTargetMids = new short[3];"""

    if old_worker_field in c and "_latestTargetMids" not in c:
        c = c.replace(old_worker_field, new_worker_field)
        print("  [OK] Patched _latestTargetMids in HandCommunicationWorker.cs")

    old_set_targets = """    public void SetTargets(short[] targets, byte? ctrlMode = null)
    {
        if (ctrlMode.HasValue)
        {
            _ctrlMode = ctrlMode.Value;
        }

        lock (_targetsLock)
        {
            int len = Math.Min(targets.Length, _latestTargets.Length);
            Array.Copy(targets, _latestTargets, len);
        }"""

    new_set_targets = """    public void SetTargets(short[] targets, byte? ctrlMode = null, short[]? targetMids = null)
    {
        if (ctrlMode.HasValue)
        {
            _ctrlMode = ctrlMode.Value;
        }

        lock (_targetsLock)
        {
            int len = Math.Min(targets.Length, _latestTargets.Length);
            Array.Copy(targets, _latestTargets, len);

            if (targetMids != null)
            {
                int midLen = Math.Min(targetMids.Length, _latestTargetMids.Length);
                Array.Copy(targetMids, _latestTargetMids, midLen);
            }
        }"""

    if old_set_targets in c:
        c = c.replace(old_set_targets, new_set_targets)
        print("  [OK] Patched SetTargets signature in HandCommunicationWorker.cs")

    old_send_targets = """                short[] currentTargets = new short[5];
                lock (_targetsLock)
                {
                    Array.Copy(_latestTargets, currentTargets, 5);
                }
                frameToSend = ProtocolCodec.BuildTargetCtrlFrame(_ctrlMode, currentTargets);"""

    new_send_targets = """                short[] currentTargets = new short[5];
                short[] currentTargetMids = new short[3];
                lock (_targetsLock)
                {
                    Array.Copy(_latestTargets, currentTargets, 5);
                    Array.Copy(_latestTargetMids, currentTargetMids, 3);
                }
                frameToSend = ProtocolCodec.BuildTargetCtrlFrame(_ctrlMode, currentTargets, currentTargetMids);"""

    if old_send_targets in c:
        c = c.replace(old_send_targets, new_send_targets)
        print("  [OK] Patched UsbWorkerLoop send in HandCommunicationWorker.cs")

    with open(p_worker, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 5. Patch JointState.cs
    p_joint = os.path.join("host_app_csharp", "Models", "JointState.cs")
    with open(p_joint, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    old_joint_prop = "    [ObservableProperty]\n    private double _targetAngleDeg;"
    new_joint_prop = """    [ObservableProperty]
    private double _targetAngleDeg;

    /// <summary>
    /// 第二阶段 (指中蜷缩) 目标角度 (0 ~ 60°)
    /// </summary>
    [ObservableProperty]
    private double _midTargetAngleDeg = 0.0;

    /// <summary>
    /// 第二阶段 (指中蜷缩) 实际解算角度 (0 ~ 60°)
    /// </summary>
    [ObservableProperty]
    private double _midCurrentAngleDeg = 0.0;

    /// <summary>
    /// 当前是否处于第二阶段 (指中蜷缩已介入)
    /// </summary>
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(StageStatusText))]
    private bool _isStage2Active = false;

    public string StageStatusText => IsWaveJoint ? string.Empty : (IsStage2Active ? "阶段2: 指中蜷缩介入" : "阶段1: 指根闭环");"""

    if old_joint_prop in c and "_midTargetAngleDeg" not in c:
        c = c.replace(old_joint_prop, new_joint_prop)
        print("  [OK] Patched MidTargetAngleDeg & IsStage2Active in JointState.cs")

    with open(p_joint, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 6. Patch MainViewModel.cs
    p_vm = os.path.join("host_app_csharp", "ViewModels", "MainViewModel.cs")
    with open(p_vm, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    # In property change listener
    old_listener = "if (e.PropertyName == nameof(JointState.TargetAngleDeg))"
    new_listener = "if (e.PropertyName == nameof(JointState.TargetAngleDeg) || e.PropertyName == nameof(JointState.MidTargetAngleDeg))"
    if old_listener in c:
        c = c.replace(old_listener, new_listener)
        print("  [OK] Patched PropertyChanged listener in MainViewModel.cs")

    # In OnFeedbackReceived, update IsStage2Active and MidCurrentAngleDeg
    old_fb_j = """                                Joints[i].RawStrain1Adc = fb.Strain1[i];
                                Joints[i].RawStrain2Adc = fb.Strain2[i];"""
    new_fb_j = """                                Joints[i].RawStrain1Adc = fb.Strain1[i];
                                Joints[i].RawStrain2Adc = fb.Strain2[i];
                                Joints[i].IsStage2Active = ((fb.StageMask & (1 << i)) != 0);
                                if (i < fb.MidAnglesDeg.Length)
                                {
                                    Joints[i].MidCurrentAngleDeg = fb.MidAnglesDeg[i];
                                }"""
    if old_fb_j in c and "Joints[i].IsStage2Active" not in c:
        c = c.replace(old_fb_j, new_fb_j)
        print("  [OK] Patched OnFeedbackReceived JointState update in MainViewModel.cs")

    # In SyncTargetsToWorker (around line 1898)
    old_sync_call = "            _worker.SetTargets(targets, ControlMode);"
    new_sync_call = """            short[] targetMids = new short[3];
            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                targetMids[i] = (short)Math.Round(Joints[i].MidTargetAngleDeg * 100.0);
            }
            _worker.SetTargets(targets, ControlMode, targetMids);"""
    if old_sync_call in c:
        c = c.replace(old_sync_call, new_sync_call)
        print("  [OK] Patched _worker.SetTargets call in MainViewModel.cs")

    # In second SetTargets call (around line 2221)
    old_second_sync = """        if (hasEnabledJoint)
        {
            _worker.SetTargets(targets, ControlMode);
        }"""
    new_second_sync = """        if (hasEnabledJoint)
        {
            short[] targetMids = new short[3];
            for (int i = 0; i < 3 && i < Joints.Count; i++)
            {
                targetMids[i] = (short)Math.Round(Joints[i].MidTargetAngleDeg * 100.0);
            }
            _worker.SetTargets(targets, ControlMode, targetMids);
        }"""
    if old_second_sync in c:
        c = c.replace(old_second_sync, new_second_sync)
        print("  [OK] Patched second _worker.SetTargets call in MainViewModel.cs")

    with open(p_vm, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 7. Patch MainWindow.xaml.cs for OnResetMidJointClick
    p_mw_cs = os.path.join("host_app_csharp", "MainWindow.xaml.cs")
    with open(p_mw_cs, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    if "OnResetMidJointClick" not in c:
        # insert before the last closing brace
        idx = c.rfind("}")
        c = c[:idx] + """    private void OnResetMidJointClick(object sender, RoutedEventArgs e)
    {
        if (sender is Button btn && btn.Tag is JointState joint)
        {
            joint.MidTargetAngleDeg = 0.0;
        }
    }
}
"""
        with open(p_mw_cs, "w", encoding="utf-8", newline="\r\n") as f:
            f.write(c)
        print("  [OK] Added OnResetMidJointClick in MainWindow.xaml.cs")

    # 8. Patch MainWindow.xaml: Add Stage capsule in Row 0 and Mid slider in Row 2.5
    p_xaml = os.path.join("host_app_csharp", "MainWindow.xaml")
    with open(p_xaml, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    # Add Stage capsule next to JointEnableStatusText
    target_capsule = """                                                                        <TextBlock Text="{Binding JointEnableStatusText}" FontSize="10" FontWeight="SemiBold">
                                                                            <TextBlock.Style>
                                                                                <Style TargetType="TextBlock">
                                                                                    <Setter Property="Foreground" Value="#64748B"/>
                                                                                    <Style.Triggers>
                                                                                        <DataTrigger Binding="{Binding IsJointEnabled}" Value="True">
                                                                                            <Setter Property="Foreground" Value="#059669"/>
                                                                                        </DataTrigger>
                                                                                    </Style.Triggers>
                                                                                </Style>
                                                                            </TextBlock.Style>
                                                                        </TextBlock>
                                                                    </Border>"""

    replace_capsule = """                                                                        <TextBlock Text="{Binding JointEnableStatusText}" FontSize="10" FontWeight="SemiBold">
                                                                            <TextBlock.Style>
                                                                                <Style TargetType="TextBlock">
                                                                                    <Setter Property="Foreground" Value="#64748B"/>
                                                                                    <Style.Triggers>
                                                                                        <DataTrigger Binding="{Binding IsJointEnabled}" Value="True">
                                                                                            <Setter Property="Foreground" Value="#059669"/>
                                                                                        </DataTrigger>
                                                                                    </Style.Triggers>
                                                                                </Style>
                                                                            </TextBlock.Style>
                                                                        </TextBlock>
                                                                    </Border>

                                                                    <!-- 双阶段运动状态胶囊 (阶段1: 基节闭环 / 阶段2: 指中蜷缩已介入) -->
                                                                    <Border CornerRadius="4" Padding="6,2" Margin="0,0,6,0" VerticalAlignment="Center">
                                                                        <Border.Style>
                                                                            <Style TargetType="Border">
                                                                                <Setter Property="Visibility" Value="Visible"/>
                                                                                <Setter Property="Background" Value="#F1F5F9"/>
                                                                                <Style.Triggers>
                                                                                    <DataTrigger Binding="{Binding IsWaveJoint}" Value="True">
                                                                                        <Setter Property="Visibility" Value="Collapsed"/>
                                                                                    </DataTrigger>
                                                                                    <DataTrigger Binding="{Binding IsStage2Active}" Value="True">
                                                                                        <Setter Property="Background" Value="#FEF3C7"/>
                                                                                    </DataTrigger>
                                                                                </Style.Triggers>
                                                                            </Style>
                                                                        </Border.Style>
                                                                        <TextBlock Text="{Binding StageStatusText}" FontSize="10" FontWeight="SemiBold">
                                                                            <TextBlock.Style>
                                                                                <Style TargetType="TextBlock">
                                                                                    <Setter Property="Foreground" Value="#64748B"/>
                                                                                    <Style.Triggers>
                                                                                        <DataTrigger Binding="{Binding IsStage2Active}" Value="True">
                                                                                            <Setter Property="Foreground" Value="#D97706"/>
                                                                                        </DataTrigger>
                                                                                    </Style.Triggers>
                                                                                </Style>
                                                                            </TextBlock.Style>
                                                                        </TextBlock>
                                                                    </Border>"""

    if target_capsule in c and "StageStatusText" not in c:
        c = c.replace(target_capsule, replace_capsule)
        print("  [OK] Added Stage capsule in MainWindow.xaml")

    # Add 5th Grid Row definition in Joint Card
    target_grid_rows = """                                                            <Grid.RowDefinitions>
                                                                <RowDefinition Height="Auto"/> <!-- Row 0: 关节名称 + 状态徽标 + 使能/卸力/标零按键 -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 1: 感知读数行 (实测/原始采样、误差、角速度、电流、受力) -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 2: 宽大滑动条 + 目标数值 + 0° 复位 -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 3: 运动限速与平滑预设 -->
                                                            </Grid.RowDefinitions>"""

    replace_grid_rows = """                                                            <Grid.RowDefinitions>
                                                                <RowDefinition Height="Auto"/> <!-- Row 0: 关节名称 + 状态徽标 + 使能/卸力/标零按键 -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 1: 感知读数行 (实测/原始采样、误差、角速度、电流、受力) -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 2: 宽大滑动条 (指根) + 目标数值 + 0° 复位 -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 3: 第二阶段指中蜷缩滑块 (仅弯曲指显示) -->
                                                                <RowDefinition Height="Auto"/> <!-- Row 4: 运动限速与平滑预设 -->
                                                            </Grid.RowDefinitions>"""

    if target_grid_rows in c and "Row 3: 第二阶段指中蜷缩滑块" not in c:
        c = c.replace(target_grid_rows, replace_grid_rows)
        # also update original Row 3 to Row 4
        c = c.replace('<!-- Row 3: 平滑参数与快捷档位 -->\n                                                            <Border Grid.Row="3"', '<!-- Row 4: 平滑参数与快捷档位 -->\n                                                            <Border Grid.Row="4"')
        print("  [OK] Updated Grid RowDefinitions in MainWindow.xaml")

    # Add Mid Slider block
    target_row2_end = """                                                                <Button Grid.Column="2" Style="{StaticResource SecondaryBtn}" 
                                                                        IsEnabled="{Binding DataContext.IsConnected, RelativeSource={RelativeSource AncestorType=Window}}"
                                                                        Content="0°" Padding="4,2" FontSize="11"
                                                                        Click="OnResetSingleJointClick" Tag="{Binding}" HorizontalAlignment="Center" VerticalAlignment="Center" ToolTip="目标快速归零"/>
                                                            </Grid>"""

    replace_row2_end = """                                                                <Button Grid.Column="2" Style="{StaticResource SecondaryBtn}" 
                                                                        IsEnabled="{Binding DataContext.IsConnected, RelativeSource={RelativeSource AncestorType=Window}}"
                                                                        Content="0°" Padding="4,2" FontSize="11"
                                                                        Click="OnResetSingleJointClick" Tag="{Binding}" HorizontalAlignment="Center" VerticalAlignment="Center" ToolTip="目标快速归零"/>
                                                            </Grid>

                                                            <!-- Row 3: 第二阶段指中蜷缩滑块 (仅弯曲手指 J1~J3 显示) -->
                                                            <Grid Grid.Row="3" Margin="0,0,0,6">
                                                                <Grid.Style>
                                                                    <Style TargetType="Grid">
                                                                        <Setter Property="Visibility" Value="Visible"/>
                                                                        <Style.Triggers>
                                                                            <DataTrigger Binding="{Binding IsWaveJoint}" Value="True">
                                                                                <Setter Property="Visibility" Value="Collapsed"/>
                                                                            </DataTrigger>
                                                                        </Style.Triggers>
                                                                    </Style>
                                                                </Grid.Style>
                                                                <Grid.ColumnDefinitions>
                                                                    <ColumnDefinition Width="68"/>
                                                                    <ColumnDefinition Width="*"/>
                                                                    <ColumnDefinition Width="90"/>
                                                                    <ColumnDefinition Width="34"/>
                                                                </Grid.ColumnDefinitions>

                                                                <TextBlock Grid.Column="0" Text="指中蜷缩:" Foreground="{StaticResource TextSecondary}" FontSize="11" FontWeight="SemiBold" VerticalAlignment="Center"/>

                                                                <Slider Grid.Column="1" 
                                                                        IsEnabled="{Binding DataContext.IsConnected, RelativeSource={RelativeSource AncestorType=Window}}"
                                                                        Minimum="0" Maximum="60" 
                                                                        Value="{Binding MidTargetAngleDeg, Mode=TwoWay, UpdateSourceTrigger=PropertyChanged}" 
                                                                        IsMoveToPointEnabled="True"
                                                                        SmallChange="1" LargeChange="5"
                                                                        VerticalAlignment="Center" Margin="0,0,8,0"/>

                                                                <StackPanel Grid.Column="2" Orientation="Horizontal" VerticalAlignment="Center" HorizontalAlignment="Center">
                                                                    <TextBlock Text="{Binding MidTargetAngleDeg, StringFormat='{}{0:F0}°'}" Foreground="{StaticResource AccentGreen}" FontWeight="Bold" FontSize="12" VerticalAlignment="Center"/>
                                                                    <TextBlock Text="{Binding MidCurrentAngleDeg, StringFormat=' (实:{0:F0}°)'}" Foreground="{StaticResource TextMuted}" FontSize="10" VerticalAlignment="Center" Margin="2,0,0,0"/>
                                                                </StackPanel>

                                                                <Button Grid.Column="3" Style="{StaticResource SecondaryBtn}" 
                                                                        IsEnabled="{Binding DataContext.IsConnected, RelativeSource={RelativeSource AncestorType=Window}}"
                                                                        Content="0°" Padding="4,2" FontSize="11"
                                                                        Click="OnResetMidJointClick" Tag="{Binding}" HorizontalAlignment="Center" VerticalAlignment="Center" ToolTip="指中蜷缩快速归零"/>
                                                            </Grid>"""

    if target_row2_end in c and "Row 3: 第二阶段指中蜷缩滑块" not in c:
        c = c.replace(target_row2_end, replace_row2_end)
        print("  [OK] Added Mid Slider in MainWindow.xaml")

    with open(p_xaml, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    print("Finished patching host_app_csharp.\n")

if __name__ == "__main__":
    patch_host_csharp()
