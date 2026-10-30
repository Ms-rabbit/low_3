import os

p_xaml = os.path.join("host_app_csharp", "MainWindow.xaml")
with open(p_xaml, "r", encoding="utf-8") as f:
    c = f.read().replace("\r\n", "\n")

target = """                                                                <Button Grid.Column="2" Style="{StaticResource SecondaryBtn}" 
                                                                        IsEnabled="{Binding DataContext.IsConnected, RelativeSource={RelativeSource AncestorType=Window}}"
                                                                        Content="0°" Padding="4,2" FontSize="11"
                                                                        Click="OnResetSingleJointClick" Tag="{Binding}" HorizontalAlignment="Center" VerticalAlignment="Center" ToolTip="目标快速归零"/>
                                                            </Grid>

                                                            <!-- Row 4: 平滑参数与快捷档位 -->"""

mid_slider = """                                                                <Button Grid.Column="2" Style="{StaticResource SecondaryBtn}" 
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
                                                            </Grid>

                                                            <!-- Row 4: 平滑参数与快捷档位 -->"""

if target in c:
    c = c.replace(target, mid_slider)
    with open(p_xaml, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)
    print("Added Row 3 Mid Slider successfully!")
else:
    print("Target not found!")
