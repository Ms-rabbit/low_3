# -*- coding: utf-8 -*-
with open('host_app_csharp/MainWindow.xaml', 'r') as f:
    text = f.read()

# Replace Content="标零" with Content="0°标零" for the single joint button
old_str = '<Button Style="{StaticResource SecondaryBtn}" Content="标零" \n                                                                            IsEnabled="{Binding DataContext.IsConnected, RelativeSource={RelativeSource AncestorType=Window}}"\n                                                                            Padding="8,2" FontSize="11" Margin="0,0,4,0"\n                                                                            Click="OnCalibSingleJointClick"'

if old_str not in text and old_str.replace('\n', '\r\n') in text:
    old_str = old_str.replace('\n', '\r\n')

new_str = old_str.replace('Content="标零"', 'Content="0°标零"')
text = text.replace(old_str, new_str)

with open('host_app_csharp/MainWindow.xaml', 'w') as f:
    f.write(text)

print 'MainWindow.xaml successfully patched'
