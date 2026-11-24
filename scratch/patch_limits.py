# -*- coding: utf-8 -*-
with open('host_app_csharp/ViewModels/MainViewModel.cs', 'rb') as f:
    text = f.read()

target = "    partial void OnIsFaultMaskEnabledChanged(bool value)\r\n    {\r\n        ApplyFaultMaskOverride(value);\r\n    }"

replacement = """    partial void OnIsFaultMaskEnabledChanged(bool value)
    {
        ApplyFaultMaskOverride(value);

        // 调试模式下侧摆关节 (J4, J5) 允许扩展至 -20.0° 限位以供极限调试
        for (int i = 3; i < 5 && i < Joints.Count; i++)
        {
            Joints[i].CustomMinAngle = value ? -20.0 : 0.0;
        }
    }""".replace('\n', '\r\n')

assert target in text, 'target block not found in MainViewModel.cs'
text = text.replace(target, replacement)

with open('host_app_csharp/ViewModels/MainViewModel.cs', 'wb') as f:
    f.write(text)

print 'MainViewModel.cs successfully updated for dynamic -20 deg wave limits'
