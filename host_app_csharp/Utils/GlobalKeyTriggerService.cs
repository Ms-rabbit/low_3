using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.Json;
using System.Windows;
using System.Windows.Interop;
using System.Windows.Threading;

namespace HandHostApp.Utils;

public sealed class HotkeyConfig
{
    public bool IsEnabled { get; set; } = false;
    public string TriggerKey { get; set; } = GlobalKeyTriggerService.DefaultTriggerKey;
    public int DoublePressWindowMs { get; set; } = 350;
}

/// <summary>
/// Windows 全局热键与单击/双击识别服务（基于 RegisterHotKey + MOD_NOREPEAT，支持后台/最小化触发）。
/// </summary>
public sealed class GlobalKeyTriggerService : IDisposable
{
    public const string DefaultTriggerKey = "Ctrl+Alt+Shift+F9";

    private const int WmHotKey = 0x0312;
    private const int HotKeyId = 0x4841; // "HA"
    private const uint ModAlt = 0x0001;
    private const uint ModControl = 0x0002;
    private const uint ModShift = 0x0004;
    private const uint ModNoRepeat = 0x4000;
    private const uint ModCtrlAltShift = ModControl | ModAlt | ModShift;

    [DllImport("user32.dll", SetLastError = true)]
    private static extern bool RegisterHotKey(IntPtr hWnd, int id, uint fsModifiers, uint vk);

    [DllImport("user32.dll", SetLastError = true)]
    private static extern bool UnregisterHotKey(IntPtr hWnd, int id);

    public static readonly IReadOnlyDictionary<string, (uint Modifiers, uint VirtualKey)> SupportedKeys =
        new Dictionary<string, (uint Modifiers, uint VirtualKey)>(StringComparer.OrdinalIgnoreCase)
        {
            ["Ctrl+Alt+Shift+F9"] = (ModCtrlAltShift, 0x78), // VK_F9
            ["F16"] = (0u, 0x7F),
            ["F17"] = (0u, 0x80),
            ["F18"] = (0u, 0x81),
            ["F19"] = (0u, 0x82),
            ["F20"] = (0u, 0x83),
            ["F21"] = (0u, 0x84),
            ["F22"] = (0u, 0x85),
            ["F23"] = (0u, 0x86),
            ["F24"] = (0u, 0x87)
        };

    private readonly DispatcherTimer _singlePressTimer;
    private HwndSource? _hwndSource;
    private IntPtr _hwnd = IntPtr.Zero;
    private bool _isRegistered;
    private bool _isDisposed;
    private int _pendingPressCount;
    private long _cooldownUntilTick;
    private const int DoublePressCooldownMs = 200;

    public bool IsRegistered => _isRegistered;
    public string CurrentKeyName { get; private set; } = DefaultTriggerKey;
    public int DoublePressWindowMs { get; set; } = 350;
    public string LastError { get; private set; } = string.Empty;

    public event Action? SinglePressed;
    public event Action? DoublePressed;

    public GlobalKeyTriggerService()
    {
        _singlePressTimer = new DispatcherTimer
        {
            Interval = TimeSpan.FromMilliseconds(DoublePressWindowMs)
        };
        _singlePressTimer.Tick += OnSinglePressTimerTick;
    }

    public static string ConfigFilePath => Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "hotkey_config.json");

    public static HotkeyConfig LoadConfig()
    {
        try
        {
            if (File.Exists(ConfigFilePath))
            {
                string json = File.ReadAllText(ConfigFilePath, Encoding.UTF8);
                var cfg = JsonSerializer.Deserialize<HotkeyConfig>(json);
                if (cfg != null)
                {
                    if (!SupportedKeys.ContainsKey(cfg.TriggerKey))
                    {
                        cfg.TriggerKey = DefaultTriggerKey;
                    }
                    cfg.DoublePressWindowMs = Math.Clamp(cfg.DoublePressWindowMs, 150, 800);
                    return cfg;
                }
            }
        }
        catch { }

        return new HotkeyConfig();
    }

    public static void SaveConfig(HotkeyConfig config)
    {
        try
        {
            string json = JsonSerializer.Serialize(config, new JsonSerializerOptions { WriteIndented = true });
            File.WriteAllText(ConfigFilePath, json, Encoding.UTF8);
        }
        catch { }
    }

    public void AttachWindow(Window window)
    {
        if (_hwndSource != null) return;
        var helper = new WindowInteropHelper(window);
        _hwnd = helper.Handle;
        if (_hwnd == IntPtr.Zero) return;

        _hwndSource = HwndSource.FromHwnd(_hwnd);
        _hwndSource?.AddHook(WndProc);
    }

    public bool ApplyRegistration(bool enabled, string keyName)
    {
        LastError = string.Empty;
        ResetPendingClicks();
        Unregister();

        if (!SupportedKeys.TryGetValue(keyName, out var keySpec))
        {
            keyName = DefaultTriggerKey;
            keySpec = SupportedKeys[DefaultTriggerKey];
        }
        CurrentKeyName = keyName;

        if (!enabled)
        {
            return true;
        }

        if (_hwnd == IntPtr.Zero)
        {
            LastError = "窗口句柄尚未初始化";
            return false;
        }

        bool ok = RegisterHotKey(_hwnd, HotKeyId, keySpec.Modifiers | ModNoRepeat, keySpec.VirtualKey);
        if (!ok)
        {
            int err = Marshal.GetLastWin32Error();
            LastError = $"全局热键 [{keyName}] 注册失败 (Win32错误码: {err}，可能被其他程序占用)";
            _isRegistered = false;
            return false;
        }

        _isRegistered = true;
        return true;
    }

    public void Unregister()
    {
        if (_isRegistered && _hwnd != IntPtr.Zero)
        {
            try { UnregisterHotKey(_hwnd, HotKeyId); } catch { }
            _isRegistered = false;
        }
    }

    private void ResetPendingClicks()
    {
        _singlePressTimer.Stop();
        _pendingPressCount = 0;
    }

    private IntPtr WndProc(IntPtr hwnd, int msg, IntPtr wParam, IntPtr lParam, ref bool handled)
    {
        if (msg == WmHotKey && wParam.ToInt32() == HotKeyId)
        {
            OnHotKeyTriggered();
            handled = true;
        }
        return IntPtr.Zero;
    }

    private void OnHotKeyTriggered()
    {
        long now = Environment.TickCount64;
        if (now < _cooldownUntilTick)
        {
            return;
        }

        _pendingPressCount++;
        if (_pendingPressCount == 1)
        {
            _singlePressTimer.Interval = TimeSpan.FromMilliseconds(Math.Clamp(DoublePressWindowMs, 150, 800));
            _singlePressTimer.Stop();
            _singlePressTimer.Start();
        }
        else if (_pendingPressCount >= 2)
        {
            _singlePressTimer.Stop();
            _pendingPressCount = 0;
            _cooldownUntilTick = now + DoublePressCooldownMs;
            DoublePressed?.Invoke();
        }
    }

    private void OnSinglePressTimerTick(object? sender, EventArgs e)
    {
        _singlePressTimer.Stop();
        if (_pendingPressCount == 1)
        {
            _pendingPressCount = 0;
            SinglePressed?.Invoke();
        }
        else
        {
            _pendingPressCount = 0;
        }
    }

    public void Dispose()
    {
        if (_isDisposed) return;
        _isDisposed = true;
        ResetPendingClicks();
        Unregister();
        if (_hwndSource != null)
        {
            _hwndSource.RemoveHook(WndProc);
            _hwndSource = null;
        }
    }
}
