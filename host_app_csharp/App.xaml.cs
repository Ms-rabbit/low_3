using System;
using System.IO;
using System.Windows;
using System.Windows.Threading;

namespace HandHostApp;

/// <summary>
/// Interaction logic for App.xaml
/// </summary>
public partial class App : Application
{
    protected override void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);

        // 全局预置 ScottPlot 5 中文字体 (解决 Windows 下 Microsoft YaHei UI 豆腐块乱码)
        try
        {
            string detectedFont = ScottPlot.Fonts.Detect("实时传感器示波器角度");
            if (string.IsNullOrWhiteSpace(detectedFont) || detectedFont.Equals("Segoe UI", StringComparison.OrdinalIgnoreCase))
            {
                detectedFont = "Microsoft YaHei UI";
            }
            ScottPlot.Fonts.Default = detectedFont;
            ScottPlot.Fonts.Sans = detectedFont;
        }
        catch { }

        AppDomain.CurrentDomain.UnhandledException += (s, args) =>
        {
            LogCrash("AppDomain", args.ExceptionObject as Exception);
        };

        DispatcherUnhandledException += (s, args) =>
        {
            LogCrash("Dispatcher", args.Exception);
            // 标记异常已处理，防止 WPF 消息循环退出或闪退
            args.Handled = true;
            try
            {
                MessageBox.Show($"上位机运行防护提示：已捕获并拦截非致命异常，防止程序退出闪退。\n异常详情: {args.Exception?.Message}", 
                    "灵巧手上位机运行防护", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
            catch { }
        };

        TaskScheduler.UnobservedTaskException += (s, args) =>
        {
            LogCrash("TaskScheduler", args.Exception);
            // 标记为已观察，杜绝后台 Task 未捕获异常被 GC 回收时杀死进程
            args.SetObserved();
        };
    }

    private static void LogCrash(string source, Exception? ex)
    {
        try
        {
            string logPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "crash.log");
            string content = $"[{DateTime.Now:yyyy-MM-dd HH:mm:ss}] [{source}]\n{ex?.ToString()}\n\n";
            File.AppendAllText(logPath, content);
        }
        catch { }
    }
}
