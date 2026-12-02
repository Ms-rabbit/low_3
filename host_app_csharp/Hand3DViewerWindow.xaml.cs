using System.ComponentModel;
using System.Windows;
using HandHostApp.Controls;

namespace HandHostApp;

public partial class Hand3DViewerWindow : Window
{
    private bool _allowRealClose = false;

    public HandVisualControl HandControl => ViewerHandControl;

    public Hand3DViewerWindow()
    {
        InitializeComponent();
    }

    private void OnTopmostChanged(object sender, RoutedEventArgs e)
    {
        Topmost = ChkTopmost.IsChecked == true;
    }

    public void RealClose()
    {
        _allowRealClose = true;
        Close();
    }

    protected override void OnClosing(CancelEventArgs e)
    {
        if (!_allowRealClose)
        {
            e.Cancel = true;
            Hide();
            return;
        }
        base.OnClosing(e);
    }
}
